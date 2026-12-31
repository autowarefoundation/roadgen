//! Roads the model says are on a bridge or a viaduct, and not how high.
//!
//! LOD1 and LOD2 draw them flat on the ground, or on the road they pass over. They go up
//! from where they come to a road that is on the ground, as steeply as a road does, to
//! where there is room under them; what cannot get there stays as it is drawn.

use std::collections::{BTreeMap, HashMap};

use roadgen_core::geometry::plan::{bounds, grown, overlap, segments_cross};
use roadgen_core::geometry::{Curve3, Point3, SamplingConfig};
use roadgen_core::map::MapMetadata;

use crate::graph::{place, stations, Plan};
use crate::network::{holds, Planned};
use crate::tunnel::{along, Above};
use crate::Notes;

/// How far over what is under it such a road is, metres: the clear height of a road and
/// a deck.
const ROOM: f64 = 6.6;
/// How steeply it goes up to there, rise over run.
const SLOPE: f64 = 0.07;
/// How far apart its heights are worked out, metres.
const STEP: f64 = 5.0;
/// How far past the edge of a road under it it is over that road, metres.
const PAST: f64 = 4.0;

/// A stretch of road that is said to be on a bridge.
#[derive(Debug, Clone)]
pub struct Aloft {
    /// From and to which stations.
    pub span: [f64; 2],
    /// Whether that is a viaduct, which is off the ground all along.
    pub viaduct: bool,
    /// Whether the model has its height.
    pub surveyed: bool,
}

/// One such road while its heights are worked out.
struct Raised {
    road: usize,
    line: Vec<Point3>,
    along: Vec<f64>,
    nodes: [usize; 2],
    /// The least height at each point, for what is under it.
    need: Vec<f64>,
    /// The most, for how near a road on the ground it is.
    most: Vec<f64>,
}

/// What a road is said to be on at a station, where the model has no height for it.
fn up_at(plan: &Planned, station: f64) -> Option<&Aloft> {
    (plan.aloft.iter())
        .find(|it| !it.surveyed && it.span[0] - 1.0 <= station && station <= it.span[1] + 1.0)
}

/// Gives the roads that are said to be on a bridge a height to be at.
pub fn raise(
    planned: &mut [Planned],
    junctions: usize,
    above: &Above<'_>,
    metadata: &MapMetadata,
    notes: &mut Notes,
) {
    let flat = |plan: &Planned| {
        plan.structures.is_empty() && plan.aloft.iter().any(|aloft| !aloft.surveyed)
    };
    if !planned.iter().any(flat) {
        return;
    }
    // Junctions, and an end of its own for each road that is at none.
    let node = |road: usize, end: usize, plan: &Planned| {
        plan.junctions[end].unwrap_or(junctions + 2 * road + end)
    };
    let mut raised: Vec<Raised> = Vec::new();
    // What the height is where such a road comes to one that is on the ground.
    let mut held: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
    let tracks: Vec<Vec<Point3>> = (planned.iter())
        .map(|plan| {
            (plan
                .spec
                .reference_line
                .to_polyline(SamplingConfig::default()))
            .map_or_else(|_| Vec::new(), |line| line.points().to_vec())
        })
        .collect();
    for (road, plan) in planned.iter().enumerate() {
        let track = &tracks[road];
        let plane: Vec<Plan> = track.iter().map(|at| [at.x, at.y]).collect();
        if plane.len() < 2 {
            continue;
        }
        let known = stations(&plane);
        let length = known[known.len() - 1];
        let ends = [(0.0, track[0].z), (length, track[track.len() - 1].z)];
        for (end, (station, z)) in ends.into_iter().enumerate() {
            if !flat(plan) || up_at(plan, station).is_none() {
                held.entry(node(road, end, plan)).or_default().push(z);
            }
        }
        if !flat(plan) {
            continue;
        }
        let count = (length / STEP).ceil().max(1.0) as usize;
        let along: Vec<f64> = (0..=count)
            .map(|index| length * index as f64 / count as f64)
            .collect();
        let heights: Vec<Plan> = track.iter().map(|at| [at.z, 0.0]).collect();
        let line: Vec<Point3> = (along.iter())
            .map(|&station| {
                let at = place(&plane, &known, station);
                Point3::new(at[0], at[1], place(&heights, &known, station)[0])
            })
            .collect();
        raised.push(Raised {
            road,
            need: vec![f64::NEG_INFINITY; line.len()],
            most: vec![f64::INFINITY; line.len()],
            nodes: [0, 1].map(|end| node(road, end, plan)),
            line,
            along,
        });
    }
    let held: HashMap<usize, f64> = (held.into_iter())
        .map(|(node, all)| (node, all.iter().sum::<f64>() / all.len() as f64))
        .collect();

    // Straight from where such a road leaves the ground to where it comes back to it, for
    // what it is drawn on in between is the bed of a river or another road.
    let mut bent = vec![false; raised.len()];
    for (it, bent) in raised.iter_mut().zip(&mut bent) {
        let plan = &planned[it.road];
        let last = it.line.len() - 1;
        let mut from = 0;
        while let Some(start) = (from..=last).find(|&at| up_at(plan, it.along[at]).is_some()) {
            let end = (start..=last)
                .find(|&at| up_at(plan, it.along[at]).is_none())
                .unwrap_or(last);
            let start = start.saturating_sub(1);
            let height = |at: usize, node: usize| match held.get(&it.nodes[node]) {
                Some(z) if at == node * last => *z,
                _ => it.line[at].z,
            };
            let (a, b) = (height(start, 0), height(end, 1));
            let (s, run) = (it.along[start], it.along[end] - it.along[start]);
            for at in start..=end {
                let z = a + (b - a) * (it.along[at] - s) / run.max(1e-9);
                *bent |= (it.line[at].z - z).abs() > 0.1;
                it.line[at].z = z;
            }
            from = end + 1;
        }
    }

    // As high as it can be: up from every place that is on the ground.
    for it in &mut raised {
        for (at, station) in it.along.iter().enumerate() {
            if up_at(&planned[it.road], *station).is_none() {
                it.most[at] = it.line[at].z;
            }
        }
    }
    let mut most: HashMap<usize, f64> = held.clone();
    spread(&mut raised, &mut most, -1.0, |it| &mut it.most);

    // As high as it has to be.
    let mut over = 0;
    let mut under = 0;
    let boxes: Vec<[f64; 4]> = (tracks.iter())
        .map(|track| bounds(&track.iter().map(|at| [at.x, at.y]).collect::<Vec<_>>()))
        .collect();
    for it in &mut raised {
        let plan = &planned[it.road];
        for (at, &station) in it.along.iter().enumerate() {
            if up_at(plan, station).is_some_and(|aloft| aloft.viaduct) {
                let ground = above.ground([it.line[at].x, it.line[at].y]);
                it.need[at] = ground.map_or(f64::NEG_INFINITY, |z| (z + ROOM).min(it.most[at]));
            }
        }
        for (other, track) in tracks.iter().enumerate() {
            let beside = plan.junctions.iter().flatten().any(|own| {
                (planned[other].junctions.iter().flatten()).any(|junction| junction == own)
            });
            let near = overlap(boxes[it.road], grown(boxes[other], 1.0));
            if other == it.road || beside || !near || flat(&planned[other]) {
                continue;
            }
            for (at, pair) in it.line.windows(2).enumerate() {
                let crossed = track.windows(2).find(|below| {
                    let [a, b] = [pair[0], pair[1]].map(|at| [at.x, at.y]);
                    let [c, d] = [below[0], below[1]].map(|at| [at.x, at.y]);
                    segments_cross(a, b, c, d)
                });
                let Some(below) = crossed else { continue };
                if up_at(plan, it.along[at]).is_none() {
                    continue;
                }
                let z = below[0].z.max(below[1].z) + ROOM;
                let reach = planned[other].width / 2.0 + PAST;
                let about = (0..it.along.len())
                    .filter(|&index| (it.along[index] - it.along[at]).abs() < reach + STEP);
                if about.clone().any(|index| it.most[index] < z) {
                    under += 1;
                    continue;
                }
                over += 1;
                for index in about {
                    it.need[index] = it.need[index].max(z);
                }
            }
        }
    }
    let mut need: HashMap<usize, f64> = HashMap::new();
    spread(&mut raised, &mut need, 1.0, |it| &mut it.need);

    let mut count = 0;
    for (it, bent) in raised.into_iter().zip(bent) {
        let mut line = it.line;
        let mut moved = bent;
        for (at, need) in line.iter_mut().zip(&it.need) {
            moved |= *need > at.z + 0.1;
            at.z = at.z.max(*need);
        }
        if !moved {
            continue;
        }
        let plan = &mut planned[it.road];
        let Some(spec) = Curve3::polyline(line)
            .ok()
            .map(|line| along(&plan.spec, line))
        else {
            continue;
        };
        if holds(&spec, &plan.structures, metadata) {
            plan.spec = spec;
            count += 1;
        }
    }
    if count > 0 {
        notes.note(format!(
            "{count} roads are said to be on a bridge but not how high: they go straight \
             from bank to bank, and up to where there is room under them over {over} other roads"
        ));
    }
    if under > 0 {
        notes.note(format!(
            "in {under} places a road that is said to be on a bridge is too near a road on the \
             ground to get up over the one it crosses, and crosses it on the level"
        ));
    }
}

/// Carries heights along the roads and through the junctions they share, each place no
/// further from its neighbours than a road's slope. With `way` 1 the highest hold and
/// others come up to them, with -1 the lowest and others come down.
fn spread(
    raised: &mut [Raised],
    nodes: &mut HashMap<usize, f64>,
    way: f64,
    of: impl Fn(&mut Raised) -> &mut Vec<f64>,
) {
    let further = |a: f64, b: f64| if way > 0.0 { a.max(b) } else { a.min(b) };
    let none = -way * f64::INFINITY;
    // Each time round goes through one junction more.
    for _ in 0..200 {
        let mut changed = false;
        for it in raised.iter_mut() {
            let along = it.along.clone();
            let ends = it.nodes;
            let held = of(it);
            let last = held.len() - 1;
            for (end, at) in [(0, 0), (1, last)] {
                held[at] = further(held[at], nodes.get(&ends[end]).copied().unwrap_or(none));
            }
            for at in 1..=last {
                let run = along[at] - along[at - 1];
                held[at] = further(held[at], held[at - 1] - way * SLOPE * run);
            }
            for at in (0..last).rev() {
                let run = along[at + 1] - along[at];
                held[at] = further(held[at], held[at + 1] - way * SLOPE * run);
            }
            for (end, at) in [(0, 0), (1, last)] {
                let node = nodes.entry(ends[end]).or_insert(none);
                if further(*node, held[at]) != *node {
                    *node = held[at];
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
}
