//! Tunnels: those the model says there are, and those between two cuttings.
//!
//! It works on roads that are laid out already, and gives them heights, joins them to
//! what is outside or puts another between two of them.

use std::collections::{BTreeMap, HashMap, HashSet};

use roadgen_core::builder::{LaneSpec, RoadSpec};
use roadgen_core::geometry::{Curve3, Grid as Places, Point3, SamplingConfig};
use roadgen_core::map::MapMetadata;
use roadgen_core::semantics::LaneType;
use roadgen_core::structure::{StructureSpec, TunnelForm, TunnelSpec};
use roadgen_core::terrain::TinLocator;

use crate::ends::{self, End};
use crate::graph::{apart, place, stations, Plan, SHORTEST};
use crate::network::{holds, Attempt, Carried, Outcome, Planned};
use crate::Notes;

/// What the name of a road in a tunnel ends with.
pub const TUNNEL: &str = "/tunnel";
/// How far under the ground ahead of it a road that goes into a tunnel is, metres.
const UNDER: f64 = 3.0;
/// How far under the ground the road of a tunnel is, metres: its height, its lining and
/// a metre of cover.
const COVER: f64 = 6.6;
/// How steeply the road of a tunnel goes down from its mouth, rise over run.
const SLOPE: f64 = 0.08;

/// The kind of tunnel that is dug from above, as one from a cutting to a cutting is.
pub fn bore() -> StructureSpec {
    tunnel(TunnelForm::CutAndCover)
}

/// The kind of tunnel that goes through a hill.
pub fn bored_through() -> StructureSpec {
    tunnel(TunnelForm::Bored)
}

fn tunnel(form: TunnelForm) -> StructureSpec {
    StructureSpec::Tunnel(TunnelSpec {
        form,
        // Its walls stand in what is left between the two halves of the road.
        walkway: 0.0,
        ..TunnelSpec::default()
    })
}

/// The same road along another line.
pub fn along(spec: &RoadSpec, line: Curve3) -> RoadSpec {
    RoadSpec {
        reference_line: line,
        ..spec.clone()
    }
}

/// What a tunnel has over it.
pub struct Above<'a> {
    pub land: Option<&'a TinLocator<'a>>,
    pub roads: Places<Point3>,
}

impl Above<'_> {
    pub fn ground(&self, at: Plan) -> Option<f64> {
        self.land?.height_at(at[0], at[1])
    }

    /// The lowest of the ground and the roads at a place, of those above `floor`.
    fn lowest(&self, at: Plan, floor: f64) -> Option<f64> {
        /// Half the width of a tunnel and what it is dug in, metres.
        const HALF: f64 = 7.0;
        let ground = [
            [0.0, 0.0],
            [HALF, 0.0],
            [-HALF, 0.0],
            [0.0, HALF],
            [0.0, -HALF],
        ]
        .into_iter()
        .filter_map(|[dx, dy]| self.ground([at[0] + dx, at[1] + dy]));
        (self.roads.around(at[0], at[1]))
            .filter(|road| apart(at, [road.x, road.y]) < 2.0 * HALF)
            .map(|road| road.z)
            .chain(ground)
            .filter(|over| *over > floor)
            .min_by(f64::total_cmp)
    }

    /// A tunnel's line with its middle far enough under what is over it, as far as a
    /// slope a road has gets it there from the ends that are a mouth.
    fn dipped(&self, line: &Curve3, mouths: [bool; 2], slope: f64) -> Option<Curve3> {
        let mut points = (line.to_polyline(SamplingConfig::default()).ok()?)
            .points()
            .to_vec();
        let along = stations(&flat(&points));
        let length = *along.last()?;
        // How deep it is to be at each point, and then no deeper than its mouths let
        // it be and nowhere steeper than a road is.
        let mut deep: Vec<f64> = (points.iter())
            .map(|at| {
                // What is about as high as it is, by a mouth, is the way down to it.
                let floor = if mouths == [false; 2] {
                    f64::NEG_INFINITY
                } else {
                    at.z + 1.5
                };
                let over = self.lowest([at.x, at.y], floor);
                over.map_or(at.z, |over| at.z.min(over - COVER))
            })
            .collect();
        for index in 1..deep.len() {
            deep[index] =
                deep[index].min(deep[index - 1] + slope * (along[index] - along[index - 1]));
        }
        for index in (1..deep.len()).rev() {
            deep[index - 1] =
                deep[index - 1].min(deep[index] + slope * (along[index] - along[index - 1]));
        }
        let ends = [points.first()?.z, points.last()?.z];
        for ((point, at), deep) in points.iter_mut().zip(&along).zip(deep) {
            let reached = [(0, *at), (1, length - at)]
                .into_iter()
                .filter(|(end, _)| mouths[*end])
                .map(|(end, away)| ends[end] - slope * away)
                .fold(f64::NEG_INFINITY, f64::max);
            point.z = deep.max(reached);
        }
        Curve3::polyline(points).ok()
    }
}

fn flat(points: &[Point3]) -> Vec<Plan> {
    points.iter().map(|at| [at.x, at.y]).collect()
}

/// A line without `cut` metres at each end, as high at the two as `heights` says and
/// straight from the one to the other.
fn sunk_to(line: &Curve3, cut: [f64; 2], heights: [f64; 2]) -> Option<Curve3> {
    let line = line.to_polyline(SamplingConfig::default()).ok()?;
    let line = flat(line.points());
    let stations = stations(&line);
    let (from, to) = (cut[0], stations[stations.len() - 1] - cut[1]);
    let count = ((to - from) / 5.0).ceil().max(1.0) as usize;
    let points = (0..=count).map(|index| {
        let t = index as f64 / count as f64;
        let station = from + (to - from) * t;
        let at = place(&line, &stations, station);
        let z = heights[0] + (heights[1] - heights[0]) * t;
        Point3::new(at[0], at[1], z)
    });
    Curve3::polyline(points.collect::<Vec<_>>()).ok()
}

/// Joins the roads that are said to be in a tunnel to those that go into it, and gives
/// them the heights those have there.
pub fn sink(
    planned: &mut [Planned],
    junctions: &mut usize,
    above: &Above<'_>,
    metadata: &MapMetadata,
    notes: &mut Notes,
) {
    /// The furthest a road ends from the tunnel it goes into, along it and across.
    const AHEAD: f64 = 100.0;
    const ASIDE: f64 = 10.0;
    /// The room the lanes need to go over from the one into the other.
    const ROOM: f64 = 4.0;
    let marked = planned.iter().filter(|plan| plan.in_tunnel()).count();
    if marked == 0 {
        return;
    }
    let ends = ends::open(planned);
    let pairs = ends::pairs(&ends, |(_, inside), (_, outside)| {
        if !planned[inside.road].in_tunnel() || planned[outside.road].in_tunnel() {
            return None;
        }
        let to = inside.to(outside);
        // A road at the height of the street does not go into a tunnel under it: the
        // model has not got the way down.
        let goes_in = || {
            [10.0, 15.0, 20.0].iter().any(|away| {
                (above.ground(outside.beyond(*away)))
                    .is_none_or(|ground| ground > outside.at.z + UNDER)
            })
        };
        let meets = to.facing < -0.9 && to.aside < ASIDE && (-ROOM..AHEAD).contains(&to.ahead);
        (meets && goes_in()).then(|| to.ahead.abs() + to.aside)
    });
    let mut taken = vec![false; ends.len()];
    // The height of each junction a road outside is at, and how much a tunnel is cut
    // back at each end.
    let mut known: HashMap<usize, f64> = HashMap::new();
    let mut back: HashMap<(usize, usize), f64> = HashMap::new();
    let mut joined = 0;
    for (a, b) in pairs {
        if taken[b] {
            continue;
        }
        taken[b] = true;
        let (inside, outside) = (&ends[a], &ends[b]);
        let here = &mut planned[inside.road].junctions[inside.end];
        let junction = *here.get_or_insert_with(|| {
            *junctions += 1;
            joined += 1;
            *junctions - 1
        });
        planned[outside.road].junctions[outside.end] = Some(junction);
        // Of two halves of a road the lower goes into it.
        let z = known.entry(junction).or_insert(outside.at.z);
        *z = z.min(outside.at.z);
        let cut = back.entry((inside.road, inside.end)).or_insert(f64::MIN);
        *cut = cut.max(ROOM - inside.to(outside).ahead);
    }

    let mouths: HashSet<usize> = known.keys().copied().collect();

    // What is between the ends that are known goes from the one to the other, however
    // many ways it parts on the way. An end nothing goes into is under the ground.
    let mut parts: Vec<(usize, [usize; 2], f64)> = Vec::new();
    for (road, plan) in planned
        .iter()
        .enumerate()
        .filter(|(_, plan)| plan.in_tunnel())
    {
        let line = &plan.spec.reference_line;
        let length = line.horizontal_length().unwrap_or(1.0).max(1.0);
        let places = [line.start_point(), line.end_point()];
        let nodes = [0, 1].map(|end| {
            plan.junctions[end].unwrap_or_else(|| {
                *junctions += 1;
                let at = places[end];
                let ground = above.ground([at.x, at.y]);
                known.insert(*junctions - 1, ground.unwrap_or(0.0) - COVER);
                *junctions - 1
            })
        });
        parts.push((road, nodes, length));
    }
    let heights = settled(&known, &parts);
    for (road, nodes, length) in parts {
        let [a, b] = nodes.map(|node| heights[&node]);
        // Should it not hold with the heights outside: as deep as it is to be all the
        // way, and joined to nothing there.
        let plan = &mut planned[road];
        let line = &plan.spec.reference_line;
        let [p, q] = [line.start_point(), line.end_point()]
            .map(|at| above.ground([at.x, at.y]).map(|ground| ground - COVER));
        let depth = [p.unwrap_or(a), q.unwrap_or(b)];
        let junctions = [0, 1].map(|end| plan.junctions[end].filter(|at| !mouths.contains(at)));
        plan.otherwise = sunk_to(line, [0.0; 2], depth)
            .and_then(|line| above.dipped(&line, [false; 2], SLOPE))
            .map(|line| along(&plan.spec, line))
            .filter(|spec| holds(spec, &plan.structures, metadata))
            .map(|spec| Attempt {
                spec,
                junctions,
                structures: plan.structures.clone(),
                outcome: if junctions == plan.junctions {
                    Outcome::Deeper
                } else {
                    Outcome::Loose
                },
            });
        let Ok(line) = (plan.spec.reference_line).to_polyline(SamplingConfig::default()) else {
            continue;
        };
        let mut cut = [0, 1].map(|end| back.get(&(road, end)).copied().unwrap_or(0.0));
        if length < cut[0] + cut[1] + SHORTEST {
            continue;
        }
        // On in line to where the road outside ends, or back from it.
        let mut points = line.points().to_vec();
        for (end, cut) in cut.iter_mut().enumerate().filter(|(_, cut)| **cut < 0.0) {
            let n = points.len();
            let (last, before) = if end == 0 { (0, 1) } else { (n - 1, n - 2) };
            let (p, q) = (points[last], points[before]);
            let run = apart([p.x, p.y], [q.x, q.y]).max(1e-9);
            let on = -*cut / run;
            let further = Point3::new(p.x + (p.x - q.x) * on, p.y + (p.y - q.y) * on, p.z);
            points.insert(if end == 0 { 0 } else { n }, further);
            *cut = 0.0;
        }
        let Some(line) = Curve3::polyline(points)
            .ok()
            .and_then(|it| sunk_to(&it, cut, [a, b]))
        else {
            continue;
        };
        let line =
            (above.dipped(&line, nodes.map(|node| mouths.contains(&node)), SLOPE)).unwrap_or(line);
        let spec = along(&plan.spec, line);
        if holds(&spec, &plan.structures, metadata) {
            plan.spec = spec;
        }
    }
    notes.note(format!(
        "{marked} roads are said to be in a tunnel but not how deep: they go down from the \
         roads outside, of which {joined} ends are found, to where there is room over them"
    ));
}

/// The height at every end of the `parts` of a tunnel, by the heights that are known at
/// some of them: between those it changes evenly along the way.
fn settled(known: &HashMap<usize, f64>, parts: &[(usize, [usize; 2], f64)]) -> HashMap<usize, f64> {
    let mut heights = known.clone();
    let start = known.values().sum::<f64>() / known.len().max(1) as f64;
    for _ in 0..200 {
        let mut sums: BTreeMap<usize, [f64; 2]> = BTreeMap::new();
        for &(_, [a, b], length) in parts {
            for (to, from) in [(a, b), (b, a)] {
                let sum = sums.entry(to).or_default();
                sum[0] += heights.get(&from).copied().unwrap_or(start) / length;
                sum[1] += 1.0 / length;
            }
        }
        for (node, [sum, weight]) in sums {
            if !known.contains_key(&node) {
                heights.insert(node, sum / weight);
            }
        }
    }
    heights
}

/// Digs the tunnels: where one road ends at the bottom of a cutting and another begins
/// at the bottom of one in line with it, there is a road between them that the model,
/// made from the air, does not have.
pub fn tunnels(
    planned: &mut Vec<Planned>,
    junctions: &mut usize,
    above: &Above<'_>,
    metadata: &MapMetadata,
    notes: &mut Notes,
) {
    const FURTHEST: f64 = 600.0;
    /// The narrowest road there is a tunnel for, metres.
    const NARROWEST: f64 = 5.0;
    let alike = |a: f64, b: f64| a.min(b) > 0.6 * a.max(b);
    /// How far short of the road's end the tunnel begins, for the two to be joined.
    const MOUTH: f64 = 4.0;
    let mut ends = ends::open(planned);
    ends.retain(|end| {
        let plan = &planned[end.road];
        // A lane that ends at the foot of a hill is a dead end.
        let wide = plan.width >= NARROWEST;
        let covered = || {
            [15.0, 20.0, 25.0].iter().all(|away| {
                (above.ground(end.beyond(*away))).is_some_and(|ground| ground > end.at.z + UNDER)
            })
        };
        wide && !plan.in_tunnel() && covered()
    });
    let pairs = ends::pairs(&ends, |(a, one), (b, other)| {
        // From the end of the one to the start of the other, if need be with the
        // other turned about, which a one-way road cannot be.
        let two_way = |road: usize| planned[road].lanes.iter().all(|way| !way.is_empty());
        let runs = one.end == 1 && other.end == 0;
        let turned = a < b && one.end == other.end && two_way(one.road) && two_way(other.road);
        if one.road == other.road || !(runs || turned) {
            return None;
        }
        let to = one.to(other);
        ((3.0 * MOUTH..FURTHEST).contains(&to.away)
            && to.facing < -0.94
            && to.ahead > 0.0
            && to.aside < 4.0 + 0.15 * to.away
            && alike(planned[one.road].width, planned[other.road].width)
            && (one.at.z - other.at.z).abs() < SLOPE * to.away)
            .then_some(to.away + 10.0 * to.aside)
    });
    let mut taken = vec![false; ends.len()];
    let mut dug = 0;
    for (a, b) in pairs {
        if taken[a] || taken[b] {
            continue;
        }
        // Drawn the way the first road is, whose lanes it goes on with.
        let (from, to) = if ends[a].end == 1 { (a, b) } else { (b, a) };
        let (from, to) = (&ends[from], &ends[to]);
        let like = &planned[ends[a].road];
        let (Some(line), Some((lanes, driving))) = (under(from, to, MOUTH), bare(like)) else {
            continue;
        };
        // Should there be too little over it, down as steeply as there is a road at all.
        let steeper = above.dipped(&line, [true; 2], 1.5 * SLOPE);
        let line = above.dipped(&line, [true; 2], SLOPE).unwrap_or(line);
        let mut spec = RoadSpec::new(line, lanes);
        spec.road_type = like.spec.road_type;
        spec.name = (like.spec.name.as_ref()).map(|name| format!("{name}{TUNNEL}"));
        let structures = vec![Carried::all(bore())];
        if !holds(&spec, &structures, metadata) {
            continue;
        }
        let (source, width) = (like.source, like.width);
        let mouths = [*junctions, *junctions + 1];
        *junctions += 2;
        for (end, junction) in [from, to].into_iter().zip(mouths) {
            planned[end.road].junctions[end.end] = Some(junction);
        }
        let otherwise = (steeper.map(|line| along(&spec, line)))
            .filter(|spec| holds(spec, &structures, metadata))
            .map(|spec| Attempt {
                spec,
                junctions: mouths.map(Some),
                structures: structures.clone(),
                outcome: Outcome::Deeper,
            });
        planned.push(Planned {
            spec,
            junctions: mouths.map(Some),
            lanes: driving,
            source,
            width,
            structures,
            aloft: Vec::new(),
            otherwise,
        });
        (taken[a], taken[b]) = (true, true);
        dug += 1;
    }
    if dug > 0 {
        notes.note(format!(
            "{dug} tunnels are not in the model but for the cuttings at their two ends, and \
             are drawn from the one to the other; where they run and how deep is a guess"
        ));
    }

    /// The line from one end to the other, leaving and arriving as the roads do.
    fn under(from: &End, to: &End, mouth: f64) -> Option<Curve3> {
        let (start, end) = (from.beyond(mouth), to.beyond(mouth));
        let length = apart(start, end);
        let count = (length / 8.0).ceil().max(2.0) as usize;
        let points = (0..=count).map(|index| {
            let t = index as f64 / count as f64;
            let (t2, t3) = (t * t, t * t * t);
            let (h0, h1) = (2.0 * t3 - 3.0 * t2 + 1.0, t3 - 2.0 * t2 + t);
            let (h2, h3) = (3.0 * t2 - 2.0 * t3, t3 - t2);
            let plan = |axis: usize| {
                h0 * start[axis] + h1 * length * from.out[axis] + h2 * end[axis]
                    - h3 * length * to.out[axis]
            };
            Point3::new(plan(0), plan(1), from.at.z + (to.at.z - from.at.z) * t)
        });
        Curve3::polyline(points.collect::<Vec<_>>()).ok()
    }

    /// A road's lanes without its footways, and the places of its driving ones.
    fn bare(like: &Planned) -> Option<(Vec<LaneSpec>, [Vec<usize>; 2])> {
        let all = &like.spec.cross_sections.first()?.lanes;
        let kept: Vec<usize> = (0..all.len())
            .filter(|&lane| all[lane].lane_type != LaneType::Sidewalk)
            .collect();
        let place = |lane: &usize| kept.iter().position(|held| held == lane);
        let driving = [0, 1].map(|way| {
            like.lanes[way]
                .iter()
                .filter_map(place)
                .collect::<Vec<usize>>()
        });
        Some((
            kept.iter().map(|&lane| all[lane].clone()).collect(),
            driving,
        ))
    }
}
