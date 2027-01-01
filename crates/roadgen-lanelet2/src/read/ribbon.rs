//! The shape of a strip as a road: a reference line, and where every edge of the
//! cross-section stands off it.
//!
//! A road's cross-section is square to its reference line, and two roads meet only
//! where their last cross-sections are the same line across the ground. Lanelets
//! promise less: they share the two vertices of a cut, which need not be square to
//! anything, nor in line with the next lane's. So the cut is decided first, once
//! for every road that meets there (a [`Cut`]): square to the way they all run, and
//! each road's reference line is drawn to arrive square to it. The vertices of the
//! cut are moved onto it along the road, which is the approximation: a lane ends a
//! little sooner or later than it did, and stands exactly where it did across.

use std::collections::{BTreeMap, BTreeSet};

use roadgen_core::geometry::{
    Bezier3, Curve3, Frame3, LaneHeight, Point3, Poly3Profile, Polyline3, Sample, SamplingConfig,
    Taper, UnitVector3, Vector3, WidthProfile,
};
use roadgen_core::units::PositiveWidth;
use roadgen_core::validation::IMPORTED_POSITION_TOLERANCE;
use roadgen_core::GeometryError;

/// The narrowest a lane is held at, metres; see the same constant of the
/// OpenDRIVE reader.
const MIN_WIDTH: f64 = 1e-3;
/// How far a vertex of the map may stand from where the map means it, metres: the
/// centimetre a map read from a file is held to. The reference line passes no
/// further than this from a vertex it leaves out.
const SOURCE_PRECISION: f64 = IMPORTED_POSITION_TOLERANCE;
/// How far a width may be from the straight run between two knots, metres.
const WIDTH_TOLERANCE: f64 = 5e-3;
/// How far a roll may be from the straight run between two knots, radians.
const ROLL_TOLERANCE: f64 = 1e-3;
/// How far an edge may stand off the road's plane before its lane is lifted to
/// it, metres, and how far a lift may be from the straight run between two knots.
const LIFT_TOLERANCE: f64 = 1e-2;
/// The steepest roll that is read as the road's rather than as a slip in a height:
/// a little under the steepest bank the IR holds (`MAX_SUPERELEVATION` of
/// `roadgen_core::validation`, 45°), so that the profile fitted through the rolls
/// stays inside it. A high-banked oval's curves are banked at 30° and more; a cap
/// at what a public road is banked at (some 10°) laid them nearly flat.
pub(crate) const MAX_ROLL: f64 = std::f64::consts::FRAC_PI_4 - 0.05;

/// The line across the ground roads meet at.
#[derive(Debug, Clone, Copy)]
pub struct Cut {
    pub at: Point3,
    /// Square to the cut, along one of the roads.
    pub tangent: UnitVector3,
    /// The cut's own direction, to the left of `tangent`, banked as the vertices are.
    pub left: Vector3,
    pub roll: f64,
}

impl Cut {
    /// The cut through the middle of these vertices, square to roads that run along
    /// `heading` and climb at `grade` that way.
    pub fn through(points: &[Point3], heading: Vector3, grade: f64) -> Result<Self, GeometryError> {
        let count = points.len() as f64;
        let mean = points
            .iter()
            .fold(Vector3::ZERO, |sum, p| sum + p.to_vector())
            * (1.0 / count);
        let middle = Point3::new(mean.x, mean.y, mean.z);
        let across = Vector3::new(-heading.y, heading.x, 0.0).normalize()?.get();
        let (mut spread, mut climb) = (0.0, 0.0);
        for &point in points {
            let d = point - middle;
            let t = d.x * across.x + d.y * across.y;
            spread += t * t;
            climb += t * d.z;
        }
        // A cut less than a metre across says nothing about how the road is banked.
        let roll = if spread > 0.25 {
            (climb / spread).atan().clamp(-MAX_ROLL, MAX_ROLL)
        } else {
            0.0
        };
        let tangent = Vector3::new(across.y, -across.x, grade).normalize()?;
        let left = Frame3::from_tangent(middle, tangent)?
            .banked(roll)
            .left
            .get();
        Ok(Cut {
            at: middle,
            tangent,
            left,
            roll,
        })
    }

    /// How far along the cut a vertex stands, metres to the left.
    pub fn locate(&self, point: Point3) -> f64 {
        let d = point - self.at;
        let plan = self.left.horizontal_norm();
        let (x, y) = (self.left.x / plan, self.left.y / plan);
        (d.x * x + d.y * y) / plan
    }

    /// How far beyond the cut a point is, the way its road runs, metres.
    pub fn ahead(&self, point: Point3) -> f64 {
        let d = point - self.at;
        let tangent = self.tangent.get();
        (d.x * tangent.x + d.y * tangent.y) / tangent.horizontal_norm()
    }

    pub fn point(&self, along: f64) -> Point3 {
        self.at + self.left * along
    }

    /// The same cut for a road heading the other way.
    pub fn turned(&self) -> Cut {
        Cut {
            tangent: self.tangent.reversed(),
            left: -self.left,
            roll: -self.roll,
            ..*self
        }
    }
}

/// A strip laid out along its reference line.
#[derive(Debug, Clone)]
pub struct Ribbon {
    pub reference: Curve3,
    pub length: f64,
    /// Where the reference edge stands off the reference line, to the left.
    pub lane_offset: Poly3Profile,
    /// Where the offsets are known, from zero to `length`.
    pub stations: Vec<f64>,
    /// `offsets[e][k]`: how far edge `e` stands to the left at `stations[k]`.
    pub offsets: Vec<Vec<f64>>,
    pub rolls: Vec<f64>,
    /// `lifts[e][k]`: how far edge `e` stands off the road's plane at `stations[k]`,
    /// along the plane's normal. The plane is through the outer edges, so where the
    /// bank steepens or eases across the road the edges inside stand off it.
    pub lifts: Vec<Vec<f64>>,
    /// Pieces cut off the start and the end, for connectors to stand on: the same
    /// line and the same edges, the first or the last metre of them.
    pub start_stub: Option<Box<Ribbon>>,
    pub end_stub: Option<Box<Ribbon>>,
}

/// Lays a strip out between two cuts.
///
/// `stubs` is how much to cut off each end, zero for nothing.
///
/// The reference line is drawn along the reference edge, but it is not that edge:
/// it is a line every edge can be measured off without running backwards, and
/// every edge, the reference edge too, is measured off it where it crosses it. An
/// edge `t` to the left of a line that bends left at curvature `κ` runs forwards
/// while `1 − κt > 0`, and backwards (a fold OpenDRIVE draws as a loop) past it.
/// So the line is held to that wherever the edges are:
///
/// - its vertices are far enough apart that the centimetre a vertex is known to
///   cannot bend it that tight ([`spacing`]);
/// - it turns square to each cut over as long as the turn needs ([`Ease`]);
/// - and where it still bends too tight for an edge, which is where the map's own
///   corner is sharper than the lanes inside it can follow, it lets go of the
///   vertices there and rounds the corner wider, or moves a vertex towards the
///   edge and cuts inside the corner, for as long as each change leaves the edges
///   folding less.
///
/// Where the line keeps to the edge, the edge is taken to be on it: the two are
/// apart by no more than the map is exact to. Elsewhere the edge stands off it as
/// far as it is measured to, which is the road's lane offset. Every edge is still
/// drawn where the map has it, the corners too; only the line they are measured
/// off is fairer than the edge it is drawn along.
pub fn lay_out(
    edges: &[Vec<Point3>],
    reference: usize,
    cuts: [&Cut; 2],
    stubs: [bool; 2],
    config: SamplingConfig,
) -> Result<Ribbon, GeometryError> {
    let along: Vec<[f64; 2]> = edges
        .iter()
        .map(|edge| {
            [
                cuts[0].locate(edge[0]),
                cuts[1].locate(edge[edge.len() - 1]),
            ]
        })
        .collect();
    // The line is drawn along the reference edge, or where the lanes fold off any
    // line drawn along that, along whichever edge they fold least off: an edge on
    // the outside of a turn is no further off a line along the inside edge than
    // the road is wide, and it runs forwards at any bend (`1 − κt > 1` for `t` on
    // the outside). The reference edge stays the road's, standing off the line in
    // its lane offset.
    let drawn_along =
        |drawn: usize, mending: bool| -> Result<(Vec<[Point3; 4]>, f64), GeometryError> {
            // On the cut where the edge the line is drawn along meets it, at that
            // edge's own height: the cut's plane is through all its vertices, and where
            // the bank is not one plane across it passes above or below this one. The other edges are lifted to their
            // own vertices, so the roads that meet at the cut still meet without a step.
            let ends = [0, 1].map(|side| {
                let vertex = if side == 0 {
                    edges[drawn][0]
                } else {
                    edges[drawn][edges[drawn].len() - 1]
                };
                let on_cut = cuts[side].point(along[drawn][side]);
                Point3::new(on_cut.x, on_cut.y, vertex.z)
            });
            // How far each edge stands to the left of the edge the line is drawn along along each cut.
            let across: [Vec<f64>; 2] = [0, 1].map(|side| {
                along
                    .iter()
                    .map(|edge| edge[side] - along[drawn][side])
                    .collect()
            });
            let reach = across
                .iter()
                .flatten()
                .fold(widest_offset(edges, drawn), |most, t| most.max(t.abs()));
            let draw = |vertices: &[Point3]| -> Result<(Vec<[Point3; 4]>, Laid), GeometryError> {
                let tangents = tangents(vertices, cuts)?;
                let controls = vertices
                    .windows(2)
                    .zip(tangents.windows(2))
                    .map(|(points, directions)| {
                        Bezier3::hermite(points[0], directions[0], points[1], directions[1], config)
                            .map(|curve| *curve.control())
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                let laid = measure(edges, reference, drawn, &controls, cuts, &along, config)?;
                Ok((controls, laid))
            };
            let mut vertices = thinned(&edges[drawn], ends, cuts, &across, reach, config)?;
            let (mut controls, mut laid) = draw(&vertices)?;
            // Each round changes a vertex or gives up, and a line that needs more changes
            // than it has vertices is not going to be mended by them.
            for _ in 0..if mending { vertices.len() } else { 0 } {
                let excess = laid.excess(&controls);
                if excess <= 0.0 {
                    break;
                }
                // Where an edge still stands past the radius the line bends at towards it,
                // the line is changed there, and the first change that leaves the edges
                // folding less is kept. It lets go of the vertices there and rounds the
                // corner wider: of the two each folding piece runs between, the one nearer
                // the fold, unless that is an end; failing that, every vertex within a
                // window about a fold, the window doubling from the vertices' spacing, as a
                // corner needs a turn about as long as the lanes inside it are wide.
                let last = vertices.len() - 1;
                let folds = laid.folds(&controls);
                let loose: BTreeSet<usize> = folds
                    .iter()
                    .filter_map(|fold| {
                        let order = if fold.t < 0.5 {
                            [fold.piece, fold.piece + 1]
                        } else {
                            [fold.piece + 1, fold.piece]
                        };
                        order
                            .into_iter()
                            .find(|&vertex| 0 < vertex && vertex < last)
                    })
                    .collect();
                let mut run = vec![0.0];
                for pair in vertices.windows(2) {
                    run.push(run[run.len() - 1] + pair[0].horizontal_distance_to(pair[1]));
                }
                let without = |drop: &BTreeSet<usize>| -> Vec<Point3> {
                    vertices
                        .iter()
                        .enumerate()
                        .filter(|(index, _)| !drop.contains(index))
                        .map(|(_, &vertex)| vertex)
                        .collect()
                };
                let mut tries: Vec<Vec<Point3>> = vec![without(&loose)];
                let directions = tangents(&vertices, cuts)?;
                let mut worst_first = folds.clone();
                worst_first.sort_by(|a, b| b.past.total_cmp(&a.past));
                for fold in &worst_first {
                    let at = run[fold.piece] + fold.t * (run[fold.piece + 1] - run[fold.piece]);
                    let mut window = spacing(reach);
                    while window < 2.0 * run[last] {
                        let near: BTreeSet<usize> = (1..last)
                            .filter(|&vertex| (run[vertex] - at).abs() <= window)
                            .collect();
                        tries.push(without(&near));
                        window *= 2.0;
                    }
                    // Or the vertex nearer the fold moves towards the edge that folds, by as
                    // far as that edge stands past the radius the line bends at (`t − 1/κ`),
                    // and no less than the map is exact to: square to the line within the
                    // strip, where the line then cuts inside the map's corner, and along the
                    // cut at an end, where the line then meets the cut further in and turns
                    // less. The drawn edge stands off the line there as far as it is
                    // measured to, in the road's lane offset.
                    let past = fold.offset - 1.0 / fold.bend;
                    let shift = past.signum() * past.abs().max(SOURCE_PRECISION);
                    let vertex = if fold.t < 0.5 {
                        fold.piece
                    } else {
                        fold.piece + 1
                    };
                    let across = if vertex == 0 || vertex == last {
                        let cut = cuts[usize::from(vertex == last)];
                        cut.left * (1.0 / cut.left.horizontal_norm())
                    } else {
                        let way = directions[vertex].get();
                        let plan = way.horizontal_norm();
                        Vector3::new(-way.y / plan, way.x / plan, 0.0)
                    };
                    let mut moved = vertices.clone();
                    moved[vertex] = vertices[vertex] + across * shift;
                    tries.push(moved);
                }
                tries.dedup();
                let mut eased = None;
                for fewer in tries.into_iter().filter(|fewer| *fewer != vertices) {
                    let (again, measured) = draw(&fewer)?;
                    if measured.excess(&again) < excess {
                        eased = Some((fewer, again, measured));
                        break;
                    }
                }
                let Some((fewer, again, measured)) = eased else {
                    break;
                };
                (vertices, controls, laid) = (fewer, again, measured);
            }
            let excess = laid.excess(&controls);
            Ok((controls, excess))
        };
    // The edges are tried in order of how little the lanes fold off a line drawn
    // along each as it is, the reference edge first of those they fold no more
    // off, and the first the line can be mended along until none folds is kept:
    // a line that keeps to an edge puts every edge where the map has it, and one
    // mended away from the edges measures them off a line further from them.
    let mut order: Vec<(f64, usize)> = (0..edges.len())
        .map(|edge| drawn_along(edge, false).map(|(_, excess)| (excess, edge)))
        .collect::<Result<_, GeometryError>>()?;
    order.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| (a.1 != reference).cmp(&(b.1 != reference)))
    });
    let mut best: Option<(Vec<[Point3; 4]>, f64, usize)> = None;
    for &(_, edge) in &order {
        let (controls, excess) = drawn_along(edge, true)?;
        if best.as_ref().is_none_or(|held| excess < held.1) {
            best = Some((controls, excess, edge));
        }
        if excess <= 0.0 {
            break;
        }
    }
    let (mut controls, _, drawn) = best.expect("a strip has edges");
    // The stubs are cut off the line as it is drawn, not drawn to: a vertex the line
    // had to pass through a metre from each end was a turn the line had to make
    // there.
    let whole: f64 = controls
        .iter()
        .map(|&control| piece(control, config).map(|curve| curve.horizontal_length()))
        .sum::<Result<f64, _>>()?;
    let stub = STUB.min(whole / 4.0);
    let from = if stubs[0] {
        split_at(&mut controls, stub, config)?
    } else {
        0
    };
    let to = if stubs[1] {
        split_at(&mut controls, whole - stub, config)?
    } else {
        controls.len()
    };
    let laid = measure(edges, reference, drawn, &controls, cuts, &along, config)?;
    let pieces: Vec<Curve3> = controls
        .iter()
        .map(|&control| piece(control, config).map(Curve3::Bezier))
        .collect::<Result<_, _>>()?;

    let Laid {
        stations,
        mut offsets,
        lifts,
        rolls,
        ..
    } = laid;
    let last = stations.len() - 1;

    // Where the reference edge stands off the line, to what the two are known to:
    // the line passes within `δ` of the vertices it was drawn through, or of the
    // straight run between them ([`flattened`]), and those are within `δ` of where
    // the map means them, so an edge `2δ` off the line is on it. That is where it
    // is taken to stand, so that the lanes beside it are as wide as they are
    // measured to be; and it is one profile along the whole line, so the road and
    // the stubs cut off it meet.
    let on_the_line = 2.0 * SOURCE_PRECISION;
    let knots = if offsets[reference]
        .iter()
        .all(|offset| offset.abs() <= on_the_line)
    {
        Vec::new()
    } else {
        simplified(&stations, &offsets[reference], on_the_line)
    };
    let standing = Poly3Profile::piecewise_linear(knots.iter().copied())?;
    for (offset, station) in offsets[reference].iter_mut().zip(&stations) {
        *offset = standing.evaluate(*station);
    }

    // The stations the stubs end at, which are joints between pieces and so are
    // stations already.
    let joint = |index: usize| -> Result<f64, GeometryError> {
        pieces[..index].iter().map(Curve3::horizontal_length).sum()
    };
    let nearest = |station: f64| {
        stations
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - station).abs().total_cmp(&(b.1 - station).abs()))
            .map_or(0, |(index, _)| index)
    };
    let (first, final_) = (nearest(joint(from)?), nearest(joint(to)?));
    // The part of the line from piece `pieces.start` and station `kept.start` on.
    let part = |pieces_of: std::ops::Range<usize>,
                kept: std::ops::RangeInclusive<usize>|
     -> Result<Ribbon, GeometryError> {
        let reference = Curve3::composite(pieces[pieces_of].iter().cloned())?;
        let length = reference.horizontal_length()?;
        let (begin, finish) = (stations[*kept.start()], stations[*kept.end()]);
        let mut along: Vec<f64> = stations[kept.clone()].iter().map(|s| s - begin).collect();
        along[0] = 0.0;
        *along.last_mut().expect("a road has two ends") = length;
        let lane_offset = if knots.is_empty() {
            Poly3Profile::default()
        } else {
            Poly3Profile::piecewise_linear(
                std::iter::once((0.0, standing.evaluate(begin)))
                    .chain(
                        knots
                            .iter()
                            .filter(|(station, _)| begin < *station && *station < finish)
                            .map(|(station, value)| (station - begin, *value)),
                    )
                    .chain(std::iter::once((length, standing.evaluate(finish)))),
            )?
        };
        let cut = |values: &Vec<f64>| values[kept.clone()].to_vec();
        Ok(Ribbon {
            reference,
            length,
            lane_offset,
            stations: along,
            offsets: offsets.iter().map(cut).collect(),
            rolls: cut(&rolls),
            lifts: lifts.iter().map(cut).collect(),
            start_stub: None,
            end_stub: None,
        })
    };
    let mut road = part(from..to, first..=final_)?;
    road.start_stub = (from > 0)
        .then(|| part(0..from, 0..=first).map(Box::new))
        .transpose()?;
    road.end_stub = (to < pieces.len())
        .then(|| part(to..pieces.len(), final_..=last).map(Box::new))
        .transpose()?;
    Ok(road)
}

/// Where an edge stands past the radius the reference line bends at towards it.
#[derive(Debug, Clone, Copy)]
struct Fold {
    /// The piece of the line, and where along it, `0..=1`.
    piece: usize,
    t: f64,
    /// `κt − 1`.
    past: f64,
    /// How much of the line this stands for, metres.
    run: f64,
    /// The line's curvature there, positive to the left.
    bend: f64,
    /// The offset of the edge that folds, to the left.
    offset: f64,
}

/// A strip measured off a reference line: at each of the line's samples, where
/// each edge stands across it, how high, and how the road is banked.
struct Laid {
    samples: Vec<Sample>,
    /// The piece each sample is on, and where along it, `0..=1`.
    on: Vec<(usize, f64)>,
    stations: Vec<f64>,
    offsets: Vec<Vec<f64>>,
    lifts: Vec<Vec<f64>>,
    rolls: Vec<f64>,
}

impl Laid {
    /// How far past folding the edges are, `κt − 1` where it is positive: at every
    /// sample, and every centimetre between ([`SOURCE_PRECISION`], as finely as the
    /// map is drawn), where the edges are taken to stand on the straight run
    /// between two samples, as a lane's width is. The piece, where along it, and by
    /// how much, for each.
    fn beyond(&self, controls: &[[Point3; 4]]) -> Vec<Fold> {
        let mut found = Vec::new();
        let mut check = |piece: usize, t: f64, offsets: &mut dyn Iterator<Item = f64>, run: f64| {
            let bend = plan_curvature(&controls[piece], t);
            let (most, offset) = offsets.map(|offset| (bend * offset, offset)).fold(
                (f64::MIN, 0.0),
                |held, next| {
                    if next.0 > held.0 {
                        next
                    } else {
                        held
                    }
                },
            );
            if most >= 1.0 {
                found.push(Fold {
                    piece,
                    t,
                    past: most - 1.0,
                    run,
                    bend,
                    offset,
                });
            }
        };
        let (first, last) = (0, self.samples.len() - 1);
        check(
            self.on[first].0,
            self.on[first].1,
            &mut self.offsets.iter().map(|edge| edge[first]),
            0.0,
        );
        for index in first..last {
            // A joint is the last sample of the piece before it, and the start of the
            // piece after it, which the run from it is on.
            let ((before, at), (piece, to)) = (self.on[index], self.on[index + 1]);
            let from = if before == piece { at } else { 0.0 };
            let run = self.stations[index + 1] - self.stations[index];
            let steps = (run / SOURCE_PRECISION).ceil().max(1.0) as usize;
            for step in 1..=steps {
                let share = step as f64 / steps as f64;
                check(
                    piece,
                    from + share * (to - from),
                    &mut self
                        .offsets
                        .iter()
                        .map(|edge| edge[index] + share * (edge[index + 1] - edge[index])),
                    run / steps as f64,
                );
            }
        }
        found
    }

    /// The worst fold on each piece of the line that bends tighter than an edge
    /// stands off it, towards it (`1 − κt ≤ 0`).
    fn folds(&self, controls: &[[Point3; 4]]) -> Vec<Fold> {
        let mut worst: BTreeMap<usize, Fold> = BTreeMap::new();
        for fold in self.beyond(controls) {
            if worst
                .get(&fold.piece)
                .is_none_or(|held| fold.past > held.past)
            {
                worst.insert(fold.piece, fold);
            }
        }
        worst.into_values().collect()
    }

    /// How much the edges fold in all: `κt − 1` past folding, along the line.
    /// Zero for a line no edge folds off, and at the least a sliver for one that
    /// only just does.
    fn excess(&self, controls: &[[Point3; 4]]) -> f64 {
        self.beyond(controls)
            .into_iter()
            .map(|fold| fold.past * fold.run + f64::MIN_POSITIVE)
            .sum()
    }
}

/// Every edge measured off the line the pieces `controls` make, which is drawn
/// along edge `drawn` and carries its height; edge `reference` is the one the
/// others keep their order outwards from.
fn measure(
    edges: &[Vec<Point3>],
    reference: usize,
    drawn: usize,
    controls: &[[Point3; 4]],
    cuts: [&Cut; 2],
    along: &[[f64; 2]],
    config: SamplingConfig,
) -> Result<Laid, GeometryError> {
    let pieces: Vec<Bezier3> = controls
        .iter()
        .map(|&control| piece(control, config))
        .collect::<Result<_, _>>()?;
    // The composite's samples are each piece's, its first but for the first piece
    // left out, at even steps of the piece's parameter.
    let on: Vec<(usize, f64)> = pieces
        .iter()
        .enumerate()
        .flat_map(|(index, curve)| {
            let steps = curve.segments();
            (usize::from(index > 0)..=steps).map(move |step| (index, step as f64 / steps as f64))
        })
        .collect();
    let whole = Curve3::composite(pieces.into_iter().map(Curve3::Bezier))?;
    let samples = whole.samples(config)?;
    debug_assert_eq!(samples.len(), on.len());
    // Where the line meets each cut, which is where the reference edge does unless
    // the line was moved along the cut to clear a fold.
    let on_cut = [
        cuts[0].locate(controls[0][0]),
        cuts[1].locate(controls[controls.len() - 1][3]),
    ];

    let mut stations = Vec::with_capacity(samples.len());
    let mut offsets = vec![Vec::with_capacity(samples.len()); edges.len()];
    let mut lifts = vec![Vec::with_capacity(samples.len()); edges.len()];
    let mut rolls = Vec::with_capacity(samples.len());
    let last = samples.len() - 1;
    let mut roll = cuts[0].roll;
    for (index, sample) in samples.iter().enumerate() {
        // Each edge's offset across the banked plane, and its height; and the
        // height of the reference line, which the plane goes through.
        let base = if index == 0 {
            controls[0][0].z
        } else if index == last {
            controls[controls.len() - 1][3].z
        } else {
            sample.point.z
        };
        let (here, heights): (Vec<f64>, Vec<f64>) = if index == 0 || index == last {
            let side = usize::from(index == last);
            roll = cuts[side].roll;
            along
                .iter()
                .zip(edges)
                .map(|(edge, line)| {
                    let vertex = if side == 0 {
                        line[0]
                    } else {
                        line[line.len() - 1]
                    };
                    (edge[side] - on_cut[side], vertex.z)
                })
                .unzip()
        } else {
            let left = sample.frame()?.left.get();
            // The reference edge too: the line is drawn along it, not on it.
            let crossed: Vec<(f64, f64)> = edges
                .iter()
                .enumerate()
                .map(|(edge, line)| {
                    let expected = offsets[edge].last().copied().unwrap_or(0.0);
                    crossing(line, sample.point, left, expected)
                })
                .collect();
            let (first, final_) = (crossed[0], crossed[crossed.len() - 1]);
            if first.0 - final_.0 > 1.0 {
                roll = ((first.1 - final_.1) / (first.0 - final_.0))
                    .atan()
                    .clamp(-MAX_ROLL, MAX_ROLL);
            }
            crossed
                .iter()
                .map(|(offset, z)| (offset / roll.cos(), *z))
                .unzip()
        };
        // Off the plane through the reference line at this roll, along its normal,
        // as far as the edge the line is drawn along (`drawn`) is not: the surface keeps to the line, as
        // it did before lanes were lifted, where the line runs a little above or
        // below the edge's own vertices (a grade that changes at a joint, a
        // crest), and a bank that is one plane across lifts no lane.
        let (sin, cos) = roll.sin_cos();
        let off_plane = |offset: f64, z: f64| (z - base - offset * sin) * cos;
        let own = off_plane(here[drawn], heights[drawn]);
        let mut moved = Vec::with_capacity(here.len());
        for (edge, (offset, z)) in here.iter().zip(&heights).enumerate() {
            let lift = off_plane(*offset, *z) - own;
            lifts[edge].push(lift);
            // A lift along the banked normal also moves the edge across, by
            // `lift * sin(roll)` in plan: it is put back where it stands.
            moved.push(offset + lift * sin / cos);
        }
        // Outwards from the reference, no edge crosses the one inside it.
        let mut held = moved;
        for edge in (0..reference).rev() {
            held[edge] = held[edge].max(held[edge + 1] + MIN_WIDTH);
        }
        for edge in reference + 1..held.len() {
            held[edge] = held[edge].min(held[edge - 1] - MIN_WIDTH);
        }
        stations.push(sample.station);
        rolls.push(roll);
        for (edge, offset) in held.into_iter().enumerate() {
            offsets[edge].push(offset);
        }
    }
    Ok(Laid {
        samples,
        on,
        stations,
        offsets,
        lifts,
        rolls,
    })
}

/// A piece of the reference line, drawn with as many segments as its length and
/// its turn ask for.
///
/// A real line has a piece every few metres, so the least a piece is drawn with is
/// what its length and its turn ask for, not the builder's eight.
fn piece(control: [Point3; 4], config: SamplingConfig) -> Result<Bezier3, GeometryError> {
    let curve = Bezier3::new(control, config)?;
    let turn = match (
        (control[1] - control[0]).normalize(),
        (control[3] - control[2]).normalize(),
    ) {
        (Ok(leaving), Ok(arriving)) => leaving.dot(arriving).clamp(-1.0, 1.0).acos(),
        _ => 0.0,
    };
    let segments = config
        .segments_for(curve.horizontal_length())
        .max((turn / 5.0_f64.to_radians()).ceil() as usize);
    Bezier3::with_segments(control, segments)
}

/// The curvature in plan of the cubic with these control points at `t`, positive
/// turning left.
fn plan_curvature(control: &[Point3; 4], t: f64) -> f64 {
    let [a, b, c, d] = *control;
    let u = 1.0 - t;
    let speed = (b - a) * (3.0 * u * u) + (c - b) * (6.0 * u * t) + (d - c) * (3.0 * t * t);
    let turn = ((c - b) - (b - a)) * (6.0 * u) + ((d - c) - (c - b)) * (6.0 * t);
    let squared = speed.x * speed.x + speed.y * speed.y;
    if squared <= 0.0 {
        return 0.0;
    }
    (speed.x * turn.y - speed.y * turn.x) / (squared * squared.sqrt())
}

/// The two halves of a cubic cut at `t`, by de Casteljau.
fn halves(control: [Point3; 4], t: f64) -> [[Point3; 4]; 2] {
    let [a, b, c, d] = control;
    let (ab, bc, cd) = (a.lerp(b, t), b.lerp(c, t), c.lerp(d, t));
    let (abc, bcd) = (ab.lerp(bc, t), bc.lerp(cd, t));
    let middle = abc.lerp(bcd, t);
    [[a, ab, abc, middle], [middle, bcd, cd, d]]
}

/// Cuts the line the pieces make at `station`, and says which joint is there.
fn split_at(
    controls: &mut Vec<[Point3; 4]>,
    station: f64,
    config: SamplingConfig,
) -> Result<usize, GeometryError> {
    let mut start = 0.0;
    for index in 0..controls.len() {
        let length = piece(controls[index], config)?.horizontal_length();
        let within = station - start;
        if within < length {
            if within <= Polyline3::MIN_SEGMENT {
                return Ok(index);
            }
            if length - within <= Polyline3::MIN_SEGMENT {
                return Ok(index + 1);
            }
            // The parameter the station is at, by halving: a cubic's length up to a
            // parameter has no closed form.
            let (mut low, mut high) = (0.0, 1.0);
            while high - low > f64::EPSILON {
                let middle = (low + high) / 2.0;
                let [before, _] = halves(controls[index], middle);
                if piece(before, config)?.horizontal_length() < within {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            let [before, after] = halves(controls[index], (low + high) / 2.0);
            controls.splice(index..=index, [before, after]);
            return Ok(index + 1);
        }
        start += length;
    }
    Ok(controls.len())
}

/// The longest piece a connector is given to stand on, metres; a short road gives
/// a quarter of itself.
const STUB: f64 = 1.0;

/// How far from an end a vertex can be and still have been passed by it, metres. A
/// road that loops back crosses the line of its own end a long way off, and is not
/// past it there.
const PAST_THE_END: f64 = 30.0;
/// How long a straight run is before the bends at its ends are kept to its ends.
const LONG_RUN: f64 = 6.0;
/// How far from its end such a run starts to bend.
const EASE: f64 = 2.0;

/// The line with the vertices that say nothing left out.
fn flattened(path: &[Point3]) -> Vec<Point3> {
    let last = path.len() - 1;
    let mut keep = vec![false; path.len()];
    (keep[0], keep[last]) = (true, true);
    let mut spans = vec![(0, last)];
    while let Some((from, to)) = spans.pop() {
        let chord = path[to] - path[from];
        let squared = chord.dot(chord);
        let worst = (from + 1..to)
            .map(|index| {
                let d = path[index] - path[from];
                let share = if squared > 0.0 {
                    (d.dot(chord) / squared).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (index, (d - chord * share).norm())
            })
            .max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((index, error)) = worst {
            if error > SOURCE_PRECISION {
                keep[index] = true;
                spans.push((from, index));
                spans.push((index, to));
            }
        }
    }
    (0..=last).filter(|&i| keep[i]).map(|i| path[i]).collect()
}

/// The line with a vertex near each end of every long straight run, so that the bend
/// at a vertex is rounded there and does not bow the whole run.
fn eased(path: &[Point3]) -> Vec<Point3> {
    let mut eased = vec![path[0]];
    for pair in path.windows(2) {
        let run = pair[0].horizontal_distance_to(pair[1]);
        if run > LONG_RUN {
            eased.push(pair[0].lerp(pair[1], EASE / run));
            eased.push(pair[0].lerp(pair[1], 1.0 - EASE / run));
        }
        eased.push(pair[1]);
    }
    eased
}

/// The reference line's vertices with its ends moved onto the cuts, the ones too
/// close together left out, and one where the line starts to turn square to each
/// cut.
fn thinned(
    line: &[Point3],
    ends: [Point3; 2],
    cuts: [&Cut; 2],
    across: &[Vec<f64>; 2],
    reach: f64,
    config: SamplingConfig,
) -> Result<Vec<Point3>, GeometryError> {
    let mut path = vec![ends[0]];
    // A skewed end is moved along the road, and the vertices it is moved past go.
    path.extend(line[1..line.len() - 1].iter().filter(|&&point| {
        cuts[0].ahead(point) > 0.0 && cuts[1].ahead(point) < 0.0
            || point
                .horizontal_distance_to(ends[0])
                .min(point.horizontal_distance_to(ends[1]))
                > PAST_THE_END
    }));
    path.push(ends[1]);
    // How far the line runs from each cut to the first of the edge's own vertices,
    // where the edge's end was moved onto the cut: that run is the cut's, not the
    // edge's, and the edge's own way starts past it.
    let moved = [0, 1].map(|side| {
        let (vertex, next) = if side == 0 {
            (line[0], path[1])
        } else {
            (line[line.len() - 1], path[path.len() - 2])
        };
        let shifted = cuts[side].ahead(vertex).abs() > SOURCE_PRECISION;
        if shifted && path.len() > 2 {
            ends[side].horizontal_distance_to(next)
        } else {
            0.0
        }
    });
    let path = eased(&flattened(&path));
    let mut run = vec![0.0];
    for pair in path.windows(2) {
        run.push(run[run.len() - 1] + pair[0].horizontal_distance_to(pair[1]));
    }
    let length = run[run.len() - 1];
    if length < 1e-2 {
        return Err(GeometryError::NoHorizontalExtent);
    }
    let at = |station: f64| {
        let station = station.clamp(0.0, length);
        let index = run
            .partition_point(|&s| s <= station)
            .clamp(1, run.len() - 1);
        let span = run[index] - run[index - 1];
        let share = if span > 0.0 {
            (station - run[index - 1]) / span
        } else {
            0.0
        };
        path[index - 1].lerp(path[index], share)
    };
    let spacing = spacing(reach).min(length / 4.0);
    let eases = [0, 1].map(|side| {
        let ease = Ease {
            length,
            side,
            cut: cuts[side],
            across: &across[side],
            spacing,
            moved: moved[side],
        };
        ease.turning(&at, config)
    });
    let (leave, arrive) = (eases[0], length - eases[1]);
    // The two ease in from the ends no closer than the vertices may be; where the
    // strip is too short for both, the line turns once, halfway.
    let mut fixed = if arrive - leave < spacing {
        vec![0.0, (leave + arrive) / 2.0, length]
    } else {
        vec![0.0, leave, arrive, length]
    };
    let inner = (fixed[1], fixed[fixed.len() - 2]);
    let mut previous = f64::NEG_INFINITY;
    let mut stations = Vec::new();
    for &station in &run[1..run.len() - 1] {
        if station <= inner.0
            || station >= inner.1
            || station - previous < spacing
            || fixed.iter().any(|f| (f - station).abs() < spacing)
        {
            continue;
        }
        stations.push(station);
        previous = station;
    }
    fixed.extend(stations);
    fixed.sort_by(f64::total_cmp);
    Ok(fixed.into_iter().map(at).collect())
}

/// How far apart the reference line's vertices are kept, metres, on a strip whose
/// edges stand up to `reach` off it.
///
/// A vertex is known to [`SOURCE_PRECISION`], `δ`. Two vertices `c` apart, each `δ`
/// off the line the map means and the opposite ways, are joined by a cubic that
/// leaves and arrives along the line's way (the tangents of [`tangents`] never lean
/// against the step between them): its ends bend at `6 · 2δ / c²`. An edge `t` off
/// a line bent at `κ` runs backwards where `κt ≥ 1`, so below `c = √(12 δ t)` the
/// map's own precision can fold the widest edge, and no closer are vertices kept.
/// The Douglas–Peucker tolerance of [`flattened`] is `δ` too, so the vertices that
/// are left are each within it of the line.
fn spacing(reach: f64) -> f64 {
    (12.0 * SOURCE_PRECISION * reach).sqrt()
}

/// The widest any edge stands off the reference edge, metres: as far as any of its
/// vertices is from the reference edge's nearest point.
fn widest_offset(edges: &[Vec<Point3>], reference: usize) -> f64 {
    edges
        .iter()
        .enumerate()
        .filter(|(index, _)| *index != reference)
        .flat_map(|(_, edge)| edge.iter())
        .map(|&vertex| nearest(&edges[reference], vertex).horizontal_distance_to(vertex))
        .fold(0.0, f64::max)
}

/// One end of the reference line, where it turns square to its cut.
struct Ease<'a> {
    /// How long the line is, along the edge.
    length: f64,
    /// `0` the start.
    side: usize,
    cut: &'a Cut,
    /// How far each edge stands to the left along the cut.
    across: &'a [f64],
    /// How far apart the line's vertices are kept.
    spacing: f64,
    /// How far the line runs from the cut before it is on the edge's own vertices.
    moved: f64,
}

impl Ease<'_> {
    /// How far from the cut the line starts to turn square to it, metres: the
    /// least, in steps of the vertices' spacing, over which no edge inside the turn
    /// runs backwards, and no more than half the strip.
    ///
    /// The line leaves the edge at a vertex that far along it, the way the edge runs
    /// there, and arrives at the cut the cut's way, as one cubic whose handles are a
    /// third of its chord. That cubic is drawn, and where it bends at `κ` the edges
    /// inside the bend, which stand up to `t` off it as the cut crosses them, have
    /// to keep going forwards: `(κ + 12 δ / c²) t < 1`, the `12 δ / c²` being what
    /// the vertex it leaves from, known only to `δ`, can bend a chord `c` by
    /// ([`spacing`]). Over a straight edge that arrives askew by `α` the cubic bends
    /// most where it arrives, at `4 sin α / c`, so the length is some `4 t sin α`;
    /// where the edge bends by itself the cubic follows it, and the length is what
    /// the two together need. The line leaves the edge no sooner than past the run
    /// the cut moved its end along.
    fn turning(&self, at: &impl Fn(f64) -> Point3, config: SamplingConfig) -> f64 {
        let most = self.length / 2.0;
        let mut ease = (self.spacing + self.moved).min(most);
        while ease < most && !self.fits(at, ease, config) {
            ease = (ease + self.spacing).min(most);
        }
        ease
    }

    /// Whether the line can turn square to the cut over the last `ease` metres
    /// without an edge inside the turn running backwards.
    fn fits(&self, at: &impl Fn(f64) -> Point3, ease: f64, config: SamplingConfig) -> bool {
        let (left, right) = self
            .across
            .iter()
            .fold((0.0_f64, 0.0_f64), |(left, right), &t| {
                (left.max(t), right.max(-t))
            });
        let length = self.length;
        let (end, leave, beyond) = if self.side == 0 {
            (at(0.0), at(ease), at(ease + self.spacing))
        } else {
            (
                at(length),
                at(length - ease),
                at(length - ease - self.spacing),
            )
        };
        // The way the edge runs at the vertex the line leaves it from: along the
        // short chord to the next vertex in, which is the one `tangents` leans on.
        let way = if self.side == 0 {
            beyond - leave
        } else {
            leave - beyond
        };
        let Ok(way) = way.normalize() else {
            return true;
        };
        let curve = if self.side == 0 {
            Bezier3::hermite(end, self.cut.tangent, leave, way, config)
        } else {
            Bezier3::hermite(leave, way, end, self.cut.tangent, config)
        };
        let Ok(curve) = curve else {
            return true;
        };
        let control = *curve.control();
        let chord = end.horizontal_distance_to(leave);
        let noise = 12.0 * SOURCE_PRECISION / (chord * chord);
        let steps = curve.segments().max(8);
        (0..=steps).all(|step| {
            let bend = plan_curvature(&control, step as f64 / steps as f64);
            let inside = if bend > 0.0 { left } else { right };
            (bend.abs() + noise) * inside < 1.0
        })
    }
}

/// The direction the line runs at each vertex: the cuts' at the ends, and between
/// them the direction of the circle through the vertex and its two neighbours, no
/// steeper than [`monotone_climb`] lets it be.
fn tangents(vertices: &[Point3], cuts: [&Cut; 2]) -> Result<Vec<UnitVector3>, GeometryError> {
    let mut tangents = vec![cuts[0].tangent];
    for triple in vertices.windows(3) {
        let (before, after) = (triple[1] - triple[0], triple[2] - triple[1]);
        let (a, b) = (before.horizontal_norm(), after.horizontal_norm());
        // Each chord weighted by the other's length, each a unit of plan long.
        let direction = (before * (b / a) + after * (a / b)).normalize()?.get();
        let climb = monotone_climb(direction.z, before, after);
        let plan = direction.horizontal_norm();
        let level = (1.0 - climb * climb).sqrt() / plan;
        tangents.push(Vector3::new(direction.x * level, direction.y * level, climb).normalize()?);
    }
    tangents.push(cuts[1].tangent);
    Ok(tangents)
}

/// The climb (the vertical part of a unit tangent) a vertex between the chords
/// `before` and `after` may have, so that neither piece of the line it joins rises
/// above or dips below the vertices at its two ends.
///
/// A piece is a cubic drawn with handles a third of its chord long, so its height
/// along the piece is the cubic Hermite interpolant with end slopes `climb · chord`
/// over a rise of `Δz`. Fritsch and Carlson (1980) showed that interpolant monotone
/// when both end slopes are of the rise's sign and at most three times it: a climb of
/// at most three times the chord's own (`Δz / chord`). Where the two chords climb
/// opposite ways, or one is level, the vertex is the top, the bottom or the end of a
/// level run, and is crossed level. A Lanelet2 map is drawn by hand and measured
/// node by node, and a step between two nodes is not to be followed by a dip or a
/// hump that no node says is there.
fn monotone_climb(climb: f64, before: Vector3, after: Vector3) -> f64 {
    let (rise, fall) = (before.z / before.norm(), after.z / after.norm());
    if rise * fall <= 0.0 {
        return 0.0;
    }
    let most = 3.0 * rise.abs().min(fall.abs());
    climb.clamp(-most, most).copysign(rise)
}

/// Where the line square to a road at `point` crosses an edge: how far to the left,
/// and at what height.
///
/// An edge can be crossed more than once where the road bends; the crossing nearest
/// the last one is the same edge going on. Where the edge starts later than the road
/// or ends sooner, it is taken to go on from there as the road does.
///
/// Where the edge turns tighter than the road, as the inside of a U-turn does, the
/// square can slip past the corner and not cross the edge at all, though the edge
/// goes on both before and after it. Taking an end of the edge then, as for an edge
/// that has stopped, made the lane many metres wide at that one station; the edge
/// is taken to stand off where it did at the last station, and only its height is
/// read, at its point nearest to `point`.
fn crossing(line: &[Point3], point: Point3, left: Vector3, expected: f64) -> (f64, f64) {
    let ahead = |p: Point3| (p.x - point.x) * left.y - (p.y - point.y) * left.x;
    let aside = |p: Point3| (p.x - point.x) * left.x + (p.y - point.y) * left.y;
    let at = nearest(line, point);
    let mut best: Option<(f64, f64)> = None;
    for pair in line.windows(2) {
        let (a, b) = (ahead(pair[0]), ahead(pair[1]));
        if (a > 0.0) == (b > 0.0) {
            continue;
        }
        let at = pair[0].lerp(pair[1], a / (a - b));
        let offset = aside(at);
        if best.is_none_or(|(held, _)| (offset - expected).abs() < (held - expected).abs()) {
            best = Some((offset, at.z));
        }
    }
    let (first, last) = (line[0], line[line.len() - 1]);
    if best.is_none() && at != first && at != last {
        return (expected, at.z);
    }
    best.unwrap_or_else(|| {
        let end = if ahead(first).abs() < ahead(last).abs() {
            first
        } else {
            last
        };
        (aside(end), end.z)
    })
}

/// The point of `line` nearest to `point` in plan.
fn nearest(line: &[Point3], point: Point3) -> Point3 {
    let mut best = (f64::INFINITY, line[0]);
    for pair in line.windows(2) {
        let (dx, dy) = (pair[1].x - pair[0].x, pair[1].y - pair[0].y);
        let squared = dx * dx + dy * dy;
        let share = if squared > 0.0 {
            (((point.x - pair[0].x) * dx + (point.y - pair[0].y) * dy) / squared).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let at = if share <= 0.0 {
            pair[0]
        } else if share >= 1.0 {
            pair[1]
        } else {
            pair[0].lerp(pair[1], share)
        };
        let distance = at.horizontal_distance_to(point);
        if distance < best.0 {
            best = (distance, at);
        }
    }
    best.1
}

impl Ribbon {
    /// The same strip laid out the other way: its line walked backwards, its edges
    /// right to left, its bank the other way.
    pub fn reversed(&self, config: SamplingConfig) -> Result<Ribbon, GeometryError> {
        let backwards = |values: &Vec<f64>, sign: f64| -> Vec<f64> {
            values.iter().rev().map(|value| sign * value).collect()
        };
        // A straight run between each two knots, the last at the end: the same
        // knots from the other end.
        let knots: Vec<(f64, f64)> = self
            .lane_offset
            .pieces()
            .iter()
            .map(|piece| (self.length - piece.station, -piece.a))
            .collect();
        Ok(Ribbon {
            reference: self.reference.reversed(config)?,
            length: self.length,
            lane_offset: if self.lane_offset.is_zero() {
                Poly3Profile::default()
            } else {
                Poly3Profile::piecewise_linear(knots)?
            },
            stations: self
                .stations
                .iter()
                .rev()
                .map(|station| self.length - station)
                .collect(),
            offsets: self
                .offsets
                .iter()
                .rev()
                .map(|edge| backwards(edge, -1.0))
                .collect(),
            rolls: backwards(&self.rolls, -1.0),
            lifts: self
                .lifts
                .iter()
                .rev()
                .map(|edge| backwards(edge, 1.0))
                .collect(),
            start_stub: None,
            end_stub: None,
        })
    }

    /// Where edge `index` stands off the reference line, to the left, to within
    /// what a width is held to.
    pub fn edge(&self, index: usize) -> Result<Poly3Profile, GeometryError> {
        Poly3Profile::piecewise_linear(simplified(
            &self.stations,
            &self.offsets[index],
            WIDTH_TOLERANCE,
        ))
    }

    /// The most there is between edge `index` and the next one to its right, metres.
    pub fn widest(&self, index: usize) -> f64 {
        self.offsets[index]
            .iter()
            .zip(&self.offsets[index + 1])
            .map(|(left, right)| left - right)
            .fold(0.0, f64::max)
    }

    /// The width between edge `index` and the next one to its right.
    pub fn width(&self, index: usize) -> Result<WidthProfile, GeometryError> {
        let widths: Vec<f64> = self.offsets[index]
            .iter()
            .zip(&self.offsets[index + 1])
            .map(|(left, right)| (left - right).max(MIN_WIDTH))
            .collect();
        let knots = simplified(&self.stations, &widths, WIDTH_TOLERANCE)
            .into_iter()
            .map(|(station, width)| {
                (
                    station,
                    PositiveWidth::new(width).expect("held above the floor"),
                )
            });
        WidthProfile::new(knots, Taper::Linear)
    }

    pub fn superelevation(&self) -> Result<Poly3Profile, GeometryError> {
        Poly3Profile::piecewise_linear(simplified(&self.stations, &self.rolls, ROLL_TOLERANCE))
    }

    /// How the lane between edge `index` and the next one to its right stands off
    /// the road's plane: flat where both its edges are on it. `inner_is_left` says
    /// which of its edges is the nearer the reference line.
    pub fn height(&self, index: usize, inner_is_left: bool) -> Result<LaneHeight, GeometryError> {
        let (left, right) = (&self.lifts[index], &self.lifts[index + 1]);
        if left
            .iter()
            .chain(right)
            .all(|lift| lift.abs() <= LIFT_TOLERANCE)
        {
            return Ok(LaneHeight::flat());
        }
        let mut keep: Vec<f64> = simplified(&self.stations, left, LIFT_TOLERANCE)
            .into_iter()
            .chain(simplified(&self.stations, right, LIFT_TOLERANCE))
            .map(|(station, _)| station)
            .collect();
        keep.sort_by(f64::total_cmp);
        keep.dedup();
        LaneHeight::new(keep.into_iter().map(|station| {
            let at = self
                .stations
                .iter()
                .position(|&s| s == station)
                .expect("a knot is a station");
            let (l, r) = (left[at], right[at]);
            if inner_is_left {
                (station, l, r)
            } else {
                (station, r, l)
            }
        }))
    }
}

/// The fewest `(station, value)` knots the straight runs between which stay within
/// `tolerance` of every value. Both ends are always kept.
fn simplified(stations: &[f64], values: &[f64], tolerance: f64) -> Vec<(f64, f64)> {
    let last = stations.len() - 1;
    let mut keep = vec![false; stations.len()];
    (keep[0], keep[last]) = (true, true);
    let mut spans = vec![(0, last)];
    while let Some((from, to)) = spans.pop() {
        let run = stations[to] - stations[from];
        let worst = (from + 1..to)
            .map(|index| {
                let share = if run > 0.0 {
                    (stations[index] - stations[from]) / run
                } else {
                    0.0
                };
                let straight = values[from] + share * (values[to] - values[from]);
                (index, (values[index] - straight).abs())
            })
            .max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((index, error)) = worst {
            if error > tolerance {
                keep[index] = true;
                spans.push((from, index));
                spans.push((index, to));
            }
        }
    }
    (0..=last)
        .filter(|&index| keep[index])
        .map(|index| (stations[index], values[index]))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight strip one lane wide along +x, its two edges with the heights `z`
    /// gives at each metre.
    fn strip(z: impl Fn(f64) -> f64) -> Vec<Vec<Point3>> {
        [3.5, 0.0]
            .iter()
            .map(|&y| {
                (0..=40)
                    .map(|x| x as f64)
                    .map(|x| Point3::new(x, y, z(x)))
                    .collect()
            })
            .collect()
    }

    /// Laid out between cuts square to +x that climb at `grade`.
    fn laid_out(edges: &[Vec<Point3>], grade: f64) -> Ribbon {
        let east = Vector3::new(1.0, 0.0, 0.0);
        let ends = [0, edges[0].len() - 1]
            .map(|at| Cut::through(&[edges[0][at], edges[1][at]], east, grade).expect("a cut"));
        let config = SamplingConfig::new(0.25).unwrap();
        lay_out(edges, 1, [&ends[0], &ends[1]], [false, false], config).expect("laid out")
    }

    #[test]
    fn a_step_between_two_nodes_has_no_dip_before_it_or_hump_after_it() {
        // 0.3 m up between the nodes at 18 m and 19 m, level before and after: the
        // step the Lanelet2 map of Odaiba has at a junction's mouth.
        let edges = strip(|x| if x <= 18.0 { 0.0 } else { 0.3 });
        let ribbon = laid_out(&edges, 0.0);
        let config = SamplingConfig::new(0.05).unwrap();
        for sample in ribbon.reference.samples(config).unwrap() {
            let z = sample.point.z;
            assert!(
                (-1e-9..=0.3 + 1e-9).contains(&z),
                "{z} at {}",
                sample.station
            );
            if sample.station < 18.0 - 1e-6 {
                assert!(z.abs() < 1e-9, "dips to {z} at {}", sample.station);
            }
            if sample.station > 19.0 + 1e-6 {
                assert!((z - 0.3).abs() < 1e-9, "humps to {z} at {}", sample.station);
            }
        }
    }

    #[test]
    fn a_steeply_banked_strip_keeps_its_bank() {
        // Banked 35° the whole way, the left edge (y = 3.5) the higher: a
        // high-banked oval's curve, well past what a public road is banked at.
        let bank = 35f64.to_radians();
        let edges: Vec<Vec<Point3>> = [3.5, 0.0]
            .iter()
            .map(|&y: &f64| {
                (0..=40)
                    .map(|x| Point3::new(x as f64, y, y * bank.tan()))
                    .collect()
            })
            .collect();
        let ribbon = laid_out(&edges, 0.0);
        let superelevation = ribbon.superelevation().expect("a superelevation");
        for station in [0.0, 10.0, 20.0, 39.0] {
            let roll = superelevation.evaluate(station);
            assert!(
                (roll.abs() - bank).abs() < 1e-3,
                "banked {} degrees at {station}",
                roll.to_degrees()
            );
        }
    }

    #[test]
    fn a_bank_past_the_steepest_the_ir_holds_is_read_at_that() {
        let bank = 60f64.to_radians();
        let edges: Vec<Vec<Point3>> = [3.5, 0.0]
            .iter()
            .map(|&y: &f64| {
                (0..=40)
                    .map(|x| Point3::new(x as f64, y, y * bank.tan()))
                    .collect()
            })
            .collect();
        let ribbon = laid_out(&edges, 0.0);
        let roll = ribbon
            .superelevation()
            .expect("a superelevation")
            .evaluate(20.0);
        assert!(
            (roll.abs() - MAX_ROLL).abs() < 1e-9,
            "{}",
            roll.to_degrees()
        );
    }

    #[test]
    fn a_steady_climb_keeps_its_grade() {
        let edges = strip(|x| 0.05 * x);
        let ribbon = laid_out(&edges, 0.05);
        let config = SamplingConfig::new(0.5).unwrap();
        for sample in ribbon.reference.samples(config).unwrap() {
            let z = sample.point.z;
            assert!(
                (z - 0.05 * sample.point.x).abs() < 1e-6,
                "{z} at {}",
                sample.point.x
            );
        }
    }

    #[test]
    fn a_square_that_slips_past_a_corner_keeps_the_width_it_had() {
        // The inside of a turn: the edge runs east to (0, 3) and turns north there.
        // A square up from just east of the corner misses both of its pieces.
        let edge = [
            Point3::new(-5.0, 3.0, 0.0),
            Point3::new(0.0, 3.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        ];
        let point = Point3::new(1e-3, 0.0, 0.0);
        let left = Vector3::new(0.0, 1.0, 0.0);
        let (offset, _) = crossing(&edge, point, left, 3.0);
        assert_eq!(offset, 3.0);
        // An edge that has stopped is still taken to go on from its end.
        let stopped = [Point3::new(-5.0, 3.0, 0.0), Point3::new(-1.0, 3.0, 0.0)];
        let (offset, _) = crossing(&stopped, point, left, 2.0);
        assert!((offset - 3.0).abs() < 1e-12, "{offset}");
    }

    #[test]
    fn a_climb_is_level_at_a_top_and_no_steeper_than_three_times_its_chords() {
        let up = Vector3::new(1.0, 0.0, 0.1);
        let down = Vector3::new(1.0, 0.0, -0.1);
        assert_eq!(monotone_climb(0.05, up, down), 0.0);
        assert_eq!(monotone_climb(0.05, up, Vector3::new(1.0, 0.0, 0.0)), 0.0);
        let gentle = Vector3::new(1.0, 0.0, 0.01);
        let most = 3.0 * gentle.z / gentle.norm();
        assert!((monotone_climb(0.09, up, gentle) - most).abs() < 1e-12);
        assert_eq!(monotone_climb(0.02, up, gentle), 0.02);
    }

    /// Cuts square to `headings` (radians anticlockwise from +x) through the first
    /// and the last vertices of `edges`.
    fn cuts_for(edges: &[Vec<Point3>], headings: [f64; 2]) -> [Cut; 2] {
        [0, 1].map(|side| {
            let points: Vec<Point3> = edges
                .iter()
                .map(|edge| {
                    if side == 0 {
                        edge[0]
                    } else {
                        edge[edge.len() - 1]
                    }
                })
                .collect();
            let (sin, cos) = headings[side].sin_cos();
            Cut::through(&points, Vector3::new(cos, sin, 0.0), 0.0).expect("a cut")
        })
    }

    fn lay(edges: &[Vec<Point3>], reference: usize, headings: [f64; 2]) -> Ribbon {
        let cuts = cuts_for(edges, headings);
        let config = SamplingConfig::new(0.25).unwrap();
        lay_out(
            edges,
            reference,
            [&cuts[0], &cuts[1]],
            [false, false],
            config,
        )
        .expect("laid out")
    }

    /// Where each edge is drawn in plan at each station: the reference line's
    /// point, and the edge's offset off it to the left.
    fn drawn(ribbon: &Ribbon) -> Vec<Vec<(f64, f64)>> {
        let samples = ribbon
            .reference
            .samples(SamplingConfig::new(0.25).unwrap())
            .unwrap();
        assert_eq!(samples.len(), ribbon.stations.len());
        ribbon
            .offsets
            .iter()
            .map(|edge| {
                samples
                    .iter()
                    .zip(edge)
                    .map(|(sample, offset)| {
                        let t = sample.tangent.get();
                        let plan = t.horizontal_norm();
                        let (x, y) = (t.x / plan, t.y / plan);
                        (sample.point.x - y * offset, sample.point.y + x * offset)
                    })
                    .collect()
            })
            .collect()
    }

    /// How far the edges run backwards in all, metres: the amount by which each
    /// goes against the reference line's way between two stations.
    fn backwards(ribbon: &Ribbon) -> f64 {
        let samples = ribbon
            .reference
            .samples(SamplingConfig::new(0.25).unwrap())
            .unwrap();
        let mut back = 0.0;
        for edge in drawn(ribbon) {
            for (pair, points) in samples.windows(2).zip(edge.windows(2)) {
                let way = pair[0].tangent.get() + pair[1].tangent.get();
                let plan = way.horizontal_norm();
                let forwards = ((points[1].0 - points[0].0) * way.x
                    + (points[1].1 - points[0].1) * way.y)
                    / plan;
                back += (-forwards).max(0.0);
            }
        }
        back
    }

    /// The furthest any edge is drawn from its own vertices, away from its ends and
    /// the cuts (where a skewed end is moved along the road, as it is meant to be).
    fn furthest_from_source(ribbon: &Ribbon, edges: &[Vec<Point3>]) -> f64 {
        drawn(ribbon)
            .iter()
            .zip(edges)
            .flat_map(|(points, edge)| {
                points[1..points.len() - 1].iter().filter_map(|&(x, y)| {
                    let point = Point3::new(x, y, 0.0);
                    let on = nearest(edge, point);
                    let at_an_end = on.horizontal_distance_to(edge[0]) < 1e-9
                        || on.horizontal_distance_to(edge[edge.len() - 1]) < 1e-9;
                    (!at_an_end).then(|| on.horizontal_distance_to(point))
                })
            })
            .fold(0.0, f64::max)
    }

    /// The furthest the reference edge stands off the reference line.
    fn furthest_offset(ribbon: &Ribbon, reference: usize) -> f64 {
        ribbon.offsets[reference]
            .iter()
            .fold(0.0_f64, |most, offset| most.max(offset.abs()))
    }

    /// Parallel straight edges along `heading`, `spacing` apart, the first the
    /// leftmost, `length` long with a vertex every `step`.
    fn straight(heading: f64, widths: &[f64], length: f64, step: f64) -> Vec<Vec<Point3>> {
        let (sin, cos) = heading.sin_cos();
        widths
            .iter()
            .map(|&left| {
                let count = (length / step).round() as usize;
                (0..=count)
                    .map(|i| {
                        let along = i as f64 * step;
                        Point3::new(along * cos - left * sin, along * sin + left * cos, 0.0)
                    })
                    .collect()
            })
            .collect()
    }

    #[test]
    fn a_cut_askew_to_a_wide_one_way_road_is_turned_to_without_folding_a_lane() {
        // Three lanes one way, the reference its right edge, heading 20 degrees left
        // of the roads they meet at both ends: the line has to turn right at the
        // start and left at the end to meet both square, with 10.5 m of lanes to its
        // left.
        let heading = 20f64.to_radians();
        let edges = straight(heading, &[10.5, 7.0, 3.5, 0.0], 60.0, 1.0);
        let ribbon = lay(&edges, 3, [0.0, 0.0]);
        assert_eq!(backwards(&ribbon), 0.0);
        let error = furthest_from_source(&ribbon, &edges);
        assert!(error <= 2.0 * SOURCE_PRECISION, "{error} m off the edges");
        // And the other way round, with the lanes on the outside of both turns.
        let ribbon = lay(&edges, 3, [2.0 * heading, 2.0 * heading]);
        assert_eq!(backwards(&ribbon), 0.0);
    }

    #[test]
    fn noise_a_centimetre_deep_in_the_reference_edge_folds_no_lane_of_a_wide_road() {
        // Four lanes, the reference edge on the right drawn with a vertex every
        // 0.3 m, each up to a centimetre off the straight line the way digitising
        // leaves it, the other edges straight.
        let mut edges = straight(0.0, &[14.0, 10.5, 7.0, 3.5, 0.0], 60.0, 0.3);
        let mut state = 0x2545_f491_u64;
        for vertex in &mut edges[4][1..] {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let share = (state % 2001) as f64 / 1000.0 - 1.0;
            vertex.y += 0.9 * SOURCE_PRECISION * share;
        }
        let ribbon = lay(&edges, 4, [0.0, 0.0]);
        assert_eq!(backwards(&ribbon), 0.0);
        // The line is the straight one the vertices are noise about, and the edge is
        // taken to be on it.
        for sample in ribbon
            .reference
            .samples(SamplingConfig::new(0.25).unwrap())
            .unwrap()
        {
            assert!(
                sample.point.y.abs() <= SOURCE_PRECISION,
                "{}",
                sample.point.y
            );
        }
        assert!(furthest_offset(&ribbon, 4) <= SOURCE_PRECISION);
        let error = furthest_from_source(&ribbon, &edges);
        assert!(error <= 2.0 * SOURCE_PRECISION, "{error} m off the edges");
        assert!(ribbon.lane_offset.is_zero(), "{:?}", ribbon.lane_offset);
    }

    #[test]
    fn a_sharp_left_corner_on_a_one_way_road_keeps_every_lane_going_forwards_and_drawn() {
        // Three lanes one way round a square corner to the left, the reference the
        // right edge on the outside: 30 m east, then 30 m north. Each edge is the
        // same corner 3.5 m further in, as a map draws it.
        let edges: Vec<Vec<Point3>> = [10.5, 7.0, 3.5, 0.0]
            .iter()
            .map(|&left: &f64| {
                vec![
                    Point3::new(-30.0, left, 0.0),
                    Point3::new(-left, left, 0.0),
                    Point3::new(-left, 30.0, 0.0),
                ]
            })
            .collect();
        let ribbon = lay(&edges, 3, [0.0, std::f64::consts::FRAC_PI_2]);
        assert_eq!(backwards(&ribbon), 0.0);
        // The corners are where the map has them: every edge, the reference edge
        // too, is drawn on its own vertices, to what the map is known to.
        let error = furthest_from_source(&ribbon, &edges);
        assert!(error <= 2.0 * SOURCE_PRECISION, "{error} m off the edges");
        // No line along the outside edge can turn that corner without folding the
        // lanes inside it, so the line is drawn along the inside edge, and the
        // reference edge stands off it, to the right, by the road's width.
        let offset = ribbon.lane_offset.evaluate(0.0);
        assert!((offset + 10.5).abs() <= 2.0 * SOURCE_PRECISION, "{offset}");
    }

    #[test]
    fn a_lane_hooked_round_a_corner_tighter_than_it_is_wide_is_drawn_as_it_is() {
        // One lane 3 m wide turning back to the left, its left edge round a post a
        // metre across and its right edge 3 m further out, a vertex every 0.2 m
        // of the turn, as a map draws a turn across a narrow median; the reference
        // the right edge, on the outside.
        let sweep = std::f64::consts::PI;
        let arc = |radius: f64| -> Vec<Point3> {
            let mut points = vec![Point3::new(-10.0, -radius, 0.0)];
            let count = ((radius.max(1.0) * sweep) / 0.2).ceil() as usize;
            for i in 0..=count {
                let angle = -std::f64::consts::FRAC_PI_2 + sweep * i as f64 / count as f64;
                points.push(Point3::new(radius * angle.cos(), radius * angle.sin(), 0.0));
            }
            let end = points[points.len() - 1];
            let (sin, cos) = sweep.sin_cos();
            points.push(Point3::new(end.x + 10.0 * cos, end.y + 10.0 * sin, 0.0));
            points
        };
        let edges = vec![arc(0.5), arc(3.5)];
        let ribbon = lay(&edges, 1, [0.0, sweep]);
        assert_eq!(backwards(&ribbon), 0.0);
        let error = furthest_from_source(&ribbon, &edges);
        assert!(error <= 2.0 * SOURCE_PRECISION, "{error} m off the edges");
        let offset = ribbon.lane_offset.evaluate(ribbon.length / 2.0);
        assert!((offset + 3.0).abs() <= 2.0 * SOURCE_PRECISION, "{offset}");
    }

    #[test]
    fn a_wide_road_on_a_smooth_curve_is_laid_out_along_its_edge_as_it_was() {
        // Four lanes to the left of an edge that bends left at 40 m for a quarter
        // turn, a vertex a metre apart: the innermost edge is at 26 m, and nothing
        // has to give.
        let radius = 40.0;
        let edges: Vec<Vec<Point3>> = [14.0, 10.5, 7.0, 3.5, 0.0]
            .iter()
            .map(|&left: &f64| {
                let count = (radius * std::f64::consts::FRAC_PI_2).round() as usize;
                (0..=count)
                    .map(|i| {
                        let angle = std::f64::consts::FRAC_PI_2 * i as f64 / count as f64;
                        let r = radius - left;
                        Point3::new(r * angle.sin(), radius - r * angle.cos(), 0.0)
                    })
                    .collect()
            })
            .collect();
        let ribbon = lay(&edges, 4, [0.0, std::f64::consts::FRAC_PI_2]);
        assert_eq!(backwards(&ribbon), 0.0);
        assert!(ribbon.lane_offset.is_zero(), "{:?}", ribbon.lane_offset);
        let error = furthest_from_source(&ribbon, &edges);
        assert!(error <= SOURCE_PRECISION, "{error} m off the edges");
        // And a straight road is its edge exactly.
        let edges = straight(0.3, &[7.0, 3.5, 0.0], 40.0, 2.0);
        let ribbon = lay(&edges, 2, [0.3, 0.3]);
        assert!(ribbon.lane_offset.is_zero(), "{:?}", ribbon.lane_offset);
        assert!(furthest_from_source(&ribbon, &edges) < 1e-9);
    }

    #[test]
    fn a_stub_is_cut_off_the_line_as_it_is_drawn() {
        let edges = straight(0.0, &[3.5, 0.0], 40.0, 1.0);
        let cuts = cuts_for(&edges, [0.0, 0.0]);
        let config = SamplingConfig::new(0.25).unwrap();
        let ribbon =
            lay_out(&edges, 1, [&cuts[0], &cuts[1]], [true, true], config).expect("laid out");
        assert!(
            (ribbon.length - (40.0 - 2.0 * STUB)).abs() < 1e-6,
            "{}",
            ribbon.length
        );
        for stub in [&ribbon.start_stub, &ribbon.end_stub] {
            let stub = stub.as_ref().expect("a stub");
            assert!((stub.length - STUB).abs() < 1e-6, "{}", stub.length);
            assert_eq!(stub.offsets[0].len(), stub.stations.len());
        }
        // The stubs and the road meet: the same line, the same edges.
        let (start, end) = (
            ribbon.start_stub.as_ref().unwrap(),
            ribbon.end_stub.as_ref().unwrap(),
        );
        let here = |ribbon: &Ribbon, at: usize| -> Vec<f64> {
            ribbon.offsets.iter().map(|edge| edge[at]).collect()
        };
        assert_eq!(here(start, start.stations.len() - 1), here(&ribbon, 0));
        assert_eq!(here(&ribbon, ribbon.stations.len() - 1), here(end, 0));
        assert!(
            start
                .reference
                .end_point()
                .distance_to(ribbon.reference.start_point())
                < 1e-9
        );
        // Walked the other way, the stub is the same strip.
        let back = end.reversed(config).unwrap();
        assert_eq!(back.stations.len(), end.stations.len());
        assert!((back.offsets[0][0] + end.offsets[1][end.stations.len() - 1]).abs() < 1e-12);
        assert!(
            back.reference
                .start_point()
                .distance_to(end.reference.end_point())
                < 1e-9
        );
    }

    #[test]
    fn the_curvature_of_a_cubic_is_that_of_the_circle_it_follows() {
        // A quarter circle of radius 10 as a cubic, with the usual handle.
        let handle = 10.0 * 4.0 / 3.0 * (std::f64::consts::FRAC_PI_8).tan();
        let control = [
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(10.0, handle, 0.0),
            Point3::new(handle, 10.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        ];
        for t in [0.0, 0.25, 0.5, 1.0] {
            let bend = plan_curvature(&control, t);
            // The cubic is within a few parts in a thousand of the circle.
            assert!((bend - 0.1).abs() < 3e-3, "{bend} at {t}");
        }
        let [before, after] = halves(control, 0.5);
        assert_eq!(before[3], after[0]);
        assert!((plan_curvature(&before, 1.0) - plan_curvature(&control, 0.5)).abs() < 1e-9);
    }
}
