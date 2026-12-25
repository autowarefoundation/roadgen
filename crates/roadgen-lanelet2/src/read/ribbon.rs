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

use roadgen_core::geometry::{
    Bezier3, Curve3, Frame3, Point3, Poly3Profile, SamplingConfig, Taper, UnitVector3, Vector3,
    WidthProfile,
};
use roadgen_core::units::PositiveWidth;
use roadgen_core::GeometryError;

/// The narrowest a lane is held at, metres; see the same constant of the
/// OpenDRIVE reader.
const MIN_WIDTH: f64 = 1e-3;
/// How close two vertices of a reference line may stand, metres. Closer ones are
/// digitising noise, and a heading measured between them is noise too.
const MIN_SPACING: f64 = 0.3;
/// How far a width may be from the straight run between two knots, metres.
const WIDTH_TOLERANCE: f64 = 5e-3;
/// How far a roll may be from the straight run between two knots, radians.
const ROLL_TOLERANCE: f64 = 1e-3;
/// The steepest roll that is read as the road's rather than as a slip in a height.
const MAX_ROLL: f64 = 0.2;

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
pub struct Ribbon {
    pub reference: Curve3,
    pub length: f64,
    /// Where the offsets are known, from zero to `length`.
    pub stations: Vec<f64>,
    /// `offsets[e][k]`: how far edge `e` stands to the left at `stations[k]`.
    pub offsets: Vec<Vec<f64>>,
    pub rolls: Vec<f64>,
    /// Pieces cut off the start and the end, for connectors to stand on.
    pub start_stub: Option<Stub>,
    pub end_stub: Option<Stub>,
}

/// The first or the last metre of a strip, kept out of its road.
#[derive(Debug, Clone)]
pub struct Stub {
    /// The cross-section at each end, in the strip's direction.
    pub ends: [Section; 2],
}

#[derive(Debug, Clone)]
pub struct Section {
    pub frame: Frame3,
    pub tangent: UnitVector3,
    pub roll: f64,
    pub offsets: Vec<f64>,
}

/// Lays a strip out between two cuts.
///
/// `stubs` is how much to cut off each end, zero for nothing.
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
    let ends = [
        cuts[0].point(along[reference][0]),
        cuts[1].point(along[reference][1]),
    ];
    let (vertices, marks) = thinned(&edges[reference], ends, cuts, stubs)?;
    let tangents = tangents(&vertices, cuts)?;
    let mut pieces = Vec::with_capacity(vertices.len() - 1);
    for (points, directions) in vertices.windows(2).zip(tangents.windows(2)) {
        let curve = Bezier3::hermite(points[0], directions[0], points[1], directions[1], config)?;
        // A real line has a piece every few metres, so the least a piece is drawn
        // with is what its length and its turn ask for, not the builder's eight.
        let turn = directions[0].dot(directions[1]).clamp(-1.0, 1.0).acos();
        let segments = config
            .segments_for(curve.horizontal_length())
            .max((turn / 5.0_f64.to_radians()).ceil() as usize);
        pieces.push(Curve3::Bezier(Bezier3::with_segments(
            *curve.control(),
            segments,
        )?));
    }
    let whole = Curve3::composite(pieces.iter().cloned())?;
    let samples = whole.samples(config)?;

    let mut stations = Vec::with_capacity(samples.len());
    let mut offsets = vec![Vec::with_capacity(samples.len()); edges.len()];
    let mut rolls = Vec::with_capacity(samples.len());
    let last = samples.len() - 1;
    let mut roll = cuts[0].roll;
    for (index, sample) in samples.iter().enumerate() {
        let here: Vec<f64> = if index == 0 || index == last {
            let side = usize::from(index == last);
            roll = cuts[side].roll;
            along
                .iter()
                .map(|edge| edge[side] - along[reference][side])
                .collect()
        } else {
            let left = sample.frame()?.left.get();
            let crossed: Vec<(f64, f64)> = edges
                .iter()
                .enumerate()
                .map(|(edge, line)| {
                    if edge == reference {
                        return (0.0, sample.point.z);
                    }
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
                .map(|(offset, _)| offset / roll.cos())
                .collect()
        };
        // Outwards from the reference, no edge crosses the one inside it.
        let mut held = here;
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

    // The stations the stubs end at, which are joints between pieces and so are
    // stations already.
    let joint = |vertex: usize| -> Result<f64, GeometryError> {
        pieces[..vertex].iter().map(Curve3::horizontal_length).sum()
    };
    let (from, to) = (marks[0], marks[1]);
    let (begin, finish) = (joint(from)?, joint(to)?);
    let nearest = |station: f64| {
        stations
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - station).abs().total_cmp(&(b.1 - station).abs()))
            .map_or(0, |(index, _)| index)
    };
    let section = |index: usize| -> Result<Section, GeometryError> {
        let frame = samples[index].frame()?;
        Ok(Section {
            frame: frame.banked(rolls[index]),
            tangent: samples[index].tangent,
            roll: rolls[index],
            offsets: offsets.iter().map(|edge| edge[index]).collect(),
        })
    };
    let (first, final_) = (nearest(begin), nearest(finish));
    let start_stub = (from > 0)
        .then(|| {
            Ok::<_, GeometryError>(Stub {
                ends: [section(0)?, section(first)?],
            })
        })
        .transpose()?;
    let end_stub = (to < vertices.len() - 1)
        .then(|| {
            Ok::<_, GeometryError>(Stub {
                ends: [section(final_)?, section(last)?],
            })
        })
        .transpose()?;
    let reference = Curve3::composite(pieces[from..to].iter().cloned())?;
    let length = reference.horizontal_length()?;
    let mut kept: Vec<f64> = stations[first..=final_].iter().map(|s| s - begin).collect();
    kept[0] = 0.0;
    *kept.last_mut().expect("a road has two ends") = length;
    Ok(Ribbon {
        reference,
        length,
        stations: kept,
        offsets: offsets
            .into_iter()
            .map(|edge| edge[first..=final_].to_vec())
            .collect(),
        rolls: rolls[first..=final_].to_vec(),
        start_stub,
        end_stub,
    })
}

/// The longest piece a connector is given to stand on, metres; a short road gives
/// a quarter of itself.
const STUB: f64 = 1.0;

/// How far from an end a vertex can be and still have been passed by it, metres. A
/// road that loops back crosses the line of its own end a long way off, and is not
/// past it there.
const PAST_THE_END: f64 = 30.0;
/// How far the reference line may pass from a vertex that is left out, metres.
const LINE_TOLERANCE: f64 = 1e-2;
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
            if error > LINE_TOLERANCE {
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
/// close together left out, and one more where each stub ends. Also which vertices
/// the road itself runs between.
fn thinned(
    line: &[Point3],
    ends: [Point3; 2],
    cuts: [&Cut; 2],
    stubs: [bool; 2],
) -> Result<(Vec<Point3>, [usize; 2]), GeometryError> {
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
    let stub = STUB.min(length / 4.0);
    let mut fixed = vec![0.0, length];
    if stubs[0] {
        fixed.push(stub);
    }
    if stubs[1] {
        fixed.push(length - stub);
    }
    fixed.sort_by(f64::total_cmp);
    let spacing = MIN_SPACING.min(length / 4.0);
    let mut stations = fixed.clone();
    let mut previous = f64::NEG_INFINITY;
    for &station in &run[1..run.len() - 1] {
        if station - previous < spacing || fixed.iter().any(|f| (f - station).abs() < spacing) {
            continue;
        }
        stations.push(station);
        previous = station;
    }
    stations.sort_by(f64::total_cmp);
    let place = |station: f64| {
        stations
            .iter()
            .position(|&s| s == station)
            .expect("a fixed station is kept")
    };
    let marks = [
        if stubs[0] { place(stub) } else { 0 },
        if stubs[1] {
            place(length - stub)
        } else {
            stations.len() - 1
        },
    ];
    Ok((stations.iter().map(|&s| at(s)).collect(), marks))
}

/// The direction the line runs at each vertex: the cuts' at the ends, and between
/// them the direction of the circle through the vertex and its two neighbours.
fn tangents(vertices: &[Point3], cuts: [&Cut; 2]) -> Result<Vec<UnitVector3>, GeometryError> {
    let mut tangents = vec![cuts[0].tangent];
    for triple in vertices.windows(3) {
        let (before, after) = (triple[1] - triple[0], triple[2] - triple[1]);
        let (a, b) = (before.horizontal_norm(), after.horizontal_norm());
        // Each chord weighted by the other's length, each a unit of plan long.
        let direction = before * (b / a) + after * (a / b);
        tangents.push(direction.normalize()?);
    }
    tangents.push(cuts[1].tangent);
    Ok(tangents)
}

/// Where the line square to a road at `point` crosses an edge: how far to the left,
/// and at what height.
///
/// An edge can be crossed more than once where the road bends; the crossing nearest
/// the last one is the same edge going on. Where the edge starts later than the road
/// or ends sooner, it is taken to go on from there as the road does.
fn crossing(line: &[Point3], point: Point3, left: Vector3, expected: f64) -> (f64, f64) {
    let ahead = |p: Point3| (p.x - point.x) * left.y - (p.y - point.y) * left.x;
    let aside = |p: Point3| (p.x - point.x) * left.x + (p.y - point.y) * left.y;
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
    best.unwrap_or_else(|| {
        let (first, last) = (line[0], line[line.len() - 1]);
        let end = if ahead(first).abs() < ahead(last).abs() {
            first
        } else {
            last
        };
        (aside(end), end.z)
    })
}

impl Ribbon {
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
