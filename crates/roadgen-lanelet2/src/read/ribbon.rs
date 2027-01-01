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
    Bezier3, Curve3, Frame3, LaneHeight, Point3, Poly3Profile, SamplingConfig, Taper, UnitVector3,
    Vector3, WidthProfile,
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
pub struct Ribbon {
    pub reference: Curve3,
    pub length: f64,
    /// Where the offsets are known, from zero to `length`.
    pub stations: Vec<f64>,
    /// `offsets[e][k]`: how far edge `e` stands to the left at `stations[k]`.
    pub offsets: Vec<Vec<f64>>,
    pub rolls: Vec<f64>,
    /// `lifts[e][k]`: how far edge `e` stands off the road's plane at `stations[k]`,
    /// along the plane's normal. The plane is through the outer edges, so where the
    /// bank steepens or eases across the road the edges inside stand off it.
    pub lifts: Vec<Vec<f64>>,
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
    /// Each edge's lift off the section's plane, along its normal.
    pub lifts: Vec<f64>,
    /// Whether each lane is lifted off the plane anywhere along the strip: its
    /// `<height>` is written ([`Ribbon::height`]). A lane that is not keeps to
    /// the plane, and so does what is cut off it.
    pub lifted: Vec<bool>,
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
    // On the cut where the reference edge meets it, at that edge's own height: the
    // cut's plane is through all its vertices, and where the bank is not one plane
    // across it passes above or below this one. The other edges are lifted to their
    // own vertices, so the roads that meet at the cut still meet without a step.
    let ends = [0, 1].map(|side| {
        let vertex = if side == 0 {
            edges[reference][0]
        } else {
            edges[reference][edges[reference].len() - 1]
        };
        let on_cut = cuts[side].point(along[reference][side]);
        Point3::new(on_cut.x, on_cut.y, vertex.z)
    });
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
    let mut lifts = vec![Vec::with_capacity(samples.len()); edges.len()];
    let mut rolls = Vec::with_capacity(samples.len());
    let last = samples.len() - 1;
    let mut roll = cuts[0].roll;
    for (index, sample) in samples.iter().enumerate() {
        // Each edge's offset across the banked plane, and its height; and the
        // height of the reference line, which the plane goes through.
        let base = if index == 0 || index == last {
            ends[usize::from(index == last)].z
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
                    (edge[side] - along[reference][side], vertex.z)
                })
                .unzip()
        } else {
            let left = sample.frame()?.left.get();
            let crossed: Vec<(f64, f64)> = edges
                .iter()
                .enumerate()
                .map(|(edge, line)| {
                    if edge == reference {
                        // On the reference line across, at the reference edge's
                        // own height, which the line need not keep to.
                        return (0.0, crossing(line, sample.point, left, 0.0).1);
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
                .map(|(offset, z)| (offset / roll.cos(), *z))
                .unzip()
        };
        // Off the plane through the reference line at this roll, along its normal,
        // as far as the reference edge is not: the surface keeps to the line, as
        // it did before lanes were lifted, where the line runs a little above or
        // below the edge's own vertices (a grade that changes at a joint, a
        // crest), and a bank that is one plane across lifts no lane.
        let (sin, cos) = roll.sin_cos();
        let off_plane = |offset: f64, z: f64| (z - base - offset * sin) * cos;
        let own = off_plane(here[reference], heights[reference]);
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
    let (first, final_) = (nearest(begin), nearest(finish));
    // As `Ribbon::height` decides it, over the stations the road keeps.
    let lifted: Vec<bool> = lifts
        .windows(2)
        .map(|pair| {
            pair.iter().any(|edge| {
                edge[first..=final_]
                    .iter()
                    .any(|lift| lift.abs() > LIFT_TOLERANCE)
            })
        })
        .collect();
    let section = |index: usize| -> Result<Section, GeometryError> {
        let frame = samples[index].frame()?;
        Ok(Section {
            frame: frame.banked(rolls[index]),
            tangent: samples[index].tangent,
            roll: rolls[index],
            offsets: offsets.iter().map(|edge| edge[index]).collect(),
            lifts: lifts.iter().map(|edge| edge[index]).collect(),
            lifted: lifted.clone(),
        })
    };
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
        lifts: lifts
            .into_iter()
            .map(|edge| edge[first..=final_].to_vec())
            .collect(),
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
}
