//! The land, for any kind of place: one TIN, built round every road on the map.
//!
//! What differs between a town and a mine is what the land is *shaped* by — nothing
//! but its roads, or a pit and its heaps besides — and what height it sits at before
//! it rolls. How it is built is the same, so it is built here once:
//!
//! - every through road's two edges are breaklines, so the land under a road is the
//!   road's own plane, vertex for vertex — but for a vertex a hand's breadth from
//!   the one before it, which [`tin::CLOSEST`] leaves out — whatever kind of place
//!   it is in;
//! - a place's own [`Line`]s — a bench's crest, a heap's toe — are breaklines too,
//!   cut back where a road runs through them;
//! - the country is a grid of points at the [`Base`] height, rolling with seeded
//!   noise away from everything the place is made of and flat near it;
//! - [`Level`]s — a pit's floor, a heap's top — are filled with points at their own
//!   height, and [`Landforms::holes`] keep the country's grid out of what the
//!   place's own lines shape.
//!
//! The result goes into the IR as a [`TinSurface`] with its breaklines, so every
//! format reads the same land.

use std::collections::HashMap;

use roadgen_core::buildings::Footprint;
use roadgen_core::error::GeometryError;
use roadgen_core::geometry::plan::{
    bounds as box_of, grown, overlap, polyline_distance, ring_contains, within_bounds, PlanPoint,
    Segments,
};
use roadgen_core::geometry::{Grid, Point3};
use roadgen_core::id::{LandCoverId, SiteId, TinBreaklineId, TinSurfaceId};
use roadgen_core::land_cover::LandCover;
use roadgen_core::map::Map;
use roadgen_core::terrain::{Tin, TinBreakline, TinError, TinSurface};
use roadgen_core::validation::UnvalidatedMap;

use super::noise;
use super::tin::{self, Constraint};
use crate::blocks::{corners, each, place, Bare, Block, Key, Keyed, Place, Seams};
use crate::ground::{grid_start, with_reference_lines, Field};
use crate::Kept;

/// Clearance past a road's edge inside which no line of the land runs, metres.
pub const ROAD_CLEARANCE: f64 = 3.0;
/// Within this of anything a place is made of the country does not roll, and past
/// the second distance it rolls fully, metres.
const QUIET: f64 = 20.0;
const ROLLING: f64 = 140.0;

/// The country round a place.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GroundSpec {
    /// How far past everything the place is made of the land is written, metres.
    pub margin: f64,
    /// How far apart the country's own points are, metres.
    pub cell: f64,
    /// How far apart the vertices of a place's lines are, metres.
    pub spacing: f64,
    /// How much the country rolls, up or down, metres, and over how long a
    /// distance.
    pub relief: f64,
    pub wavelength: f64,
    /// Whether the country's points are at whole cells from the origin, as
    /// [`crate::SurfaceConfig::ground_fixed`] has the ground's.
    pub fixed: bool,
}

impl Default for GroundSpec {
    fn default() -> Self {
        GroundSpec {
            margin: 150.0,
            cell: 10.0,
            spacing: 5.0,
            relief: 6.0,
            wavelength: 180.0,
            fixed: false,
        }
    }
}

impl GroundSpec {
    pub fn check(&self) -> Result<(), String> {
        for (name, value) in [
            ("cell", self.cell),
            ("spacing", self.spacing),
            ("wavelength", self.wavelength),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!(
                    "ground.{name} must be a positive number, not {value}"
                ));
            }
        }
        if !(self.margin >= 0.0 && self.relief >= 0.0) {
            return Err("the ground's margin and relief cannot be negative".into());
        }
        Ok(())
    }
}

/// What height the country sits at before it rolls.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Base {
    /// One height everywhere: a mine's rim, which is the country's.
    Level(f64),
    /// The height of the roads nearest, and of the [`Landforms::anchors`]: the
    /// flattest ground that meets every road and every rim. What lies inside a
    /// hole — a ramp down a pit — is the hole's to shape, and is left out. With
    /// nothing to read a height from, the country is at zero.
    Roads,
}

/// A line a place's land breaks along.
#[derive(Debug, Clone, PartialEq)]
pub struct Line {
    /// The breakline's name within the place: `bench/3/crest`.
    pub key: String,
    /// What it is the edge of: `crest`, `toe`.
    pub kind: &'static str,
    pub points: Vec<Point3>,
    pub closed: bool,
}

/// A region filled with points at one height: a pit's floor, a heap's top — or
/// at the height of a line through it, a river's bed falling along its length.
#[derive(Debug, Clone, PartialEq)]
pub struct Level {
    pub ring: Vec<PlanPoint>,
    pub z: f64,
    /// When not empty, the height at a point is this line's where it passes
    /// nearest, and `z` is not used.
    pub along: Vec<Point3>,
}

impl Level {
    pub fn flat(ring: Vec<PlanPoint>, z: f64) -> Level {
        Level {
            ring,
            z,
            along: Vec::new(),
        }
    }

    fn height(&self, p: PlanPoint) -> f64 {
        height_along(&self.along, p).unwrap_or(self.z)
    }
}

/// The height of `line` where it passes nearest `p`, read off the segment there;
/// `None` for no line.
pub fn height_along(line: &[Point3], p: PlanPoint) -> Option<f64> {
    let first = line.first()?;
    let mut best = (f64::INFINITY, first.z);
    for pair in line.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let length = dx * dx + dy * dy;
        let t = if length < 1e-18 {
            0.0
        } else {
            (((p[0] - a.x) * dx + (p[1] - a.y) * dy) / length).clamp(0.0, 1.0)
        };
        let distance = (p[0] - a.x - t * dx).hypot(p[1] - a.y - t * dy);
        if distance < best.0 {
            best = (distance, a.z + t * (b.z - a.z));
        }
    }
    Some(best.1)
}

/// What a place shapes its land with, beyond its roads. A town shapes it with
/// nothing, and passes [`Landforms::default`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Landforms {
    pub lines: Vec<Line>,
    pub levels: Vec<Level>,
    /// Regions the country's grid stays out of, because the place's own lines and
    /// levels shape them.
    pub holes: Vec<Vec<PlanPoint>>,
    /// Regions that do not roll, and are not otherwise shaped: a yard.
    pub flats: Vec<Vec<PlanPoint>>,
    /// Heights the country meets besides the roads': a pit's rim, a heap's toe.
    /// Read by [`Base::Roads`] only; a level base has its height already.
    pub anchors: Vec<Point3>,
    /// Points of the ground as it was measured, which the land goes through where no
    /// road or part shapes it.
    pub measured: Vec<Point3>,
    /// Swells added to the country's height: a hill, a ridge.
    pub rises: Vec<Rise>,
    /// Roads whose height says nothing about the country's: a motorway's
    /// carriageway, which the land is cut and filled to meet rather than the other
    /// way round. Read by [`Base::Roads`] only.
    pub floating: Vec<roadgen_core::id::RoadId>,
}

/// A swell of the land along a line — a ridge — or round a point — a hill: `height`
/// over the line, falling away smoothly to nothing `half_width` from it.
#[derive(Debug, Clone, PartialEq)]
pub struct Rise {
    pub crest: Vec<PlanPoint>,
    pub half_width: f64,
    pub height: f64,
}

impl Rise {
    pub fn at(&self, p: PlanPoint) -> f64 {
        let distance = polyline_distance(p, &self.crest);
        if distance >= self.half_width {
            return 0.0;
        }
        let t = distance / self.half_width;
        self.height * (std::f64::consts::FRAC_PI_2 * t).cos().powi(2)
    }
}

impl Landforms {
    /// Both places' forms, as one.
    pub fn extend(&mut self, other: Landforms) {
        self.lines.extend(other.lines);
        self.levels.extend(other.levels);
        self.holes.extend(other.holes);
        self.flats.extend(other.flats);
        self.anchors.extend(other.anchors);
        self.measured.extend(other.measured);
        self.rises.extend(other.rises);
        self.floating.extend(other.floating);
    }
}

/// Which land, for which place.
#[derive(Debug, Clone, PartialEq)]
pub struct Land {
    /// The surface's name: `tin/<name>`, and every breakline's prefix.
    pub name: String,
    pub site: Option<SiteId>,
    pub base: Base,
    pub ground: GroundSpec,
    pub seed: u64,
}

/// What the land came to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Report {
    pub nodes: usize,
    pub triangles: usize,
    pub breaklines: usize,
}

/// Why the land could not be built.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    Spec(String),
    Geometry(GeometryError),
    Tin(TinError),
    /// The map already holds a feature of this name.
    Duplicate(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Spec(detail) => write!(f, "land: {detail}"),
            Error::Geometry(error) => write!(f, "land: {error}"),
            Error::Tin(error) => write!(f, "land: {error}"),
            Error::Duplicate(id) => write!(f, "{id} is already on the map"),
        }
    }
}

impl std::error::Error for Error {}

impl From<GeometryError> for Error {
    fn from(error: GeometryError) -> Self {
        Error::Geometry(error)
    }
}

impl From<TinError> for Error {
    fn from(error: TinError) -> Self {
        Error::Tin(error)
    }
}

/// Rings to ask "is this point in any of them?" of many times: each with its bounds,
/// so a ring nowhere near the point is passed over without walking its edges.
struct Rings<'a> {
    rings: Vec<([f64; 4], &'a [PlanPoint])>,
}

impl<'a> Rings<'a> {
    fn of(rings: &'a [Vec<PlanPoint>]) -> Rings<'a> {
        Rings {
            rings: rings
                .iter()
                .map(|ring| (box_of(ring), ring.as_slice()))
                .collect(),
        }
    }

    fn contain(&self, p: PlanPoint) -> bool {
        self.rings
            .iter()
            .any(|(b, ring)| within_bounds(b, p, 0.0) && ring_contains(ring, p))
    }
}

pub(crate) fn plan_of(points: &[Point3]) -> Vec<PlanPoint> {
    points.iter().map(|p| [p.x, p.y]).collect()
}

/// `0` below `edge0`, `1` above `edge1`, and a smooth step between.
pub fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The outer edges of a road, left then right, from its generated lanes.
pub fn road_edges(map: &Map, road: &roadgen_core::id::RoadId) -> (Vec<Point3>, Vec<Point3>) {
    let sampling = map.metadata.sampling;
    let (mut left, mut right) = (Vec::new(), Vec::new());
    let Some(entry) = map.road(road) else {
        return (left, right);
    };
    for section in 0..entry.sections.len() {
        let lanes = map.lanes_of_section(road, section);
        let outer_left = lanes.iter().max_by_key(|lane| lane.left_edge);
        let outer_right = lanes.iter().min_by_key(|lane| lane.right_edge);
        if let (Some(l), Some(r)) = (outer_left, outer_right) {
            if let (Ok(l), Ok(r)) = (
                l.left_boundary.to_polyline(sampling),
                r.right_boundary.to_polyline(sampling),
            ) {
                left.extend_from_slice(l.points());
                right.extend_from_slice(r.points());
            }
        }
    }
    (left, right)
}

/// The outer edges of the stretches of a road that are on the ground — between and
/// beyond its bridges and tunnels — each as a left and a right edge. The vertex on
/// a structure's end is in the stretch beside it, so the land meets the road up to
/// exactly where the structure begins.
///
/// A road on no structure is one stretch, its edges whole; a movement through a
/// junction on a viaduct, carried like the roads it joins, is none.
pub fn at_grade_edges(
    map: &Map,
    road: &roadgen_core::map::Road,
) -> Vec<(Vec<Point3>, Vec<Point3>)> {
    if roadgen_core::structure::connector_carried(map, road) {
        return Vec::new();
    }
    if road.structure.is_empty() {
        return vec![road_edges(map, &road.id)];
    }
    let sampling = map.metadata.sampling;
    let Ok(stations) = map.vertex_stations(&road.id) else {
        return Vec::new();
    };
    // Each vertex of the outer edges, with its station: a lane's vertices are the
    // road's vertex stations within the lane's range.
    let mut rows: Vec<(f64, Point3, Point3)> = Vec::new();
    for section in 0..road.sections.len() {
        let lanes = map.lanes_of_section(&road.id, section);
        let outer_left = lanes.iter().max_by_key(|lane| lane.left_edge);
        let outer_right = lanes.iter().min_by_key(|lane| lane.right_edge);
        let (Some(l), Some(r)) = (outer_left, outer_right) else {
            continue;
        };
        let (Ok(left), Ok(right)) = (
            l.left_boundary.to_polyline(sampling),
            r.right_boundary.to_polyline(sampling),
        ) else {
            continue;
        };
        let (from, to) = l.station_range;
        let within: Vec<f64> = stations
            .iter()
            .copied()
            .filter(|s| *s >= from - 1e-6 && *s <= to + 1e-6)
            .collect();
        // The boundaries' vertices are the stations', one for one; should they ever
        // not be, the edges are laid out again from the road's frames, which is
        // where the boundaries came from.
        let pairs: Vec<(Point3, Point3)> =
            if within.len() == left.points().len() && within.len() == right.points().len() {
                left.points()
                    .iter()
                    .copied()
                    .zip(right.points().iter().copied())
                    .collect()
            } else {
                within
                    .iter()
                    .filter_map(|&station| {
                        let frame = road.frame_at(station, sampling).ok()?;
                        let (l, r) = roadgen_core::structure::road_extent(map, &road.id, station)?;
                        Some((frame.offset(l), frame.offset(r)))
                    })
                    .collect()
            };
        if pairs.len() != within.len() {
            continue;
        }
        for (station, (a, b)) in within.into_iter().zip(pairs) {
            if rows
                .last()
                .is_some_and(|last| (last.0 - station).abs() < 1e-6)
            {
                continue;
            }
            rows.push((station, a, b));
        }
    }
    let mut runs = Vec::new();
    let (mut left, mut right): (Vec<Point3>, Vec<Point3>) = (Vec::new(), Vec::new());
    for (station, a, b) in rows {
        let carried = road.structure.carries_strictly(station);
        if !carried {
            left.push(a);
            right.push(b);
        }
        if carried || road.structure.begins_at(station) {
            runs.push((std::mem::take(&mut left), std::mem::take(&mut right)));
        }
    }
    runs.push((left, right));
    runs.retain(|(left, _)| left.len() >= 2);
    runs
}

/// Every road on the map as the land sees it: through roads' edges as breaklines,
/// and every road's outline — a junction's movements included — as ground nothing
/// of the land is put on.
struct Roads {
    rails: Segments,
    outlines: Vec<([f64; 4], Vec<PlanPoint>)>,
    edges: Vec<Constraint>,
    /// The longest an edge's segment is left: a straight road's edge is two
    /// points, and the land beside it a fan of triangles its length unless the
    /// edge has points as close as the country's own.
    spacing: f64,
}

/// `points` with every segment longer than `spacing` split evenly along it.
fn split(points: &[Point3], spacing: f64) -> Vec<Point3> {
    let mut out = Vec::with_capacity(points.len());
    for pair in points.windows(2) {
        out.push(pair[0]);
        let pieces = (pair[0].horizontal_distance_to(pair[1]) / spacing).ceil() as usize;
        for k in 1..pieces {
            out.push(pair[0].lerp(pair[1], k as f64 / pieces as f64));
        }
    }
    out.extend(points.last());
    out
}

impl Roads {
    fn of(map: &Map, spacing: f64) -> Roads {
        let mut roads = Roads {
            spacing,
            rails: Segments::new(20.0),
            outlines: Vec::new(),
            edges: Vec::new(),
        };
        for road in map.roads.iter() {
            let runs = at_grade_edges(map, road);
            let several = runs.len() > 1;
            for (index, (left, right)) in runs.into_iter().enumerate() {
                // A road cut by its structures has one edge per stretch.
                let run = several.then_some(index);
                roads.add(road, run, left, right);
            }
        }
        roads
    }

    /// One stretch of road on the ground: its outline, and its edges as breaklines
    /// unless it is a movement through a junction.
    fn add(
        &mut self,
        road: &roadgen_core::map::Road,
        run: Option<usize>,
        left: Vec<Point3>,
        right: Vec<Point3>,
    ) {
        if left.len() < 2 || right.len() < 2 {
            return;
        }
        let ring: Vec<PlanPoint> = plan_of(&left)
            .into_iter()
            .chain(plan_of(&right).into_iter().rev())
            .collect();
        self.outlines.push((box_of(&ring), ring));
        if road.is_connector() {
            return;
        }
        let name = road.id.local_name();
        for (side, points) in [("left", left), ("right", right)] {
            let points = split(&points, self.spacing);
            self.rails.insert_polyline(&plan_of(&points));
            self.edges.push(Constraint {
                kind: "road_edge".into(),
                key: match run {
                    Some(run) => format!("road/{name}/{side}/{run}"),
                    None => format!("road/{name}/{side}"),
                },
                points,
                closed: false,
            });
        }
    }

    /// Within `reach` of a road's edge, or on a road.
    fn near(&self, p: PlanPoint, reach: f64) -> bool {
        self.rails.within(p, reach).is_some()
            || self
                .outlines
                .iter()
                .any(|(b, ring)| within_bounds(b, p, 0.0) && ring_contains(ring, p))
    }
}

/// A place's line cut back where a road runs through it: the stretches clear of
/// every road, each an open line of its own, or the line whole.
fn clear_of(roads: &Roads, line: Line) -> Vec<Constraint> {
    let kept: Vec<bool> = line
        .points
        .iter()
        .map(|p| !roads.near([p.x, p.y], ROAD_CLEARANCE))
        .collect();
    if kept.iter().all(|&ok| ok) {
        return vec![Constraint {
            kind: line.kind.into(),
            key: line.key,
            points: line.points,
            closed: line.closed,
        }];
    }
    let count = line.points.len();
    let mut pieces = Vec::new();
    let mut run: Vec<Point3> = Vec::new();
    // A closed line starts just after a gap, so a stretch across its seam stays one.
    let start = if line.closed {
        kept.iter().position(|&ok| !ok).map_or(0, |gap| gap + 1)
    } else {
        0
    };
    for step in 0..count {
        let index = (start + step) % count;
        if kept[index] {
            run.push(line.points[index]);
        } else if !run.is_empty() {
            pieces.push(std::mem::take(&mut run));
        }
    }
    if !run.is_empty() {
        pieces.push(run);
    }
    let pieces: Vec<Vec<Point3>> = pieces
        .into_iter()
        .filter(|piece| piece.len() >= 2)
        .collect();
    let several = pieces.len() > 1;
    pieces
        .into_iter()
        .enumerate()
        .map(|(index, points)| Constraint {
            kind: line.kind.into(),
            key: if several {
                format!("{}/{index}", line.key)
            } else {
                line.key.clone()
            },
            points,
            closed: false,
        })
        .collect()
}

/// The country's height before it rolls, read off the roads it meets: every lane a
/// vehicle drives on — a pavement stands above the road and would bring the ground
/// up through it — and `anchors`, the heights of the parts' rims and toes. Not a
/// road in one of `holes`, which a part shapes; not one of the `floating` roads,
/// which the land is cut and filled to meet rather than the other way round; and
/// not a road on a bridge or in a tunnel, which is off the ground.
pub(crate) fn base_field(
    source: &Map,
    ground: &GroundSpec,
    holes: &[Vec<PlanPoint>],
    anchors: Vec<Point3>,
    floating: &[roadgen_core::id::RoadId],
) -> Option<Field> {
    let holes = Rings::of(holes);
    let carried = crate::structures::Carried::of(source);
    let off_ground = |road: &roadgen_core::id::RoadId| {
        floating.contains(road)
            || source
                .road(road)
                .is_some_and(|r| roadgen_core::structure::connector_carried(source, r))
    };
    let samples: Vec<Point3> = source
        .lanes
        .iter()
        .filter(|lane| {
            !matches!(lane.lane_type, roadgen_core::semantics::LaneType::Sidewalk)
                && !off_ground(&lane.road)
        })
        .filter_map(|lane| lane.centerline.to_polyline(source.metadata.sampling).ok())
        .flat_map(|line| line.points().to_vec())
        .collect();
    let mut floating_lines = Segments::new(20.0);
    for road in floating.iter().filter_map(|road| source.road(road)) {
        if let Ok(line) = road.reference_line.to_polyline(source.metadata.sampling) {
            floating_lines.insert_polyline(&plan_of(line.points()));
        }
    }
    let samples = with_reference_lines(source, samples)
        .into_iter()
        .filter(|p| !holes.contain([p.x, p.y]))
        .filter(|p| !carried.contains(p))
        .filter(|p| floating_lines.within([p.x, p.y], 0.5).is_none())
        .chain(anchors)
        .collect();
    Field::from_samples(
        samples,
        &[],
        ground.margin + ground.cell,
        ground.cell,
        ground.fixed,
    )
}

/// Builds the land round every road on `map` and `forms`, and puts it on the map as
/// one TIN surface with its breaklines.
pub(crate) fn generate(
    map: &mut UnvalidatedMap,
    land: &Land,
    forms: Landforms,
    kept: &Kept,
) -> Result<(TinSurfaceId, Report), Error> {
    land.ground.check().map_err(Error::Spec)?;
    let surface_id = TinSurfaceId::new(&land.name);
    // One land per map. Every land is built round every road on the map, so a
    // second would lie over the first — and two TINs over one plan are two
    // heights at a point, which nothing downstream can choose between.
    if let Some(existing) = map.as_map().tin_surfaces.iter().next() {
        return Err(Error::Spec(format!(
            "the map already states its land as {}; a map states it once, and a \
             second place's land would lie over it",
            existing.id
        )));
    }
    let ground = &land.ground;
    let source = map.as_map();
    let roads = Roads::of(source, land.ground.cell);
    // Where the land's own points stay put it is triangulated in blocks, so that what is
    // done again after an edit is what the edit reaches. Not where something digs or
    // heaps it, or a structure is over or under it: those shape it from side to side.
    let in_blocks = ground.fixed
        && forms.holes.is_empty()
        && forms.levels.is_empty()
        && forms.floating.is_empty()
        && source.structures.is_empty();

    let Landforms {
        lines,
        levels,
        holes,
        flats,
        mut anchors,
        measured,
        rises,
        floating,
    } = forms;
    // What was measured beyond where the land would end widens it, and what was
    // measured says what the country's height is where nothing was.
    anchors.extend(measured.iter().copied());
    let zones = super::structures::Zones::of(source, ground.cell);
    // The roads' edges first: where anything else would cross one, the road wins.
    let mut constraints: Vec<Constraint> = roads
        .edges
        .iter()
        .map(|edge| Constraint {
            kind: edge.kind.clone(),
            key: edge.key.clone(),
            points: edge.points.clone(),
            closed: false,
        })
        .collect();
    for line in lines {
        constraints.extend(clear_of(&roads, line));
    }

    // Every line the land breaks along, to keep the ground's own points off them,
    // and everything the place is made of — its lines, its roads, its buildings,
    // its flats — to keep the country's roll off it.
    let mut lines = Segments::new(ground.cell);
    let mut features = Segments::new(40.0);
    for constraint in &constraints {
        let plan = plan_of(&constraint.points);
        lines.insert_polyline(&plan);
        features.insert_polyline(&plan);
    }
    for ring in holes.iter().chain(&flats) {
        features.insert_ring(ring);
    }
    for part in source.building_parts.iter() {
        features.insert_ring(&plan_of(part.solid.footprint.points()));
    }

    // The extent: everything above, and the margin round it.
    let mut bounds = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    let mut widen = |p: PlanPoint| {
        bounds = [
            bounds[0].min(p[0]),
            bounds[1].min(p[1]),
            bounds[2].max(p[0]),
            bounds[3].max(p[1]),
        ];
    };
    constraints
        .iter()
        .flat_map(|c| c.points.iter())
        .for_each(|p| widen([p.x, p.y]));
    flats.iter().flatten().copied().for_each(&mut widen);
    zones.rings().flatten().copied().for_each(&mut widen);
    measured.iter().for_each(|p| widen([p.x, p.y]));
    if !bounds[0].is_finite() {
        return Err(Error::Spec(
            "there is nothing on the map to build land round".into(),
        ));
    }

    // The height the country sits at, before it rolls.
    let field = match land.base {
        Base::Level(_) => None,
        Base::Roads => base_field(source, ground, &holes, anchors, &floating),
    };
    let base = |x: f64, y: f64| match (land.base, &field) {
        (Base::Level(z), _) => z,
        (Base::Roads, Some(field)) => field.height(x, y),
        (Base::Roads, None) => 0.0,
    };
    let in_flat = Rings::of(&flats);
    let in_hole = Rings::of(&holes);
    let height = |x: f64, y: f64| -> f64 {
        let flat = in_flat.contain([x, y]);
        let distance = features.within([x, y], ROLLING).unwrap_or(ROLLING);
        let weight = if flat {
            0.0
        } else {
            smoothstep(QUIET, ROLLING, distance)
        };
        let natural = base(x, y)
            + rises.iter().map(|rise| rise.at([x, y])).sum::<f64>()
            + ground.relief * weight * noise::fractal(x, y, ground.wavelength, land.seed);
        zones.adjust(x, y, natural)
    };

    // The free points: the country on a grid, and the levels.
    let (cell, margin) = (ground.cell, ground.margin);
    let (x0, y0) = (
        grid_start(bounds[0] - margin, cell, ground.fixed),
        grid_start(bounds[1] - margin, cell, ground.fixed),
    );
    let columns = ((bounds[2] + margin - x0) / cell).ceil() as usize;
    let rows = ((bounds[3] + margin - y0) / cell).ceil() as usize;
    let off_lines = |p: PlanPoint, reach: f64| lines.within(p, reach).is_none();
    let mut free: Vec<Point3> = Vec::new();
    // The measured points, one to a square a tenth of a cell across, and the country's
    // own only where none was measured near.
    let fine = cell / 10.0;
    let square =
        |p: PlanPoint, size: f64| [(p[0] / size).floor() as i64, (p[1] / size).floor() as i64];
    let mut taken = std::collections::HashSet::new();
    let mut known = std::collections::HashSet::new();
    for point in &measured {
        let p = [point.x, point.y];
        if in_hole.contain(p) || roads.near(p, 0.5) || !off_lines(p, fine) {
            continue;
        }
        if taken.insert(square(p, fine)) {
            free.push(*point);
            known.insert(square(p, cell));
        }
    }
    let measured_near = |p: PlanPoint| {
        let [x, y] = square(p, cell);
        (-1..=1).any(|i| (-1..=1).any(|j| known.contains(&[x + i, y + j])))
    };
    // The country's own point at a place, where it has one.
    let own = |p: PlanPoint| -> Option<Point3> {
        let taken = in_hole.contain(p)
            || roads.near(p, cell * 0.5)
            || !off_lines(p, cell * 0.45)
            || (!known.is_empty() && measured_near(p));
        (!taken).then(|| Point3::new(p[0], p[1], height(p[0], p[1])))
    };
    let node = |i: usize, j: usize| [x0 + cell * i as f64, y0 + cell * j as f64];
    if in_blocks {
        let seams = Seams::over(
            [x0, y0, node(columns, rows)[0], node(columns, rows)[1]],
            cell,
        );
        // Everything `own` and `height` read of what is within a box, and of what is
        // everywhere the same.
        let mut same = Keyed::new();
        same.value(cell)
            .value(ground.relief)
            .value(ground.wavelength);
        same.number(land.seed);
        if let Base::Level(z) = land.base {
            same.value(z);
        }
        let same = same.done();
        let crests: Vec<[f64; 4]> = rises
            .iter()
            .map(|rise| grown(box_of(&rise.crest), rise.half_width))
            .collect();
        let outlines = roads.outlines.iter().map(|(b, _)| grown(*b, cell));
        let outlines = seams.filed(outlines);
        let read = |block: Block, key: &mut Keyed| {
            let bounds = seams.bounds(block);
            key.key(same);
            // How near they are is how much the country rolls.
            if ground.relief != 0.0 {
                for segment in features.around(grown(bounds, ROLLING)) {
                    key.plan(segment);
                }
            }
            key.number(0);
            for ring in flats.iter().filter(|ring| overlap(box_of(ring), bounds)) {
                key.plan(ring);
            }
            key.number(0);
            for (rise, crest) in rises.iter().zip(&crests) {
                if overlap(*crest, bounds) {
                    key.plan(&rise.crest)
                        .value(rise.half_width)
                        .value(rise.height);
                }
            }
            key.number(0);
            for height in field.iter().flat_map(|field| field.over(bounds)) {
                key.value(height);
            }
            for &index in outlines.get(&block).into_iter().flatten() {
                key.plan(&roads.outlines[index].1);
            }
        };
        let country = Country {
            own: &own,
            height: &height,
            read: &read,
        };
        let (tin, breaklines) = in_blocks_of(&seams, cell, constraints, &free, country, kept)?;
        return put(map, land, surface_id, tin, breaklines);
    }
    for j in 0..=rows {
        for i in 0..=columns {
            free.extend(own(node(i, j)));
        }
    }
    let step = (cell / 2.0).max(ground.spacing);
    for level in &levels {
        let (lo, hi) = level.ring.iter().fold(
            ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
            |(lo, hi), p| {
                (
                    [lo[0].min(p[0]), lo[1].min(p[1])],
                    [hi[0].max(p[0]), hi[1].max(p[1])],
                )
            },
        );
        let mut closed = level.ring.clone();
        if let Some(&first) = level.ring.first() {
            closed.push(first);
        }
        let mut y = lo[1] + step / 2.0;
        while y < hi[1] {
            let mut x = lo[0] + step / 2.0;
            while x < hi[0] {
                let p = [x, y];
                if ring_contains(&level.ring, p)
                    && polyline_distance(p, &closed) > step * 0.45
                    && !roads.near(p, step * 0.5)
                    && off_lines(p, step * 0.45)
                {
                    free.push(Point3::new(x, y, level.height(p)));
                }
                x += step;
            }
            y += step;
        }
    }

    let (tin, breaklines) = tin::build(free, constraints)?;
    put(map, land, surface_id, tin, breaklines)
}

/// The country, wherever it is asked about.
struct Country<'a> {
    /// Its own point at a place, where it has one.
    own: &'a (dyn Fn(PlanPoint) -> Option<Point3> + Sync),
    height: &'a (dyn Fn(f64, f64) -> f64 + Sync),
    /// Adds up all that those two are worked out from inside a block.
    read: &'a (dyn Fn(Block, &mut Keyed) + Sync),
}

/// The land triangulated in blocks, through what is `measured` of it.
fn in_blocks_of(
    seams: &Seams,
    cell: f64,
    constraints: Vec<Constraint>,
    measured: &[Point3],
    country: Country,
    kept: &Kept,
) -> Result<(Tin, Vec<tin::Breakline>), TinError> {
    let Country { own, height, read } = country;
    let constraints: Vec<Constraint> = constraints
        .into_iter()
        .map(|constraint| {
            let mut points = tin::thinned(&constraint.points, constraint.closed);
            if constraint.closed {
                points.extend(points.first().copied());
            }
            Constraint {
                points: seams.crossed(&points, tin::CLOSEST),
                ..constraint
            }
        })
        .collect();

    // What was measured near a seam says how high it is there.
    let mut near: Grid<Point3> = Grid::new(cell);
    let mut within: HashMap<Block, Vec<Point3>> = HashMap::new();
    for &point in measured {
        near.insert([point.x, point.y], [point.x, point.y], point);
        let block = seams.block_at(point.x, point.y);
        let [west, south, east, north] = seams.bounds(block);
        let inside = [
            point.x - west,
            point.y - south,
            east - point.x,
            north - point.y,
        ];
        if inside.into_iter().fold(f64::INFINITY, f64::min) > cell / 20.0 {
            within.entry(block).or_default().push(point);
        }
    }
    let measured_at = |x: f64, y: f64| {
        let at = Point3::new(x, y, 0.0);
        let mut sum = [0.0, 0.0];
        for point in near.around(x, y) {
            let distance = point.horizontal_distance_to(at);
            if distance < cell {
                let weight = (1.0 - distance / cell).powi(2) / (distance * distance + 1e-6);
                sum = [sum[0] + weight * point.z, sum[1] + weight];
            }
        }
        (sum[1] > 0.0).then(|| sum[0] / sum[1])
    };
    // Every cell along a seam: finer than that where the land is known to be.
    let stop = &|x: f64, y: f64, whole: bool| match measured_at(x, y) {
        Some(z) => Some(Point3::new(x, y, z)),
        None => whole.then(|| own([x, y])).flatten(),
    };
    // A corner cannot be left out, and near a line of the land is at the line's height.
    let mut lines: Grid<(Point3, Point3)> = Grid::new(cell);
    for pair in constraints.iter().flat_map(|c| c.points.windows(2)) {
        let (a, b) = (pair[0], pair[1]);
        let (low, high) = ([a.x.min(b.x), a.y.min(b.y)], [a.x.max(b.x), a.y.max(b.y)]);
        lines.insert(low, high, (a, b));
    }
    let corner = |x: f64, y: f64| {
        let z = measured_at(x, y).unwrap_or_else(|| height(x, y));
        let nearest = lines
            .around(x, y)
            .map(|&(a, b)| {
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                let along = (x - a.x) * dx + (y - a.y) * dy;
                let on = a.lerp(b, (along / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0));
                (on.horizontal_distance_to(Point3::new(x, y, 0.0)), on.z)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let z = match nearest {
            Some((distance, line)) => line + (z - line) * smoothstep(0.0, cell, distance),
            None => z,
        };
        Point3::new(x, y, z)
    };

    let blocks: Vec<Block> = seams.blocks().collect();
    let wanted: Vec<(Place, Key)> = each(&blocks, |&block| {
        let bounds = seams.bounds(block);
        let mut key = Keyed::new();
        read(block, &mut key);
        let [west, south, east, north] = grown(bounds, 2.0 * cell);
        for point in near.covering([west, south], [east, north]) {
            key.points(&[*point]);
        }
        key.number(0);
        for [x, y] in corners(bounds) {
            for &(a, b) in lines.around(x, y) {
                key.points(&[a, b]);
            }
        }
        (place(bounds), key.done())
    });
    let bare = kept.bare.renew(&wanted, |index| {
        let block = blocks[index];
        let mut free = within.get(&block).cloned().unwrap_or_default();
        free.extend(seams.inner(block, cell).filter_map(own));
        Bare::of(seams.bounds(block), cell, free, stop, corner)
    });
    tin::build_in_blocks(seams, &constraints, &bare, &kept.tin)
}

/// Puts the land on the map, as a surface and its breaklines.
fn put(
    map: &mut UnvalidatedMap,
    land: &Land,
    surface_id: TinSurfaceId,
    tin: Tin,
    breaklines: Vec<tin::Breakline>,
) -> Result<(TinSurfaceId, Report), Error> {
    let report = Report {
        nodes: tin.nodes().len(),
        triangles: tin.triangles().len(),
        breaklines: breaklines.len(),
    };
    let target = map.as_map_mut();
    let mut ids = Vec::with_capacity(breaklines.len());
    for breakline in breaklines {
        let id = TinBreaklineId::new(format!("{}/{}", land.name, breakline.key));
        target
            .tin_breaklines
            .insert(
                id.clone(),
                TinBreakline {
                    id: id.clone(),
                    surface: surface_id.clone(),
                    kind: breakline.kind,
                    line: breakline.line,
                },
            )
            .map_err(|duplicate| Error::Duplicate(duplicate.0.to_string()))?;
        ids.push(id);
    }
    target
        .tin_surfaces
        .insert(
            surface_id.clone(),
            TinSurface {
                id: surface_id.clone(),
                site: land.site.clone(),
                breaklines: ids,
                tin,
            },
        )
        .map_err(|duplicate| Error::Duplicate(duplicate.0.to_string()))?;
    Ok((surface_id, report))
}

/// Puts a land cover on the map: `key` within the place `name`, of `kind`, over
/// `ring`, lying on `surface`.
pub fn cover(
    map: &mut Map,
    name: &str,
    key: &str,
    kind: &str,
    ring: Vec<Point3>,
    site: Option<&SiteId>,
    surface: Option<&TinSurfaceId>,
) -> Result<LandCoverId, Error> {
    let id = LandCoverId::new(format!("{name}/{key}"));
    map.land_covers
        .insert(
            id.clone(),
            LandCover {
                id: id.clone(),
                site: site.cloned(),
                kind: kind.into(),
                area: Footprint::new(ring)?,
                draped_on: surface.cloned(),
            },
        )
        .map_err(|duplicate| Error::Duplicate(duplicate.0.to_string()))?;
    Ok(id)
}
