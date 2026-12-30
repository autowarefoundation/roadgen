//! Lowers a [`ValidatedMap`] onto an Autoware-ready Lanelet2 map.
//!
//! The Lanelet2 data model, the OSM XML writer and the projections all come from
//! [`simple_lanelet2`](https://github.com/hakuturu583/simple_lanelet2); no node, way
//! or relation is assembled by hand here. This crate decides only which IR object
//! becomes which Lanelet2 primitive:
//!
//! ```text
//!   Lane                    → Lanelet
//!   3D left/right boundary  → LineString3d
//!   Geometry point          → Point3d
//!   Lane centreline         → the lanelet's `centerline` member
//!   Traffic rules           → RegulatoryElement
//!   Topology                → shared boundary points
//! ```
//!
//! ## How connectivity survives
//!
//! Lanelet2 has no successor tag. Two lanelets are continuous when the last points
//! of their boundaries *are* the first points of the next one's — the same objects,
//! not merely the same coordinates. So every vertex is interned by position: two
//! lanes that the IR says are connected end up sharing point objects, and a Lanelet2
//! routing graph then finds the same topology the IR holds. Lateral adjacency works
//! the same way, through the shared boundary linestring between neighbouring lanes.
//!
//! ## Tracing ids back to the IR
//!
//! Every id here comes from a counter, in the order the primitives are built, so no
//! lanelet id can be worked out from the IR alone. The `_traced` entry points return
//! a [`Trace`] read off the same tables the export built the map from, naming each
//! lanelet, linestring and regulatory element as `lanelet:<id>`, `linestring:<id>`
//! and `regulatory_element:<id>`. Points are left out: there are far more of them
//! than anything else, and none has an IR element of its own.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ll2_core::attribute::AttributeMap;
use ll2_core::id::Id;
use ll2_core::lanelet::Lanelet;
use ll2_core::linestring::LineString;
use ll2_core::map::{LaneletMap, Primitive};
use ll2_core::point::Point;
use ll2_core::regelem::{roles, RegElemKind, RegulatoryElement, RuleParameter, RuleParameterMap};
use ll2_io::osm::WriteParams;
pub use ll2_projection::{GpsPoint, Projector};
use ll2_projection::{LocalCartesian, Origin, ProjectionError, Utm};

use roadgen_core::geometry::{Curve3, Point3, SamplingConfig};
use roadgen_core::id::{LaneId, ObjectId, RoadId};
use roadgen_core::map::{Lane, Map, Projection};
use roadgen_core::semantics::{MapObjectKind, ObjectGeometry, TrafficRule};
use roadgen_core::topology::Direction;
use roadgen_core::trace::{IrRef, Relation, Trace};
use roadgen_core::validation::ValidatedMap;

mod error;
mod grid;
pub mod read;
mod tags;

pub use error::ExportError;
pub use grid::MgrsGrid;

/// Positions this close together are the same vertex.
///
/// A micrometre: far below anything a generated map means to distinguish, and far
/// above the rounding of the arithmetic that produced two boundary endpoints which
/// ought to coincide exactly.
const WELD_TOLERANCE: f64 = 1e-6;

/// Builds the Lanelet2 map.
pub fn to_lanelet_map(map: &ValidatedMap) -> Result<Arc<LaneletMap>, ExportError> {
    Ok(to_lanelet_map_traced(map)?.0)
}

/// Builds the Lanelet2 map, and the trace of which IR element became which of its
/// primitives.
pub fn to_lanelet_map_traced(map: &ValidatedMap) -> Result<(Arc<LaneletMap>, Trace), ExportError> {
    Exporter::new(map)?.run()
}

/// Builds the Lanelet2 map and renders it as OSM XML.
pub fn to_osm_xml(map: &ValidatedMap) -> Result<String, ExportError> {
    Ok(to_osm_xml_traced(map)?.0)
}

/// Builds the Lanelet2 map, renders it as OSM XML, and traces it.
///
/// The OSM writer keeps every primitive's id, so the trace of the in-memory map is
/// also the trace of the XML.
pub fn to_osm_xml_traced(map: &ValidatedMap) -> Result<(String, Trace), ExportError> {
    let (lanelet_map, trace) = to_lanelet_map_traced(map)?;
    let projector = projector_for(map)?;
    let (document, problems) = ll2_io::save::from_map(&lanelet_map, projector.as_ref());
    if !problems.is_empty() {
        return Err(ExportError::Serialization(problems.join("; ")));
    }
    let xml = document.to_xml(WriteParams {
        josm_upload: false,
        josm_format_elevation: false,
    });
    Ok((xml, trace))
}

/// Writes the map as a `.osm` Lanelet2 file.
pub fn write(map: &ValidatedMap, path: impl AsRef<Path>) -> Result<(), ExportError> {
    write_traced(map, path).map(drop)
}

/// Writes the map as a `.osm` Lanelet2 file, and returns the trace of what it wrote,
/// with the file among its [`files`](Trace::files).
pub fn write_traced(map: &ValidatedMap, path: impl AsRef<Path>) -> Result<Trace, ExportError> {
    let (xml, mut trace) = to_osm_xml_traced(map)?;
    std::fs::write(path.as_ref(), xml)
        .map_err(|error| ExportError::Io(format!("{}: {error}", path.as_ref().display())))?;
    trace.files.push(PathBuf::from(path.as_ref()));
    Ok(trace)
}

/// Constraints Lanelet2 imposes that the IR does not.
///
/// Lanelet2 expresses continuity through shared vertices, so two lanes the IR calls
/// connected whose boundaries do not actually coincide would export as a map whose
/// routing graph is missing an edge. Validation already checks that for the default
/// tolerance; this repeats it against the tighter tolerance the welding uses.
pub fn check(map: &ValidatedMap) -> Vec<String> {
    let mut problems = Vec::new();
    let config = map.metadata.sampling;
    if !map.tin_surfaces.is_empty() || !map.land_covers.is_empty() {
        problems.push(format!(
            "Lanelet2 has no terrain and no land cover, so \
             the map's {} TIN surfaces and {} land covers are not written",
            map.tin_surfaces.len(),
            map.land_covers.len()
        ));
    }

    if !map.buildings.is_empty() {
        problems.push(format!(
            "Lanelet2 describes the road and what governs it, not what stands beside \
             it, so the map's {} buildings ({} parts) are not written",
            map.buildings.len(),
            map.building_parts.len()
        ));
    }

    // Lanelet2 has no tag for a bridge or a tunnel. A lanelet on a deck is a lanelet
    // whose boundaries are high, and that is all a consumer can tell: the heights
    // are what keep a motorway's lanelets apart from the street's beneath them.
    if !map.structures.is_empty() {
        problems.push(format!(
            "Lanelet2 has no tag for a bridge or a tunnel, so the map's {} structures \
             survive only as the heights of the lanelets they carry, and their decks, \
             piers and portals are not written",
            map.structures.len()
        ));
    }

    // An MGRS map has to fit inside one 100 km square. Checking the corners of every
    // lane is enough to find a map that does not, and says so before the export turns
    // it into a file whose far end is in the wrong place.
    match LocalCoordinates::for_map(map) {
        Err(error) => problems.push(error.to_string()),
        Ok(coordinates @ LocalCoordinates::Mgrs { .. }) => {
            for lane in map.lanes.iter() {
                for curve in [&lane.left_boundary, &lane.right_boundary] {
                    for point in [curve.start_point(), curve.end_point()] {
                        if let Err(error) = coordinates.of(point) {
                            problems.push(format!("lane {}: {error}", lane.id));
                            return problems;
                        }
                    }
                }
            }
        }
        Ok(LocalCoordinates::AsIs) => {}
    }

    // A shoulder, a border or a parking strip becomes no lanelet at all — see
    // `tags::lanelet_subtype` — which is a whole lane gone rather than a detail of
    // one, so it is said here the way the other exporters say what they drop.
    let mut dropped: BTreeMap<&str, usize> = BTreeMap::new();
    for lane in map.lanes.iter() {
        if tags::lanelet_subtype(lane.lane_type).is_none() {
            *dropped.entry(lane.lane_type.as_str()).or_default() += 1;
        }
    }
    if !dropped.is_empty() {
        let counts: Vec<String> = dropped
            .iter()
            .map(|(lane_type, count)| format!("{count} {lane_type}"))
            .collect();
        problems.push(format!(
            "a lanelet is a lane traffic or pedestrians move along, so the map's {} \
             lanes are not written; the road surface they occupy is not in the map",
            counts.join(", ")
        ));
    }

    for connection in map.connections.iter() {
        let (Some(from), Some(to)) = (
            map.lanes.get(&connection.from.lane),
            map.lanes.get(&connection.to.lane),
        ) else {
            continue;
        };
        let (Ok(from_travel), Ok(to_travel)) =
            (from.travel_geometry(config), to.travel_geometry(config))
        else {
            continue;
        };
        let gap = from_travel
            .left
            .end_point()
            .distance_to(to_travel.left.start_point())
            .max(
                from_travel
                    .right
                    .end_point()
                    .distance_to(to_travel.right.start_point()),
            );
        if gap > WELD_TOLERANCE {
            problems.push(format!(
                "connection {} joins boundaries that are {gap:.9} m apart; Lanelet2 \
                 expresses continuity through shared points, so the lanelets will not \
                 be continuous",
                connection.id
            ));
        }
    }
    problems
}

/// The projector that turns the map's metric coordinates back into latitude and
/// longitude for the OSM file.
///
/// An MGRS map is written about its origin like any other, so its latitudes and
/// longitudes come from the same local projection; what MGRS changes is the metric
/// position reported alongside them, which [`local_coordinates`] works out per node.
///
/// Heights are the map's own throughout: a node's `ele` is its `z`, as it is in every
/// other export, and a map loaded back through this projector gets that `z` again —
/// which is what Autoware's MGRS, UTM and local projectors do with `ele`.
pub fn projector_for(map: &ValidatedMap) -> Result<Box<dyn Projector>, ExportError> {
    let origin = Origin::new(GpsPoint::new(
        map.metadata.origin.latitude(),
        map.metadata.origin.longitude(),
        map.metadata.origin.altitude(),
    ));
    Ok(match map.metadata.projection {
        Projection::LocalCartesian | Projection::Mgrs => {
            Box::new(OwnHeights(LocalCartesian::new(origin)))
        }
        Projection::Utm => Box::new(OwnHeights(
            Utm::new(origin, true, false)
                .map_err(|error| ExportError::Projection(error.message().to_owned()))?,
        )),
    })
}

/// A projector that keeps the map's own heights.
///
/// A local Cartesian projection's reverse hands back the *ellipsoidal* height of an
/// east/north/up point — the origin's altitude, plus `z`, plus the amount the
/// ellipsoid falls away beneath the tangent plane, which is d²/2R and already 3 m at
/// 6 km out. Written as `ele`, that puts the Lanelet2 map that far above the
/// OpenDRIVE, SUMO, ClipGT and CARLA exports of the same IR, all of which carry the
/// map's `z`, and above the plain OSM export, whose `ele` is `z` too. The
/// latitude and longitude are the projection's; the height stays the map's.
struct OwnHeights<P: Projector>(P);

impl<P: Projector> Projector for OwnHeights<P> {
    fn forward(&self, point: GpsPoint) -> Result<[f64; 3], ProjectionError> {
        let projected = self.0.forward(point)?;
        Ok([projected[0], projected[1], point.ele])
    }

    fn reverse(&self, point: [f64; 3]) -> Result<GpsPoint, ProjectionError> {
        let position = self.0.reverse(point)?;
        Ok(GpsPoint::new(position.lat, position.lon, point[2]))
    }

    fn origin(&self) -> Origin {
        self.0.origin()
    }
}

/// The MGRS square a map's coordinates are reported in, if it uses that projection.
pub fn grid_for(map: &ValidatedMap) -> Result<Option<MgrsGrid>, ExportError> {
    match map.metadata.projection {
        Projection::Mgrs => Ok(Some(MgrsGrid::containing(map.metadata.origin)?)),
        _ => Ok(None),
    }
}

/// How a node's `local_x` and `local_y` are worked out.
///
/// Public because it is the frame Autoware reads everything beside the Lanelet2
/// map in — a point-cloud map written for the same map has to agree with it point
/// for point, MGRS included.
pub enum LocalCoordinates {
    /// The map's own metres, which is what every projection but MGRS reports.
    AsIs,
    /// Metres within an MGRS square, computed for each node from its own position.
    Mgrs {
        grid: MgrsGrid,
        projector: LocalCartesian,
    },
}

impl LocalCoordinates {
    pub fn for_map(map: &ValidatedMap) -> Result<Self, ExportError> {
        match grid_for(map)? {
            None => Ok(LocalCoordinates::AsIs),
            Some(grid) => Ok(LocalCoordinates::Mgrs {
                grid,
                projector: LocalCartesian::new(Origin::new(GpsPoint::new(
                    map.metadata.origin.latitude(),
                    map.metadata.origin.longitude(),
                    map.metadata.origin.altitude(),
                ))),
            }),
        }
    }

    /// `point`'s `local_x` and `local_y`.
    pub fn of(&self, point: Point3) -> Result<(f64, f64), ExportError> {
        match self {
            LocalCoordinates::AsIs => Ok((point.x, point.y)),
            LocalCoordinates::Mgrs { grid, projector } => {
                let position = projector
                    .reverse([point.x, point.y, point.z])
                    .map_err(|error| ExportError::Projection(error.message().to_owned()))?;
                grid.locate(position)
            }
        }
    }
}

/// The tags of a lane boundary carrying `marking`.
fn boundary_attributes(marking: roadgen_core::semantics::BoundaryMarking) -> AttributeMap {
    let (kind, subtype) = tags::boundary_tags(marking.marking);
    let mut attributes = vec![("type", kind.to_owned())];
    if let Some(subtype) = subtype {
        attributes.push(("subtype", subtype.to_owned()));
    }
    if kind == "line_thin" || kind == "line_thick" {
        attributes.push(("color", marking.color.as_str().to_owned()));
    }
    tags::attributes(attributes)
}

/// `points` with a vertex at least every `config.max_segment_length` along each
/// straight piece between them.
///
/// A curve is sampled at that resolution, but a straight line is exactly its two
/// ends, and Autoware reads a lanelet as the vertices of its bounds: its path
/// generator places the ego on a lanelet by the path points that lanelet's vertices
/// give, and on a 50 m straight drawn as two vertices it finds none near the ego and
/// starts the path at the next lanelet -- past a stop line at its start. Autoware's
/// own maps are drawn a vertex every metre or so; this keeps the written lines as
/// dense as the curves beside them. The added vertices lie on the line, so the
/// geometry is unchanged.
///
/// As a curve is sampled into at most [`SamplingConfig::MAX_SEGMENTS`] pieces, the
/// vertices added to one line are at most that many less the pieces it had: a
/// resolution asked for from outside cannot ask for all the memory there is.
pub fn densified(points: &[Point3], config: SamplingConfig) -> Vec<Point3> {
    let mut budget = SamplingConfig::MAX_SEGMENTS.saturating_sub(points.len().saturating_sub(1));
    let mut out: Vec<Point3> = points.first().copied().into_iter().collect();
    for pair in points.windows(2) {
        let (from, to) = (pair[0], pair[1]);
        let steps = config
            .segments_for(from.horizontal_distance_to(to))
            .min(budget + 1);
        budget -= steps - 1;
        out.extend((1..steps).map(|step| from.lerp(to, step as f64 / steps as f64)));
        out.push(to);
    }
    out
}

/// Whether two boundary curves are the same line: the same vertices, to within the
/// welding tolerance.
fn same_line(a: &Curve3, b: &Curve3, config: SamplingConfig) -> Result<bool, ExportError> {
    let (a, b) = (a.to_polyline(config)?, b.to_polyline(config)?);
    Ok(a.len() == b.len()
        && a.points()
            .iter()
            .zip(b.points())
            .all(|(p, q)| p.distance_to(*q) <= WELD_TOLERANCE))
}

/// The type of a traffic light's lamp way, and its role in the light's regulatory
/// element: Autoware's, not Lanelet2's own.
const LIGHT_BULBS: &str = "light_bulbs";

/// Interns vertices so that coincident positions become one `Point`.
struct PointWelder {
    interned: HashMap<[i64; 3], Point>,
    next_id: i64,
    coordinates: LocalCoordinates,
}

impl PointWelder {
    fn new(first_id: i64, coordinates: LocalCoordinates) -> Self {
        PointWelder {
            interned: HashMap::new(),
            next_id: first_id,
            coordinates,
        }
    }

    fn key(point: Point3) -> [i64; 3] {
        let quantum = 1.0 / WELD_TOLERANCE;
        [
            (point.x * quantum).round() as i64,
            (point.y * quantum).round() as i64,
            (point.z * quantum).round() as i64,
        ]
    }

    /// The `Point` for this position, creating it the first time it is seen.
    fn intern(&mut self, point: Point3) -> Result<Point, ExportError> {
        if let Some(existing) = self.interned.get(&Self::key(point)) {
            return Ok(existing.clone());
        }
        let interned = self.tagged(point, Vec::new())?;
        self.interned.insert(Self::key(point), interned.clone());
        Ok(interned)
    }

    /// A `Point` of its own for this position, carrying `tags` besides its
    /// coordinates: a lamp of a traffic light, which no other way shares.
    fn tagged(
        &mut self,
        point: Point3,
        tags: Vec<(&'static str, String)>,
    ) -> Result<Point, ExportError> {
        let id = self.next_id;
        self.next_id += 1;
        // Autoware's OSM parsers read the metric position from `local_x`/`local_y`
        // rather than re-projecting the latitude and longitude, so both are written.
        // Which metres those are is the projection's business: the map's own, or the
        // position within an MGRS square.
        let (local_x, local_y) = self.coordinates.of(point)?;
        let mut attributes = vec![
            ("local_x", format!("{local_x:.6}")),
            ("local_y", format!("{local_y:.6}")),
        ];
        attributes.extend(tags);
        Ok(Point::new(
            id,
            point.x,
            point.y,
            point.z,
            tags::attributes(attributes),
        ))
    }
}

struct Exporter<'a> {
    map: &'a Map,
    lanelet_map: Arc<LaneletMap>,
    welder: PointWelder,
    next_id: i64,
    /// One linestring per cross-section edge, shared by the lanes either side of it —
    /// which is what makes two lanelets laterally adjacent.
    boundaries: HashMap<(RoadId, usize, i32), LineString>,
    /// The boundaries a lane does not share with its neighbour, because the two
    /// put the edge at different heights.
    own_boundaries: HashMap<(LaneId, i32), LineString>,
    lanelets: HashMap<LaneId, Lanelet>,
    objects: HashMap<ObjectId, Vec<LineString>>,
    /// The lanelet a crosswalk object became, besides its two linestrings.
    crosswalks: HashMap<ObjectId, Id>,
    /// The regulatory elements each traffic rule became, by its index in
    /// [`Map::rules`]: one, or one per stop line of a traffic light that stops at
    /// several. A rule missing here was written as nothing at all.
    regulatory_elements: BTreeMap<usize, Vec<Id>>,
    /// The lanelets a speed limit was written onto as a tag, by rule index.
    speed_limits: BTreeMap<usize, Vec<Id>>,
    /// The `light_bulbs` way of each traffic light that has lamps.
    bulbs: HashMap<ObjectId, LineString>,
    /// The `traffic_sign` regulatory element each stop sign became.
    stop_signs: HashMap<ObjectId, Id>,
}

impl<'a> Exporter<'a> {
    /// Lanelet2 ids are free-form positive integers; upstream reserves everything
    /// below 1000 for hand-written maps, so generated ids start above that.
    const FIRST_ID: Id = 1000;

    fn new(map: &'a ValidatedMap) -> Result<Self, ExportError> {
        Ok(Exporter {
            map: map.as_map(),
            lanelet_map: LaneletMap::new_map(),
            welder: PointWelder::new(Self::FIRST_ID, LocalCoordinates::for_map(map)?),
            // Points are numbered from `FIRST_ID` upwards and everything else from a
            // block above them, so that adding a vertex cannot renumber a lanelet.
            next_id: Self::FIRST_ID + 1_000_000,
            boundaries: HashMap::new(),
            own_boundaries: HashMap::new(),
            lanelets: HashMap::new(),
            objects: HashMap::new(),
            crosswalks: HashMap::new(),
            regulatory_elements: BTreeMap::new(),
            speed_limits: BTreeMap::new(),
            bulbs: HashMap::new(),
            stop_signs: HashMap::new(),
        })
    }

    fn config(&self) -> SamplingConfig {
        self.map.metadata.sampling
    }

    fn take_id(&mut self) -> Id {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn run(mut self) -> Result<(Arc<LaneletMap>, Trace), ExportError> {
        self.build_boundaries()?;
        self.build_lanelets()?;
        self.build_objects()?;
        self.build_rules()?;
        self.build_stop_signs()?;
        let trace = self.trace();
        Ok((self.lanelet_map, trace))
    }

    /// Folds the tables the map was built from into a trace.
    ///
    /// It walks the IR's own arenas rather than the hash maps, so two exports of the
    /// same map give the same trace, link for link.
    fn trace(&self) -> Trace {
        let mut trace = Trace::new("lanelet2");

        // A boundary between two lanelets is one linestring both refer to — the very
        // sharing that makes them neighbours — so each lane is only part of the
        // reason it exists. Counted by id, since an inverted bound is the same line.
        let mut bound_users: HashMap<Id, usize> = HashMap::new();
        for lanelet in self.lanelets.values() {
            for bound in [lanelet.left_bound(), lanelet.right_bound()] {
                *bound_users.entry(bound.id()).or_default() += 1;
            }
        }

        for lane in self.map.lanes.iter() {
            let Some(lanelet) = self.lanelets.get(&lane.id) else {
                continue;
            };
            let ir = IrRef::Lane(lane.id.clone());
            trace.link_as(
                ir.clone(),
                format!("lanelet:{}", lanelet.id()),
                Relation::Exact,
                "lanelet",
            );
            trace.link_as(
                ir.clone(),
                format!("linestring:{}", lanelet.centerline().id()),
                Relation::Exact,
                "centerline",
            );
            // The lanelet's bounds, which for a backward lane are the IR's swapped:
            // the role is the side the written element is on, the driver's.
            for (role, bound) in [
                ("left_boundary", lanelet.left_bound()),
                ("right_boundary", lanelet.right_bound()),
            ] {
                let relation =
                    Relation::shared_by(bound_users.get(&bound.id()).copied().unwrap_or(0));
                trace.link_as(
                    ir.clone(),
                    format!("linestring:{}", bound.id()),
                    relation,
                    role,
                );
            }
        }

        for object in self.map.objects.iter() {
            let Some(lines) = self.objects.get(&object.id) else {
                continue;
            };
            // A band is two lines; either one alone is only a piece of the object.
            let relation = if lines.len() == 1 {
                Relation::Exact
            } else {
                Relation::Part
            };
            for line in lines {
                trace.link(
                    object.id.clone(),
                    format!("linestring:{}", line.id()),
                    relation,
                );
            }
            if let Some(crosswalk) = self.crosswalks.get(&object.id) {
                trace.link_as(
                    object.id.clone(),
                    format!("lanelet:{crosswalk}"),
                    Relation::Exact,
                    "crosswalk",
                );
            }
            // A light's lamps are a way of their own, as its crosswalk lanelet is
            // for a crosswalk: the whole light again, seen as what it shows.
            if let Some(bulbs) = self.bulbs.get(&object.id) {
                trace.link_as(
                    object.id.clone(),
                    format!("linestring:{}", bulbs.id()),
                    Relation::Exact,
                    LIGHT_BULBS,
                );
            }
            // A stop sign is the rule it states as well as the sign that states it.
            if let Some(element) = self.stop_signs.get(&object.id) {
                trace.link_as(
                    object.id.clone(),
                    format!("regulatory_element:{element}"),
                    Relation::Exact,
                    "traffic_sign",
                );
            }
        }

        // A rule written as several elements is a part of each.
        for (index, elements) in &self.regulatory_elements {
            let relation = if elements.len() == 1 {
                Relation::Exact
            } else {
                Relation::Part
            };
            for element in elements {
                trace.link(
                    IrRef::Rule(*index),
                    format!("regulatory_element:{element}"),
                    relation,
                );
            }
        }
        // A speed limit is a tag on each lanelet it covers, and no lanelet is only
        // the limit, so each is a part of how the rule was written.
        for (index, lanelets) in &self.speed_limits {
            for lanelet in lanelets {
                trace.link_as(
                    IrRef::Rule(*index),
                    format!("lanelet:{lanelet}"),
                    Relation::Part,
                    "speed_limit",
                );
            }
        }
        trace
    }

    /// One linestring per cross-section edge of each road.
    ///
    /// The key is the *edge* — which cross-section, and which rank out from its
    /// origin — rather than the lateral offset, so two lanes that share a boundary
    /// keep sharing it when they taper and their offsets stop being a fixed number.
    fn build_boundaries(&mut self) -> Result<(), ExportError> {
        for road in self.map.roads.iter() {
            for section in 0..road.sections.len() {
                let lanes: Vec<Lane> = self
                    .map
                    .lanes_of_section(&road.id, section)
                    .into_iter()
                    .cloned()
                    .collect();
                // Left to right across the cross-section, so a boundary's id order
                // matches the way the road reads.
                let mut edges: Vec<(i32, &Curve3, roadgen_core::semantics::BoundaryMarking)> =
                    Vec::new();
                // An edge the two lanes either side of it put at different heights —
                // a kerb, where a raised pavement meets the carriageway — is two
                // lines, not one: each lane keeps its own.
                let mut own: Vec<(
                    LaneId,
                    i32,
                    &Curve3,
                    roadgen_core::semantics::BoundaryMarking,
                )> = Vec::new();
                for lane in &lanes {
                    for (rank, curve, marking) in [
                        (lane.left_edge, &lane.left_boundary, lane.left_marking),
                        (lane.right_edge, &lane.right_boundary, lane.right_marking),
                    ] {
                        // A junction connector's bounds are virtual: Autoware, like
                        // any HD map, has no line where a movement crosses a junction.
                        let marking = if road.is_connector() {
                            marking.through_junction()
                        } else {
                            marking
                        };
                        match edges.iter().find(|(existing, _, _)| *existing == rank) {
                            None => edges.push((rank, curve, marking)),
                            Some((_, shared, _)) => {
                                if !same_line(shared, curve, self.config())? {
                                    own.push((lane.id.clone(), rank, curve, marking));
                                }
                            }
                        }
                    }
                }
                edges.sort_by_key(|edge| std::cmp::Reverse(edge.0));

                for (lane, rank, curve, marking) in own {
                    let line = self.linestring(curve, boundary_attributes(marking))?;
                    self.own_boundaries.insert((lane, rank), line);
                }
                for (rank, curve, marking) in edges {
                    let line = self.linestring(curve, boundary_attributes(marking))?;
                    self.boundaries
                        .insert((road.id.clone(), section, rank), line);
                }
            }
        }
        Ok(())
    }

    fn linestring(
        &mut self,
        curve: &Curve3,
        attributes: AttributeMap,
    ) -> Result<LineString, ExportError> {
        let polyline = curve.to_polyline(self.config())?;
        let points = densified(polyline.points(), self.config())
            .into_iter()
            .map(|point| self.welder.intern(point))
            .collect::<Result<Vec<_>, ExportError>>()?;
        let id = self.take_id();
        let line = LineString::new(id, points, attributes);
        self.lanelet_map.add(Primitive::LineString(line.clone()));
        Ok(line)
    }

    fn boundary(&self, lane: &Lane, rank: i32) -> Result<LineString, ExportError> {
        if let Some(line) = self.own_boundaries.get(&(lane.id.clone(), rank)) {
            return Ok(line.clone());
        }
        self.boundaries
            .get(&(lane.road.clone(), lane.section, rank))
            .cloned()
            .ok_or_else(|| {
                ExportError::Unknown(format!(
                    "boundary of {} section {} at edge {rank}",
                    lane.road, lane.section
                ))
            })
    }

    fn build_lanelets(&mut self) -> Result<(), ExportError> {
        for lane in self.map.lanes.iter().cloned().collect::<Vec<_>>() {
            let Some(subtype) = tags::lanelet_subtype(lane.lane_type) else {
                continue;
            };
            let subtype = match self.map.road(&lane.road) {
                Some(road) => tags::road_subtype(subtype, road.form),
                None => subtype,
            };
            let inner_left = self.boundary(&lane, lane.left_edge)?;
            let inner_right = self.boundary(&lane, lane.right_edge)?;
            // A lanelet runs the way traffic does: for a backward lane that means
            // inverting both boundaries *and* swapping them, so that "left" is still
            // the driver's left.
            let (left, right) = match lane.direction {
                Direction::Forward => (inner_left, inner_right),
                Direction::Backward => (inner_right.invert(), inner_left.invert()),
            };

            let travel = lane.travel_geometry(self.config())?;
            let mut attributes = vec![
                ("type", "lanelet".to_owned()),
                ("subtype", subtype.to_owned()),
                ("location", self.location_of(&lane).to_owned()),
                ("one_way", tags::one_way(subtype).to_owned()),
                (tags::participant(subtype), "yes".to_owned()),
            ];
            if let Some(limit) = lane.speed_limit {
                // A bare number in a Lanelet2 `speed_limit` tag is km/h.
                attributes.push(("speed_limit", format!("{:.0}", limit.kph())));
            }
            // Autoware reads a lanelet with `turn_direction` as one inside an
            // intersection, and the value as the movement it makes there: a
            // junction connector's road lanelet, by how far it swings. A motorway
            // junction's connector is a slip road (`highway`), not an intersection.
            let connector = self
                .map
                .road(&lane.road)
                .is_some_and(|road| road.is_connector());
            if connector && subtype == "road" {
                let swing = travel.centerline.end_tangent()?.heading()
                    - travel.centerline.start_tangent()?.heading();
                attributes.push(("turn_direction", tags::turn_direction(swing).to_owned()));
            }

            let id = self.take_id();
            let lanelet = Lanelet::new(id, left, right, tags::attributes(attributes));

            // The IR's centreline is a generated 3D curve, not the midpoint of the
            // boundaries, so it is written out rather than left to be recomputed.
            let centerline = self.linestring(
                &travel.centerline,
                tags::attributes([("type", "centerline".to_owned())]),
            )?;
            lanelet.set_centerline(centerline);

            self.lanelet_map.add(Primitive::Lanelet(lanelet.clone()));
            self.lanelets.insert(lane.id.clone(), lanelet);
        }
        Ok(())
    }

    fn location_of(&self, lane: &Lane) -> &'static str {
        // Private land is private in town or out of it. A motorway or a slip road
        // is out of town by what it is, whatever the road type says about where it
        // runs.
        self.map
            .road(&lane.road)
            .map(|road| {
                if road.private {
                    "private"
                } else if road.form.is_controlled_access() {
                    "nonurban"
                } else {
                    road.road_type.lanelet2_location()
                }
            })
            .unwrap_or("urban")
    }

    fn build_objects(&mut self) -> Result<(), ExportError> {
        for object in self.map.objects.iter().cloned().collect::<Vec<_>>() {
            let kind = tags::object_type(&object.kind);
            let mut attributes = vec![("type", kind.to_owned())];
            match &object.kind {
                // A Lanelet2 traffic sign says which sign it is in its subtype, and
                // a regulatory element referring to one without a subtype is
                // rejected at load time.
                MapObjectKind::TrafficSign { code } => {
                    attributes.push(("subtype", tags::sign_subtype(code)))
                }
                MapObjectKind::TrafficLight { head } => {
                    attributes.push(("subtype", "red_yellow_green".into()));
                    if let Some(height) = head.height {
                        attributes.push(("height", format!("{height:.6}")));
                    }
                }
                MapObjectKind::Barrier { kind, height, .. } => {
                    attributes.push(("subtype", kind.clone()));
                    attributes.push(("height", format!("{height:.6}")));
                }
                _ => {}
            }

            let lines = match &object.geometry {
                ObjectGeometry::Point(position) => {
                    // A single position still has to be a way; give it the shortest
                    // possible extent along x so the file stays well formed.
                    let curve = Curve3::polyline([
                        *position,
                        Point3::new(position.x + 0.01, position.y, position.z),
                    ])?;
                    vec![self.linestring(&curve, tags::attributes(attributes))?]
                }
                ObjectGeometry::Line(curve) => {
                    vec![self.linestring(curve, tags::attributes(attributes))?]
                }
                ObjectGeometry::Band { left, right } => {
                    let left_line = self.linestring(left, tags::attributes(attributes.clone()))?;
                    let right_line = self.linestring(right, tags::attributes(attributes))?;
                    if object.kind == MapObjectKind::Crosswalk {
                        // A crosswalk is a lanelet in Lanelet2, not a marking.
                        let id = self.take_id();
                        let crosswalk = Lanelet::new(
                            id,
                            left_line.clone(),
                            right_line.clone(),
                            tags::attributes([
                                ("type", "lanelet".to_owned()),
                                ("subtype", "crosswalk".to_owned()),
                                ("location", "urban".to_owned()),
                                ("one_way", "no".to_owned()),
                                (tags::participant("crosswalk"), "yes".to_owned()),
                            ]),
                        );
                        self.crosswalks.insert(object.id.clone(), crosswalk.id());
                        self.lanelet_map.add(Primitive::Lanelet(crosswalk));
                    }
                    vec![left_line, right_line]
                }
            };
            if let (MapObjectKind::TrafficLight { head }, Some(light)) =
                (&object.kind, lines.first())
            {
                if !head.bulbs.is_empty() {
                    // Autoware's light_bulbs way: one point per lamp, tagged with what
                    // it shows, naming the light it belongs to.
                    let points = head
                        .bulbs
                        .iter()
                        .map(|bulb| {
                            let mut tags = vec![("color", bulb.color.as_str().to_owned())];
                            if let Some(arrow) = bulb.arrow {
                                tags.push(("arrow", arrow.as_str().to_owned()));
                            }
                            self.welder.tagged(bulb.position, tags)
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    let id = self.take_id();
                    let bulbs = LineString::new(
                        id,
                        points,
                        tags::attributes([
                            ("type", LIGHT_BULBS.to_owned()),
                            ("traffic_light_id", light.id().to_string()),
                        ]),
                    );
                    self.lanelet_map.add(Primitive::LineString(bulbs.clone()));
                    self.bulbs.insert(object.id.clone(), bulbs);
                }
            }
            self.objects.insert(object.id.clone(), lines);
        }
        Ok(())
    }

    fn object_lines(&self, id: &ObjectId) -> Result<Vec<LineString>, ExportError> {
        self.objects
            .get(id)
            .cloned()
            .ok_or_else(|| ExportError::Unknown(id.to_string()))
    }

    fn build_rules(&mut self) -> Result<(), ExportError> {
        for (index, rule) in self.map.rules.clone().into_iter().enumerate() {
            match rule {
                TrafficRule::TrafficLight {
                    lights,
                    stop_lines,
                    lanes,
                } => {
                    // A Lanelet2 traffic light has one `ref_line`, so a rule that
                    // stops at several lines — one per junction mouth — is one
                    // element per line, on the rule's lanes that stop at it
                    // (`Map::traffic_light_stops`, as the SUMO export has it) and
                    // referring to the lights over them, or to all the rule's
                    // lights when none is. A rule with no line, or one, is one
                    // element over all its lanes.
                    let groups: Vec<(Option<ObjectId>, Vec<LaneId>, Vec<ObjectId>)> = self
                        .map
                        .traffic_light_stops(&stop_lines, &lanes)
                        .into_iter()
                        .map(|(line, at)| {
                            let over: Vec<ObjectId> = lights
                                .iter()
                                .filter(|light| {
                                    self.map.objects.get(light).is_some_and(|object| {
                                        object.lanes.iter().any(|lane| at.contains(lane))
                                    })
                                })
                                .cloned()
                                .collect();
                            let over = if over.is_empty() {
                                lights.clone()
                            } else {
                                over
                            };
                            (line, at, over)
                        })
                        .collect();
                    let mut elements = Vec::new();
                    for (stop_line, at, lights) in groups {
                        if let Some(element) =
                            self.traffic_light_element(&lights, stop_line.as_ref(), &at)?
                        {
                            elements.push(element);
                        }
                    }
                    if !elements.is_empty() {
                        self.regulatory_elements.insert(index, elements);
                    }
                }
                TrafficRule::RightOfWay {
                    right_of_way,
                    yielding,
                    stop_line,
                } => {
                    let priority: Vec<RuleParameter> = right_of_way
                        .iter()
                        .filter_map(|lane| self.lanelets.get(lane))
                        .map(|lanelet| RuleParameter::Lanelet(lanelet.downgrade()))
                        .collect();
                    if priority.is_empty() {
                        continue;
                    }
                    let mut parameters = RuleParameterMap::new();
                    parameters.insert(roles::RIGHT_OF_WAY.to_owned(), priority);
                    parameters.insert(
                        roles::YIELD.to_owned(),
                        yielding
                            .iter()
                            .filter_map(|lane| self.lanelets.get(lane))
                            .map(|lanelet| RuleParameter::Lanelet(lanelet.downgrade()))
                            .collect(),
                    );
                    if let Some(stop_line) = stop_line {
                        parameters.insert(
                            roles::REF_LINE.to_owned(),
                            self.object_lines(&stop_line)?
                                .into_iter()
                                .map(RuleParameter::LineString)
                                .collect(),
                        );
                    }
                    let attached: Vec<LaneId> =
                        right_of_way.iter().chain(&yielding).cloned().collect();
                    let element = self.attach(
                        RegElemKind::RightOfWay,
                        "right_of_way",
                        parameters,
                        &attached,
                    )?;
                    self.regulatory_elements.insert(index, vec![element]);
                }
                // Lanelet2's `SpeedLimit` is a kind of traffic sign and needs one to
                // refer to. A limit with no sign behind it belongs on the lanelet,
                // which is also where Autoware looks for it.
                TrafficRule::SpeedLimit { limit, lanes } => {
                    for lane in &lanes {
                        if let Some(lanelet) = self.lanelets.get(lane) {
                            let mut attributes = lanelet.attributes().read().clone();
                            attributes.insert(
                                "speed_limit".to_owned(),
                                ll2_core::attribute::Attribute::new(format!("{:.0}", limit.kph())),
                            );
                            lanelet.set_attributes(attributes);
                            self.speed_limits
                                .entry(index)
                                .or_default()
                                .push(lanelet.id());
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// One `traffic_light` element: `lights` stopping `lanes` at `stop_line`.
    /// `None` when none of the lights has a way to refer to, since Lanelet2's
    /// TrafficLight refuses to exist without one, and when none of the lanes was
    /// written as a lanelet, since an element no lanelet holds governs nothing.
    fn traffic_light_element(
        &mut self,
        lights: &[ObjectId],
        stop_line: Option<&ObjectId>,
        lanes: &[LaneId],
    ) -> Result<Option<Id>, ExportError> {
        // The element hangs on the lanelets through the junction, with the stop line
        // as the `ref_line` before them, as Autoware's maps have it.
        let lanes = &self.map.signal_carriers(lanes);
        if !lanes.iter().any(|lane| self.lanelets.contains_key(lane)) {
            return Ok(None);
        }
        let mut parameters = RuleParameterMap::new();
        let refers: Vec<RuleParameter> = lights
            .iter()
            .map(|light| self.object_lines(light))
            .collect::<Result<Vec<_>, _>>()?
            .into_iter()
            .flatten()
            .map(RuleParameter::LineString)
            .collect();
        if refers.is_empty() {
            return Ok(None);
        }
        parameters.insert(roles::REFERS.to_owned(), refers);
        let bulbs: Vec<RuleParameter> = lights
            .iter()
            .filter_map(|light| self.bulbs.get(light).cloned())
            .map(RuleParameter::LineString)
            .collect();
        if !bulbs.is_empty() {
            parameters.insert(LIGHT_BULBS.to_owned(), bulbs);
        }
        if let Some(stop_line) = stop_line {
            parameters.insert(
                roles::REF_LINE.to_owned(),
                self.object_lines(stop_line)?
                    .into_iter()
                    .map(RuleParameter::LineString)
                    .collect(),
            );
        }
        self.attach(
            RegElemKind::TrafficLight,
            "traffic_light",
            parameters,
            lanes,
        )
        .map(Some)
    }

    /// Each stop sign as Autoware reads one: a `traffic_sign` element referring to
    /// the sign, the stop line its lanes stop at as the `ref_line`, hung where a
    /// junction's light hangs (`Map::signal_carriers`).
    ///
    /// The IR has no rule for a sign — what a sign means is its code — so a stop
    /// sign is its own rule here, and only a stop sign: Autoware stops for a
    /// `traffic_sign` element at its line only when it refers to a `stop_sign`, and
    /// reads a limit off the lanelet's tag and a yield off a `right_of_way`.
    ///
    /// The line is the one across the lanes that come to the junction: the sign's
    /// own, or, for a sign that names the lanes through a junction — as CARLA's
    /// towns refer to theirs from the connecting roads — the lanes that feed them.
    /// A sign with no line across those still gets its element, without a
    /// `ref_line`, as Lanelet2 allows.
    fn build_stop_signs(&mut self) -> Result<(), ExportError> {
        let signs: Vec<(ObjectId, Vec<LaneId>)> = self
            .map
            .objects
            .iter()
            .filter(|object| {
                matches!(&object.kind, MapObjectKind::TrafficSign { code } if tags::is_stop_sign(code))
            })
            .map(|object| (object.id.clone(), object.lanes.clone()))
            .collect();
        for (sign, lanes) in signs {
            let carriers = self.map.signal_carriers(&lanes);
            if !carriers.iter().any(|lane| self.lanelets.contains_key(lane)) {
                continue;
            }
            let refers: Vec<RuleParameter> = self
                .object_lines(&sign)?
                .into_iter()
                .map(RuleParameter::LineString)
                .collect();
            if refers.is_empty() {
                continue;
            }
            let mut approaches: Vec<LaneId> = Vec::new();
            for lane in &lanes {
                if self.map.is_connector_lane(lane) {
                    approaches.extend(self.map.predecessors(lane));
                } else {
                    approaches.push(lane.clone());
                }
            }
            let stop_lines: Vec<ObjectId> = self
                .map
                .objects
                .iter()
                .filter(|object| {
                    object.kind == MapObjectKind::StopLine
                        && object.lanes.iter().any(|lane| approaches.contains(lane))
                })
                .map(|object| object.id.clone())
                .collect();
            let mut ref_line = Vec::new();
            for line in &stop_lines {
                ref_line.extend(
                    self.object_lines(line)?
                        .into_iter()
                        .map(RuleParameter::LineString),
                );
            }
            let mut parameters = RuleParameterMap::new();
            parameters.insert(roles::REFERS.to_owned(), refers);
            if !ref_line.is_empty() {
                parameters.insert(roles::REF_LINE.to_owned(), ref_line);
            }
            let element = self.attach(
                RegElemKind::TrafficSign,
                "traffic_sign",
                parameters,
                &carriers,
            )?;
            self.stop_signs.insert(sign, element);
        }
        Ok(())
    }

    fn attach(
        &mut self,
        kind: RegElemKind,
        subtype: &str,
        parameters: RuleParameterMap,
        lanes: &[LaneId],
    ) -> Result<Id, ExportError> {
        let id = self.take_id();
        let element = RegulatoryElement::new(
            kind,
            id,
            tags::attributes([
                ("type", "regulatory_element".to_owned()),
                ("subtype", subtype.to_owned()),
            ]),
            parameters,
        );
        for lane in lanes {
            if let Some(lanelet) = self.lanelets.get(lane) {
                lanelet.add_regulatory_element(element.clone());
            }
        }
        self.lanelet_map.add(Primitive::RegulatoryElement(element));
        Ok(id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_straight_line_gets_a_vertex_every_segment_length_and_stays_straight() {
        let config = SamplingConfig::default();
        let (from, to) = (Point3::new(0.0, 0.0, 1.0), Point3::new(30.0, 40.0, 6.0));
        let points = densified(&[from, to, to.lerp(from, 0.5)], config);
        assert_eq!(points.first().copied(), Some(from));
        assert!(points.contains(&to));
        assert_eq!(points.len(), 1 + 25 + 13, "{points:?}");
        for pair in points.windows(2) {
            let step = pair[0].horizontal_distance_to(pair[1]);
            assert!(
                step > 0.0 && step <= config.max_segment_length + 1e-9,
                "{step}"
            );
        }
        for point in &points {
            // On the line 4x = 3y, z rising with it.
            assert!((4.0 * point.x - 3.0 * point.y).abs() < 1e-9, "{point:?}");
            assert!((point.z - (1.0 + point.x / 6.0)).abs() < 1e-9, "{point:?}");
        }
    }

    #[test]
    fn short_pieces_and_single_points_are_kept_as_they_are() {
        let config = SamplingConfig::default();
        let points = [Point3::new(0.0, 0.0, 0.0), Point3::new(1.5, 0.0, 0.0)];
        assert_eq!(densified(&points, config), points);
        assert_eq!(densified(&points[..1], config), points[..1]);
        assert!(densified(&[], config).is_empty());
    }

    #[test]
    fn a_line_gains_no_more_vertices_than_a_curve_may_have() {
        let config = SamplingConfig {
            max_segment_length: 1e-9,
        };
        let ends = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(100.0, 0.0, 0.0),
            Point3::new(200.0, 0.0, 0.0),
        ];
        let points = densified(&ends, config);
        assert_eq!(points.len(), SamplingConfig::MAX_SEGMENTS + 1);
        assert_eq!(points.last().copied(), Some(ends[2]));
        assert!(points.contains(&ends[1]));
    }
}
