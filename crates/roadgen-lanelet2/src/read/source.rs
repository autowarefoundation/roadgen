//! The lanelets of an OSM document, oriented the way traffic travels them.

use std::collections::{BTreeMap, HashMap};

use ll2_io::osm::{Document, MemberType, Tags};
use ll2_projection::utmups;

use roadgen_core::geometry::Point3;
use roadgen_core::semantics::{BoundaryMarking, LaneType, MarkingColor, RoadMarking};
use roadgen_core::units::{GeoOrigin, SpeedLimit};

use super::{ImportError, Notes};

/// A lanelet's place in [`Source::lanelets`].
pub type LaneletIndex = usize;
/// A vertex's place in [`Source::points`].
pub type Vertex = usize;

/// One bound of a lanelet, in travel order.
#[derive(Debug, Clone)]
pub struct Bound {
    pub vertices: Vec<Vertex>,
    pub marking: BoundaryMarking,
}

impl Bound {
    /// The bound whichever way it is drawn: what two lanelets either side of one
    /// line agree on.
    pub fn undirected(&self) -> Vec<Vertex> {
        let mut key = self.vertices.clone();
        if key.first() > key.last() {
            key.reverse();
        }
        key
    }

    fn first(&self) -> Vertex {
        self.vertices[0]
    }

    fn last(&self) -> Vertex {
        self.vertices[self.vertices.len() - 1]
    }
}

/// A lanelet traffic drives.
#[derive(Debug, Clone)]
pub struct SourceLanelet {
    pub id: i64,
    pub left: Bound,
    pub right: Bound,
    pub lane_type: LaneType,
    pub speed_limit: Option<SpeedLimit>,
    /// Whether the map says the lanelet is a movement through an intersection,
    /// which in Autoware's vocabulary is what a `turn_direction` is.
    pub in_intersection: bool,
    /// Whether the map says the lanelet is on private land: `location=private`.
    pub private: bool,
}

impl SourceLanelet {
    /// The cut traffic enters by: the left bound's first vertex and the right's.
    pub fn entry(&self) -> (Vertex, Vertex) {
        (self.left.first(), self.right.first())
    }

    /// The cut traffic leaves by.
    pub fn exit(&self) -> (Vertex, Vertex) {
        (self.left.last(), self.right.last())
    }
}

pub struct Source {
    pub origin: GeoOrigin,
    pub points: Vec<Point3>,
    /// Where each node of the document is in `points`.
    pub vertex_of: HashMap<i64, Vertex>,
    pub lanelets: Vec<SourceLanelet>,
}

/// How far a node's `local_x`/`local_y` may be from its projected latitude and
/// longitude, relative to the rest of the map, before it is worth a note, metres.
const LOCAL_TOLERANCE: f64 = 0.05;

pub fn read(document: &Document, notes: &mut Notes) -> Result<Source, ImportError> {
    let (origin, points, vertex_of) = project(document, notes)?;
    let mut lanelets = Vec::new();
    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    for relation in document.relations.values() {
        if relation.tags.get("type").map(String::as_str) != Some("lanelet") {
            continue;
        }
        let subtype = relation.tags.get("subtype").map_or("road", String::as_str);
        let Some(lane_type) = lane_type(subtype) else {
            *skipped.entry(subtype.to_owned()).or_default() += 1;
            continue;
        };
        let bound = |role: &str| -> Option<Bound> {
            let ways: Vec<_> = relation
                .members
                .iter()
                .filter(|member| member.kind == MemberType::Way && member.role == role)
                .map(|member| document.ways.get(&member.reference))
                .collect::<Option<_>>()?;
            let marking = marking(&ways.first()?.tags);
            let mut vertices: Vec<Vertex> = Vec::new();
            for way in ways {
                let mut next: Vec<Vertex> = way
                    .nodes
                    .iter()
                    .map(|node| vertex_of.get(node).copied())
                    .collect::<Option<_>>()?;
                // The ways of one bound follow each other, each drawn either way.
                if vertices
                    .last()
                    .is_some_and(|last| next.last() == Some(last))
                {
                    next.reverse();
                } else if !vertices.is_empty()
                    && (vertices.first() == next.first() || vertices.first() == next.last())
                {
                    vertices.reverse();
                    if vertices.last() == next.last() {
                        next.reverse();
                    }
                }
                vertices.extend(next);
            }
            vertices.dedup();
            (vertices.len() >= 2).then_some(Bound { vertices, marking })
        };
        let (Some(left), Some(right)) = (bound("left"), bound("right")) else {
            notes.note(format!(
                "lanelet {} has no usable left or right bound and is left out",
                relation.id
            ));
            continue;
        };
        let (left, right) = oriented(left, right, &points);
        lanelets.push(SourceLanelet {
            id: relation.id,
            left,
            right,
            lane_type,
            speed_limit: relation
                .tags
                .get("speed_limit")
                .and_then(|text| speed(text)),
            in_intersection: relation.tags.contains_key("turn_direction"),
            private: relation
                .tags
                .get("location")
                .is_some_and(|location| location == "private"),
        });
    }
    for (subtype, count) in skipped {
        notes.note(format!(
            "{count} lanelets of subtype {subtype} are not lanes of a road and are left out"
        ));
    }
    if lanelets.is_empty() {
        return Err(ImportError::Empty);
    }
    Ok(Source {
        origin,
        points,
        vertex_of,
        lanelets,
    })
}

/// Every node in UTM metres about an origin in the middle of the map.
///
/// The latitudes and longitudes are read rather than `local_x`/`local_y`, because
/// they are what every Lanelet2 file has; an Autoware map's local coordinates are
/// the same UTM metres with the corner of an MGRS square taken off, so the two
/// agree up to a shift, and a map where they do not is reported.
#[allow(clippy::type_complexity)]
fn project(
    document: &Document,
    notes: &mut Notes,
) -> Result<(GeoOrigin, Vec<Point3>, HashMap<i64, Vertex>), ImportError> {
    let count = document.nodes.len();
    if count == 0 {
        return Err(ImportError::Empty);
    }
    let middle = |value: fn(&ll2_io::osm::Node) -> f64| {
        document.nodes.values().map(value).sum::<f64>() / count as f64
    };
    let origin = GeoOrigin::new(middle(|node| node.lat), middle(|node| node.lon), 0.0)
        .map_err(|error| ImportError::Projection(error.to_string()))?;
    let failed = |error: ll2_projection::ProjectionError| {
        ImportError::Projection(error.message().to_owned())
    };
    let (zone, northern, x0, y0) =
        utmups::forward(origin.latitude(), origin.longitude()).map_err(failed)?;
    let mut points = Vec::with_capacity(count);
    let mut vertex_of = HashMap::with_capacity(count);
    let mut shift: Option<(f64, f64)> = None;
    let mut astray = 0usize;
    for node in document.nodes.values() {
        let (_, hemisphere, x, y) =
            utmups::forward_into(node.lat, node.lon, zone).map_err(failed)?;
        if hemisphere != northern {
            return Err(ImportError::Projection(
                "the map crosses the equator".to_owned(),
            ));
        }
        let local = |key: &str| node.tags.get(key).and_then(|text| text.parse::<f64>().ok());
        if let (Some(local_x), Some(local_y)) = (local("local_x"), local("local_y")) {
            let here = (local_x - x, local_y - y);
            let held = *shift.get_or_insert(here);
            if (here.0 - held.0).hypot(here.1 - held.1) > LOCAL_TOLERANCE {
                astray += 1;
            }
        }
        vertex_of.insert(node.id, points.len());
        points.push(Point3::new(x - x0, y - y0, node.ele));
    }
    if astray > 0 {
        notes.note(format!(
            "the `local_x`/`local_y` of {astray} nodes disagree with their latitude and \
             longitude; the latitude and longitude are read"
        ));
    }
    Ok((origin, points, vertex_of))
}

/// Both bounds in travel order, the left one to the driver's left.
///
/// Lanelet2 leaves the direction a way is drawn in open and settles it by the
/// roles: the bounds run the same way, whichever way that puts `left` on the left.
fn oriented(mut left: Bound, mut right: Bound, points: &[Point3]) -> (Bound, Bound) {
    let apart = |a: Vertex, b: Vertex| points[a].horizontal_distance_to(points[b]);
    let straight = apart(left.first(), right.first()) + apart(left.last(), right.last());
    let crossed = apart(left.first(), right.last()) + apart(left.last(), right.first());
    if crossed < straight {
        right.vertices.reverse();
    }
    // Up the left bound and back down the right one is clockwise.
    let ring: Vec<Point3> = left
        .vertices
        .iter()
        .chain(right.vertices.iter().rev())
        .map(|&vertex| points[vertex])
        .collect();
    let doubled_area: f64 = (0..ring.len())
        .map(|index| {
            let (a, b) = (ring[index], ring[(index + 1) % ring.len()]);
            (a.x - ring[0].x) * (b.y - ring[0].y) - (b.x - ring[0].x) * (a.y - ring[0].y)
        })
        .sum();
    if doubled_area > 0.0 {
        left.vertices.reverse();
        right.vertices.reverse();
    }
    (left, right)
}

/// The lane a lanelet of this subtype is, if it is part of the carriageway.
fn lane_type(subtype: &str) -> Option<LaneType> {
    Some(match subtype {
        "road" | "highway" | "play_street" | "bus_lane" | "emergency_lane" | "exit" => {
            LaneType::Driving
        }
        "road_shoulder" => LaneType::Shoulder,
        "bicycle_lane" => LaneType::Biking,
        _ => return None,
    })
}

/// A `speed_limit` tag: kilometres per hour unless it says otherwise.
fn speed(text: &str) -> Option<SpeedLimit> {
    let text = text.trim();
    let digits = text
        .find(|c: char| !(c.is_ascii_digit() || c == '.'))
        .unwrap_or(text.len());
    let value: f64 = text[..digits].parse().ok()?;
    match text[digits..].trim() {
        "" | "km/h" | "kmh" | "kph" => SpeedLimit::from_kph(value).ok(),
        "mph" => SpeedLimit::from_mps(value * 0.44704).ok(),
        "m/s" | "mps" => SpeedLimit::from_mps(value).ok(),
        _ => None,
    }
}

/// The paint a boundary way's `type` and `subtype` say: [`crate::tags::boundary_tags`]
/// read the other way.
fn marking(tags: &Tags) -> BoundaryMarking {
    let tag = |key: &str| tags.get(key).map_or("", String::as_str);
    let marking = match (tag("type"), tag("subtype")) {
        ("line_thin" | "line_thick", "dashed") => RoadMarking::Broken,
        ("line_thin" | "line_thick", "solid_solid") => RoadMarking::SolidSolid,
        ("line_thin" | "line_thick", "solid_dashed") => RoadMarking::SolidBroken,
        ("line_thin" | "line_thick", "dashed_solid") => RoadMarking::BrokenSolid,
        ("line_thin" | "line_thick", _) => RoadMarking::Solid,
        ("curbstone" | "road_border" | "guard_rail" | "wall" | "fence", _) => {
            RoadMarking::Curbstone
        }
        _ => RoadMarking::None,
    };
    let color = match tag("color") {
        "yellow" => MarkingColor::Yellow,
        _ => MarkingColor::White,
    };
    BoundaryMarking::new(marking, color)
}
