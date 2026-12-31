//! The Canonical Road IR.
//!
//! One model, generated once, from which every output format is lowered. Nothing
//! here is shaped by OpenDRIVE or Lanelet2: there is no `laneSection`, no `way`, no
//! `relation`. What there is, is the minimum a road generator needs — roads, lanes,
//! junctions, the connections between them, 3D geometry and semantics — with each of
//! those concerns kept in its own module.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::arena::Arena;
use crate::asset::{Asset, Evidence, MarkingStyle};
use crate::buildings::{Building, BuildingPart};
use crate::error::GeometryError;
use crate::geometry::{
    Curve3, Frame3, LaneHeight, Point3, Poly3Profile, Polyline3, Sample, SamplingConfig,
    WidthProfile,
};
use crate::id::{
    AssetId, BuildingId, BuildingPartId, ConnectionId, GradeSeparationId, InterchangeId,
    JunctionId, LandCoverId, LaneId, ObjectId, RoadId, SiteId, StructureId, SurfaceFeatureId,
    TinBreaklineId, TinSurfaceId,
};
use crate::land_cover::LandCover;
use crate::scene::SceneSettings;
use crate::semantics::{
    BoundaryMarking, FormOfWay, LaneType, MapObject, ObjectGeometry, PavementProfile, RoadMarking,
    RoadType, TrafficRule,
};
use crate::site::Site;
use crate::structure::{GradeSeparation, Interchange, Structure, StructureProfile};
use crate::surface::SurfaceFeature;
use crate::terrain::{TinBreakline, TinSurface};
use crate::topology::{
    Direction, Junction, LaneConnection, LaneEnd, LateralSide, RoadEnd, RoadLink, RoadLinkTarget,
};
use crate::units::{GeoOrigin, SpeedLimit};

/// Which side of the road traffic keeps to.
///
/// This decides which side of the reference line a `forward` lane lands on, and
/// nothing else; it is a property of the road network, not of any file format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum TrafficHandedness {
    /// Right-hand traffic: forward lanes sit to the right of the reference line.
    RightHand,
    /// Left-hand traffic: forward lanes sit to the left of the reference line.
    LeftHand,
}

impl TrafficHandedness {
    /// The side a lane travelling in `direction` belongs on.
    pub fn side_for(self, direction: Direction) -> LateralSide {
        match (self, direction) {
            (TrafficHandedness::RightHand, Direction::Forward)
            | (TrafficHandedness::LeftHand, Direction::Backward) => LateralSide::Right,
            _ => LateralSide::Left,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            TrafficHandedness::RightHand => "RHT",
            TrafficHandedness::LeftHand => "LHT",
        }
    }

    pub fn parse(value: &str) -> Option<TrafficHandedness> {
        Some(match value.to_ascii_lowercase().as_str() {
            "rht" | "right" | "right_hand" | "right-hand" => TrafficHandedness::RightHand,
            "lht" | "left" | "left_hand" | "left-hand" => TrafficHandedness::LeftHand,
            _ => return None,
        })
    }
}

/// How the map's metric coordinates are tied to the globe, and how they are reported
/// to a consumer that wants grid coordinates.
///
/// In every case a map's own x and y are metres about its origin — that is what makes
/// a generated map easy to write. What differs is the frame those metres are read
/// against, and therefore which grid position a consumer reconstructs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Projection {
    /// East/north/up metres about the origin. The natural choice for a generated
    /// map, whose coordinates start at the origin by construction.
    LocalCartesian,
    /// UTM, in the zone the origin falls in, with the origin's easting and northing
    /// subtracted.
    Utm,
    /// UTM again, but reported to Autoware as metres within the 100 km MGRS square
    /// the origin falls in — which is the coordinate system an Autoware map built
    /// with the MGRS projector uses.
    ///
    /// The map is still written about its origin; what the Lanelet2 export adds is
    /// each node's position within that square, computed for that node rather than
    /// assumed from the origin's. A map whose extent leaves the square cannot be
    /// expressed this way, and the exporter says so.
    Mgrs,
}

impl Projection {
    pub fn as_str(self) -> &'static str {
        match self {
            Projection::LocalCartesian => "local_cartesian",
            Projection::Utm => "utm",
            Projection::Mgrs => "mgrs",
        }
    }

    pub fn parse(value: &str) -> Option<Projection> {
        Some(match value.to_ascii_lowercase().as_str() {
            "local_cartesian" | "local" | "localcartesian" => Projection::LocalCartesian,
            "utm" => Projection::Utm,
            "mgrs" => Projection::Mgrs,
            _ => return None,
        })
    }
}

/// Which lanes a vehicle drives.
///
/// A route is not part of the road network — it is something a caller wants *over*
/// one — but it is said entirely in the IR's own terms, and every exporter that has
/// to drive a generated map needs the same two ways of saying it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Route {
    /// Set off here and follow the first successor at every branch.
    From(LaneId),
    /// Drive exactly these lanes, in this order.
    Lanes(Vec<LaneId>),
}

/// Map-wide settings that are not about any one road.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MapMetadata {
    pub name: Option<String>,
    /// Where the metric origin sits on the globe.
    pub origin: GeoOrigin,
    pub projection: Projection,
    pub handedness: TrafficHandedness,
    /// How finely curves are turned into vertices when geometry is generated.
    pub sampling: SamplingConfig,
    /// Whether the map was read from a document another tool wrote rather than
    /// generated. Such a map is only as exact as that tool, so
    /// [`UnvalidatedMap::validate`](crate::validation::UnvalidatedMap::validate)
    /// holds it to [`ValidationConfig::imported`](crate::validation::ValidationConfig::imported)
    /// rather than to the builder's own checks. It is kept with the map, so a map
    /// written out as IR and read back is validated the same way.
    pub imported: bool,
}

impl Default for MapMetadata {
    fn default() -> Self {
        MapMetadata {
            name: None,
            origin: GeoOrigin::default(),
            projection: Projection::LocalCartesian,
            handedness: TrafficHandedness::RightHand,
            sampling: SamplingConfig::default(),
            imported: false,
        }
    }
}

/// Stations a road's reference line has to be sampled at, beyond whatever its own
/// shape calls for.
///
/// Two things add stations. A cross-section boundary needs a vertex, so that a
/// section starts exactly where the caller said rather than at the nearest station
/// the sampler happened to produce. And a stretch where a lane tapers needs vertices
/// along it: a straight road is otherwise two points, and a width that varies between
/// them would have nothing to vary over.
///
/// A lane lifted off the road surface needs a vertex at every knot of its lift, for
/// the same reason: its edges climb straight between knots, and a straight road
/// with no vertex between its ends would carry the lift straight past a knot.
pub fn required_stations<'a>(
    section_stations: impl Iterator<Item = f64>,
    widths: impl Iterator<Item = &'a WidthProfile>,
    heights: impl Iterator<Item = &'a LaneHeight>,
    config: SamplingConfig,
) -> Vec<f64> {
    let mut stations: Vec<f64> = section_stations.collect();
    for height in heights {
        stations.extend(height.knots().iter().map(|knot| knot.0));
    }
    for width in widths {
        if width.is_constant() {
            continue;
        }
        for pair in width.knots().windows(2) {
            let (from, to) = (pair[0].0, pair[1].0);
            if to - from <= 0.0 {
                continue;
            }
            stations.extend(config.stations_between(from, to));
        }
    }
    stations
}

/// One cross-section of a road, valid from `station` until the next one.
///
/// A road whose lane count changes partway along has more than one of these. A lane
/// that merely tapers does not: that is a width profile, and it needs no new section.
#[derive(Debug, Clone, PartialEq)]
pub struct CrossSection {
    /// Horizontal station where this cross-section takes over, metres.
    pub station: f64,
    /// Lanes of this section, in the order the caller wrote them.
    pub lanes: Vec<LaneId>,
}

/// A stretch of road carrying a cross-section along one reference line.
#[derive(Debug, Clone, PartialEq)]
pub struct Road {
    pub id: RoadId,
    pub name: Option<String>,
    /// The 3D curve the cross-section is laid out against.
    pub reference_line: Curve3,
    /// Lateral displacement of the cross-section's origin from the reference line,
    /// metres to the left, against station. Zero for an ordinary road; half the lane
    /// width for a junction connector, whose reference line runs down the middle of
    /// its single lane — positive when that lane is on the right (right-hand
    /// traffic), negative when on the left — and which follows the lane's taper.
    pub lane_offset: Poly3Profile,
    /// Every lane of the road, section by section, in the order they were written.
    pub lanes: Vec<LaneId>,
    /// The road's cross-sections, ascending by station. There is always at least
    /// one, and the first starts at zero.
    pub sections: Vec<CrossSection>,
    /// Set when the road exists to carry traffic through a junction.
    pub junction: Option<JunctionId>,
    pub link: RoadLink,
    pub road_type: RoadType,
    pub speed_limit: Option<SpeedLimit>,
    /// Roll of the road surface about its reference line, radians against horizontal
    /// station. Zero everywhere for a road that is flat across.
    pub superelevation: Poly3Profile,
    /// What the road is surfaced with along its length; unknown unless the caller
    /// said.
    pub pavement: PavementProfile,
    /// What part the road plays in the network.
    pub form: FormOfWay,
    /// Whether the road is on private land. A junction's connector is where the road
    /// it leaves is.
    pub private: bool,
    /// Which stretches of it are on a bridge or in a tunnel; at grade elsewhere.
    pub structure: StructureProfile,
}

impl Road {
    /// Length of the reference line's plan view, metres.
    pub fn horizontal_length(&self) -> Result<f64, GeometryError> {
        self.reference_line.horizontal_length()
    }

    /// The station of one end of the road: zero at its start, its length at its end.
    pub fn station_at_end(&self, end: RoadEnd) -> Result<f64, GeometryError> {
        match end {
            RoadEnd::Start => Ok(0.0),
            RoadEnd::End => self.horizontal_length(),
        }
    }

    pub fn endpoint(&self, end: RoadEnd) -> Point3 {
        match end {
            RoadEnd::Start => self.reference_line.start_point(),
            RoadEnd::End => self.reference_line.end_point(),
        }
    }

    pub fn is_connector(&self) -> bool {
        self.junction.is_some()
    }

    /// A freeway's road: controlled access by its form of way, or a motorway by its
    /// type, whatever the other says.
    pub fn is_freeway(&self) -> bool {
        self.form.is_controlled_access() || self.road_type == RoadType::Motorway
    }

    /// The station range section `index` covers: from its own station to the next
    /// one's, or to the end of the road.
    pub fn section_range(&self, index: usize) -> Result<(f64, f64), GeometryError> {
        let start = self.sections[index].station;
        let end = match self.sections.get(index + 1) {
            Some(next) => next.station,
            None => self.horizontal_length()?,
        };
        Ok((start, end))
    }

    /// The index of the section that covers `station`: the last one that starts
    /// at or before it, a hair's tolerance allowed at a boundary so that the
    /// station a section starts at is that section's. `None` only before the road
    /// begins; past its end, the last section, which is where the road's geometry
    /// stops too.
    pub fn section_at(&self, station: f64) -> Option<usize> {
        self.sections
            .iter()
            .rposition(|section| section.station <= station + 1e-9)
    }

    /// The road's frame at `station`, banked by its superelevation there: the
    /// frame a cross-section is laid out in, with its lateral axis along the
    /// road's surface rather than the horizontal.
    pub fn frame_at(
        &self,
        station: f64,
        sampling: SamplingConfig,
    ) -> Result<Frame3, GeometryError> {
        let sample = self.reference_line.sample_at(station, sampling)?;
        Ok(sample
            .frame()?
            .banked(self.superelevation.evaluate(station)))
    }
}

/// One lane of one road.
///
/// Boundaries and centreline are stored in reference-line order, not in travel
/// order, so that `left` always means "to the left of the reference line". Use
/// [`Lane::travel_geometry`] to get them the way traffic sees them.
#[derive(Debug, Clone, PartialEq)]
pub struct Lane {
    pub id: LaneId,
    pub road: RoadId,
    /// Position in the road's cross-section list, as the caller wrote it.
    pub index: usize,
    pub side: LateralSide,
    /// Rank outwards from the cross-section origin on this side, counting from 1.
    pub ordinal: usize,
    pub direction: Direction,
    pub lane_type: LaneType,
    /// How wide the lane is along its length. Never zero anywhere.
    pub width: WidthProfile,
    /// How far the lane's inner and outer edges stand off the road surface. Flat
    /// for almost every lane; a pavement a kerb above the carriageway is not. The
    /// boundaries below already include it.
    pub height: LaneHeight,
    pub speed_limit: Option<SpeedLimit>,
    /// Which of the road's cross-sections this lane belongs to.
    pub section: usize,
    /// The stations the lane spans, which are its section's.
    pub station_range: (f64, f64),
    /// Which cross-section edge bounds the lane on each side, counted outwards from
    /// the cross-section origin: `0` is the origin itself, `+n` the n-th edge to the
    /// left of it and `-n` the n-th to the right.
    ///
    /// Two lanes share an edge exactly when these agree, which is what tells the
    /// Lanelet2 export that they share a boundary — and it keeps saying so when the
    /// lanes taper and the lateral offsets no longer match.
    pub left_edge: i32,
    pub right_edge: i32,
    /// Lateral offset of each boundary at the lane's *start*, metres. Informational:
    /// where a lane tapers, the offset elsewhere differs, and the boundaries below
    /// are the truth.
    pub left_offset: f64,
    /// Lateral offset of the boundary to the right of the reference line at the
    /// lane's start, metres.
    pub right_offset: f64,
    pub left_boundary: Curve3,
    pub right_boundary: Curve3,
    pub centerline: Curve3,
    pub left_marking: BoundaryMarking,
    pub right_marking: BoundaryMarking,
}

/// A lane's geometry oriented the way traffic travels it.
#[derive(Debug, Clone, PartialEq)]
pub struct TravelGeometry {
    pub left: Curve3,
    pub right: Curve3,
    pub centerline: Curve3,
}

impl Lane {
    /// Lateral offset of the lane's middle at its start, metres.
    pub fn center_offset(&self) -> f64 {
        (self.left_offset + self.right_offset) / 2.0
    }

    /// How far the lane's edges stand off the road surface at `station`, as the
    /// edge to the left of the reference line and the edge to its right.
    pub fn reference_edge_heights(&self, station: f64) -> (f64, f64) {
        let (inner, outer) = self.height.evaluate(station);
        match self.side {
            LateralSide::Left => (outer, inner),
            LateralSide::Right => (inner, outer),
        }
    }

    /// How wide the lane is at `station`.
    pub fn width_at(&self, station: f64) -> f64 {
        self.width.evaluate(station).metres()
    }

    /// The station of one end of the lane.
    pub fn station_at_end(&self, end: LaneEnd) -> f64 {
        match end {
            LaneEnd::Start => self.station_range.0,
            LaneEnd::End => self.station_range.1,
        }
    }

    /// How wide the lane is at one of its ends.
    pub fn width_at_end(&self, end: LaneEnd) -> f64 {
        self.width_at(self.station_at_end(end))
    }

    /// How wide the lane is where traffic enters it.
    pub fn entry_width(&self) -> f64 {
        self.width_at_end(self.direction.entry_end())
    }

    /// How wide the lane is where traffic leaves it.
    pub fn exit_width(&self) -> f64 {
        self.width_at_end(self.direction.exit_end())
    }

    /// The lane's endpoint on its reference line, by reference-line end.
    pub fn endpoint(&self, end: LaneEnd) -> Point3 {
        match end {
            LaneEnd::Start => self.centerline.start_point(),
            LaneEnd::End => self.centerline.end_point(),
        }
    }

    /// Where traffic leaves the lane.
    pub fn exit_point(&self) -> Point3 {
        self.endpoint(self.direction.exit_end())
    }

    /// Where traffic enters the lane.
    pub fn entry_point(&self) -> Point3 {
        self.endpoint(self.direction.entry_end())
    }

    /// The lane's centreline, sampled in travel order.
    ///
    /// The same vertices [`Lane::travel_geometry`] would give, for a caller that
    /// wants the path and not the two boundaries beside it: a polyline's vertices are
    /// symmetric under reversal, so a backward lane's are the centreline's reversed.
    pub fn travel_polyline(&self, config: SamplingConfig) -> Result<Polyline3, GeometryError> {
        let polyline = self.centerline.to_polyline(config)?;
        Ok(match self.direction {
            Direction::Forward => polyline,
            Direction::Backward => polyline.reversed(),
        })
    }

    /// Boundaries and centreline in travel order, with `left` to the driver's left.
    ///
    /// For a backward lane this reverses each curve *and* swaps the two boundaries;
    /// doing only one of the two is the classic way to produce a mirrored lanelet.
    pub fn travel_geometry(&self, config: SamplingConfig) -> Result<TravelGeometry, GeometryError> {
        Ok(match self.direction {
            Direction::Forward => TravelGeometry {
                left: self.left_boundary.clone(),
                right: self.right_boundary.clone(),
                centerline: self.centerline.clone(),
            },
            Direction::Backward => TravelGeometry {
                left: self.right_boundary.reversed(config)?,
                right: self.left_boundary.reversed(config)?,
                centerline: self.centerline.reversed(config)?,
            },
        })
    }
}

/// One cross-section edge, from the edge's own point of view: the lanes either side.
#[derive(Debug, Clone, Copy, Default)]
pub struct SectionEdge<'a> {
    /// The lane to the left of the edge, whose `right_edge` it is.
    pub left: Option<&'a Lane>,
    /// The lane to the right of it, whose `left_edge` it is.
    pub right: Option<&'a Lane>,
}

/// What a cross-section edge is to a format that draws the drivable surface: the
/// reading the GPUDrive and WOMD exports share.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeKind {
    /// The drivable surface ends here, whatever is painted on it.
    RoadBoundary,
    /// A kerb between two drivable lanes: something hit rather than crossed.
    Median,
    /// Paint between two drivable lanes.
    Line(BoundaryMarking),
}

impl<'a> SectionEdge<'a> {
    /// The curve and the paint, from the lane on the right when there is one — an
    /// arbitrary but fixed choice; the two answers differ only in a map that said
    /// two different things about one line.
    pub fn boundary(&self) -> Option<(&'a Curve3, BoundaryMarking)> {
        self.right
            .map(|lane| (&lane.left_boundary, lane.left_marking))
            .or_else(|| {
                self.left
                    .map(|lane| (&lane.right_boundary, lane.right_marking))
            })
    }

    /// How many of the lanes either side are drivable.
    pub fn drivable_sides(&self) -> usize {
        [self.left, self.right]
            .iter()
            .filter(|lane| lane.is_some_and(|lane| lane.lane_type.is_drivable()))
            .count()
    }

    /// The lanes either side, left first.
    pub fn lanes(&self) -> impl Iterator<Item = &'a Lane> {
        [self.left, self.right].into_iter().flatten()
    }

    /// What the edge is, with its curve, or `None` when it bounds nothing anyone
    /// drives — out in the verge or between two footways — or is two drivable lanes
    /// with no paint between them.
    pub fn kind(&self) -> Option<(&'a Curve3, EdgeKind)> {
        let (curve, marking) = self.boundary()?;
        let kind = match self.drivable_sides() {
            0 => return None,
            1 => EdgeKind::RoadBoundary,
            _ => match marking.marking {
                RoadMarking::Curbstone => EdgeKind::Median,
                RoadMarking::None => return None,
                _ => EdgeKind::Line(marking),
            },
        };
        Some((curve, kind))
    }
}

/// The map itself: everything the generator produced, before or after validation.
#[derive(Debug, Clone, PartialEq)]
pub struct Map {
    pub metadata: MapMetadata,
    pub roads: Arena<RoadId, Road>,
    pub lanes: Arena<LaneId, Lane>,
    pub junctions: Arena<JunctionId, Junction>,
    pub connections: Arena<ConnectionId, LaneConnection>,
    pub objects: Arena<ObjectId, MapObject>,
    pub rules: Vec<TrafficRule>,
    /// What stands beside the road. Empty unless a generator filled it; nothing in
    /// this crate does.
    pub buildings: Arena<BuildingId, Building>,
    /// The massing parts those buildings are made of, held beside them the way lanes
    /// are held beside roads rather than inside them.
    pub building_parts: Arena<BuildingPartId, BuildingPart>,
    /// The places made of several features — a mine, a works. Empty unless a
    /// generator filled it.
    pub sites: Arena<SiteId, Site>,
    /// The shape of the land, where it was stated. Empty unless a generator filled
    /// it: a road network on its own says nothing about the ground beside it.
    pub tin_surfaces: Arena<TinSurfaceId, TinSurface>,
    /// The breaklines of those surfaces, held beside them the way lanes are held
    /// beside roads.
    pub tin_breaklines: Arena<TinBreaklineId, TinBreakline>,
    /// What the land is used for or covered with.
    pub land_covers: Arena<LandCoverId, LandCover>,
    /// The bridges and tunnels that carry roads clear of the ground.
    pub structures: Arena<StructureId, Structure>,
    /// Where one road passes over another, or over water, and by what.
    pub grade_separations: Arena<GradeSeparationId, GradeSeparation>,
    /// The grade-separated junctions, each as one feature.
    pub interchanges: Arena<InterchangeId, Interchange>,
    /// Where a road's surface departs from its design: ruts, potholes, puddles,
    /// humps and roughness, each in its road's own `(s, t)`. Empty unless the
    /// caller added some; see [`crate::surface`].
    pub surface_features: Arena<SurfaceFeatureId, SurfaceFeature>,
    /// The 3D models from outside put on the map; see [`crate::asset`]. Empty
    /// unless the caller added some, like the two below.
    pub assets: Arena<AssetId, Asset>,
    /// How elements and assets came to be known: seen, or filled in.
    pub evidence: Vec<Evidence>,
    /// How particular lane boundaries are painted.
    pub marking_styles: Vec<MarkingStyle>,
    /// How it is all drawn, in every format that draws it; see [`crate::scene`].
    pub scene: SceneSettings,
}

impl Map {
    pub fn new(metadata: MapMetadata) -> Self {
        Map {
            metadata,
            roads: Arena::new(),
            lanes: Arena::new(),
            junctions: Arena::new(),
            connections: Arena::new(),
            objects: Arena::new(),
            rules: Vec::new(),
            buildings: Arena::new(),
            building_parts: Arena::new(),
            sites: Arena::new(),
            tin_surfaces: Arena::new(),
            tin_breaklines: Arena::new(),
            land_covers: Arena::new(),
            structures: Arena::new(),
            grade_separations: Arena::new(),
            interchanges: Arena::new(),
            surface_features: Arena::new(),
            assets: Arena::new(),
            evidence: Vec::new(),
            marking_styles: Vec::new(),
            scene: SceneSettings::default(),
        }
    }

    pub fn road(&self, id: &RoadId) -> Option<&Road> {
        self.roads.get(id)
    }

    pub fn lane(&self, id: &LaneId) -> Option<&Lane> {
        self.lanes.get(id)
    }

    pub fn junction(&self, id: &JunctionId) -> Option<&Junction> {
        self.junctions.get(id)
    }

    pub fn building(&self, id: &BuildingId) -> Option<&Building> {
        self.buildings.get(id)
    }

    pub fn building_part(&self, id: &BuildingPartId) -> Option<&BuildingPart> {
        self.building_parts.get(id)
    }

    /// The parts of one building, in the order it lists them.
    pub fn parts_of(&self, building: &BuildingId) -> Vec<&BuildingPart> {
        let Some(entry) = self.buildings.get(building) else {
            return Vec::new();
        };
        entry
            .parts
            .iter()
            .filter_map(|part| self.building_parts.get(part))
            .collect()
    }

    /// The stations at which a road's geometry was generated — the stations of the
    /// vertices of every boundary and centreline it owns.
    ///
    /// A lane's vertices are these, restricted to the lane's own station range, which
    /// is what lets a caller line a boundary's points up with positions along the
    /// reference line.
    pub fn vertex_stations(&self, road: &RoadId) -> Result<Vec<f64>, GeometryError> {
        Ok(self
            .vertex_samples(road)?
            .into_iter()
            .map(|sample| sample.station)
            .collect())
    }

    /// The reference line at every station of [`Map::vertex_stations`]: the
    /// station, the point and the tangent there.
    ///
    /// One pass along the curve for all of them. Asking the curve for each station
    /// on its own is a pass along the curve per station for a polyline or a
    /// Bézier, which is what a road from OpenStreetMap or a connector through a
    /// junction is.
    pub fn vertex_samples(&self, road: &RoadId) -> Result<Vec<Sample>, GeometryError> {
        let Some(entry) = self.roads.get(road) else {
            return Ok(Vec::new());
        };
        let lanes = self.lanes_of(road);
        // A vertex where a bridge or tunnel begins and ends, too, so the road's
        // edges stop meeting the land exactly there.
        let required = required_stations(
            entry.sections.iter().map(|section| section.station).chain(
                entry
                    .structure
                    .spans()
                    .iter()
                    .flat_map(|span| [span.from, span.to]),
            ),
            lanes.iter().map(|lane| &lane.width),
            lanes.iter().map(|lane| &lane.height),
            self.metadata.sampling,
        );
        entry
            .reference_line
            .samples_including(self.metadata.sampling, &required)
    }

    /// Lanes of one cross-section of a road.
    pub fn lanes_of_section(&self, road: &RoadId, section: usize) -> Vec<&Lane> {
        self.roads
            .get(road)
            .and_then(|road| road.sections.get(section))
            .map(|section| {
                section
                    .lanes
                    .iter()
                    .filter_map(|id| self.lanes.get(id))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The edges of one cross-section, keyed by edge index (see [`Lane::left_edge`]),
    /// each with the lanes either side of it — so that two lanes meeting at an edge
    /// make one entry rather than two.
    pub fn section_edges(&self, road: &RoadId, section: usize) -> BTreeMap<i32, SectionEdge<'_>> {
        let mut edges: BTreeMap<i32, SectionEdge<'_>> = BTreeMap::new();
        for lane in self.lanes_of_section(road, section) {
            edges.entry(lane.left_edge).or_default().right = Some(lane);
            edges.entry(lane.right_edge).or_default().left = Some(lane);
        }
        edges
    }

    /// Whether `lane` is on a road through a junction.
    pub fn is_connector_lane(&self, lane: &LaneId) -> bool {
        self.lane(lane)
            .and_then(|lane| self.road(&lane.road))
            .is_some_and(Road::is_connector)
    }

    /// The lanes a traffic light's state is carried by, for a rule over `lanes`.
    ///
    /// The IR's rule is about the approaches, the lanes that stop for the light.
    /// OpenDRIVE refers to a junction's light from the connecting roads, though,
    /// Lanelet2 maps for Autoware hang it on the lanelets through the intersection,
    /// and WOMD gives the state to the lane through it. So each approach gives way
    /// to the junction connectors it feeds; a lane that is a connector already, or
    /// that feeds none (a light short of no junction), keeps it itself. Each lane
    /// comes once, in the order first reached.
    pub fn signal_carriers(&self, lanes: &[LaneId]) -> Vec<LaneId> {
        let mut carriers: Vec<LaneId> = Vec::new();
        let mut seen: HashSet<LaneId> = HashSet::new();
        for lane in lanes {
            let through: Vec<LaneId> = if self.is_connector_lane(lane) {
                Vec::new()
            } else {
                self.successors(lane)
                    .into_iter()
                    .filter(|next| self.is_connector_lane(next))
                    .collect()
            };
            let held = if through.is_empty() {
                vec![lane.clone()]
            } else {
                through
            };
            for lane in held {
                if seen.insert(lane.clone()) {
                    carriers.push(lane);
                }
            }
        }
        carriers
    }

    /// The limit each lane a speed-limit rule names is held to, with the index in
    /// [`Map::rules`] of the rule that holds it: where several rules name one lane,
    /// the lowest — the one a driver has to keep to — and the first of equals.
    ///
    /// A lane no rule names is held to its own [`Lane::speed_limit`], if any; this
    /// is only the rules. It is the one reading of them the exports share, so that
    /// SUMO, WOMD and CommonRoad hold a lane to the same limit.
    pub fn rule_speed_limits(&self) -> HashMap<&LaneId, (SpeedLimit, usize)> {
        let mut limits: HashMap<&LaneId, (SpeedLimit, usize)> = HashMap::new();
        for (index, rule) in self.rules.iter().enumerate() {
            let TrafficRule::SpeedLimit { limit, lanes } = rule else {
                continue;
            };
            for lane in lanes {
                limits
                    .entry(lane)
                    .and_modify(|held| {
                        if limit.mps() < held.0.mps() {
                            *held = (*limit, index);
                        }
                    })
                    .or_insert((*limit, index));
            }
        }
        limits
    }

    /// Where the middle of `lane` is at `station`, metres to the left of its road's
    /// reference line: the road's lane offset, the widths of the lanes between it
    /// and the cross-section's origin, and half its own. `None` for a lane the map
    /// does not hold.
    ///
    /// Read off the widths rather than off the lane's centreline, so that it is
    /// exact at any station and costs no search along a curve.
    pub fn lane_centre_offset(&self, lane: &LaneId, station: f64) -> Option<f64> {
        self.lane_centre(lane).map(|centre| centre(station))
    }

    /// [`Self::lane_centre_offset`] as a function of station, with the lane, its
    /// road and the lanes inside it looked up once: for asking at many stations.
    pub fn lane_centre(&self, lane: &LaneId) -> Option<impl Fn(f64) -> f64 + '_> {
        let lane = self.lanes.get(lane)?;
        let road = self.roads.get(&lane.road)?;
        let inner: Vec<&Lane> = self
            .lanes_of_section(&lane.road, lane.section)
            .into_iter()
            .filter(|other| other.side == lane.side && other.ordinal < lane.ordinal)
            .collect();
        let sign = match lane.side {
            LateralSide::Left => 1.0,
            LateralSide::Right => -1.0,
        };
        Some(move |station: f64| {
            let inner: f64 = inner.iter().map(|other| other.width_at(station)).sum();
            road.lane_offset.evaluate(station) + sign * (inner + lane.width_at(station) / 2.0)
        })
    }

    /// Lanes of a road, in cross-section order.
    pub fn lanes_of(&self, road: &RoadId) -> Vec<&Lane> {
        self.roads
            .get(road)
            .map(|road| {
                road.lanes
                    .iter()
                    .filter_map(|id| self.lanes.get(id))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Connections leaving `lane`, in insertion order.
    pub fn connections_from(&self, lane: &LaneId) -> Vec<&LaneConnection> {
        self.connections
            .iter()
            .filter(|connection| &connection.from.lane == lane)
            .collect()
    }

    /// Connections arriving at `lane`, in insertion order.
    pub fn connections_to(&self, lane: &LaneId) -> Vec<&LaneConnection> {
        self.connections
            .iter()
            .filter(|connection| &connection.to.lane == lane)
            .collect()
    }

    /// Lanes reachable in one step from `lane`.
    pub fn successors(&self, lane: &LaneId) -> Vec<LaneId> {
        self.connections_from(lane)
            .into_iter()
            .map(|connection| connection.to.lane.clone())
            .collect()
    }

    /// Where a traffic-light rule with `stop_lines` stops each of its `lanes`, as
    /// groups of lanes with the line they stop at — every lane in exactly one
    /// group, and no group empty.
    ///
    /// A rule with no line stops all its lanes at none, and one with a single line
    /// stops them all at it, whichever lanes the line itself names: that is what
    /// such a rule says. A rule with several — one per junction mouth — stops each
    /// lane at the first of them that names it, and a lane none names at no line,
    /// rather than at a line drawn across some other mouth.
    pub fn traffic_light_stops(
        &self,
        stop_lines: &[ObjectId],
        lanes: &[LaneId],
    ) -> Vec<(Option<ObjectId>, Vec<LaneId>)> {
        if lanes.is_empty() {
            return Vec::new();
        }
        match stop_lines {
            [] => return vec![(None, lanes.to_vec())],
            [line] => return vec![(Some(line.clone()), lanes.to_vec())],
            _ => {}
        }
        let mut rest: Vec<LaneId> = lanes.to_vec();
        let mut groups = Vec::new();
        for line in stop_lines {
            let named = self
                .objects
                .get(line)
                .map(|object| object.lanes.as_slice())
                .unwrap_or_default();
            let (crossed, others): (Vec<LaneId>, Vec<LaneId>) =
                rest.into_iter().partition(|lane| named.contains(lane));
            rest = others;
            if !crossed.is_empty() {
                groups.push((Some(line.clone()), crossed));
            }
        }
        if !rest.is_empty() {
            groups.push((None, rest));
        }
        groups
    }

    /// Where a light applies: the middle of the stop line it stops traffic at, if
    /// any — of the lines the rules that name it stop their lanes at
    /// ([`Map::traffic_light_stops`]), the one a lane of the light's own stops at,
    /// or the first of them where none does. CARLA builds a light's stop boxes
    /// from its signal's `s`, so a light whose rule has a stop line stops traffic
    /// there rather than under its own heads.
    pub fn light_stop_line(&self, light: &ObjectId) -> Option<Point3> {
        let governs = self
            .objects
            .get(light)
            .map(|object| object.lanes.as_slice())
            .unwrap_or_default();
        let stops: Vec<(ObjectId, Vec<LaneId>)> = self
            .rules
            .iter()
            .filter_map(|rule| match rule {
                TrafficRule::TrafficLight {
                    lights,
                    stop_lines,
                    lanes,
                } if lights.contains(light) => Some(self.traffic_light_stops(stop_lines, lanes)),
                _ => None,
            })
            .flatten()
            .filter_map(|(line, lanes)| Some((line?, lanes)))
            .collect();
        let (stop_line, _) = stops
            .iter()
            .find(|(_, lanes)| lanes.iter().any(|lane| governs.contains(lane)))
            .or(stops.first())?;
        let object = self.objects.get(stop_line)?;
        Some(match &object.geometry {
            ObjectGeometry::Point(position) => *position,
            ObjectGeometry::Line(curve) => curve.start_point().lerp(curve.end_point(), 0.5),
            ObjectGeometry::Band { left, right } => left.start_point().lerp(right.end_point(), 0.5),
        })
    }

    /// Lanes that reach `lane` in one step.
    pub fn predecessors(&self, lane: &LaneId) -> Vec<LaneId> {
        self.connections_to(lane)
            .into_iter()
            .map(|connection| connection.from.lane.clone())
            .collect()
    }

    /// The lanes a vehicle can drive in one run, starting from `start`.
    ///
    /// Follows the first successor at every branch and stops when the route would
    /// repeat a lane, so a ring road terminates rather than looping forever. Which
    /// branch to take is a policy rather than a fact about the map; it lives here so
    /// that two exporters driving the same map drive it the same way.
    pub fn route_from(&self, start: &LaneId) -> Vec<LaneId> {
        let mut route = vec![start.clone()];
        let mut seen: HashSet<LaneId> = HashSet::from([start.clone()]);
        loop {
            let last = route.last().expect("non-empty");
            let next = self
                .connections
                .iter()
                .find(|connection| &connection.from.lane == last)
                .map(|connection| connection.to.lane.clone());
            match next {
                Some(next) if seen.insert(next.clone()) => route.push(next),
                _ => return route,
            }
        }
    }

    /// A lane to set off from: the first drivable lane of a road that is not a
    /// junction connector, in the order the caller added them.
    pub fn default_start(&self) -> Option<LaneId> {
        self.lanes
            .iter()
            .find(|lane| {
                lane.lane_type.is_drivable()
                    && self
                        .road(&lane.road)
                        .is_some_and(|road| !road.is_connector())
            })
            .map(|lane| lane.id.clone())
    }

    /// Where a junction's arms would meet.
    ///
    /// The IR draws no such point: its arms stop short of the junction and the
    /// connectors cover the gap. A format that models a junction as a *place* — an
    /// OSM node, a SUMO junction — needs one, so it is computed here rather than
    /// twice over in the exporters.
    ///
    /// Not the average of the arm ends, which for two arms meeting at a corner lands
    /// out in the middle of the bend rather than where the roads cross. This is the
    /// point closest to every arm's centreline *carried on* — for a symmetric
    /// crossroads that is the true centre, and for a corner it is where the two lines
    /// intersect.
    ///
    /// Least squares over the lines: minimising the distance to each of them means
    /// solving `Σ(I − dᵢdᵢᵀ) p = Σ(I − dᵢdᵢᵀ) aᵢ`, in plan view. Arms that are all
    /// parallel make that singular — a road split in two through a junction does it —
    /// and then the average of the ends is the right answer anyway.
    pub fn junction_centre(&self, junction: &JunctionId) -> Option<Point3> {
        let mut ends: Vec<(Point3, (f64, f64))> = Vec::new();
        for road in self.roads.iter() {
            if road.is_connector() {
                continue;
            }
            for end in [RoadEnd::Start, RoadEnd::End] {
                if road.link.at(end) != Some(&RoadLinkTarget::Junction(junction.clone())) {
                    continue;
                }
                let tangent = match end {
                    RoadEnd::End => road.reference_line.end_tangent().ok()?,
                    RoadEnd::Start => road.reference_line.start_tangent().ok()?,
                };
                let direction = tangent.get();
                let horizontal = direction.x.hypot(direction.y);
                if horizontal < 1e-9 {
                    continue;
                }
                ends.push((
                    road.endpoint(end),
                    (direction.x / horizontal, direction.y / horizontal),
                ));
            }
        }
        if ends.is_empty() {
            return None;
        }

        let height = ends.iter().map(|(point, _)| point.z).sum::<f64>() / ends.len() as f64;
        let average = Point3::new(
            ends.iter().map(|(point, _)| point.x).sum::<f64>() / ends.len() as f64,
            ends.iter().map(|(point, _)| point.y).sum::<f64>() / ends.len() as f64,
            height,
        );

        let (mut axx, mut axy, mut ayy) = (0.0, 0.0, 0.0);
        let (mut bx, mut by) = (0.0, 0.0);
        for (point, (dx, dy)) in &ends {
            // I − ddᵀ, the projection onto the line's normal.
            let (pxx, pxy, pyy) = (1.0 - dx * dx, -dx * dy, 1.0 - dy * dy);
            axx += pxx;
            axy += pxy;
            ayy += pyy;
            bx += pxx * point.x + pxy * point.y;
            by += pxy * point.x + pyy * point.y;
        }
        let determinant = axx * ayy - axy * axy;
        if determinant.abs() < 1e-9 {
            return Some(average);
        }
        Some(Point3::new(
            (ayy * bx - axy * by) / determinant,
            (axx * by - axy * bx) / determinant,
            height,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_station_belongs_to_the_last_section_that_starts_at_or_before_it() {
        let road = Road {
            id: RoadId::new("r"),
            name: None,
            reference_line: Curve3::line(Point3::ORIGIN, Point3::new(100.0, 0.0, 0.0)).unwrap(),
            lane_offset: Poly3Profile::default(),
            lanes: Vec::new(),
            sections: [0.0, 40.0, 70.0]
                .into_iter()
                .map(|station| CrossSection {
                    station,
                    lanes: Vec::new(),
                })
                .collect(),
            junction: None,
            link: RoadLink::default(),
            road_type: RoadType::Town,
            speed_limit: None,
            superelevation: Poly3Profile::default(),
            pavement: PavementProfile::unknown(),
            form: FormOfWay::Unspecified,
            private: false,
            structure: StructureProfile::at_grade(),
        };
        assert_eq!(road.section_at(0.0), Some(0));
        assert_eq!(road.section_at(39.9), Some(0));
        // The station a section starts at is that section's, a hair either way.
        assert_eq!(road.section_at(40.0), Some(1));
        assert_eq!(road.section_at(40.0 - 1e-10), Some(1));
        assert_eq!(road.section_at(69.9), Some(1));
        // Past the end, the last section; before the start, none.
        assert_eq!(road.section_at(150.0), Some(2));
        assert_eq!(road.section_at(-1.0), None);
    }

    #[test]
    fn handedness_decides_which_side_a_forward_lane_lands_on() {
        assert_eq!(
            TrafficHandedness::RightHand.side_for(Direction::Forward),
            LateralSide::Right
        );
        assert_eq!(
            TrafficHandedness::LeftHand.side_for(Direction::Forward),
            LateralSide::Left
        );
        assert_eq!(
            TrafficHandedness::LeftHand.side_for(Direction::Backward),
            LateralSide::Right
        );
    }
}
