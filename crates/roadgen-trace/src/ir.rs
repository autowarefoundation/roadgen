//! The IR dump: every element of a map by its identifier, with what it belongs to and
//! what it connects to, and none of its geometry.
//!
//! This is what a trace needs from the IR and no more. A lookup across two formats
//! only has to know which IR element each side came from; the dump is for the cases
//! where one side has no counterpart — a junction connector SUMO folds into a
//! connection — and the lookup has to step to a neighbour instead. Geometry would make
//! the file a hundred times larger and its schema a promise about every curve type,
//! for nothing a lookup uses.
//!
//! The [fingerprint](IrDocument::fingerprint) is a digest of the dump's body. Every
//! trace file records the fingerprint of the map it was written from, so that files
//! written apart can be checked to belong together before they are joined. The body
//! leaves the geometry out but not unaccounted for: its
//! [`geometry`](IrCatalog::geometry) field is a digest of everything the catalogue
//! does not spell out, so two maps with the same elements in different places — a stop
//! line moved onto a light's node, which changes what OpenStreetMap merges — have
//! different fingerprints, and their traces are not joined.

use std::fmt::{self, Write as _};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use roadgen_core::map::Map;
use roadgen_core::semantics::{MapObjectKind, TrafficRule};
use roadgen_core::topology::{LaneEndpoint, RoadLinkTarget};

/// The schema a dump is written with.
pub const IR_SCHEMA: &str = "roadgen-ir/1";

/// Who wrote a file, so that a change in how ids are assigned can be told apart from
/// a change in the map.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Generator {
    pub name: String,
    pub version: String,
}

impl Generator {
    pub fn this() -> Self {
        Generator {
            name: "roadgen".into(),
            version: env!("CARGO_PKG_VERSION").into(),
        }
    }
}

/// A dump as it is written to disk.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IrDocument {
    pub schema: String,
    pub generator: Generator,
    /// `sha256:<hex>` of [`body`](Self::body), serialised compactly.
    pub fingerprint: String,
    #[serde(flatten)]
    pub body: IrCatalog,
}

impl IrDocument {
    /// Whether the body still hashes to the fingerprint the document states.
    ///
    /// The fingerprint is what traces are matched against, so a body edited under an
    /// unchanged fingerprint would be joined to traces of a map it no longer
    /// describes.
    pub fn check(&self, name: &str) -> Result<(), crate::TraceError> {
        let actual = self.body.fingerprint();
        if actual == self.fingerprint {
            Ok(())
        } else {
            Err(crate::TraceError::Altered {
                path: name.to_owned(),
                stated: self.fingerprint.clone(),
                actual,
            })
        }
    }

    pub fn of(map: &Map) -> Self {
        let body = IrCatalog::of(map);
        IrDocument {
            schema: IR_SCHEMA.into(),
            generator: Generator::this(),
            fingerprint: body.fingerprint(),
            body,
        }
    }
}

/// The part of a dump the fingerprint covers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IrCatalog {
    pub metadata: MetadataEntry,
    pub roads: Vec<RoadEntry>,
    pub lanes: Vec<LaneEntry>,
    pub junctions: Vec<JunctionEntry>,
    pub connections: Vec<ConnectionEntry>,
    pub objects: Vec<ObjectEntry>,
    pub rules: Vec<RuleEntry>,
    pub buildings: Vec<BuildingEntry>,
    /// Left out of a dump that has none, so a map with no terrain, land cover or
    /// site dumps — and fingerprints — exactly as it did before those existed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sites: Vec<SiteEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tin_surfaces: Vec<TinSurfaceEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tin_breaklines: Vec<TinBreaklineEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub land_covers: Vec<LandCoverEntry>,
    /// Left out when empty, like the terrain above: a map with no bridge, tunnel
    /// or interchange dumps as it did before those existed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structures: Vec<StructureEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grade_separations: Vec<GradeSeparationEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub interchanges: Vec<InterchangeEntry>,
    /// Left out when empty: a map whose surface is as designed dumps as it did
    /// before surface features existed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub surface_features: Vec<SurfaceFeatureEntry>,
    /// Left out when empty: a map with no model from outside dumps as it did before
    /// there could be one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assets: Vec<AssetEntry>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub evidence: Vec<EvidenceEntry>,
    /// `sha256:<hex>` of the whole IR — geometry, sampling, footprints and every
    /// other field the entries above leave out — so the fingerprint covers what the
    /// exports are written from, and not only what a lookup reads.
    ///
    /// Taken over the elements' `Debug` rendering in the IR's own order, which is
    /// deterministic for a given build of roadgen; like every fingerprint here it is
    /// for telling whether files came from the same map, not for comparing across
    /// versions.
    pub geometry: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MetadataEntry {
    pub name: Option<String>,
    pub origin: OriginEntry,
    pub projection: String,
    pub handedness: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OriginEntry {
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RoadEntry {
    pub id: String,
    pub name: Option<String>,
    #[serde(rename = "type")]
    pub road_type: String,
    /// The junction a connector road runs through; `None` for every other road.
    pub junction: Option<String>,
    pub sections: Vec<SectionEntry>,
    pub predecessor: Option<LinkEntry>,
    pub successor: Option<LinkEntry>,
    pub speed_limit_mps: Option<f64>,
    /// `(station, surface)` for each stretch whose pavement was stated.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pavement: Vec<PavementEntry>,
    /// The road's form of way, when one was stated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub form: Option<String>,
    /// Whether the road is on private land.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub private: bool,
    /// The stretches of it on a bridge or in a tunnel.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structures: Vec<StructureSpanEntry>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructureSpanEntry {
    pub structure: String,
    pub from: f64,
    pub to: f64,
}

/// A stretch of a road, by station, and what is there.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpanEntry {
    pub road: String,
    pub from: f64,
    pub to: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructureEntry {
    pub id: String,
    pub name: Option<String>,
    pub kind: String,
    pub form: String,
    pub carries: Vec<SpanEntry>,
    pub site: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GradeSeparationEntry {
    pub id: String,
    pub over: SpanEntry,
    /// A road's stretch, or a land cover's id.
    pub under: String,
    pub via: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InterchangeEntry {
    pub id: String,
    pub name: Option<String>,
    pub kind: String,
    pub junctions: Vec<String>,
    pub roads: Vec<String>,
    pub structures: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PavementEntry {
    pub station: f64,
    pub paved: bool,
    pub surface: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SiteEntry {
    pub id: String,
    pub name: Option<String>,
    pub kind: String,
    pub land_covers: Vec<String>,
    pub surfaces: Vec<String>,
    pub roads: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TinSurfaceEntry {
    pub id: String,
    pub site: Option<String>,
    pub breaklines: Vec<String>,
    pub nodes: usize,
    pub triangles: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TinBreaklineEntry {
    pub id: String,
    pub surface: String,
    pub kind: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LandCoverEntry {
    pub id: String,
    pub site: Option<String>,
    pub kind: String,
    pub draped_on: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurfaceFeatureEntry {
    pub id: String,
    pub road: String,
    pub kind: String,
    pub station: f64,
    pub length: f64,
    pub offset: f64,
    pub width: f64,
}

/// A 3D model from outside, and what it is the model of.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssetEntry {
    pub id: String,
    pub uri: String,
    pub mode: String,
    pub class: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elements: Vec<String>,
}

/// Whether an element was seen or filled in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EvidenceEntry {
    pub element: String,
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SectionEntry {
    pub station: f64,
    pub lanes: Vec<String>,
}

/// What a road continues into: a road's end, or a junction.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum LinkEntry {
    Road { road: String, end: String },
    Junction { junction: String },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaneEntry {
    pub id: String,
    pub road: String,
    pub section: usize,
    /// The lane's position in its road's list, as the caller wrote it.
    pub index: usize,
    pub side: String,
    pub ordinal: usize,
    pub direction: String,
    #[serde(rename = "type")]
    pub lane_type: String,
    pub station_range: [f64; 2],
    pub speed_limit_mps: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JunctionEntry {
    pub id: String,
    pub name: Option<String>,
    pub incoming: Vec<String>,
    pub connecting: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub interchange: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConnectionEntry {
    pub id: String,
    pub from: EndpointEntry,
    pub to: EndpointEntry,
    pub junction: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EndpointEntry {
    pub lane: String,
    pub end: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObjectEntry {
    pub id: String,
    pub kind: String,
    /// A sign's code, in whatever catalogue the caller used.
    pub code: Option<String>,
    pub lanes: Vec<String>,
    /// The structure a barrier is part of: a bridge, for its parapet. Left out for
    /// everything else, so a map with no bridge dumps as it always did.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structure: Option<String>,
}

/// A traffic rule, which has no identifier of its own and is named `rule/<index>`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RuleEntry {
    pub id: String,
    pub kind: String,
    pub lanes: Vec<String>,
    /// The lights and the stop line the rule refers to.
    pub objects: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BuildingEntry {
    pub id: String,
    pub kind: String,
    pub parts: Vec<String>,
    /// The road it faces, when it was placed along one.
    pub frontage: Option<String>,
}

impl IrCatalog {
    pub fn of(map: &Map) -> Self {
        let metadata = &map.metadata;
        IrCatalog {
            metadata: MetadataEntry {
                name: metadata.name.clone(),
                origin: OriginEntry {
                    latitude: metadata.origin.latitude(),
                    longitude: metadata.origin.longitude(),
                    altitude: metadata.origin.altitude(),
                },
                projection: metadata.projection.as_str().into(),
                handedness: metadata.handedness.as_str().into(),
            },
            roads: map
                .roads
                .iter()
                .map(|road| RoadEntry {
                    id: road.id.to_string(),
                    name: road.name.clone(),
                    road_type: road.road_type.as_str().into(),
                    junction: road.junction.as_ref().map(ToString::to_string),
                    sections: road
                        .sections
                        .iter()
                        .map(|section| SectionEntry {
                            station: section.station,
                            lanes: section.lanes.iter().map(ToString::to_string).collect(),
                        })
                        .collect(),
                    predecessor: road.link.predecessor.as_ref().map(link_entry),
                    successor: road.link.successor.as_ref().map(link_entry),
                    speed_limit_mps: road.speed_limit.map(|limit| limit.mps()),
                    pavement: road
                        .pavement
                        .spans()
                        .iter()
                        .map(|&(station, pavement)| PavementEntry {
                            station,
                            paved: pavement.is_paved(),
                            surface: pavement.surface_str().into(),
                        })
                        .collect(),
                    form: (road.form != roadgen_core::semantics::FormOfWay::Unspecified)
                        .then(|| road.form.as_str().to_owned()),
                    private: road.private,
                    structures: road
                        .structure
                        .spans()
                        .iter()
                        .map(|span| StructureSpanEntry {
                            structure: span.structure.to_string(),
                            from: span.from,
                            to: span.to,
                        })
                        .collect(),
                })
                .collect(),
            lanes: map
                .lanes
                .iter()
                .map(|lane| LaneEntry {
                    id: lane.id.to_string(),
                    road: lane.road.to_string(),
                    section: lane.section,
                    index: lane.index,
                    side: lane.side.as_str().into(),
                    ordinal: lane.ordinal,
                    direction: lane.direction.as_str().into(),
                    lane_type: lane.lane_type.as_str().into(),
                    station_range: [lane.station_range.0, lane.station_range.1],
                    speed_limit_mps: lane.speed_limit.map(|limit| limit.mps()),
                })
                .collect(),
            junctions: map
                .junctions
                .iter()
                .map(|junction| JunctionEntry {
                    id: junction.id.to_string(),
                    name: junction.name.clone(),
                    incoming: junction
                        .incoming_roads
                        .iter()
                        .map(ToString::to_string)
                        .collect(),
                    connecting: junction
                        .connecting_roads
                        .iter()
                        .map(ToString::to_string)
                        .collect(),
                    interchange: junction.interchange.as_ref().map(ToString::to_string),
                })
                .collect(),
            connections: map
                .connections
                .iter()
                .map(|connection| ConnectionEntry {
                    id: connection.id.to_string(),
                    from: endpoint_entry(&connection.from),
                    to: endpoint_entry(&connection.to),
                    junction: connection.junction.as_ref().map(ToString::to_string),
                })
                .collect(),
            objects: map
                .objects
                .iter()
                .map(|object| ObjectEntry {
                    id: object.id.to_string(),
                    kind: object.kind.as_str().into(),
                    code: match &object.kind {
                        MapObjectKind::TrafficSign { code } => Some(code.clone()),
                        _ => None,
                    },
                    lanes: object.lanes.iter().map(ToString::to_string).collect(),
                    structure: match &object.kind {
                        MapObjectKind::Barrier {
                            structure: Some(structure),
                            ..
                        } => Some(structure.to_string()),
                        _ => None,
                    },
                })
                .collect(),
            rules: map
                .rules
                .iter()
                .enumerate()
                .map(|(index, rule)| RuleEntry {
                    id: roadgen_core::IrRef::Rule(index).to_string(),
                    kind: rule.kind_str().into(),
                    lanes: rule.lanes().iter().map(ToString::to_string).collect(),
                    objects: rule_objects(rule),
                })
                .collect(),
            buildings: map
                .buildings
                .iter()
                .map(|building| BuildingEntry {
                    id: building.id.to_string(),
                    kind: building.kind.clone(),
                    parts: building.parts.iter().map(ToString::to_string).collect(),
                    frontage: building
                        .frontage
                        .as_ref()
                        .map(|frontage| frontage.road.to_string()),
                })
                .collect(),
            sites: map
                .sites
                .iter()
                .map(|site| SiteEntry {
                    id: site.id.to_string(),
                    name: site.name.clone(),
                    kind: site.kind.clone(),
                    land_covers: site.land_covers.iter().map(ToString::to_string).collect(),
                    surfaces: site.surfaces.iter().map(ToString::to_string).collect(),
                    roads: site.roads.iter().map(ToString::to_string).collect(),
                })
                .collect(),
            tin_surfaces: map
                .tin_surfaces
                .iter()
                .map(|surface| TinSurfaceEntry {
                    id: surface.id.to_string(),
                    site: surface.site.as_ref().map(ToString::to_string),
                    breaklines: surface.breaklines.iter().map(ToString::to_string).collect(),
                    nodes: surface.tin.nodes().len(),
                    triangles: surface.tin.triangles().len(),
                })
                .collect(),
            tin_breaklines: map
                .tin_breaklines
                .iter()
                .map(|breakline| TinBreaklineEntry {
                    id: breakline.id.to_string(),
                    surface: breakline.surface.to_string(),
                    kind: breakline.kind.clone(),
                })
                .collect(),
            land_covers: map
                .land_covers
                .iter()
                .map(|cover| LandCoverEntry {
                    id: cover.id.to_string(),
                    site: cover.site.as_ref().map(ToString::to_string),
                    kind: cover.kind.clone(),
                    draped_on: cover.draped_on.as_ref().map(ToString::to_string),
                })
                .collect(),
            structures: map
                .structures
                .iter()
                .map(|structure| StructureEntry {
                    id: structure.id.to_string(),
                    name: structure.name.clone(),
                    kind: structure.kind.as_str().into(),
                    form: structure.kind.form().into(),
                    carries: structure.carries.iter().map(span_entry).collect(),
                    site: structure.site.as_ref().map(ToString::to_string),
                })
                .collect(),
            grade_separations: map
                .grade_separations
                .iter()
                .map(|separation| GradeSeparationEntry {
                    id: separation.id.to_string(),
                    over: span_entry(&separation.over),
                    under: match &separation.under {
                        roadgen_core::structure::Underneath::Road(span) => {
                            format!("{}@{:.3}-{:.3}", span.road, span.from, span.to)
                        }
                        roadgen_core::structure::Underneath::LandCover(cover) => cover.to_string(),
                    },
                    via: separation.via.to_string(),
                })
                .collect(),
            interchanges: map
                .interchanges
                .iter()
                .map(|interchange| InterchangeEntry {
                    id: interchange.id.to_string(),
                    name: interchange.name.clone(),
                    kind: interchange.kind.clone(),
                    junctions: interchange
                        .junctions
                        .iter()
                        .map(ToString::to_string)
                        .collect(),
                    roads: interchange.roads.iter().map(ToString::to_string).collect(),
                    structures: interchange
                        .structures
                        .iter()
                        .map(ToString::to_string)
                        .collect(),
                })
                .collect(),
            surface_features: map
                .surface_features
                .iter()
                .map(|feature| SurfaceFeatureEntry {
                    id: feature.id.to_string(),
                    road: feature.road.to_string(),
                    kind: feature.kind.as_str().into(),
                    station: feature.station,
                    length: feature.length,
                    offset: feature.offset,
                    width: feature.width,
                })
                .collect(),
            assets: map
                .assets
                .iter()
                .map(|asset| AssetEntry {
                    id: asset.id.to_string(),
                    uri: asset.uri.clone(),
                    mode: asset.mode.as_str().into(),
                    class: asset.class.as_str().into(),
                    elements: asset.elements.iter().map(ToString::to_string).collect(),
                })
                .collect(),
            evidence: map
                .evidence
                .iter()
                .map(|evidence| EvidenceEntry {
                    element: evidence.element.to_string(),
                    kind: evidence.kind.as_str().into(),
                    confidence: evidence.confidence,
                    source: evidence.source.clone(),
                })
                .collect(),
            geometry: geometry_digest(map),
        }
    }

    /// `sha256:<hex>` of the catalogue serialised compactly.
    ///
    /// Field order is the struct's and element order is the IR's own insertion order,
    /// so the same map always hashes the same.
    pub fn fingerprint(&self) -> String {
        let bytes = serde_json::to_vec(self).expect("a catalogue is plain data");
        sha256_tag(&Sha256::digest(bytes))
    }
}

/// Hashes what is formatted into it, rather than collecting it first: a road's
/// rendering runs to every vertex of its curves.
struct Hasher(Sha256);
impl fmt::Write for Hasher {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        self.0.update(text.as_bytes());
        Ok(())
    }
}

/// A digest of each element of `map` by its identifier, in the map's own order: for
/// whoever has two states of a map and asks which elements are not the same in both.
/// A rule has no name and is called by its place; the map's own settings are `map`.
pub fn element_digests(map: &Map) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let mut feed = |id: String, x: &dyn fmt::Debug| {
        let mut digest = Hasher(Sha256::new());
        write!(digest, "{x:?}").expect("hashing does not fail");
        out.push((id, sha256_tag(&digest.0.finalize())));
    };
    feed("map".into(), &map.metadata);
    macro_rules! each {
        ($($arena:ident),*) => {
            $(map.$arena.iter().for_each(|x| feed(x.id.to_string(), x));)*
        };
    }
    each!(roads, lanes, junctions, connections, objects);
    for (index, rule) in map.rules.iter().enumerate() {
        feed(roadgen_core::IrRef::Rule(index).to_string(), rule);
    }
    each!(
        buildings,
        building_parts,
        sites,
        tin_surfaces,
        tin_breaklines,
        land_covers
    );
    each!(
        structures,
        grade_separations,
        interchanges,
        surface_features,
        assets
    );
    out
}

/// A digest of every element of `map`, field by field.
///
/// Element by element rather than of the `Map` as a whole, because an arena's lookup
/// table is a hash map, whose `Debug` order is not the same from one run to the next.
fn geometry_digest(map: &Map) -> String {
    let mut digest = Hasher(Sha256::new());
    let mut feed = |x: &dyn fmt::Debug| {
        writeln!(digest, "{x:?}").expect("hashing does not fail");
    };
    feed(&map.metadata);
    map.roads.iter().for_each(|x| feed(x));
    map.lanes.iter().for_each(|x| feed(x));
    map.junctions.iter().for_each(|x| feed(x));
    map.connections.iter().for_each(|x| feed(x));
    map.objects.iter().for_each(|x| feed(x));
    map.rules.iter().for_each(|x| feed(x));
    map.buildings.iter().for_each(|x| feed(x));
    map.building_parts.iter().for_each(|x| feed(x));
    map.sites.iter().for_each(|x| feed(x));
    map.tin_surfaces.iter().for_each(|x| feed(x));
    map.tin_breaklines.iter().for_each(|x| feed(x));
    map.land_covers.iter().for_each(|x| feed(x));
    map.structures.iter().for_each(|x| feed(x));
    map.grade_separations.iter().for_each(|x| feed(x));
    map.interchanges.iter().for_each(|x| feed(x));
    map.surface_features.iter().for_each(|x| feed(x));
    // Nothing is fed for a map that has none, which keeps its digest what it was.
    map.assets.iter().for_each(|x| feed(x));
    map.evidence.iter().for_each(|x| feed(x));
    map.marking_styles.iter().for_each(|x| feed(x));
    sha256_tag(&digest.0.finalize())
}

fn span_entry(span: &roadgen_core::structure::RoadSpan) -> SpanEntry {
    SpanEntry {
        road: span.road.to_string(),
        from: span.from,
        to: span.to,
    }
}

fn link_entry(target: &RoadLinkTarget) -> LinkEntry {
    match target {
        RoadLinkTarget::Road(endpoint) => LinkEntry::Road {
            road: endpoint.road.to_string(),
            end: endpoint.end.as_str().into(),
        },
        RoadLinkTarget::Junction(junction) => LinkEntry::Junction {
            junction: junction.to_string(),
        },
    }
}

fn endpoint_entry(endpoint: &LaneEndpoint) -> EndpointEntry {
    EndpointEntry {
        lane: endpoint.lane.to_string(),
        end: endpoint.end.as_str().into(),
    }
}

fn rule_objects(rule: &TrafficRule) -> Vec<String> {
    match rule {
        TrafficRule::TrafficLight {
            lights, stop_lines, ..
        } => lights
            .iter()
            .chain(stop_lines)
            .map(ToString::to_string)
            .collect(),
        TrafficRule::RightOfWay { stop_line, .. } => {
            stop_line.iter().map(ToString::to_string).collect()
        }
        TrafficRule::SpeedLimit { .. } => Vec::new(),
    }
}

/// A finished SHA-256 digest as every file here writes one: `sha256:<hex>`, so a
/// digest says what it was taken with.
pub(crate) fn sha256_tag(digest: &[u8]) -> String {
    let hex: String = digest.iter().map(|byte| format!("{byte:02x}")).collect();
    format!("sha256:{hex}")
}
