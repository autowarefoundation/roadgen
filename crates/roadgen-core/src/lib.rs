//! `roadgen-core` — the Canonical Road IR and the generator that fills it.
//!
//! This crate models a 3D road network so that one description can be written out as
//! OpenDRIVE, as Lanelet2, or as anything added later. It is a *generator*, not a
//! converter: nothing here parses an existing map.
//!
//! # How the pieces fit
//!
//! ```text
//!   Topology ── Geometry ── Semantics
//!        └──────────┬──────────┘
//!             Canonical Road IR
//!                   │
//!               Validation
//!                   │
//!            ┌──────┴──────┐
//!        OpenDRIVE      Lanelet2
//! ```
//!
//! Four separations are load-bearing, and every one of them is visible in the module
//! list: connectivity ([`topology`]) says nothing about coordinates; coordinates
//! ([`geometry`]) say nothing about meaning; meaning ([`semantics`]) says nothing
//! about file formats; and the physical encodings live in their own crates, which
//! depend on this one and are never depended upon by it.
//!
//! # Example
//!
//! ```
//! use roadgen_core::prelude::*;
//!
//! let mut builder = MapBuilder::default();
//! let lanes = || vec![
//!     LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Forward),
//!     LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Backward),
//! ];
//! let a = builder.add_road(
//!     RoadSpec::line(Point3::new(0.0, 0.0, 10.0), Point3::new(100.0, 0.0, 12.0), lanes())?
//!         .with_name("a"),
//! )?;
//! let b = builder.add_road(
//!     RoadSpec::line(Point3::new(100.0, 0.0, 12.0), Point3::new(200.0, 50.0, 15.0), lanes())?
//!         .with_name("b"),
//! )?;
//! builder.connect(&a, &b)?;
//!
//! let map = builder.finish()?.validate()?;
//! assert_eq!(map.roads.len(), 2);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # Design lineage
//!
//! The separation of features from topology, of geometry from semantics, of a
//! conceptual model from its physical encoding, relationships as first-class objects
//! and stable identifiers are ideas taken from GDF 5.1. Only the ideas: there is no
//! GDF feature catalogue, no feature or attribute codes, no GDF XML, and this is not
//! a GDF-conformant implementation.

pub mod approach;
pub mod arena;
pub mod asset;
pub mod builder;
pub mod buildings;
pub mod error;
pub mod geometry;
pub mod id;
pub mod land_cover;
pub mod layout;
pub mod look;
pub mod map;
pub mod scene;
pub mod semantics;
mod serial;
pub mod site;
pub mod structure;
pub mod surface;
pub mod terrain;
pub mod topology;
pub mod trace;
pub mod units;
pub mod validation;

pub use arena::Arena;
pub use asset::{
    Asset, AssetMode, Evidence, EvidenceKind, Generation, Level, MarkingStyle, Note, Placement,
    Provenance,
};
pub use builder::{CrossSectionSpec, LaneRef, LaneSpec, MapBuilder, RoadSpec};
pub use buildings::{Building, BuildingPart, Face, Footprint, Frontage, Roof, RoofShape, Solid};
pub use error::{BuildError, GeometryError, QuantityError, ValidationError, ValidationIssue};
pub use geometry::{
    Alignment, Arc3, Clothoid3, Curve3, Frame3, LaneHeight, Point3, Poly3Piece, Poly3Profile,
    Polyline3, SamplingConfig, Taper, Vector3, VerticalProfile, WidthProfile,
};
pub use id::{
    AssetId, BuildingId, BuildingPartId, ConnectionId, GradeSeparationId, InterchangeId,
    JunctionId, LandCoverId, LaneId, ObjectId, RoadId, SiteId, StructureId, SurfaceFeatureId,
    TinBreaklineId, TinSurfaceId,
};
pub use land_cover::LandCover;
pub use map::{
    CrossSection, EdgeKind, Lane, Map, MapMetadata, Projection, Road, Route, SectionEdge,
    TrafficHandedness,
};
pub use scene::{SceneSettings, SurfaceConfig};
pub use semantics::{
    BoundaryMarking, FormOfWay, LaneType, LightArrow, LightBulb, LightColor, LightHead, MapObject,
    MapObjectKind, MarkingColor, ObjectGeometry, PavedSurface, Pavement, PavementProfile,
    RoadMarking, RoadType, SemanticClass, TrafficRule, UnpavedSurface,
};
pub use site::Site;
pub use structure::{
    Bridge, BridgeForm, BridgeSpec, GradeSeparation, Interchange, Portal, RoadSpan, Structure,
    StructureKind, StructureMaterial, StructureProfile, StructureSpec, Support, SupportKind,
    Tunnel, TunnelForm, TunnelSpec, Underneath,
};
pub use surface::{
    BumpKind, BumpProfile, LanePath, Relief, RoughnessClass, SurfaceFeature, SurfaceFeatureKind,
};
pub use terrain::{Tin, TinBreakline, TinError, TinLocator, TinSurface};
pub use topology::{
    Direction, Junction, LaneConnection, LaneEnd, LaneEndpoint, LateralSide, RoadEnd, RoadEndpoint,
    RoadLink, RoadLinkTarget, Turn,
};
pub use trace::{IrRef, Relation, Trace, TraceLink};
pub use units::{GeoOrigin, PositiveWidth, SpeedLimit};
pub use validation::{UnvalidatedMap, ValidatedMap, ValidationConfig};

/// Everything a caller normally needs, in one import.
pub mod prelude {
    pub use crate::builder::{CrossSectionSpec, LaneRef, LaneSpec, MapBuilder, RoadSpec};
    pub use crate::buildings::{
        Building, BuildingPart, Footprint, Frontage, Roof, RoofShape, Solid,
    };
    pub use crate::geometry::{
        Alignment, Arc3, Clothoid3, Curve3, LaneHeight, Point3, Poly3Piece, Poly3Profile,
        SamplingConfig, Taper, WidthProfile,
    };
    pub use crate::id::{
        BuildingId, BuildingPartId, ConnectionId, JunctionId, LandCoverId, LaneId, ObjectId,
        RoadId, SiteId, SurfaceFeatureId, TinBreaklineId, TinSurfaceId,
    };
    pub use crate::land_cover::LandCover;
    pub use crate::map::{Map, MapMetadata, Projection, Route, TrafficHandedness};
    pub use crate::semantics::{
        BoundaryMarking, LaneType, LightArrow, LightBulb, LightColor, LightHead, MapObjectKind,
        MarkingColor, ObjectGeometry, RoadMarking, RoadType, TrafficRule,
    };
    pub use crate::site::Site;
    pub use crate::surface::{
        BumpKind, BumpProfile, LanePath, RoughnessClass, SurfaceFeature, SurfaceFeatureKind,
    };
    pub use crate::terrain::{Tin, TinBreakline, TinSurface};
    pub use crate::topology::{Direction, LaneEnd, LateralSide, RoadEnd};
    pub use crate::units::{GeoOrigin, PositiveWidth, SpeedLimit};
    pub use crate::validation::{UnvalidatedMap, ValidatedMap};
}
