//! What is said about the map's elements beside what they are: the 3D models that
//! draw them, how each came to be known, and how a line is painted.
//!
//! # Models that are not generated here
//!
//! A road, its pavements and the land are shapes this workspace generates from a few
//! numbers. A particular sign on a particular corner, or the building behind it, is
//! not: somebody — or some program looking at photographs — models it, and an
//! [`Asset`] is that model put on the map. It names a file, says where the model
//! stands, and says which elements of the IR it is the model of. The IR still holds
//! the sign: the stop line it goes with, the lanes it governs and the signal
//! OpenDRIVE writes are the object's, whoever drew the plate.
//!
//! Elements and assets are many to many. One pole carries three signs and is one
//! model of three objects; one bridge may come as four files. A tree is the model of
//! nothing the IR has a word for, and names no element at all.
//!
//! # Three ways to draw an element
//!
//! Which of them an element gets follows from the assets that name it, and is stated
//! nowhere else ([`Map::generation_of`]):
//!
//! - **procedural**: no asset names it, and what the generator makes of it is drawn;
//! - **explicit**: an asset [`Replace`](AssetMode::Replace)s it, and the generator
//!   draws nothing in its place, so nothing is ever drawn twice;
//! - **hybrid**: assets [`Add`](AssetMode::Add) to what the generator draws.
//!
//! A road, a lane, the land and paint are always the generator's: their shape is what
//! every HD-map export says it is, and a model in their place would be a second
//! answer. Validation refuses an asset that would replace one.
//!
//! # A placement is applied once
//!
//! An asset's file is in the asset's own frame — metres, `z` up, for something that
//! faces somewhere `+x` the way it faces, its foot at the origin — and
//! [`Placement`] takes that frame to the map's: scale, then turn, then move. Nothing
//! else moves it, and whoever draws it applies this and applies it once.

use std::collections::HashSet;

use crate::geometry::Point3;
use crate::id::{AssetId, LaneId};
use crate::map::Map;
use crate::semantics::{MapObjectKind, SemanticClass};
use crate::topology::LateralSide;
use crate::trace::IrRef;

/// Whether an asset stands in for what the generator makes of its elements, or
/// beside it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AssetMode {
    Replace,
    Add,
}

impl AssetMode {
    pub fn as_str(self) -> &'static str {
        match self {
            AssetMode::Replace => "replace",
            AssetMode::Add => "add",
        }
    }

    pub fn parse(value: &str) -> Option<AssetMode> {
        Some(match value.to_ascii_lowercase().as_str() {
            "replace" | "explicit" => AssetMode::Replace,
            "add" | "hybrid" => AssetMode::Add,
            _ => return None,
        })
    }
}

/// How an element is drawn; see the [module](self).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Generation {
    Procedural,
    Explicit,
    Hybrid,
}

impl Generation {
    pub fn as_str(self) -> &'static str {
        match self {
            Generation::Procedural => "procedural",
            Generation::Explicit => "explicit",
            Generation::Hybrid => "hybrid",
        }
    }
}

/// Whether something was seen or worked out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EvidenceKind {
    /// A sensor saw it.
    Observed,
    /// It was filled in: from its neighbours, from a rule, from a guess.
    Inferred,
}

impl EvidenceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            EvidenceKind::Observed => "observed",
            EvidenceKind::Inferred => "inferred",
        }
    }

    pub fn parse(value: &str) -> Option<EvidenceKind> {
        Some(match value.to_ascii_lowercase().as_str() {
            "observed" => EvidenceKind::Observed,
            "inferred" => EvidenceKind::Inferred,
            _ => return None,
        })
    }
}

/// What is known of how an element or an asset came to be on the map. An element
/// with none is one nobody said anything about, which is not the same as inferred.
#[derive(Debug, Clone, PartialEq)]
pub struct Evidence {
    /// The element, or an asset.
    pub element: IrRef,
    pub kind: EvidenceKind,
    /// How sure whoever says so is, 0 to 1.
    pub confidence: Option<f64>,
    /// What it was seen in or inferred from, in the caller's words: a log's frames,
    /// a fit's name.
    pub source: Option<String>,
}

/// Where an asset's own frame stands in the map's: scale, then turn, then move.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// Where the asset's origin goes, in the map's frame.
    pub position: Point3,
    /// A unit quaternion, `[w, x, y, z]`, from the asset's axes to the map's.
    pub orientation: [f64; 4],
    /// Along the asset's own axes.
    pub scale: [f64; 3],
}

impl Placement {
    /// Standing upright at `position`, turned `heading` radians anticlockwise from
    /// east, at its own size.
    pub fn upright(position: Point3, heading: f64) -> Placement {
        let (sin, cos) = (heading / 2.0).sin_cos();
        Placement {
            position,
            orientation: [cos, 0.0, 0.0, sin],
            scale: [1.0; 3],
        }
    }

    /// The placement's rotation as a matrix, by rows.
    pub fn rotation(&self) -> [[f64; 3]; 3] {
        let [w, x, y, z] = self.orientation;
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ]
    }

    /// Where a point of the asset's own frame stands on the map.
    pub fn apply(&self, point: Point3) -> Point3 {
        let scaled = [
            point.x * self.scale[0],
            point.y * self.scale[1],
            point.z * self.scale[2],
        ];
        let turned = self
            .rotation()
            .map(|row| row[0] * scaled[0] + row[1] * scaled[1] + row[2] * scaled[2]);
        Point3::new(
            self.position.x + turned[0],
            self.position.y + turned[1],
            self.position.z + turned[2],
        )
    }

    /// Which way the asset's `+x` points in plan, radians anticlockwise from east.
    pub fn heading(&self) -> f64 {
        let rotation = self.rotation();
        rotation[1][0].atan2(rotation[0][0])
    }

    /// What makes this no placement at all, if anything does.
    fn problem(&self) -> Option<String> {
        let numbers = [self.position.x, self.position.y, self.position.z]
            .into_iter()
            .chain(self.orientation)
            .chain(self.scale);
        if numbers.into_iter().any(|value| !value.is_finite()) {
            return Some("its placement holds a number that is not finite".into());
        }
        let norm = self.orientation.iter().map(|q| q * q).sum::<f64>().sqrt();
        if (norm - 1.0).abs() > 1e-6 {
            return Some(format!(
                "its orientation is a quaternion of length {norm}, not of one"
            ));
        }
        if self.scale.iter().any(|&scale| scale <= 0.0) {
            return Some(format!(
                "its scale is {:?}, not more than nothing",
                self.scale
            ));
        }
        None
    }
}

/// A 3D model from outside, put on the map.
#[derive(Debug, Clone, PartialEq)]
pub struct Asset {
    pub id: AssetId,
    /// The file, relative to wherever the map's assets are kept, with `/` between
    /// folders; or an absolute path.
    pub uri: String,
    /// The file's SHA-256 in lower-case hex, when whoever put it here took one, so
    /// that a model changed since can be told from the one that was meant.
    pub sha256: Option<String>,
    /// What it is the model of. Empty for something the IR has no element for.
    pub elements: Vec<IrRef>,
    pub placement: Placement,
    pub class: SemanticClass,
    pub mode: AssetMode,
}

/// How one boundary of one lane is painted, where that is not how the map's other
/// lines are.
///
/// The boundary stays where it is: it is what the exports call the lane's edge. This
/// is about the paint, which a road crew laid beside the edge, wider or narrower and
/// with a dash of its own.
#[derive(Debug, Clone, PartialEq)]
pub struct MarkingStyle {
    pub lane: LaneId,
    /// Which of its boundaries: `Left` and `Right` along the reference line, as
    /// [`Lane::left_marking`](crate::map::Lane::left_marking) has it.
    pub side: LateralSide,
    /// Metres; `None` for the map's own.
    pub width: Option<f64>,
    /// The painted length of a broken line and the gap after it, metres.
    pub dash: Option<(f64, f64)>,
    /// How far the line is from the boundary, metres to the left.
    pub offset: f64,
}

impl Map {
    /// Whether the map holds the element named.
    pub fn holds(&self, element: &IrRef) -> bool {
        match element {
            IrRef::Road(id) => self.roads.contains(id),
            IrRef::Lane(id) => self.lanes.contains(id),
            IrRef::Junction(id) => self.junctions.contains(id),
            IrRef::Connection(id) => self.connections.contains(id),
            IrRef::Object(id) => self.objects.contains(id),
            IrRef::Building(id) => self.buildings.contains(id),
            IrRef::BuildingPart(id) => self.building_parts.contains(id),
            IrRef::Rule(index) => *index < self.rules.len(),
            IrRef::Site(id) => self.sites.contains(id),
            IrRef::TinSurface(id) => self.tin_surfaces.contains(id),
            IrRef::TinBreakline(id) => self.tin_breaklines.contains(id),
            IrRef::LandCover(id) => self.land_covers.contains(id),
            IrRef::Structure(id) => self.structures.contains(id),
            IrRef::GradeSeparation(id) => self.grade_separations.contains(id),
            IrRef::Interchange(id) => self.interchanges.contains(id),
            IrRef::SurfaceFeature(id) => self.surface_features.contains(id),
            IrRef::Asset(id) => self.assets.contains(id),
        }
    }

    /// The assets that name `element`, in the map's order.
    pub fn assets_of<'a>(&'a self, element: &'a IrRef) -> impl Iterator<Item = &'a Asset> {
        self.assets
            .iter()
            .filter(move |asset| asset.elements.contains(element))
    }

    /// How `element` is drawn.
    pub fn generation_of(&self, element: &IrRef) -> Generation {
        let mut generation = Generation::Procedural;
        for asset in self.assets_of(element) {
            match asset.mode {
                AssetMode::Replace => return Generation::Explicit,
                AssetMode::Add => generation = Generation::Hybrid,
            }
        }
        generation
    }

    /// Every element an asset is drawn in place of, by its printed identifier.
    pub fn replaced(&self) -> HashSet<&str> {
        self.assets
            .iter()
            .filter(|asset| asset.mode == AssetMode::Replace)
            .flat_map(|asset| &asset.elements)
            .filter_map(IrRef::as_str)
            .collect()
    }

    /// How the boundary on `side` of `lane` is painted, if it was said.
    pub fn marking_style(&self, lane: &LaneId, side: LateralSide) -> Option<&MarkingStyle> {
        self.marking_styles
            .iter()
            .find(|style| style.lane == *lane && style.side == side)
    }

    /// The evidence for `element`, if any was given.
    pub fn evidence_of(&self, element: &IrRef) -> Option<&Evidence> {
        self.evidence.iter().find(|held| held.element == *element)
    }

    /// Why `element` cannot be drawn by something other than the generator, or
    /// `None` when it can.
    fn irreplaceable(&self, element: &IrRef) -> Option<&'static str> {
        const SHAPED: &str = "is always generated, since its shape is what every export says \
                              it is; add to it instead";
        match element {
            IrRef::Building(_) | IrRef::BuildingPart(_) | IrRef::Structure(_) => None,
            IrRef::Object(id) => match self.objects.get(id).map(|object| &object.kind) {
                Some(MapObjectKind::StopLine | MapObjectKind::Crosswalk) => Some(SHAPED),
                _ => None,
            },
            IrRef::Road(_)
            | IrRef::Lane(_)
            | IrRef::TinSurface(_)
            | IrRef::TinBreakline(_)
            | IrRef::LandCover(_)
            | IrRef::SurfaceFeature(_) => Some(SHAPED),
            _ => Some("is nothing that is drawn, so there is nothing to replace"),
        }
    }
}

/// Everything wrong with the map's assets, evidence and marking styles, each as the
/// element it is wrong of and what is wrong with it.
pub(crate) fn problems(map: &Map) -> Vec<(String, String)> {
    let mut problems = Vec::new();
    let mut wrong = |of: String, detail: String| problems.push((of, detail));
    for asset in map.assets.iter() {
        let id = asset.id.to_string();
        if asset.uri.trim().is_empty() {
            wrong(id.clone(), "it names no file".into());
        }
        if let Some(problem) = asset.placement.problem() {
            wrong(id.clone(), problem);
        }
        if let Some(digest) = &asset.sha256 {
            let hex = |c: char| c.is_ascii_digit() || ('a'..='f').contains(&c);
            if digest.len() != 64 || !digest.chars().all(hex) {
                wrong(id.clone(), format!("{digest:?} is not a SHA-256 in hex"));
            }
        }
        for element in &asset.elements {
            if !map.holds(element) {
                wrong(
                    id.clone(),
                    format!("it is the model of {element}, which is not on the map"),
                );
            } else if asset.mode == AssetMode::Replace {
                if let Some(reason) = map.irreplaceable(element) {
                    wrong(id.clone(), format!("it replaces {element}, which {reason}"));
                }
            }
        }
        if asset.mode == AssetMode::Replace && asset.elements.is_empty() {
            wrong(
                id.clone(),
                "it replaces nothing: it names no element, so it can only be added".into(),
            );
        }
    }
    for evidence in &map.evidence {
        let of = evidence.element.to_string();
        if !map.holds(&evidence.element) {
            wrong(
                of.clone(),
                "there is evidence for it and it is not on the map".into(),
            );
        }
        if let Some(confidence) = evidence.confidence {
            if !(0.0..=1.0).contains(&confidence) {
                wrong(
                    of,
                    format!("a confidence of {confidence} is not from 0 to 1"),
                );
            }
        }
    }
    for style in &map.marking_styles {
        let of = style.lane.to_string();
        if !map.lanes.contains(&style.lane) {
            wrong(
                of.clone(),
                "a line of it has a style and it is not on the map".into(),
            );
        }
        let lengths = style.width.into_iter().chain(style.dash.map(|dash| dash.0));
        if lengths.into_iter().any(|m| !(m.is_finite() && m > 0.0))
            || style
                .dash
                .is_some_and(|(_, gap)| !(gap.is_finite() && gap >= 0.0))
            || !style.offset.is_finite()
        {
            wrong(of, format!("a line of it cannot be painted {style:?}"));
        }
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;

    fn map() -> (MapBuilder, ObjectId) {
        let mut builder = MapBuilder::default();
        let lane = LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Forward);
        let line = RoadSpec::line(Point3::ORIGIN, Point3::new(50.0, 0.0, 0.0), vec![lane]);
        let road = builder.add_road(line.unwrap().with_name("a")).unwrap();
        let lane = LaneRef::new(road, 0);
        let sign = builder.add_traffic_sign(&lane, LaneEnd::End, "stop", 2.5);
        (builder, sign.unwrap())
    }

    fn asset(id: &str, mode: AssetMode, elements: Vec<IrRef>) -> Asset {
        Asset {
            id: AssetId::new(id),
            uri: "sign.glb".into(),
            sha256: None,
            elements,
            placement: Placement::upright(Point3::new(50.0, -3.0, 0.0), 0.0),
            class: SemanticClass::TrafficSign,
            mode,
        }
    }

    fn issues(builder: MapBuilder) -> Vec<String> {
        let map = builder.finish().unwrap();
        let config = crate::ValidationConfig::for_map(map.as_map());
        map.issues(config).iter().map(ToString::to_string).collect()
    }

    #[test]
    fn a_placement_scales_then_turns_then_moves() {
        let mut placement =
            Placement::upright(Point3::new(10.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        placement.scale = [2.0, 1.0, 3.0];
        // Two metres along the asset's x, which now points north.
        let at = placement.apply(Point3::new(1.0, 0.0, 1.0));
        assert!(at.distance_to(Point3::new(10.0, 2.0, 4.0)) < 1e-12);
        assert!((placement.heading() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn an_element_is_drawn_as_the_assets_that_name_it_say() {
        let (mut builder, sign) = map();
        let element = IrRef::Object(sign);
        let drawn = |builder: &MapBuilder| {
            let map = builder.clone().finish().unwrap();
            map.as_map().generation_of(&element)
        };
        assert_eq!(drawn(&builder), Generation::Procedural);
        builder.set_asset(asset("arrow", AssetMode::Add, vec![element.clone()]));
        assert_eq!(drawn(&builder), Generation::Hybrid);
        builder.set_asset(asset("plate", AssetMode::Replace, vec![element.clone()]));
        assert_eq!(drawn(&builder), Generation::Explicit);
        assert!(issues(builder).is_empty());
    }

    #[test]
    fn a_road_is_never_replaced() {
        let (mut builder, _) = map();
        let road = IrRef::Road(RoadId::new("a"));
        builder.set_asset(asset("x", AssetMode::Replace, vec![road.clone()]));
        assert!(issues(builder.clone())[0].contains("always generated"));
        builder.set_asset(asset("x", AssetMode::Add, vec![road]));
        assert!(issues(builder).is_empty());
    }

    #[test]
    fn an_asset_of_nothing_can_only_be_added() {
        let (mut builder, _) = map();
        builder.set_asset(asset("tree", AssetMode::Add, vec![]));
        assert!(issues(builder.clone()).is_empty());
        builder.set_asset(asset("tree", AssetMode::Replace, vec![]));
        assert!(issues(builder)[0].contains("can only be added"));
    }

    #[test]
    fn an_asset_that_cannot_stand_where_it_says_is_refused() {
        let (mut builder, _) = map();
        let mut bad = asset(
            "x",
            AssetMode::Add,
            vec![IrRef::Object(ObjectId::new("gone"))],
        );
        bad.placement.orientation = [2.0, 0.0, 0.0, 0.0];
        builder.set_asset(bad);
        let found = issues(builder).join("\n");
        assert!(
            found.contains("not of one") && found.contains("not on the map"),
            "{found}"
        );
    }
}
