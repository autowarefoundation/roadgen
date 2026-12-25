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

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::arena::Arena;
use crate::geometry::Point3;
use crate::id::{AssetId, LaneId};
use crate::map::Map;
use crate::semantics::{MapObjectKind, SemanticClass};
use crate::topology::LateralSide;
use crate::trace::IrRef;

/// Whether an asset stands in for what the generator makes of its elements, or
/// beside it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Asset {
    pub id: AssetId,
    /// The file, relative to wherever the map's assets are kept, with `/` between
    /// folders; or an absolute path.
    pub uri: String,
    /// The file's SHA-256 in lower-case hex, when whoever put it here took one, so
    /// that a model changed since can be told from the one that was meant. Of a model in
    /// several files, a `.gltf` and its pictures, it is of all of them.
    pub sha256: Option<String>,
    /// What it is the model of. Empty for something the IR has no element for.
    pub elements: Vec<IrRef>,
    pub placement: Placement,
    pub class: SemanticClass,
    pub mode: AssetMode,
    /// Which part of its elements it is, when it is not the whole of them: the
    /// `pole` of a light whose arm and heads stay generated. One of
    /// [`components_of`] its elements' kind.
    pub component: Option<String>,
    /// A plainer model of the same thing to collide with, named as `uri` is. The
    /// asset's own is what is collided with when there is none.
    pub collision: Option<String>,
    /// How it meets what is round it, one for each place it does. An asset with none
    /// stands where its placement says, whatever is or is not under it.
    #[cfg_attr(
        feature = "serde",
        serde(alias = "attachment", default, deserialize_with = "one_or_many")
    )]
    pub attachments: Vec<Attachment>,
    #[cfg_attr(feature = "serde", serde(default))]
    pub provenance: Provenance,
    /// Files of the same model with less to it, for whoever sees it from far away, each as
    /// `uri` is and in the same frame: those that somebody has made.
    #[cfg_attr(feature = "serde", serde(default))]
    pub levels: BTreeMap<Level, String>,
    /// Which of `elements` the parts of the model are, for a model of several: by
    /// `material:` or `node:` and its name in the file. What is under a node is the
    /// node's, and a surface in such a material is the material's before that.
    #[cfg_attr(feature = "serde", serde(default))]
    pub parts: BTreeMap<String, IrRef>,
}

/// How much there is of a thing to be seen from far away, the most first; all there is of
/// it is none of these.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "lowercase"))]
pub enum Level {
    Middle,
    Low,
    /// Hardly more than how large it is and what colour.
    Proxy,
}

impl Level {
    pub const ALL: [Level; 3] = [Level::Middle, Level::Low, Level::Proxy];

    pub fn as_str(self) -> &'static str {
        match self {
            Level::Middle => "middle",
            Level::Low => "low",
            Level::Proxy => "proxy",
        }
    }

    pub fn parse(text: &str) -> Option<Level> {
        Level::ALL.into_iter().find(|level| level.as_str() == text)
    }
}

/// Where a model came from, in the words of whoever put it here. How sure anybody is of
/// it is its [`Evidence`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Provenance {
    /// Which version of the model it is.
    pub version: Option<String>,
    /// How it was made: `photogrammetry`, `modelled by hand`, a program's name.
    pub method: Option<String>,
    /// What it was made from or taken from: a survey, a catalogue, a licence.
    pub source: Option<String>,
    /// What it was seen in: frames of a log, by whatever they are called there.
    pub observations: Vec<String>,
}

/// An asset had one attachment or none before it had a list, and is read from what was
/// written then.
#[cfg(feature = "serde")]
fn one_or_many<'de, D: serde::Deserializer<'de>>(from: D) -> Result<Vec<Attachment>, D::Error> {
    #[derive(serde::Deserialize)]
    #[serde(untagged)]
    enum Held {
        Many(Vec<Attachment>),
        One(Option<Box<Attachment>>),
    }
    Ok(match serde::Deserialize::deserialize(from)? {
        Held::Many(many) => many,
        Held::One(one) => one.map(|held| *held).into_iter().collect(),
    })
}

/// What is done where an asset meets the ground.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum JoinMode {
    /// The asset is moved up or down until its anchor is on the ground: a tree.
    Snap,
    /// The asset stays and its foot is carried on down to the ground: a sign whose
    /// plate was seen where it is and whose post was not seen to the end.
    Extend,
    /// The asset stays and stands on a block that reaches the ground: a building, a
    /// pier.
    Foundation,
    /// The asset stays and the ground is brought to it by an apron round its foot.
    Blend,
    /// The asset is bent to the ground, every vertex by as much as the ground under
    /// it is above or below the ground at the anchor: something painted, a mat.
    Drape,
    /// What of the asset is under the surface is cut off along it: a post that was
    /// modelled longer than there is room for.
    Trim,
    /// Every open edge of the asset within `width` metres of the surface is carried on
    /// to it, by the shortest way: a wall whose foot was not seen.
    Fill,
    /// Every open edge of the asset within `width` metres of an open edge of the target
    /// is joined to that: one length of a wall and the next.
    Stitch,
    /// The asset's outline at the anchor and the outline at the anchor it is joined to
    /// are the two ends of a solid made between them: a rail that goes on.
    Transition,
    /// Nothing is done. It gives the place a name for other assets to be joined to.
    Mark,
}

impl JoinMode {
    pub const ALL: [JoinMode; 10] = [
        JoinMode::Snap,
        JoinMode::Extend,
        JoinMode::Foundation,
        JoinMode::Blend,
        JoinMode::Drape,
        JoinMode::Trim,
        JoinMode::Fill,
        JoinMode::Stitch,
        JoinMode::Transition,
        JoinMode::Mark,
    ];

    pub fn as_str(self) -> &'static str {
        match self {
            JoinMode::Snap => "snap_to_surface",
            JoinMode::Extend => "extend_to_surface",
            JoinMode::Foundation => "foundation",
            JoinMode::Blend => "blend_surface",
            JoinMode::Drape => "project_to_surface",
            JoinMode::Trim => "trim_to_surface",
            JoinMode::Fill => "fill_gap",
            JoinMode::Stitch => "stitch_boundary",
            JoinMode::Transition => "transition",
            JoinMode::Mark => "mark",
        }
    }

    pub fn parse(value: &str) -> Option<JoinMode> {
        JoinMode::ALL
            .into_iter()
            .find(|mode| mode.as_str() == value)
    }
}

/// What an asset is joined to: a kind of generated surface, or one thing by its ID.
///
/// Where several surfaces of the kind are over the same spot, the nearest in height to
/// the anchor is meant: a bridge's deck or the road under it. An ID says which outright.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum JoinTarget {
    /// Whichever is there: the land, a pavement, a carriageway.
    Ground,
    /// The land alone.
    Terrain,
    /// Carriageways, pavements, kerbs and gutters.
    Road,
    /// Pavements alone.
    Sidewalk,
    /// Kerbs alone.
    Curb,
    Building,
    /// Bridges, tunnels, retaining walls and barriers.
    Structure,
    /// Whatever is generated, but for paint.
    Any,
    /// An element of the IR (`road/…`, `building/…`), a mesh of the scene by its ID,
    /// another asset (`asset/…`), or a named attachment of one (`asset/…#name`).
    Id(String),
}

impl JoinTarget {
    /// The kinds of surface: every target but the ones that are an ID.
    pub const KINDS: [JoinTarget; 8] = [
        JoinTarget::Ground,
        JoinTarget::Terrain,
        JoinTarget::Road,
        JoinTarget::Sidewalk,
        JoinTarget::Curb,
        JoinTarget::Building,
        JoinTarget::Structure,
        JoinTarget::Any,
    ];

    pub fn as_str(&self) -> &str {
        match self {
            JoinTarget::Ground => "ground",
            JoinTarget::Terrain => "terrain",
            JoinTarget::Road => "road",
            JoinTarget::Sidewalk => "sidewalk",
            JoinTarget::Curb => "curb",
            JoinTarget::Building => "building",
            JoinTarget::Structure => "structure",
            JoinTarget::Any => "any",
            JoinTarget::Id(id) => id,
        }
    }

    /// A kind by its name, or an ID, which has a `/` in it.
    pub fn parse(value: &str) -> Option<JoinTarget> {
        let kind = JoinTarget::KINDS
            .into_iter()
            .find(|target| target.as_str() == value);
        // The land's own mesh is an ID with no `/`, and is a kind all the same.
        kind.or_else(|| value.contains('/').then(|| JoinTarget::Id(value.into())))
    }

    /// The other asset it is, and the name of the attachment of it, when it is one.
    pub fn asset(&self) -> Option<(&str, Option<&str>)> {
        let JoinTarget::Id(id) = self else {
            return None;
        };
        id.starts_with("asset/").then(|| match id.rsplit_once('#') {
            Some((asset, name)) => (asset, Some(name)),
            None => (id.as_str(), None),
        })
    }

    /// Whether a surface of `class` is one of these. Every class is for an ID, which
    /// something else has to be held against.
    pub fn takes(&self, class: SemanticClass) -> bool {
        use SemanticClass::*;
        let road = matches!(class, Road | Sidewalk | Curb | Gutter);
        match self {
            JoinTarget::Ground => road || class == Terrain,
            JoinTarget::Terrain => class == Terrain,
            JoinTarget::Road => road,
            JoinTarget::Sidewalk => class == Sidewalk,
            JoinTarget::Curb => class == Curb,
            JoinTarget::Building => class == Building,
            JoinTarget::Structure => matches!(class, Structure | Wall | Fence | GuardRail),
            JoinTarget::Any | JoinTarget::Id(_) => class != RoadMarking,
        }
    }
}

/// How an asset is joined to what is round it, at one place: what `roadgen-carla`'s
/// `integration` does.
///
/// None of it moves a road or the land, or anything else the IR states. What is made
/// is a mesh of the join's own, and with `cut` a hole in the drawn ground under it.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Attachment {
    /// What the place is called, for another asset to be joined to and for whoever
    /// reads how the join came out.
    #[cfg_attr(feature = "serde", serde(default))]
    pub name: Option<String>,
    pub mode: JoinMode,
    pub target: JoinTarget,
    /// Which way what it is joined to is, along the asset's own axes. `None` is
    /// straight down on the map, whichever way the asset is turned. "Ground", "up" and
    /// "under" are then said of that direction: a sign on a wall lies on its side on
    /// it.
    #[cfg_attr(feature = "serde", serde(default))]
    pub toward: Option<[f64; 3]>,
    /// The point of the asset, in its own frame, that belongs on the ground. `None`
    /// is the middle of its foot.
    pub anchor: Option<Point3>,
    /// The outline of what touches the ground, in the asset's own plan. Empty is the
    /// hull of the asset's lowest part. With `toward`, in the plane across it: the
    /// first axis level and the second as near up as it can be.
    pub outline: Vec<[f64; 2]>,
    /// How far past the outline a foundation reaches or an apron runs, and how far an
    /// open edge is carried to fill a gap or to be stitched, metres.
    pub width: f64,
    /// How far into the ground an extended foot or a foundation goes, metres.
    pub depth: f64,
    /// A gap no larger than this is left as it is, metres.
    pub tolerance: f64,
    /// Takes the ground away where the join covers it, so that the two are not both
    /// drawn. An apron always does.
    pub cut: bool,
    /// What the join is made of, linear RGB. `None` is the asset's own colour at its
    /// foot for an extended one, concrete for a foundation, the ground's for an apron.
    pub color: Option<[f64; 3]>,
}

impl Attachment {
    pub fn new(mode: JoinMode) -> Attachment {
        Attachment {
            name: None,
            mode,
            target: JoinTarget::Ground,
            toward: None,
            anchor: None,
            outline: Vec::new(),
            width: match mode {
                JoinMode::Blend | JoinMode::Fill | JoinMode::Stitch => 1.0,
                JoinMode::Foundation => 0.1,
                _ => 0.0,
            },
            depth: match mode {
                JoinMode::Extend | JoinMode::Foundation => 0.3,
                _ => 0.0,
            },
            tolerance: 0.0,
            cut: mode == JoinMode::Blend,
            color: None,
        }
    }

    fn problem(&self) -> Option<String> {
        let lengths = [self.width, self.depth, self.tolerance];
        if lengths.iter().any(|m| !(m.is_finite() && *m >= 0.0)) {
            return Some("its attachment has a length that is not one".into());
        }
        if self.anchor.is_some_and(|at| !at.is_finite())
            || self.outline.iter().flatten().any(|m| !m.is_finite())
        {
            return Some("its attachment has a point that is nowhere".into());
        }
        if matches!(self.outline.len(), 1 | 2) {
            return Some("its attachment's outline has fewer than three corners".into());
        }
        if self.mode == JoinMode::Blend && self.width <= 0.0 {
            return Some("it is blended into the ground over no width".into());
        }
        if let Some(toward) = self.toward {
            let long = toward.iter().map(|m| m * m).sum::<f64>();
            if !long.is_finite() || long < 1e-12 {
                return Some("its attachment is toward no direction".into());
            }
            if self.cut {
                return Some("its attachment is not to the ground, which alone is cut".into());
            }
        }
        if self
            .name
            .as_deref()
            .is_some_and(|name| name.is_empty() || name.contains('#'))
        {
            return Some("its attachment's name is empty or has a # in it".into());
        }
        let to_a_name = matches!(self.target.asset(), Some((_, Some(_))));
        match self.mode {
            JoinMode::Transition if !to_a_name => {
                Some("a transition is to a named attachment, `asset/…#name`".into())
            }
            JoinMode::Snap | JoinMode::Transition | JoinMode::Mark => None,
            mode if to_a_name => Some(format!(
                "it is joined by {} to a named place, which is a point and no surface",
                mode.as_str()
            )),
            _ => None,
        }
    }
}

/// The parts of an element that may be replaced one at a time, by the names the
/// generator gives them. Empty for one that is replaced whole or not at all.
pub fn components_of(kind: &MapObjectKind) -> &'static [&'static str] {
    match kind {
        MapObjectKind::TrafficLight { .. } => &["pole", "arm", "head", "lamps"],
        MapObjectKind::TrafficSign { .. } => &["pole", "plate"],
        _ => &[],
    }
}

/// How one boundary of one lane is painted, where that is not how the map's other
/// lines are.
///
/// The boundary stays where it is: it is what the exports call the lane's edge. This
/// is about the paint, which a road crew laid beside the edge, wider or narrower and
/// with a dash of its own.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
    /// Where along the line a dash begins, metres from its start; `None` for dashes
    /// centred on the line.
    pub phase: Option<f64>,
}

/// One thing said of a map beside what is on it, each in place of what was said of the
/// same before. A builder, a map and a validated map all take one.
#[derive(Debug, Clone, PartialEq)]
pub enum Note {
    Asset(Box<Asset>),
    /// The asset is off the map, and the evidence for it with it.
    NoAsset(AssetId),
    Evidence(Evidence),
    MarkingStyle(MarkingStyle),
}

impl Note {
    pub(crate) fn put(
        self,
        assets: &mut Arena<AssetId, Asset>,
        evidence: &mut Vec<Evidence>,
        styles: &mut Vec<MarkingStyle>,
    ) {
        match self {
            Note::Asset(asset) => assets.set(asset.id.clone(), *asset),
            Note::NoAsset(id) => {
                assets.retain(|asset| asset.id != id);
                evidence.retain(|held| held.element != IrRef::Asset(id.clone()));
            }
            Note::Evidence(said) => {
                evidence.retain(|held| held.element != said.element);
                evidence.push(said);
            }
            Note::MarkingStyle(style) => {
                styles.retain(|held| (&held.lane, held.side) != (&style.lane, style.side));
                styles.push(style);
            }
        }
    }
}

impl Map {
    /// Takes a note of an asset, of evidence or of a line's paint.
    pub fn note(&mut self, note: Note) {
        note.put(
            &mut self.assets,
            &mut self.evidence,
            &mut self.marking_styles,
        );
    }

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
                AssetMode::Replace if asset.component.is_none() => return Generation::Explicit,
                AssetMode::Replace | AssetMode::Add => generation = Generation::Hybrid,
            }
        }
        generation
    }

    /// Every element an asset is drawn in place of the whole of, by its printed
    /// identifier.
    pub fn replaced(&self) -> HashSet<&str> {
        self.assets
            .iter()
            .filter(|asset| asset.mode == AssetMode::Replace && asset.component.is_none())
            .flat_map(|asset| &asset.elements)
            .filter_map(IrRef::as_str)
            .collect()
    }

    /// Every part of an element an asset is drawn in place of: the element's printed
    /// identifier, and the part.
    pub fn replaced_parts(&self) -> HashSet<(&str, &str)> {
        self.assets
            .iter()
            .filter(|asset| asset.mode == AssetMode::Replace)
            .filter_map(|asset| Some((asset, asset.component.as_deref()?)))
            .flat_map(|(asset, part)| {
                let elements = asset.elements.iter().filter_map(IrRef::as_str);
                elements.map(move |element| (element, part))
            })
            .collect()
    }

    /// How the boundary on `side` of `lane` is painted, if it was said.
    pub fn marking_style(&self, lane: &LaneId, side: LateralSide) -> Option<&MarkingStyle> {
        self.marking_styles
            .iter()
            .find(|style| style.lane == *lane && style.side == side)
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

impl Asset {
    /// Whether it stands where it was put, whatever names its places have.
    pub fn is_joined_to_nothing(&self) -> bool {
        self.attachments
            .iter()
            .all(|held| held.mode == JoinMode::Mark)
    }
}

/// Which assets are joined to which.
#[derive(Debug, Clone)]
pub struct Rests<'a> {
    map: &'a Map,
    /// The asset drawn in place of each element that one is drawn in place of.
    instead: HashMap<&'a str, &'a AssetId>,
}

impl<'a> Rests<'a> {
    pub fn new(map: &'a Map) -> Rests<'a> {
        let mut instead = HashMap::new();
        for asset in map.assets.iter() {
            if asset.mode == AssetMode::Replace && asset.component.is_none() {
                for element in asset.elements.iter().filter_map(IrRef::as_str) {
                    instead.entry(element).or_insert(&asset.id);
                }
            }
        }
        Rests { map, instead }
    }

    /// The asset a target is: the one it names, there or not, or the one that is drawn in
    /// place of the element it names; and the attachment of it that is meant, if one is.
    pub fn meant<'t>(&self, target: &'t JoinTarget) -> Option<(AssetId, Option<&'t str>)> {
        if let Some((id, name)) = target.asset() {
            return Some((AssetId::from_raw(id), name));
        }
        let JoinTarget::Id(id) = target else {
            return None;
        };
        let instead = self.instead.get(id.as_str())?;
        Some(((*instead).clone(), None))
    }

    /// The assets that have to stand before one does, because it is joined to them.
    pub fn on(&self, asset: &Asset) -> Vec<AssetId> {
        let targets = asset.attachments.iter().map(|held| &held.target);
        targets
            .filter_map(|target| Some(self.meant(target)?.0))
            .collect()
    }

    /// Whether following what an asset is joined to comes back to it.
    fn round(&self, asset: &Asset) -> bool {
        let mut seen: Vec<AssetId> = Vec::new();
        let mut next = self.on(asset);
        while let Some(id) = next.pop() {
            if id == asset.id {
                return true;
            }
            if !seen.contains(&id) {
                next.extend(self.map.assets.get(&id).iter().flat_map(|on| self.on(on)));
                seen.push(id);
            }
        }
        false
    }
}

/// Everything wrong with the map's assets, evidence and marking styles, each as the
/// element it is wrong of and what is wrong with it.
pub(crate) fn problems(map: &Map) -> Vec<(String, String)> {
    let mut problems = Vec::new();
    let mut wrong = |of: String, detail: String| problems.push((of, detail));
    let rests = Rests::new(map);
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
        for problem in asset.attachments.iter().filter_map(Attachment::problem) {
            wrong(id.clone(), problem);
        }
        let mut names: Vec<&str> = asset
            .attachments
            .iter()
            .filter_map(|held| held.name.as_deref())
            .collect();
        names.sort_unstable();
        if let Some(twice) = names.windows(2).find(|pair| pair[0] == pair[1]) {
            wrong(
                id.clone(),
                format!("two of its attachments are {:?}", twice[0]),
            );
        }
        let bent = |held: &&Attachment| held.mode == JoinMode::Drape;
        let done = asset
            .attachments
            .iter()
            .filter(|held| held.mode != JoinMode::Mark);
        if done.clone().count() > 1 && done.clone().any(|held| bent(&held)) {
            wrong(
                id.clone(),
                "it is bent to a surface, whole, and joined some other way as well".into(),
            );
        }
        if rests.round(asset) {
            wrong(
                id.clone(),
                "it is joined to an asset that is joined to it, by way of others or not".into(),
            );
        }
        if let Some(part) = &asset.component {
            for element in &asset.elements {
                let object = match element {
                    IrRef::Object(id) => map.objects.get(id),
                    _ => None,
                };
                let parts = object.map_or(&[][..], |object| components_of(&object.kind));
                if !parts.contains(&part.as_str()) {
                    wrong(
                        id.clone(),
                        format!("it is the {part} of {element}, whose parts are {parts:?}"),
                    );
                }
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
            || style.phase.is_some_and(|phase| !phase.is_finite())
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
            component: None,
            collision: None,
            attachments: Vec::new(),
            provenance: Provenance::default(),
            levels: BTreeMap::new(),
            parts: BTreeMap::new(),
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
        builder.note(Note::Asset(Box::new(asset(
            "arrow",
            AssetMode::Add,
            vec![element.clone()],
        ))));
        assert_eq!(drawn(&builder), Generation::Hybrid);
        builder.note(Note::Asset(Box::new(asset(
            "plate",
            AssetMode::Replace,
            vec![element.clone()],
        ))));
        assert_eq!(drawn(&builder), Generation::Explicit);
        assert!(issues(builder).is_empty());
    }

    #[test]
    fn a_road_is_never_replaced() {
        let (mut builder, _) = map();
        let road = IrRef::Road(RoadId::new("a"));
        builder.note(Note::Asset(Box::new(asset(
            "x",
            AssetMode::Replace,
            vec![road.clone()],
        ))));
        assert!(issues(builder.clone())[0].contains("always generated"));
        builder.note(Note::Asset(Box::new(asset(
            "x",
            AssetMode::Add,
            vec![road],
        ))));
        assert!(issues(builder).is_empty());
    }

    #[test]
    fn an_asset_of_nothing_can_only_be_added() {
        let (mut builder, _) = map();
        builder.note(Note::Asset(Box::new(asset("tree", AssetMode::Add, vec![]))));
        assert!(issues(builder.clone()).is_empty());
        builder.note(Note::Asset(Box::new(asset(
            "tree",
            AssetMode::Replace,
            vec![],
        ))));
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
        builder.note(Note::Asset(Box::new(bad)));
        let found = issues(builder).join("\n");
        assert!(
            found.contains("not of one") && found.contains("not on the map"),
            "{found}"
        );
    }
}
