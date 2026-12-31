//! PyO3 bindings for `roadgen`.
//!
//! This crate is a front end and nothing else. It holds no geometry, no topology and
//! no second copy of the IR: a `roadgen.Map` is a handle on a Rust
//! [`MapBuilder`](roadgen_core::MapBuilder), and everything Python asks it to do
//! happens in Rust. The Python objects that look like data — `Road`, `Junction`,
//! `LaneRef` — carry identifiers, not state.

use std::fmt::Display;
use std::path::PathBuf;
use std::sync::Arc;

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use roadgen_core::approach::Approaches;
use roadgen_core::builder::{LaneRef, LaneSpec, MapBuilder, RoadSpec};
use roadgen_core::geometry::{
    Alignment, Curve3, LaneHeight, Point3, Poly3Profile, SamplingConfig, Taper, WidthProfile,
};
use roadgen_core::id::{
    BuildingId, BuildingPartId, JunctionId, LandCoverId, LaneId, ObjectId, RoadId, SiteId,
    TinSurfaceId,
};
use roadgen_core::map::{MapMetadata, Projection, TrafficHandedness};
use roadgen_core::scene::SceneSettings;
use roadgen_core::semantics::{
    BoundaryMarking, LaneType, MapObjectKind, MarkingColor, ObjectGeometry, RoadMarking, RoadType,
};
use roadgen_core::topology::{Direction, LaneEnd, LateralSide, RoadEnd};
use roadgen_core::units::{GeoOrigin, PositiveWidth, SpeedLimit};
use roadgen_core::validation::{UnvalidatedMap, ValidatedMap, ValidationConfig};

use roadgen_buildings::Rules as BuildingRules;
use roadgen_carla::environment::{self, HeapSpec, PadSpec, PitSpec, RampSpec};

mod assets;
mod construction;
mod edit;
mod frames;
mod highway;
mod looks;
mod scene;
#[cfg(not(target_os = "emscripten"))]
mod textures;
mod trace;

fn value_error<E: std::fmt::Display>(error: E) -> PyErr {
    PyValueError::new_err(error.to_string())
}

fn runtime_error<E: std::fmt::Display>(error: E) -> PyErr {
    PyRuntimeError::new_err(error.to_string())
}

fn parse_direction(value: &str) -> PyResult<Direction> {
    match value.to_ascii_lowercase().as_str() {
        "forward" => Ok(Direction::Forward),
        "backward" => Ok(Direction::Backward),
        other => Err(PyValueError::new_err(format!(
            "direction must be 'forward' or 'backward', got {other:?}"
        ))),
    }
}

fn parse_lane_type(value: &str) -> PyResult<LaneType> {
    LaneType::parse(value)
        .ok_or_else(|| PyValueError::new_err(format!("unknown lane type {value:?}")))
}

fn parse_side(value: &str) -> PyResult<LateralSide> {
    match value.to_ascii_lowercase().as_str() {
        "left" => Ok(LateralSide::Left),
        "right" => Ok(LateralSide::Right),
        other => Err(PyValueError::new_err(format!(
            "side must be 'left' or 'right', got {other:?}"
        ))),
    }
}

fn parse_end(value: &str) -> PyResult<LaneEnd> {
    match value.to_ascii_lowercase().as_str() {
        "start" => Ok(LaneEnd::Start),
        "end" => Ok(LaneEnd::End),
        other => Err(PyValueError::new_err(format!(
            "end must be 'start' or 'end', got {other:?}"
        ))),
    }
}

fn parse_road_end(value: &str) -> PyResult<RoadEnd> {
    match value.to_ascii_lowercase().as_str() {
        "start" => Ok(RoadEnd::Start),
        "end" => Ok(RoadEnd::End),
        other => Err(PyValueError::new_err(format!(
            "a road end must be 'start' or 'end', got {other:?}"
        ))),
    }
}

fn parse_marking(value: &str, color: &str) -> PyResult<BoundaryMarking> {
    let marking = RoadMarking::parse(value)
        .ok_or_else(|| PyValueError::new_err(format!("unknown road marking {value:?}")))?;
    let color = match color.to_ascii_lowercase().as_str() {
        "white" => MarkingColor::White,
        "yellow" => MarkingColor::Yellow,
        other => {
            return Err(PyValueError::new_err(format!(
                "marking colour must be 'white' or 'yellow', got {other:?}"
            )))
        }
    };
    Ok(BoundaryMarking::new(marking, color))
}

/// A lane's width from `(station, metres)` pairs.
fn width_profile_of(knots: Vec<(f64, f64)>, taper: &str) -> PyResult<WidthProfile> {
    let knots = knots
        .into_iter()
        .map(|(station, metres)| Ok((station, PositiveWidth::new(metres).map_err(value_error)?)))
        .collect::<PyResult<Vec<_>>>()?;
    WidthProfile::new(knots, parse_taper(taper)?).map_err(value_error)
}

fn parse_taper(value: &str) -> PyResult<Taper> {
    match value.to_ascii_lowercase().as_str() {
        "linear" => Ok(Taper::Linear),
        "smooth" | "ease" => Ok(Taper::Smooth),
        other => Err(PyValueError::new_err(format!(
            "taper must be 'linear' or 'smooth', got {other:?}"
        ))),
    }
}

fn point(value: (f64, f64, f64)) -> Point3 {
    Point3::new(value.0, value.1, value.2)
}

/// A surface feature as Python sees it: `(id, road, kind, station, length, offset,
/// width)`.
type SurfaceFeatureRow = (String, String, String, f64, f64, f64, f64);

/// One lane of a road's cross-section.
// `from_py_object` because a list of these is passed into `add_road`.
#[pyclass(name = "Lane", module = "roadgen", from_py_object)]
#[derive(Clone)]
pub struct PyLane {
    spec: LaneSpec,
}

#[pymethods]
impl PyLane {
    /// `width` is in metres and must be greater than zero; `direction` is relative
    /// to the road's reference line.
    #[new]
    #[pyo3(signature = (
        width,
        direction = "forward",
        type_ = "driving",
        speed_limit_kph = None,
        side = None,
        left_marking = "solid",
        right_marking = "solid",
        marking_color = "white",
        width_profile = None,
        taper = "linear",
        height = None,
        height_profile = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        width: f64,
        direction: &str,
        type_: &str,
        speed_limit_kph: Option<f64>,
        side: Option<&str>,
        left_marking: &str,
        right_marking: &str,
        marking_color: &str,
        width_profile: Option<Vec<(f64, f64)>>,
        taper: &str,
        height: Option<(f64, f64)>,
        height_profile: Option<Vec<(f64, f64, f64)>>,
    ) -> PyResult<Self> {
        // `width_profile` is `(station, metres)` pairs measured along the road, for a
        // lane that narrows or widens; `width` alone is the same width throughout.
        let profile = match width_profile {
            None => WidthProfile::constant(PositiveWidth::new(width).map_err(value_error)?),
            Some(knots) => width_profile_of(knots, taper)?,
        };
        let mut spec = LaneSpec::new(profile, parse_direction(direction)?)
            .with_type(parse_lane_type(type_)?)
            .with_markings(
                parse_marking(left_marking, marking_color)?,
                parse_marking(right_marking, marking_color)?,
            );
        if let Some(limit) = speed_limit_kph {
            spec = spec.with_speed_limit(SpeedLimit::from_kph(limit).map_err(value_error)?);
        }
        if let Some(side) = side {
            spec = spec.with_side(parse_side(side)?);
        }
        // `height` is `(inner, outer)` metres off the road surface, the same all
        // along; `height_profile` is `(station, inner, outer)` knots for a lane
        // whose lift changes. Inner is the edge nearer the reference line.
        match (height, height_profile) {
            (Some(_), Some(_)) => {
                return Err(PyValueError::new_err(
                    "give height or height_profile, not both",
                ))
            }
            (Some((inner, outer)), None) => {
                spec = spec.with_height(LaneHeight::constant(inner, outer).map_err(value_error)?);
            }
            (None, Some(knots)) => {
                spec = spec.with_height(LaneHeight::new(knots).map_err(value_error)?);
            }
            (None, None) => {}
        }
        Ok(PyLane { spec })
    }

    /// The lane's width where it starts. A tapering lane is narrower or wider
    /// elsewhere; `width_profile` gives the whole of it.
    #[getter]
    fn width(&self) -> f64 {
        self.spec
            .width
            .evaluate(self.spec.width.knots()[0].0)
            .metres()
    }

    /// How far the lane's edges stand off the road surface, as `(station, inner,
    /// outer)` knots; empty for a lane on the surface.
    #[getter]
    fn height_profile(&self) -> Vec<(f64, f64, f64)> {
        self.spec.height.knots().to_vec()
    }

    /// The lane's width as `(station, metres)` pairs.
    #[getter]
    fn width_profile(&self) -> Vec<(f64, f64)> {
        self.spec
            .width
            .knots()
            .iter()
            .map(|(station, width)| (*station, width.metres()))
            .collect()
    }

    #[getter]
    fn direction(&self) -> &'static str {
        self.spec.direction.as_str()
    }

    #[getter]
    fn type_(&self) -> &'static str {
        self.spec.lane_type.as_str()
    }

    fn __repr__(&self) -> String {
        format!(
            "Lane(width={}, direction={:?}, type_={:?})",
            self.width(),
            self.spec.direction.as_str(),
            self.spec.lane_type.as_str()
        )
    }
}

/// A handle on a road that has been added to a map.
#[pyclass(name = "Road", module = "roadgen", skip_from_py_object)]
#[derive(Clone)]
pub struct PyRoad {
    id: RoadId,
    lanes: usize,
}

#[pymethods]
impl PyRoad {
    #[getter]
    fn id(&self) -> String {
        self.id.to_string()
    }

    #[getter]
    fn lane_count(&self) -> usize {
        self.lanes
    }

    /// The lane at `index` in this road's cross-section.
    fn lane(&self, index: usize) -> PyResult<PyLaneRef> {
        if index >= self.lanes {
            return Err(PyValueError::new_err(format!(
                "road {} has {} lane(s); there is no lane at index {index}",
                self.id, self.lanes
            )));
        }
        Ok(PyLaneRef {
            reference: LaneRef::new(self.id.clone(), index),
        })
    }

    /// Every lane of this road, section by section.
    fn lanes(&self) -> Vec<PyLaneRef> {
        (0..self.lanes)
            .map(|index| PyLaneRef {
                reference: LaneRef::new(self.id.clone(), index),
            })
            .collect()
    }

    fn __repr__(&self) -> String {
        format!("Road({:?}, lanes={})", self.id.to_string(), self.lanes)
    }
}

/// A handle on a junction.
#[pyclass(name = "Junction", module = "roadgen", skip_from_py_object)]
#[derive(Clone)]
pub struct PyJunction {
    id: JunctionId,
}

#[pymethods]
impl PyJunction {
    #[getter]
    fn id(&self) -> String {
        self.id.to_string()
    }

    fn __repr__(&self) -> String {
        format!("Junction({:?})", self.id.to_string())
    }
}

/// A reference to one lane of one road.
// `from_py_object` because lists of these are passed into the rule methods.
#[pyclass(name = "LaneRef", module = "roadgen", from_py_object)]
#[derive(Clone)]
pub struct PyLaneRef {
    reference: LaneRef,
}

#[pymethods]
impl PyLaneRef {
    #[getter]
    fn road(&self) -> String {
        self.reference.road.to_string()
    }

    #[getter]
    fn index(&self) -> usize {
        self.reference.index
    }

    #[getter]
    fn id(&self) -> String {
        LaneId::of_road(&self.reference.road, self.reference.index).to_string()
    }

    fn __repr__(&self) -> String {
        format!("LaneRef({:?})", self.id())
    }
}

/// Refuses a name that leaves nothing to name a part's features after.
fn part_name(name: &str) -> PyResult<()> {
    if environment::slug(name).is_empty() {
        return Err(PyValueError::new_err(format!(
            "{name:?} has nothing to name a part's features after: use letters or digits"
        )));
    }
    Ok(())
}

/// The identifier a pit's, heap's or pad's land cover is given.
fn land_cover_of(name: &str) -> String {
    debug_assert!(!environment::slug(name).is_empty());
    roadgen_core::id::LandCoverId::new(format!("{}/{}", environment::LAND, environment::slug(name)))
        .to_string()
}

/// An open pit on the map, for drawing the roads into it.
#[pyclass(name = "Pit", module = "roadgen", skip_from_py_object)]
#[derive(Clone)]
pub struct PyPit {
    spec: PitSpec,
}

#[pymethods]
impl PyPit {
    #[getter]
    fn name(&self) -> String {
        self.spec.name.clone()
    }

    /// The land cover the pit is, once the map is built.
    #[getter]
    fn land_cover(&self) -> String {
        land_cover_of(&self.spec.name)
    }

    #[getter]
    fn rim_height(&self) -> f64 {
        self.spec.rim_height()
    }

    #[getter]
    fn floor_height(&self) -> f64 {
        self.spec.floor_height()
    }

    /// The usual ramp into the pit, as the points of a road: an approach curving
    /// in over `approach` metres from clear of the rim, then a spiral down the wall
    /// at `grade` to the floor, winding `clockwise` or not, from `start` degrees
    /// round the pit. Pass them to `add_road(points=...)` with lanes `width` wide
    /// in all. A grade too gentle to reach the floor in four turns is refused.
    #[pyo3(signature = (start = -90.0, grade = 0.1, clockwise = true, width = 21.0, approach = 80.0))]
    fn ramp(
        &self,
        start: f64,
        grade: f64,
        clockwise: bool,
        width: f64,
        approach: f64,
    ) -> PyResult<Vec<(f64, f64, f64)>> {
        let spec = RampSpec {
            start,
            grade,
            clockwise,
            width,
            approach,
        };
        Ok(self
            .spec
            .ramp(&spec)
            .map_err(PyValueError::new_err)?
            .into_iter()
            .map(|p| (p.x, p.y, p.z))
            .collect())
    }

    /// The rim's crest, a vertex about every `spacing` metres.
    #[pyo3(signature = (spacing = 5.0))]
    fn rim(&self, spacing: f64) -> PyResult<Vec<(f64, f64, f64)>> {
        if !(spacing.is_finite() && spacing > 0.0) {
            return Err(PyValueError::new_err("spacing must be positive"));
        }
        Ok(self
            .spec
            .rim(spacing)
            .into_iter()
            .map(|p| (p.x, p.y, p.z))
            .collect())
    }

    fn __repr__(&self) -> String {
        format!("Pit({:?})", self.spec.name)
    }
}

/// A road alignment built one piece at a time.
///
/// Each call appends a piece starting where the last one ended, pointing and curving
/// the way it was, so the chain is continuous and smooth without the caller
/// restating any of it:
///
/// ```python
/// al = roadgen.Alignment(start=(0.0, 0.0, 0.0), heading=0.0)
/// al.line(80.0, rise=1.0)
/// al.spiral(60.0, curvature_end=1 / 120, rise=1.0)
/// al.arc(140.0, curvature=1 / 120, rise=2.0)
/// al.spiral(60.0, curvature_end=0.0, rise=1.0)
/// m.add_road(lanes=[...], alignment=al)
/// ```
#[pyclass(name = "Alignment", module = "roadgen", skip_from_py_object)]
pub struct PyAlignment {
    inner: Alignment,
}

#[pymethods]
impl PyAlignment {
    /// Starts at `start`, pointing `heading` radians counter-clockwise from +x.
    #[new]
    #[pyo3(signature = (start, heading = 0.0))]
    fn new(start: (f64, f64, f64), heading: f64) -> Self {
        PyAlignment {
            inner: Alignment::new(point(start), heading),
        }
    }

    /// Appends `length` metres of straight, climbing `rise` metres.
    #[pyo3(signature = (length, rise = 0.0))]
    fn line(&mut self, length: f64, rise: f64) -> PyResult<()> {
        self.step(|alignment| alignment.line(length, rise))
    }

    /// Appends `length` metres of bend at `curvature` per metre, positive turning
    /// left, climbing `rise` metres.
    #[pyo3(signature = (length, curvature, rise = 0.0))]
    fn arc(&mut self, length: f64, curvature: f64, rise: f64) -> PyResult<()> {
        self.step(|alignment| alignment.arc(length, curvature, rise))
    }

    /// Appends `length` metres of transition, curving from wherever the alignment
    /// currently curves to `curvature_end`, and climbing `rise` metres.
    #[pyo3(signature = (length, curvature_end, rise = 0.0))]
    fn spiral(&mut self, length: f64, curvature_end: f64, rise: f64) -> PyResult<()> {
        self.step(|alignment| alignment.spiral(length, curvature_end, rise))
    }

    /// Where the alignment has reached.
    #[getter]
    fn point(&self) -> (f64, f64, f64) {
        let point = self.inner.point();
        (point.x, point.y, point.z)
    }

    /// The heading it is pointing in, radians.
    #[getter]
    fn heading(&self) -> f64 {
        self.inner.heading()
    }

    /// The curvature it is turning at, per metre.
    #[getter]
    fn curvature(&self) -> f64 {
        self.inner.curvature()
    }

    fn __repr__(&self) -> String {
        let point = self.inner.point();
        format!(
            "Alignment(at=({:.3}, {:.3}, {:.3}), heading={:.4}, curvature={:.6})",
            point.x,
            point.y,
            point.z,
            self.inner.heading(),
            self.inner.curvature()
        )
    }
}

impl PyAlignment {
    /// Applies one of the Rust builder's steps, which consume and return the
    /// alignment, to the one held here.
    fn step(
        &mut self,
        advance: impl FnOnce(Alignment) -> Result<Alignment, roadgen_core::GeometryError>,
    ) -> PyResult<()> {
        self.inner = advance(self.inner.clone()).map_err(value_error)?;
        Ok(())
    }

    /// The curve so far. Cloned, so the alignment can be extended afterwards and
    /// used for another road.
    fn curve(&self) -> PyResult<Curve3> {
        self.inner.clone().finish().map_err(value_error)
    }
}

/// A road network under construction.
///
/// The map builds itself the first time something asks for a result — exporting,
/// validating or inspecting — and rebuilds after any further change.
#[pyclass(name = "Map", module = "roadgen", skip_from_py_object)]
#[derive(Clone)]
pub struct PyMap {
    source: Source,
    /// The city model it was read from, if it was, without the roads and buildings that
    /// `source` has.
    city: Option<Arc<City>>,
    built: Option<Arc<ValidatedMap>>,
    /// The IR fingerprint of `built`, once a trace has needed it, and cleared with it.
    /// Every export records it in its trace, and it is a digest of the whole map, so
    /// a session that exports to several formats computes it once.
    fingerprint: Option<String>,
    /// The rules buildings are generated by, or `None` when they are switched off.
    /// Held rather than applied, because a lot is cut out of generated geometry and
    /// there is none until the map is built.
    buildings: Option<BuildingRules>,
    /// The land, when asked for, and its seed.
    land: Option<(environment::GroundSpec, u64)>,
    /// The pits, heaps, pads and site roads put on the map, generated with the
    /// buildings and the land once the roads are built, because the land is built
    /// round the roads' generated edges. `town`, `ground` and `seed` are left
    /// empty here and come from `buildings` and `land`.
    places: environment::Places,
    /// What generating the places onto the map last came to: where a rule could
    /// not be kept, or only just.
    notes: Vec<String>,
    /// How the map is drawn, which it has in it once it is built.
    drawing: SceneSettings,
    /// Where the files of the map's assets are kept.
    asset_root: PathBuf,
    /// The 3D scene generated from the map as it is, if it was asked for.
    scene: Option<Arc<scene::KeptScene>>,
    /// The assets' models, read.
    shelf: roadgen_carla::Shelf,
    /// What was generated last, of this map or the one it was made of.
    kept: Arc<roadgen_carla::Kept>,
    /// A number for what the scene is generated from as it is: no two states of any map
    /// have one, and one that is restored has the one it had.
    surface_revision: u64,
    /// The same for all there is of the map, its assets and what is said of them too.
    revision: u64,
}

/// Where a map comes from: the builder its roads are added to, or a file it was
/// read from — one or the other, so a map read from a file has nothing to add to.
#[derive(Clone)]
enum Source {
    Built(Arc<MapBuilder>),
    /// The map as read, and what the reading could not keep.
    Read {
        map: Arc<UnvalidatedMap>,
        notes: Vec<String>,
        /// What each element was read from.
        trace: Arc<roadgen_core::trace::Trace>,
    },
}

/// What a map that was read from a city model has besides what it was asked to be.
struct City {
    surroundings: roadgen_plateau::Surroundings,
    /// What the reading decided, and what each element was read from. A map that was
    /// taken up again has neither.
    notes: Vec<String>,
    trace: Option<roadgen_core::trace::Trace>,
}

impl PyMap {
    /// A map read from a file rather than built here: it exports, and cannot be
    /// added to.
    fn from_read(
        map: UnvalidatedMap,
        notes: Vec<String>,
        trace: roadgen_core::trace::Trace,
    ) -> Self {
        PyMap {
            drawing: map.as_map().scene.clone(),
            ..PyMap::of(Source::Read {
                map: Arc::new(map),
                notes,
                trace: Arc::new(trace),
            })
        }
    }

    fn of(source: Source) -> PyMap {
        PyMap {
            source,
            city: None,
            built: None,
            fingerprint: None,
            buildings: None,
            land: None,
            places: environment::Places::default(),
            notes: Vec::new(),
            drawing: SceneSettings::default(),
            asset_root: PathBuf::new(),
            scene: None,
            shelf: roadgen_carla::Shelf::default(),
            kept: Arc::default(),
            surface_revision: next_revision(),
            revision: next_revision(),
        }
    }
}

const AS_READ: &str = "this map was read from a file and cannot be added to: roadgen generates \
                       maps and reads them, it does not edit them";

/// Where the buildings go in a package, or nowhere.
pub(crate) fn placement(word: &str) -> PyResult<Option<roadgen_carla::BuildingPlacement>> {
    Ok(match word.to_ascii_lowercase().as_str() {
        "in_map" | "map" | "in-map" => Some(roadgen_carla::BuildingPlacement::InMap),
        "props" | "prop" => Some(roadgen_carla::BuildingPlacement::Props),
        "omitted" | "none" | "off" => None,
        other => {
            return Err(PyValueError::new_err(format!(
                "`{other}` is not a place to put buildings: `in_map` stands them in the level \
                 and lets CARLA tag them Terrain, `props` has them tagged Buildings and \
                 placed by the package's script, `omitted` leaves them out"
            )))
        }
    })
}

/// Refuses to write a map otherwise than it is drawn: what is written then would not be what
/// is in a scene of it.
fn otherwise(setter: &str, name: &str, asked: impl Display, held: impl Display) -> PyErr {
    PyValueError::new_err(format!(
        "the map is drawn with {name}={held} and this asks for {asked}: how it is drawn is the \
         map's own, the same for a scene and for every export. `{setter}({name}={asked})` \
         changes it for all of them"
    ))
}

pub(crate) fn drawn_otherwise(name: &str, asked: bool) -> PyErr {
    let word = |held| if held { "True" } else { "False" };
    otherwise("set_scene", name, word(asked), word(!asked))
}

/// A number no map in this process has had for its `revision`.
fn next_revision() -> u64 {
    static LAST: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    LAST.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

impl Source {
    fn metadata(&self) -> &MapMetadata {
        match self {
            Source::Built(builder) => builder.metadata(),
            Source::Read { map, .. } => &map.as_map().metadata,
        }
    }
}

/// What a package does not carry, as Python has it.
fn told(py: Python<'_>, notices: Vec<roadgen_carla::Notice>) -> PyResult<Vec<Py<PyDict>>> {
    let notices = notices.into_iter().map(|notice| {
        let held = PyDict::new(py);
        held.set_item("code", notice.code)?;
        held.set_item("severity", if notice.error { "error" } else { "warning" })?;
        held.set_item("about", notice.about)?;
        held.set_item("message", notice.message)?;
        Ok(held.unbind())
    });
    notices.collect()
}

#[pymethods]
impl PyMap {
    /// `origin` is `(latitude, longitude, altitude)` and anchors the map's metric
    /// coordinates; `handedness` decides which side of the reference line a
    /// `forward` lane sits on.
    #[new]
    #[pyo3(signature = (
        name = None,
        origin = None,
        projection = "local_cartesian",
        handedness = "rht",
        sampling = 2.0,
    ))]
    fn new(
        name: Option<String>,
        origin: Option<(f64, f64, f64)>,
        projection: &str,
        handedness: &str,
        sampling: f64,
    ) -> PyResult<Self> {
        let metadata = MapMetadata {
            name,
            origin: match origin {
                Some((latitude, longitude, altitude)) => {
                    GeoOrigin::new(latitude, longitude, altitude).map_err(value_error)?
                }
                None => GeoOrigin::default(),
            },
            projection: Projection::parse(projection).ok_or_else(|| {
                PyValueError::new_err(format!("unknown projection {projection:?}"))
            })?,
            handedness: TrafficHandedness::parse(handedness).ok_or_else(|| {
                PyValueError::new_err(format!("unknown traffic handedness {handedness:?}"))
            })?,
            sampling: SamplingConfig::new(sampling).map_err(value_error)?,
            imported: false,
        };
        Ok(PyMap::of(Source::Built(Arc::new(MapBuilder::new(
            metadata,
        )))))
    }

    /// Adds a road: straight (`start` and `end`), along `points`, or following an
    /// `alignment` of lines, bends and transitions.
    #[pyo3(signature = (
        lanes,
        start = None,
        end = None,
        points = None,
        alignment = None,
        name = None,
        type_ = "town",
        speed_limit_kph = None,
        superelevation = None,
        cross_sections = None,
        pavement = None,
        site = None,
        form = None,
        corridor = None,
        structures = None,
        private = false,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_road(
        &mut self,
        lanes: Vec<PyLane>,
        start: Option<(f64, f64, f64)>,
        end: Option<(f64, f64, f64)>,
        points: Option<Vec<(f64, f64, f64)>>,
        alignment: Option<&PyAlignment>,
        name: Option<String>,
        type_: &str,
        speed_limit_kph: Option<f64>,
        superelevation: Option<Vec<(f64, f64)>>,
        cross_sections: Option<Vec<(f64, Vec<PyLane>)>>,
        pavement: Option<Vec<(f64, String)>>,
        site: Option<String>,
        form: Option<&str>,
        corridor: Option<String>,
        structures: Option<&str>,
        private: bool,
    ) -> PyResult<PyRoad> {
        // Whether the road's structures are chosen from the land, as a corridor's
        // are: a corridor's road has its corridor's say.
        let structured = match structures {
            None => false,
            Some("auto") if corridor.is_some() => {
                return Err(PyValueError::new_err(
                    "a corridor's road has its structures chosen by its corridor",
                ))
            }
            Some("auto") => true,
            Some(other) => {
                return Err(PyValueError::new_err(format!(
                    "structures is auto, not {other:?}"
                )))
            }
        };
        if structured {
            self.without_land()?;
        }
        let reference_line = edit::reference_line(start, end, points, alignment)?
            .ok_or_else(|| PyValueError::new_err(edit::ONE_SHAPE))?;
        let mut spec = RoadSpec::new(
            reference_line,
            lanes.into_iter().map(|lane| lane.spec).collect(),
        )
        .with_type(
            RoadType::parse(type_)
                .ok_or_else(|| PyValueError::new_err(format!("unknown road type {type_:?}")))?,
        )
        .with_private(private);
        if let Some(name) = name {
            spec = spec.with_name(name);
        }
        if let Some(limit) = speed_limit_kph {
            spec = spec.with_speed_limit(SpeedLimit::from_kph(limit).map_err(value_error)?);
        }
        spec.cross_sections
            .extend(edit::cross_sections(cross_sections.unwrap_or_default())?);
        if let Some(points) = superelevation {
            // `(station, radians)` pairs, straight between them and flat outside —
            // the shape a caller describes a bank in.
            spec = spec
                .with_superelevation(Poly3Profile::piecewise_linear(points).map_err(value_error)?);
        }
        if let Some(spans) = pavement {
            spec = spec.with_pavement(edit::pavement(spans)?);
        }
        if let Some(form) = form {
            spec = spec.with_form(highway::form_of_way(form)?);
        }
        let lane_count = spec.all_lanes().count();
        let id = self.builder_mut()?.add_road(spec).map_err(value_error)?;
        if let Some(site) = site {
            self.places.site_roads.push((id.clone(), site));
        }
        if let Some(corridor) = corridor {
            self.places.corridor_roads.push((id.clone(), corridor));
        }
        if structured {
            self.places.structured_roads.push(id.clone());
        }
        self.invalidate();
        Ok(PyRoad {
            id,
            lanes: lane_count,
        })
    }

    #[pyo3(signature = (name = None))]
    fn add_junction(&mut self, name: Option<&str>) -> PyResult<PyJunction> {
        let id = self.builder_mut()?.add_junction(name);
        self.invalidate();
        Ok(PyJunction { id })
    }

    /// Joins two roads, pairing lanes across the joint.
    ///
    /// `ends` says which end of each road meets, and defaults to the end of `a`
    /// meeting the start of `b` — one road carrying on into the next. A junction
    /// whose approaches all point at the centre meets end to end instead, which
    /// only `ends` can say.
    ///
    /// Returns the movements it created, as `(from_lane_id, to_lane_id)` pairs.
    // Owned strings rather than `&str`, because a borrowed `str` cannot be pulled
    // out of a tuple under the stable ABI the wheels are built for.
    #[pyo3(signature = (a, b, junction = None, ends = ("end".to_owned(), "start".to_owned())))]
    fn connect(
        &mut self,
        a: &PyRoad,
        b: &PyRoad,
        junction: Option<&PyJunction>,
        ends: (String, String),
    ) -> PyResult<Vec<(String, String)>> {
        let movements = self
            .builder_mut()?
            .connect_ends(
                &a.id,
                parse_road_end(&ends.0)?,
                &b.id,
                parse_road_end(&ends.1)?,
                junction.map(|junction| &junction.id),
            )
            .map_err(value_error)?;
        self.invalidate();
        Ok(movements
            .into_iter()
            .map(|(from, to)| (from.to_string(), to.to_string()))
            .collect())
    }

    /// Connects one specific lane to one specific lane.
    #[pyo3(signature = (from_lane, to_lane, junction = None))]
    fn connect_lanes(
        &mut self,
        from_lane: &PyLaneRef,
        to_lane: &PyLaneRef,
        junction: Option<&PyJunction>,
    ) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .connect_lanes(
                &from_lane.reference,
                &to_lane.reference,
                junction.map(|junction| &junction.id),
            )
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Adds a stop line across a lane, `setback` metres back from the end named —
    /// before the crosswalk at a junction mouth, say.
    #[pyo3(signature = (lane, end = "end", setback = 0.0))]
    fn add_stop_line(&mut self, lane: &PyLaneRef, end: &str, setback: f64) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_stop_line_at(&lane.reference, parse_end(end)?, setback)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Adds a traffic light over the middle of a lane, `setback` metres back from
    /// the end named: a standard three-lamp head whose housing's bottom edge is
    /// `height` metres above the road.
    #[pyo3(signature = (lane, end = "end", height = 5.0, setback = 0.0))]
    fn add_traffic_light(
        &mut self,
        lane: &PyLaneRef,
        end: &str,
        height: f64,
        setback: f64,
    ) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_traffic_light_at(&lane.reference, parse_end(end)?, height, setback)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Hangs a traffic light where one was seen, for the traffic of `lanes`: `left` and
    /// `right` are the ends of its housing's lower edge as those who look at it have them,
    /// and `height` is the housing's own. It stays there whatever becomes of the road;
    /// `update_object(id, position=...)` moves it.
    fn add_traffic_light_seen(
        &mut self,
        name: &str,
        left: (f64, f64, f64),
        right: (f64, f64, f64),
        height: f64,
        lanes: Vec<PyRef<'_, PyLaneRef>>,
    ) -> PyResult<String> {
        let bar = [left, right].map(|(x, y, z)| Point3::new(x, y, z));
        let lanes = lanes.iter().map(|lane| lane.reference.clone()).collect();
        let id = self
            .builder_mut()?
            .add_traffic_light_seen(name, bar, height, lanes)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Marks a crossing where one was seen, in a junction as well as on a road: `left` and
    /// `right` are its two edges, both from the same kerb to the other, each as two
    /// points. It is over whatever lanes and turns go across it, and stays there whatever
    /// becomes of the roads; `update_object(id, position=...)` moves it.
    fn add_crosswalk_seen(
        &mut self,
        name: &str,
        left: [(f64, f64, f64); 2],
        right: [(f64, f64, f64); 2],
    ) -> PyResult<String> {
        let [left, right] = [left, right].map(|edge| edge.map(|(x, y, z)| Point3::new(x, y, z)));
        let id = self
            .builder_mut()?
            .add_crosswalk_seen(name, left, right)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Adds a traffic sign beside a lane, `setback` metres back from the end named.
    /// `code` becomes the sign's subtype.
    #[pyo3(signature = (lane, code, end = "end", height = 2.5, setback = 0.0))]
    fn add_traffic_sign(
        &mut self,
        lane: &PyLaneRef,
        code: String,
        end: &str,
        height: f64,
        setback: f64,
    ) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_traffic_sign_at(&lane.reference, parse_end(end)?, code, height, setback)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Adds a crosswalk across a road, `fraction` of the way along it.
    #[pyo3(signature = (road, fraction = 0.5, width = 4.0))]
    fn add_crosswalk(&mut self, road: &PyRoad, fraction: f64, width: f64) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_crosswalk(&road.id, fraction, width)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Records that `lanes` are controlled by the given traffic lights.
    #[pyo3(signature = (lights, lanes, stop_line = None))]
    fn add_traffic_light_rule(
        &mut self,
        lights: Vec<String>,
        lanes: Vec<PyLaneRef>,
        stop_line: Option<String>,
    ) -> PyResult<()> {
        self.builder_mut()?.add_traffic_light_rule(
            lights.into_iter().map(ObjectId::from_raw).collect(),
            stop_line.map(ObjectId::from_raw),
            lanes.into_iter().map(|lane| lane.reference).collect(),
        );
        self.invalidate();
        Ok(())
    }

    /// Says which lights and which stop line a lane is under, instead of whatever it was
    /// under before; with no lights it is under none.
    #[pyo3(signature = (lane, lights, stop_line = None))]
    fn set_traffic_lights(
        &mut self,
        lane: PyLaneRef,
        lights: Vec<String>,
        stop_line: Option<String>,
    ) -> PyResult<()> {
        let lights = lights.into_iter().map(ObjectId::from_raw).collect();
        self.builder_mut()?
            .set_traffic_lights(&lane.reference, lights, stop_line.map(ObjectId::from_raw))
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// The driving lanes a line painted from one point to the other is across, each with
    /// the end it leaves its road by and how far back from it the line is: what
    /// `add_stop_line` takes. A line in a junction is of the lane that ends before it.
    fn lanes_across(
        &mut self,
        from_: (f64, f64, f64),
        to: (f64, f64, f64),
    ) -> PyResult<Vec<(PyLaneRef, &'static str, f64)>> {
        let ways = self.approaches()?;
        let line = [from_, to].map(|(x, y, z)| Point3::new(x, y, z));
        let across = ways.across(line).into_iter().map(|(index, station)| {
            let way = &ways.0[index];
            let reference = way.lane.clone();
            (
                PyLaneRef { reference },
                way.end.as_str(),
                way.setback(station),
            )
        });
        Ok(across.collect())
    }

    /// The driving lanes a traffic light is for, by where it is and the way it looks: those
    /// of the road it looks at that stop nearest before it. `position` is the middle of its
    /// housing's lower edge, and `looks` a direction in plan. There are none for a light as
    /// low as those for people on foot are.
    fn lanes_facing(
        &mut self,
        position: (f64, f64, f64),
        looks: (f64, f64),
    ) -> PyResult<Vec<PyLaneRef>> {
        let long = looks.0.hypot(looks.1);
        if !(long.is_finite() && long > 0.0) {
            return Err(PyValueError::new_err("a light looks somewhere"));
        }
        let ways = self.approaches()?;
        let foot = Point3::new(position.0, position.1, position.2);
        let of = ways.before(foot, &[[looks.0 / long, looks.1 / long]]);
        let lane = |index: usize| PyLaneRef {
            reference: ways.0[index].lane.clone(),
        };
        Ok(of.into_iter().map(lane).collect())
    }

    /// Records that `yielding` gives way to `right_of_way`.
    #[pyo3(signature = (right_of_way, yielding, stop_line = None))]
    fn add_right_of_way(
        &mut self,
        right_of_way: Vec<PyLaneRef>,
        yielding: Vec<PyLaneRef>,
        stop_line: Option<String>,
    ) -> PyResult<()> {
        self.builder_mut()?.add_right_of_way(
            right_of_way
                .into_iter()
                .map(|lane| lane.reference)
                .collect(),
            yielding.into_iter().map(|lane| lane.reference).collect(),
            stop_line.map(ObjectId::from_raw),
        );
        self.invalidate();
        Ok(())
    }

    /// Applies a speed limit to a set of lanes.
    fn add_speed_limit(&mut self, lanes: Vec<PyLaneRef>, kph: f64) -> PyResult<()> {
        self.builder_mut()?.add_speed_limit_rule(
            SpeedLimit::from_kph(kph).map_err(value_error)?,
            lanes.into_iter().map(|lane| lane.reference).collect(),
        );
        self.invalidate();
        Ok(())
    }

    /// Switches automatic building generation on or off, and says by what rules.
    ///
    /// Off by default. Switched on, every road gets two frontages of lots and a CGA
    /// shape grammar decides what stands on each — so the same map, the same rules
    /// and the same seed always produce the same town, and no building ever reaches
    /// into a road or onto a neighbour.
    ///
    /// `rules` is either the name of a built-in set — `roadgen.building_presets()`
    /// lists them — or a grammar written out in full, which
    /// `roadgen.building_rules(name)` hands back so it can be edited rather than
    /// written from nothing. The grammar is checked here rather than at export, so a
    /// typo in it raises on this line.
    ///
    /// ```text
    /// m.generate_buildings()                        # on, mixed town street
    /// m.generate_buildings(rules="downtown")        # on, a built-in set
    /// m.generate_buildings(rules=text, seed=7)      # on, rules of your own
    /// m.generate_buildings(False)                   # off
    /// ```
    #[pyo3(signature = (enabled = true, rules = None, seed = 0))]
    fn generate_buildings(
        &mut self,
        enabled: bool,
        rules: Option<&str>,
        seed: u64,
    ) -> PyResult<()> {
        self.invalidate();
        if !enabled {
            self.buildings = None;
            return Ok(());
        }
        let rules = match rules {
            Some(text) => BuildingRules::parse(text).map_err(value_error)?,
            None => BuildingRules::default(),
        }
        .with_seed(seed);
        // Compiled now so that a grammar error lands on the call that set it rather
        // than on whichever export happened to build the map first.
        rules.compile().map_err(value_error)?;
        self.buildings = Some(rules);
        Ok(())
    }

    /// States the land round the map's roads as a TIN: at their height near them,
    /// rolling by `relief` metres away from them, and shaped by every pit, heap and
    /// pad on the map. Off by default, when the CARLA export lays its own ground
    /// under the roads — unless a pit, heap or pad is on the map, which is a shape
    /// of the land and turns it on with these defaults; call this to change them.
    /// `enabled=False` then only drops these settings: a map with parts on it
    /// always states its land.
    #[pyo3(signature = (
        enabled = true,
        relief = 6.0,
        cell = 10.0,
        margin = 150.0,
        wavelength = 180.0,
        seed = 0,
    ))]
    fn generate_land(
        &mut self,
        enabled: bool,
        relief: f64,
        cell: f64,
        margin: f64,
        wavelength: f64,
        seed: u64,
    ) -> PyResult<()> {
        self.invalidate();
        if !enabled {
            self.land = None;
            return Ok(());
        }
        let ground = environment::GroundSpec {
            margin,
            cell,
            relief,
            wavelength,
            ..environment::GroundSpec::default()
        };
        ground.check().map_err(PyValueError::new_err)?;
        self.without_land()?;
        self.land = Some((ground, seed));
        Ok(())
    }

    /// The identifier of every building, in the order they were generated.
    ///
    /// Empty when generation is switched off, which is the default.
    fn building_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(self
            .built
            .as_ref()
            .expect("just built")
            .buildings
            .iter()
            .map(|building| building.id.to_string())
            .collect())
    }

    /// Which road a building faces, as `(road, side, station_metres)`.
    ///
    /// `None` for a building that was put on the map without one, which a generated
    /// town never is.
    fn building_frontage(&mut self, building: String) -> PyResult<Option<(String, String, f64)>> {
        let entry = self.find_building(&building)?;
        Ok(entry.frontage.as_ref().map(|frontage| {
            (
                frontage.road.to_string(),
                frontage.side.as_str().to_owned(),
                frontage.station,
            )
        }))
    }

    /// What a building is, as the word the rules emitted it with.
    fn building_kind(&mut self, building: String) -> PyResult<String> {
        Ok(self.find_building(&building)?.kind.clone())
    }

    /// The parts a building is made of, lowest first.
    ///
    /// A building is not a shape; its parts are. One with a single part is the common
    /// case and not a special one.
    fn building_parts(&mut self, building: String) -> PyResult<Vec<String>> {
        Ok(self
            .find_building(&building)?
            .parts
            .iter()
            .map(|part| part.to_string())
            .collect())
    }

    /// One part's outline, as `(x, y, z)` metres, anticlockwise and not closed.
    ///
    /// The vertices carry their own heights: a part that starts partway up a building
    /// has an outline that starts there, and one on sloping ground is not level.
    fn building_footprint(&mut self, part: String) -> PyResult<Vec<(f64, f64, f64)>> {
        Ok(self
            .find_part(&part)?
            .solid
            .footprint
            .points()
            .iter()
            .map(|point| (point.x, point.y, point.z))
            .collect())
    }

    /// One part's `(base_height, wall_height, roof_shape, roof_height,
    /// roof_direction_radians, levels)`. Every length is in metres.
    fn building_part_shape(&mut self, part: String) -> PyResult<(f64, f64, String, f64, f64, u32)> {
        let entry = self.find_part(&part)?;
        Ok((
            entry.solid.base_height(),
            entry.solid.wall_height,
            entry.solid.roof.shape.as_str().to_owned(),
            entry.solid.roof.height,
            entry.solid.roof.direction,
            entry.levels,
        ))
    }

    /// What one part is, when it is something its building as a whole is not — the
    /// offices above a shopping podium. `None` when it is simply part of it.
    fn building_part_kind(&mut self, part: String) -> PyResult<Option<String>> {
        Ok(self.find_part(&part)?.kind.clone())
    }

    /// The faces bounding one part, each a list of `(x, y, z)` metres anticlockwise
    /// seen from outside: the base, one per wall, and the roof.
    ///
    /// This is the solid itself rather than a description of it — the outline and the
    /// heights are the compact form, and this is what they mean.
    fn building_shell(&mut self, part: String) -> PyResult<Vec<Vec<(f64, f64, f64)>>> {
        Ok(self
            .find_part(&part)?
            .solid
            .shell()
            .into_iter()
            .map(|face| {
                face.into_iter()
                    .map(|point| (point.x, point.y, point.z))
                    .collect()
            })
            .collect())
    }

    /// Builds and validates the map, raising if anything is wrong.
    fn validate(&mut self) -> PyResult<()> {
        self.ensure_built()
    }

    /// Everything wrong with the map, as text. Empty when the map is valid.
    fn issues(&self) -> PyResult<Vec<String>> {
        let unvalidated = self.build()?;
        Ok(unvalidated
            .issues(ValidationConfig::for_map(unvalidated.as_map()))
            .into_iter()
            .map(|issue| issue.to_string())
            .collect())
    }

    /// The MGRS grid square the map's coordinates are reported in, or `None` if it
    /// does not use the MGRS projection.
    ///
    /// This is the reference Autoware's `map_projector_info` needs alongside the map.
    fn mgrs_grid(&mut self) -> PyResult<Option<String>> {
        self.ensure_built()?;
        Ok(
            roadgen_lanelet2::grid_for(self.built.as_ref().expect("just built"))
                .map_err(runtime_error)?
                .map(|grid| grid.code().to_owned()),
        )
    }

    /// What the file this map was read from said more exactly than the map does.
    ///
    /// Empty for a map that was built here, and for one read from a file roadgen
    /// wrote from a map the IR could hold. Everything else — a width that was a free
    /// cubic, a lane type the IR does not have, a roof flattened to its height — is
    /// one line each, the way `format_warnings` reports what an export loses.
    fn read_warnings(&self) -> Vec<String> {
        match &self.source {
            Source::Read { notes, .. } => notes.clone(),
            Source::Built(_) => (self.city.as_ref())
                .map(|city| city.notes.clone())
                .unwrap_or_default(),
        }
    }

    /// Writes the trace of the file this map was read from: which element of the map
    /// each road, lane, junction, signal, object and controller of the file became,
    /// in the kinds the OpenDRIVE export's own trace uses (`road:12`,
    /// `lane:12/0/-1`, `signal:949`, `controller:964`). To `<file>.read.trace.json`
    /// beside the file unless `path` says otherwise -- not `<file>.trace.json`, which
    /// is what an export of the same file is traced by -- and returns where it went.
    ///
    /// Its format is `opendrive`, as an export's is, so a `Trace` holds one of the
    /// two.
    ///
    /// With the IR dump and an export's trace, it follows a signal of the file into
    /// the export — a CARLA traffic light to the SUMO links it switches:
    ///
    /// ```text
    /// m = roadgen.read_opendrive("town.xodr")
    /// m.export_ir("town.ir.json")
    /// m.write_read_trace()
    /// m.export_sumo("sumo/")
    /// t = roadgen.Trace.load("town.ir.json", "town.xodr.read.trace.json",
    ///                        "sumo/town.sumo.trace.json")
    /// t.translate("opendrive", "signal:949", to="sumo")
    /// ```
    #[pyo3(signature = (path = None))]
    fn write_read_trace(&mut self, path: Option<PathBuf>) -> PyResult<PathBuf> {
        let read = self.city.as_ref().and_then(|city| city.trace.as_ref());
        let trace = match (&self.source, read) {
            (Source::Read { trace, .. }, _) => (**trace).clone(),
            (Source::Built(_), Some(trace)) => trace.clone(),
            (Source::Built(_), None) => {
                return Err(PyValueError::new_err(
                    "this map was built here, not read from a file, so nothing was read",
                ))
            }
        };
        let read_sidecar = |file: &PathBuf| {
            let mut name = file.as_os_str().to_owned();
            name.push(".read.trace.json");
            PathBuf::from(name)
        };
        let path = match path.or_else(|| trace.files.first().map(read_sidecar)) {
            Some(path) => path,
            None => {
                return Err(PyValueError::new_err(
                    "the map was not read from a file; say where to write the trace",
                ))
            }
        };
        self.ensure_built()?;
        self.write_sidecar(&trace, path.clone())?;
        Ok(path)
    }

    /// Constraints OpenDRIVE and Lanelet2 impose beyond validation.
    fn format_warnings(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut warnings = roadgen_opendrive::check(map);
        warnings.extend(roadgen_lanelet2::check(map));
        Ok(warnings)
    }

    /// What a ClipGT export loses, and what its scenario leaves out.
    ///
    /// Kept apart from `format_warnings` because these are properties of the format
    /// rather than of the map: ClipGT carries no topology, so any map with a
    /// connection in it reports one, and folding that into the general warnings would
    /// make them noise for a caller who never touches ClipGT. Pass the scenario to
    /// have its route and rig checked too.
    #[pyo3(signature = (scenario = None))]
    fn clipgt_warnings(&mut self, scenario: Option<PathBuf>) -> PyResult<Vec<String>> {
        let config = match scenario {
            Some(path) => Some(self.clipgt_config(Some(path), None, None, None, None)?),
            None => {
                self.ensure_built()?;
                None
            }
        };
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_clipgt::check(map, config.as_ref()))
    }

    /// What an RDS-HQ export loses, and what the Cosmos-Drive-Dreams toolkit will
    /// make of the clip.
    ///
    /// Kept apart from `format_warnings` for the same reason as the ClipGT ones. An
    /// RDS-HQ clip takes the same scenario file as a ClipGT clip; pass it to have the
    /// drive and the cameras checked against what the toolkit's renderer expects.
    #[pyo3(signature = (scenario = None))]
    fn rdshq_warnings(&mut self, scenario: Option<PathBuf>) -> PyResult<Vec<String>> {
        let config = match scenario {
            Some(path) => Some(self.clipgt_config(Some(path), None, None, None, None)?),
            None => {
                self.ensure_built()?;
                None
            }
        };
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_rdshq::check(map, config.as_ref()))
    }

    /// What a GPUDrive export loses, and what its scene runs up against.
    ///
    /// Kept apart from `format_warnings` for the same reason as the ClipGT ones:
    /// these are properties of the format — GPUDrive is a plane, and carries no
    /// topology — so every map reports them, and folding them into the general
    /// warnings would make them noise for a caller who never touches GPUDrive. Pass
    /// the scenario to have the agents, their routes and the simulator's own limits
    /// checked too.
    #[pyo3(signature = (scenario = None))]
    fn gpudrive_warnings(&mut self, scenario: Option<PathBuf>) -> PyResult<Vec<String>> {
        let config = match scenario {
            Some(path) => {
                Some(self.gpudrive_config(Some(path), None, None, None, None, None, None)?)
            }
            None => {
                self.ensure_built()?;
                None
            }
        };
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_gpudrive::check(map, config.as_ref()))
    }

    /// What a WOMD export loses: the tracks a generated map has none of, the lights
    /// it can only hold as lane states, the signs and rules it has no feature for.
    ///
    /// Kept apart from `format_warnings` for the same reason as the GPUDrive ones.
    fn womd_warnings(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_womd::check(map, None))
    }

    /// What a CommonRoad export loses: the heights a lanelet in the plane has none
    /// of, the light timing the map does not hold, the signs CommonRoad's catalogue
    /// does not have and the rules it can only hold as signs.
    ///
    /// Kept apart from `format_warnings` for the same reason as the GPUDrive ones.
    /// Pass the same arguments as `export_commonroad` to have them checked too.
    #[pyo3(signature = (
        benchmark_id = None,
        author = None,
        affiliation = None,
        source = None,
        date = None,
        time_step = None,
        planning_problem = true,
        goal_steps = None,
        elevation = false,
        light_cycle = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn commonroad_warnings(
        &mut self,
        benchmark_id: Option<&str>,
        author: Option<&str>,
        affiliation: Option<&str>,
        source: Option<&str>,
        date: Option<&str>,
        time_step: Option<f64>,
        planning_problem: bool,
        goal_steps: Option<u64>,
        elevation: bool,
        light_cycle: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<Vec<String>> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            author,
            affiliation,
            source,
            date,
            time_step,
            planning_problem,
            goal_steps,
            elevation,
            light_cycle,
        })?;
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_commonroad::check(map, Some(&config)))
    }

    /// What a CommonRoad 2024 map export loses, with the same arguments as
    /// `export_commonroad_map`.
    #[pyo3(signature = (benchmark_id = None, elevation = false))]
    fn commonroad_map_warnings(
        &mut self,
        benchmark_id: Option<&str>,
        elevation: bool,
    ) -> PyResult<Vec<String>> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            elevation,
            ..CommonRoadArgs::default()
        })?;
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_commonroad::check_map(map, Some(&config)))
    }

    /// Writes the IR dump: every road, lane, junction, connection, object, rule and
    /// building by its identifier, with what it belongs to and connects to, and
    /// none of its geometry.
    ///
    /// It is the other half of the trace files the exports write beside their
    /// output: `roadgen.Trace.load` joins them, and uses the dump to step to a
    /// neighbour when a format has nothing for an element itself.
    fn export_ir(&mut self, path: PathBuf) -> PyResult<()> {
        self.ensure_built()?;
        let fingerprint = roadgen_trace::write_ir(self.built.as_ref().expect("just built"), path)
            .map_err(runtime_error)?;
        self.fingerprint = Some(fingerprint);
        Ok(())
    }

    /// Writes the map as the IR itself, in Protocol Buffers: every road, lane,
    /// junction, object, rule, building, structure and the land, nothing lost and
    /// nothing lowered onto another format's terms. `roadgen.read_proto` reads it
    /// back as the same map.
    ///
    /// Any other program can read it too: `roadgen.proto_schema()` is the schema,
    /// to compile with `protoc`. Unless `curve_samples` is false, every curve also
    /// carries its own vertices, so a reader needs no clothoid or Bezier of its own.
    #[pyo3(signature = (path, curve_samples = true))]
    fn export_proto(&mut self, path: PathBuf, curve_samples: bool) -> PyResult<()> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        roadgen_proto::write_with(map, &path, &roadgen_proto::WriteOptions { curve_samples })
            .map_err(runtime_error)
    }

    /// Writes the map as OpenDRIVE.
    ///
    /// Also writes `<path>.trace.json`, the road, section and lane number each lane
    /// became, unless `trace` is false.
    ///
    /// With `crg=True`, every road with surface features gets a `<surface>` whose
    /// `<CRG>`s refer to ASAM OpenCRG files written beside `path`: an elevation
    /// grid `crg_increment` by `crg_lateral_increment` metres (the same as along
    /// when not given), and for a road with a puddle a friction grid too unless
    /// `crg_friction` is false.
    #[pyo3(signature = (
        path,
        trace = true,
        crg = false,
        crg_increment = 0.05,
        crg_lateral_increment = None,
        crg_friction = true,
    ))]
    fn export_opendrive(
        &mut self,
        path: PathBuf,
        trace: bool,
        crg: bool,
        crg_increment: f64,
        crg_lateral_increment: Option<f64>,
        crg_friction: bool,
    ) -> PyResult<()> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let options = roadgen_opendrive::Options {
            crg: crg.then(|| roadgen_opendrive::CrgOptions {
                increment_u: crg_increment,
                increment_v: crg_lateral_increment.unwrap_or(crg_increment),
                friction: crg_friction,
                ..Default::default()
            }),
            ..Default::default()
        };
        let written =
            roadgen_opendrive::write_with_traced(map, &path, &options).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// Writes the map as a Lanelet2 OSM file.
    ///
    /// This is Lanelet2's *use* of the OSM container — ways are lane boundaries and
    /// relations are lanelets. For a file an OSM router or renderer understands, use
    /// `export_osm`.
    ///
    /// Also writes `<path>.trace.json`, which lanelet each lane became, unless
    /// `trace` is false.
    #[pyo3(signature = (path, trace = true))]
    fn export_lanelet2(&mut self, path: PathBuf, trace: bool) -> PyResult<()> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let written = roadgen_lanelet2::write_traced(map, &path).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// Writes the map as a plain OpenStreetMap file.
    ///
    /// One `highway` way per road, junctions as shared nodes, and turn restrictions
    /// for the movements the map does not permit. Both this and `export_lanelet2`
    /// write `.osm`; they are not interchangeable.
    ///
    /// Also writes `<path>.trace.json`, the way each road and the node each junction
    /// became, unless `trace` is false.
    #[pyo3(signature = (path, trace = true))]
    fn export_osm(&mut self, path: PathBuf, trace: bool) -> PyResult<()> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let written = roadgen_osm::write_traced(map, &path).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// What a plain OpenStreetMap export loses.
    fn osm_warnings(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(roadgen_osm::check(self.built.as_ref().expect("just built")))
    }

    /// Writes the map as a SUMO network: a directory of plain-XML files, plus the
    /// `netconvert` configuration that builds them into a `.net.xml`.
    ///
    /// Returns the prefix the files were named with, which is the map's own name
    /// reduced to something a file name and a SUMO identifier can both hold.
    ///
    /// ```text
    /// prefix = m.export_sumo("network/")
    /// subprocess.run(["netconvert", "-c", f"network/{prefix}.netccfg"])
    /// ```
    ///
    /// The `.net.xml` is deliberately not written here: building it is netconvert's
    /// job, it carries the shape of every junction and the right-of-way matrix, and
    /// producing one without netconvert would mean reimplementing it.
    ///
    /// A signalised junction gets a fixed-time program of the export's own, written to
    /// `<prefix>.tll.xml` with the link index of every movement it controls. At one with
    /// pedestrian crossings netconvert appends the crossings' links after those and
    /// splits each green to add a pedestrian clearance; the vehicle links and their
    /// indices stay the export's.
    ///
    /// Beside the network go `<prefix>.safe.src.xml`, `<prefix>.safe.dst.xml` and
    /// `<prefix>.safe.via.xml`: edge weights for `randomTrips.py`, which keep it from
    /// starting a car trip on an edge running into a dead end, ending one on an edge
    /// no car can reach, or putting either on a footway.
    ///
    /// ```text
    /// randomTrips.py -n network/<prefix>.net.xml --weights-prefix network/<prefix>.safe --validate
    /// ```
    ///
    /// Also writes `<prefix>.sumo.trace.json` in `directory` — the edge, lane, node and
    /// connection each road, lane, junction and movement became, and the program and
    /// link indices each traffic light did — unless `trace` is false. The internal
    /// lanes netconvert draws across a junction are not in it, since netconvert names
    /// them; `Trace.add_sumo_net` reads them from the built network.
    ///
    /// `curve_lateral_acceleration`, in m/s², holds traffic to the speed each bend
    /// allows: an edge is cut where its curvature changes and each piece is given the
    /// speed `sqrt(a / curvature)` of its sharpest point where that is below the
    /// limit — the first piece keeps the edge's id, the rest are `<edge>.p1`,
    /// `<edge>.p2`, … and the trace has every one — and netconvert is asked for the
    /// same on the internal lanes of junctions with `junctions.limit-turn-speed`.
    /// Left at `None`, every edge is written whole at its limit.
    ///
    /// `cycle_on_sidewalks` lets bicycles ride the sidewalks both ways as well as the
    /// carriageway: each sidewalk gets two edges laid along it, `<edge>.bike<index>`
    /// the way its edge runs and `<edge>.bike<index>.rev` the other way (each written
    /// in at least two pieces, the second `….p1`), open to bicycles and pedestrians,
    /// with every footway connection of the map written as a connection each way
    /// between them. A bicycle may also come off a sidewalk onto the carriageway beside
    /// it, or off a carriageway onto a sidewalk, at any junction or joint, and between
    /// junctions every `CYCLE_TRANSFER_SPACING` (50 m) at most, where the carriageway
    /// is cut; ride across the road wherever a crosswalk became a crossing; and turn
    /// back at a dead end. Off, sidewalks are for pedestrians only.
    #[pyo3(signature = (directory, trace = true, curve_lateral_acceleration = None, cycle_on_sidewalks = false))]
    fn export_sumo(
        &mut self,
        directory: PathBuf,
        trace: bool,
        curve_lateral_acceleration: Option<f64>,
        cycle_on_sidewalks: bool,
    ) -> PyResult<String> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let options = roadgen_sumo::Options {
            curve_lateral_acceleration,
            cycle_on_sidewalks,
        };
        let (prefix, written) =
            roadgen_sumo::write_traced_with(map, &directory, &options).map_err(runtime_error)?;
        if trace {
            let path = roadgen_trace::directory_sidecar(&directory, &prefix, &written.format);
            self.write_sidecar(&written, path)?;
        }
        Ok(prefix)
    }

    /// What a SUMO export loses.
    fn sumo_warnings(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(roadgen_sumo::check(
            self.built.as_ref().expect("just built"),
        ))
    }

    /// Where each lane of the map ended up in the SUMO network, as the
    /// `<edge>_<index>` identifier the built network gives it.
    ///
    /// A SUMO lane has no name of its own — it is the n-th lane of an edge — and the
    /// numbering is not the IR's: SUMO counts from the outside of the carriageway —
    /// the right of the direction of travel, or the left on a left-hand map — and a
    /// two-way road is two edges. So this is the only way back from a
    /// lane of the map to a lane of the network.
    fn sumo_lane_ids(&mut self) -> PyResult<Vec<(String, String)>> {
        self.ensure_built()?;
        let network = roadgen_sumo::to_plain_xml(self.built.as_ref().expect("just built"))
            .map_err(runtime_error)?;
        Ok(network
            .lanes
            .into_iter()
            .map(|(lane, written)| (lane.as_str().to_owned(), written))
            .collect())
    }

    /// Writes the map as a ClipGT clip: a directory of per-layer parquet files.
    ///
    /// Returns the clip id the files were named with, which is `clip_id` when given
    /// and otherwise the map's own name reduced to something a file name can hold.
    ///
    /// `scenario` is the path to a YAML file naming the ego route and the camera rig
    /// — the two parts of a clip that are not the map. Everything after it overrides
    /// what the file says, and everything left as `None` keeps it, so a scenario can
    /// be used as written or nudged in one place.
    ///
    /// Also writes `<clip id>.clipgt.trace.json` in `directory` — which row of which layer each
    /// lane, object and junction became — unless `trace` is false.
    #[pyo3(signature = (
        directory,
        scenario = None,
        clip_id = None,
        frame_rate = None,
        speed = None,
        route = None,
        trace = true,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_clipgt(
        &mut self,
        directory: PathBuf,
        scenario: Option<PathBuf>,
        clip_id: Option<&str>,
        frame_rate: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
        trace: bool,
    ) -> PyResult<String> {
        let config = self.clipgt_config(scenario, clip_id, frame_rate, speed, route)?;
        let map = self.built.as_ref().expect("just built");
        let (clip, written) =
            roadgen_clipgt::write_traced(map, &directory, &config).map_err(runtime_error)?;
        if trace {
            let path = roadgen_trace::directory_sidecar(&directory, &clip, &written.format);
            self.write_sidecar(&written, path)?;
        }
        Ok(clip)
    }

    /// Writes the map as an RDS-HQ clip: the dataset layout the Cosmos-Drive-Dreams
    /// toolkit renders its HD-map and world-scenario videos from.
    ///
    /// `directory` is the dataset root. Each map layer, pose track, timestamp list
    /// and camera's intrinsics goes in a folder of its own under it — `3d_lanes/`,
    /// `pose/`, `ftheta_intrinsic/` — as `<clip id>.tar`, so several clips can share
    /// a root. Returns the clip id.
    ///
    /// The arguments are `export_clipgt`'s, and so is the scenario file: the same
    /// route, the same speed and the same rig make the same drive in both formats. A
    /// scenario with no sensors gets one front camera, `camera_front_wide_120fov`.
    ///
    /// Also writes `<clip id>.rdshq.trace.json` in `directory` — which label of which
    /// layer each lane and object became — unless `trace` is false.
    #[pyo3(signature = (
        directory,
        scenario = None,
        clip_id = None,
        frame_rate = None,
        speed = None,
        route = None,
        trace = true,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_rdshq(
        &mut self,
        directory: PathBuf,
        scenario: Option<PathBuf>,
        clip_id: Option<&str>,
        frame_rate: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
        trace: bool,
    ) -> PyResult<String> {
        let config = self.clipgt_config(scenario, clip_id, frame_rate, speed, route)?;
        let map = self.built.as_ref().expect("just built");
        let (clip, written) =
            roadgen_rdshq::write_traced(map, &directory, &config).map_err(runtime_error)?;
        if trace {
            let path = roadgen_trace::directory_sidecar(&directory, &clip, &written.format);
            self.write_sidecar(&written, path)?;
        }
        Ok(clip)
    }

    /// Writes the map as a GPUDrive scene: one JSON file holding the map as
    /// polylines and the agents driving it as tracks.
    ///
    /// `scenario` is the path to a YAML file naming the agents — the part of a scene
    /// that is not the map. Everything after it overrides what the file says, and
    /// everything left as `None` keeps it, so a scenario can be used as written or
    /// nudged in one place. `speed` and `route` apply to the first agent, which is
    /// the scene's self-driving car.
    ///
    /// Also writes `<path>.trace.json` — which road element each lane and object
    /// became, and which lanes each agent drives — unless `trace` is false.
    #[pyo3(signature = (
        path,
        scenario = None,
        name = None,
        scenario_id = None,
        steps = None,
        time_step = None,
        speed = None,
        route = None,
        trace = true,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_gpudrive(
        &mut self,
        path: PathBuf,
        scenario: Option<PathBuf>,
        name: Option<&str>,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
        trace: bool,
    ) -> PyResult<()> {
        let config =
            self.gpudrive_config(scenario, name, scenario_id, steps, time_step, speed, route)?;
        let map = self.built.as_ref().expect("just built");
        let written = roadgen_gpudrive::write_traced(map, &path, &config).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// Writes the map as a Waymo Open Motion Dataset scenario: a TFRecord file
    /// holding one `waymo.open_dataset.Scenario`, the way WOMD ships its own, which
    /// the dataset's tooling and Waymax read as they are.
    ///
    /// The scenario is the map — lanes with their entry, exit and neighbouring lanes
    /// and their boundaries, the painted lines and road edges, crossings and stop
    /// signs, all with their heights — and a signal state for every lane a traffic
    /// light governs at each of its `steps` timesteps. It has no tracks. `steps`,
    /// `time_step` and `current_time_index` default to WOMD's 91, 0.1 s and 10.
    ///
    /// Also writes `<path>.trace.json` — which feature each lane and object became —
    /// unless `trace` is false.
    #[pyo3(signature = (
        path,
        scenario_id = None,
        steps = None,
        time_step = None,
        current_time_index = None,
        trace = true,
    ))]
    fn export_womd(
        &mut self,
        path: PathBuf,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        current_time_index: Option<usize>,
        trace: bool,
    ) -> PyResult<()> {
        let config = self.womd_config(scenario_id, steps, time_step, current_time_index)?;
        let map = self.built.as_ref().expect("just built");
        let written = roadgen_womd::write_traced(map, &path, &config).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// Writes the map as a CommonRoad scenario: one XML document of the 2020a
    /// schema, which `commonroad-io`'s `CommonRoadFileReader` reads as it is.
    ///
    /// The scenario is the lanelet network — every driving and bicycle lane and
    /// footway, with its bounds, its predecessors and successors and the lanelets
    /// beside it, and every crossing — the traffic signs and lights on it, an
    /// intersection per junction, and one planning problem: from rest at the start
    /// of the map's first lane to the end of the route from it, within
    /// `goal_steps` time steps of `time_step` seconds (by default, long enough to
    /// drive it at 5 m/s). `planning_problem=False` leaves it out, which the schema
    /// does not allow. Points are in the plane unless `elevation` is true.
    ///
    /// The map holds no signal timing, so a light is written dark unless
    /// `light_cycle` gives it one: `"default"` for the Scenario Designer's own —
    /// red 6 s, red and amber 1 s, green 6 s, amber 1 s — or a list of
    /// `(colour, seconds)` with colours `red`, `redYellow`, `green`, `yellow` and
    /// `inactive`. At each junction the lights across the first approach run half a
    /// cycle behind, so that crossing directions take turns.
    ///
    /// `benchmark_id` defaults to `ZAM_<map name>-1_1_T-1` and `date` to today.
    ///
    /// Also writes `<path>.trace.json` — which lanelet each lane became, and which
    /// sign, light and intersection each object, rule and junction — unless `trace`
    /// is false.
    #[pyo3(signature = (
        path,
        benchmark_id = None,
        author = None,
        affiliation = None,
        source = None,
        date = None,
        time_step = None,
        planning_problem = true,
        goal_steps = None,
        elevation = false,
        light_cycle = None,
        trace = true,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_commonroad(
        &mut self,
        path: PathBuf,
        benchmark_id: Option<&str>,
        author: Option<&str>,
        affiliation: Option<&str>,
        source: Option<&str>,
        date: Option<&str>,
        time_step: Option<f64>,
        planning_problem: bool,
        goal_steps: Option<u64>,
        elevation: bool,
        light_cycle: Option<&Bound<'_, PyAny>>,
        trace: bool,
    ) -> PyResult<()> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            author,
            affiliation,
            source,
            date,
            time_step,
            planning_problem,
            goal_steps,
            elevation,
            light_cycle,
        })?;
        let map = self.built.as_ref().expect("just built");
        let written =
            roadgen_commonroad::write_traced(map, &path, &config).map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// Writes the map alone as a CommonRoad 2024 map: one `CommonRoadMap` protocol
    /// buffer, which `commonroad-io` reads with
    /// `CommonRoadFileReader(filename_map=path).open_map()`.
    ///
    /// The same lanelets, signs, lights and intersections as `export_commonroad`,
    /// with no planning problem and no light timing (both belong to other files of
    /// the 2024 format), and every building part as an environment obstacle of its
    /// outline. `benchmark_id` names the map (`ZAM_<map name>-1`), and `date`,
    /// `author`, `affiliation`, `source` and `elevation` are as for
    /// `export_commonroad`.
    ///
    /// Also writes `<path>.trace.json` unless `trace` is false.
    #[pyo3(signature = (
        path,
        benchmark_id = None,
        author = None,
        affiliation = None,
        source = None,
        date = None,
        elevation = false,
        trace = true,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_commonroad_map(
        &mut self,
        path: PathBuf,
        benchmark_id: Option<&str>,
        author: Option<&str>,
        affiliation: Option<&str>,
        source: Option<&str>,
        date: Option<&str>,
        elevation: bool,
        trace: bool,
    ) -> PyResult<()> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            author,
            affiliation,
            source,
            date,
            elevation,
            ..CommonRoadArgs::default()
        })?;
        let map = self.built.as_ref().expect("just built");
        let written = roadgen_commonroad::protobuf::write_map_traced(map, &path, &config)
            .map_err(runtime_error)?;
        if trace {
            self.write_sidecar(&written, roadgen_trace::sidecar_path(&path))?;
        }
        Ok(())
    }

    /// The CommonRoad map as one serialized `CommonRoadMap` message, with the same
    /// arguments as `export_commonroad_map`.
    #[pyo3(signature = (
        benchmark_id = None,
        author = None,
        affiliation = None,
        source = None,
        date = None,
        elevation = false,
    ))]
    #[allow(clippy::wrong_self_convention, clippy::too_many_arguments)]
    fn to_commonroad_map_bytes<'py>(
        &mut self,
        py: Python<'py>,
        benchmark_id: Option<&str>,
        author: Option<&str>,
        affiliation: Option<&str>,
        source: Option<&str>,
        date: Option<&str>,
        elevation: bool,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            author,
            affiliation,
            source,
            date,
            elevation,
            ..CommonRoadArgs::default()
        })?;
        let map = self.built.as_ref().expect("just built");
        let bytes =
            roadgen_commonroad::protobuf::to_map_bytes(map, &config).map_err(runtime_error)?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// Writes the map as a CARLA UE5 asset package.
    ///
    /// A folder holding the descriptor CARLA's `Import.py` reads, and under it the
    /// map's `.fbx`, the `.xodr` of the same name, and the manifest that fetches the
    /// textures. Point CARLA's importer at the folder.
    ///
    /// Returns a dict: the paths written, how many meshes and triangles, how many
    /// meshes will carry each CARLA semantic class, and the textures still to fetch.
    ///
    /// `name` is the map's name, which is the `.fbx`, the `.xodr`, the level CARLA
    /// builds and the prefix of every mesh name in the file — CARLA works out a
    /// mesh's semantic class by matching its *name*, so this one string decides how
    /// the whole map segments. `carla_warnings()` says when it would decide wrongly.
    ///
    /// The meshes are those of `meshes()`, triangle for triangle. How they are made is the
    /// map's own (`set_surface`, `set_scene`) and not this call's: `kerb_height`,
    /// `verge_width`, `ground_extent`, `furniture` and `buildings="omitted"` are refused when
    /// they are not what the map is drawn with.
    ///
    /// `buildings` is `"in_map"` (they stand in the level and CARLA tags them
    /// Terrain) or `"props"` (tagged Buildings, and placed by the package's script). The
    /// choice exists because CARLA's import pipeline will not do both; see
    /// `carla_warnings()`.
    ///
    /// `use_carla_materials` lets CARLA replace this package's materials with its own,
    /// which is what its documentation recommends and what its own maps do. Turn it
    /// off to see the Poly Haven textures the package ships.
    ///
    /// The traffic lights and signs — a pole on the pavement, a
    /// mast arm reaching over the lanes it governs, a head over each — are props,
    /// with the manifest the package's script places them from and the
    /// `map_logic` that makes CARLA adopt them as its own lights. After
    /// `set_scene(furniture=False)`, CARLA spawns its own blueprints at the signals, which the `.xodr` then
    /// places where the IR put the bar: over the middle of the lane.
    ///
    /// The map's looks are materials that the package's script makes, and its overlays
    /// thin meshes over what they are on. A look that changes only some of a surface keeps
    /// the pictures of the rest where `textures`, a folder `fetch_textures` filled, has
    /// them. `sky` writes the map's environment for the script to give the level: without
    /// it, if it is any but the clear day a map starts with.
    ///
    /// Also writes `<name>.carla.trace.json` in `directory` — the `.xodr`'s ids, as the
    /// OpenDRIVE export's, and the actor each light and sign became — unless `trace`
    /// is false. The meshes are not traced.
    #[pyo3(signature = (
        directory,
        name = None,
        package = None,
        buildings = None,
        use_carla_materials = None,
        kerb_height = None,
        verge_width = None,
        ground_extent = None,
        furniture = None,
        carla_root = None,
        engine = None,
        sun_altitude = None,
        sun_azimuth = None,
        trace = true,
        levels = false,
        textures = None,
        sky = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_carla(
        &mut self,
        py: Python<'_>,
        directory: PathBuf,
        name: Option<&str>,
        package: Option<&str>,
        buildings: Option<&str>,
        use_carla_materials: Option<bool>,
        kerb_height: Option<f64>,
        verge_width: Option<f64>,
        ground_extent: Option<f64>,
        furniture: Option<bool>,
        carla_root: Option<String>,
        engine: Option<String>,
        sun_altitude: Option<f64>,
        sun_azimuth: Option<f64>,
        trace: bool,
        levels: bool,
        textures: Option<PathBuf>,
        sky: Option<bool>,
    ) -> PyResult<Py<PyDict>> {
        let mut config = self.carla_config(
            name,
            package,
            buildings,
            use_carla_materials,
            kerb_height,
            verge_width,
            ground_extent,
            furniture,
        )?;
        // What the package's script imports into, when the caller says now rather
        // than when running it.
        config.levels = levels;
        config.textures = textures;
        config.sky = sky;
        config.carla_root = carla_root.or_else(|| std::env::var("CARLA_ROOT").ok());
        config.engine = engine.or_else(|| std::env::var("CARLA_UNREAL_ENGINE_PATH").ok());
        if let Some(sun_altitude) = sun_altitude {
            config.sun_altitude = sun_altitude;
        }
        if let Some(sun_azimuth) = sun_azimuth {
            config.sun_azimuth = sun_azimuth;
        }
        let map = self.built.as_ref().expect("just built");
        let (written, traced) =
            roadgen_carla::write_traced(map, &directory, &config).map_err(runtime_error)?;
        let notices = told(py, roadgen_carla::notices(map, &config))?;
        if trace {
            // Named after the map, which names the `.xodr` and the `.fbx` too.
            let path = roadgen_trace::directory_sidecar(&directory, &config.map, &traced.format);
            self.write_sidecar(&traced, path)?;
        }

        let report = PyDict::new(py);
        report.set_item("descriptor", written.descriptor.to_string_lossy())?;
        report.set_item("script", written.script.to_string_lossy())?;
        report.set_item("obj", written.obj.to_string_lossy())?;
        report.set_item("fbx", written.fbx.to_string_lossy())?;
        report.set_item("xodr", written.xodr.to_string_lossy())?;
        report.set_item(
            "props",
            written.props.as_ref().map(|path| path.to_string_lossy()),
        )?;
        report.set_item(
            "furniture",
            written
                .furniture
                .as_ref()
                .map(|path| path.to_string_lossy()),
        )?;
        report.set_item(
            "map_logic",
            written
                .map_logic
                .as_ref()
                .map(|path| path.to_string_lossy()),
        )?;
        if let Some(path) = &written.sky {
            report.set_item("sky", path.to_string_lossy())?;
        }
        report.set_item("assets", written.assets)?;
        report.set_item(
            "assets_fbx",
            written
                .assets_fbx
                .iter()
                .map(|path| path.to_string_lossy())
                .collect::<Vec<_>>(),
        )?;
        report.set_item("lights", written.lights)?;
        report.set_item("signs", written.signs)?;
        report.set_item("meshes", written.meshes)?;
        report.set_item("triangles", written.triangles)?;
        // Keyed by the tag a segmentation camera reports, because that is the name
        // anybody checking this will be looking for.
        let labels = PyDict::new(py);
        for (label, count) in &written.labels {
            labels.set_item(label.as_str(), count)?;
        }
        report.set_item("labels", labels)?;
        report.set_item(
            "textures",
            written
                .textures
                .iter()
                .map(|entry| entry.path.clone())
                .collect::<Vec<_>>(),
        )?;
        report.set_item("notices", notices)?;
        Ok(report.into())
    }

    /// Writes Autoware's point-cloud map of the surface a CARLA package is built of.
    ///
    /// Autoware localizes by matching its LiDAR against a point-cloud map, and a
    /// generated map has no survey to take one from — but the meshes CARLA's level is
    /// built from are exactly what the simulated LiDAR sees. They are sampled every
    /// `spacing` metres, one point per voxel of that size, and written the way
    /// Autoware's map loader reads a divided map: a `pointcloud_map/` directory of
    /// `.pcd` cells `cell_size` metres square (a whole number, since Autoware's
    /// loader reads a cell's corner as an integer), and `pointcloud_map_metadata.yaml`
    /// beside it, in `directory` — which is the Autoware map directory, next to
    /// `lanelet2_map.osm`. Points are in the Lanelet2 map's frame (`local_x`,
    /// `local_y`, `ele`), MGRS included.
    ///
    /// The cloud is of the surface `export_carla` builds, both being of the map as it is
    /// drawn (`set_surface`, `set_scene`); `buildings`, `kerb_height`, `verge_width` and
    /// `ground_extent` are refused when they are not that. The town is in it wherever it goes, since
    /// the package's script stands props in the level too; the lights and signs are
    /// not.
    #[pyo3(signature = (
        directory,
        name = None,
        buildings = None,
        kerb_height = None,
        verge_width = None,
        ground_extent = None,
        spacing = None,
        cell_size = None,
        scope = "scene",
    ))]
    #[allow(clippy::too_many_arguments)]
    fn export_pointcloud_map(
        &mut self,
        py: Python<'_>,
        directory: PathBuf,
        name: Option<&str>,
        buildings: Option<&str>,
        kerb_height: Option<f64>,
        verge_width: Option<f64>,
        ground_extent: Option<f64>,
        spacing: Option<f64>,
        cell_size: Option<f64>,
        scope: &str,
    ) -> PyResult<Py<PyDict>> {
        let config = self.carla_config(
            name,
            None,
            buildings,
            None,
            kerb_height,
            verge_width,
            ground_extent,
            None,
        )?;
        let mut pointcloud = roadgen_carla::PointCloudConfig::default();
        if let Some(spacing) = spacing {
            pointcloud.spacing = spacing;
        }
        if let Some(cell_size) = cell_size {
            pointcloud.cell_size = cell_size;
        }
        pointcloud.road_only = match scope {
            "scene" => false,
            "road" => true,
            _ => {
                return Err(PyValueError::new_err(format!(
                    "scope is scene or road, not {scope:?}"
                )))
            }
        };
        // The exporter's own rules, raised as the caller's mistake they are.
        pointcloud
            .validate()
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let map = self.built.as_ref().expect("just built");
        let frame = roadgen_lanelet2::LocalCoordinates::for_map(map).map_err(runtime_error)?;
        let written =
            roadgen_carla::write_pointcloud_map(map, directory, &config, &pointcloud, |point| {
                frame.of(point).map(|(x, y)| [x, y, point.z])
            })
            .map_err(runtime_error)?;

        let report = PyDict::new(py);
        report.set_item("directory", written.directory.to_string_lossy())?;
        report.set_item("metadata", written.metadata.to_string_lossy())?;
        report.set_item("cells", written.cells)?;
        report.set_item("points", written.points)?;
        Ok(report.into())
    }

    /// What a CARLA package cannot carry, and what its import will get wrong quietly.
    ///
    /// Kept apart from `format_warnings` for the same reason ClipGT's and GPUDrive's
    /// are: most of these are properties of CARLA's *import*, which classifies a mesh
    /// by its name and has no way to report having classified one wrongly. Takes the
    /// same arguments as `export_carla`, so a package can be checked before it is
    /// written.
    #[pyo3(signature = (
        name = None,
        package = None,
        buildings = None,
        use_carla_materials = None,
        kerb_height = None,
        verge_width = None,
        ground_extent = None,
        furniture = None,
        sky = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn carla_warnings(
        &mut self,
        name: Option<&str>,
        package: Option<&str>,
        buildings: Option<&str>,
        use_carla_materials: Option<bool>,
        kerb_height: Option<f64>,
        verge_width: Option<f64>,
        ground_extent: Option<f64>,
        furniture: Option<bool>,
        sky: Option<bool>,
    ) -> PyResult<Vec<String>> {
        let mut config = self.carla_config(
            name,
            package,
            buildings,
            use_carla_materials,
            kerb_height,
            verge_width,
            ground_extent,
            furniture,
        )?;
        config.sky = sky;
        let map = self.built.as_ref().expect("just built");
        Ok(roadgen_carla::check(map, &config))
    }

    /// `carla_warnings`, for a program: of each its `code`, which stays the same from one
    /// version to the next, whether it is a `warning` or an `error`, the asset or the
    /// element it is `about`, if it is one's, and the `message`.
    #[pyo3(signature = (
        name = None,
        package = None,
        buildings = None,
        use_carla_materials = None,
        kerb_height = None,
        verge_width = None,
        ground_extent = None,
        furniture = None,
        sky = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn carla_notices(
        &mut self,
        py: Python<'_>,
        name: Option<&str>,
        package: Option<&str>,
        buildings: Option<&str>,
        use_carla_materials: Option<bool>,
        kerb_height: Option<f64>,
        verge_width: Option<f64>,
        ground_extent: Option<f64>,
        furniture: Option<bool>,
        sky: Option<bool>,
    ) -> PyResult<Vec<Py<PyDict>>> {
        let mut config = self.carla_config(
            name,
            package,
            buildings,
            use_carla_materials,
            kerb_height,
            verge_width,
            ground_extent,
            furniture,
        )?;
        config.sky = sky;
        let map = self.built.as_ref().expect("just built");
        told(py, roadgen_carla::notices(map, &config))
    }

    /// The GPUDrive scene as a JSON string, with the same arguments as
    /// `export_gpudrive`.
    #[pyo3(signature = (
        scenario = None,
        name = None,
        scenario_id = None,
        steps = None,
        time_step = None,
        speed = None,
        route = None,
    ))]
    #[allow(clippy::wrong_self_convention, clippy::too_many_arguments)]
    fn to_gpudrive_json(
        &mut self,
        scenario: Option<PathBuf>,
        name: Option<&str>,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
    ) -> PyResult<String> {
        let config =
            self.gpudrive_config(scenario, name, scenario_id, steps, time_step, speed, route)?;
        let map = self.built.as_ref().expect("just built");
        roadgen_gpudrive::to_json(map, &config).map_err(runtime_error)
    }

    /// The WOMD scenario as one serialized `Scenario` message, not framed as a
    /// TFRecord, with the same arguments as `export_womd`.
    #[pyo3(signature = (
        scenario_id = None,
        steps = None,
        time_step = None,
        current_time_index = None,
    ))]
    #[allow(clippy::wrong_self_convention)]
    fn to_womd_bytes<'py>(
        &mut self,
        py: Python<'py>,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        current_time_index: Option<usize>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let config = self.womd_config(scenario_id, steps, time_step, current_time_index)?;
        let map = self.built.as_ref().expect("just built");
        let bytes = roadgen_womd::to_bytes(map, &config).map_err(runtime_error)?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// The CommonRoad scenario as an XML string, with the same arguments as
    /// `export_commonroad`.
    #[pyo3(signature = (
        benchmark_id = None,
        author = None,
        affiliation = None,
        source = None,
        date = None,
        time_step = None,
        planning_problem = true,
        goal_steps = None,
        elevation = false,
        light_cycle = None,
    ))]
    #[allow(clippy::wrong_self_convention, clippy::too_many_arguments)]
    fn to_commonroad_xml(
        &mut self,
        benchmark_id: Option<&str>,
        author: Option<&str>,
        affiliation: Option<&str>,
        source: Option<&str>,
        date: Option<&str>,
        time_step: Option<f64>,
        planning_problem: bool,
        goal_steps: Option<u64>,
        elevation: bool,
        light_cycle: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<String> {
        let config = self.commonroad_config(CommonRoadArgs {
            benchmark_id,
            author,
            affiliation,
            source,
            date,
            time_step,
            planning_problem,
            goal_steps,
            elevation,
            light_cycle,
        })?;
        let map = self.built.as_ref().expect("just built");
        roadgen_commonroad::to_xml(map, &config).map_err(runtime_error)
    }

    // `&mut self` because the map builds itself on demand; the name is the one the
    // Python API exposes, so it stays as it reads from Python.
    /// The OpenDRIVE document as a string.
    #[allow(clippy::wrong_self_convention)]
    fn to_opendrive_xml(&mut self) -> PyResult<String> {
        self.ensure_built()?;
        roadgen_opendrive::to_xml(self.built.as_ref().expect("just built")).map_err(runtime_error)
    }

    /// The plain OpenStreetMap document as a string.
    #[allow(clippy::wrong_self_convention)]
    fn to_osm_xml(&mut self) -> PyResult<String> {
        self.ensure_built()?;
        roadgen_osm::to_xml(self.built.as_ref().expect("just built")).map_err(runtime_error)
    }

    /// The Lanelet2 map as OSM XML.
    #[allow(clippy::wrong_self_convention)]
    fn to_lanelet2_osm(&mut self) -> PyResult<String> {
        self.ensure_built()?;
        roadgen_lanelet2::to_osm_xml(self.built.as_ref().expect("just built"))
            .map_err(runtime_error)
    }

    /// Puts an open pit on the map: a floor `floor` metres long and wide, and
    /// `benches` benches stepped up from it to the rim, which is at `centre`'s
    /// height — the country's. `heading` turns the pit's long axis, degrees
    /// anticlockwise from `+x`.
    ///
    /// A pit is a shape of the land and lays out no road: draw the roads into it
    /// with `add_road`, any shape. `Pit.ramp()` gives the points of the usual one,
    /// a spiral down the wall. The pit belongs to the site `site`, its own name
    /// when none is given.
    #[pyo3(signature = (
        name = "pit",
        centre = (0.0, 0.0, 0.0),
        heading = 0.0,
        floor = (220.0, 140.0),
        benches = 6,
        bench_height = 12.0,
        bench_width = 10.0,
        face_angle = 70.0,
        site = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_pit(
        &mut self,
        name: &str,
        centre: (f64, f64, f64),
        heading: f64,
        floor: (f64, f64),
        benches: usize,
        bench_height: f64,
        bench_width: f64,
        face_angle: f64,
        site: Option<String>,
    ) -> PyResult<PyPit> {
        let spec = PitSpec {
            name: name.to_owned(),
            centre: point(centre),
            heading: heading.to_radians(),
            floor_length: floor.0,
            floor_width: floor.1,
            benches,
            bench_height,
            bench_width,
            face_angle,
            site,
        };
        spec.check().map_err(PyValueError::new_err)?;
        part_name(&spec.name)?;
        self.landscape_mut()?;
        self.places.pits.push(spec.clone());
        self.invalidate();
        Ok(PyPit { spec })
    }

    /// Puts a heap of broken rock on the map: a frustum `radius` metres round its
    /// toe and `height` high, its sides at `repose` degrees, standing at `centre`.
    /// `kind` is what it is a heap of — `waste_dump`, `stockpile` — and becomes its
    /// land cover's kind. `name` defaults to `kind`, so two heaps of one kind need
    /// names of their own. Returns the land cover's identifier.
    #[pyo3(signature = (kind, centre, radius, height, repose = 37.0, name = None, site = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_heap(
        &mut self,
        kind: &str,
        centre: (f64, f64, f64),
        radius: f64,
        height: f64,
        repose: f64,
        name: Option<String>,
        site: Option<String>,
    ) -> PyResult<String> {
        let spec = HeapSpec {
            name: name.unwrap_or_else(|| kind.to_owned()),
            kind: kind.to_owned(),
            centre: point(centre),
            radius,
            height,
            repose,
            site,
        };
        spec.check().map_err(PyValueError::new_err)?;
        part_name(&spec.name)?;
        self.landscape_mut()?;
        let id = land_cover_of(&spec.name);
        self.places.heaps.push(spec);
        self.invalidate();
        Ok(id)
    }

    /// Puts a pad on the map: a levelled yard inside `outline`, anticlockwise, with
    /// `buildings` on it — a built-in set of rules, `roadgen.building_presets()`,
    /// or a grammar written out — on lots along the roads beside it, kept to the
    /// pad. Returns the land cover's identifier.
    #[pyo3(signature = (outline, buildings = None, seed = 0, name = "pad", site = None))]
    fn add_pad(
        &mut self,
        outline: Vec<(f64, f64, f64)>,
        buildings: Option<&str>,
        seed: u64,
        name: &str,
        site: Option<String>,
    ) -> PyResult<String> {
        let buildings = match buildings {
            Some(text) => {
                let rules = BuildingRules::parse(text)
                    .map_err(value_error)?
                    .with_seed(seed);
                rules.compile().map_err(value_error)?;
                Some(rules)
            }
            None => None,
        };
        let spec = PadSpec {
            name: name.to_owned(),
            outline: outline.into_iter().map(point).collect(),
            buildings,
            site,
        };
        spec.check().map_err(PyValueError::new_err)?;
        part_name(&spec.name)?;
        self.landscape_mut()?;
        let id = land_cover_of(&spec.name);
        self.places.pads.push(spec);
        self.invalidate();
        Ok(id)
    }

    /// Stands a barrier along the whole of `lane`: a berm of broken rock on a haul
    /// road's shoulder (`berm`, `bund`, `windrow`), a wall (`wall`, `jersey`), a
    /// guard rail (anything else). `height` is how far its top stands above the
    /// lane. Returns the object's identifier.
    #[pyo3(signature = (lane, kind = "berm", height = 1.5))]
    fn add_barrier(&mut self, lane: &PyLaneRef, kind: &str, height: f64) -> PyResult<String> {
        if !(height.is_finite() && height > 0.0) {
            return Err(PyValueError::new_err(format!("a barrier {height} m high")));
        }
        let id = self
            .builder_mut()?
            .add_barrier(&lane.reference, kind, height)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Puts a departure from the designed surface on a road: `kind` is `rut`,
    /// `pothole`, `puddle`, `bump` or `roughness`. The footprint runs `length`
    /// metres along the road from `station`, `width` metres across, centred
    /// `offset` metres to the left of the reference line. Returns the feature's id.
    ///
    /// - `rut`: two troughs `track` apart, each `trough` wide and `depth` deep; the
    ///   width is theirs, `track + trough`, unless given.
    /// - `pothole`: a bowl `depth` deep in the footprint's ellipse, its rim made
    ///   irregular by `seed`.
    /// - `puddle`: a depression `depth` deep holding water level with the road.
    /// - `bump`: `height` high at its crest; `bump` is `bump`, `hump`, `table`,
    ///   `cushion` or `heave`, and `profile` `circular`, `parabolic`, `sinusoidal`
    ///   or `flat` (with ramps `ramp` long), the kind's own when not given.
    /// - `roughness`: ISO 8608 class `roughness_class` (`A`–`H`), from `seed`.
    #[pyo3(signature = (
        road,
        kind,
        station,
        length,
        offset = 0.0,
        width = None,
        depth = None,
        height = None,
        track = 1.8,
        trough = 0.6,
        bump = "hump",
        profile = None,
        ramp = 1.0,
        roughness_class = "C",
        seed = 0,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_surface_feature(
        &mut self,
        road: &Bound<'_, PyAny>,
        kind: &str,
        station: f64,
        length: f64,
        offset: f64,
        width: Option<f64>,
        depth: Option<f64>,
        height: Option<f64>,
        track: f64,
        trough: f64,
        bump: &str,
        profile: Option<&str>,
        ramp: f64,
        roughness_class: &str,
        seed: u64,
    ) -> PyResult<String> {
        use roadgen_core::surface::{BumpKind, BumpProfile, RoughnessClass, SurfaceFeatureKind};
        let road =
            match road.extract::<PyRef<'_, PyRoad>>() {
                Ok(road) => road.id.clone(),
                Err(_) => RoadId::parse_printed(road.extract::<String>().map_err(|_| {
                    PyValueError::new_err("a road is a Road or a road's identifier")
                })?),
            };
        let kind = match kind.to_ascii_lowercase().as_str() {
            "rut" | "ruts" | "rutting" => SurfaceFeatureKind::Rut {
                depth: depth.unwrap_or(0.025),
                track,
                trough,
                path: None,
            },
            "pothole" => SurfaceFeatureKind::Pothole {
                depth: depth.unwrap_or(0.05),
                seed,
            },
            "puddle" => SurfaceFeatureKind::Puddle {
                depth: depth.unwrap_or(0.02),
            },
            "bump" | "hump" => {
                let bump = BumpKind::parse(bump)
                    .ok_or_else(|| PyValueError::new_err(format!("no such bump: {bump}")))?;
                let profile = match profile {
                    None => bump.default_profile(),
                    Some(name) => BumpProfile::parse(name, ramp)
                        .ok_or_else(|| PyValueError::new_err(format!("no such profile: {name}")))?,
                };
                SurfaceFeatureKind::Bump {
                    kind: bump,
                    height: height.unwrap_or(0.075),
                    profile,
                }
            }
            "roughness" | "rough" => SurfaceFeatureKind::Roughness {
                class: RoughnessClass::parse(roughness_class).ok_or_else(|| {
                    PyValueError::new_err(format!(
                        "ISO 8608 has classes A to H, not {roughness_class}"
                    ))
                })?,
                seed,
            },
            other => {
                return Err(PyValueError::new_err(format!(
                    "no such surface feature: {other}"
                )))
            }
        };
        let width = match kind {
            SurfaceFeatureKind::Rut { track, trough, .. } => width.unwrap_or(track + trough),
            _ => width.ok_or_else(|| {
                PyValueError::new_err(format!("a {} needs a width", kind.as_str()))
            })?,
        };
        let id = self
            .builder_mut()?
            .add_surface_feature(&road, station, length, offset, width, kind)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Wears ruts into `lane` along a path in the lane's own coordinates: `path`
    /// is `[(station, offset), ...]`, the offset metres to the left of the lane's
    /// middle, joined smoothly (a monotone cubic), and free to leave the lane —
    /// a truck cutting a bend, a lane change worn in. The troughs are `track`
    /// apart and `trough` wide across the path, and `depth` deep. Returns the id.
    #[pyo3(signature = (lane, path, depth = 0.025, track = 1.8, trough = 0.6))]
    fn add_rut_along(
        &mut self,
        lane: &PyLaneRef,
        path: Vec<(f64, f64)>,
        depth: f64,
        track: f64,
        trough: f64,
    ) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_rut_along(&lane.reference, path, depth, track, trough)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Every surface feature as `(id, road, kind, station, length, offset, width)`.
    fn surface_features(&mut self) -> PyResult<Vec<SurfaceFeatureRow>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map
            .surface_features
            .iter()
            .map(|f| {
                (
                    f.id.to_string(),
                    f.road.to_string(),
                    f.kind.as_str().to_owned(),
                    f.station,
                    f.length,
                    f.offset,
                    f.width,
                )
            })
            .collect())
    }

    /// How far a road's surface stands above its design at `(station, offset)`,
    /// metres, every feature there summed; and how deep water stands on it.
    fn surface_displacement(
        &mut self,
        road: String,
        station: f64,
        offset: f64,
    ) -> PyResult<(f64, f64)> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let relief = roadgen_core::surface::Relief::of(map, &RoadId::parse_printed(&road));
        Ok((
            relief.displacement(station, offset),
            relief.water_depth(station, offset),
        ))
    }

    /// Puts a bridge under stretches of road: `spans` is `[(road, from, to), ...]`,
    /// several side by side sharing one deck. `form` is `bridge`, `viaduct` or
    /// `overpass`; its abutments and piers are laid out when the map is built,
    /// off every road below.
    #[pyo3(signature = (
        spans,
        form = "bridge",
        material = "concrete",
        deck_depth = None,
        pier_spacing = 40.0,
        name = None,
    ))]
    fn add_bridge(
        &mut self,
        spans: Vec<(String, f64, f64)>,
        form: &str,
        material: &str,
        deck_depth: Option<f64>,
        pier_spacing: f64,
        name: Option<String>,
    ) -> PyResult<()> {
        let spec = highway::bridge_spec(form, material, deck_depth, pier_spacing, name)?;
        self.builder_mut()?
            .add_bridge(highway::spans(spans), spec)
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// Puts a tunnel round stretches of road: `form` is `bored`, `cut_and_cover`
    /// or `underpass`. Twin bores are two tunnels.
    #[pyo3(signature = (
        spans,
        form = "bored",
        clear_height = 5.0,
        lining = 0.6,
        lighting = true,
        name = None,
    ))]
    fn add_tunnel(
        &mut self,
        spans: Vec<(String, f64, f64)>,
        form: &str,
        clear_height: f64,
        lining: f64,
        lighting: bool,
        name: Option<String>,
    ) -> PyResult<()> {
        let spec = highway::tunnel_spec(form, clear_height, lining, lighting, name)?;
        self.builder_mut()?
            .add_tunnel(highway::spans(spans), spec)
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// Gathers junctions and roads into one interchange. The movements through its
    /// junctions, and the structures its roads are on, are added when it is built.
    #[pyo3(signature = (name, kind, junctions, roads = Vec::new()))]
    fn add_interchange(
        &mut self,
        name: String,
        kind: String,
        junctions: Vec<String>,
        roads: Vec<String>,
    ) -> PyResult<String> {
        let id = self
            .builder_mut()?
            .add_interchange(
                name,
                kind,
                junctions.iter().map(JunctionId::parse_printed).collect(),
                roads.iter().map(RoadId::parse_printed).collect(),
            )
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }

    /// Swells the land along `crest` — one point for a round hill — `height`
    /// metres over the country and `width` from foot to foot.
    #[pyo3(signature = (crest, width, height, name = "hill"))]
    fn add_hill(
        &mut self,
        crest: Vec<(f64, f64, f64)>,
        width: f64,
        height: f64,
        name: &str,
    ) -> PyResult<()> {
        let spec = environment::HillSpec {
            name: name.to_owned(),
            crest: crest.into_iter().map(point).collect(),
            width,
            height,
        };
        spec.check().map_err(PyValueError::new_err)?;
        self.landscape_mut()?;
        self.places.hills.push(spec);
        self.invalidate();
        Ok(())
    }

    /// Cuts a river into the land down `centre`, at its banks' height: `width`
    /// from bank top to bank top, `depth` deep, the banks running out `bank_slope`
    /// metres for each metre they fall. Returns the land cover's identifier.
    #[pyo3(signature = (centre, width, depth, bank_slope = 2.0, name = "river", site = None))]
    fn add_river(
        &mut self,
        centre: Vec<(f64, f64, f64)>,
        width: f64,
        depth: f64,
        bank_slope: f64,
        name: &str,
        site: Option<String>,
    ) -> PyResult<String> {
        let spec = environment::RiverSpec {
            name: name.to_owned(),
            centre: centre.into_iter().map(point).collect(),
            width,
            depth,
            bank_slope,
            site,
        };
        spec.check().map_err(PyValueError::new_err)?;
        part_name(&spec.name)?;
        self.landscape_mut()?;
        let id = land_cover_of(&spec.name);
        self.places.rivers.push(spec);
        self.invalidate();
        Ok(id)
    }

    /// A motorway corridor along `centre`, designed for `design_speed` km/h:
    /// `profile` is its vertical alignment as `[(station, height), ...]`, `lanes`
    /// the driving lanes each way. `elevated` and `sunken` are centre-line
    /// stretches lifted onto a viaduct or dropped into a cut-and-cover tunnel.
    /// `shared_deck` puts both carriageways on one deck wherever both are on a
    /// bridge or a viaduct over the same stretch — the elevated stretches and the
    /// bridges the land asks for — with its piers down the median; otherwise each
    /// carriageway has a deck of its own. `urban`, `"elevated"` or `"sunken"`,
    /// has the corridor find the stretches through the town itself — those near
    /// the streets on the map now and the pads with buildings, with the climb or
    /// descent at its grade either side — and lift or drop them as well as any
    /// given by hand; streets added after the corridor are not seen.
    /// Nothing goes on the map until its `plan()` is added with `add_plan`.
    #[pyo3(signature = (
        name,
        centre,
        design_speed = 100.0,
        profile = None,
        lanes = 2,
        structures = "auto",
        elevated = None,
        elevated_height = 9.0,
        sunken = None,
        sunken_depth = 10.0,
        end_transition = None,
        shared_deck = false,
        urban = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_corridor(
        &mut self,
        name: String,
        centre: Vec<(f64, f64, f64)>,
        design_speed: f64,
        profile: Option<Vec<(f64, f64)>>,
        lanes: usize,
        structures: &str,
        elevated: Option<Vec<(f64, f64)>>,
        elevated_height: f64,
        sunken: Option<Vec<(f64, f64)>>,
        sunken_depth: f64,
        end_transition: Option<f64>,
        shared_deck: bool,
        urban: Option<&str>,
    ) -> PyResult<highway::PyCorridor> {
        let spec = highway::corridor(
            name,
            centre,
            design_speed,
            profile,
            lanes,
            structures,
            elevated,
            elevated_height,
            sunken,
            sunken_depth,
            end_transition,
            shared_deck,
            urban,
        )?;
        let places = self.places.clone();
        let builder = self.builder_mut()?;
        let handedness = builder.metadata().handedness;
        let town = if spec.urban.is_some() {
            environment::Town::of(builder, &places)
        } else {
            environment::Town::default()
        };
        Ok(highway::PyCorridor {
            spec,
            handedness,
            town,
        })
    }

    /// Puts a corridor's plan on the map: its roads, junctions, movements,
    /// signals, structures and interchanges. Returns the roads' identifiers.
    fn add_plan(&mut self, plan: &highway::PyCorridorPlan) -> PyResult<Vec<String>> {
        if self
            .places
            .corridors
            .iter()
            .any(|corridor| corridor.key() == plan.spec.key())
        {
            return Err(PyValueError::new_err(format!(
                "a corridor named {:?} is on the map already",
                plan.spec.name
            )));
        }
        let mut places = self.places.clone();
        let builder = self.landscape_mut()?;
        // Applied to copies, so a plan that fails half way leaves the map as it was.
        let mut trial = builder.clone();
        let ids = plan
            .plan
            .apply(&mut trial, &mut places)
            .map_err(PyValueError::new_err)?;
        *builder = trial;
        places.corridors.push(plan.spec.clone());
        self.places = places;
        self.invalidate();
        Ok(ids.into_iter().map(|id| id.to_string()).collect())
    }

    /// Where generating the map's places last departed from a rule: a structure
    /// that could not be laid out, a crossing with too little clearance.
    fn generation_notes(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(self.notes.clone())
    }

    /// Identifiers of every bridge and tunnel.
    fn structure_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map.structures.iter().map(|s| s.id.to_string()).collect())
    }

    /// A bridge or tunnel as a dict: `name`, `kind`, `form`, `carries`, `outline`,
    /// and a bridge's `supports` or a tunnel's `portals`.
    fn structure<'py>(
        &mut self,
        py: Python<'py>,
        structure: String,
    ) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .structures
            .get(&roadgen_core::id::StructureId::parse_printed(&structure))
            .ok_or_else(|| PyValueError::new_err(format!("no such structure: {structure}")))?;
        highway::structure(py, entry)
    }

    /// Every place one road passes over another, or over water, and by what.
    fn grade_separations<'py>(&mut self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        self.ensure_built()?;
        highway::separations(py, self.built.as_ref().expect("just built"))
    }

    /// Identifiers of every interchange.
    fn interchange_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map.interchanges.iter().map(|i| i.id.to_string()).collect())
    }

    /// An interchange as `{"name", "kind", "junctions", "roads", "structures"}`.
    fn interchange<'py>(
        &mut self,
        py: Python<'py>,
        interchange: String,
    ) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .interchanges
            .get(&roadgen_core::id::InterchangeId::parse_printed(
                &interchange,
            ))
            .ok_or_else(|| PyValueError::new_err(format!("no such interchange: {interchange}")))?;
        let out = PyDict::new(py);
        out.set_item("name", entry.name.clone())?;
        out.set_item("kind", entry.kind.clone())?;
        out.set_item(
            "junctions",
            entry
                .junctions
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>(),
        )?;
        out.set_item(
            "roads",
            entry
                .roads
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>(),
        )?;
        out.set_item(
            "structures",
            entry
                .structures
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>(),
        )?;
        Ok(out)
    }

    /// What part a road plays in the network: `motorway`, `slip_road`, ...
    fn road_form(&mut self, road: String) -> PyResult<String> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .road(&RoadId::parse_printed(&road))
            .ok_or_else(|| PyValueError::new_err(format!("no such road: {road}")))?;
        Ok(entry.form.as_str().to_owned())
    }

    /// The stretches of a road on a bridge or in a tunnel, as `(from, to, structure)`.
    fn road_structures(&mut self, road: String) -> PyResult<Vec<(f64, f64, String)>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .road(&RoadId::parse_printed(&road))
            .ok_or_else(|| PyValueError::new_err(format!("no such road: {road}")))?;
        Ok(entry
            .structure
            .spans()
            .iter()
            .map(|span| (span.from, span.to, span.structure.to_string()))
            .collect())
    }

    /// Identifiers of every site: the places made of several features.
    fn site_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map.sites.iter().map(|site| site.id.to_string()).collect())
    }

    /// A site as `{"name", "kind", "land_covers", "surfaces", "roads"}`.
    fn site<'py>(&mut self, py: Python<'py>, site: String) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .sites
            .get(&SiteId::parse_printed(&site))
            .ok_or_else(|| PyValueError::new_err(format!("no such site: {site}")))?;
        let result = PyDict::new(py);
        result.set_item("name", entry.name.clone())?;
        result.set_item("kind", entry.kind.clone())?;
        let names = |ids: &mut dyn Iterator<Item = String>| ids.collect::<Vec<_>>();
        result.set_item(
            "land_covers",
            names(&mut entry.land_covers.iter().map(ToString::to_string)),
        )?;
        result.set_item(
            "surfaces",
            names(&mut entry.surfaces.iter().map(ToString::to_string)),
        )?;
        result.set_item(
            "roads",
            names(&mut entry.roads.iter().map(ToString::to_string)),
        )?;
        Ok(result)
    }

    /// Identifiers of every TIN surface of the terrain.
    fn tin_surface_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map
            .tin_surfaces
            .iter()
            .map(|surface| surface.id.to_string())
            .collect())
    }

    /// A TIN surface's geometry: its nodes, and its triangles as three node indices
    /// each, anticlockwise seen from above.
    #[allow(clippy::type_complexity)]
    fn tin_mesh(
        &mut self,
        surface: String,
    ) -> PyResult<(Vec<(f64, f64, f64)>, Vec<(u32, u32, u32)>)> {
        let entry = self.find_surface(&surface)?;
        Ok((
            entry.tin.nodes().iter().map(|p| (p.x, p.y, p.z)).collect(),
            entry
                .tin
                .triangles()
                .iter()
                .map(|t| (t[0], t[1], t[2]))
                .collect(),
        ))
    }

    /// The breaklines of a TIN surface, as `(id, kind, points)`.
    #[allow(clippy::type_complexity)]
    fn tin_breaklines(
        &mut self,
        surface: String,
    ) -> PyResult<Vec<(String, String, Vec<(f64, f64, f64)>)>> {
        let ids = self.find_surface(&surface)?.breaklines.clone();
        let map = self.built.as_ref().expect("just built");
        Ok(ids
            .iter()
            .filter_map(|id| map.tin_breaklines.get(id))
            .map(|line| {
                (
                    line.id.to_string(),
                    line.kind.clone(),
                    line.line.points().iter().map(|p| (p.x, p.y, p.z)).collect(),
                )
            })
            .collect())
    }

    /// The land's height at `(x, y)`, read off the first TIN surface over it.
    fn terrain_height(&mut self, x: f64, y: f64) -> PyResult<Option<f64>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map
            .tin_surfaces
            .iter()
            .find_map(|surface| surface.tin.locator().height_at(x, y)))
    }

    /// Identifiers of every land cover.
    fn land_cover_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        Ok(map
            .land_covers
            .iter()
            .map(|cover| cover.id.to_string())
            .collect())
    }

    /// A land cover as `{"kind", "site", "draped_on", "outline"}`.
    fn land_cover<'py>(&mut self, py: Python<'py>, cover: String) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .land_covers
            .get(&LandCoverId::parse_printed(&cover))
            .ok_or_else(|| PyValueError::new_err(format!("no such land cover: {cover}")))?;
        let result = PyDict::new(py);
        result.set_item("kind", entry.kind.clone())?;
        result.set_item("site", entry.site.as_ref().map(ToString::to_string))?;
        result.set_item(
            "draped_on",
            entry.draped_on.as_ref().map(ToString::to_string),
        )?;
        result.set_item(
            "outline",
            entry
                .area
                .points()
                .iter()
                .map(|p| (p.x, p.y, p.z))
                .collect::<Vec<_>>(),
        )?;
        Ok(result)
    }

    /// A road's pavement as `(station, surface)` pairs, each holding to the next;
    /// empty when nobody said.
    fn road_pavement(&mut self, road: String) -> PyResult<Vec<(f64, String)>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let entry = map
            .road(&RoadId::parse_printed(&road))
            .ok_or_else(|| PyValueError::new_err(format!("no such road: {road}")))?;
        Ok(entry
            .pavement
            .spans()
            .iter()
            .map(|&(station, pavement)| (station, pavement.surface_str().to_owned()))
            .collect())
    }

    /// Identifiers of every road, including generated junction connectors.
    fn road_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(self
            .built
            .as_ref()
            .expect("just built")
            .roads
            .iter()
            .map(|road| road.id.to_string())
            .collect())
    }

    /// What stands along the roads and is painted across them, as the map has it: `id`,
    /// `kind`, the `code` of a sign, the `lanes` it is for, and its `lines`: one point,
    /// one line, or the two edges of a crosswalk.
    fn objects<'py>(&mut self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let sampling = map.metadata.sampling;
        let line = |curve: &roadgen_core::geometry::Curve3| -> PyResult<Vec<(f64, f64, f64)>> {
            let line = curve.to_polyline(sampling).map_err(value_error)?;
            Ok(line.points().iter().map(|p| (p.x, p.y, p.z)).collect())
        };
        map.objects
            .iter()
            .map(|object| {
                let lines = match &object.geometry {
                    ObjectGeometry::Point(p) => vec![vec![(p.x, p.y, p.z)]],
                    ObjectGeometry::Line(curve) => vec![line(curve)?],
                    ObjectGeometry::Band { left, right } => vec![line(left)?, line(right)?],
                };
                let (kind, code) = match &object.kind {
                    MapObjectKind::TrafficLight { .. } => ("traffic_light", None),
                    MapObjectKind::TrafficSign { code } => ("traffic_sign", Some(code.as_str())),
                    MapObjectKind::StopLine => ("stop_line", None),
                    MapObjectKind::Crosswalk => ("crosswalk", None),
                    MapObjectKind::Barrier { .. } => ("barrier", None),
                };
                let lanes: Vec<String> = object.lanes.iter().map(|l| l.to_string()).collect();
                let held = PyDict::new(py);
                held.set_item("id", object.id.to_string())?;
                held.set_item("kind", kind)?;
                held.set_item("code", code)?;
                held.set_item("lanes", lanes)?;
                held.set_item("lines", lines)?;
                if let MapObjectKind::TrafficLight { head } = &object.kind {
                    held.set_item("height", head.height)?;
                }
                Ok(held)
            })
            .collect()
    }

    /// Identifiers of every lane.
    fn lane_ids(&mut self) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(self
            .built
            .as_ref()
            .expect("just built")
            .lanes
            .iter()
            .map(|lane| lane.id.to_string())
            .collect())
    }

    /// Every movement in the map, as `(from_lane_id, to_lane_id)` pairs.
    fn connections(&mut self) -> PyResult<Vec<(String, String)>> {
        self.ensure_built()?;
        Ok(self
            .built
            .as_ref()
            .expect("just built")
            .connections
            .iter()
            .map(|connection| {
                (
                    connection.from.lane.to_string(),
                    connection.to.lane.to_string(),
                )
            })
            .collect())
    }

    /// Lanes reachable in one step from the given lane.
    fn successors(&mut self, lane: String) -> PyResult<Vec<String>> {
        self.ensure_built()?;
        Ok(self
            .built
            .as_ref()
            .expect("just built")
            .successors(&LaneId::from_raw(lane))
            .into_iter()
            .map(|lane| lane.to_string())
            .collect())
    }

    /// The ID of the road a lane is of.
    fn lane_road(&mut self, lane: &str) -> PyResult<String> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        map.lane(&LaneId::parse_printed(lane))
            .map(|held| held.road.to_string())
            .ok_or_else(|| PyValueError::new_err(format!("no such lane: {lane}")))
    }

    /// What a lane is for: `driving`, `shoulder`, `sidewalk`, ...
    fn lane_type(&mut self, lane: &str) -> PyResult<String> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        map.lane(&LaneId::parse_printed(lane))
            .map(|held| held.lane_type.as_str().to_owned())
            .ok_or_else(|| PyValueError::new_err(format!("no such lane: {lane}")))
    }

    /// The ID of the junction a road is a way through, or `None` for any other road.
    fn road_junction(&mut self, road: &str) -> PyResult<Option<String>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        map.road(&RoadId::parse_printed(road))
            .map(|held| held.junction.as_ref().map(ToString::to_string))
            .ok_or_else(|| PyValueError::new_err(format!("no such road: {road}")))
    }

    /// The vertices of a lane's two edges, `(left, right)`, in travel order.
    #[allow(clippy::type_complexity)]
    fn lane_boundaries(
        &mut self,
        lane: String,
    ) -> PyResult<(Vec<(f64, f64, f64)>, Vec<(f64, f64, f64)>)> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let sampling = map.metadata.sampling;
        let lane = map
            .lane(&LaneId::from_raw(lane.clone()))
            .ok_or_else(|| PyValueError::new_err(format!("no such lane: {lane}")))?;
        let travel = lane.travel_geometry(sampling).map_err(value_error)?;
        let edge = |curve: &roadgen_core::geometry::Curve3| -> PyResult<Vec<(f64, f64, f64)>> {
            let line = curve.to_polyline(sampling).map_err(value_error)?;
            Ok(line.points().iter().map(|p| (p.x, p.y, p.z)).collect())
        };
        Ok((edge(&travel.left)?, edge(&travel.right)?))
    }

    /// A road's reference line, as `(station, point)` pairs: what `elevation` and the
    /// stations of a width are measured along.
    #[allow(clippy::type_complexity)]
    fn reference_line(&mut self, road: String) -> PyResult<Vec<(f64, (f64, f64, f64))>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let road = map
            .road(&RoadId::parse_printed(&road))
            .ok_or_else(|| PyValueError::new_err(format!("no such road: {road}")))?;
        let samples = road
            .reference_line
            .samples(map.metadata.sampling)
            .map_err(value_error)?;
        Ok(samples
            .iter()
            .map(|s| (s.station, (s.point.x, s.point.y, s.point.z)))
            .collect())
    }

    /// The vertices of a lane's centreline, in travel order.
    fn lane_centerline(&mut self, lane: String) -> PyResult<Vec<(f64, f64, f64)>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let lane = map
            .lane(&LaneId::from_raw(lane.clone()))
            .ok_or_else(|| PyValueError::new_err(format!("no such lane: {lane}")))?;
        let travel = lane
            .travel_geometry(map.metadata.sampling)
            .map_err(value_error)?;
        Ok(travel
            .centerline
            .to_polyline(map.metadata.sampling)
            .map_err(value_error)?
            .points()
            .iter()
            .map(|point| (point.x, point.y, point.z))
            .collect())
    }

    fn __repr__(&self) -> String {
        format!(
            "Map(name={:?}, projection={:?}, handedness={:?})",
            self.source.metadata().name,
            self.source.metadata().projection.as_str(),
            self.source.metadata().handedness.as_str()
        )
    }
}

impl PyMap {
    fn approaches(&mut self) -> PyResult<Approaches> {
        self.ensure_built()?;
        Approaches::of(self.built.as_ref().expect("just built")).map_err(value_error)
    }

    fn invalidate(&mut self) {
        self.built = None;
        self.fingerprint = None;
        self.redraw();
    }

    /// What the scene is generated from has changed, whether the map has or not.
    fn redraw(&mut self) {
        self.scene = None;
        self.surface_revision = next_revision();
        self.revision = self.surface_revision;
    }

    /// The builder, for a method that would add to the map — which a map read from
    /// a file has no builder to add to.
    fn builder_mut(&mut self) -> PyResult<&mut MapBuilder> {
        match &mut self.source {
            Source::Built(builder) => Ok(Arc::make_mut(builder)),
            Source::Read { .. } => Err(PyValueError::new_err(AS_READ)),
        }
    }

    /// Refuses to have land generated on a map that was read with the land there is.
    fn without_land(&self) -> PyResult<()> {
        if (self.city.as_ref()).is_some_and(|city| city.surroundings.has_land()) {
            return Err(PyValueError::new_err(
                "this map has the land of the city model it was read from, and a map states \
                 its land once: read it with terrain=False to have the land generated",
            ));
        }
        Ok(())
    }

    /// The builder, for a method that shapes the land.
    fn landscape_mut(&mut self) -> PyResult<&mut MapBuilder> {
        self.without_land()?;
        self.builder_mut()
    }

    /// The builder, for a method that asks what the map was asked to be.
    fn builder(&self) -> PyResult<&MapBuilder> {
        match &self.source {
            Source::Built(builder) => Ok(builder),
            Source::Read { .. } => Err(PyValueError::new_err(AS_READ)),
        }
    }

    fn find_building(&mut self, building: &str) -> PyResult<&roadgen_core::Building> {
        self.ensure_built()?;
        let id = BuildingId::parse_printed(building);
        self.built
            .as_ref()
            .expect("just built")
            .building(&id)
            .ok_or_else(|| PyValueError::new_err(format!("no such building: {building}")))
    }

    fn find_part(&mut self, part: &str) -> PyResult<&roadgen_core::BuildingPart> {
        self.ensure_built()?;
        let id = BuildingPartId::parse_printed(part);
        self.built
            .as_ref()
            .expect("just built")
            .building_part(&id)
            .ok_or_else(|| PyValueError::new_err(format!("no such building part: {part}")))
    }

    fn find_surface(&mut self, surface: &str) -> PyResult<&roadgen_core::TinSurface> {
        self.ensure_built()?;
        self.built
            .as_ref()
            .expect("just built")
            .tin_surfaces
            .get(&TinSurfaceId::parse_printed(surface))
            .ok_or_else(|| PyValueError::new_err(format!("no such TIN surface: {surface}")))
    }

    fn build(&self) -> PyResult<UnvalidatedMap> {
        Ok(self.generate()?.0)
    }

    /// The map built and generated, and what generating it came to.
    fn generate(&self) -> PyResult<(UnvalidatedMap, Vec<String>)> {
        let mut notes = Vec::new();
        let mut map = match (&self.source, &self.city) {
            (Source::Built(builder), Some(city)) => {
                let make = || city.surroundings.make((**builder).clone());
                let (map, decided) = self.kept.time("roads", make).map_err(value_error)?;
                notes = decided;
                map
            }
            (Source::Built(builder), None) => self
                .kept
                .time("roads", || (**builder).clone().finish())
                .map_err(value_error)?,
            (Source::Read { map, .. }, _) => (**map).clone(),
        };
        map.as_map_mut().scene = self.drawing.clone();
        // After the roads and before validation, which is the only moment buildings
        // can be generated: a lot is measured against generated geometry, and
        // validation has something to say about what comes out.
        let places = environment::Places {
            town: self.buildings.clone(),
            ground: self.land.as_ref().map(|(ground, _)| ground.clone()),
            seed: self.land.as_ref().map_or(0, |&(_, seed)| seed),
            ..self.places.clone()
        };
        if places != environment::Places::default() {
            let places = environment::Places {
                fixed_ground: self.drawing.surface.ground_fixed,
                ..places
            };
            let generate = || environment::generate_with(&mut map, &places, &self.kept);
            let places = self.kept.time("places", generate).map_err(value_error)?;
            notes.extend(places.notes);
        }
        Ok((map, notes))
    }

    /// Writes `trace` to `path`, beside or inside what the export wrote.
    ///
    /// Every export does this unless told not to: the ids a format assigns can only be
    /// recorded while it assigns them, and a trace not written then cannot be written
    /// later without building the same map again.
    fn write_sidecar(&mut self, trace: &roadgen_core::trace::Trace, path: PathBuf) -> PyResult<()> {
        let map = self.built.as_ref().expect("just built");
        let fingerprint = self
            .fingerprint
            .get_or_insert_with(|| roadgen_trace::IrCatalog::of(map).fingerprint());
        roadgen_trace::write_trace_with(trace, fingerprint, path).map_err(runtime_error)
    }

    fn ensure_built(&mut self) -> PyResult<()> {
        if self.built.is_none() {
            let (map, notes) = self.generate()?;
            self.notes = notes;
            let valid = self.kept.time("validation", || map.validate());
            self.built = Some(Arc::new(valid.map_err(value_error)?));
        }
        Ok(())
    }

    /// The clip configuration the ClipGT methods share: the map's own defaults, the
    /// scenario file over them, and the arguments over that.
    fn clipgt_config(
        &mut self,
        scenario: Option<PathBuf>,
        clip_id: Option<&str>,
        frame_rate: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
    ) -> PyResult<roadgen_clipgt::ClipConfig> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut config = roadgen_clipgt::ClipConfig::for_map(map);
        if let Some(path) = scenario {
            config = config.with_scenario_file(path).map_err(value_error)?;
        }
        if let Some(id) = clip_id {
            config.clip_id = id.to_owned();
        }
        if let Some(frame_rate) = frame_rate {
            config.frame_rate = frame_rate;
        }
        if let Some(speed) = speed {
            config.speed = speed;
        }
        if let Some(route) = route {
            config = config.with_route(route.iter().map(LaneId::parse_printed).collect());
        }
        Ok(config)
    }

    /// The CARLA package configuration, with everything the caller left out taken
    /// from the map.
    #[allow(clippy::too_many_arguments)]
    fn carla_config(
        &mut self,
        name: Option<&str>,
        package: Option<&str>,
        buildings: Option<&str>,
        use_carla_materials: Option<bool>,
        kerb_height: Option<f64>,
        verge_width: Option<f64>,
        ground_extent: Option<f64>,
        furniture: Option<bool>,
    ) -> PyResult<roadgen_carla::PackageConfig> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut config = match name {
            Some(name) => roadgen_carla::PackageConfig::new(name),
            None => roadgen_carla::PackageConfig::for_map(map),
        };
        config.assets = self.asset_root.clone();
        if let Some(package) = package {
            config = config.with_package(package);
        }
        if let Some(buildings) = buildings {
            let placement = placement(buildings)?;
            if placement.is_some() != self.drawing.buildings {
                return Err(drawn_otherwise("buildings", placement.is_some()));
            }
            config.buildings = placement.unwrap_or(config.buildings);
        }
        if let Some(use_carla_materials) = use_carla_materials {
            config.use_carla_materials = use_carla_materials;
        }
        let surface = &self.drawing.surface;
        for (name, asked, held) in [
            ("kerb_height", kerb_height, surface.kerb_height),
            ("verge_width", verge_width, surface.verge_width),
            ("ground_extent", ground_extent, surface.ground_extent),
        ] {
            if let Some(asked) = asked.filter(|&asked| asked != held) {
                return Err(otherwise("set_surface", name, asked, held));
            }
        }
        if let Some(asked) = furniture.filter(|&asked| asked != self.drawing.furniture) {
            return Err(drawn_otherwise("furniture", asked));
        }
        Ok(config)
    }

    /// The scene configuration the GPUDrive methods share: the map's own defaults, the
    /// scenario file over them, and the arguments over that.
    #[allow(clippy::too_many_arguments)]
    fn gpudrive_config(
        &mut self,
        scenario: Option<PathBuf>,
        name: Option<&str>,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        speed: Option<f64>,
        route: Option<Vec<String>>,
    ) -> PyResult<roadgen_gpudrive::SceneConfig> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut config = roadgen_gpudrive::SceneConfig::for_map(map);
        if let Some(path) = scenario {
            config = config.with_scenario_file(path).map_err(value_error)?;
        }
        if let Some(name) = name {
            config.name = name.to_owned();
        }
        if let Some(scenario_id) = scenario_id {
            config.scenario_id = scenario_id.to_owned();
        }
        if let Some(steps) = steps {
            config.steps = steps;
        }
        if let Some(time_step) = time_step {
            config.time_step = time_step;
        }
        // Both nudge the scene's own vehicle, which the exporter knows how to find.
        if let Some(speed) = speed {
            config.sdc_mut().speed = speed;
        }
        if let Some(route) = route {
            config.sdc_mut().route = Some(roadgen_gpudrive::Route::Lanes(
                route.iter().map(LaneId::parse_printed).collect(),
            ));
        }
        Ok(config)
    }

    /// The scenario configuration the CommonRoad methods share: the map's own
    /// defaults and the arguments over them.
    fn commonroad_config(
        &mut self,
        args: CommonRoadArgs<'_, '_>,
    ) -> PyResult<roadgen_commonroad::ScenarioConfig> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut config = roadgen_commonroad::ScenarioConfig::for_map(map);
        if let Some(id) = args.benchmark_id {
            config.benchmark_id = id.to_owned();
        }
        if let Some(author) = args.author {
            config.author = author.to_owned();
        }
        if let Some(affiliation) = args.affiliation {
            config.affiliation = affiliation.to_owned();
        }
        if let Some(source) = args.source {
            config.source = source.to_owned();
        }
        if let Some(date) = args.date {
            config.date = Some(date.to_owned());
        }
        if let Some(time_step) = args.time_step {
            config.time_step = time_step;
        }
        config.planning_problem = args.planning_problem;
        config.goal_steps = args.goal_steps;
        config.elevation = args.elevation;
        config.light_cycle = args.light_cycle.map(light_cycle_arg).transpose()?;
        Ok(config)
    }

    /// The scenario configuration the WOMD methods share: the map's own defaults and
    /// the arguments over them.
    fn womd_config(
        &mut self,
        scenario_id: Option<&str>,
        steps: Option<usize>,
        time_step: Option<f64>,
        current_time_index: Option<usize>,
    ) -> PyResult<roadgen_womd::ScenarioConfig> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let mut config = roadgen_womd::ScenarioConfig::for_map(map);
        if let Some(scenario_id) = scenario_id {
            config.scenario_id = scenario_id.to_owned();
        }
        if let Some(steps) = steps {
            config.steps = steps;
        }
        if let Some(time_step) = time_step {
            config.time_step = time_step;
        }
        if let Some(index) = current_time_index {
            config.current_time_index = index;
        }
        Ok(config)
    }
}

/// The arguments the CommonRoad methods take, gathered so that each method passes
/// them on in one piece.
struct CommonRoadArgs<'a, 'py> {
    benchmark_id: Option<&'a str>,
    author: Option<&'a str>,
    affiliation: Option<&'a str>,
    source: Option<&'a str>,
    date: Option<&'a str>,
    time_step: Option<f64>,
    planning_problem: bool,
    goal_steps: Option<u64>,
    elevation: bool,
    /// As Python passed it; [`light_cycle_arg`] reads it.
    light_cycle: Option<&'a Bound<'py, PyAny>>,
}

impl Default for CommonRoadArgs<'_, '_> {
    fn default() -> Self {
        CommonRoadArgs {
            benchmark_id: None,
            author: None,
            affiliation: None,
            source: None,
            date: None,
            time_step: None,
            planning_problem: true,
            goal_steps: None,
            elevation: false,
            light_cycle: None,
        }
    }
}

/// A `light_cycle` argument: `"default"` or `True` for the default cycle, or a
/// sequence of `(colour, seconds)`.
fn light_cycle_arg(
    value: &Bound<'_, PyAny>,
) -> PyResult<Vec<(roadgen_commonroad::LightPhase, f64)>> {
    let default = value.extract::<bool>().ok() == Some(true)
        || value.extract::<String>().ok().as_deref() == Some("default");
    if default {
        return Ok(roadgen_commonroad::DEFAULT_LIGHT_CYCLE.to_vec());
    }
    if value.extract::<bool>().is_ok() || value.extract::<String>().is_ok() {
        return Err(PyValueError::new_err(format!(
            "light_cycle is \"default\" or a list of (colour, seconds), not {value}; \
             leave it out for dark lights"
        )));
    }
    let phases: Vec<(String, f64)> = value.extract().map_err(|_| {
        PyValueError::new_err("light_cycle is \"default\" or a list of (colour, seconds)")
    })?;
    phases
        .into_iter()
        .map(|(colour, seconds)| {
            roadgen_commonroad::LightPhase::parse(&colour)
                .map(|phase| (phase, seconds))
                .ok_or_else(|| {
                    PyValueError::new_err(format!(
                        "{colour:?} is no light colour: red, redYellow, green, yellow or inactive"
                    ))
                })
        })
        .collect()
}

// --------------------------------------------------------------------------- //
// Drawing what was written
// --------------------------------------------------------------------------- //

/// The module-level `render_*` functions, which are the only things here that read a
/// file rather than write one.
///
/// They take a path because what they draw is the export, not the map: a picture made
/// from the IR would agree with the IR by construction and so would say nothing about
/// whether the file is right. Reading the file back is the point.
///
/// Every one returns an SVG document as text. In a notebook that is
/// `IPython.display.SVG(...)`; on a page it goes straight into the DOM; written to a
/// file it opens in anything.
/// Reads an OpenDRIVE file as a map.
///
/// The one way into a `Map` that is not `add_road`: the file's reference lines,
/// lanes, movements, furniture and rules become the map's, and its lane boundaries
/// are laid out from them the way the builder lays out a road it generated. What
/// comes back exports like any other map and cannot be added to. `sampling` is how
/// finely the boundaries are sampled, metres, since the file does not say; `origin`
/// is `(latitude, longitude, altitude)` for a file whose `<geoReference>` is missing
/// or not understood, with `projection` naming which of the map's projections it
/// is in.
///
/// `Map.read_warnings()` says what the file stated that the map could not keep,
/// including each link it dropped because the lanes it joins do not meet or do not
/// exist. The map is validated to the file's precision, a centimetre, not the
/// millimetre a generated map is held to.
#[pyfunction]
#[pyo3(name = "read_opendrive")]
#[pyo3(signature = (path, sampling = 2.0, origin = None, projection = "local_cartesian"))]
fn read_opendrive(
    path: PathBuf,
    sampling: f64,
    origin: Option<(f64, f64, f64)>,
    projection: &str,
) -> PyResult<PyMap> {
    let options = roadgen_opendrive::ReadOptions {
        sampling: SamplingConfig::new(sampling).map_err(value_error)?,
        origin: match origin {
            Some((latitude, longitude, altitude)) => Some((
                GeoOrigin::new(latitude, longitude, altitude).map_err(value_error)?,
                Projection::parse(projection).ok_or_else(|| {
                    PyValueError::new_err(format!("unknown projection {projection:?}"))
                })?,
            )),
            None => None,
        },
    };
    let imported = roadgen_opendrive::read_with(&path, &options).map_err(value_error)?;
    Ok(PyMap::from_read(
        imported.map,
        imported.approximations,
        imported.trace,
    ))
}

/// Reads an Autoware Lanelet2 file as a map.
///
/// The file has lanes and no roads, so the roads and junctions are worked out from
/// which lanelets share a bound and which follow one another. `handedness` is
/// `"right"` or `"left"`, for a map with no two-way road to read it off. Lanes,
/// how they join, and their lights, stop signs, stop lines and right of way are read;
/// crosswalks are not yet.
/// `Map.read_warnings()` says what was left out or moved.
#[pyfunction]
#[pyo3(name = "read_lanelet2")]
#[pyo3(signature = (path, sampling = 2.0, handedness = None))]
fn read_lanelet2(path: PathBuf, sampling: f64, handedness: Option<&str>) -> PyResult<PyMap> {
    let options = roadgen_lanelet2::read::ReadOptions {
        sampling: SamplingConfig::new(sampling).map_err(value_error)?,
        handedness: handedness
            .map(|text| {
                TrafficHandedness::parse(text)
                    .ok_or_else(|| PyValueError::new_err(format!("unknown handedness {text:?}")))
            })
            .transpose()?,
    };
    let imported = roadgen_lanelet2::read::read_with(&path, &options).map_err(value_error)?;
    Ok(PyMap::from_read(
        imported.map,
        imported.approximations,
        imported.trace,
    ))
}

/// One path, or several.
#[derive(FromPyObject)]
enum Paths {
    One(PathBuf),
    Many(Vec<PathBuf>),
}

/// Reads Project PLATEAU CityGML as a map: its roads, buildings and land.
///
/// `paths` is a file or a folder, or a list of them; of a folder, only the files that
/// `area` is in are opened. `area` is `(latitude, longitude, radius in metres)`.
///
/// The model has the ground that is road and no lanes, so the lanes, the junctions and
/// the turns are worked out from the shape of it; `Map.read_warnings()` says what was
/// decided. Where a city has its street furniture in the model, the traffic lights, stop
/// lines and crossings are put on the lanes they are for. With `models`, a folder, the
/// buildings' LOD2 faces, the furniture and the plants, and the pictures on them, are
/// written there as glTF files; a building's and a light's are drawn in place of the map's
/// own, the rest stand beside it, and the map's `asset_root` is that folder.
#[pyfunction]
#[pyo3(name = "read_plateau")]
#[pyo3(signature = (
    paths, area = None, sampling = 2.0, resolution = 0.5, origin = None,
    projection = "utm", roads = true, buildings = true, terrain = true, models = None,
    furniture = true, vegetation = true,
))]
#[allow(clippy::too_many_arguments)]
fn read_plateau(
    py: Python<'_>,
    paths: Paths,
    area: Option<(f64, f64, f64)>,
    sampling: f64,
    resolution: f64,
    origin: Option<(f64, f64, f64)>,
    projection: &str,
    roads: bool,
    buildings: bool,
    terrain: bool,
    models: Option<PathBuf>,
    furniture: bool,
    vegetation: bool,
) -> PyResult<PyMap> {
    let options = roadgen_plateau::ReadOptions {
        area: area.map(|(latitude, longitude, radius)| roadgen_plateau::Area {
            latitude,
            longitude,
            radius,
        }),
        origin: origin
            .map(|(latitude, longitude, altitude)| {
                GeoOrigin::new(latitude, longitude, altitude).map_err(value_error)
            })
            .transpose()?,
        projection: Projection::parse(projection)
            .ok_or_else(|| PyValueError::new_err(format!("unknown projection {projection:?}")))?,
        sampling: SamplingConfig::new(sampling).map_err(value_error)?,
        resolution,
        roads,
        buildings,
        terrain,
        furniture,
        vegetation,
        models,
    };
    let paths = match paths {
        Paths::One(path) => vec![path],
        Paths::Many(paths) => paths,
    };
    let imported = py
        .detach(|| roadgen_plateau::read(&paths, &options))
        .map_err(value_error)?;
    let mut read = PyMap::of(Source::Built(Arc::new(imported.builder)));
    read.city = Some(Arc::new(City {
        surroundings: imported.surroundings,
        notes: imported.approximations,
        trace: Some(imported.trace),
    }));
    read.asset_root = options.models.unwrap_or_default();
    Ok(read)
}

/// Reads the IR document at `path` — the one `Map.export_proto` wrote, or one
/// any other program wrote to the same schema — as the map it describes. What
/// comes back exports like any other map and cannot be added to. A map first read
/// from OpenDRIVE is validated as it was then, to the file's precision.
#[pyfunction]
#[pyo3(name = "read_proto")]
fn read_proto(path: PathBuf) -> PyResult<PyMap> {
    let map = roadgen_proto::read(&path).map_err(value_error)?;
    let mut trace = roadgen_core::trace::Trace::imported(roadgen_proto::TRACE_FORMAT);
    let folder = path.parent().map(PathBuf::from).unwrap_or_default();
    trace.files.push(path);
    // Nothing to note: the document is the IR, and nothing was approximated. It is
    // held to the checks the map it was written from was, which the IR records.
    let mut read = PyMap::from_read(map, Vec::new(), trace);
    read.asset_root = folder;
    Ok(read)
}

/// The Protocol Buffers schema of the IR, as `{import path: source}` in
/// dependency order, each file after the ones it imports: write the files out
/// under one directory and hand them to `protoc` to read an IR document from any
/// language.
#[pyfunction]
fn proto_schema(py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
    // A dict rather than a sorted map, so that the order survives.
    let schema = PyDict::new(py);
    for (path, source) in roadgen_proto::SCHEMA {
        schema.set_item(path, source)?;
    }
    Ok(schema)
}

#[pyfunction]
#[pyo3(name = "render_opendrive")]
fn render_opendrive(path: PathBuf) -> PyResult<String> {
    Ok(roadgen_viewer::opendrive_file(&path)
        .map_err(runtime_error)?
        .to_svg())
}

/// Draws the SUMO plain-XML network in `directory` — the one `export_sumo` wrote.
#[pyfunction]
#[pyo3(name = "render_sumo")]
fn render_sumo(directory: PathBuf) -> PyResult<String> {
    Ok(roadgen_viewer::sumo_directory(&directory)
        .map_err(runtime_error)?
        .to_svg())
}

/// Draws the ClipGT clip in `directory` — the one `export_clipgt` wrote.
#[pyfunction]
#[pyo3(name = "render_clipgt")]
fn render_clipgt(directory: PathBuf) -> PyResult<String> {
    Ok(roadgen_viewer::clipgt_directory(&directory)
        .map_err(runtime_error)?
        .to_svg())
}

/// Draws the GPUDrive scene at `path` — the one `export_gpudrive` wrote.
#[pyfunction]
#[pyo3(name = "render_gpudrive")]
fn render_gpudrive(path: PathBuf) -> PyResult<String> {
    Ok(roadgen_viewer::gpudrive_file(&path)
        .map_err(runtime_error)?
        .to_svg())
}

/// Draws the FBX at `path` — the one `export_carla` wrote.
///
/// Coloured by the semantic class CARLA will give each mesh, worked out from the
/// mesh's *name* by the same substring match CARLA's own import uses. So a mesh drawn
/// in the wrong colour is one that will segment wrongly in the simulator, and the
/// picture is the only place that is visible before the map is loaded.
#[pyfunction]
#[pyo3(name = "render_carla")]
fn render_carla(path: PathBuf) -> PyResult<String> {
    Ok(roadgen_viewer::fbx_file(&path)
        .map_err(runtime_error)?
        .to_svg())
}

/// The names of the built-in building rule sets.
#[pyfunction]
fn building_presets() -> Vec<String> {
    roadgen_buildings::PRESETS
        .iter()
        .map(|(name, _)| (*name).to_owned())
        .collect()
}

/// A built-in rule set, as the CGA grammar it is.
///
/// With no argument, the one `generate_buildings()` uses when none is named. The
/// point of handing the text back is that rules of your own start as a preset with a
/// line changed rather than as a blank page.
#[pyfunction]
#[pyo3(signature = (name = None))]
fn building_rules(name: Option<&str>) -> PyResult<String> {
    match name {
        None => Ok(BuildingRules::default().source().to_owned()),
        // The same error the generator raises for the same mistake, said the same
        // way: a second wording of "no preset is called that" would drift from the
        // first the moment either changed.
        Some(name) => roadgen_buildings::preset(name)
            .map(str::to_owned)
            .ok_or_else(|| {
                value_error(roadgen_buildings::Error::UnknownPreset {
                    name: name.to_owned(),
                    known: roadgen_buildings::PRESETS.iter().map(|(n, _)| *n).collect(),
                })
            }),
    }
}

#[pymodule]
fn _roadgen(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add(
        "__doc__",
        "Rust core of the roadgen road-network generator.",
    )?;
    module.add("__version__", env!("CARGO_PKG_VERSION"))?;
    module.add_class::<PyMap>()?;
    module.add_class::<construction::PyMapState>()?;
    module.add_function(wrap_pyfunction!(construction::read_construction, module)?)?;
    module.add_class::<PyLane>()?;
    module.add_class::<PyRoad>()?;
    module.add_class::<PyJunction>()?;
    module.add_class::<PyLaneRef>()?;
    module.add_class::<PyPit>()?;
    module.add_class::<highway::PyCorridor>()?;
    module.add_class::<highway::PyCorridorPlan>()?;
    module.add_class::<PyAlignment>()?;
    module.add_class::<trace::PyTrace>()?;
    module.add_class::<scene::PyMesh>()?;
    module.add_class::<scene::PySeen>()?;
    module.add_class::<assets::PyAttachment>()?;
    #[cfg(not(target_os = "emscripten"))]
    module.add_function(wrap_pyfunction!(textures::_grow_texture, module)?)?;
    module.add_function(wrap_pyfunction!(scene::mesh_materials, module)?)?;
    module.add_function(wrap_pyfunction!(scene::measure, module)?)?;
    module.add_function(wrap_pyfunction!(scene::seen, module)?)?;
    module.add_function(wrap_pyfunction!(assets::model_files, module)?)?;
    module.add_function(wrap_pyfunction!(assets::model_digest, module)?)?;
    module.add_function(wrap_pyfunction!(assets::_renamed, module)?)?;
    module.add_function(wrap_pyfunction!(assets::_model_levels, module)?)?;
    module.add_function(wrap_pyfunction!(assets::_model_cost, module)?)?;
    module.add_function(wrap_pyfunction!(assets::_picture_size, module)?)?;
    module.add_function(wrap_pyfunction!(scene::semantic_classes, module)?)?;
    module.add_function(wrap_pyfunction!(read_opendrive, module)?)?;
    module.add_function(wrap_pyfunction!(read_lanelet2, module)?)?;
    module.add_function(wrap_pyfunction!(read_plateau, module)?)?;
    module.add_function(wrap_pyfunction!(read_proto, module)?)?;
    module.add_function(wrap_pyfunction!(proto_schema, module)?)?;
    module.add_function(wrap_pyfunction!(render_opendrive, module)?)?;
    module.add_function(wrap_pyfunction!(render_sumo, module)?)?;
    module.add_function(wrap_pyfunction!(render_clipgt, module)?)?;
    module.add_function(wrap_pyfunction!(render_gpudrive, module)?)?;
    module.add_function(wrap_pyfunction!(render_carla, module)?)?;
    module.add_function(wrap_pyfunction!(building_presets, module)?)?;
    module.add_function(wrap_pyfunction!(building_rules, module)?)?;
    Ok(())
}
