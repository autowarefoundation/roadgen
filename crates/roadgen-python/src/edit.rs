//! Changing a map that is already there, and saying what a change came to.

use pyo3::exceptions::{PyKeyError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use roadgen_core::builder::{CrossSectionSpec, ObjectEdit, RoadSpec};
use roadgen_core::error::BuildError;
use roadgen_core::geometry::{Curve3, Point3, Poly3Profile, VerticalProfile, WidthProfile};
use roadgen_core::id::{BuildingId, JunctionId, LaneId, ObjectId, RoadId, SurfaceFeatureId};
use roadgen_core::semantics::{Pavement, PavementProfile};
use roadgen_core::units::{PositiveWidth, SpeedLimit};

use crate::{point, value_error, PyAlignment, PyJunction, PyLane, PyMap, PyRoad, Source};

type Point = (f64, f64, f64);

pub(crate) const ONE_SHAPE: &str = "pass exactly one of start= with end=, points=, or alignment=";

/// The line a road is asked to follow, or `None` when none is given.
pub(crate) fn reference_line(
    start: Option<Point>,
    end: Option<Point>,
    points: Option<Vec<Point>>,
    alignment: Option<&PyAlignment>,
) -> PyResult<Option<Curve3>> {
    Ok(Some(match (start, end, points, alignment) {
        (None, None, None, None) => return Ok(None),
        (Some(start), Some(end), None, None) => {
            Curve3::line(point(start), point(end)).map_err(value_error)?
        }
        (None, None, Some(points), None) => {
            Curve3::polyline(points.into_iter().map(point)).map_err(value_error)?
        }
        (None, None, None, Some(alignment)) => alignment.curve()?,
        _ => return Err(PyValueError::new_err(ONE_SHAPE)),
    }))
}

/// Further cross-sections, each taking over at its station. For where the *number* of
/// lanes changes; a lane that only tapers stays in one cross-section and carries a
/// width profile instead.
pub(crate) fn cross_sections(sections: Vec<(f64, Vec<PyLane>)>) -> PyResult<Vec<CrossSectionSpec>> {
    sections
        .into_iter()
        .map(|(station, lanes)| {
            if lanes.is_empty() {
                return Err(PyValueError::new_err(format!(
                    "the cross-section at station {station} has no lanes"
                )));
            }
            Ok(CrossSectionSpec {
                station,
                lanes: lanes.into_iter().map(|lane| lane.spec).collect(),
            })
        })
        .collect()
}

/// `(station, surface)` pairs, each surface holding to the next station.
pub(crate) fn pavement(spans: Vec<(f64, String)>) -> PyResult<PavementProfile> {
    let spans = spans
        .into_iter()
        .map(|(station, surface)| {
            Pavement::parse(&surface)
                .map(|pavement| (station, pavement))
                .ok_or_else(|| PyValueError::new_err(format!("unknown surface {surface:?}")))
        })
        .collect::<PyResult<Vec<_>>>()?;
    PavementProfile::new(spans).map_err(PyValueError::new_err)
}

/// A road by what `add_road` returned or by its ID.
#[derive(FromPyObject)]
enum RoadArg {
    Road(Py<PyRoad>),
    Id(String),
}

impl RoadArg {
    fn id(&self, py: Python<'_>) -> RoadId {
        match self {
            RoadArg::Road(road) => road.borrow(py).id.clone(),
            RoadArg::Id(id) => RoadId::parse_printed(id),
        }
    }
}

/// A lane's width: one, or `(station, metres)` pairs.
#[derive(FromPyObject)]
enum WidthArg {
    Constant(f64),
    Profile(Vec<(f64, f64)>),
}

impl WidthArg {
    fn profile(self) -> PyResult<WidthProfile> {
        match self {
            WidthArg::Constant(width) => {
                let width = PositiveWidth::new(width).map_err(value_error)?;
                Ok(WidthProfile::constant(width))
            }
            WidthArg::Profile(knots) => crate::width_profile_of(knots, "linear"),
        }
    }
}

fn unless_gone(gone: bool, id: &str, what: &str) -> PyResult<()> {
    match gone {
        true => Ok(()),
        false => Err(PyValueError::new_err(format!(
            "{id} is no {what} that was put on the map"
        ))),
    }
}

impl PyRoad {
    fn of(id: &RoadId, spec: &RoadSpec) -> PyRoad {
        PyRoad {
            id: id.clone(),
            lanes: spec.all_lanes().count(),
        }
    }
}

#[pymethods]
impl PyMap {
    /// Changes a road where it is, by what `add_road` takes; what is not given stays.
    ///
    /// `points`, `start` with `end` or `alignment` give it another line. `elevation`,
    /// `(station, height)` pairs, keeps its plan and gives it other heights, rounded at
    /// each pair by a vertical curve of `elevation_radius` metres. `lanes` is another
    /// cross-section, written as `add_road`'s, and `cross_sections` those that follow.
    ///
    /// The road and its lanes keep their IDs, and what is joined to it stays joined; an
    /// end that no longer meets the road it continues into is found when the map is
    /// validated, as it is when the map is next used.
    #[pyo3(signature = (
        road,
        lanes = None,
        start = None,
        end = None,
        points = None,
        alignment = None,
        elevation = None,
        elevation_radius = 0.0,
        speed_limit_kph = None,
        superelevation = None,
        cross_sections = None,
        pavement = None,
        private = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn update_road(
        &mut self,
        py: Python<'_>,
        road: RoadArg,
        lanes: Option<Vec<PyLane>>,
        start: Option<Point>,
        end: Option<Point>,
        points: Option<Vec<Point>>,
        alignment: Option<&PyAlignment>,
        elevation: Option<Vec<(f64, f64)>>,
        elevation_radius: f64,
        speed_limit_kph: Option<f64>,
        superelevation: Option<Vec<(f64, f64)>>,
        cross_sections: Option<Vec<(f64, Vec<PyLane>)>>,
        pavement: Option<Vec<(f64, String)>>,
        private: Option<bool>,
    ) -> PyResult<()> {
        let line = reference_line(start, end, points, alignment)?;
        let heights = elevation
            .map(|points| VerticalProfile::new(points, elevation_radius).map_err(value_error))
            .transpose()?;
        let limit = speed_limit_kph
            .map(|limit| SpeedLimit::from_kph(limit).map_err(value_error))
            .transpose()?;
        let bank = superelevation
            .map(|points| Poly3Profile::piecewise_linear(points).map_err(value_error))
            .transpose()?;
        let sections = cross_sections.map(self::cross_sections).transpose()?;
        let surface = pavement.map(self::pavement).transpose()?;
        self.builder_mut()?
            .update_road(&road.id(py), |spec| {
                if let Some(line) = line {
                    spec.reference_line = line;
                }
                if let Some(heights) = &heights {
                    *spec = spec.clone().with_vertical(heights)?;
                }
                if let Some(lanes) = lanes {
                    spec.cross_sections[0].lanes =
                        lanes.into_iter().map(|lane| lane.spec).collect();
                }
                if let Some(sections) = sections {
                    spec.cross_sections.truncate(1);
                    spec.cross_sections.extend(sections);
                }
                if limit.is_some() {
                    spec.speed_limit = limit;
                }
                if let Some(bank) = bank {
                    spec.superelevation = bank;
                }
                if let Some(surface) = surface {
                    spec.pavement = surface;
                }
                if let Some(private) = private {
                    spec.private = private;
                }
                Ok(())
            })
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// Changes one lane of a road where it is, by its ID: its `width`, in metres or as
    /// `(station, width)` pairs, and how far its edge nearer the reference line and the
    /// one farther from it stand above the road, `height`: a pavement's kerb.
    #[pyo3(signature = (lane, width = None, height = None))]
    fn update_lane(
        &mut self,
        lane: &str,
        width: Option<WidthArg>,
        height: Option<(f64, f64)>,
    ) -> PyResult<()> {
        let id = LaneId::parse_printed(lane);
        let unknown = || PyValueError::new_err(format!("no such lane: {lane}"));
        let width = width.map(WidthArg::profile).transpose()?;
        let height = height
            .map(|(inner, outer)| {
                roadgen_core::geometry::LaneHeight::constant(inner, outer).map_err(value_error)
            })
            .transpose()?;
        let builder = self.builder_mut()?;
        let (road, index) = builder
            .roads()
            .find_map(|(road, spec)| {
                (0..spec.all_lanes().count())
                    .find(|&index| LaneId::of_road(road, index) == id)
                    .map(|index| (road.clone(), index))
            })
            .ok_or_else(unknown)?;
        builder
            .update_road(&road, |spec| {
                let mut lanes = spec
                    .cross_sections
                    .iter_mut()
                    .flat_map(|section| &mut section.lanes);
                let lane = lanes
                    .nth(index)
                    .ok_or_else(|| BuildError::UnknownLane(id.clone()))?;
                if let Some(width) = width {
                    lane.width = width;
                }
                if let Some(height) = height {
                    lane.height = height;
                }
                Ok(())
            })
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// Takes a road off the map, with everything that is nothing without it: what joins
    /// it to others, its objects and surface features, and the rules and structures
    /// left with nothing. Returns the IDs of the objects that went.
    fn remove_road(&mut self, py: Python<'_>, road: RoadArg) -> PyResult<Vec<String>> {
        let id = road.id(py);
        let gone = self.builder_mut()?.remove_road(&id).map_err(value_error)?;
        self.places.site_roads.retain(|(held, _)| *held != id);
        self.places.corridor_roads.retain(|(held, _)| *held != id);
        self.places.structured_roads.retain(|held| *held != id);
        self.places.fitted_roads.retain(|held| *held != id);
        self.invalidate();
        Ok(gone.iter().map(ToString::to_string).collect())
    }

    /// Takes what joins two roads away. Returns how many movements there were.
    fn disconnect(&mut self, py: Python<'_>, a: RoadArg, b: RoadArg) -> PyResult<usize> {
        let count = self
            .builder_mut()?
            .disconnect(&a.id(py), &b.id(py))
            .map_err(value_error)?;
        self.invalidate();
        Ok(count)
    }

    /// Changes a stop line, light, sign, crossing or barrier where it is, by its ID,
    /// which stays: `height` of a light's or sign's lower edge or of a barrier's top;
    /// `setback` from its lane's end; `station` of a crossing along its road and its
    /// `width`; and the `position` of the middle of a crossing, or of a light's lower edge,
    /// that was put where it was seen, which has none of the others. In metres.
    #[pyo3(signature = (
        object_id, height = None, setback = None, station = None, width = None, position = None,
    ))]
    fn update_object(
        &mut self,
        object_id: &str,
        height: Option<f64>,
        setback: Option<f64>,
        station: Option<f64>,
        width: Option<f64>,
        position: Option<(f64, f64, f64)>,
    ) -> PyResult<()> {
        let edit = ObjectEdit {
            position: position.map(|(x, y, z)| Point3::new(x, y, z)),
            height,
            setback,
            station,
            width,
        };
        self.builder_mut()?
            .update_object(&ObjectId::parse_printed(object_id), &edit)
            .map_err(value_error)?;
        self.invalidate();
        Ok(())
    }

    /// Takes a stop line, light, sign, crossing or barrier off the map, and out of the
    /// rules that name it.
    fn remove_object(&mut self, object_id: &str) -> PyResult<()> {
        let gone = self
            .builder_mut()?
            .remove_object(&ObjectId::parse_printed(object_id));
        unless_gone(gone, object_id, "object")?;
        self.invalidate();
        Ok(())
    }

    /// Takes a building `add_building` stood on the map off it.
    fn remove_building(&mut self, building: &str) -> PyResult<()> {
        let gone = self
            .builder_mut()?
            .remove_building(&BuildingId::parse_printed(building));
        unless_gone(gone, building, "building")?;
        self.invalidate();
        Ok(())
    }

    /// Takes a rut, pothole or other surface feature off the map.
    fn remove_surface_feature(&mut self, feature: &str) -> PyResult<()> {
        let gone = self
            .builder_mut()?
            .remove_surface_feature(&SurfaceFeatureId::parse_printed(feature));
        unless_gone(gone, feature, "surface feature")?;
        self.invalidate();
        Ok(())
    }

    /// States the ground as it was measured, in place of what was stated before: the
    /// land goes through `points` wherever no road, pit, heap or pad shapes it, and
    /// breaks along each of `breaklines`. It still meets the roads' own edges, which
    /// win where the two disagree. Turns the land on, level away from what was measured
    /// unless `generate_land` was called and says otherwise.
    ///
    /// Of points closer together than a tenth of the land's cell one is kept.
    #[pyo3(signature = (points, breaklines = None))]
    fn set_ground_points(
        &mut self,
        points: Vec<Point>,
        breaklines: Option<Vec<Vec<Point>>>,
    ) -> PyResult<()> {
        self.landscape_mut()?;
        let finite = |held: &Point| held.0.is_finite() && held.1.is_finite() && held.2.is_finite();
        let breaklines = breaklines.unwrap_or_default();
        if !points.iter().chain(breaklines.iter().flatten()).all(finite) {
            return Err(PyValueError::new_err(
                "the ground's points have to be finite",
            ));
        }
        if breaklines.iter().any(|line| line.len() < 2) {
            return Err(PyValueError::new_err("a breakline has two points at least"));
        }
        self.places.measured = points.into_iter().map(point).collect();
        self.places.breaklines = breaklines
            .into_iter()
            .map(|line| line.into_iter().map(point).collect())
            .collect();
        if self.land.is_none() {
            let level = roadgen_carla::environment::GroundSpec {
                relief: 0.0,
                ..Default::default()
            };
            self.land = Some((level, 0));
        }
        self.invalidate();
        Ok(())
    }

    /// Keeps the land's own points where they are when the map grows or shrinks: at whole
    /// cells from the origin, rather than from the corner of what is on the map. An edit
    /// at the map's edge then changes the land beside it, and not all of it. For a map
    /// that is going to be edited; it is off otherwise, and turning it on moves the points
    /// once.
    #[pyo3(signature = (fixed = true))]
    fn fix_ground(&mut self, fixed: bool) {
        self.drawing.surface.ground_fixed = fixed;
        self.invalidate();
    }

    /// Every road that was put on the map, to connect and to add to: what `add_road`
    /// returned, for a map that was taken up again. A junction's movements, which are
    /// generated, are not among them. Refused for a map read from a file.
    fn roads(&self) -> PyResult<Vec<PyRoad>> {
        let roads = self.builder()?.roads();
        Ok(roads.map(|(id, spec)| PyRoad::of(id, spec)).collect())
    }

    /// One of `roads` by its ID.
    fn road(&self, road: &str) -> PyResult<PyRoad> {
        let id = RoadId::parse_printed(road);
        match self.builder()?.road(&id) {
            Ok(spec) => Ok(PyRoad::of(&id, spec)),
            Err(error) => Err(PyKeyError::new_err(error.to_string())),
        }
    }

    /// Every junction that was put on the map, as `add_junction` returned it.
    fn junctions(&self) -> PyResult<Vec<PyJunction>> {
        let junctions = self.builder()?.junctions();
        Ok(junctions.map(|id| PyJunction { id: id.clone() }).collect())
    }

    /// One of `junctions` by its ID.
    fn junction(&self, junction: &str) -> PyResult<PyJunction> {
        let id = JunctionId::parse_printed(junction);
        match self.builder()?.junctions().any(|held| *held == id) {
            true => Ok(PyJunction { id }),
            false => Err(PyKeyError::new_err(format!(
                "no junction {junction:?} is on the map"
            ))),
        }
    }

    /// Whether the map can be edited: one read from a file is what came out of an
    /// asking, and not the asking, but for a city model, whose roads were asked for in
    /// reading it. Its assets, evidence and marking styles still can.
    #[getter]
    fn editable(&self) -> bool {
        matches!(self.source, Source::Built(_))
    }

    /// How long each stage of generating the map took the last time, in seconds, and of
    /// what is kept from one time to the next how many parts there are and how many were
    /// `made` then.
    fn timings<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let (stages, parts, out) = (PyDict::new(py), PyDict::new(py), PyDict::new(py));
        for (stage, spent) in self.kept.spent() {
            stages.set_item(stage, spent.as_secs_f64())?;
        }
        for (name, count, made) in self.kept.renewed() {
            let part = PyDict::new(py);
            part.set_item("parts", count)?;
            part.set_item("made", made)?;
            parts.set_item(name, part)?;
        }
        out.set_item("seconds", stages)?;
        out.set_item("kept", parts)?;
        Ok(out)
    }

    /// A digest of every element of the map as it is, by its ID: two maps' or one map's
    /// before and after an edit, for `compare` to say what changed between them.
    fn element_digests<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let out = PyDict::new(py);
        for (id, digest) in roadgen_trace::element_digests(map.as_map()) {
            out.set_item(id, digest)?;
        }
        Ok(out)
    }
}
