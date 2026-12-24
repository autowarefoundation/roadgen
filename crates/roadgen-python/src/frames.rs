//! Points between the map's own frame and the two others it is written in: the globe,
//! and the frame Autoware reads. Both through the exporters' own code, so that a point
//! converted here is where the exported file has it.

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use roadgen_lanelet2::{projector_for, LocalCoordinates};

use crate::{point, value_error, PyMap};

type Row = (f64, f64, f64);

#[pymethods]
// Which way they go, and not what they do to the map they are of.
#[allow(clippy::wrong_self_convention)]
impl PyMap {
    /// The map's name, or `None`.
    #[getter]
    fn name(&self) -> Option<String> {
        self.source.metadata().name.clone()
    }

    /// `(latitude, longitude, altitude)` of the map's `(0, 0, 0)`.
    #[getter]
    fn origin(&self) -> Row {
        let origin = self.source.metadata().origin;
        (origin.latitude(), origin.longitude(), origin.altitude())
    }

    /// `local_cartesian`, `utm` or `mgrs`: what the exported coordinates are read
    /// against. The map's own are metres about its origin under each.
    #[getter]
    fn projection(&self) -> &'static str {
        self.source.metadata().projection.as_str()
    }

    /// `(latitude, longitude, z)` of each point of the map, as `export_lanelet2`
    /// writes a node there. The height stays the map's own.
    fn to_wgs84(&mut self, points: Vec<Row>) -> PyResult<Vec<Row>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let projector = projector_for(map).map_err(value_error)?;
        points
            .into_iter()
            .map(|(x, y, z)| {
                let gps = projector
                    .reverse([x, y, z])
                    .map_err(|error| PyValueError::new_err(error.message().to_owned()))?;
                Ok((gps.lat, gps.lon, gps.ele))
            })
            .collect()
    }

    /// The map's own coordinates of each `(latitude, longitude, z)`.
    fn from_wgs84(&mut self, points: Vec<Row>) -> PyResult<Vec<Row>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let projector = projector_for(map).map_err(value_error)?;
        points
            .into_iter()
            .map(|(lat, lon, z)| {
                let [x, y, z] = projector
                    .forward(roadgen_lanelet2::GpsPoint::new(lat, lon, z))
                    .map_err(|error| PyValueError::new_err(error.message().to_owned()))?;
                Ok((x, y, z))
            })
            .collect()
    }

    /// Each point in the frame Autoware reads the map in — the Lanelet2 nodes'
    /// `local_x`, `local_y` and `ele`, the point-cloud map's `x`, `y`, `z`: the map's
    /// own metres, or metres within its MGRS square for an `mgrs` map.
    fn to_autoware(&mut self, points: Vec<Row>) -> PyResult<Vec<Row>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let frame = LocalCoordinates::for_map(map).map_err(value_error)?;
        points
            .into_iter()
            .map(|at| {
                let (x, y) = frame.of(point(at)).map_err(value_error)?;
                Ok((x, y, at.2))
            })
            .collect()
    }

    /// The map's own coordinates of points in the frame Autoware reads it in: where a
    /// vehicle log localized against the map says it was.
    fn from_autoware(&mut self, points: Vec<Row>) -> PyResult<Vec<Row>> {
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        let frame = LocalCoordinates::for_map(map).map_err(value_error)?;
        let (east, north) = frame.of(point((0.0, 0.0, 0.0))).map_err(value_error)?;
        points
            .into_iter()
            .map(|(x, y, z)| {
                // The two frames differ by a shift and, over kilometres, by a turn and
                // a stretch of a few parts in a hundred: going back by the shift
                // alone and again by what that missed closes on the point at once.
                let mut at = point((x - east, y - north, z));
                for _ in 0..20 {
                    let (there_x, there_y) = frame.of(at).map_err(value_error)?;
                    let miss = (x - there_x, y - there_y);
                    at.x += miss.0;
                    at.y += miss.1;
                    if miss.0.hypot(miss.1) < 1e-9 {
                        break;
                    }
                }
                Ok((at.x, at.y, z))
            })
            .collect()
    }
}
