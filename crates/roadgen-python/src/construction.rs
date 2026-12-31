//! What a map was asked to be, kept: in a file, to take the map up again and go on
//! editing it, and in memory, to have it back as it was.
//!
//! The IR is what came out of the asking and says so to every format; it does not say
//! that a road was a line with a width that tapers rather than the lanes that came of
//! it. The construction is the asking: every road's curve, heights, bank and
//! cross-sections, what joins them, the objects and the rules, the land and the places on
//! it, and the assets. The same asking gives the same IR, so the two are never merged:
//! the map is generated from the construction, and an IR kept beside it is there to be
//! read without generating anything and to be compared with.

use std::sync::Arc;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use serde::{Deserialize, Serialize};

use roadgen_carla::environment;
use roadgen_core::prelude::*;
use roadgen_core::{SceneSettings, SurfaceConfig};

use crate::{runtime_error, BuildingRules, City, PyMap, Source};

const FORMAT: &str = "roadgen-construction";
/// Raised with anything that is added or changed, so that a roadgen that does not know of it
/// refuses the file and does not leave it out. What was written before is still read: a
/// field that is added has a `serde(default)`, and one that is changed is brought up to
/// date from the version that has it otherwise.
const VERSION: u32 = 4;

/// Everything a map is generated from.
#[derive(Serialize, Deserialize)]
struct Construction<B> {
    builder: B,
    /// What a map that was read from a city model has besides, since version 4.
    #[serde(default)]
    city: Option<roadgen_plateau::Surroundings>,
    buildings: Option<BuildingRules>,
    land: Option<(environment::GroundSpec, u64)>,
    places: environment::Places,
    /// How it is drawn; before version 3, with nothing of what it looks like, and before
    /// version 2, how its surface was and nothing else.
    #[serde(default)]
    scene: Option<SceneSettings>,
    #[serde(default, skip_serializing)]
    surface: Option<SurfaceConfig>,
}

#[derive(Serialize, Deserialize)]
struct File<B> {
    format: String,
    version: u32,
    construction: Construction<B>,
}

/// What a file says it is, read before the rest is.
#[derive(Deserialize)]
struct Heading {
    format: String,
    version: u32,
}

/// A map as it was at some moment, to `restore` it to. What has not changed since is
/// shared with the map and not copied.
#[pyclass(name = "MapState", module = "roadgen", frozen)]
pub struct PyMapState(PyMap);

#[pymethods]
impl PyMap {
    /// The map as it is, to `restore` it to later. It costs next to nothing however
    /// large the map is, and what is generated afterwards is held beside what was.
    fn snapshot(&self) -> PyMapState {
        PyMapState(PyMap {
            // Models are read from their files, now as then.
            shelf: Default::default(),
            ..self.clone()
        })
    }

    /// Makes the map what it was when that was taken of it: its roads, rules, land,
    /// assets and surface settings, and what had been generated from them. A state can
    /// be restored any number of times, and to another map than it was taken of.
    fn restore(&mut self, state: &PyMapState) {
        *self = PyMap {
            shelf: std::mem::take(&mut self.shelf),
            ..state.0.clone()
        };
    }

    /// What the map was asked to be, as JSON for `read_construction`: a map read from it
    /// is this one and can be edited as this one can. Refused for a map read from a file
    /// of another format, which says what came out and not what was asked.
    fn construction(&self) -> PyResult<String> {
        let file = File {
            format: FORMAT.to_owned(),
            version: VERSION,
            construction: Construction {
                builder: self.builder()?,
                city: (self.city.as_ref()).map(|city| city.surroundings.clone()),
                buildings: self.buildings.clone(),
                land: self.land.clone(),
                places: self.places.clone(),
                scene: Some(self.drawing.clone()),
                surface: None,
            },
        };
        serde_json::to_string(&file).map_err(runtime_error)
    }
}

/// The map that `Map.construction` wrote down, to go on editing. Its models are looked
/// for from `asset_root`, which is left to be set.
#[pyfunction]
pub fn read_construction(text: &str) -> PyResult<PyMap> {
    let wrong = |detail: String| PyValueError::new_err(format!("no construction: {detail}"));
    let heading: Heading = serde_json::from_str(text).map_err(|e| wrong(e.to_string()))?;
    if heading.format != FORMAT || heading.version > VERSION {
        return Err(wrong(format!(
            "it is {} version {}, and this reads {FORMAT} up to version {VERSION}",
            heading.format, heading.version
        )));
    }
    let file: File<MapBuilder> = serde_json::from_str(text).map_err(|e| wrong(e.to_string()))?;
    let held = file.construction;
    if heading.version > 1 && held.scene.is_none() {
        return Err(wrong("it does not say how the map is drawn".to_owned()));
    }
    let mut map = PyMap::of(Source::Built(Arc::new(held.builder)));
    map.city = held.city.map(|surroundings| {
        Arc::new(City {
            surroundings,
            notes: Vec::new(),
            trace: None,
        })
    });
    map.buildings = held.buildings;
    map.land = held.land;
    map.places = held.places;
    map.drawing = held.scene.unwrap_or_else(|| SceneSettings {
        surface: held.surface.unwrap_or_default(),
        ..SceneSettings::default()
    });
    Ok(map)
}
