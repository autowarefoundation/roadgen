//! The map's 3D scene, handed to Python as numbers.
//!
//! What a `Mesh` holds is what `roadgen_carla::scene` built — the package's own
//! triangles, standing where they stand — so a renderer, a point-to-surface distance
//! and CARLA all read one surface. Its arrays come as little-endian `bytes`, which
//! `numpy.frombuffer` and Blender's `foreach_set` take without a copy per number and
//! which need nothing of Python but itself.

use std::sync::Arc;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use roadgen_carla::assets::Model;
use roadgen_carla::materials::MATERIALS;
use roadgen_carla::{SceneAsset, SceneMesh, SurfaceConfig};
use roadgen_core::semantics::SemanticClass;

use crate::PyMap;

/// One mesh of the map's scene, in the map's own frame: metres, right-handed, `x`
/// east, `y` north, `z` up, faces anticlockwise seen from outside.
#[pyclass(name = "Mesh", module = "roadgen", frozen, skip_from_py_object)]
pub struct PyMesh {
    inner: SceneMesh,
    /// The asset it is the model of, and the model, whose materials it then has.
    asset: Option<(String, Arc<Model>)>,
}

/// A material a mesh has a slot for, wherever it came from.
struct Look<'a> {
    name: &'a str,
    color: [f64; 3],
    roughness: f64,
}

fn bytes<const N: usize>(values: impl Iterator<Item = [u8; N]>) -> Vec<u8> {
    values.flatten().collect()
}

#[pymethods]
impl PyMesh {
    /// The mesh's name, which is the one it has in the CARLA package.
    #[getter]
    fn name(&self) -> &str {
        &self.inner.mesh.name
    }

    /// What the mesh is: `road`, `road_marking`, `sidewalk`, `curb`, `building`….
    #[getter]
    fn semantic_class(&self) -> &'static str {
        self.inner.class.as_str()
    }

    /// The class's number in CARLA's semantic segmentation (`CityObjectLabel`).
    #[getter]
    fn semantic_id(&self) -> u8 {
        self.inner.class.id()
    }

    /// The IDs of the IR elements the mesh draws, the most specific first. Empty for
    /// the land round a map that states no terrain.
    #[getter]
    fn elements(&self) -> Vec<String> {
        self.inner.mesh.elements.clone()
    }

    /// How the mesh came to be: `procedural`, generated from the map, or `external`,
    /// an asset's.
    #[getter]
    fn generation(&self) -> &'static str {
        match self.asset {
            Some(_) => "external",
            None => "procedural",
        }
    }

    /// The ID of the asset the mesh is the model of, or `None` for a generated one.
    #[getter]
    fn asset(&self) -> Option<&str> {
        self.asset.as_ref().map(|(id, _)| id.as_str())
    }

    #[getter]
    fn vertex_count(&self) -> usize {
        self.inner.mesh.positions.len()
    }

    #[getter]
    fn triangle_count(&self) -> usize {
        self.inner.mesh.triangles.len()
    }

    /// The vertices, one `(x, y, z)` each.
    #[getter]
    fn vertices(&self) -> Vec<(f64, f64, f64)> {
        let positions = &self.inner.mesh.positions;
        positions.iter().map(|p| (p.x, p.y, p.z)).collect()
    }

    /// The triangles, as indices into `vertices`.
    #[getter]
    fn triangles(&self) -> Vec<(u32, u32, u32)> {
        let triangles = &self.inner.mesh.triangles;
        triangles.iter().map(|&[a, b, c]| (a, b, c)).collect()
    }

    /// A texture coordinate per vertex, in repeats of the material's texture.
    #[getter]
    fn uvs(&self) -> Vec<(f64, f64)> {
        self.inner.mesh.uvs.iter().map(|&[u, v]| (u, v)).collect()
    }

    /// The materials the mesh has a slot for, in the order of its slots.
    #[getter]
    fn materials(&self) -> Vec<&str> {
        self.looks().map(|look| look.name).collect()
    }

    /// What each of `materials` looks like: `(red, green, blue, roughness)`, the
    /// colour linear and from 0 to 1. A picture on an asset is in its file.
    #[getter]
    fn material_colors(&self) -> Vec<(f64, f64, f64, f64)> {
        self.looks()
            .map(|look| {
                let [r, g, b] = look.color;
                (r, g, b, look.roughness)
            })
            .collect()
    }

    /// Which of `materials` each triangle takes.
    #[getter]
    fn material_indices(&self) -> Vec<usize> {
        self.inner.mesh.slots.clone()
    }

    /// Which of `elements` each triangle belongs to, or -1.
    #[getter]
    fn element_indices(&self) -> Vec<i32> {
        self.owners().collect()
    }

    /// `vertices` as little-endian float64, three to a vertex.
    fn vertex_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let positions = &self.inner.mesh.positions;
        let values = positions.iter().flat_map(|p| p.as_array());
        PyBytes::new(py, &bytes(values.map(f64::to_le_bytes)))
    }

    /// A unit normal per vertex, as little-endian float64: smooth across a road, as
    /// the package has them.
    fn normal_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let normals = self.inner.mesh.normals();
        let values = normals.iter().flat_map(|n| [n.x, n.y, n.z]);
        PyBytes::new(py, &bytes(values.map(f64::to_le_bytes)))
    }

    /// `uvs` as little-endian float64, two to a vertex.
    fn uv_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let values = self.inner.mesh.uvs.iter().flatten();
        PyBytes::new(py, &bytes(values.map(|value| value.to_le_bytes())))
    }

    /// `triangles` as little-endian uint32, three to a triangle.
    fn triangle_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let values = self.inner.mesh.triangles.iter().flatten();
        PyBytes::new(py, &bytes(values.map(|value| value.to_le_bytes())))
    }

    /// `material_indices` as little-endian int32.
    fn material_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let values = self.inner.mesh.slots.iter();
        PyBytes::new(py, &bytes(values.map(|&slot| (slot as i32).to_le_bytes())))
    }

    /// `element_indices` as little-endian int32.
    fn element_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &bytes(self.owners().map(i32::to_le_bytes)))
    }

    fn __repr__(&self) -> String {
        format!(
            "Mesh(name={:?}, semantic_class={:?}, vertices={}, triangles={}, elements={:?})",
            self.inner.mesh.name,
            self.semantic_class(),
            self.vertex_count(),
            self.triangle_count(),
            self.inner.mesh.elements
        )
    }
}

impl PyMesh {
    pub(crate) fn of_asset(entry: SceneAsset) -> PyMesh {
        PyMesh {
            inner: SceneMesh {
                mesh: entry.mesh,
                class: entry.asset.class,
            },
            asset: Some((entry.asset.id.to_string(), entry.model)),
        }
    }

    fn looks(&self) -> impl Iterator<Item = Look<'_>> {
        self.inner
            .mesh
            .materials
            .iter()
            .map(|&index| match &self.asset {
                Some((_, model)) => {
                    let material = &model.materials[index];
                    Look {
                        name: &material.name,
                        color: material.color,
                        roughness: material.roughness,
                    }
                }
                None => {
                    let material = &MATERIALS[index];
                    Look {
                        name: material.name,
                        color: material.color,
                        roughness: material.roughness,
                    }
                }
            })
    }

    fn owners(&self) -> impl Iterator<Item = i32> + '_ {
        let owners = self.inner.mesh.owners.iter();
        owners.map(|owner| owner.map_or(-1, |index| index as i32))
    }
}

/// Every setting of a surface, by the name Python gives it.
type Setting = (&'static str, fn(&mut SurfaceConfig) -> &mut f64);
const SETTINGS: [Setting; 13] = [
    ("kerb_height", |c| &mut c.kerb_height),
    ("gutter_width", |c| &mut c.gutter_width),
    ("marking_width", |c| &mut c.marking_width),
    ("marking_rise", |c| &mut c.marking_rise),
    ("dash_on", |c| &mut c.dash_on),
    ("dash_off", |c| &mut c.dash_off),
    ("crosswalk_bar", |c| &mut c.crosswalk_bar),
    ("crosswalk_gap", |c| &mut c.crosswalk_gap),
    ("stop_line_depth", |c| &mut c.stop_line_depth),
    ("verge_width", |c| &mut c.verge_width),
    ("ground_extent", |c| &mut c.ground_extent),
    ("ground_cell", |c| &mut c.ground_cell),
    ("relief_cell", |c| &mut c.relief_cell),
];

#[pymethods]
impl PyMap {
    /// Every mesh of the map's 3D scene, in the map's own frame.
    ///
    /// The same triangles `export_carla` writes, by the same generator: the roads,
    /// their paint, pavements, kerbs and gutters, the land, water, bridges, tunnels
    /// and barriers, the town, and the lights and signs where they stand. `name`,
    /// `buildings` and `furniture` mean what they mean to `export_carla`; the
    /// surface's own settings are `set_surface`'s. An element an asset replaces is
    /// not here: `asset_meshes` has what is drawn instead.
    #[pyo3(signature = (name = None, buildings = None, furniture = None))]
    fn meshes(
        &mut self,
        py: Python<'_>,
        name: Option<&str>,
        buildings: Option<&str>,
        furniture: Option<bool>,
    ) -> PyResult<Vec<PyMesh>> {
        let config = self.carla_config(name, None, buildings, None, None, None, None, furniture)?;
        let map = self.built.as_ref().expect("just built");
        let meshes = py.detach(|| roadgen_carla::scene(map, &config));
        Ok(meshes
            .into_iter()
            .map(|inner| PyMesh { inner, asset: None })
            .collect())
    }

    /// Sets how the roads' surface is built, in metres, for every export that builds
    /// one — `meshes`, `export_carla`, `export_pointcloud_map` — from here on. An
    /// argument those take themselves still overrides it.
    ///
    /// `kerb_height`, `gutter_width`; `marking_width`, `marking_rise`, and `dash_on`
    /// and `dash_off`, a broken line's paint and the gap after it; `crosswalk_bar`
    /// and `crosswalk_gap`; `stop_line_depth`; `verge_width`, `ground_extent` and
    /// `ground_cell`, the land round the roads; `relief_cell`, how fine a surface
    /// feature is drawn. A name that is none of these is refused.
    #[pyo3(signature = (**settings))]
    fn set_surface(&mut self, settings: Option<&Bound<'_, PyDict>>) -> PyResult<()> {
        let mut config = self.surface;
        for (key, value) in settings.into_iter().flatten() {
            let key: String = key.extract()?;
            let value: f64 = value.extract()?;
            let Some((_, field)) = SETTINGS.iter().find(|(name, _)| *name == key) else {
                let known: Vec<&str> = SETTINGS.iter().map(|(name, _)| *name).collect();
                return Err(PyValueError::new_err(format!(
                    "a surface has no setting {key:?}: it has {}",
                    known.join(", ")
                )));
            };
            // The cells are divided by, and nothing here is a length below zero.
            let least = if key.ends_with("_cell") { 1e-3 } else { 0.0 };
            if !value.is_finite() || value < least {
                return Err(PyValueError::new_err(format!(
                    "{key} is a length in metres of at least {least}, not {value}"
                )));
            }
            *field(&mut config) = value;
        }
        self.surface = config;
        Ok(())
    }

    /// How the roads' surface is built: every setting `set_surface` takes, as it is.
    fn surface<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let mut config = self.surface;
        let out = PyDict::new(py);
        for (name, field) in &SETTINGS {
            out.set_item(name, *field(&mut config))?;
        }
        Ok(out)
    }
}

/// Every material a mesh may name: its colour in linear RGB, its roughness, and the
/// scanned texture it stands for, if any, with the metres one repeat of it covers.
#[pyfunction]
pub fn mesh_materials(py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
    let out = PyDict::new(py);
    for material in MATERIALS {
        let entry = PyDict::new(py);
        let [r, g, b] = material.color;
        entry.set_item("color", (r, g, b))?;
        entry.set_item("roughness", material.roughness)?;
        entry.set_item("texture_scale", material.texture.map(|t| t.scale))?;
        let textures = PyDict::new(py);
        if let Some(texture) = material.texture {
            for &map in texture.maps {
                textures.set_item(map.api_key(), texture.file_name(map))?;
            }
        }
        entry.set_item("textures", textures)?;
        out.set_item(material.name, entry)?;
    }
    Ok(out)
}

/// Every semantic class and its number in CARLA's segmentation, which rendered masks
/// use too.
#[pyfunction]
pub fn semantic_classes(py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
    let out = PyDict::new(py);
    for class in SemanticClass::ALL {
        out.set_item(class.as_str(), class.id())?;
    }
    Ok(out)
}
