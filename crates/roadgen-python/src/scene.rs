//! The map's 3D scene, handed to Python as numbers.
//!
//! What a `Mesh` holds is what `roadgen_carla::scene` built — the package's own
//! triangles, standing where they stand — so a renderer, a point-to-surface distance
//! and CARLA all read one surface. Its arrays come as little-endian `bytes`, which
//! `numpy.frombuffer` and Blender's `foreach_set` take without a copy per number and
//! which need nothing of Python but itself.

use std::collections::HashMap;
use std::sync::Arc;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use roadgen_carla::assets::{Model, ModelMaterial};
use roadgen_carla::materials::MATERIALS;
use roadgen_carla::measure::Measure;
use roadgen_carla::raster::{self, View};
use roadgen_carla::scene::Reach;
use roadgen_carla::simplify::{simplify, Aim};
use roadgen_carla::{SceneAsset, SceneMesh, Surface};
use roadgen_core::geometry::plan::overlap;
use roadgen_core::geometry::Point3;
use roadgen_core::scene::{SceneSettings, SurfaceConfig};
use roadgen_core::semantics::SemanticClass;

use crate::{next_revision, value_error, PyMap};

/// One mesh of the map's scene, in the map's own frame: metres, right-handed, `x`
/// east, `y` north, `z` up, faces anticlockwise seen from outside.
#[pyclass(name = "Mesh", module = "roadgen", frozen, skip_from_py_object)]
pub struct PyMesh {
    inner: Arc<SceneMesh>,
    made: Made,
}

/// Where a mesh came from, and so what its materials are indices into.
#[derive(Clone)]
enum Made {
    Generated,
    /// An asset's own, and its model.
    Asset(String, Arc<Model>),
    /// What was made where an asset meets the ground, and what it is made of.
    Join(String, Vec<ModelMaterial>, Vec<String>),
}

/// A material a mesh has a slot for, wherever it came from.
struct Look<'a> {
    name: &'a str,
    color: [f64; 3],
    roughness: f64,
    image: Option<&'a [u8]>,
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

    /// What the mesh is called from one state of the map to the next: made of what it
    /// is and which element it draws, so that an edit elsewhere does not rename it.
    #[getter]
    fn id(&self) -> &str {
        &self.inner.id
    }

    /// SHA-256, in hex, of all that is drawn of it: two meshes with one digest are
    /// one shape.
    #[getter]
    fn digest(&self) -> String {
        roadgen_carla::assets::hex(&self.inner.digest)
    }

    /// The low and the high corner of the box round it.
    #[getter]
    fn bounds(&self) -> ((f64, f64, f64), (f64, f64, f64)) {
        let [[a, b, c], [d, e, f]] = self.inner.bounds;
        ((a, b, c), (d, e, f))
    }

    /// The square of the plan it is the part of, counted in `tile_size`s east and
    /// north of the origin, or `None` when the scene was not cut into them.
    #[getter]
    fn tile(&self) -> Option<(i32, i32)> {
        self.inner.tile.map(|[x, y]| (x, y))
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

    /// How the mesh came to be: `procedural`, generated from the map; `external`, an
    /// asset's; or `join`, made where an asset meets the ground.
    #[getter]
    fn generation(&self) -> &'static str {
        match self.made {
            Made::Generated => "procedural",
            Made::Asset(..) => "external",
            Made::Join(..) => "join",
        }
    }

    /// The ID of the asset the mesh is the model of, or was made for, or `None` for a
    /// generated one.
    #[getter]
    fn asset(&self) -> Option<&str> {
        match &self.made {
            Made::Generated => None,
            Made::Asset(id, _) | Made::Join(id, ..) => Some(id),
        }
    }

    /// The `id`s of the generated meshes a join was worked out from: when one of them
    /// changes, so may this. Empty for everything else.
    #[getter]
    fn grounds(&self) -> Vec<String> {
        match &self.made {
            Made::Join(_, _, grounds) => grounds.clone(),
            _ => Vec::new(),
        }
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
    /// colour linear and from 0 to 1.
    #[getter]
    fn material_colors(&self) -> Vec<(f64, f64, f64, f64)> {
        self.looks()
            .map(|look| {
                let [r, g, b] = look.color;
                (r, g, b, look.roughness)
            })
            .collect()
    }

    /// The picture of each of `materials` that an asset brings, as the bytes of a PNG
    /// or a JPEG; `None` for one that has none.
    fn material_images<'py>(&self, py: Python<'py>) -> Vec<Option<Bound<'py, PyBytes>>> {
        self.looks()
            .map(|look| look.image.map(|bytes| PyBytes::new(py, bytes)))
            .collect()
    }

    /// The mesh as numpy arrays by name: `vertices`, `normals`, `uvs`, `triangles`, and
    /// `materials` and `elements`, one index for each triangle. Needs numpy.
    fn arrays<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let from = py.import("numpy")?.getattr("frombuffer")?;
        let out = PyDict::new(py);
        for (name, bytes, kind, width) in [
            ("vertices", self.vertex_bytes(py), "<f8", 3),
            ("normals", self.normal_bytes(py), "<f8", 3),
            ("uvs", self.uv_bytes(py), "<f8", 2),
            ("triangles", self.triangle_bytes(py), "<u4", 3),
            ("materials", self.material_bytes(py), "<i4", 1),
            ("elements", self.element_bytes(py), "<i4", 1),
        ] {
            let mut array = from.call1((bytes, kind))?;
            if width > 1 {
                array = array.call_method1("reshape", (-1, width))?;
            }
            out.set_item(name, array)?;
        }
        Ok(out)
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

    /// This mesh with no more than that `share` of its triangles, or with as few as leave
    /// its surface within about `error` metres of where it was. With `edges` its open
    /// edges stay as they are, for the mesh beside it. What is at a corner that is left,
    /// the lines between materials and elements, and every triangle's element are kept.
    #[pyo3(signature = (share, error, edges = true))]
    fn simplified(&self, py: Python<'_>, share: f64, error: f64, edges: bool) -> PyMesh {
        let mesh = &self.inner.mesh;
        let aim = Aim {
            triangles: (mesh.triangle_count() as f64 * share.clamp(0.0, 1.0)) as usize,
            error,
            edges,
        };
        let fewer = py.detach(|| simplify(mesh, aim));
        let mut inner = SceneMesh::new(fewer, self.inner.class, self.inner.id.clone());
        inner.tile = self.inner.tile;
        PyMesh {
            inner: Arc::new(inner),
            made: self.made.clone(),
        }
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
    fn generated(inner: Arc<SceneMesh>) -> PyMesh {
        PyMesh {
            inner,
            made: Made::Generated,
        }
    }

    /// The asset's own mesh and the one that joins it to the ground, if there is one.
    pub(crate) fn of_asset(entry: SceneAsset) -> impl Iterator<Item = PyMesh> {
        let id = entry.asset.id.to_string();
        let class = entry.asset.class;
        let own = SceneMesh::new(entry.mesh(), class, id.clone());
        let join = entry.join.map(|join| {
            let name = join.mesh.name.clone();
            PyMesh {
                inner: Arc::new(SceneMesh::new(join.mesh, class, name)),
                made: Made::Join(id.clone(), join.paints, entry.contact.grounds),
            }
        });
        let own = PyMesh {
            inner: Arc::new(own),
            made: Made::Asset(id, entry.model),
        };
        std::iter::once(own).chain(join)
    }

    fn looks(&self) -> impl Iterator<Item = Look<'_>> {
        fn own<'a>(material: &'a ModelMaterial, model: Option<&'a Model>) -> Look<'a> {
            let image = material.image.zip(model);
            Look {
                name: &material.name,
                color: material.color,
                roughness: material.roughness,
                image: image.and_then(|(at, model)| Some(&model.images.get(at)?.bytes[..])),
            }
        }
        let materials = self.inner.mesh.materials.iter();
        materials.map(|&index| match &self.made {
            Made::Asset(_, model) => own(&model.materials[index], Some(model)),
            Made::Join(_, paints, _) => own(&paints[index], None),
            Made::Generated => {
                let material = &MATERIALS[index];
                Look {
                    name: material.name,
                    color: material.color,
                    roughness: material.roughness,
                    image: None,
                }
            }
        })
    }

    fn owners(&self) -> impl Iterator<Item = i32> + '_ {
        let owners = self.inner.mesh.owners.iter();
        owners.map(|owner| owner.map_or(-1, |index| index as i32))
    }
}

/// What the map generates, kept until something it is generated from changes.
pub(crate) struct KeptScene {
    /// What it was generated with.
    config: roadgen_carla::PackageConfig,
    tile: Option<f64>,
    pub(crate) surface: Surface,
}

/// What `Map.meshes_since` told of.
#[pyclass(name = "Seen", module = "roadgen", frozen, skip_from_py_object)]
pub struct PySeen(Vec<Arc<SceneMesh>>);

impl PyMap {
    /// What is generated, as it is drawn with the assets there are, and those if they are
    /// asked for or it takes them to tell.
    fn drawn(
        &mut self,
        py: Python<'_>,
        name: Option<&str>,
        region: Option<Box4>,
        tile: Option<f64>,
        assets: bool,
    ) -> PyResult<(Vec<Arc<SceneMesh>>, Vec<SceneAsset>)> {
        if tile.is_some_and(|size| !(size.is_finite() && size >= 1.0)) {
            return Err(PyValueError::new_err("a tile is a metre across at least"));
        }
        let config = self.carla_config(name, None, None, None, None, None, None, None)?;
        let reaches = self.ensure_surface(py, &config, tile, region);
        let map = self.built.as_ref().expect("just built");
        let surface = &self.scene.as_ref().expect("just generated").surface;
        // Nothing of a model shows in what is generated but where the ground is cut for
        // it, so a map with none that has it cut is drawn without reading any.
        let cut = |asset: &roadgen_core::Asset| asset.attachments.iter().any(|held| held.cut);
        let standing = match assets || map.assets.iter().any(cut) {
            true => surface
                .stand(map, &config, &mut self.shelf, false, &reaches)
                .map_err(value_error)?,
            false => Vec::new(),
        };
        Ok((surface.drawn(map, &standing), standing))
    }

    /// Generates the scene's surface, unless the one that is kept is it. With a `region`,
    /// what of it touches that and what the assets there need, where it is cut into tiles:
    /// the ground is otherwise one mesh, and in the region or not. Has what the assets reach
    /// when it was made with that in mind.
    pub(crate) fn ensure_surface(
        &mut self,
        py: Python<'_>,
        config: &roadgen_carla::PackageConfig,
        tile: Option<f64>,
        region: Option<Box4>,
    ) -> Vec<Reach> {
        let map = self.built.as_ref().expect("built before its scene is");
        let held = self.scene.as_ref().filter(|kept| {
            let was = &kept.config;
            (&was.map, kept.tile) == (&config.map, tile)
        });
        if held.is_some_and(|kept| kept.surface.is_whole()) {
            return Vec::new();
        }
        let shelf = &mut self.shelf;
        // What is no number is nowhere, and there is no having all that is there.
        let region = region.filter(|region| !region.iter().any(|value| value.is_nan()));
        let near = tile.zip(region).and_then(|(tile, region)| {
            let reaches = py.detach(|| roadgen_carla::scene::reaches(map, config, shelf))?;
            Some((tile, region, reaches))
        });
        let enough = |kept: &Arc<KeptScene>| {
            near.as_ref().is_some_and(|(_, region, reaches)| {
                kept.surface.lacking(*region, reaches).is_empty()
            })
        };
        if !held.is_some_and(enough) {
            let kept = &self.kept;
            let surface = py.detach(|| match &near {
                Some((tile, region, reaches)) => {
                    Surface::build_near(map, config, *tile, *region, reaches, kept)
                }
                None => Surface::build_with(map, config, tile, kept),
            });
            self.scene = Some(Arc::new(KeptScene {
                config: config.clone(),
                tile,
                surface,
            }));
        }
        near.map_or(Vec::new(), |(_, _, reaches)| reaches)
    }

    /// Has the ground under the assets, or those that touch a region: of the scene that is
    /// kept, tiled or not, since the ground is the same.
    pub(crate) fn ensure_ground(
        &mut self,
        py: Python<'_>,
        config: &roadgen_carla::PackageConfig,
        region: Option<Box4>,
    ) -> Vec<Reach> {
        let Some(kept) = self.scene.clone() else {
            return self.ensure_surface(py, config, None, None);
        };
        let config = roadgen_carla::PackageConfig {
            assets: config.assets.clone(),
            ..kept.config.clone()
        };
        self.ensure_surface(py, &config, kept.tile, region)
    }
}

impl PyMap {
    /// Has the map drawn that way.
    pub(crate) fn draw(&mut self, drawing: SceneSettings) {
        if drawing == self.drawing {
            return;
        }
        let moved = drawing.surface.ground_fixed != self.drawing.surface.ground_fixed;
        let same = drawing.has_the_shape_of(&self.drawing);
        self.drawing = drawing.clone();
        // The land goes by where its points are, and nothing else of the map by any of it.
        let built = self.built.as_mut().filter(|_| !moved);
        match built.map(|built| Arc::make_mut(built).draw(drawing)) {
            // What is generated has the same shape in any look.
            _ if same => self.revision = next_revision(),
            Some(Ok(())) => {
                self.fingerprint = None;
                self.redraw();
            }
            _ => self.invalidate(),
        }
    }
}

/// West, south, east and north of a part of the plan.
pub(crate) type Box4 = [f64; 4];

/// Whether a box touches a region, or none is asked for.
pub(crate) fn touches([low, high]: [[f64; 3]; 2], region: Option<Box4>) -> bool {
    region.is_none_or(|region| overlap([low[0], low[1], high[0], high[1]], region))
}

/// Every setting of a surface, by the name Python gives it.
type Setting = (&'static str, fn(&mut SurfaceConfig) -> &mut f64);
/// The one that is yes or no: what `fix_ground` sets.
const FIXED: &str = "ground_fixed";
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
    /// The meshes of the map's 3D scene, in the map's own frame.
    ///
    /// The same triangles `export_carla` writes, by the same generator: the roads,
    /// their paint, pavements, kerbs and gutters, the land, water, bridges, tunnels
    /// and barriers, the town, and the lights and signs where they stand, as the map is
    /// drawn (`set_surface`, `set_scene`). `name` is what they are called after;
    /// `buildings="omitted"` and `furniture=False` leave those out of what is returned. An element an asset replaces is
    /// not here; with `assets`, what is drawn instead is, which is `asset_meshes`'.
    ///
    /// Only some of them, if asked: those that draw any of `elements`, are of one of
    /// `classes`, and touch `region`, `(west, south, east, north)` in metres.
    ///
    /// `tile_size` cuts the scene into squares of the plan that many metres across,
    /// each triangle whole and in one of them, so that an edit changes the meshes of
    /// the squares it is in and no others. With it, no land is generated that is not in the
    /// `region` and nothing else is cut, as far as the ground is fixed (`fix_ground`) or the
    /// map states it: otherwise it is one triangulation, and has to be made whole.
    ///
    /// What is generated is kept until the map is edited: asking again, or after
    /// nothing but assets changed, generates nothing.
    #[pyo3(signature = (
        name = None,
        buildings = None,
        furniture = None,
        elements = None,
        classes = None,
        region = None,
        tile_size = None,
        assets = false,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn meshes(
        &mut self,
        py: Python<'_>,
        name: Option<&str>,
        buildings: Option<&str>,
        furniture: Option<bool>,
        elements: Option<Vec<String>>,
        classes: Option<Vec<String>>,
        region: Option<Box4>,
        tile_size: Option<f64>,
        assets: bool,
    ) -> PyResult<Vec<PyMesh>> {
        let classes = classes
            .into_iter()
            .flatten()
            .map(|class| {
                SemanticClass::parse(&class)
                    .ok_or_else(|| PyValueError::new_err(format!("{class:?} is no semantic class")))
            })
            .collect::<PyResult<Vec<_>>>()?;
        let town = match buildings {
            Some(word) => crate::placement(word)?.is_some(),
            None => self.drawing.buildings,
        };
        let lights = furniture.unwrap_or(self.drawing.furniture);
        for (name, wanted, held) in [
            ("buildings", town, self.drawing.buildings),
            ("furniture", lights, self.drawing.furniture),
        ] {
            if wanted && !held {
                return Err(crate::drawn_otherwise(name, true));
            }
        }
        let (mut generated, standing) = self.drawn(py, name, region, tile_size, assets)?;
        generated.retain(|mesh| match mesh.class {
            SemanticClass::Building => town,
            SemanticClass::TrafficLight | SemanticClass::TrafficSign => lights,
            _ => true,
        });
        let mut meshes: Vec<PyMesh> = generated.into_iter().map(PyMesh::generated).collect();
        if assets {
            meshes.extend(standing.into_iter().flat_map(PyMesh::of_asset));
        }
        meshes.retain(|mesh| {
            let inner = &mesh.inner;
            (classes.is_empty() || classes.contains(&inner.class))
                && elements.as_ref().is_none_or(|wanted| {
                    inner.mesh.elements.iter().any(|held| wanted.contains(held))
                })
                && touches(inner.bounds, region)
        });
        Ok(meshes)
    }

    /// Which meshes are generated, by their IDs, and those of them that are not among the
    /// `seen` of another time: `(seen, ids, meshes)`. What a scene is kept up to date with.
    #[pyo3(signature = (seen, region = None, tile_size = None))]
    fn meshes_since(
        &mut self,
        py: Python<'_>,
        seen: Option<&PySeen>,
        region: Option<Box4>,
        tile_size: Option<f64>,
    ) -> PyResult<(PySeen, Vec<String>, Vec<PyMesh>)> {
        let (mut meshes, _) = self.drawn(py, None, region, tile_size, false)?;
        meshes.retain(|mesh| touches(mesh.bounds, region));
        let before = seen.into_iter().flat_map(|seen| &seen.0);
        let before: HashMap<&str, _> = before.map(|mesh| (mesh.id.as_str(), mesh)).collect();
        let different = |mesh: &&Arc<SceneMesh>| {
            let was = before.get(mesh.id.as_str());
            was.is_none_or(|was| !Arc::ptr_eq(was, mesh) && was.digest != mesh.digest)
        };
        let different = meshes.iter().filter(different);
        let different = different.cloned().map(PyMesh::generated).collect();
        let ids = meshes.iter().map(|mesh| mesh.id.clone()).collect();
        Ok((PySeen(meshes), ids, different))
    }

    /// A number that changes when what is generated may have: when the map is edited or
    /// its surface settings are, and not when nothing but assets is.
    #[getter]
    fn surface_revision(&self) -> u64 {
        self.surface_revision
    }

    /// A number that changes whenever anything of the map does, its assets too: while it
    /// is the same, so is all there is to say of the map but what its assets' files hold.
    #[getter]
    fn revision(&self) -> u64 {
        self.revision
    }

    /// Sets how the roads' surface is built, in metres. It is the map's own from here on:
    /// `meshes`, a `SceneManager`, `export_carla` and `export_pointcloud_map` all draw the
    /// map with it, and `export_proto` writes it down.
    ///
    /// `kerb_height`, `gutter_width`; `marking_width`, `marking_rise`, and `dash_on`
    /// and `dash_off`, a broken line's paint and the gap after it; `crosswalk_bar`
    /// and `crosswalk_gap`; `stop_line_depth`; `verge_width`, `ground_extent` and
    /// `ground_cell`, the land round the roads; `relief_cell`, how fine a surface
    /// feature is drawn; and `ground_fixed`, which is `fix_ground`'s. A name that is none of these is refused.
    #[pyo3(signature = (**settings))]
    fn set_surface(&mut self, settings: Option<&Bound<'_, PyDict>>) -> PyResult<()> {
        let mut config = self.drawing.surface;
        for (key, value) in settings.into_iter().flatten() {
            let key: String = key.extract()?;
            if key == FIXED {
                config.ground_fixed = value.extract()?;
                continue;
            }
            let value: f64 = value.extract()?;
            let Some((_, field)) = SETTINGS.iter().find(|(name, _)| *name == key) else {
                let known: Vec<&str> = SETTINGS.iter().map(|(name, _)| *name).collect();
                return Err(PyValueError::new_err(format!(
                    "a surface has no setting {key:?}: it has {}",
                    known.join(", ")
                )));
            };
            *field(&mut config) = value;
        }
        if let Some((_, problem)) = config.problems().into_iter().next() {
            return Err(PyValueError::new_err(problem));
        }
        self.draw(SceneSettings {
            surface: config,
            ..self.drawing.clone()
        });
        Ok(())
    }

    /// Whether the generated `buildings` are drawn, and the traffic lights and signs, the
    /// `furniture`: in every scene of the map and everything it is exported to. What is not
    /// given stays, or is as it is of another map, the one it is to be drawn `like`: that
    /// one's surface, its looks, its overlays and its sky too. So has a map that was made
    /// anew what was said of the one before.
    #[pyo3(signature = (buildings = None, furniture = None, like = None))]
    fn set_scene(
        &mut self,
        buildings: Option<bool>,
        furniture: Option<bool>,
        like: Option<PyRef<'_, PyMap>>,
    ) -> PyResult<()> {
        if let Some(like) = like {
            let mut drawing = like.drawing.clone();
            self.rename(&mut drawing, &like.asset_root, &self.asset_root)?;
            self.draw(drawing);
        }
        self.draw(SceneSettings {
            buildings: buildings.unwrap_or(self.drawing.buildings),
            furniture: furniture.unwrap_or(self.drawing.furniture),
            ..self.drawing.clone()
        });
        Ok(())
    }

    /// How the map is drawn: `surface`, which is `surface()`, `buildings` and `furniture`;
    /// and what it looks like: `looks`, `overlays` and `environment`, which are too.
    fn scene<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("surface", self.surface(py)?)?;
        out.set_item("buildings", self.drawing.buildings)?;
        out.set_item("furniture", self.drawing.furniture)?;
        self.put_looks(&out)?;
        Ok(out)
    }

    /// How the roads' surface is built: every setting `set_surface` takes, as it is.
    fn surface<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let mut config = self.drawing.surface;
        let out = PyDict::new(py);
        for (name, field) in &SETTINGS {
            out.set_item(name, *field(&mut config))?;
        }
        out.set_item(FIXED, config.ground_fixed)?;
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

/// How far points are from a surface, `(distances, triangles, heights, under)`.
///
/// `vertices` and `points` are little-endian float64 triples and `triangles` uint32 ones,
/// as `Mesh` has them. `distances` are float64 to the nearest point of the surface, and
/// `triangles` int32, the one it is in. `heights` are float64: how high the surface is at
/// each point's own place in plan, nan where there is none, and `under`, int32, the
/// triangle that has it. Every distance is infinite and triangle -1 if there are none.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn measure<'py>(
    py: Python<'py>,
    vertices: &[u8],
    triangles: &[u8],
    points: &[u8],
) -> PyResult<(
    Bound<'py, PyBytes>,
    Bound<'py, PyBytes>,
    Bound<'py, PyBytes>,
    Bound<'py, PyBytes>,
)> {
    let positions = points_of(vertices, "vertices")?;
    let points = points_of(points, "points")?;
    let corners = corners_of(triangles, positions.len())?;
    let (mut far, mut nearest) = (Vec::new(), Vec::new());
    let (mut heights, mut under) = (Vec::new(), Vec::new());
    py.detach(|| {
        let surface = Measure::new(&positions, &corners);
        for &point in &points {
            let (distance, triangle) = surface
                .nearest(point)
                .map_or((f64::INFINITY, -1), |n| (n.distance, n.triangle as i32));
            far.extend(distance.to_le_bytes());
            nearest.extend(triangle.to_le_bytes());
            let (height, triangle) = surface
                .height(point)
                .map_or((f64::NAN, -1), |(height, n)| (height, n as i32));
            heights.extend(height.to_le_bytes());
            under.extend(triangle.to_le_bytes());
        }
    });
    Ok((
        PyBytes::new(py, &far),
        PyBytes::new(py, &nearest),
        PyBytes::new(py, &heights),
        PyBytes::new(py, &under),
    ))
}

/// Points from little-endian float64 triples.
fn points_of(data: &[u8], what: &str) -> PyResult<Vec<Point3>> {
    if data.len() % 24 != 0 {
        return Err(PyValueError::new_err(format!(
            "{what} are three float64 each"
        )));
    }
    let numbers: Vec<f64> = data
        .chunks_exact(8)
        .map(|held| f64::from_le_bytes(held.try_into().expect("eight bytes")))
        .collect();
    if numbers.iter().any(|number| !number.is_finite()) {
        return Err(PyValueError::new_err(format!(
            "{what} have to be finite numbers"
        )));
    }
    Ok(numbers
        .chunks_exact(3)
        .map(|at| Point3::new(at[0], at[1], at[2]))
        .collect())
}

/// Triangles of `count` vertices from little-endian uint32 triples.
fn corners_of(data: &[u8], count: usize) -> PyResult<Vec<[u32; 3]>> {
    let corners: Vec<u32> = data
        .chunks_exact(4)
        .map(|held| u32::from_le_bytes(held.try_into().expect("four bytes")))
        .collect();
    if data.len() % 12 != 0 || corners.iter().any(|&c| c as usize >= count) {
        return Err(PyValueError::new_err(
            "triangles are three uint32 each, and each the place of a vertex",
        ));
    }
    Ok(corners
        .chunks_exact(3)
        .map(|t| [t[0], t[1], t[2]])
        .collect())
}

/// Which triangle is seen at each pixel of a picture, and how far away it is,
/// `(triangles, depths)`: int32, -1 for none, and float64, infinite there; row by row.
///
/// `vertices` and `triangles` are as `measure` takes them, `x` right, `y` down and `z`
/// away. `lens` is `(fx, fy, cx, cy, near)`; without it `x` and `y` are pixels already.
#[pyfunction]
#[pyo3(signature = (vertices, triangles, width, height, lens=None))]
pub fn seen<'py>(
    py: Python<'py>,
    vertices: &[u8],
    triangles: &[u8],
    width: usize,
    height: usize,
    lens: Option<(f64, f64, f64, f64, f64)>,
) -> PyResult<(Bound<'py, PyBytes>, Bound<'py, PyBytes>)> {
    let positions = points_of(vertices, "vertices")?;
    let corners = corners_of(triangles, positions.len())?;
    let view = match lens {
        None => View::Flat,
        Some((fx, fy, cx, cy, near)) if near > 0.0 => View::Lens {
            focal: [fx, fy],
            middle: [cx, cy],
            near,
        },
        Some(_) => return Err(PyValueError::new_err("nothing is seen nearer than 0")),
    };
    let out = py.detach(|| raster::seen(&positions, &corners, [width, height], view));
    Ok((
        PyBytes::new(py, &bytes(out.triangles.into_iter().map(i32::to_le_bytes))),
        PyBytes::new(py, &bytes(out.depths.into_iter().map(f64::to_le_bytes))),
    ))
}
