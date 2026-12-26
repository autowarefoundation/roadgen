//! 3D models from outside, put on the map from Python; and what else is said of an
//! element beside what it is.

use std::collections::{BTreeMap, HashMap};
use std::path::PathBuf;
use std::sync::Arc;

use pyo3::exceptions::{PyFileNotFoundError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use roadgen_carla::assets as models;
use roadgen_carla::inspect::{inspect, Limits};
use roadgen_carla::levels;
use roadgen_carla::parts::{self, Files, Part};
use roadgen_core::arena::Arena;
use roadgen_core::asset::{
    Asset, AssetMode, Attachment, Evidence, EvidenceKind, JoinMode, JoinTarget, Level,
    MarkingStyle, Note, Placement, Provenance,
};
use roadgen_core::buildings::{Footprint, Frontage, Roof, RoofShape, Solid};
use roadgen_core::geometry::Point3;
use roadgen_core::id::{AssetId, LaneId, RoadId};
use roadgen_core::semantics::SemanticClass;
use roadgen_core::trace::IrRef;
use roadgen_core::Map;

use crate::scene::{touches, Box4, PyMesh};
use crate::{parse_side, point, value_error, PyMap, Source};

/// A scale: one number for all three axes, or one each.
#[derive(FromPyObject)]
pub enum Scale {
    Even(f64),
    Each((f64, f64, f64)),
}

/// What a call says of an asset; what it leaves out stays as it is.
struct Change {
    uri: Option<String>,
    elements: Option<Vec<String>>,
    position: Option<(f64, f64, f64)>,
    heading: Option<f64>,
    orientation: Option<(f64, f64, f64, f64)>,
    scale: Option<Scale>,
    semantic_class: Option<String>,
    mode: Option<String>,
    component: Option<String>,
    collision: Option<String>,
    attachment: Option<Attachments>,
    provenance: Said,
    levels: Option<HashMap<String, PathBuf>>,
    parts: Option<HashMap<String, String>>,
}

/// What a call says of where a model came from; an empty word takes it away.
struct Said {
    version: Option<String>,
    method: Option<String>,
    source: Option<String>,
    observations: Option<Vec<String>>,
}

/// How an asset is joined: at one place, or at several.
#[derive(FromPyObject)]
pub enum Attachments {
    One(PyAttachment),
    Many(Vec<PyAttachment>),
}

/// How an asset is joined to the ground, or to something else, at one place: see
/// `Map.add_asset`.
///
/// `mode` is one of
///
/// - `snap_to_surface`: the asset is moved up or down until its anchor is on the
///   ground. A tree, a bin.
/// - `extend_to_surface`: the asset stays, and its foot is carried on down. A sign
///   whose plate was seen where it is and whose post was not seen to the end.
/// - `foundation`: the asset stays, and stands on a block that reaches the ground. A
///   building, a pier.
/// - `blend_surface`: the asset stays, and an apron `width` metres across brings the
///   ground to it, vertex to vertex with the ground round it.
/// - `project_to_surface`: the asset is bent to the ground. Paint, a mat, a patch.
/// - `trim_to_surface`: what of the asset is under the surface is cut off along it. A
///   post that was modelled too long.
/// - `fill_gap`: the asset's open edges that are over the ground, by `width` at most, are
///   carried down to it. A wall whose foot was not seen.
/// - `stitch_boundary`: the asset's open edges are joined to the target's open edges
///   within `width` of them. One length of a wall to the next.
/// - `transition`: a solid is made between the outline here and the one at the named
///   place `target` is. A rail that goes on.
/// - `mark`: nothing is done. The place gets a name other assets can be joined to.
///
/// `target` is a kind of surface — `ground`, `terrain`, `road` (with its pavements and
/// kerbs), `sidewalk`, `curb`, `building`, `structure`, `any` — or one thing by its ID: an
/// element (`road/a`, `lane/a/0`, `building/b`), a mesh of the scene, an asset
/// (`asset/gantry`) or a named place of one (`asset/gantry#left`). Of several surfaces
/// of a kind over one another it is the nearest in height to the anchor.
///
/// `name` is what the place is called. `toward` is the direction what it is joined to is
/// in, along the asset's own axes, where that is not down: `(-1, 0, 0)` for a sign whose
/// back is to a wall.
///
/// `anchor` is the point of the asset, in its own frame, that belongs on the ground: the
/// middle of its foot unless it is given. `outline` is what touches the ground, as plan
/// points in that frame: the hull of its lowest part unless it is given, or, of an asset
/// joined at several anchors, of the lowest of what is nearest to this one. `width` and
/// `depth` are how far a foundation reaches past the outline and into the ground. A gap within `tolerance` is left. `cut` takes
/// the drawn ground away where the join covers it. `color`, linear RGB, is what the
/// join is made of. All in metres.
#[pyclass(name = "Attachment", module = "roadgen", frozen, eq, from_py_object)]
#[derive(Clone, PartialEq)]
pub struct PyAttachment {
    inner: Attachment,
}

#[pymethods]
impl PyAttachment {
    #[new]
    #[pyo3(signature = (
        mode,
        target = "ground",
        anchor = None,
        outline = None,
        width = None,
        depth = None,
        tolerance = 0.0,
        cut = None,
        color = None,
        name = None,
        toward = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        mode: &str,
        target: &str,
        anchor: Option<(f64, f64, f64)>,
        outline: Option<Vec<(f64, f64)>>,
        width: Option<f64>,
        depth: Option<f64>,
        tolerance: f64,
        cut: Option<bool>,
        color: Option<(f64, f64, f64)>,
        name: Option<String>,
        toward: Option<(f64, f64, f64)>,
    ) -> PyResult<Self> {
        let known = |names: Vec<&str>| names.join(", ");
        let mode = JoinMode::parse(mode).ok_or_else(|| {
            let modes = JoinMode::ALL.iter().map(|mode| mode.as_str()).collect();
            PyValueError::new_err(format!("{mode:?} is no way to join: {}", known(modes)))
        })?;
        let target = JoinTarget::parse(target).ok_or_else(|| {
            let targets = JoinTarget::KINDS.iter().map(|to| to.as_str()).collect();
            PyValueError::new_err(format!(
                "nothing is joined to {target:?}: {}, or an ID such as road/a or asset/b",
                known(targets)
            ))
        })?;
        let plain = Attachment::new(mode);
        Ok(PyAttachment {
            inner: Attachment {
                target,
                anchor: anchor.map(point),
                outline: outline.into_iter().flatten().map(|(x, y)| [x, y]).collect(),
                width: width.unwrap_or(plain.width),
                depth: depth.unwrap_or(plain.depth),
                tolerance,
                // The ground alone is cut, and that is down.
                cut: cut.unwrap_or(plain.cut && toward.is_none()),
                color: color.map(|(r, g, b)| [r, g, b]),
                name,
                toward: toward.map(|(x, y, z)| [x, y, z]),
                ..plain
            },
        })
    }

    /// Everything it says, by name: what `Attachment(**…)` takes.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let held = &self.inner;
        let out = PyDict::new(py);
        out.set_item("mode", held.mode.as_str())?;
        out.set_item("target", held.target.as_str())?;
        out.set_item("anchor", held.anchor.map(|at| (at.x, at.y, at.z)))?;
        let outline: Vec<(f64, f64)> = held.outline.iter().map(|&[x, y]| (x, y)).collect();
        out.set_item("outline", outline)?;
        out.set_item("width", held.width)?;
        out.set_item("depth", held.depth)?;
        out.set_item("tolerance", held.tolerance)?;
        out.set_item("cut", held.cut)?;
        out.set_item("color", held.color.map(|[r, g, b]| (r, g, b)))?;
        out.set_item("name", &held.name)?;
        out.set_item("toward", held.toward.map(|[x, y, z]| (x, y, z)))?;
        Ok(out)
    }

    fn __repr__(&self) -> String {
        format!(
            "Attachment(mode={:?}, target={:?})",
            self.inner.mode.as_str(),
            self.inner.target.as_str()
        )
    }
}

pub(crate) fn element(text: &str) -> PyResult<IrRef> {
    IrRef::parse(text).ok_or_else(|| {
        PyValueError::new_err(format!(
            "{text:?} is no element's ID: one is printed as `object/…`, `building/…`, `road/…`"
        ))
    })
}

fn wanted(assets: &Option<Vec<String>>, asset: &Asset) -> bool {
    let id = asset.id.as_str();
    let named = |held: &String| held == id || Some(held.as_str()) == id.strip_prefix("asset/");
    assets.as_ref().is_none_or(|held| held.iter().any(named))
}

fn asset_id(id: &str) -> PyResult<AssetId> {
    if id.trim().is_empty() || id.trim_start_matches("asset/").is_empty() {
        return Err(PyValueError::new_err("an asset needs a name"));
    }
    Ok(AssetId::parse_printed(id))
}

impl PyMap {
    /// The assets, wherever the map keeps them.
    pub(crate) fn assets_held(&self) -> &Arena<AssetId, Asset> {
        match &self.source {
            Source::Built(builder) => builder.assets(),
            Source::Read { map, .. } => &map.as_map().assets,
        }
    }

    fn asset_held(&self, id: &str) -> PyResult<Asset> {
        let id = asset_id(id)?;
        self.assets_held()
            .get(&id)
            .cloned()
            .ok_or_else(|| PyValueError::new_err(format!("no such asset: {id}")))
    }

    /// Takes a note of an asset, of evidence or of a line's paint, and on the map as it
    /// was built if it was: they have no say in what is built, and an asset being fitted
    /// is moved many times.
    pub(crate) fn note(&mut self, note: Note) {
        self.fingerprint = None;
        self.revision = crate::next_revision();
        if matches!(note, Note::MarkingStyle(_)) {
            self.redraw();
        }
        if let Some(built) = &mut self.built {
            if Arc::make_mut(built).note(note.clone()).is_err() {
                // Refused when the map is next asked for, as anything else wrong is.
                self.built = None;
            }
        }
        match &mut self.source {
            Source::Built(builder) => Arc::make_mut(builder).note(note),
            Source::Read { map, .. } => Arc::make_mut(map).as_map_mut().note(note),
        }
    }

    /// The assets, read and joined to the ground: all, or those that touch a region.
    fn standing(
        &mut self,
        py: Python<'_>,
        measure: bool,
        region: Option<Box4>,
    ) -> PyResult<Vec<roadgen_carla::SceneAsset>> {
        let config = self.carla_config(None, None, None, None, None, None, None, None)?;
        let map = self.built.as_ref().expect("just built");
        let joined = map.assets.iter().any(|asset| !asset.attachments.is_empty());
        let none = roadgen_carla::Surface::default();
        let reaches = match joined || measure {
            true => self.ensure_ground(py, &config, region),
            false => Vec::new(),
        };
        let surface = self.scene.as_ref().map_or(&none, |kept| &kept.surface);
        let map = self.built.as_ref().expect("just built");
        let mut standing = surface
            .stand(map, &config, &mut self.shelf, measure, &reaches)
            .map_err(value_error)?;
        standing.retain(|entry| touches(entry.bounds(), region));
        Ok(standing)
    }

    /// `asset` with what `change` says of it, its file looked at again when it is
    /// named again.
    fn changed(&self, mut asset: Asset, change: Change) -> PyResult<Asset> {
        let named = change.uri.is_some() || change.elements.is_some() || change.parts.is_some();
        if let Some(uri) = change.uri {
            asset.uri = uri.replace('\\', "/");
            let path = models::path_of(&asset, &self.asset_root);
            let files = Files::look(&path).map_err(|error| {
                PyFileNotFoundError::new_err(format!(
                    "{}: {error}. A relative file is looked for under `asset_root`",
                    path.display()
                ))
            })?;
            asset.sha256 = Some(files.whole.clone());
        }
        if let Some(elements) = change.elements {
            asset.elements = elements
                .iter()
                .map(|text| element(text))
                .collect::<PyResult<_>>()?;
        }
        if let Some(position) = change.position {
            asset.placement.position = point(position);
        }
        match (change.heading, change.orientation) {
            (Some(_), Some(_)) => {
                return Err(PyValueError::new_err(
                    "an asset has a heading or an orientation, not both",
                ))
            }
            (Some(heading), None) => {
                let upright = Placement::upright(asset.placement.position, heading);
                asset.placement.orientation = upright.orientation;
            }
            (None, Some((w, x, y, z))) => {
                let norm = (w * w + x * x + y * y + z * z).sqrt();
                if !norm.is_finite() || norm < 1e-9 {
                    return Err(PyValueError::new_err(
                        "an orientation is a quaternion (w, x, y, z) that is not all zeros",
                    ));
                }
                asset.placement.orientation = [w, x, y, z].map(|q| q / norm);
            }
            (None, None) => {}
        }
        match change.scale {
            Some(Scale::Even(scale)) => asset.placement.scale = [scale; 3],
            Some(Scale::Each((x, y, z))) => asset.placement.scale = [x, y, z],
            None => {}
        }
        if let Some(class) = change.semantic_class {
            asset.class = SemanticClass::parse(&class).ok_or_else(|| {
                let known: Vec<&str> = SemanticClass::ALL.iter().map(|c| c.as_str()).collect();
                PyValueError::new_err(format!(
                    "{class:?} is no semantic class: {}",
                    known.join(", ")
                ))
            })?;
        }
        if let Some(mode) = change.mode {
            asset.mode = AssetMode::parse(&mode).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "an asset can `replace` what is generated or be `add`ed to it, not {mode:?}"
                ))
            })?;
        }
        if let Some(component) = change.component {
            asset.component = Some(component).filter(|part| !part.is_empty());
        }
        if let Some(collision) = change.collision {
            let uri = Some(collision.replace('\\', "/")).filter(|uri| !uri.is_empty());
            if let Some(uri) = &uri {
                let path = self.asset_root.join(uri);
                if !path.is_file() {
                    return Err(PyFileNotFoundError::new_err(path.display().to_string()));
                }
            }
            asset.collision = uri;
        }
        if let Some(attachment) = change.attachment {
            asset.attachments = match attachment {
                Attachments::One(one) => vec![one.inner],
                Attachments::Many(many) => many.into_iter().map(|held| held.inner).collect(),
            };
        }
        if let Some(files) = change.levels {
            asset.levels.clear();
            for (word, file) in files {
                let level = Level::parse(&word).ok_or_else(|| {
                    let known = Level::ALL.map(Level::as_str).join(", ");
                    PyValueError::new_err(format!("a level is one of {known}, not {word:?}"))
                })?;
                let uri = file.to_string_lossy().replace('\\', "/");
                looked_at(&self.asset_root.join(&uri))?;
                asset.levels.insert(level, uri);
            }
        }
        if let Some(parts) = change.parts {
            asset.parts = parts
                .into_iter()
                .map(|(part, text)| Ok((part, element(&text)?)))
                .collect::<PyResult<_>>()?;
        }
        if named && !asset.parts.is_empty() {
            let path = models::path_of(&asset, &self.asset_root);
            let model = models::load(&path).map_err(value_error)?;
            models::check_parts(&asset, &model, &path).map_err(value_error)?;
        }
        let said = change.provenance;
        for (held, word) in [
            (&mut asset.provenance.version, said.version),
            (&mut asset.provenance.method, said.method),
            (&mut asset.provenance.source, said.source),
        ] {
            if let Some(word) = word {
                *held = Some(word).filter(|word| !word.is_empty());
            }
        }
        if let Some(observations) = said.observations {
            asset.provenance.observations = observations;
        }
        Ok(asset)
    }
}

/// A model's file and those it names, as `asset_model` has them.
fn files_of<'py>(
    py: Python<'py>,
    path: &std::path::Path,
    parts: &[Part],
) -> PyResult<Vec<Bound<'py, PyDict>>> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let own = std::iter::once((name.as_ref(), path));
    own.chain(parts.iter().map(|part| (part.name.as_str(), &*part.path)))
        .map(|(name, path)| {
            let held = PyDict::new(py);
            held.set_item("name", name)?;
            held.set_item("path", path.to_string_lossy())?;
            held.set_item("there", path.is_file())?;
            Ok(held)
        })
        .collect()
}

/// The files a model is in, `file` first and then those it names, as `Map.asset_model`
/// has them.
#[pyfunction]
pub fn model_files(py: Python<'_>, file: PathBuf) -> PyResult<Vec<Bound<'_, PyDict>>> {
    files_of(py, &file, &looked_at(&file)?.parts)
}

/// The digest of a model, of all the files it is in: what `Map.add_asset` keeps.
#[pyfunction]
pub fn model_digest(file: PathBuf) -> PyResult<String> {
    Ok(looked_at(&file)?.whole.clone())
}

fn looked_at(file: &std::path::Path) -> PyResult<Arc<Files>> {
    Files::look(file)
        .map_err(|error| PyFileNotFoundError::new_err(format!("{}: {error}", file.display())))
}

/// A model at each level that is made of it, by its name, as the bytes of a `.glb`; its
/// nodes too, if there are `parts`.
#[pyfunction]
#[pyo3(signature = (file, parts = false))]
pub fn _model_levels(py: Python<'_>, file: PathBuf, parts: bool) -> PyResult<Bound<'_, PyDict>> {
    let made = py
        .detach(|| levels::made(&file, parts))
        .map_err(value_error)?;
    let out = PyDict::new(py);
    for (level, bytes) in made {
        out.set_item(level.as_str(), PyBytes::new(py, &bytes))?;
    }
    Ok(out)
}

/// What a model takes: its vertices, its triangles, and of each of its pictures the digest
/// and how many texels wide and high it is.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn _model_cost(file: PathBuf) -> PyResult<(usize, usize, Vec<(String, (u32, u32))>)> {
    let model = models::load(&file).map_err(value_error)?;
    let pictures = model.images.iter().filter_map(|image| {
        let [wide, high] = levels::picture_size(&image.bytes)?;
        Some((models::digest(&image.bytes), (wide, high)))
    });
    Ok((
        model.mesh.positions.len(),
        model.mesh.triangle_count(),
        pictures.collect(),
    ))
}

/// How many texels wide and high a PNG or a JPEG is.
#[pyfunction]
pub fn _picture_size(file: PathBuf) -> PyResult<Option<(u32, u32)>> {
    Ok(levels::picture_size(&std::fs::read(file)?).map(|[wide, high]| (wide, high)))
}

/// The bytes of `file`, which a model has as `name`, with other names for the files it
/// names; and which of those it did.
#[pyfunction]
pub fn _renamed<'py>(
    py: Python<'py>,
    file: PathBuf,
    name: &str,
    names: HashMap<String, String>,
) -> PyResult<(Bound<'py, PyBytes>, Vec<String>)> {
    let (bytes, found) = parts::renamed(&file, &std::fs::read(&file)?, name, &names);
    Ok((PyBytes::new(py, &bytes), found.into_iter().collect()))
}

fn asset_dict<'py>(py: Python<'py>, asset: &Asset) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    let at = asset.placement.position;
    let [w, x, y, z] = asset.placement.orientation;
    let [sx, sy, sz] = asset.placement.scale;
    out.set_item("id", asset.id.as_str())?;
    out.set_item("uri", &asset.uri)?;
    out.set_item("sha256", asset.sha256.as_deref())?;
    let elements: Vec<String> = asset.elements.iter().map(ToString::to_string).collect();
    out.set_item("elements", elements)?;
    out.set_item("position", (at.x, at.y, at.z))?;
    out.set_item("orientation", (w, x, y, z))?;
    out.set_item("heading", asset.placement.heading())?;
    out.set_item("scale", (sx, sy, sz))?;
    out.set_item("semantic_class", asset.class.as_str())?;
    out.set_item("mode", asset.mode.as_str())?;
    out.set_item("component", asset.component.as_deref())?;
    out.set_item("collision", asset.collision.as_deref())?;
    let from = &asset.provenance;
    out.set_item("version", from.version.as_deref())?;
    out.set_item("method", from.method.as_deref())?;
    out.set_item("source", from.source.as_deref())?;
    out.set_item("observations", &from.observations)?;
    let levels = PyDict::new(py);
    for (level, file) in &asset.levels {
        levels.set_item(level.as_str(), file)?;
    }
    out.set_item("levels", levels)?;
    let parts = PyDict::new(py);
    for (part, element) in &asset.parts {
        parts.set_item(part, element.to_string())?;
    }
    out.set_item("parts", parts)?;
    // As `add_asset` takes it: none, the one, or the list.
    let wrapped = |inner: &Attachment| PyAttachment {
        inner: inner.clone(),
    };
    match &asset.attachments[..] {
        [] => out.set_item("attachment", py.None())?,
        [one] => out.set_item("attachment", wrapped(one))?,
        many => {
            let many: Vec<PyAttachment> = many.iter().map(wrapped).collect();
            out.set_item("attachment", many)?;
        }
    }
    Ok(out)
}

#[pymethods]
impl PyMap {
    /// Where the files of the map's assets are kept: what a relative `file` is
    /// relative to, and the looks' pictures. What is named already is looked for in the
    /// new one when it is set. The working directory, until it is set; the document's own
    /// directory for a map `read_proto` read.
    #[getter]
    fn asset_root(&self) -> PathBuf {
        self.asset_root.clone()
    }

    #[setter]
    pub(crate) fn set_asset_root(&mut self, directory: PathBuf) {
        // The assets themselves are the map's and have not changed.
        if self.asset_root != directory {
            self.asset_root = directory;
            self.revision = crate::next_revision();
        }
    }

    /// Puts a 3D model on the map: a `.glb`, `.gltf` or `.obj`, modelled in metres
    /// with its foot at the origin, `z` up, and `+x` the way it faces. (glTF is `y`
    /// up; its exporters and readers turn it, and so does this.) Returns its ID.
    ///
    /// `elements` are the IDs of what it is the model of, any number of them. With
    /// `mode="replace"`, the default for a model of something, nothing is generated in
    /// their place; with `"add"`, the default for a model of nothing the map has, it
    /// stands beside whatever is. A road, a lane, the land and paint are always
    /// generated and can only be added to.
    ///
    /// Where a single element is named, `position`, `heading` and `semantic_class`
    /// left out are the ones `brief` gives for it. `heading` is radians anticlockwise
    /// from east; `orientation`, instead of it, a quaternion `(w, x, y, z)`; `scale`
    /// one number or three. The model is scaled, turned and moved by these once, and
    /// by nothing else.
    ///
    /// `component` is the part of its elements it is the model of, when it is not the
    /// whole of them: `pole`, `arm`, `head` or `lamps` of a traffic light, `pole` or
    /// `plate` of a sign. The other parts stay generated, and it is modelled in the
    /// frame of the whole. `collision` is a plainer model to collide with.
    /// `attachment`, an `Attachment` or a list of them, one for each place, is how it
    /// meets the ground and whatever else it is joined to; an asset with none stands where
    /// it is put. The first that snaps moves it; none can move it again.
    ///
    /// `version`, `method`, `source` and `observations` are for whoever asks later where
    /// the model came from: which one it is, how and from what it was made, and what it was
    /// seen in. Nothing is worked out from them.
    ///
    /// `levels` has the files of plainer models of the same thing, by `middle`, `low` and
    /// `proxy`, for a `Detail` to draw it by from far away.
    ///
    /// `parts` says of a model of several elements which part of it is which: the ID of one
    /// of them by `material:` or `node:` and its name in the file. What is under a node is
    /// the node's, and a surface in such a material the material's before that. What is in
    /// none is not known to be of any, and is so in the masks.
    ///
    /// The same `asset_id` again puts the new model in place of the old one.
    #[pyo3(signature = (
        asset_id,
        file,
        elements = None,
        position = None,
        heading = None,
        orientation = None,
        scale = None,
        semantic_class = None,
        mode = None,
        component = None,
        collision = None,
        attachment = None,
        version = None,
        method = None,
        source = None,
        observations = None,
        levels = None,
        parts = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_asset(
        &mut self,
        asset_id: &str,
        file: PathBuf,
        elements: Option<Vec<String>>,
        position: Option<(f64, f64, f64)>,
        heading: Option<f64>,
        orientation: Option<(f64, f64, f64, f64)>,
        scale: Option<Scale>,
        semantic_class: Option<String>,
        mode: Option<String>,
        component: Option<String>,
        collision: Option<PathBuf>,
        attachment: Option<Attachments>,
        version: Option<String>,
        method: Option<String>,
        source: Option<String>,
        observations: Option<Vec<String>>,
        levels: Option<HashMap<String, PathBuf>>,
        parts: Option<HashMap<String, String>>,
    ) -> PyResult<String> {
        let id = self::asset_id(asset_id)?;
        let elements = elements.unwrap_or_default();
        let unplaced = position.is_none()
            || (heading.is_none() && orientation.is_none())
            || semantic_class.is_none();
        let mut asset = Asset {
            id: id.clone(),
            uri: String::new(),
            sha256: None,
            placement: Placement::upright(Point3::ORIGIN, 0.0),
            class: SemanticClass::Other,
            mode: match elements.is_empty() {
                true => AssetMode::Add,
                false => AssetMode::Replace,
            },
            elements: Vec::new(),
            component: None,
            collision: None,
            attachments: Vec::new(),
            provenance: Provenance::default(),
            levels: BTreeMap::new(),
            parts: BTreeMap::new(),
        };
        if let ([only], true) = (&elements[..], unplaced) {
            let only = element(only)?;
            let config = self.carla_config(None, None, None, None, None, None, None, None)?;
            let map = self.built.as_ref().expect("just built");
            if let Some(brief) = roadgen_carla::brief(map, &only, component.as_deref(), &config) {
                asset.placement = Placement::upright(brief.position, brief.heading);
                asset.class = brief.class;
            } else if position.is_none() {
                return Err(PyValueError::new_err(format!(
                    "{only} does not say where a model of it stands: give a `position`"
                )));
            }
        } else if position.is_none() {
            return Err(PyValueError::new_err(
                "an asset needs a `position`: only the model of a single element has one \
                 to fall back on",
            ));
        }
        let asset = self.changed(
            asset,
            Change {
                uri: Some(file.to_string_lossy().into_owned()),
                elements: Some(elements),
                position,
                heading,
                orientation,
                scale,
                semantic_class,
                mode,
                component,
                collision: collision.map(|file| file.to_string_lossy().into_owned()),
                attachment,
                provenance: Said {
                    version,
                    method,
                    source,
                    observations,
                },
                levels,
                parts,
            },
        )?;
        self.note(Note::Asset(Box::new(asset)));
        Ok(id.to_string())
    }

    /// What an asset is a file of: `files`, every one, its own first, each with its `name`
    /// — relative to the first — its `path`, and whether it is `there`; `materials`, each
    /// with its `name`, `color`, `roughness` and whether it has a `picture`; `triangles`;
    /// and `bounds`, in the model's own frame.
    fn asset_model<'py>(&self, py: Python<'py>, asset_id: &str) -> PyResult<Bound<'py, PyDict>> {
        let asset = self.asset_held(asset_id)?;
        let path = models::path_of(&asset, &self.asset_root);
        let model = models::load(&path).map_err(value_error)?;
        let out = PyDict::new(py);
        out.set_item("files", files_of(py, &path, &model.files.parts)?)?;
        let materials = model.materials.iter().map(|material| {
            let held = PyDict::new(py);
            let [r, g, b] = material.color;
            held.set_item("name", &material.name)?;
            held.set_item("color", (r, g, b))?;
            held.set_item("roughness", material.roughness)?;
            held.set_item("picture", material.image.is_some())?;
            Ok(held)
        });
        out.set_item("materials", materials.collect::<PyResult<Vec<_>>>()?)?;
        out.set_item("triangles", model.mesh.triangles.len())?;
        let [low, high] = model.bounds.map(|[x, y, z]| (x, y, z));
        out.set_item("bounds", (low, high))?;
        Ok(out)
    }

    /// Changes what is given of an asset and leaves the rest: its pose while it is
    /// being fitted, its `file` when it has been modelled again. `attachment=[]` leaves it
    /// joined to nothing.
    #[pyo3(signature = (
        asset_id,
        file = None,
        elements = None,
        position = None,
        heading = None,
        orientation = None,
        scale = None,
        semantic_class = None,
        mode = None,
        component = None,
        collision = None,
        attachment = None,
        version = None,
        method = None,
        source = None,
        observations = None,
        levels = None,
        parts = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn update_asset(
        &mut self,
        asset_id: &str,
        file: Option<PathBuf>,
        elements: Option<Vec<String>>,
        position: Option<(f64, f64, f64)>,
        heading: Option<f64>,
        orientation: Option<(f64, f64, f64, f64)>,
        scale: Option<Scale>,
        semantic_class: Option<String>,
        mode: Option<String>,
        component: Option<String>,
        collision: Option<PathBuf>,
        attachment: Option<Attachments>,
        version: Option<String>,
        method: Option<String>,
        source: Option<String>,
        observations: Option<Vec<String>>,
        levels: Option<HashMap<String, PathBuf>>,
        parts: Option<HashMap<String, String>>,
    ) -> PyResult<()> {
        let asset = self.asset_held(asset_id)?;
        let asset = self.changed(
            asset,
            Change {
                uri: file.map(|file| file.to_string_lossy().into_owned()),
                elements,
                position,
                heading,
                orientation,
                scale,
                semantic_class,
                mode,
                component,
                collision: collision.map(|file| file.to_string_lossy().into_owned()),
                attachment,
                provenance: Said {
                    version,
                    method,
                    source,
                    observations,
                },
                levels,
                parts,
            },
        )?;
        self.note(Note::Asset(Box::new(asset)));
        Ok(())
    }

    /// Takes an asset off the map. What it replaced is generated again.
    fn remove_asset(&mut self, asset_id: &str) -> PyResult<()> {
        let id = self.asset_held(asset_id)?.id;
        self.note(Note::NoAsset(id));
        Ok(())
    }

    /// Every asset on the map, each with its ID, file, elements, pose, semantic class
    /// and mode.
    fn assets<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let assets = self.assets_held();
        assets.iter().map(|asset| asset_dict(py, asset)).collect()
    }

    fn asset<'py>(&self, py: Python<'py>, asset_id: &str) -> PyResult<Bound<'py, PyDict>> {
        asset_dict(py, &self.asset_held(asset_id)?)
    }

    /// The assets' own meshes, read from their files and standing where they are
    /// placed, each followed by the one that joins it to the ground if one does, in the
    /// map's frame like `meshes`' — whose list they complete. Only those of `assets`, if
    /// asked, and of the ones that touch `region`.
    #[pyo3(signature = (assets = None, region = None))]
    fn asset_meshes(
        &mut self,
        py: Python<'_>,
        assets: Option<Vec<String>>,
        region: Option<Box4>,
    ) -> PyResult<Vec<PyMesh>> {
        let standing = self.standing(py, false, region)?;
        Ok(standing
            .into_iter()
            .filter(|entry| wanted(&assets, &entry.asset))
            .flat_map(PyMesh::of_asset)
            .collect())
    }

    /// What there is to know of every asset without its triangles, for whoever keeps a
    /// scene and wants to know what of it has changed: its ID and `elements`, `file`,
    /// the path it is read from, and `sha256`; `semantic_class`; `position`,
    /// `orientation` and `scale` once joined to the ground; `component` and
    /// `collision`; and `join` and `draped`, the digests of the mesh made where it
    /// meets the ground and of its own bent to it or trimmed, with the `grounds` they depend on;
    /// and `bounds`, a box it is within. Of the ones that touch `region`, if asked, for
    /// which no more of the ground is generated than they need.
    #[pyo3(signature = (region = None))]
    fn asset_states<'py>(
        &mut self,
        py: Python<'py>,
        region: Option<Box4>,
    ) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let standing = self.standing(py, false, region)?;
        let root = self.asset_root.clone();
        let hex = |mesh: &roadgen_carla::mesh::Mesh, colors: &[[f64; 3]]| {
            models::hex(&roadgen_carla::scene::digest_of(mesh)) + &format!("{colors:?}")
        };
        let colors = |paints: &[models::ModelMaterial]| -> Vec<[f64; 3]> {
            paints.iter().map(|paint| paint.color).collect()
        };
        standing
            .iter()
            .map(|entry| {
                let out = asset_dict(py, &entry.asset)?;
                let file = models::path_of(&entry.asset, &root);
                out.set_item("file", file.to_string_lossy())?;
                out.set_item("sha256", &entry.model.files.whole)?;
                let join = entry.join.as_ref();
                out.set_item(
                    "join",
                    join.map(|join| hex(&join.mesh, &colors(&join.paints))),
                )?;
                let draped = entry.draped.as_ref();
                out.set_item("draped", draped.map(|mesh| hex(mesh, &[])))?;
                out.set_item("grounds", &entry.contact.grounds)?;
                out.set_item("bounds", entry.bounds())?;
                Ok(out)
            })
            .collect()
    }

    /// How each asset meets the ground, by its ID: `gap`, how far its anchor was above
    /// the ground before anything was done about it, or `None` with no ground there;
    /// `position`, where it stands once joined; `grounds`, the `id`s of the meshes it
    /// was joined to, meshes and assets; `joined`, whether a mesh was made there; and
    /// `anchors`, how each of its attachments came out, in order: `name`, `mode` and
    /// `target`; `position`, where its anchor is now; `gap`, how far off it was, and
    /// `left`, how far it still is; and `outcome`, which is `met`, `unmet` (further off
    /// than its tolerance), `no_target` (nothing on the map has that ID) or `no_surface`
    /// (there is none of it there). `gap` is the first attachment's, and `mode` too.
    fn contacts<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for entry in self.standing(py, true, None)? {
            let held = PyDict::new(py);
            let at = entry.asset.placement.position;
            held.set_item("gap", entry.contact.gap)?;
            held.set_item("position", (at.x, at.y, at.z))?;
            held.set_item("grounds", &entry.contact.grounds)?;
            held.set_item("joined", entry.join.is_some())?;
            let first = entry.asset.attachments.first();
            held.set_item("mode", first.map(|held| held.mode.as_str()))?;
            let anchors = entry.contact.sites.iter().map(|site| {
                let held = PyDict::new(py);
                held.set_item("name", &site.name)?;
                held.set_item("mode", site.mode.as_str())?;
                held.set_item("target", site.target.as_str())?;
                held.set_item("position", (site.at.x, site.at.y, site.at.z))?;
                held.set_item("gap", site.gap)?;
                held.set_item("left", site.left)?;
                held.set_item("outcome", site.outcome.as_str())?;
                Ok(held)
            });
            held.set_item("anchors", anchors.collect::<PyResult<Vec<_>>>()?)?;
            out.set_item(entry.asset.id.as_str(), held)?;
        }
        Ok(out)
    }

    /// What is wrong with how the assets stand, worst place of each: a list of `asset`,
    /// `kind`, `value`, `limit`, `position`, `attachment` — its place in the asset's list,
    /// or `None` — and `with`, the mesh or asset it is with. Measured on the meshes as they
    /// are drawn. Empty when nothing is. By `kind`, `value` is
    ///
    /// - `missing_target`, `missing_surface`: `None`. The map has nothing of the ID an
    ///   attachment names, or none of what it is to be joined to is there.
    /// - `unmet`: how far off an attachment came out, more than its tolerance.
    /// - `floating`: how far the lowest corner of a foot is over the ground, and `gap` the
    ///   highest where the lowest is on it; from `floating` metres on.
    /// - `penetration`: how deep a foot is in the ground, from `sunk` on.
    /// - `boundary_discontinuity`: how far an edge of a join is from anything, from
    ///   `crack` on.
    /// - `normal_discontinuity`: by how many degrees an apron or a stitched strip turns
    ///   from what it runs on into, from `fold` on.
    /// - `z_fighting`: how many square metres of the asset or its join lie within `flicker`
    ///   of a generated face that looks the same way.
    /// - `road_intrusion`: how high the lowest of it over a carriageway is, when that is
    ///   less than `clearance`. Not asked of paint and of road.
    /// - `overlap`: how thick what it has in common with another asset is, from `overlap`
    ///   on; `with` is that asset, the worst of them. Not asked of two that are joined to
    ///   one another or drawn for one element, and only of what has an inside.
    #[pyo3(signature = (
        assets = None,
        floating = 0.05,
        sunk = 0.3,
        crack = 0.005,
        fold = 45.0,
        flicker = 0.002,
        clearance = 4.5,
        overlap = 0.05,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn inspect_joins<'py>(
        &mut self,
        py: Python<'py>,
        assets: Option<Vec<String>>,
        floating: f64,
        sunk: f64,
        crack: f64,
        fold: f64,
        flicker: f64,
        clearance: f64,
        overlap: f64,
    ) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let limits = Limits {
            floating,
            sunk,
            crack,
            fold,
            flicker,
            clearance,
            overlap,
        };
        let standing = self.standing(py, true, None)?;
        let map = self.built.as_ref().expect("just built");
        let Some(kept) = &self.scene else {
            return Ok(Vec::new());
        };
        let wanted = |asset: &Asset| wanted(&assets, asset);
        let found = inspect(&kept.surface, map, &standing, wanted, &limits);
        let told = found.into_iter().map(|finding| {
            let out = PyDict::new(py);
            out.set_item("asset", finding.asset.as_str())?;
            out.set_item("kind", finding.fault.as_str())?;
            let value = Some(finding.value).filter(|value| value.is_finite());
            out.set_item("value", value)?;
            out.set_item("limit", finding.limit)?;
            out.set_item("position", (finding.at.x, finding.at.y, finding.at.z))?;
            out.set_item("attachment", finding.attachment)?;
            out.set_item("with", finding.with)?;
            Ok(out)
        });
        told.collect()
    }

    /// How an element is drawn: `procedural`, `explicit` — by an asset alone — or
    /// `hybrid`, by both.
    fn generation(&mut self, element: &str) -> PyResult<&'static str> {
        let element = self::element(element)?;
        self.ensure_built()?;
        let map = self.built.as_ref().expect("just built");
        if !map.holds(&element) {
            return Err(PyValueError::new_err(format!("no such element: {element}")));
        }
        Ok(map.generation_of(&element).as_str())
    }

    /// What somebody modelling `element` has to know: `kind` (a sign's code, a
    /// building's kind) and `semantic_class`; `position` and `heading`, where the
    /// model's origin goes and which way its `+x` points; `low` and `high`, the
    /// corners of the generated shape's box in the model's own frame; and for a
    /// building its `outline` on the ground there. `None` for something that is not
    /// modelled — a road, the land.
    ///
    /// A model made to these and given to `add_asset` with no pose stands exactly
    /// where the generated shape did.
    ///
    /// With `component`, of that part of it: the same position and heading, and the
    /// part's own box.
    #[pyo3(signature = (element, component = None))]
    fn brief<'py>(
        &mut self,
        py: Python<'py>,
        element: &str,
        component: Option<&str>,
    ) -> PyResult<Option<Bound<'py, PyDict>>> {
        let element = self::element(element)?;
        let config = self.carla_config(None, None, None, None, None, None, None, None)?;
        let map = self.built.as_ref().expect("just built");
        if !map.holds(&element) {
            return Err(PyValueError::new_err(format!("no such element: {element}")));
        }
        let Some(brief) = roadgen_carla::brief(map, &element, component, &config) else {
            return Ok(None);
        };
        let out = PyDict::new(py);
        let [a, b, c] = brief.low;
        let [d, e, f] = brief.high;
        out.set_item("element", element.to_string())?;
        out.set_item("kind", brief.kind)?;
        out.set_item("semantic_class", brief.class.as_str())?;
        out.set_item(
            "position",
            (brief.position.x, brief.position.y, brief.position.z),
        )?;
        out.set_item("heading", brief.heading)?;
        out.set_item("low", (a, b, c))?;
        out.set_item("high", (d, e, f))?;
        let outline: Vec<(f64, f64)> = brief.outline.iter().map(|&[x, y]| (x, y)).collect();
        out.set_item("outline", outline)?;
        Ok(Some(out))
    }

    /// Says how an element or an asset came to be on the map: `kind` is `observed` —
    /// a sensor saw it — or `inferred`, filled in; `confidence` is 0 to 1; `source`
    /// what it was seen in or worked out from, in any words.
    #[pyo3(signature = (element, kind, confidence = None, source = None))]
    fn set_evidence(
        &mut self,
        element: &str,
        kind: &str,
        confidence: Option<f64>,
        source: Option<String>,
    ) -> PyResult<()> {
        let kind = EvidenceKind::parse(kind).ok_or_else(|| {
            PyValueError::new_err(format!(
                "something is `observed` or `inferred`, not {kind:?}"
            ))
        })?;
        self.note(Note::Evidence(Evidence {
            element: self::element(element)?,
            kind,
            confidence,
            source,
        }));
        Ok(())
    }

    /// What `set_evidence` said, by element: `kind`, `confidence` and `source`.
    fn evidence<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        self.ensure_built()?;
        let map: &Map = self.built.as_ref().expect("just built");
        let out = PyDict::new(py);
        for held in &map.evidence {
            let entry = PyDict::new(py);
            entry.set_item("kind", held.kind.as_str())?;
            entry.set_item("confidence", held.confidence)?;
            entry.set_item("source", held.source.as_deref())?;
            out.set_item(held.element.to_string(), entry)?;
        }
        Ok(out)
    }

    /// Says how one boundary of one lane is painted, where that is not how
    /// `set_surface` has every line: `side` is `left` or `right` along the road's
    /// reference line; `width` in metres; `dash` a broken line's paint and the gap
    /// after it; `offset` how far the paint is from the boundary, metres to the left.
    /// The boundary itself, which the HD maps are written from, does not move.
    /// `phase` is where along the line a dash begins, metres from its start; dashes are
    /// centred on the line unless it is given.
    #[pyo3(signature = (lane, side, width = None, dash = None, offset = 0.0, phase = None))]
    fn set_marking_style(
        &mut self,
        lane: &str,
        side: &str,
        width: Option<f64>,
        dash: Option<(f64, f64)>,
        offset: f64,
        phase: Option<f64>,
    ) -> PyResult<()> {
        let style = MarkingStyle {
            lane: LaneId::parse_printed(lane),
            side: parse_side(side)?,
            width,
            dash,
            offset,
            phase,
        };
        self.note(Note::MarkingStyle(style));
        Ok(())
    }

    /// Stands a building where one was seen: `outline` is its corners on the ground,
    /// `height` its walls', `kind` what it is. A `roof` other than `flat` — `skillion`,
    /// `gabled`, `hipped`, `pyramidal` — rises `roof_height` more, its ridge along
    /// `roof_direction`, radians from east. `road` is the ID of the road it fronts,
    /// and `station` where along it. Returns its ID.
    #[pyo3(signature = (
        name,
        outline,
        height,
        kind = "building",
        roof = "flat",
        roof_height = 0.0,
        roof_direction = 0.0,
        levels = None,
        road = None,
        station = 0.0,
        side = "right",
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_building(
        &mut self,
        name: &str,
        outline: Vec<(f64, f64, f64)>,
        height: f64,
        kind: &str,
        roof: &str,
        roof_height: f64,
        roof_direction: f64,
        levels: Option<u32>,
        road: Option<&str>,
        station: f64,
        side: &str,
    ) -> PyResult<String> {
        let footprint = Footprint::new(outline.into_iter().map(point)).map_err(value_error)?;
        let shape = RoofShape::parse(roof)
            .ok_or_else(|| PyValueError::new_err(format!("unknown roof shape {roof:?}")))?;
        let solid = Solid::prism(footprint, height).with_roof(Roof {
            shape,
            height: roof_height,
            direction: roof_direction,
        });
        let frontage = match road {
            Some(road) => Some(Frontage {
                road: RoadId::parse_printed(road),
                side: parse_side(side)?,
                station,
            }),
            None => None,
        };
        let levels = levels.unwrap_or((height / 3.0).round().max(1.0) as u32);
        let id = self
            .builder_mut()?
            .add_building(name, kind, solid, levels, frontage)
            .map_err(value_error)?;
        self.invalidate();
        Ok(id.to_string())
    }
}
