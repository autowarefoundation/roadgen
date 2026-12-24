//! 3D models from outside, put on the map from Python; and what else is said of an
//! element beside what it is.

use std::path::PathBuf;

use pyo3::exceptions::{PyFileNotFoundError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use roadgen_carla::assets as models;
use roadgen_core::asset::{Asset, AssetMode, Evidence, EvidenceKind, MarkingStyle, Placement};
use roadgen_core::buildings::{Footprint, Frontage, Roof, RoofShape, Solid};
use roadgen_core::geometry::Point3;
use roadgen_core::id::{AssetId, LaneId, RoadId};
use roadgen_core::semantics::SemanticClass;
use roadgen_core::trace::IrRef;
use roadgen_core::Map;

use crate::scene::PyMesh;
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
}

pub(crate) fn element(text: &str) -> PyResult<IrRef> {
    IrRef::parse(text).ok_or_else(|| {
        PyValueError::new_err(format!(
            "{text:?} is no element's ID: one is printed as `object/…`, `building/…`, `road/…`"
        ))
    })
}

fn asset_id(id: &str) -> PyResult<AssetId> {
    if id.trim().is_empty() || id.trim_start_matches("asset/").is_empty() {
        return Err(PyValueError::new_err("an asset needs a name"));
    }
    Ok(AssetId::parse_printed(id))
}

impl PyMap {
    /// The assets, wherever the map keeps them.
    pub(crate) fn assets_held(&self) -> Vec<Asset> {
        match &self.source {
            Source::Built(builder) => builder.assets().to_vec(),
            Source::Read { map, .. } => map.as_map().assets.iter().cloned().collect(),
        }
    }

    fn asset_held(&self, id: &str) -> PyResult<Asset> {
        let id = asset_id(id)?;
        self.assets_held()
            .into_iter()
            .find(|asset| asset.id == id)
            .ok_or_else(|| PyValueError::new_err(format!("no such asset: {id}")))
    }

    fn put_asset(&mut self, asset: Asset) {
        self.invalidate();
        match &mut self.source {
            Source::Built(builder) => builder.set_asset(asset),
            Source::Read { map, .. } => {
                let assets = &mut map.as_map_mut().assets;
                match assets.get_mut(&asset.id) {
                    Some(held) => *held = asset,
                    None => {
                        let _ = assets.insert(asset.id.clone(), asset);
                    }
                }
            }
        }
    }

    pub(crate) fn put_evidence(&mut self, evidence: Evidence) {
        self.invalidate();
        match &mut self.source {
            Source::Built(builder) => builder.set_evidence(evidence),
            Source::Read { map, .. } => {
                let held = &mut map.as_map_mut().evidence;
                held.retain(|other| other.element != evidence.element);
                held.push(evidence);
            }
        }
    }

    /// `asset` with what `change` says of it, its file looked at again when it is
    /// named again.
    fn changed(&self, mut asset: Asset, change: Change) -> PyResult<Asset> {
        if let Some(uri) = change.uri {
            asset.uri = uri.replace('\\', "/");
            let path = models::path_of(&asset, &self.asset_root);
            let bytes = std::fs::read(&path).map_err(|error| {
                PyFileNotFoundError::new_err(format!(
                    "{}: {error}. A relative file is looked for under `asset_root`",
                    path.display()
                ))
            })?;
            asset.sha256 = Some(models::digest(&bytes));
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
        Ok(asset)
    }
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
    Ok(out)
}

#[pymethods]
impl PyMap {
    /// Where the files of the map's assets are kept: what a relative `file` is
    /// relative to. The working directory, until it is set; the document's own
    /// directory for a map `read_proto` read.
    #[getter]
    fn asset_root(&self) -> PathBuf {
        self.asset_root.clone()
    }

    #[setter]
    fn set_asset_root(&mut self, directory: PathBuf) {
        // The assets themselves are the map's and have not changed.
        self.asset_root = directory;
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
        };
        if let ([only], true) = (&elements[..], unplaced) {
            let only = element(only)?;
            let config = self.carla_config(None, None, None, None, None, None, None, None)?;
            let map = self.built.as_ref().expect("just built");
            if let Some(brief) = roadgen_carla::brief(map, &only, &config) {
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
            },
        )?;
        self.put_asset(asset);
        Ok(id.to_string())
    }

    /// Changes what is given of an asset and leaves the rest: its pose while it is
    /// being fitted, its `file` when it has been modelled again.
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
            },
        )?;
        self.put_asset(asset);
        Ok(())
    }

    /// Takes an asset off the map. What it replaced is generated again.
    fn remove_asset(&mut self, asset_id: &str) -> PyResult<()> {
        let id = self.asset_held(asset_id)?.id;
        self.invalidate();
        match &mut self.source {
            Source::Built(builder) => {
                builder.remove_asset(&id);
            }
            Source::Read { map, .. } => {
                let map = map.as_map_mut();
                map.assets.retain(|asset| asset.id != id);
                map.evidence
                    .retain(|held| held.element != IrRef::Asset(id.clone()));
            }
        }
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
    /// placed, in the map's frame like `meshes`' — whose list they complete.
    fn asset_meshes(&mut self) -> PyResult<Vec<PyMesh>> {
        let config = self.carla_config(None, None, None, None, None, None, None, None)?;
        let map = self.built.as_ref().expect("just built");
        let models = roadgen_carla::models(map, &config).map_err(value_error)?;
        Ok(models.into_iter().map(PyMesh::of_asset).collect())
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
    fn brief<'py>(
        &mut self,
        py: Python<'py>,
        element: &str,
    ) -> PyResult<Option<Bound<'py, PyDict>>> {
        let element = self::element(element)?;
        let config = self.carla_config(None, None, None, None, None, None, None, None)?;
        let map = self.built.as_ref().expect("just built");
        if !map.holds(&element) {
            return Err(PyValueError::new_err(format!("no such element: {element}")));
        }
        let Some(brief) = roadgen_carla::brief(map, &element, &config) else {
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
        self.put_evidence(Evidence {
            element: self::element(element)?,
            kind,
            confidence,
            source,
        });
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
    #[pyo3(signature = (lane, side, width = None, dash = None, offset = 0.0))]
    fn set_marking_style(
        &mut self,
        lane: &str,
        side: &str,
        width: Option<f64>,
        dash: Option<(f64, f64)>,
        offset: f64,
    ) -> PyResult<()> {
        let style = MarkingStyle {
            lane: LaneId::parse_printed(lane),
            side: parse_side(side)?,
            width,
            dash,
            offset,
        };
        self.invalidate();
        match &mut self.source {
            Source::Built(builder) => builder.set_marking_style(style),
            Source::Read { map, .. } => {
                let held = &mut map.as_map_mut().marking_styles;
                held.retain(|other| (&other.lane, other.side) != (&style.lane, style.side));
                held.push(style);
            }
        }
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
