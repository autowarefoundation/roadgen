//! What the map looks like, set and read: looks, overlays and the sky.
//!
//! A picture is given as any path and kept as an asset's file is: from `asset_root` if it is
//! in that folder, and by a path of its own if not. What is read has whole paths again.

use std::path::{Component, Path, PathBuf};

use pyo3::exceptions::{PyFileNotFoundError, PyKeyError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString};

use roadgen_carla::materials::MATERIALS;
use roadgen_core::look::{Environment, Look, Overlay, Pictures, Skybox};
use roadgen_core::scene::SceneSettings;
use roadgen_core::semantics::SemanticClass;

use crate::{value_error, PyMap};

/// A path from the root of the disk, with no `.` and no `..` in it.
fn whole(path: &Path) -> PyResult<PathBuf> {
    let mut out = PathBuf::new();
    for part in std::path::absolute(path)?.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            part => out.push(part),
        }
    }
    Ok(out)
}

/// A file as a map has it that keeps its files in `root`, from its whole path.
fn named(file: &Path, root: &Path) -> PyResult<String> {
    let inside = match root.as_os_str().is_empty() {
        true => None,
        false => file.strip_prefix(whole(root)?).ok(),
    };
    let name = inside.unwrap_or(file).to_string_lossy().into_owned();
    Ok(match std::path::MAIN_SEPARATOR {
        '/' => name,
        other => name.replace(other, "/"),
    })
}

/// What a look and an overlay are given of pictures, in the order they are named.
type Given = [Option<PathBuf>; 6];

/// What Python calls each picture.
fn keyword(kind: &str) -> String {
    match kind {
        "color" => "image".to_owned(),
        kind => format!("{kind}_image"),
    }
}

fn refused(problems: Vec<(String, String)>) -> PyResult<()> {
    match problems.into_iter().next() {
        Some((of, problem)) => Err(PyValueError::new_err(format!("{of}: {problem}"))),
        None => Ok(()),
    }
}

impl PyMap {
    /// A file as the map has it, from its whole path.
    fn named(&self, file: &Path) -> PyResult<String> {
        named(file, &self.asset_root)
    }

    fn file(&self, name: &str) -> PyResult<String> {
        let file = whole(&self.asset_root.join(name))?;
        Ok(file.to_string_lossy().into_owned())
    }

    /// The pictures that a dictionary names, whether they are there or not.
    fn pictures_in(&self, said: &Bound<'_, PyDict>) -> PyResult<Pictures> {
        let name = |kind| -> PyResult<Option<String>> {
            let file: Option<PathBuf> = held(said, &keyword(kind))?;
            file.map(|file| self.named(&whole(&file)?)).transpose()
        };
        Ok(Pictures {
            color: name("color")?,
            normal: name("normal")?,
            roughness: name("roughness")?,
            metallic: name("metallic")?,
            emission: name("emission")?,
            opacity: name("opacity")?,
        })
    }

    fn pictures(&self, given: Given) -> PyResult<Pictures> {
        let [color, normal, roughness, metallic, emission, opacity] = given.map(|file| {
            let Some(file) = file else { return Ok(None) };
            let file = whole(&file)?;
            if !file.is_file() {
                let file = file.to_string_lossy().into_owned();
                return Err(PyFileNotFoundError::new_err(file));
            }
            self.named(&file).map(Some)
        });
        Ok(Pictures {
            color: color?,
            normal: normal?,
            roughness: roughness?,
            metallic: metallic?,
            emission: emission?,
            opacity: opacity?,
        })
    }

    fn put_pictures(&self, out: &Bound<'_, PyDict>, pictures: &Pictures) -> PyResult<()> {
        for (kind, name) in pictures.iter() {
            out.set_item(keyword(kind), self.file(name)?)?;
        }
        Ok(())
    }

    /// Has pictures that are found from one folder found from another.
    pub(crate) fn rename(
        &self,
        drawing: &mut SceneSettings,
        from: &Path,
        to: &Path,
    ) -> PyResult<()> {
        let name = |name: &str| named(&whole(&from.join(name))?, to);
        let looks = drawing.looks.values_mut().map(|look| &mut look.pictures);
        let overlays = drawing.overlays.iter_mut().map(|held| &mut held.pictures);
        for file in looks.chain(overlays).flat_map(Pictures::files_mut) {
            *file = name(file)?;
        }
        let sky = &mut drawing.environment;
        for sky in [&mut sky.skybox, &mut sky.hdri] {
            *sky = renamed(sky, name)?;
        }
        Ok(())
    }

    /// The map drawn with something of its looks changed, if there is nothing wrong with it.
    fn dress(&mut self, change: impl FnOnce(&mut SceneSettings)) -> PyResult<()> {
        let mut drawing = self.drawing.clone();
        change(&mut drawing);
        refused(drawing.problems())?;
        self.draw(drawing);
        Ok(())
    }

    /// What the map looks like, by the names `scene` has.
    pub(crate) fn put_looks(&self, out: &Bound<'_, PyDict>) -> PyResult<()> {
        let py = out.py();
        out.set_item("looks", self.looks(py)?)?;
        out.set_item("overlays", self.overlays(py)?)?;
        out.set_item("environment", self.environment(py)?)
    }
}

#[pymethods]
impl PyMap {
    /// Has these looks, and these overlays, and no others, all at once or, if anything is
    /// wrong with one, none. They are what `looks()` and `overlays()` gave once: a picture
    /// that is not there any more is found out when it is looked at.
    #[pyo3(signature = (looks = None, overlays = None))]
    fn _put_looks(
        &mut self,
        looks: Option<&Bound<'_, PyDict>>,
        overlays: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<()> {
        let mut drawing = self.drawing.clone();
        if let Some(looks) = looks {
            drawing.looks.clear();
            for (target, said) in looks {
                let said = said.cast_into::<PyDict>()?;
                let look = Look {
                    color: held(&said, "color")?,
                    roughness: held(&said, "roughness")?,
                    metallic: held(&said, "metallic")?,
                    uv_scale: held(&said, "uv_scale")?,
                    pictures: self.pictures_in(&said)?,
                };
                let target: String = target.extract()?;
                known(&target)?;
                drawing.looks.insert(target, look);
            }
        }
        if let Some(overlays) = overlays {
            drawing.overlays.clear();
            for (id, said) in overlays {
                let said = said.cast_into::<PyDict>()?;
                let position: Vec<f64> = held(&said, "position")?.unwrap_or_default();
                let (&[x, y], rest) = position.split_first_chunk().ok_or_else(nowhere)?;
                let classes: Option<Vec<String>> = held(&said, "classes")?;
                drawing.overlays.push(Overlay {
                    id: id.extract()?,
                    pictures: self.pictures_in(&said)?,
                    position: [x, y],
                    height: rest.first().copied(),
                    size: held(&said, "size")?.ok_or_else(nowhere)?,
                    heading: held(&said, "heading")?.unwrap_or(0.0),
                    normal: held(&said, "normal")?,
                    opacity: held(&said, "opacity")?.unwrap_or(1.0),
                    roughness: held(&said, "roughness")?,
                    classes: classes_of(classes)?,
                    elements: held(&said, "elements")?,
                    reach: held(&said, "reach")?.unwrap_or(2.0),
                });
            }
        }
        self.dress(|held| *held = drawing)
    }

    /// Has the files of the map found from another folder, the pictures the ones they are.
    /// An asset's are then the ones of that name there.
    fn _move_pictures(&mut self, directory: PathBuf) -> PyResult<()> {
        let was = self.asset_root.clone();
        let mut drawing = self.drawing.clone();
        self.rename(&mut drawing, &was, &directory)?;
        self.set_asset_root(directory);
        self.draw(drawing);
        Ok(())
    }

    /// What a surface looks like, in place of what was said of it before, and without
    /// changing its shape: in every scene of the map, and in the package `export_carla`
    /// writes. `target` is one of `mesh_materials`, one of `semantic_classes`, the ID of an
    /// element — whose triangles alone it is then for — or an asset's. The last of those
    /// that says something wins.
    ///
    /// `color` is linear RGB, and `image` a picture laid by the mesh's own UVs, which on
    /// generated ground are in metres along and across; `uv_scale` lays it that many times
    /// as large. The other pictures are of what they are called. Nothing given takes the
    /// look away.
    #[pyo3(signature = (
        target,
        color = None,
        roughness = None,
        metallic = None,
        image = None,
        normal_image = None,
        roughness_image = None,
        uv_scale = None,
        metallic_image = None,
        emission_image = None,
        opacity_image = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn set_look(
        &mut self,
        target: &str,
        color: Option<[f64; 3]>,
        roughness: Option<f64>,
        metallic: Option<f64>,
        image: Option<PathBuf>,
        normal_image: Option<PathBuf>,
        roughness_image: Option<PathBuf>,
        uv_scale: Option<f64>,
        metallic_image: Option<PathBuf>,
        emission_image: Option<PathBuf>,
        opacity_image: Option<PathBuf>,
    ) -> PyResult<()> {
        known(target)?;
        let look = Look {
            color,
            roughness,
            metallic,
            uv_scale,
            pictures: self.pictures([
                image,
                normal_image,
                roughness_image,
                metallic_image,
                emission_image,
                opacity_image,
            ])?,
        };
        self.dress(|drawing| {
            if look == Look::default() {
                drawing.looks.remove(target);
            } else {
                drawing.looks.insert(target.to_owned(), look);
            }
        })
    }

    /// Every look there is, by its target: of each what `set_look` was given.
    fn looks<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for (target, look) in &self.drawing.looks {
            let held = PyDict::new(py);
            if let Some(color) = look.color {
                held.set_item("color", color.to_vec())?;
            }
            for (name, value) in [
                ("roughness", look.roughness),
                ("metallic", look.metallic),
                ("uv_scale", look.uv_scale),
            ] {
                if let Some(value) = value {
                    held.set_item(name, value)?;
                }
            }
            self.put_pictures(&held, &look.pictures)?;
            out.set_item(target, held)?;
        }
        Ok(out)
    }

    /// Lays a picture on the ground, straight down: `position` is its middle on the map,
    /// `(x, y)` or `(x, y, z)`; `size` its width and height in metres, the top of the
    /// picture towards `heading`, radians anticlockwise from east, so that `pi / 2` is north
    /// up. Its own transparency is kept, and `opacity` multiplies it. `roughness` is what the
    /// ground is where the picture is: low for oil or water. The other pictures are of what
    /// they are called, each with its own transparency; a `normal_image` is of directions in
    /// the picture's frame, right, up and out of it.
    ///
    /// It is on what is of `classes` — whatever is walked or driven on, unless said — or
    /// draws one of `elements`, and with a `z`, on what is within `reach` of it: the road on
    /// the bridge and not the one below. With a `normal` it is laid on what faces that way
    /// instead, a wall, with its top up. The same `overlay_id` again is the same overlay,
    /// changed. No mesh is.
    #[pyo3(signature = (
        overlay_id,
        image = None,
        position = None,
        size = None,
        heading = 0.0,
        opacity = 1.0,
        roughness = None,
        classes = None,
        elements = None,
        reach = 2.0,
        normal = None,
        normal_image = None,
        roughness_image = None,
        metallic_image = None,
        emission_image = None,
        opacity_image = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn set_overlay(
        &mut self,
        overlay_id: &Bound<'_, PyAny>,
        image: Option<PathBuf>,
        position: Option<Vec<f64>>,
        size: Option<Vec<f64>>,
        heading: f64,
        opacity: f64,
        roughness: Option<f64>,
        classes: Option<Vec<String>>,
        elements: Option<Vec<String>>,
        reach: f64,
        normal: Option<[f64; 3]>,
        normal_image: Option<PathBuf>,
        roughness_image: Option<PathBuf>,
        metallic_image: Option<PathBuf>,
        emission_image: Option<PathBuf>,
        opacity_image: Option<PathBuf>,
    ) -> PyResult<()> {
        let (position, height) = match position.as_deref() {
            Some(&[x, y]) => ([x, y], None),
            Some(&[x, y, z]) => ([x, y], Some(z)),
            _ => return Err(nowhere()),
        };
        let Some(&[width, long]) = size.as_deref() else {
            return Err(nowhere());
        };
        let overlay = Overlay {
            id: overlay_id.str()?.to_string(),
            pictures: self.pictures([
                image,
                normal_image,
                roughness_image,
                metallic_image,
                emission_image,
                opacity_image,
            ])?,
            position,
            height,
            size: [width, long],
            heading,
            normal,
            opacity,
            roughness,
            classes: classes_of(classes)?,
            elements: elements.map(sorted),
            reach,
        };
        self.dress(|drawing| {
            let held = &mut drawing.overlays;
            match held.iter_mut().find(|held| held.id == overlay.id) {
                Some(held) => *held = overlay,
                None => held.push(overlay),
            }
        })
    }

    fn remove_overlay(&mut self, overlay_id: &str) -> PyResult<()> {
        let held = &self.drawing.overlays;
        if !held.iter().any(|held| held.id == overlay_id) {
            return Err(PyKeyError::new_err(overlay_id.to_owned()));
        }
        self.dress(|drawing| drawing.overlays.retain(|held| held.id != overlay_id))
    }

    /// Every overlay there is, by its ID, each over those before it: of each what
    /// `set_overlay` was given.
    fn overlays<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for overlay in &self.drawing.overlays {
            let held = PyDict::new(py);
            self.put_pictures(&held, &overlay.pictures)?;
            if let Some(normal) = overlay.normal {
                held.set_item("normal", normal.to_vec())?;
            }
            let position = overlay.position.iter().chain(&overlay.height);
            held.set_item("position", position.copied().collect::<Vec<f64>>())?;
            held.set_item("size", overlay.size.to_vec())?;
            held.set_item("heading", overlay.heading)?;
            held.set_item("opacity", overlay.opacity)?;
            held.set_item("roughness", overlay.roughness)?;
            let classes = overlay.classes.as_ref();
            let classes = classes.map(|held| held.iter().map(|class| class.as_str()));
            held.set_item("classes", classes.map(Vec::from_iter))?;
            held.set_item("elements", overlay.elements.clone())?;
            held.set_item("reach", overlay.reach)?;
            out.set_item(&overlay.id, held)?;
        }
        Ok(out)
    }

    /// Sets the sky, the sun and the air the map is seen in: an `Environment`, or the name
    /// of a preset.
    fn set_environment(&mut self, environment: &Bound<'_, PyAny>) -> PyResult<()> {
        let py = environment.py();
        let environment = match environment.is_instance_of::<PyString>() {
            true => &py
                .import("roadgen.environment")?
                .getattr("Environment")?
                .call_method1("preset", (environment,))?,
            false => environment,
        };
        let told = environment.call_method0("to_dict")?;
        let text: String = py
            .import("json")?
            .call_method1("dumps", (told,))?
            .extract()?;
        let mut held: Environment = serde_json::from_str(&text).map_err(value_error)?;
        for sky in [&mut held.skybox, &mut held.hdri] {
            *sky = renamed(sky, |file| self.named(Path::new(file)))?;
        }
        self.dress(|drawing| drawing.environment = held)
    }

    /// The `Environment` the map is seen in: a clear day until another is set.
    fn environment<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let mut held = self.drawing.environment.clone();
        for sky in [&mut held.skybox, &mut held.hdri] {
            *sky = renamed(sky, |name| self.file(name))?;
        }
        let text = serde_json::to_string(&held).map_err(value_error)?;
        let told = py.import("json")?.call_method1("loads", (text,))?;
        py.import("roadgen.environment")?
            .getattr("Environment")?
            .call_method1("_known", (told,))
    }
}

/// Refuses what no surface goes by. That an element is there is not asked.
fn known(target: &str) -> PyResult<()> {
    if MATERIALS.iter().any(|material| material.name == target)
        || SemanticClass::parse(target).is_some()
        || target.contains('/')
    {
        return Ok(());
    }
    Err(PyValueError::new_err(format!(
        "{target:?} is no material, no semantic class and no element's ID"
    )))
}

fn nowhere() -> PyErr {
    PyValueError::new_err("an overlay has a position and a width and a height")
}

fn sorted(mut held: Vec<String>) -> Vec<String> {
    held.sort();
    held
}

/// The classes of those names. None of them is as if they had not been said.
fn classes_of(names: Option<Vec<String>>) -> PyResult<Option<Vec<SemanticClass>>> {
    let names = sorted(names.unwrap_or_default());
    let classes = names.iter().map(|name| {
        SemanticClass::parse(name)
            .ok_or_else(|| PyValueError::new_err(format!("no semantic class {name:?}")))
    });
    let classes: Vec<_> = classes.collect::<PyResult<_>>()?;
    Ok(Some(classes).filter(|held| !held.is_empty()))
}

/// What a dictionary has by that name, if it has any.
fn held<'py, T: FromPyObjectOwned<'py>>(
    from: &Bound<'py, PyDict>,
    name: &str,
) -> PyResult<Option<T>> {
    match from.get_item(name)? {
        Some(value) if !value.is_none() => value.extract().map(Some).map_err(Into::into),
        _ => Ok(None),
    }
}

/// A sky with each of its files called otherwise.
fn renamed(
    sky: &Option<Skybox>,
    name: impl Fn(&str) -> PyResult<String>,
) -> PyResult<Option<Skybox>> {
    Ok(match sky {
        None => None,
        Some(Skybox::Round(file)) => Some(Skybox::Round(name(file)?)),
        Some(Skybox::Cube(files)) => {
            let files: Vec<String> = files.iter().map(|f| name(f)).collect::<PyResult<_>>()?;
            Some(Skybox::Cube(files.try_into().expect("there were six")))
        }
    })
}
