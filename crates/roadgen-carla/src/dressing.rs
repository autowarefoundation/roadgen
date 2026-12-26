//! What a map wears ([`roadgen_core::look`]), as the package has it: surfaces that are to look otherwise, and
//! pictures laid over them.
//!
//! A look is a material for a slot of a mesh, which the package's script makes and puts
//! there. A picture laid on the ground is a mesh of its own: the very triangles it is on,
//! cut to its outline and a few millimetres nearer to who looks, in a material that lets
//! through what is under it. It has no collision, so no wheel and no LiDAR meets it, and
//! it is only on what it was laid on, where a decal of Unreal's would be on every vehicle
//! that drives through its box.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::sync::Arc;

use roadgen_core::geometry::{Grid, Point3, Vector3};
use roadgen_core::id::AssetId;
use roadgen_core::look::{Looks, Overlay, GROUND};
use roadgen_core::semantics::SemanticClass;
use roadgen_core::Map;

use crate::assets::Palette;
use crate::error::ExportError;
use crate::materials::{self, Material, MATERIALS};
use crate::mesh::{clip, Corner, Mesh};
use crate::package::PaintEntry;
use crate::scene::{SceneAsset, SceneMesh};
use crate::{Notice, PackageConfig};

/// How far a picture is over what it is on, in metres, and each over the one before it.
const LIFT: f64 = 0.004;
const APART: f64 = 0.001;
/// And how many there are over each other at most that each still is.
const MOST: usize = 20;
/// How wide the squares are that overlays are looked for in, in metres.
const CELL: f64 = 8.0;

/// What the map's looks and overlays come to in the package.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Dressing {
    /// The looks, by a name of their own.
    looks: BTreeMap<String, Look>,
    /// Which of them a mesh wears: by the mesh's name, and by the slot's.
    slots: BTreeMap<String, BTreeMap<String, String>>,
    /// What an asset's own materials are changed by.
    assets: BTreeMap<String, Look>,
    /// In the order they were laid.
    pub(crate) overlays: Vec<Laid>,
}

/// What a surface is to look like, with the files its pictures are in. What is not said is
/// as it was.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Look {
    /// Linear RGB, which the picture is multiplied by.
    color: Option<[f64; 3]>,
    roughness: Option<f64>,
    metallic: Option<f64>,
    opacity: Option<f64>,
    /// How many times as large its pictures are as they would be.
    uv_scale: Option<f64>,
    /// By what they are of: `color`, `normal`, `roughness`, `metallic`, `emission` and
    /// `opacity`.
    images: BTreeMap<&'static str, PathBuf>,
}

/// An overlay, and what it is made of.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Laid {
    pub(crate) overlay: Overlay,
    pub(crate) look: Look,
    axes: [[f64; 3]; 3],
}

impl Laid {
    /// What it is laid on as a material before its look: one that lets through, or that
    /// only adds light if it has none but light to give.
    pub(crate) fn under(&self) -> PaintEntry {
        let pictures = &self.overlay.pictures;
        let glows = pictures.emission.is_some() && pictures.color.is_none();
        PaintEntry {
            blend: if glows { "add" } else { "blend" },
            ..PaintEntry::default()
        }
    }
}

/// Whether an overlay has anything a surface laid over another can show.
fn shows(overlay: &Overlay) -> bool {
    overlay.pictures.color.is_some() || overlay.pictures.emission.is_some()
}

/// What Unreal reads a picture of a surface from.
const FORMATS: [&str; 6] = [".png", ".jpg", ".jpeg", ".tga", ".exr", ".bmp"];

/// The looks that a slot of a mesh wears, each over the one before it.
fn worn<'a>(looks: &'a Looks, mesh: &'a SceneMesh, slot: &'static str) -> Vec<&'a str> {
    let element = match mesh.mesh.elements.as_slice() {
        [one] => Some(one.as_str()),
        _ => None,
    };
    let targets = [Some(slot), Some(mesh.class.as_str()), element];
    let targets = targets.into_iter().flatten();
    targets.filter(|&of| looks.contains_key(of)).collect()
}

impl Dressing {
    /// What the map wears, where the meshes that are drawn of it are those.
    pub(crate) fn of(map: &Map, drawn: &[Arc<SceneMesh>], config: &PackageConfig) -> Dressing {
        let looks = &map.scene.looks;
        let mut out = Dressing::default();
        for mesh in drawn.iter().filter(|_| !looks.is_empty()) {
            let mut slots = BTreeMap::new();
            for &index in &mesh.mesh.materials {
                let material = &MATERIALS[index];
                let targets = worn(looks, mesh, material.name);
                if targets.is_empty() {
                    continue;
                }
                let mut key = material.name.to_owned();
                for target in targets.iter().filter(|&&target| target != material.name) {
                    key = format!("{key} + {target}");
                }
                out.looks.entry(key.clone()).or_insert_with(|| {
                    let mut look = Look::own(material, config);
                    for target in targets {
                        look.put(&looks[target], config);
                    }
                    look
                });
                slots.insert(material.name.to_owned(), key);
            }
            if !slots.is_empty() {
                out.slots.insert(mesh.mesh.name.clone(), slots);
            }
        }
        for (target, look) in looks {
            if target.starts_with("asset/") {
                let mut own = Look::default();
                own.put(look, config);
                out.assets.insert(target.clone(), own);
            }
        }
        for overlay in map.scene.overlays.iter().filter(|held| shows(held)) {
            let mut look = Look {
                opacity: Some(overlay.opacity),
                ..Look::default()
            };
            let said = roadgen_core::look::Look {
                // What gives light and has no colour of its own.
                color: overlay.pictures.color.is_none().then_some([0.0; 3]),
                roughness: overlay.roughness,
                pictures: overlay.pictures.clone(),
                ..Default::default()
            };
            look.put(&said, config);
            out.overlays.push(Laid {
                axes: overlay.axes(),
                overlay: overlay.clone(),
                look,
            });
        }
        out
    }

    pub(crate) fn is_empty(&self) -> bool {
        *self == Dressing::default()
    }
}

/// What of the looks and the overlays the package does not have.
pub(crate) fn notices(map: &Map, drawn: &[Arc<SceneMesh>]) -> Vec<Notice> {
    let mut out = Vec::new();
    let looks = &map.scene.looks;
    let laid = map.scene.overlays.iter().filter(|held| shows(held));
    let pictures = looks.iter().map(|(target, look)| {
        let about = target.contains('/').then_some(target);
        (target.clone(), about, &look.pictures)
    });
    let laid = laid.map(|held| (format!("the overlay {}", held.id), None, &held.pictures));
    for (of, about, pictures) in pictures.chain(laid) {
        for (kind, file) in pictures.iter() {
            let name = file.to_lowercase();
            if FORMATS.iter().any(|ending| name.ends_with(ending)) {
                continue;
            }
            let name = file.rsplit(['/', '\\']).next().unwrap_or(file);
            let said = format!("the {kind} of {of} is {name}, which Unreal may not read");
            let notice = Notice::warning("picture-format", said);
            out.push(Notice {
                about: about.cloned(),
                ..notice
            });
        }
    }
    // Of each element that is drawn, whether it is ever by itself, and ever with others.
    let mut drawn_as: BTreeMap<&str, (bool, bool)> = BTreeMap::new();
    for mesh in drawn.iter().filter(|_| !looks.is_empty()) {
        let elements = &mesh.mesh.elements;
        for element in elements {
            let held = drawn_as.entry(element).or_default();
            held.0 |= elements.len() == 1;
            held.1 |= elements.len() > 1;
        }
    }
    for target in looks.keys() {
        if !target.contains('/') || target.starts_with("asset/") {
            continue;
        }
        let shared = "in one mesh with other elements, and a slot is in one material";
        let said = match drawn_as.get(target.as_str()) {
            Some((true, false)) => continue,
            Some((true, true)) => {
                format!("the look of {target} is not all carried: some of it is drawn {shared}")
            }
            Some(_) => format!("the look of {target} is not carried: it is drawn {shared}"),
            None => format!("nothing of {target} is drawn, so nothing wears its look"),
        };
        out.push(Notice::warning("look-of-a-part", said).about(target));
    }
    for overlay in map.scene.overlays.iter().filter(|held| !shows(held)) {
        out.push(Notice::warning(
            "overlay-without-colour",
            format!(
                "the overlay {} only changes how what is under it shines, which a surface \
                 laid over it cannot: it is not carried",
                overlay.id
            ),
        ));
    }
    out
}

impl Look {
    /// A material as it is by itself, with those of its pictures that were fetched.
    fn own(material: &Material, config: &PackageConfig) -> Look {
        let mut look = Look {
            color: Some(material.color),
            roughness: Some(material.roughness),
            metallic: Some(0.0),
            opacity: None,
            uv_scale: Some(1.0),
            images: BTreeMap::new(),
        };
        let Some((folder, texture)) = config.textures.as_ref().zip(material.texture) else {
            return look;
        };
        for &map in texture.maps {
            let kind = match map {
                materials::Map::Diffuse => "color",
                materials::Map::Normal => "normal",
                materials::Map::Roughness => "roughness",
            };
            let file = folder.join(texture.file_name(map));
            if file.exists() {
                look.images.insert(kind, file);
            }
        }
        look
    }

    /// Has it changed by what one of the map's says.
    fn put(&mut self, said: &roadgen_core::look::Look, config: &PackageConfig) {
        // A stated colour is the colour, and no picture's.
        if said.color.is_some() {
            self.color = said.color;
            self.images.remove("color");
        }
        if said.roughness.is_some() {
            self.roughness = said.roughness;
            self.images.remove("roughness");
        }
        if said.metallic.is_some() {
            self.metallic = said.metallic;
            self.images.remove("metallic");
        }
        self.uv_scale = said.uv_scale.or(self.uv_scale);
        for (kind, file) in said.pictures.iter() {
            self.images.insert(kind, config.assets.join(file));
        }
    }

    /// `paint` as it is with this look. `keep` puts a file's picture in the package and
    /// says where it is there.
    pub(crate) fn on(
        &self,
        mut paint: PaintEntry,
        mut keep: impl FnMut(&PathBuf) -> Result<String, ExportError>,
    ) -> Result<PaintEntry, ExportError> {
        // A stated number is the number, and no picture's; a picture is all there is to say.
        if let Some(color) = self.color {
            (paint.color, paint.base) = (color, None);
        }
        if let Some(roughness) = self.roughness {
            split(&mut paint);
            (paint.roughness, paint.rough) = (roughness, None);
        }
        if let Some(metallic) = self.metallic {
            split(&mut paint);
            (paint.metallic, paint.metal) = (metallic, None);
        }
        if let Some(opacity) = self.opacity {
            paint.opacity = opacity;
        }
        if let Some(scale) = self.uv_scale {
            paint.tiling = 1.0 / scale;
        }
        for (kind, file) in &self.images {
            let path = Some(keep(file)?);
            match *kind {
                "color" => (paint.color, paint.base) = ([1.0; 3], path),
                "normal" => paint.normal = path,
                "roughness" => {
                    split(&mut paint);
                    (paint.roughness, paint.rough) = (1.0, path);
                }
                "metallic" => {
                    split(&mut paint);
                    (paint.metallic, paint.metal) = (1.0, path);
                }
                "emission" => {
                    if paint.blend == "add" {
                        paint.cover = path.clone().map(|path| path + "#a");
                    }
                    (paint.emission, paint.light) = ([1.0; 3], path);
                }
                "opacity" => {
                    paint.cover = path;
                    if paint.blend == "opaque" {
                        paint.blend = "blend";
                    }
                }
                _ => {
                    return Err(ExportError::Asset(format!(
                        "{}: a look has no picture of its {kind}",
                        file.display()
                    )))
                }
            }
        }
        Ok(paint)
    }
}

/// Has the roughness and the metal of a surface be of a picture each, of which one may
/// then be changed: glTF has both in one, which is left where neither is.
fn split(paint: &mut PaintEntry) {
    if let Some(both) = paint.surface.take() {
        paint.rough = Some(format!("{both}#g"));
        paint.metal = Some(format!("{both}#b"));
    }
}

/// The bytes of a picture of a look.
pub(crate) fn read(file: &PathBuf) -> Result<Vec<u8>, ExportError> {
    fs::read(file).map_err(|error| ExportError::Io(format!("{}: {error}", file.display())))
}

/// The box round an overlay, as far as it reaches, in plan.
fn plan_of(laid: &Laid) -> ([f64; 2], [f64; 2]) {
    let ([right, up, out], overlay) = (laid.axes, &laid.overlay);
    let [x, y] = overlay.position;
    // One with no height is on whatever is under it, straight down.
    let reach = overlay.height.map_or(0.0, |_| overlay.reach);
    let half = [0, 1].map(|axis| {
        (right[axis] * overlay.size[0] / 2.0).abs()
            + (up[axis] * overlay.size[1] / 2.0).abs()
            + (out[axis] * reach).abs()
    });
    ([x - half[0], y - half[1]], [x + half[0], y + half[1]])
}

/// The overlays as meshes, one for each and each class of what is under it: which overlay,
/// which class, and the mesh.
pub(crate) fn lay(
    drawn: &[Arc<SceneMesh>],
    overlays: &[Laid],
) -> Vec<(usize, SemanticClass, Mesh)> {
    if overlays.is_empty() {
        return Vec::new();
    }
    let boxes: Vec<_> = overlays.iter().map(plan_of).collect();
    let mut squares = Grid::new(CELL);
    for (index, &(low, high)) in boxes.iter().enumerate() {
        squares.insert(low, high, index);
    }
    let near = |low: [f64; 2], high: [f64; 2]| {
        let mut found: Vec<usize> = squares.covering(low, high).copied().collect();
        found.sort_unstable();
        found.dedup();
        found.retain(|&index| {
            let (from, to) = boxes[index];
            (0..2).all(|axis| from[axis] <= high[axis] && low[axis] <= to[axis])
        });
        found
    };
    // One is over those laid before it where it is, and not over all there are.
    let mut over: Vec<usize> = Vec::with_capacity(overlays.len());
    for (index, &(low, high)) in boxes.iter().enumerate() {
        let under = near(low, high).into_iter().take_while(|&held| held < index);
        let next = under.map(|held| over[held] + 1).max().unwrap_or(0);
        over.push(next.min(MOST));
    }
    let mut laid: Vec<Vec<(SemanticClass, Mesh)>> = vec![Vec::new(); overlays.len()];
    for entry in drawn {
        let (mesh, class) = (&entry.mesh, entry.class);
        let on: Vec<bool> = overlays
            .iter()
            .map(|Laid { overlay, .. }| match &overlay.elements {
                Some(elements) => mesh.elements.iter().any(|held| elements.contains(held)),
                None => match &overlay.classes {
                    Some(classes) => classes.contains(&class),
                    None => GROUND.contains(&class),
                },
            })
            .collect();
        if !on.contains(&true) {
            continue;
        }
        for (index, corners) in mesh.faces().enumerate() {
            let side = |axis: fn(&Point3) -> f64| {
                let [a, b, c] = corners.each_ref().map(axis);
                (a.min(b).min(c), a.max(b).max(c))
            };
            let ((west, east), (south, north)) = (side(|p| p.x), side(|p| p.y));
            if ![west, south, east, north].iter().all(|v| v.is_finite()) {
                continue;
            }
            for which in near([west, south], [east, north]) {
                if !on[which] {
                    continue;
                }
                let overlay = &overlays[which];
                let lift = LIFT + APART * over[which] as f64;
                let Some(piece) = overlay.piece(corners, lift) else {
                    continue;
                };
                let laid = &mut laid[which];
                let at = laid.iter().position(|(of, _)| *of == class);
                let at = at.unwrap_or_else(|| {
                    laid.push((class, Mesh::new("", crate::assets::role_of(class), 0)));
                    laid.len() - 1
                });
                let held = &mut laid[at].1;
                let first = held.triangles.len();
                held.piece(mesh, index, &piece);
                // It is one material's, and nobody's element.
                held.slots[first..].fill(0);
                held.owners[first..].fill(None);
            }
        }
    }
    let each = laid.into_iter().enumerate();
    each.flat_map(|(which, held)| {
        held.into_iter()
            .map(move |(class, mesh)| (which, class, mesh))
    })
    .collect()
}

impl Laid {
    /// What of a triangle the picture is on, `lift` metres over it; `None` if none is.
    fn piece(&self, corners: [Point3; 3], lift: f64) -> Option<Vec<Corner>> {
        let ([x, y], size) = (self.overlay.position, self.overlay.size);
        let (z, reach) = (self.overlay.height, self.overlay.reach);
        let middle = Point3::new(x, y, z.unwrap_or(0.0));
        let [right, up, out] = self.axes.map(|[x, y, z]| Vector3::new(x, y, z));
        // What faces away from it, or is seen on edge, it is not on.
        let [a, b, c] = corners;
        let normal = (b - a).cross(c - a);
        if normal.dot(out) <= normal.norm() * 1e-3 {
            return None;
        }
        // Where a corner is in the picture, from 0 to 1.
        let piece = corners.map(|point| -> Corner {
            let off = point - middle;
            let place = [(right, size[0]), (up, size[1])];
            (point, place.map(|(axis, long)| off.dot(axis) / long + 0.5))
        });
        let mut piece = piece.to_vec();
        for axis in 0..2 {
            piece = clip(&piece, |(_, uv)| uv[axis]);
            piece = clip(&piece, |(_, uv)| 1.0 - uv[axis]);
        }
        if z.is_some() {
            let before = |(at, _): &Corner| (*at - middle).dot(out);
            piece = clip(&piece, |corner| reach - before(corner));
            piece = clip(&piece, |corner| reach + before(corner));
        }
        for (at, _) in &mut piece {
            *at = *at + out * lift;
        }
        (piece.len() >= 3).then_some(piece)
    }
}

/// What the meshes of the level wear in their slots, by the names of the paints that are
/// made for it: the looks of the map's own, and those of the models that `drawn` has the
/// names of the meshes of.
pub(crate) fn looks(
    dressing: &Dressing,
    models: &[SceneAsset],
    drawn: impl Fn(&AssetId) -> Vec<String>,
    palette: &mut Palette,
) -> Result<BTreeMap<String, BTreeMap<String, String>>, ExportError> {
    let mut paints = BTreeMap::new();
    for (key, look) in &dressing.looks {
        let at = palette.look(key, look, PaintEntry::default())?;
        paints.insert(key.as_str(), palette.paints()[at].name.clone());
    }
    let mut looks: BTreeMap<_, BTreeMap<_, _>> = BTreeMap::new();
    for (mesh, slots) in &dressing.slots {
        let made = slots.iter().filter_map(|(slot, key)| {
            let paint = paints.get(key.as_str())?;
            Some((slot.clone(), paint.clone()))
        });
        looks.insert(mesh.clone(), made.collect());
    }
    for entry in models {
        let Some(look) = dressing.assets.get(entry.asset.id.as_str()) else {
            continue;
        };
        let mut slots = BTreeMap::new();
        for at in palette.of(&entry.asset.id, &entry.model) {
            let Some(under) = palette.paints()[at].whole.clone() else {
                continue;
            };
            let slot = under.name.clone();
            let changed = palette.look(&format!("{}_{slot}", entry.asset.id), look, under)?;
            slots.insert(slot, palette.paints()[changed].name.clone());
        }
        for mesh in drawn(&entry.asset.id) {
            looks.insert(mesh, slots.clone());
        }
    }
    Ok(looks)
}
