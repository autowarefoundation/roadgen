//! What a scene wears that its map does not say: surfaces that are to look otherwise, and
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

use serde::Deserialize;

use roadgen_core::geometry::{Grid, Point3, Vector3};
use roadgen_core::id::AssetId;
use roadgen_core::semantics::SemanticClass;
use roadgen_core::ValidatedMap;

use crate::assets::Palette;
use crate::error::ExportError;
use crate::mesh::{clip, Corner, Mesh};
use crate::package::PaintEntry;
use crate::scene::{class_of, SceneAsset};

/// How far a picture is over what it is on, in metres, and each over the one before it.
const LIFT: f64 = 0.004;
const APART: f64 = 0.001;
/// And how many there are over each other at most that each still is.
const MOST: usize = 20;
/// How wide the squares are that overlays are looked for in, in metres.
const CELL: f64 = 8.0;

/// All of it, as whoever holds the scene says it.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(default)]
pub struct Dressing {
    /// The looks, by a name of their own.
    pub looks: BTreeMap<String, Look>,
    /// Which of them a mesh wears: by the mesh's name, and by the slot's.
    pub slots: BTreeMap<String, BTreeMap<String, String>>,
    /// What an asset's own materials are changed by.
    pub assets: BTreeMap<String, Look>,
    /// In the order they were laid.
    pub overlays: Vec<Overlay>,
}

/// What a surface is to look like. What is not said is as it was.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(default)]
pub struct Look {
    /// Linear RGB, which the picture is multiplied by.
    pub color: Option<[f64; 3]>,
    pub roughness: Option<f64>,
    pub metallic: Option<f64>,
    pub opacity: Option<f64>,
    /// How many times as large its pictures are as they would be.
    pub uv_scale: Option<f64>,
    /// The files of its pictures: `color`, `normal`, `roughness`, `metallic`, `emission`
    /// and `opacity`.
    pub images: BTreeMap<String, PathBuf>,
}

impl Overlay {
    /// What it is laid on as a material before its look: one that lets through, or that
    /// only adds light if it has none but light to give.
    pub(crate) fn under(&self) -> PaintEntry {
        let has = |kind| self.look.images.contains_key(kind);
        let glows = has("emission") && !has("color");
        PaintEntry {
            blend: if glows { "add" } else { "blend" },
            ..PaintEntry::default()
        }
    }
}

/// A picture laid on the map from above, or from in front.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Overlay {
    pub id: String,
    pub look: Look,
    /// Its middle; without a height it is on whatever is there, at any.
    pub position: (f64, f64, Option<f64>),
    /// Its right, its up and the way out of it, each a metre long.
    pub axes: [[f64; 3]; 3],
    pub size: [f64; 2],
    /// How far before and behind its middle it reaches, when that has a height.
    pub reach: f64,
    /// The classes it is on, and the elements instead if there are any.
    pub classes: Vec<String>,
    pub elements: Option<Vec<String>>,
}

impl Look {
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
            match kind.as_str() {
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

/// The package's own path for a picture of a look, and its bytes.
pub(crate) fn read(file: &PathBuf) -> Result<Vec<u8>, ExportError> {
    fs::read(file).map_err(|error| ExportError::Io(format!("{}: {error}", file.display())))
}

/// The box round an overlay, as far as it reaches, in plan.
fn plan_of(overlay: &Overlay) -> ([f64; 2], [f64; 2]) {
    let [right, up, out] = overlay.axes;
    let (x, y, z) = overlay.position;
    // One with no height is on whatever is under it, straight down.
    let reach = z.map_or(0.0, |_| overlay.reach);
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
    map: &ValidatedMap,
    meshes: &[Mesh],
    overlays: &[Overlay],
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
    for mesh in meshes {
        let class = class_of(map, mesh);
        let on: Vec<bool> = overlays
            .iter()
            .map(|overlay| match &overlay.elements {
                Some(elements) => mesh.elements.iter().any(|held| elements.contains(held)),
                None => overlay.classes.iter().any(|held| held == class.as_str()),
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

impl Overlay {
    /// What of a triangle the picture is on, `lift` metres over it; `None` if none is.
    fn piece(&self, corners: [Point3; 3], lift: f64) -> Option<Vec<Corner>> {
        let (x, y, z) = self.position;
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
            let place = [(right, self.size[0]), (up, self.size[1])];
            (point, place.map(|(axis, long)| off.dot(axis) / long + 0.5))
        });
        let mut piece = piece.to_vec();
        for axis in 0..2 {
            piece = clip(&piece, |(_, uv)| uv[axis]);
            piece = clip(&piece, |(_, uv)| 1.0 - uv[axis]);
        }
        if z.is_some() {
            let before = |(at, _): &Corner| (*at - middle).dot(out);
            piece = clip(&piece, |corner| self.reach - before(corner));
            piece = clip(&piece, |corner| self.reach + before(corner));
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
