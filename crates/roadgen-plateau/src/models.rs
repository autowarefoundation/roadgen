//! What the city model has the faces of, with the pictures on them, as models beside the
//! map: the buildings here, and what stands beside the road by way of [`crate::furniture`].
//!
//! The IR states a building as a block with a roof, which is what every format it is
//! written to has a word for. The faces LOD2 has, and the photographs on them, are a
//! model of the building, so they go where the IR keeps models: a glTF file per
//! building, and an [`Asset`] that is drawn in its place. The pictures are shared
//! among many buildings, and so are kept once each beside the files.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

use base64::Engine;
use roadgen_core::asset::{Asset, AssetMode, Evidence, EvidenceKind, Note, Placement, Provenance};
use roadgen_core::geometry::plan::ring_contains;
use roadgen_core::geometry::Point3;
use roadgen_core::id::{AssetId, BuildingId};
use roadgen_core::map::Map;
use roadgen_core::semantics::SemanticClass;
use roadgen_core::trace::IrRef;
use serde_json::json;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};

use crate::frame::Frame;
use crate::gml::{Building, Face, Side};
use crate::{ImportError, Notes};

/// The normal of a ring, as long as the area it encloses (Newell).
pub fn normal(ring: &[Point3]) -> [f64; 3] {
    let mut sum = [0.0; 3];
    let from = ring[0];
    for (index, a) in ring.iter().enumerate() {
        let b = ring[(index + 1) % ring.len()];
        let (a, b) = (*a - from, b - from);
        sum[0] += a.y * b.z - a.z * b.y;
        sum[1] += a.z * b.x - a.x * b.z;
        sum[2] += a.x * b.y - a.y * b.x;
    }
    sum.map(|value| value / 2.0)
}

/// What a face is made of: a picture, or a plain colour, in thousandths of the light
/// there is, with a name.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Material {
    Picture(usize),
    Plain(&'static str, [u16; 3]),
}

const ROOF: Material = Material::Plain("roof", [360, 350, 340]);
const WALL: Material = Material::Plain("wall", [600, 590, 560]);

/// A colour as a document has it, for a screen, as light.
fn painted(colour: [f32; 3]) -> Material {
    let light = colour.map(|value| {
        let value = value.clamp(0.0, 1.0);
        let light = if value <= 0.04045 {
            value / 12.92
        } else {
            ((value + 0.055) / 1.055).powf(2.4)
        };
        (light * 1000.0).round() as u16
    });
    Material::Plain("painted", light)
}

/// The corners of one material's triangles, three by three.
#[derive(Default)]
struct Soup {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    places: Vec<[f32; 2]>,
}

/// What a model is of.
pub struct Model<'a> {
    pub id: &'a str,
    /// What it is drawn in place of, if not beside everything.
    pub element: Option<IrRef>,
    pub class: SemanticClass,
    pub method: String,
    pub source: String,
}

pub struct Models<'a> {
    folder: &'a Path,
    /// Where in the folder: the kind of thing they are of.
    under: &'static str,
    pictures: &'a [PathBuf],
    /// What each picture is kept as, relative to where the models are; `None` for one that is not
    /// there or cannot be read.
    kept: HashMap<usize, Option<String>>,
    written: usize,
    pictured: usize,
    missing: usize,
}

impl<'a> Models<'a> {
    pub fn new(folder: &'a Path, under: &'static str, pictures: &'a [PathBuf]) -> Models<'a> {
        Models {
            folder,
            under,
            pictures,
            kept: HashMap::new(),
            written: 0,
            pictured: 0,
            missing: 0,
        }
    }

    /// Writes a building's model and puts it on the map, if it has faces.
    pub fn put(
        &mut self,
        map: &mut Map,
        building: &Building,
        id: &BuildingId,
        foot: Point3,
        frame: &Frame,
        notes: &mut Notes,
    ) -> Result<(), ImportError> {
        let mut faces = Vec::new();
        for volume in &building.volumes {
            // LOD3 is LOD2 again with openings in it; where there are both, one is drawn.
            let lod = volume.faces.iter().map(|face| face.lod).min();
            let drawn = volume.faces.iter().filter(|face| Some(face.lod) == lod);
            faces.extend((drawn.filter(|face| face.side != Side::Ground)).map(
                |face| match face.side {
                    Side::Roof => (face, ROOF),
                    _ => (face, WALL),
                },
            ));
        }
        let model = Model {
            id: &building.id,
            element: Some(IrRef::Building(id.clone())),
            class: SemanticClass::Building,
            method: "CityGML LOD2".to_owned(),
            source: format!("citygml building:{}", building.id),
        };
        self.stand(map, model, &faces, foot, frame, notes)?;
        Ok(())
    }

    /// Writes the model of these faces, each of the colour beside it if the document gives
    /// it none, and puts it on the map. False when there is nothing of them to draw.
    pub fn stand(
        &mut self,
        map: &mut Map,
        model: Model<'_>,
        faces: &[(&Face, Material)],
        foot: Point3,
        frame: &Frame,
        notes: &mut Notes,
    ) -> Result<bool, ImportError> {
        let mut soups: BTreeMap<Material, Soup> = BTreeMap::new();
        for (face, plain) in faces {
            let picture = match &face.picture {
                Some((picture, _)) => self
                    .keep(*picture, notes)?
                    .then_some(Material::Picture(*picture)),
                None => None,
            };
            let material = picture.unwrap_or(face.colour.map_or(*plain, painted));
            add(soups.entry(material).or_default(), face, foot, frame)?;
        }
        soups.retain(|_, soup| !soup.positions.is_empty());
        if soups.is_empty() {
            return Ok(false);
        }
        // An identifier may hold anything; a file name on every system may not.
        let safe: String = (model.id.chars())
            .map(|c| {
                if c.is_alphanumeric() || "-_".contains(c) {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let uri = format!("{}/{safe}.gltf", self.under);
        self.write(&self.folder.join(&uri), &gltf(&soups, &self.kept))?;
        self.written += 1;
        self.pictured += usize::from(soups.keys().any(|it| matches!(it, Material::Picture(_))));
        let asset = AssetId::new(model.id);
        map.note(Note::Asset(Box::new(Asset {
            id: asset.clone(),
            uri,
            sha256: None,
            mode: match model.element {
                Some(_) => AssetMode::Replace,
                None => AssetMode::Add,
            },
            elements: model.element.into_iter().collect(),
            placement: Placement::upright(foot, 0.0),
            class: model.class,
            component: None,
            collision: None,
            attachments: Vec::new(),
            provenance: Provenance {
                source: Some("Project PLATEAU (MLIT)".to_owned()),
                method: Some(model.method),
                ..Provenance::default()
            },
            levels: BTreeMap::new(),
            parts: BTreeMap::new(),
        })));
        map.note(Note::Evidence(Evidence {
            element: IrRef::Asset(asset),
            kind: EvidenceKind::Observed,
            confidence: None,
            source: Some(model.source),
        }));
        Ok(true)
    }

    fn write(&self, path: &Path, bytes: &[u8]) -> Result<(), ImportError> {
        let failed =
            |error: std::io::Error| ImportError::Io(format!("{}: {error}", path.display()));
        if let Some(folder) = path.parent() {
            std::fs::create_dir_all(folder).map_err(failed)?;
        }
        std::fs::write(path, bytes).map_err(failed)
    }

    /// Copies a picture beside the models the first time it is asked for, and says
    /// whether it is there.
    fn keep(&mut self, picture: usize, notes: &mut Notes) -> Result<bool, ImportError> {
        if let Some(kept) = self.kept.get(&picture) {
            return Ok(kept.is_some());
        }
        let path = &self.pictures[picture];
        let stem = path
            .file_stem()
            .map_or("picture".into(), |stem| stem.to_string_lossy());
        let mut kept = None;
        if let Ok(bytes) = std::fs::read(path) {
            // By what it is rather than by what it is called.
            let (extension, bytes) = match image::guess_format(&bytes) {
                Ok(image::ImageFormat::Jpeg) => ("jpg", Some(bytes)),
                Ok(image::ImageFormat::Png) => ("png", Some(bytes)),
                Ok(_) => ("png", as_png(&bytes)),
                Err(_) => ("", None),
            };
            if let Some(bytes) = bytes {
                // Two deliveries may call different pictures the same.
                let name = format!("pictures/{picture}_{stem}.{extension}");
                self.write(&self.folder.join(self.under).join(&name), &bytes)?;
                kept = Some(name);
            }
        }
        if kept.is_none() {
            self.missing += 1;
            if self.missing == 1 {
                notes.note(format!(
                    "{} is not there or is no picture; what shows it, or another like it, \
                     is a plain colour",
                    path.display()
                ));
            }
        }
        let there = kept.is_some();
        self.kept.insert(picture, kept);
        Ok(there)
    }

    /// Says how many `what`, "buildings have a model", there are.
    pub fn finish(self, what: &str, notes: &mut Notes) {
        if self.written == 0 {
            return;
        }
        notes.note(format!(
            "{} {what}, {} of them with pictures ({} are missing)",
            self.written, self.pictured, self.missing
        ));
    }
}

fn as_png(bytes: &[u8]) -> Option<Vec<u8>> {
    let mut out = std::io::Cursor::new(Vec::new());
    image::load_from_memory(bytes)
        .ok()?
        .to_rgb8()
        .write_to(&mut out, image::ImageFormat::Png)
        .ok()?;
    Some(out.into_inner())
}

/// Adds a face's triangles, its corners about `foot`.
fn add(soup: &mut Soup, face: &Face, foot: Point3, frame: &Frame) -> Result<(), ImportError> {
    let mut rings: Vec<Vec<Point3>> = Vec::new();
    for ring in std::iter::once(&face.polygon.exterior).chain(&face.polygon.interiors) {
        let ring = ring.iter().map(|&at| {
            let at = frame.place(at)?;
            Ok(Point3::new(at.x - foot.x, at.y - foot.y, at.z - foot.z))
        });
        rings.push(ring.collect::<Result<_, ImportError>>()?);
    }
    let facing = normal(&rings[0]);
    let long = facing.iter().map(|n| n * n).sum::<f64>().sqrt();
    if long < 1e-6 {
        return Ok(());
    }
    let facing = facing.map(|n| n / long);
    let places = face.picture.as_ref().map(|(_, places)| places);
    // glTF has y up and its pictures from the top.
    let turned = |[x, y, z]: [f64; 3]| [x as f32, z as f32, -y as f32];
    for triangle in triangles(&rings, facing) {
        for (ring, corner) in triangle {
            let at = rings[ring][corner];
            soup.positions.push(turned([at.x, at.y, at.z]));
            soup.normals.push(turned(facing));
            let [u, v] = places.map_or([0.0, 0.0], |places| places[ring][corner]);
            soup.places.push([u as f32, 1.0 - v as f32]);
        }
    }
    Ok(())
}

/// A corner of a polygon: which ring, and which of its points.
type Corner = (usize, usize);

/// The triangles a flat polygon with holes is, each the polygon's own way round.
fn triangles(rings: &[Vec<Point3>], facing: [f64; 3]) -> Vec<[Corner; 3]> {
    // Axes in the plane, right-handed about the way it faces.
    let [x, y, z] = facing;
    let across = if z.abs() < 0.9 {
        let long = x.hypot(y);
        [-y / long, x / long, 0.0]
    } else {
        let long = x.hypot(z);
        [z / long, 0.0, -x / long]
    };
    let up = [
        y * across[2] - z * across[1],
        z * across[0] - x * across[2],
        x * across[1] - y * across[0],
    ];
    let flat = |at: Point3| {
        let on = |axis: [f64; 3]| at.x * axis[0] + at.y * axis[1] + at.z * axis[2];
        [on(across), on(up)]
    };
    let outline: Vec<Vec<[f64; 2]>> = rings
        .iter()
        .map(|ring| ring.iter().map(|&at| flat(at)).collect())
        .collect();
    if let [ring] = &outline[..] {
        if ring.len() == 3 {
            return vec![[(0, 0), (0, 1), (0, 2)]];
        }
    }
    let mut mesh: ConstrainedDelaunayTriangulation<Point2<f64>> = Default::default();
    let mut corners: Vec<Corner> = Vec::new();
    for (index, ring) in outline.iter().enumerate() {
        let mut handles = Vec::with_capacity(ring.len());
        for (corner, at) in ring.iter().enumerate() {
            let Ok(handle) = mesh.insert(Point2::new(at[0], at[1])) else {
                return Vec::new();
            };
            if handle.index() == corners.len() {
                corners.push((index, corner));
            }
            handles.push(handle);
        }
        for (at, &from) in handles.iter().enumerate() {
            let to = handles[(at + 1) % handles.len()];
            // An outline that crosses itself is drawn as far as it does not.
            if from != to && mesh.can_add_constraint(from, to) {
                mesh.add_constraint(from, to);
            }
        }
    }
    // Even-odd, so that a hole is one whichever way round it is written.
    let inside = |at: [f64; 2]| {
        let round = outline.iter().filter(|ring| ring_contains(ring, at));
        round.count() % 2 == 1
    };
    mesh.inner_faces()
        .filter(|face| {
            let middle = face.center();
            inside([middle.x, middle.y])
        })
        .map(|face| face.vertices().map(|vertex| corners[vertex.fix().index()]))
        .collect()
}

/// A model as a glTF file with its geometry inside it and its pictures beside it.
fn gltf(soups: &BTreeMap<Material, Soup>, kept: &HashMap<usize, Option<String>>) -> Vec<u8> {
    let mut bytes: Vec<u8> = Vec::new();
    let mut views = Vec::new();
    let mut accessors = Vec::new();
    let mut materials = Vec::new();
    let mut primitives = Vec::new();
    let mut images = Vec::new();
    for (material, soup) in soups {
        let count = soup.positions.len();
        let mut put = |values: Vec<f32>, kind: &str| {
            let offset = bytes.len();
            bytes.extend(values.iter().flat_map(|value| value.to_le_bytes()));
            views.push(json!({
                "buffer": 0, "byteOffset": offset, "byteLength": bytes.len() - offset,
                "target": 34962,
            }));
            let mut accessor = json!({
                "bufferView": views.len() - 1, "componentType": 5126, "count": count,
                "type": kind,
            });
            if primitives.len() * 3 == accessors.len() {
                // The positions come first, and alone have to say how far they reach.
                let reach = |start: f32, pick: fn(f32, f32) -> f32| -> Vec<f32> {
                    (0..3)
                        .map(|axis| {
                            let along = values.iter().skip(axis).step_by(3).copied();
                            along.fold(start, pick)
                        })
                        .collect()
                };
                accessor["min"] = json!(reach(f32::INFINITY, f32::min));
                accessor["max"] = json!(reach(f32::NEG_INFINITY, f32::max));
            }
            accessors.push(accessor);
            accessors.len() - 1
        };
        let position = put(soup.positions.concat(), "VEC3");
        let normal = put(soup.normals.concat(), "VEC3");
        let place = put(soup.places.concat(), "VEC2");
        let look = |name: String, colour: [f64; 4]| {
            json!({
                "name": name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": colour, "metallicFactor": 0.0, "roughnessFactor": 0.9,
                },
            })
        };
        materials.push(match material {
            Material::Picture(picture) => {
                let name = kept[picture].as_deref().unwrap_or_default();
                images.push(json!({ "uri": name }));
                let mut look = look(format!("picture_{picture}"), [1.0; 4]);
                look["pbrMetallicRoughness"]["baseColorTexture"] =
                    json!({ "index": images.len() - 1 });
                look
            }
            Material::Plain(name, light) => {
                let [red, green, blue] = light.map(|value| f64::from(value) / 1000.0);
                look((*name).to_owned(), [red, green, blue, 1.0])
            }
        });
        primitives.push(json!({
            "attributes": { "POSITION": position, "NORMAL": normal, "TEXCOORD_0": place },
            "material": materials.len() - 1,
        }));
    }
    let data = base64::engine::general_purpose::STANDARD.encode(&bytes);
    let mut out = json!({
        "asset": { "version": "2.0", "generator": "roadgen" },
        "scene": 0,
        "scenes": [{ "nodes": [0] }],
        "nodes": [{ "mesh": 0 }],
        "meshes": [{ "primitives": primitives }],
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{
            "byteLength": bytes.len(),
            "uri": format!("data:application/octet-stream;base64,{data}"),
        }],
    });
    if !images.is_empty() {
        let textures: Vec<_> = (0..images.len())
            .map(|at| json!({ "source": at }))
            .collect();
        out["images"] = json!(images);
        out["textures"] = json!(textures);
    }
    out.to_string().into_bytes()
}
