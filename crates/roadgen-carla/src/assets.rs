//! The 3D models put on the map, read.
//!
//! An [`Asset`] names a file, and this turns the file into the same [`Mesh`] the rest
//! of the crate is made of, so that a sign somebody modelled goes wherever a generated
//! one does: into the scene, into the props CARLA imports, into the point cloud.
//!
//! Two formats are read. **glTF** (`.glb`, `.gltf`) is what modelling tools export and
//! what a program that models should write: triangles, materials and pictures in one
//! file. Its axes are its own — `y` up — and it is turned into the asset's frame, `z`
//! up, the way every reader of glTF into such a world turns it, Blender included:
//! `(x, y, z)` becomes `(x, -z, y)`. **Wavefront** (`.obj`) says nothing about axes, so
//! it is read as already being in the asset's frame, `z` up and in metres.
//!
//! Anything else — `.blend`, `.fbx` — is for a program that has that format's own
//! reader to convert first, and is refused here with that advice rather than left out
//! in silence: an asset that replaces an element and cannot be read is a hole.

use std::collections::{BTreeSet, HashMap};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use base64::Engine as _;
use sha2::{Digest, Sha256};

use roadgen_core::asset::{Asset, AssetMode};
use roadgen_core::geometry::{Point3, Vector3};
use roadgen_core::id::AssetId;
use roadgen_core::semantics::SemanticClass;

use crate::dressing::{self, Look};
use crate::error::ExportError;
use crate::fbx::{self, Paint};
use crate::furniture::{Furniture, Placed};
use crate::materials::{self, TEXTURE_DIRECTORY};
use crate::mesh::Mesh;
use crate::package::PaintEntry;
use crate::parts::{self, Files};
use crate::props::{besides, Others};
use crate::scene::{bounds_of, SceneAsset};
use crate::tags::{self, Role};

/// A material of a model, as its file says it.
#[derive(Debug, Clone, PartialEq)]
pub struct ModelMaterial {
    pub name: String,
    /// Linear RGB, 0 to 1.
    pub color: [f64; 3],
    pub roughness: f64,
    pub metallic: f64,
    /// Linear RGB, any strength.
    pub emission: [f64; 3],
    /// Its own share of what is behind it, 1 for none, and how its picture's is taken.
    pub opacity: f64,
    pub alpha: Alpha,
    pub two_sided: bool,
    /// The pictures that say it texel by texel, each an index into [`Model::images`]: the
    /// colour, the normals, the roughness in green and the metal in blue, and the light.
    pub image: Option<usize>,
    pub normal: Option<usize>,
    pub surface: Option<usize>,
    pub light: Option<usize>,
}

/// What a glTF does with the alpha of a surface.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Alpha {
    #[default]
    Opaque,
    /// It is there where it has more than this, and otherwise not.
    Mask(f64),
    Blend,
}

impl Default for ModelMaterial {
    /// Light grey, dull and solid.
    fn default() -> Self {
        ModelMaterial {
            name: "Default".into(),
            color: [0.8; 3],
            roughness: 0.8,
            metallic: 0.0,
            emission: [0.0; 3],
            opacity: 1.0,
            alpha: Alpha::Opaque,
            two_sided: false,
            image: None,
            normal: None,
            surface: None,
            light: None,
        }
    }
}

/// A picture a model carries: its bytes, as the file has them.
#[derive(Debug, Clone, PartialEq)]
pub struct Image {
    /// `png` or `jpg`.
    pub extension: &'static str,
    pub bytes: Vec<u8>,
}

impl Image {
    /// What its bytes say it is, whatever the file it is from called it.
    pub(crate) fn mime(&self) -> &'static str {
        match &self.bytes {
            held if held.starts_with(&[0xff, 0xd8]) => "image/jpeg",
            held if held.get(8..12) == Some(b"WEBP") => "image/webp",
            _ => "image/png",
        }
    }
}

/// A model, in its asset's own frame: metres, `z` up.
#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    /// Its triangles, with [`Mesh::materials`] indexing `materials` here and not the
    /// crate's own table.
    pub mesh: Mesh,
    pub materials: Vec<ModelMaterial>,
    pub images: Vec<Image>,
    /// The files it is in. The digest of the whole is what [`Asset::sha256`] holds.
    pub files: Files,
    /// The corners of the box round it.
    pub bounds: [[f64; 3]; 2],
    /// The names in it that an asset's `parts` may have, `node:` or `material:` before
    /// each.
    pub names: BTreeSet<String>,
    /// Its nodes that have a name, each with the one it is under. Until the mesh is an
    /// asset's, the owners of its triangles are these.
    pub nodes: Vec<(String, Option<usize>)>,
}

pub(crate) fn wrong(path: &Path, detail: impl std::fmt::Display) -> ExportError {
    ExportError::Asset(format!("{}: {detail}", path.display()))
}

/// The role a model's mesh is given, which says how the rest of the crate files it.
pub fn role_of(class: SemanticClass) -> Role {
    match class {
        SemanticClass::Building => Role::Building,
        SemanticClass::TrafficLight => Role::TrafficLight,
        SemanticClass::TrafficSign => Role::TrafficSign,
        _ => Role::Structure,
    }
}

/// The folder CARLA's tagger reads as this class: the spellings of its
/// `GetLabelByFolderName`.
pub fn folder_of(class: SemanticClass) -> &'static str {
    match class {
        SemanticClass::Road | SemanticClass::Gutter => "Road",
        SemanticClass::RoadMarking => "RoadLine",
        SemanticClass::Sidewalk | SemanticClass::Curb => "SideWalk",
        SemanticClass::Terrain => "Terrain",
        SemanticClass::Water => "Water",
        SemanticClass::Structure => "Bridge",
        SemanticClass::Building => "Building",
        SemanticClass::Wall => "Wall",
        SemanticClass::Fence => "Fence",
        SemanticClass::GuardRail => "GuardRail",
        SemanticClass::Pole => "Pole",
        SemanticClass::TrafficLight => "TrafficLight",
        SemanticClass::TrafficSign => "TrafficSign",
        SemanticClass::Vegetation => "Vegetation",
        SemanticClass::Static => "Static",
        SemanticClass::Other => "Other",
    }
}

/// Where an asset's file is: its `uri` under `root`, or the `uri` itself when that
/// is absolute.
pub fn path_of(asset: &Asset, root: &Path) -> PathBuf {
    root.join(&asset.uri)
}

/// Reads the file a model is in.
pub fn load(path: &Path) -> Result<Model, ExportError> {
    let bytes = fs::read(path)
        .map_err(|error| wrong(path, format!("the model could not be read: {error}")))?;
    let mut model = read_whole(path, &bytes)?;
    model.files = Files::of(path, &bytes);
    Ok(model)
}

/// [`read`], and how large the model is.
pub(crate) fn read_whole(path: &Path, bytes: &[u8]) -> Result<Model, ExportError> {
    let mut model = read(path, bytes)?;
    model.bounds = bounds_of(model.mesh.positions.iter().copied());
    Ok(model)
}

/// Whether the file is the one the asset was put on the map with, if it says which.
pub(crate) fn check(asset: &Asset, model: &Model, path: &Path) -> Result<(), ExportError> {
    let Files { own, whole, .. } = &model.files;
    match &asset.sha256 {
        // A map made before a model was all of its files has the digest of the one.
        Some(stated) if stated != whole && stated != own => Err(wrong(
            path,
            format!(
                "it, or a file it names, is not the one {} was put on the map with: the \
                 SHA-256 is {whole}, and {stated} was stated. Put the asset on the map \
                 again to take the file as it is now",
                asset.id
            ),
        )),
        _ => Ok(()),
    }
}

/// Says of a model's mesh that it is the asset's: its name, its role and whose its
/// triangles are.
pub(crate) fn claim(mesh: &mut Mesh, asset: &Asset, model: &Model) {
    mesh.role = role_of(asset.class);
    mesh.name = asset.id.to_string();
    if asset.parts.is_empty() {
        mesh.owners.fill(None);
    } else {
        let mut found = HashMap::new();
        for (owner, &slot) in mesh.owners.iter_mut().zip(&mesh.slots) {
            *owner = *found
                .entry((*owner, slot))
                .or_insert_with(|| part_of(asset, model, mesh.materials[slot], *owner));
        }
    }
    for element in &asset.elements {
        mesh.also(element);
    }
    // One element is what the whole model is of; of several, no triangle says whose
    // it is.
    if let [element] = &asset.elements[..] {
        mesh.belongs_to(element);
    }
}

/// Which of the asset's elements what is in a material and at a node of its model is of:
/// the material's, or else that of the nearest node it is under that is one's.
fn part_of(asset: &Asset, model: &Model, material: usize, node: Option<usize>) -> Option<usize> {
    let above = |at: &usize| model.nodes[*at].1;
    let nodes = std::iter::successors(node, above).map(|at| format!("node:{}", model.nodes[at].0));
    let mut parts = model
        .materials
        .get(material)
        .map(|held| format!("material:{}", held.name))
        .into_iter()
        .chain(nodes);
    let element = parts.find_map(|part| asset.parts.get(&part))?;
    asset.elements.iter().position(|held| held == element)
}

/// Whether a model has parts of these names, each told from the others by anything that
/// reads it: Blender puts a number after a name that is there already, and cuts long ones.
pub fn check_parts(asset: &Asset, model: &Model, path: &Path) -> Result<(), ExportError> {
    fn plain(name: &str) -> &str {
        match name.rsplit_once('.') {
            Some((base, end)) if end.len() >= 3 && end.bytes().all(|b| b.is_ascii_digit()) => base,
            _ => name,
        }
    }
    for (part, element) in &asset.parts {
        if !asset.elements.contains(element) {
            let said = format!("{part} is said to be {element}, which it is not a model of");
            return Err(wrong(path, said));
        }
        if !model.names.contains(part) {
            let known = model.names.iter().cloned().collect::<Vec<_>>().join(", ");
            return Err(wrong(path, format!("it has no {part}, but {known}")));
        }
        let same = |name: &&String| *name != part && plain(name) == plain(part);
        if let Some(other) = model.names.iter().find(same) {
            let said = format!("{part} and {other} cannot be told apart in Blender: rename one");
            return Err(wrong(path, said));
        }
        if part
            .split_once(':')
            .is_some_and(|(_, name)| name.len() > 63)
        {
            return Err(wrong(
                path,
                format!("{part} is too long a name for Blender"),
            ));
        }
    }
    Ok(())
}

/// The SHA-256 of a file's bytes in lower-case hex, as [`Asset::sha256`] holds it.
pub fn digest(bytes: &[u8]) -> String {
    hex(&Sha256::digest(bytes))
}

/// Bytes in lower-case hex.
pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

/// What a file's name says it is, in lower case, without the dot.
pub(crate) fn extension_of(path: &Path) -> String {
    let extension = path.extension().unwrap_or_default();
    extension.to_string_lossy().to_ascii_lowercase()
}

/// Reads a model from a file's bytes, in the format its name says it is.
pub fn read(path: &Path, bytes: &[u8]) -> Result<Model, ExportError> {
    let model = match extension_of(path).as_str() {
        "glb" | "gltf" => gltf_model(path, bytes)?,
        "obj" => obj_model(path, bytes)?,
        _ => {
            return Err(wrong(
                path,
                "not a format roadgen reads: a model is glTF (`.glb`, `.gltf`) or \
                 Wavefront (`.obj`). `roadgen.blender.convert` turns what Blender can \
                 open into the first",
            ))
        }
    };
    if model.mesh.is_empty() {
        return Err(wrong(path, "it has no triangles in it"));
    }
    if model.mesh.positions.iter().any(|p| !p.is_finite()) {
        return Err(wrong(path, "it has a vertex that is nowhere"));
    }
    Ok(model)
}

fn empty() -> Model {
    Model {
        mesh: Mesh::new("", Role::Structure, 0),
        materials: Vec::new(),
        images: Vec::new(),
        files: Files::default(),
        bounds: [[0.0; 3]; 2],
        names: BTreeSet::new(),
        nodes: Vec::new(),
    }
}

/// The triangles of every mesh in the file's scene, each where its node puts it.
fn gltf_model(path: &Path, bytes: &[u8]) -> Result<Model, ExportError> {
    let document = gltf::Gltf::from_slice(bytes).map_err(|error| wrong(path, error))?;
    let folder = path.parent().unwrap_or(Path::new(""));
    let outside = |uri: &str| -> Result<Vec<u8>, ExportError> {
        match parts::outside(uri) {
            None => {
                let (_, data) = uri
                    .split_once(";base64,")
                    .ok_or_else(|| wrong(path, "a data URI in it is not base64"))?;
                base64::engine::general_purpose::STANDARD
                    .decode(data)
                    .map_err(|error| wrong(path, error))
            }
            Some(name) => {
                let file = folder.join(name);
                fs::read(&file).map_err(|error| wrong(&file, error))
            }
        }
    };
    let buffers = document
        .buffers()
        .map(|buffer| match buffer.source() {
            gltf::buffer::Source::Bin => document
                .blob
                .clone()
                .ok_or_else(|| wrong(path, "it has no binary part and refers to it")),
            gltf::buffer::Source::Uri(uri) => outside(uri),
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut model = empty();
    for image in document.images() {
        let (kind, bytes) = match image.source() {
            gltf::image::Source::View { view, mime_type } => {
                let buffer = &buffers[view.buffer().index()];
                let bytes = buffer
                    .get(view.offset()..view.offset() + view.length())
                    .ok_or_else(|| wrong(path, "a picture in it runs past its end"))?;
                (mime_type.to_owned(), bytes.to_vec())
            }
            gltf::image::Source::Uri { uri, mime_type } => {
                (mime_type.unwrap_or(uri).to_owned(), outside(uri)?)
            }
        };
        let kind = kind.to_ascii_lowercase();
        model.images.push(Image {
            extension: if kind.contains("jpg") || kind.contains("jpeg") {
                "jpg"
            } else {
                "png"
            },
            bytes,
        });
    }
    for material in document.materials() {
        let surface = material.pbr_metallic_roughness();
        let [r, g, b, opacity] = surface.base_color_factor();
        let strength = f64::from(material.emissive_strength().unwrap_or(1.0));
        let of = |texture: gltf::Texture| texture.source().index();
        if let Some(name) = material.name() {
            model.names.insert(format!("material:{name}"));
        }
        model.materials.push(ModelMaterial {
            name: material.name().map_or_else(
                || format!("Material_{}", model.materials.len()),
                str::to_owned,
            ),
            color: [r, g, b].map(f64::from),
            roughness: f64::from(surface.roughness_factor()),
            metallic: f64::from(surface.metallic_factor()),
            emission: material.emissive_factor().map(|v| f64::from(v) * strength),
            opacity: f64::from(opacity),
            alpha: match material.alpha_mode() {
                gltf::material::AlphaMode::Opaque => Alpha::Opaque,
                gltf::material::AlphaMode::Blend => Alpha::Blend,
                gltf::material::AlphaMode::Mask => {
                    Alpha::Mask(f64::from(material.alpha_cutoff().unwrap_or(0.5)))
                }
            },
            two_sided: material.double_sided(),
            image: surface.base_color_texture().map(|held| of(held.texture())),
            normal: material.normal_texture().map(|held| of(held.texture())),
            surface: (surface.metallic_roughness_texture()).map(|held| of(held.texture())),
            light: material.emissive_texture().map(|held| of(held.texture())),
        });
    }
    model.mesh.materials = (0..model.materials.len()).collect();

    let scene = document
        .default_scene()
        .or_else(|| document.scenes().next())
        .ok_or_else(|| wrong(path, "it has no scene"))?;
    let mut nodes: Vec<(gltf::Node, Matrix, Option<usize>)> =
        scene.nodes().map(|node| (node, IDENTITY, None)).collect();
    nodes.reverse();
    while let Some((node, parent, mut under)) = nodes.pop() {
        // Blender calls one that has no name what its mesh is called.
        let of_mesh = || node.mesh().and_then(|mesh| mesh.name());
        if let Some(name) = node.name().or_else(of_mesh) {
            model.names.insert(format!("node:{name}"));
            model.nodes.push((name.to_owned(), under));
            under = Some(model.nodes.len() - 1);
        }
        model.mesh.of(under);
        let matrix = times(&parent, &node.transform().matrix());
        let children: Vec<_> = node
            .children()
            .map(|child| (child, matrix, under))
            .collect();
        nodes.extend(children.into_iter().rev());
        for primitive in node.mesh().iter().flat_map(|mesh| mesh.primitives()) {
            add_primitive(path, &mut model, &primitive, &matrix, &buffers)?;
        }
    }
    Ok(model)
}

/// A glTF matrix: columns of rows.
type Matrix = [[f64; 4]; 4];
const IDENTITY: Matrix = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn times(a: &Matrix, b: &[[f32; 4]; 4]) -> Matrix {
    let mut out = [[0.0; 4]; 4];
    for (column, held) in out.iter_mut().enumerate() {
        for (row, value) in held.iter_mut().enumerate() {
            *value = (0..4).map(|k| a[k][row] * f64::from(b[column][k])).sum();
        }
    }
    out
}

fn add_primitive(
    path: &Path,
    model: &mut Model,
    primitive: &gltf::Primitive,
    matrix: &Matrix,
    buffers: &[Vec<u8>],
) -> Result<(), ExportError> {
    use gltf::mesh::Mode;
    let mode = primitive.mode();
    if !matches!(
        mode,
        Mode::Triangles | Mode::TriangleStrip | Mode::TriangleFan
    ) {
        // Points and lines, which nothing here draws.
        return Ok(());
    }
    let reader = primitive.reader(|buffer| buffers.get(buffer.index()).map(Vec::as_slice));
    let Some(positions) = reader.read_positions() else {
        return Ok(());
    };
    let positions: Vec<Point3> = positions
        .map(|p| {
            let [x, y, z] = p.map(f64::from);
            let at = |row: usize| {
                matrix[0][row] * x + matrix[1][row] * y + matrix[2][row] * z + matrix[3][row]
            };
            // glTF's y up to the asset's z up.
            Point3::new(at(0), -at(2), at(1))
        })
        .collect();
    let count = positions.len();
    let uvs: Vec<[f64; 2]> = match reader.read_tex_coords(0) {
        Some(coordinates) => coordinates
            .into_f32()
            // From glTF's origin at the picture's top to every other format's at its
            // bottom.
            .map(|[u, v]| [f64::from(u), 1.0 - f64::from(v)])
            .collect(),
        None => vec![[0.0; 2]; count],
    };
    let indices: Vec<u32> = match reader.read_indices() {
        Some(indices) => indices.into_u32().collect(),
        None => (0..count as u32).collect(),
    };
    if uvs.len() != count || indices.iter().any(|&index| index as usize >= count) {
        return Err(wrong(path, "its triangles name vertices it does not have"));
    }
    let mut triangles: Vec<[u32; 3]> = match mode {
        Mode::Triangles => indices
            .chunks_exact(3)
            .map(|t| [t[0], t[1], t[2]])
            .collect(),
        Mode::TriangleStrip => indices
            .windows(3)
            .enumerate()
            .map(|(i, t)| {
                if i % 2 == 0 {
                    [t[0], t[1], t[2]]
                } else {
                    [t[1], t[0], t[2]]
                }
            })
            .collect(),
        _ => indices
            .windows(2)
            .skip(1)
            .map(|t| [indices[0], t[0], t[1]])
            .collect(),
    };
    // A node that mirrors its mesh turns every face inside out, which glTF says to
    // put right.
    let axis =
        |column: usize| Vector3::new(matrix[column][0], matrix[column][1], matrix[column][2]);
    if axis(0).cross(axis(1)).dot(axis(2)) < 0.0 {
        for triangle in &mut triangles {
            triangle.swap(1, 2);
        }
    }
    let material = match primitive.material().index() {
        Some(index) => index,
        None => plain(model),
    };
    let slot = model.mesh.slot_for(material);
    model.mesh.append(&positions, &uvs, &triangles, slot);
    Ok(())
}

/// The material of a surface that names none: light grey.
fn plain(model: &mut Model) -> usize {
    let plain = ModelMaterial::default();
    match (model.materials.iter()).position(|held| held.name == plain.name) {
        Some(index) => index,
        None => {
            model.materials.push(plain);
            model.materials.len() - 1
        }
    }
}

/// A Wavefront file: faces of any number of corners, and the colours of the `.mtl`
/// beside it.
fn obj_model(path: &Path, bytes: &[u8]) -> Result<Model, ExportError> {
    let text = String::from_utf8_lossy(bytes);
    let folder = path.parent().unwrap_or(Path::new(""));
    let mut model = empty();
    model.mesh.materials.clear();
    let mut positions: Vec<Point3> = Vec::new();
    let mut coordinates: Vec<[f64; 2]> = Vec::new();
    let mut library: HashMap<String, usize> = HashMap::new();
    let mut slot = None;
    for (number, line) in text.lines().enumerate() {
        let malformed = || wrong(path, format!("line {} is malformed: {line}", number + 1));
        let mut words = line.split_whitespace();
        let Some(keyword) = words.next() else {
            continue;
        };
        let numbers = |words: std::str::SplitWhitespace| -> Result<Vec<f64>, ExportError> {
            words
                .map(|word| word.parse().map_err(|_| malformed()))
                .collect()
        };
        match keyword {
            "v" => match numbers(words)?[..] {
                [x, y, z, ..] => positions.push(Point3::new(x, y, z)),
                _ => return Err(malformed()),
            },
            "vt" => match numbers(words)?[..] {
                [u, v, ..] => coordinates.push([u, v]),
                [u] => coordinates.push([u, 0.0]),
                _ => return Err(malformed()),
            },
            "mtllib" => {
                let file = folder.join(parts::picture(&line.trim_start()[keyword.len()..]));
                // A library that is not there leaves its materials grey, as every
                // reader of the format does.
                if let Ok(text) = fs::read(&file) {
                    let text = String::from_utf8_lossy(&text);
                    let folder = file.parent().unwrap_or(folder);
                    mtl(&text, folder, &mut model, &mut library);
                }
            }
            "o" => {
                let name = line[keyword.len()..].trim();
                model.names.insert(format!("node:{name}"));
                model.nodes.push((name.to_owned(), None));
                model.mesh.of(Some(model.nodes.len() - 1));
            }
            "usemtl" => {
                let name = line[keyword.len()..].trim();
                let index = match library.get(name) {
                    Some(&index) => index,
                    None => {
                        let index = plain(&mut model);
                        library.insert(name.to_owned(), index);
                        index
                    }
                };
                slot = Some(model.mesh.slot_for(index));
            }
            "f" => {
                let mut corners = Vec::new();
                let mut uvs = Vec::new();
                for word in words {
                    let mut parts = word.split('/');
                    let mut index = |count: usize| -> Option<usize> {
                        let value: i64 = parts.next()?.parse().ok()?;
                        // Counted from one, or back from the last one so far.
                        let index = if value < 0 {
                            count as i64 + value
                        } else {
                            value - 1
                        };
                        usize::try_from(index).ok().filter(|&index| index < count)
                    };
                    corners.push(positions[index(positions.len()).ok_or_else(malformed)?]);
                    uvs.push(index(coordinates.len()).map_or([0.0; 2], |at| coordinates[at]));
                }
                if corners.len() < 3 {
                    return Err(malformed());
                }
                let slot = match slot {
                    Some(slot) => slot,
                    None => {
                        let index = plain(&mut model);
                        *slot.insert(model.mesh.slot_for(index))
                    }
                };
                // Corners of its own for each face, so that a box has edges.
                let fan: Vec<[u32; 3]> = (1..corners.len() as u32 - 1)
                    .map(|k| [0, k, k + 1])
                    .collect();
                model.mesh.append(&corners, &uvs, &fan, slot);
            }
            _ => {}
        }
    }
    Ok(model)
}

fn mtl(text: &str, folder: &Path, model: &mut Model, library: &mut HashMap<String, usize>) {
    let mut current = None;
    for line in text.lines() {
        let mut words = line.split_whitespace();
        let Some(keyword) = words.next() else {
            continue;
        };
        let rest = line.trim_start()[keyword.len()..].trim();
        if keyword == "newmtl" {
            model.names.insert(format!("material:{rest}"));
            library.insert(rest.to_owned(), model.materials.len());
            current = Some(model.materials.len());
            model.materials.push(ModelMaterial {
                name: rest.to_owned(),
                ..ModelMaterial::default()
            });
            continue;
        }
        let Some(index) = current else {
            continue;
        };
        match keyword {
            "Kd" => {
                let color: Vec<f64> = words.filter_map(|word| word.parse().ok()).collect();
                if let [r, g, b] = color[..] {
                    model.materials[index].color = [r, g, b];
                }
            }
            "Pr" => {
                if let Ok(roughness) = rest.parse() {
                    model.materials[index].roughness = roughness;
                }
            }
            "map_Kd" => {
                if let Ok(bytes) = fs::read(folder.join(parts::picture(rest))) {
                    let jpeg = bytes.starts_with(&[0xff, 0xd8]);
                    model.materials[index].image = Some(model.images.len());
                    model.images.push(Image {
                        extension: if jpeg { "jpg" } else { "png" },
                        bytes,
                    });
                }
            }
            _ => {}
        }
    }
}

/// What the models' surfaces are drawn in, behind the crate's own materials, so that
/// a file may hold a generated sign and a modelled one; and the pictures to go with it.
#[derive(Debug, Clone)]
pub struct Palette {
    paints: Vec<Paint>,
    /// Which paint each material of a model is.
    used: HashMap<*const Model, Vec<usize>>,
    /// Which paint has a name.
    names: HashMap<String, usize>,
    pictures: Vec<(String, Vec<u8>)>,
    /// Where each picture is, by its digest.
    held: HashMap<[u8; 32], usize>,
    /// And by the file it was read from.
    files: HashMap<PathBuf, String>,
    /// Which paint a look of a surface is, by all that is said of both.
    looks: HashMap<String, usize>,
}

impl Default for Palette {
    fn default() -> Self {
        Palette {
            paints: fbx::paints(),
            used: HashMap::new(),
            names: HashMap::new(),
            pictures: Vec::new(),
            held: HashMap::new(),
            files: HashMap::new(),
            looks: HashMap::new(),
        }
    }
}

impl Palette {
    pub fn paints(&self) -> &[Paint] {
        &self.paints
    }

    /// Every picture, with its path in the map's folder.
    pub fn pictures(&self) -> impl Iterator<Item = (&str, &[u8])> {
        self.pictures
            .iter()
            .map(|(path, bytes)| (path.as_str(), bytes.as_slice()))
    }

    /// Which paint this is, among them from now if it was not.
    fn add(&mut self, mut paint: Paint) -> usize {
        // Two of one name are one material to Unreal, so they had better be the same.
        let first = paint.name.clone();
        let mut again = 1;
        loop {
            match self.names.get(&paint.name) {
                None => {
                    self.names.insert(paint.name.clone(), self.paints.len());
                    self.paints.push(paint);
                    return self.paints.len() - 1;
                }
                Some(&at) if self.paints[at] == paint => return at,
                Some(_) => {
                    again += 1;
                    paint.name = format!("{first}_{again}");
                    if let Some(whole) = &mut paint.whole {
                        whole.name.clone_from(&paint.name);
                    }
                }
            }
        }
    }

    /// The path in the map's folder of a picture that is put there; one that is there is
    /// not put there again.
    fn keep(&mut self, bytes: &[u8], stem: &str, extension: &str) -> String {
        let digest: [u8; 32] = Sha256::digest(bytes).into();
        let at = *self.held.entry(digest).or_insert_with(|| {
            let mut path = format!("{TEXTURE_DIRECTORY}/{stem}.{extension}");
            if self.pictures.iter().any(|(held, _)| *held == path) {
                let count = self.pictures.len();
                path = format!("{TEXTURE_DIRECTORY}/{stem}_n{count}.{extension}");
            }
            self.pictures.push((path, bytes.to_vec()));
            self.pictures.len() - 1
        });
        self.pictures[at].0.clone()
    }

    /// `under` with a look, as a paint of that name; which it is. What FBX can say of it is
    /// its colour.
    pub(crate) fn look(
        &mut self,
        name: &str,
        look: &Look,
        under: PaintEntry,
    ) -> Result<usize, ExportError> {
        // The same look of the same surface is one material, whoever has it.
        let key = format!("{look:?} {under:?}");
        if let Some(&at) = self.looks.get(&key) {
            return Ok(at);
        }
        let name = format!("M_Look_{}", tags::sanitize(name));
        let whole = look.on(under, |file| {
            if let Some(path) = self.files.get(file) {
                return Ok(path.clone());
            }
            let bytes = dressing::read(file)?;
            let stem = file.file_stem().unwrap_or_default().to_string_lossy();
            let stem = format!("look_{}", tags::sanitize(&stem));
            let path = self.keep(&bytes, &stem, &extension_of(file));
            self.files.insert(file.clone(), path.clone());
            Ok(path)
        })?;
        let at = self.add(Paint {
            name: name.clone(),
            color: whole.color,
            roughness: whole.roughness,
            pictures: Vec::new(),
            whole: Some(PaintEntry { name, ..whole }),
        });
        self.looks.insert(key, at);
        Ok(at)
    }

    /// Which paint each material of a model is. Every asset of one model has the same, and
    /// they are called after the first.
    pub(crate) fn of(&mut self, asset: &AssetId, model: &Arc<Model>) -> Vec<usize> {
        let key = Arc::as_ptr(model);
        if let Some(held) = self.used.get(&key) {
            return held.clone();
        }
        let id = tags::sanitize(asset.as_str());
        let mut paths = Vec::new();
        for (index, image) in model.images.iter().enumerate() {
            let stem = format!("{id}_{index}");
            paths.push(self.keep(&image.bytes, &stem, image.extension));
        }
        let path = |at: Option<usize>| at.and_then(|at| paths.get(at)).cloned();
        let mut used = Vec::new();
        for material in &model.materials {
            let name = format!("M_{id}_{}", tags::sanitize(&material.name));
            let picture = path(material.image);
            let stem = |path: &String| {
                let file = path.rsplit('/').next().unwrap_or_default();
                file.split('.').next().unwrap_or_default().to_owned()
            };
            let paint = Paint {
                name: name.clone(),
                color: material.color,
                roughness: material.roughness,
                pictures: (picture.iter())
                    .map(|path| (stem(path), path.clone(), "DiffuseColor"))
                    .collect(),
                whole: Some(PaintEntry {
                    name,
                    color: material.color,
                    opacity: material.opacity,
                    blend: match material.alpha {
                        Alpha::Opaque => "opaque",
                        Alpha::Mask(_) => "mask",
                        Alpha::Blend => "blend",
                    },
                    cutoff: match material.alpha {
                        Alpha::Mask(cutoff) => cutoff,
                        _ => 0.0,
                    },
                    two_sided: material.two_sided,
                    roughness: material.roughness,
                    metallic: material.metallic,
                    emission: material.emission,
                    base: picture,
                    normal: path(material.normal),
                    surface: path(material.surface),
                    light: path(material.light),
                    ..PaintEntry::default()
                }),
            };
            used.push(self.add(paint));
        }
        self.used.insert(key, used.clone());
        used
    }
}

/// An asset's mesh as it stands, seen from `origin` in a frame turned `heading`: what
/// is left for whoever places it is that frame. Its materials are `palette`'s.
pub fn local_mesh(
    entry: &SceneAsset,
    origin: Point3,
    heading: f64,
    name: String,
    palette: &mut Palette,
) -> Mesh {
    let paints = palette.of(&entry.asset.id, &entry.model);
    let mut mesh = seen_from(entry.mesh(), origin, heading);
    mesh.name = name;
    for material in &mut mesh.materials {
        *material = paints[*material];
    }
    mesh
}

/// A mesh on the map, seen from `origin` in a frame turned `heading`.
pub(crate) fn seen_from(mut mesh: Mesh, origin: Point3, heading: f64) -> Mesh {
    for point in &mut mesh.positions {
        *point = Point3::ORIGIN + (*point - origin);
    }
    mesh.placed(Point3::ORIGIN, -heading)
}

/// The mesh made where an asset meets the ground, about the asset's own position, if
/// one was.
pub fn local_join(entry: &SceneAsset, name: String, palette: &mut Palette) -> Option<Mesh> {
    let join = entry.join.as_ref()?;
    let mut mesh = join.mesh.clone();
    for point in &mut mesh.positions {
        *point = Point3::ORIGIN + (*point - entry.asset.placement.position);
    }
    mesh.name = name;
    for material in &mut mesh.materials {
        *material += palette.paints.len();
    }
    for (slot, paint) in join.paints.iter().enumerate() {
        // Two of one name are one material to Unreal.
        let again = join.paints[..slot]
            .iter()
            .any(|other| other.name == paint.name);
        let mut name = format!(
            "M_{}_{}",
            tags::sanitize(entry.asset.id.as_str()),
            paint.name
        );
        if again {
            name.push_str(&format!("_{slot}"));
        }
        palette.paints.push(Paint {
            name,
            color: paint.color,
            roughness: paint.roughness,
            pictures: Vec::new(),
            whole: None,
        });
    }
    Some(mesh)
}

/// Which of a light's lamps a material is, going by its name.
fn lamp_of(name: &str) -> Option<usize> {
    let name = name.to_ascii_lowercase();
    if !name.contains("lamp") {
        return None;
    }
    [
        ("red", materials::LAMP_RED),
        ("amber", materials::LAMP_AMBER),
        ("yellow", materials::LAMP_AMBER),
        ("green", materials::LAMP_GREEN),
    ]
    .into_iter()
    .find_map(|(word, lamp)| name.contains(word).then_some(lamp))
}

/// Gives every light and sign that an asset replaces the asset's mesh in place of its
/// own, and stands it where the asset stands: the signal in the `.xodr`, the actor and
/// the `map_logic.json` all follow, because all of them read [`Placed`]. Returns the
/// assets that are not one of these, for somebody else to place.
///
/// An asset of several signs is the first one's mesh and the others' none, each still
/// standing where the asset does.
pub fn dress<'a>(
    furniture: &mut Furniture,
    models: &'a [SceneAsset],
    others: &HashMap<AssetId, Others>,
    palette: &mut Palette,
) -> Vec<&'a SceneAsset> {
    let mut standing = Vec::new();
    for entry in models {
        let mut worn = false;
        let replaces = |placed: &Placed| {
            entry.asset.mode == AssetMode::Replace
                && entry
                    .asset
                    .elements
                    .iter()
                    .any(|element| element.as_str() == Some(placed.object.as_str()))
        };
        let all = furniture.lights.iter_mut().chain(&mut furniture.signs);
        for placed in all.filter(|placed| replaces(placed)) {
            let whole = entry.asset.component.is_none();
            placed.asset = Some(entry.asset.id.clone());
            if whole {
                let heading = entry.asset.placement.heading();
                placed.position = entry.asset.placement.position;
                placed.heading = heading;
                placed.signal.position = placed.position;
                placed.signal.heading = Some(heading);
                let name = placed.mesh.name.clone();
                placed.mesh = Mesh::new(name, placed.role, materials::STEEL);
                placed.arm_length = 0.0;
            }
            let lamps = placed.lamps.take();
            let lamps_name = lamps.as_ref().map(|lamps| lamps.name.clone());
            if let Some(part) = entry.asset.component.as_deref() {
                placed.mesh.retain(|mesh, index| mesh.parts[index] != part);
                placed.lamps = lamps.filter(|_| part != "lamps");
            }
            if worn {
                continue;
            }
            worn = true;
            let paints = palette.of(&entry.asset.id, &entry.model);
            let lamp = |material: usize| {
                let own = paints.iter().position(|&paint| paint == material)?;
                lamp_of(&entry.model.materials[own].name)
            };
            let mesh = local_mesh(
                entry,
                placed.position,
                placed.heading,
                placed.mesh.name.clone(),
                palette,
            );
            let (post, lamps) = match lamps_name {
                Some(name) => split_lamps(mesh, name, lamp),
                None => (mesh, None),
            };
            match whole {
                true => placed.mesh = post,
                false => placed.mesh.absorb(&post),
            }
            placed.besides = besides(
                &entry.asset,
                &others[&entry.asset.id],
                placed.position,
                placed.heading,
                &placed.mesh.name,
                palette,
            );
            if lamps.is_some() {
                // They are a mesh of their own, there from anywhere.
                for (level, model) in placed
                    .besides
                    .levels
                    .iter_mut()
                    .zip(&others[&entry.asset.id].levels)
                {
                    let own: Vec<bool> = (model.mesh.materials.iter())
                        .map(|&material| lamp_of(&model.materials[material].name).is_some())
                        .collect();
                    level.retain(|mesh, index| !own[mesh.slots[index]]);
                }
                placed.besides.levels.retain(|level| !level.is_empty());
            }
            if let Some(lamps) = lamps {
                match &mut placed.lamps {
                    Some(held) => held.absorb(&lamps),
                    None => placed.lamps = Some(lamps),
                }
            }
        }
        if !worn {
            standing.push(entry);
        }
    }
    standing
}

/// A light's model as its post and its lamps, which CARLA wants as two meshes with
/// the lamps in the crate's own three materials; no lamps when no material is one.
fn split_lamps(
    mesh: Mesh,
    name: String,
    lamp_of: impl Fn(usize) -> Option<usize>,
) -> (Mesh, Option<Mesh>) {
    let lamp_of_slot: Vec<Option<usize>> = mesh.materials.iter().map(|&m| lamp_of(m)).collect();
    if !mesh.slots.iter().any(|&slot| lamp_of_slot[slot].is_some()) {
        return (mesh, None);
    }
    let mut post = Mesh::new(mesh.name.clone(), mesh.role, mesh.materials[0]);
    post.materials = mesh.materials.clone();
    let mut lamps = Mesh::new(name, mesh.role, materials::LAMP_RED);
    lamps.slot_for(materials::LAMP_AMBER);
    lamps.slot_for(materials::LAMP_GREEN);
    for (triangle, &slot) in mesh.triangles.iter().zip(&mesh.slots) {
        let corners = triangle.map(|index| mesh.positions[index as usize]);
        let uvs = triangle.map(|index| mesh.uvs[index as usize]);
        match lamp_of_slot[slot] {
            Some(lamp) => {
                let slot = lamps.slot_for(lamp);
                lamps.append(&corners, &uvs, &[[0, 1, 2]], slot);
            }
            None => post.append(&corners, &uvs, &[[0, 1, 2]], slot),
        }
    }
    for part in [&mut post, &mut lamps] {
        for element in &mesh.elements {
            part.also(element);
        }
    }
    (post, Some(lamps))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One triangle, `(0,0,0) (1,0,0) (0,2,0)` in glTF's own axes, under nodes.
    fn triangle(nodes: &str) -> Vec<u8> {
        let mut data = Vec::new();
        for value in [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0, 0.0] {
            data.extend(value.to_le_bytes());
        }
        let data = base64::engine::general_purpose::STANDARD.encode(data);
        format!(
            r#"{{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],
            "nodes":{nodes},"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}}}}]}}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3",
            "min":[0,0,0],"max":[1,2,0]}}],
            "bufferViews":[{{"buffer":0,"byteLength":36}}],
            "buffers":[{{"byteLength":36,"uri":"data:application/octet-stream;base64,{data}"}}]}}"#
        )
        .into_bytes()
    }

    fn corners(bytes: &[u8]) -> Vec<Point3> {
        let mesh = read(Path::new("a.gltf"), bytes).expect("a model").mesh;
        mesh.triangles[0]
            .iter()
            .map(|&index| mesh.positions[index as usize])
            .collect()
    }

    #[test]
    fn a_gltfs_y_is_up() {
        let read = corners(&triangle(r#"[{"mesh":0}]"#));
        assert_eq!(read[1], Point3::new(1.0, 0.0, 0.0));
        assert_eq!(read[2], Point3::new(0.0, 0.0, 2.0));
    }

    #[test]
    fn a_mesh_stands_where_all_its_nodes_put_it() {
        let read = corners(&triangle(
            r#"[{"children":[1],"translation":[10,0,0]},{"mesh":0,"scale":[2,2,2],"translation":[0,1,0]}]"#,
        ));
        assert_eq!(read[0], Point3::new(10.0, 0.0, 1.0));
        assert_eq!(read[1], Point3::new(12.0, 0.0, 1.0));
        assert_eq!(read[2], Point3::new(10.0, 0.0, 5.0));
    }

    #[test]
    fn a_mirrored_mesh_still_faces_the_same_way() {
        let facing = |points: &[Point3]| (points[1] - points[0]).cross(points[2] - points[0]).y;
        let plain = corners(&triangle(r#"[{"mesh":0}]"#));
        let mirrored = corners(&triangle(r#"[{"mesh":0,"scale":[-1,1,1]}]"#));
        assert!(facing(&plain) * facing(&mirrored) > 0.0);
    }

    #[test]
    fn a_file_of_nothing_is_an_error() {
        assert!(read(Path::new("a.obj"), b"v 0 0 0\n").is_err());
        assert!(read(Path::new("a.obj"), b"v 0 0 0\nf 1 2 3\n").is_err());
        assert!(read(Path::new("a.glb"), b"glTF").is_err());
        assert!(read(Path::new("a.fbx"), b"; FBX").is_err());
    }
}
