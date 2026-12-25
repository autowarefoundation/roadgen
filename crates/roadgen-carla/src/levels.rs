//! A model as it is from farther off: fewer triangles, in a file of its own.

use std::path::Path;

use roadgen_core::asset::Level;
use serde_json::{json, Value};

use crate::assets::{extension_of, read_whole, wrong, Model};
use crate::error::ExportError;
use crate::furniture::cuboid;
use crate::mesh::Mesh;
use crate::simplify::{simplify, Aim};

/// What of the triangles of the next finer level is enough, and how far a level may be off
/// from that one for each metre the model is across.
fn share(level: Level) -> (f64, f64) {
    match level {
        Level::Middle => (0.35, 0.004),
        Level::Low => (0.25, 0.02),
        Level::Proxy => (0.1, 0.1),
    }
}

/// A box has this many, so nothing is brought further down.
const BOX: usize = 12;
/// A proxy with more than this many, since nothing in it is joined to anything else, is
/// its box instead.
const PROXY: usize = 300;

/// The model of a file at every level, each as the bytes of a `.glb`: its materials and
/// pictures as they are, and its mesh with fewer and fewer triangles.
pub fn made(path: &Path) -> Result<Vec<(Level, Vec<u8>)>, ExportError> {
    let bytes = std::fs::read(path).map_err(|error| wrong(path, error))?;
    let mut model = read_whole(path, &bytes)?;
    Level::ALL
        .into_iter()
        .map(|level| {
            model.mesh = fewer(&model, level);
            Ok((level, glb(&model, path, &bytes)?))
        })
        .collect()
}

fn fewer(model: &Model, level: Level) -> Mesh {
    let [low, high] = model.bounds;
    let size = [0, 1, 2].map(|axis| high[axis] - low[axis]);
    let across = size.iter().map(|side| side * side).sum::<f64>().sqrt();
    let (share, off) = share(level);
    let aim = Aim {
        triangles: ((model.mesh.triangle_count() as f64 * share) as usize).max(BOX),
        error: across * off,
        edges: false,
    };
    let mesh = simplify(&model.mesh, aim);
    if level != Level::Proxy || mesh.triangle_count() <= PROXY {
        return mesh;
    }
    // Its box, in the material there is most of.
    let mut areas = vec![0.0; mesh.materials.len()];
    for ([a, b, c], &slot) in mesh.faces().zip(&mesh.slots) {
        areas[slot] += (b - a).cross(c - a).norm();
    }
    let most = (0..areas.len()).max_by(|&a, &b| areas[a].total_cmp(&areas[b]));
    let mut out = Mesh::new(mesh.name.clone(), mesh.role, 0);
    out.materials = mesh.materials.clone();
    let middle = [0, 1, 2].map(|axis| (low[axis] + high[axis]) / 2.0);
    cuboid(&mut out, middle, size, most.unwrap_or(0));
    out
}

/// The model as the bytes of a `.glb`. `path` and `bytes` are the file it was read from:
/// a glTF's materials are written as they are there, with everything this crate has no
/// use for, and of its nodes one is made.
fn glb(model: &Model, path: &Path, bytes: &[u8]) -> Result<Vec<u8>, ExportError> {
    let mut binary = Vec::new();
    let mut views = Vec::new();
    let mut view = |data: &[u8]| {
        binary.resize(binary.len().next_multiple_of(4), 0);
        views.push(json!({
            "buffer": 0, "byteOffset": binary.len(), "byteLength": data.len()
        }));
        binary.extend_from_slice(data);
        views.len() - 1
    };
    let mut document = source(model, path, bytes)?;
    let pictures: Vec<Value> = model
        .images
        .iter()
        .map(|image| json!({"bufferView": view(&image.bytes), "mimeType": image.mime()}))
        .collect();
    if !pictures.is_empty() {
        document["images"] = pictures.into();
    }
    let floats = |values: &mut dyn Iterator<Item = f64>| -> Vec<u8> {
        values
            .flat_map(|value| (value as f32).to_le_bytes())
            .collect()
    };
    let (mut accessors, mut primitives) = (Vec::new(), Vec::new());
    for (slot, material) in model.mesh.materials.iter().enumerate() {
        let of: Vec<usize> = (0..model.mesh.triangles.len())
            .filter(|&index| model.mesh.slots[index] == slot)
            .collect();
        if of.is_empty() {
            continue;
        }
        let mesh = model.mesh.of_triangles(&of);
        let bounds = crate::scene::bounds_of(mesh.positions.iter().copied());
        // z up to glTF's y up, and a picture's origin to its top.
        let up = |[x, y, z]: [f64; 3]| [x, z, -y];
        let ends = [bounds[0], bounds[1]].map(up);
        let end = |pick: fn(f32, f32) -> f32| {
            [0, 1, 2].map(|axis| pick(ends[0][axis] as f32, ends[1][axis] as f32))
        };
        let normals = mesh.normals();
        let first = accessors.len();
        let positions = mesh.positions.iter().flat_map(|p| up(p.as_array()));
        let count = mesh.positions.len();
        accessors.push(json!({
            "bufferView": view(&floats(&mut positions.into_iter())),
            "componentType": 5126, "count": count, "type": "VEC3",
            "min": end(f32::min), "max": end(f32::max)
        }));
        accessors.push(json!({
            "bufferView": view(&floats(&mut normals.iter().flat_map(|n| up([n.x, n.y, n.z])))),
            "componentType": 5126, "count": count, "type": "VEC3"
        }));
        accessors.push(json!({
            "bufferView": view(&floats(&mut mesh.uvs.iter().flat_map(|[u, v]| [*u, 1.0 - v]))),
            "componentType": 5126, "count": count, "type": "VEC2"
        }));
        let corners: Vec<u8> = mesh
            .triangles
            .iter()
            .flatten()
            .flat_map(|c| c.to_le_bytes())
            .collect();
        accessors.push(json!({
            "bufferView": view(&corners),
            "componentType": 5125, "count": mesh.triangles.len() * 3, "type": "SCALAR"
        }));
        primitives.push(json!({
            "attributes": {"POSITION": first, "NORMAL": first + 1, "TEXCOORD_0": first + 2},
            "indices": first + 3,
            "material": material
        }));
    }
    binary.resize(binary.len().next_multiple_of(4), 0);
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    document["asset"] = json!({"version": "2.0", "generator": "roadgen"});
    document["scene"] = json!(0);
    document["scenes"] = json!([{"nodes": [0]}]);
    document["nodes"] = json!([{"name": name, "mesh": 0}]);
    document["meshes"] = json!([{"name": name, "primitives": primitives}]);
    document["accessors"] = accessors.into();
    document["bufferViews"] = views.into();
    document["buffers"] = json!([{"byteLength": binary.len()}]);
    let mut text = document.to_string().into_bytes();
    text.resize(text.len().next_multiple_of(4), b' ');
    let long = |length: usize| (length as u32).to_le_bytes();
    let whole = long(12 + 8 + text.len() + 8 + binary.len());
    let head: [&[u8]; 7] = [
        b"glTF",
        &2u32.to_le_bytes(),
        &whole,
        &long(text.len()),
        b"JSON",
        &text,
        &long(binary.len()),
    ];
    let mut out = head.concat();
    out.extend_from_slice(b"BIN\0");
    out.extend(binary);
    Ok(out)
}

/// The part of a glTF that says what its surfaces are, from the file or, if it was none,
/// from what was read of it.
fn source(model: &Model, path: &Path, bytes: &[u8]) -> Result<Value, ExportError> {
    let mut out = json!({});
    let mut materials = Vec::new();
    if matches!(extension_of(path).as_str(), "glb" | "gltf") {
        let text = match bytes.starts_with(b"glTF") {
            true => {
                gltf::binary::Glb::from_slice(bytes)
                    .map_err(|error| wrong(path, error))?
                    .json
            }
            false => bytes.into(),
        };
        let mut document: Value =
            serde_json::from_slice(&text).map_err(|error| wrong(path, error))?;
        for part in [
            "textures",
            "samplers",
            "extensionsUsed",
            "extensionsRequired",
        ] {
            if let Some(held) = document.get_mut(part) {
                out[part] = held.take();
            }
        }
        if let Some(Value::Array(held)) = document.get_mut("materials") {
            materials = std::mem::take(held);
        }
    } else if !model.images.is_empty() {
        let textures = (0..model.images.len()).map(|index| json!({"source": index}));
        out["textures"] = textures.collect::<Vec<_>>().into();
    }
    for material in &model.materials[materials.len()..] {
        let [r, g, b] = material.color;
        let mut surface = json!({
            "baseColorFactor": [r, g, b, 1.0],
            "metallicFactor": 0.0,
            "roughnessFactor": material.roughness
        });
        if let Some(image) = material.image {
            surface["baseColorTexture"] = json!({"index": image});
        }
        materials.push(json!({"name": material.name, "pbrMetallicRoughness": surface}));
    }
    out["materials"] = materials.into();
    Ok(out)
}

/// How many texels wide and high a picture is, if it is a PNG or a JPEG.
pub fn picture_size(bytes: &[u8]) -> Option<[u32; 2]> {
    if bytes.starts_with(b"\x89PNG") {
        let number = |at: usize| Some(u32::from_be_bytes(bytes.get(at..at + 4)?.try_into().ok()?));
        return Some([number(16)?, number(20)?]);
    }
    let mut at = bytes.starts_with(&[0xff, 0xd8]).then_some(2)?;
    loop {
        let &[mark, kind, high, low] = bytes.get(at..at + 4)? else {
            return None;
        };
        if mark != 0xff {
            return None;
        }
        // The start of a frame of any kind but those that are tables.
        if (0xc0..=0xcf).contains(&kind) && ![0xc4, 0xc8, 0xcc].contains(&kind) {
            let two = |from: usize| {
                Some(u32::from(*bytes.get(from)?) << 8 | u32::from(*bytes.get(from + 1)?))
            };
            return Some([two(at + 7)?, two(at + 5)?]);
        }
        at += match kind {
            0xff => 1,
            _ => 2 + (usize::from(high) << 8 | usize::from(low)),
        };
    }
}
