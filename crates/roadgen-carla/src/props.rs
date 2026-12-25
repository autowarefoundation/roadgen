//! What a model is to CARLA besides the mesh that is drawn: what is run into, what is
//! drawn of it from farther off, and what its surfaces are made of.
//!
//! Unreal has a simple collision, of convex solids, for what drives and falls, and a
//! complex one, the triangles, for what is measured: a LiDAR's rays meet the mesh that is
//! drawn whatever a model says it collides with. A solid is told from a mesh by its name,
//! `UCX_<mesh>_<number>`, and stands in the same file.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use roadgen_core::asset::Asset;
use roadgen_core::geometry::Point3;
use roadgen_core::id::AssetId;
use roadgen_core::semantics::SemanticClass;

use crate::assets::{self, seen_from, Model, Palette};
use crate::error::ExportError;
use crate::levels;
use crate::mesh::Mesh;
use crate::scene::{self, SceneAsset, Shelf};
use crate::PackageConfig;

/// A convex solid has no more corners than this in Unreal.
const CORNERS: usize = 255;
/// Fewer triangles than this are not worth another mesh with fewer still.
const FEW: usize = 300;

/// The models an asset has besides the one that is drawn near by.
#[derive(Debug, Clone, Default)]
pub struct Others {
    /// The convex solids it collides as, in the asset's own frame.
    pub solids: Arc<[Mesh]>,
    /// It from farther and farther off.
    pub levels: Vec<Arc<Model>>,
    /// What it was given that is not carried, by code and why.
    pub left: Vec<(&'static str, String)>,
}

/// [`Others`], as an asset's mesh is seen: about the same origin and as it is called.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Besides {
    pub solids: Vec<Mesh>,
    pub levels: Vec<Mesh>,
}

impl Besides {
    /// All of its meshes, for the file the drawn one is in.
    pub fn meshes(&self) -> impl Iterator<Item = &Mesh> {
        self.solids.iter().chain(&self.levels)
    }
}

/// Reads what the assets have besides, before anything is written.
pub fn others(
    models: &[SceneAsset],
    config: &PackageConfig,
) -> Result<HashMap<AssetId, Others>, ExportError> {
    let mut shelf = Shelf::default();
    let mut made: HashMap<(*const Model, bool), Vec<Arc<Model>>> = HashMap::new();
    let mut solid: HashMap<PathBuf, Result<Arc<[Mesh]>, String>> = HashMap::new();
    let mut out = HashMap::new();
    for entry in models {
        let asset = &entry.asset;
        let mut held = Others::default();
        // Bent to the ground, or in place of a part of something, the model stands
        // otherwise than its other files do.
        let otherwise = match (&entry.draped, &asset.component) {
            (Some(_), _) => Some("it is bent to the ground"),
            (_, Some(_)) => Some("it is a part of what is generated"),
            _ => None,
        };
        if let Some(uri) = &asset.collision {
            let path = config.assets.join(uri);
            let model = shelf.load(&path)?;
            let found = || solids(&model.mesh).map(Arc::from);
            match otherwise.map_or_else(
                || solid.entry(path).or_insert_with(found).clone(),
                |why| Err(why.into()),
            ) {
                Ok(solids) => held.solids = solids,
                Err(why) => held.left.push((
                    "collision-as-drawn",
                    format!("it collides as it is drawn and not as {uri}, since {why}"),
                )),
            }
        }
        if let (false, Some(why)) = (asset.levels.is_empty(), otherwise) {
            let said = format!("it is drawn as it is from anywhere, since {why}");
            held.left.push(("levels-left-out", said));
        } else if !asset.levels.is_empty() {
            for uri in asset.levels.values() {
                held.levels.push(shelf.load(&config.assets.join(uri))?);
            }
        } else if config.levels && otherwise.is_none() && entry.model.mesh.triangle_count() > FEW {
            let lit = asset.class == SemanticClass::TrafficLight;
            let coarser = || levels::coarser(&entry.model, lit).into_iter().map(Arc::new);
            held.levels = made
                .entry((Arc::as_ptr(&entry.model), lit))
                .or_insert_with(|| coarser().collect())
                .clone();
        }
        out.insert(asset.id.clone(), held);
    }
    Ok(out)
}

/// What an asset has besides its mesh, seen from `origin` in a frame turned `heading`, as
/// [`assets::local_mesh`] has that one, which is called `name`.
pub fn besides(
    asset: &Asset,
    others: &Others,
    origin: Point3,
    heading: f64,
    name: &str,
    palette: &mut Palette,
) -> Besides {
    let stood = |mesh: &Mesh, name: String| {
        let mut mesh = scene::placed(mesh, &asset.placement, None);
        mesh.role = assets::role_of(asset.class);
        mesh.name = name;
        seen_from(mesh, origin, heading)
    };
    let solids = others.solids.iter().enumerate();
    let solids = solids.map(|(at, mesh)| stood(mesh, format!("UCX_{name}_{at:02}")));
    let levels = others.levels.iter().enumerate().map(|(at, model)| {
        let paints = palette.of(&asset.id, model);
        let mut mesh = stood(&model.mesh, format!("{name}_Level{}", at + 1));
        mesh.owners.fill(None);
        for material in &mut mesh.materials {
            *material = paints[*material];
        }
        mesh
    });
    Besides {
        solids: solids.collect(),
        levels: levels.collect(),
    }
}

/// A model's pieces, each a convex solid, or why they are not.
fn solids(mesh: &Mesh) -> Result<Vec<Mesh>, String> {
    let mut out = Vec::new();
    for triangles in pieces(mesh) {
        let mut piece = mesh.of_triangles(&triangles);
        piece.materials.truncate(1);
        piece.slots.fill(0);
        piece.owners.fill(None);
        let mut corners: Vec<[u64; 3]> = piece.positions.iter().map(place).collect();
        corners.sort_unstable();
        corners.dedup();
        if corners.len() > CORNERS {
            let count = corners.len();
            return Err(format!(
                "a piece of that has {count} corners and a solid up to {CORNERS}"
            ));
        }
        if !convex(&piece) {
            return Err("a piece of that is no convex solid".into());
        }
        out.push(piece);
    }
    Ok(out)
}

/// Where a corner is, two that are at one place being the same.
fn place(point: &Point3) -> [u64; 3] {
    // Adding nothing makes a zero with a sign one without.
    point.as_array().map(|value| (value + 0.0).to_bits())
}

/// The triangles of a mesh that hang together by their corners.
fn pieces(mesh: &Mesh) -> Vec<Vec<usize>> {
    fn root(up: &mut [usize], mut at: usize) -> usize {
        while up[at] != at {
            up[at] = up[up[at]];
            at = up[at];
        }
        at
    }
    let mut up: Vec<usize> = (0..mesh.triangles.len()).collect();
    let mut first = HashMap::new();
    for (index, triangle) in mesh.triangles.iter().enumerate() {
        for &corner in triangle {
            let other = *first
                .entry(place(&mesh.positions[corner as usize]))
                .or_insert(index);
            let (a, b) = (root(&mut up, index), root(&mut up, other));
            // The earlier is the one they go by, which keeps the pieces in order.
            up[a.max(b)] = a.min(b);
        }
    }
    let mut out = std::collections::BTreeMap::<usize, Vec<usize>>::new();
    for index in 0..up.len() {
        out.entry(root(&mut up, index)).or_default().push(index);
    }
    out.into_values().collect()
}

/// Whether a piece is a solid with every corner behind every face, to a thousandth of how
/// large it is.
fn convex(piece: &Mesh) -> bool {
    let [low, high] = scene::bounds_of(piece.positions.iter().copied());
    let size = (0..3)
        .map(|axis| high[axis] - low[axis])
        .fold(0.0, f64::max);
    let slack = size * 1e-3;
    // A model that is mirrored has its faces the other way round.
    let (mut before, mut behind, mut deepest) = (false, false, 0.0f64);
    for [a, b, c] in piece.faces() {
        let normal = (b - a).cross(c - a);
        let length = normal.norm();
        if length < size * size * 1e-9 {
            continue;
        }
        for &point in &piece.positions {
            let off = (point - a).dot(normal) / length;
            before |= off > slack;
            behind |= off < -slack;
            deepest = deepest.max(off.abs());
        }
        if before && behind {
            return false;
        }
    }
    deepest > slack
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::furniture::cuboid;
    use crate::tags::Role;

    fn boxes(middles: &[[f64; 3]]) -> Mesh {
        let mut mesh = Mesh::new("a", Role::Structure, 0);
        for &middle in middles {
            cuboid(&mut mesh, middle, [1.0, 2.0, 3.0], 0);
        }
        mesh
    }

    #[test]
    fn a_mesh_of_boxes_is_as_many_solids() {
        let held = solids(&boxes(&[[0.0; 3], [5.0, 0.0, 0.0]])).expect("boxes are convex");
        assert_eq!(held.len(), 2);
        assert!(held.iter().all(|piece| piece.triangle_count() == 12));
    }

    #[test]
    fn what_is_hollow_or_flat_or_too_fine_is_no_solid() {
        let mut corner = Mesh::new("a", Role::Structure, 0);
        cuboid(&mut corner, [0.0; 3], [1.0; 3], 0);
        cuboid(&mut corner, [1.0, 1.0, 0.0], [1.0; 3], 0);
        assert!(solids(&corner).unwrap_err().contains("convex"));
        let flat = boxes(&[[0.0; 3]]).of_triangles(&[0, 1]);
        assert!(solids(&flat).is_err());
        let mut fan = Mesh::new("a", Role::Structure, 0);
        let ring: Vec<Point3> = (0..300)
            .map(|k| f64::from(k) / 300.0 * std::f64::consts::TAU)
            .map(|turn| Point3::new(turn.cos(), turn.sin(), 0.0))
            .collect();
        let triangles: Vec<[u32; 3]> = (1..299).map(|k| [0, k, k + 1]).collect();
        fan.append(&ring, &vec![[0.0; 2]; 300], &triangles, 0);
        assert!(solids(&fan).unwrap_err().contains("300 corners"));
    }
}
