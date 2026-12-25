//! Everything the map puts in a 3D scene, in one list and one frame.
//!
//! [`crate::write`] spreads a map over several files, because that is how CARLA takes
//! one: the surface in the map's FBX, the lights and signs as props drawn round their
//! own feet, the town in either place. A renderer or an evaluation wants none of that
//! — it wants the same triangles, standing where they stand. [`scene`] is those: the
//! very meshes the package is built of, in the IR's metres, right-handed, `x` east,
//! `y` north and `z` up, each with what it is and which elements of the IR it draws.
//!
//! Nothing here generates geometry. A road drawn a second time for a renderer would be
//! a second opinion about where the road is.

//!
//! # The scene in two steps
//!
//! What the map generates depends on the map, and what is made of the assets on the
//! assets and on the ground they stand on. An asset is moved a hundred times while it
//! is being fitted and the roads not once, so the two are apart: a [`Surface`] is
//! generated once and kept, and [`Surface::stand`] and [`Surface::drawn`] put whatever
//! assets there are now on it.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};

use sha2::{Digest, Sha256};

use roadgen_core::asset::{Asset, JoinTarget, Placement, Rests};
use roadgen_core::geometry::plan::{around, grown, holds, overlap};
use roadgen_core::geometry::Point3;
use roadgen_core::id::{AssetId, ObjectId};
use roadgen_core::semantics::{MapObjectKind, SemanticClass};
use roadgen_core::{Map, ValidatedMap};

use crate::assets::{self, Model};
use crate::blocks::{square_of, Key, Keyed, Wanted};
use crate::error::ExportError;
use crate::integration::{self, Around, Contact, Ground, Hole, Join, Joined, Squares};
use crate::mesh::Mesh;
use crate::parts::{parts_written, written, Written};
use crate::surfaces::Drawn;
use crate::tags::Role;
use crate::terrain::Patchwork;
use crate::{furniture, surfaces, Kept, PackageConfig};

/// One mesh of the scene, in the IR's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneMesh {
    /// What the mesh is called from one state of the map to the next: made of what it
    /// is and which element it draws, not of its place in a list, so that a road added
    /// somewhere else renames nothing.
    pub id: String,
    pub mesh: Mesh,
    pub class: SemanticClass,
    /// The square of the plan it is the part of, when the scene was cut into them.
    pub tile: Option<[i32; 2]>,
    /// SHA-256 of everything a renderer draws of it.
    pub digest: [u8; 32],
    /// The corners of the box round it.
    pub bounds: [[f64; 3]; 2],
    pub(crate) squares: Squares,
}

impl SceneMesh {
    pub fn new(mesh: Mesh, class: SemanticClass, id: String) -> SceneMesh {
        SceneMesh {
            id,
            class,
            tile: None,
            digest: digest_of(&mesh),
            bounds: bounds_of(mesh.positions.iter().copied()),
            squares: Squares::default(),
            mesh,
        }
    }
}

/// SHA-256 of all that is drawn of a mesh.
pub fn digest_of(mesh: &Mesh) -> [u8; 32] {
    let mut data = Vec::with_capacity(mesh.positions.len() * 40 + mesh.triangles.len() * 20);
    for number in [
        mesh.positions.len(),
        mesh.triangles.len(),
        mesh.materials.len(),
        mesh.elements.len(),
    ] {
        data.extend((number as u64).to_le_bytes());
    }
    for (point, uv) in mesh.positions.iter().zip(&mesh.uvs) {
        for value in point.as_array().iter().chain(uv) {
            data.extend(value.to_le_bytes());
        }
    }
    for normal in &mesh.shading {
        for value in [normal.x, normal.y, normal.z] {
            data.extend(value.to_le_bytes());
        }
    }
    for (index, triangle) in mesh.triangles.iter().enumerate() {
        for corner in triangle {
            data.extend(corner.to_le_bytes());
        }
        data.extend((mesh.slots[index] as u32).to_le_bytes());
        data.extend(
            mesh.owners[index]
                .map_or(u32::MAX, |at| at as u32)
                .to_le_bytes(),
        );
    }
    for material in &mesh.materials {
        data.extend((*material as u32).to_le_bytes());
    }
    for element in &mesh.elements {
        data.extend(element.as_bytes());
        data.push(0);
    }
    Sha256::digest(&data).into()
}

/// The corners of a box.
fn corners_of(bounds: [[f64; 3]; 2]) -> [Point3; 8] {
    std::array::from_fn(|corner| {
        let at = |axis: usize| bounds[corner >> axis & 1][axis];
        Point3::new(at(0), at(1), at(2))
    })
}

/// The box in plan of a box: west, south, east and north.
fn plan_of([low, high]: [[f64; 3]; 2]) -> [f64; 4] {
    [low[0], low[1], high[0], high[1]]
}

pub(crate) fn bounds_of(points: impl IntoIterator<Item = Point3>) -> [[f64; 3]; 2] {
    let mut out = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    for point in points {
        for (axis, value) in point.as_array().into_iter().enumerate() {
            out[0][axis] = out[0][axis].min(value);
            out[1][axis] = out[1][axis].max(value);
        }
    }
    out
}

/// One asset of the scene: the model somebody put on the map, standing where it was
/// put, or where its attachment moved it.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneAsset {
    /// The asset, its placement the one it stands at once joined to the ground.
    pub asset: Asset,
    /// The model as its file has it.
    pub model: Arc<Model>,
    /// The model bent to the ground, in the IR's frame, when it was.
    pub draped: Option<Mesh>,
    pub join: Option<Join>,
    pub contact: Contact,
}

/// A model's own mesh on the map: the one it was made into for what is there, or it moved.
pub(crate) fn placed(model: &Mesh, placement: &Placement, draped: Option<&Mesh>) -> Mesh {
    draped.cloned().unwrap_or_else(|| {
        let mut mesh = model.clone();
        for point in &mut mesh.positions {
            *point = placement.apply(*point);
        }
        mesh
    })
}

impl SceneAsset {
    /// The model's triangles in the IR's frame, their materials indices into
    /// `model.materials`.
    pub fn mesh(&self) -> Mesh {
        let placement = &self.asset.placement;
        let mut mesh = placed(&self.model.mesh, placement, self.draped.as_ref());
        assets::claim(&mut mesh, &self.asset, &self.model);
        mesh
    }

    /// The corners of a box round the model where it stands: of the box round it turned
    /// with it, which holds it and may be larger than need be.
    pub fn bounds(&self) -> [[f64; 3]; 2] {
        if let Some(draped) = &self.draped {
            return bounds_of(draped.positions.iter().copied());
        }
        let corners = corners_of(self.model.bounds);
        bounds_of(corners.map(|corner| self.asset.placement.apply(corner)))
    }
}

/// Models already read, by the file and what it was the last time it was looked at.
/// However many assets are of one file, it is read and held once.
#[derive(Debug, Default, Clone)]
pub struct Shelf {
    held: HashMap<PathBuf, (Written, Vec<Written>, Arc<Model>)>,
}

impl Shelf {
    /// The model in a file: read again only when that, or a file it names, has been
    /// written since.
    pub(crate) fn load(&mut self, path: &Path) -> Result<Arc<Model>, ExportError> {
        // As the file is before it is read: one written meanwhile is read again.
        let own = written(path);
        if let Some((was, parts, model)) = self.held.get(path) {
            if own.is_some() && *was == own && *parts == parts_written(&model.files.parts) {
                return Ok(model.clone());
            }
        }
        let model = Arc::new(assets::load(path)?);
        let parts = parts_written(&model.files.parts);
        self.held
            .insert(path.to_owned(), (own, parts, model.clone()));
        Ok(model)
    }
}

/// What the map generates, before any asset takes the place of any of it.
#[derive(Debug, Default)]
pub struct Surface {
    pub meshes: Vec<Arc<SceneMesh>>,
    /// The boxes it has all the meshes of, when it was not all generated.
    within: Option<Vec<[f64; 4]>>,
    ground: OnceLock<Ground>,
}

impl Surface {
    /// Generates it: the roads and the land first, then the town, then the lights and
    /// signs where they stand, each in the order the package has them. With `tile`,
    /// cut into squares of the plan that many metres across: a triangle goes, whole,
    /// to the square its middle is in, so nothing is drawn twice, no edge is added and
    /// a line's dashes and a road's texture run on from one square into the next.
    pub fn build(map: &ValidatedMap, config: &PackageConfig, tile: Option<f64>) -> Surface {
        Surface::build_with(map, config, tile, &Kept::default())
    }

    /// What of [`Surface::build_with`] touches a region of the plan, `[west, south, east,
    /// north]`, and what the assets that have to do with that stand on. The land is
    /// generated there and nowhere else where it can be ([`Patchwork`]), and nothing is cut
    /// into squares that are elsewhere.
    ///
    /// `reaches` are what [`reaches`] says of the assets.
    pub fn build_near(
        map: &ValidatedMap,
        config: &PackageConfig,
        tile: f64,
        region: [f64; 4],
        reaches: &[Reach],
        kept: &Kept,
    ) -> Surface {
        // What touches the region may reach a square past it.
        let near = grown(region, tile);
        let assets = reaches.iter().map(|&(_, reach)| reach);
        let assets = assets.filter(|&reach| overlap(reach, near) && !holds(region, reach));
        let mut boxes: Vec<[f64; 4]> = std::iter::once(region).chain(assets).collect();
        loop {
            let wanted = Wanted { boxes, tile };
            let surface = Surface::generate(map, config, Some(tile), Some(&wanted), kept);
            let lacking = surface.lacking(region, reaches);
            if lacking.is_empty() {
                return surface;
            }
            boxes = wanted.boxes;
            boxes.extend(lacking);
        }
    }

    /// Whether it is all there is.
    pub fn is_whole(&self) -> bool {
        self.within.is_none()
    }

    /// What would have to be generated too for it to have all that touches a region, and
    /// that as it is drawn: what is there itself, and what the assets stand on that touch it
    /// or that may have to do with one of its meshes, which is cut where they are joined.
    pub fn lacking(&self, region: [f64; 4], reaches: &[Reach]) -> Vec<[f64; 4]> {
        let drawn = self.meshes.iter().map(|entry| plan_of(entry.bounds));
        let drawn: Vec<[f64; 4]> = drawn.filter(|&bounds| overlap(bounds, region)).collect();
        let assets = reaches.iter().map(|&(_, reach)| reach).filter(|&reach| {
            overlap(reach, region) || drawn.iter().any(|&bounds| overlap(reach, bounds))
        });
        let needed = std::iter::once(region).chain(assets);
        needed.filter(|&of| !self.has(of)).collect()
    }

    /// Whether all there is in a box was generated.
    fn has(&self, of: [f64; 4]) -> bool {
        let within = self.within.as_ref();
        within.is_none_or(|within| within.iter().any(|&held| holds(held, of)))
    }

    /// [`Surface::build`], with what came of building one before.
    pub fn build_with(
        map: &ValidatedMap,
        config: &PackageConfig,
        tile: Option<f64>,
        kept: &Kept,
    ) -> Surface {
        Surface::generate(map, config, tile, None, kept)
    }

    fn generate(
        map: &ValidatedMap,
        config: &PackageConfig,
        tile: Option<f64>,
        wanted: Option<&Wanted>,
        kept: &Kept,
    ) -> Surface {
        let mut bare = map.as_map().clone();
        bare.assets.clear();
        let map = &bare;
        let mut paving =
            std::mem::take(&mut *kept.paving.lock().expect("no thread panicked with it"));
        let (mut out, land) = kept.time("surfaces", || {
            let config = (&config.map, &config.surfaces);
            surfaces::build_with(map, config.0, config.1, wanted, &mut paving, kept)
        });
        let mut meshes = Vec::new();
        if config.buildings != crate::BuildingPlacement::Omitted {
            let mut ordinals = surfaces::Ordinals::default();
            meshes.extend(surfaces::buildings(map, &config.map, &mut ordinals));
        }
        if let Some(settings) = &config.furniture {
            let furniture = furniture::build(map, &config.map, &config.surfaces, settings);
            for placed in furniture.iter() {
                for mesh in std::iter::once(&placed.mesh).chain(placed.lamps.as_ref()) {
                    meshes.push(mesh.placed(placed.position, placed.heading));
                }
            }
        }
        out.extend(meshes.into_iter().map(Drawn::new));
        let meshes = kept.time("scene", || entries(map, out, land, tile, wanted, kept));
        paving.on(bare);
        *kept.paving.lock().expect("no thread panicked with it") = paving;
        Surface {
            meshes,
            within: wanted.map(|wanted| wanted.boxes.clone()),
            ground: OnceLock::new(),
        }
    }

    pub fn ground(&self) -> &Ground {
        self.ground.get_or_init(|| Ground::new(&self.meshes))
    }

    /// Reads every asset on the map and joins it to the ground and to the others, each
    /// after those it rests on. An asset whose file
    /// cannot be read is an error and not a gap: it may be all that draws its
    /// elements. One of the `reaches` that this has not all of the ground of is left out. `measure` finds how far the ones with no attachment are from the
    /// ground too, which needs it to be looked up.
    pub fn stand(
        &self,
        map: &ValidatedMap,
        config: &PackageConfig,
        shelf: &mut Shelf,
        measure: bool,
        reaches: &[Reach],
    ) -> Result<Vec<SceneAsset>, ExportError> {
        let out_of_it = reaches.iter().filter(|(_, reach)| !self.has(*reach));
        let out_of_it: HashSet<&AssetId> = out_of_it.map(|(id, _)| id).collect();
        // Once for each file, whatever number of assets are of it.
        let mut looked: HashMap<PathBuf, Arc<Model>> = HashMap::new();
        let rests = Rests::new(map);
        let mut around = Around::new(&rests, self.ground());
        let rested: HashSet<AssetId> = map.assets.iter().flat_map(|a| rests.on(a)).collect();
        let mut out = HashMap::with_capacity(map.assets.len());
        for asset in standing_order(map, &rests) {
            let path = assets::path_of(asset, &config.assets);
            let model = match looked.get(&path) {
                Some(model) => model.clone(),
                None => shelf.load(&path)?,
            };
            assets::check(asset, &model, &path)?;
            looked.insert(path, model.clone());
            if out_of_it.contains(&asset.id) {
                continue;
            }
            let joined = match !asset.attachments.is_empty() || measure {
                true => integration::join(asset, &model.mesh, &model.materials, &around),
                false => Joined::untouched(asset.placement),
            };
            let mut asset = asset.clone();
            asset.placement = joined.placement;
            let entry = SceneAsset {
                asset,
                model,
                draped: joined.draped,
                join: joined.join,
                contact: joined.contact,
            };
            if rested.contains(&entry.asset.id) {
                around.stands(&entry);
            }
            out.insert(entry.asset.id.clone(), entry);
        }
        Ok(map
            .assets
            .iter()
            .filter_map(|asset| out.remove(&asset.id))
            .collect())
    }

    /// The generated meshes that are drawn with those assets standing: without the
    /// elements and the parts they replace, and with the ground cut away where a join
    /// covers it. A mesh nothing was taken from is the very one that was generated.
    pub fn drawn(&self, map: &ValidatedMap, standing: &[SceneAsset]) -> Vec<Arc<SceneMesh>> {
        let replaced = map.replaced();
        let parts = map.replaced_parts();
        let hybrid: HashSet<&str> = parts.iter().map(|&(of, _)| of).collect();
        let holes = holes(standing);
        if replaced.is_empty() && parts.is_empty() && holes.is_empty() {
            return self.meshes.clone();
        }
        self.meshes
            .iter()
            .filter_map(|entry| {
                let touched =
                    |id: &String| replaced.contains(id.as_str()) || hybrid.contains(id.as_str());
                let named = entry.mesh.elements.iter().any(touched);
                let under: Vec<&&Hole> = holes.iter().filter(|hole| hole.over(entry)).collect();
                if !named && under.is_empty() {
                    return Some(entry.clone());
                }
                let mut mesh = entry.mesh.clone();
                if named {
                    without(&mut mesh, &replaced, &parts);
                }
                for hole in under {
                    integration::cut(&mut mesh, &hole.outline, hole.near);
                }
                if mesh.is_empty() {
                    return None;
                }
                if mesh.triangles.len() == entry.mesh.triangles.len() && mesh == entry.mesh {
                    return Some(entry.clone());
                }
                let mut cut = SceneMesh::new(mesh, entry.class, entry.id.clone());
                cut.tile = entry.tile;
                Some(Arc::new(cut))
            })
            .collect()
    }
}

/// Takes the replaced elements' triangles out of a mesh: those that say they are
/// theirs, or all of them when the element is what the whole mesh is of — a building,
/// whose triangles say which part of it they are.
fn without(mesh: &mut Mesh, replaced: &HashSet<&str>, parts: &HashSet<(&str, &str)>) {
    let gone: Vec<bool> = mesh
        .elements
        .iter()
        .map(|element| replaced.contains(element.as_str()))
        .collect();
    if gone.first() == Some(&true) {
        *mesh = mesh.of_triangles(&[]);
        return;
    }
    mesh.retain(|mesh, index| {
        mesh.owners[index].is_none_or(|owner| {
            !gone[owner] && !parts.contains(&(mesh.elements[owner].as_str(), mesh.parts[index]))
        })
    });
}

/// The assets with each after the ones it is joined to, and otherwise as the map has them.
fn standing_order<'a>(map: &'a ValidatedMap, rests: &Rests) -> Vec<&'a Asset> {
    let mut out: Vec<&Asset> = Vec::with_capacity(map.assets.len());
    let mut met: HashSet<&AssetId> = HashSet::new();
    for asset in map.assets.iter() {
        // Each with whether those it rests on have been seen to.
        let mut open = vec![(asset, false)];
        while let Some((asset, ready)) = open.pop() {
            if ready {
                out.push(asset);
            } else if met.insert(&asset.id) {
                open.push((asset, true));
                let on = rests.on(asset);
                let on = on.iter().filter_map(|id| map.assets.get(id));
                open.extend(on.map(|other| (other, false)));
            }
        }
    }
    out
}

impl Hole {
    fn over(&self, entry: &SceneMesh) -> bool {
        let [west, south, east, north] = self.bounds;
        let [low, high] = entry.bounds;
        integration::cuts(&self.target, entry.class)
            && (west < high[0] && east > low[0])
            && (south < high[1] && north > low[1])
    }
}

fn holes(standing: &[SceneAsset]) -> Vec<&Hole> {
    let joins = standing.iter().filter_map(|entry| entry.join.as_ref());
    joins.flat_map(|join| &join.holes).collect()
}

/// Cuts the holes the assets' joins ask for in meshes that are not the scene's own:
/// the ones a package is about to be written of.
pub(crate) fn cut_all(map: &ValidatedMap, meshes: &mut [Mesh], standing: &[SceneAsset]) {
    let holes = holes(standing);
    for mesh in meshes {
        let class = class_of(map, mesh);
        for hole in &holes {
            if integration::cuts(&hole.target, class) {
                integration::cut(mesh, &hole.outline, hole.near);
            }
        }
    }
}

/// An asset, and the box in plan it needs the ground in.
pub type Reach = (AssetId, [f64; 4]);

/// Where in the plan the ground has to be for the assets that are joined to something to
/// stand as they should: a box for each of them. `None` when that is no matter of places,
/// because one is joined to an element by its ID, or its file cannot be read.
pub fn reaches(
    map: &ValidatedMap,
    config: &PackageConfig,
    shelf: &mut Shelf,
) -> Option<Vec<Reach>> {
    // Once for each file, as they are looked at to be stood.
    let mut looked: HashMap<PathBuf, Arc<Model>> = HashMap::new();
    let rests = Rests::new(map);
    let mut out: HashMap<&AssetId, [f64; 4]> = HashMap::new();
    let mut joined = Vec::new();
    for asset in standing_order(map, &rests) {
        let path = assets::path_of(asset, &config.assets);
        let model = match looked.get(&path) {
            Some(model) => model.clone(),
            None => shelf.load(&path).ok()?,
        };
        let corners = corners_of(model.bounds).into_iter();
        looked.insert(path, model);
        let anchors = asset.attachments.iter().filter_map(|held| held.anchor);
        let points: Vec<Point3> = corners.chain(anchors).collect();
        let stood = points.iter().map(|&at| asset.placement.apply(at));
        let mut reach = plan_of(bounds_of(stood));
        // An outline is in the plane across the way it is joined, at the anchor, which may be
        // any way on the map.
        let outlines = asset.attachments.iter().flat_map(|held| &held.outline);
        if let Some(out) = outlines.map(|[x, y]| x.hypot(*y)).reduce(f64::max) {
            let far = points.iter().map(|at| at.to_vector().norm());
            let scale = asset.placement.scale.map(f64::abs);
            let out = (out + far.fold(0.0, f64::max)) * scale.into_iter().fold(0.0, f64::max);
            let Point3 { x, y, .. } = asset.placement.position;
            reach = around(reach, grown([x, y, x, y], out));
        }
        let across = (reach[2] - reach[0]).hypot(reach[3] - reach[1]);
        let mut most: f64 = 0.0;
        for held in &asset.attachments {
            most = most.max(held.width * 2.0 + held.tolerance);
            if held.toward.is_some() {
                // Moved that far, and something looked for as far again.
                most = most.max(integration::REACH * 2.0);
            }
            match rests.meant(&held.target) {
                // It may be moved to where that is.
                Some((on, _)) => {
                    if let Some(&on) = out.get(&on) {
                        reach = around(reach, grown(on, across));
                    }
                }
                None if matches!(held.target, JoinTarget::Id(_)) => return None,
                None => {}
            }
        }
        let reach = grown(reach, most + 1.0);
        out.insert(&asset.id, reach);
        if !asset.is_joined_to_nothing() {
            joined.push((asset.id.clone(), reach));
        }
    }
    Some(joined)
}

/// Every asset on the map, read, stood where it is placed and joined to the ground.
pub fn models(map: &ValidatedMap, config: &PackageConfig) -> Result<Vec<SceneAsset>, ExportError> {
    let joined = map.assets.iter().any(|asset| !asset.attachments.is_empty());
    let surface = match joined {
        true => Surface::build(map, config, None),
        false => Surface::default(),
    };
    surface.stand(map, config, &mut Shelf::default(), false, &[])
}

/// The parts of a mesh in each square of the plan, by the square; with `near`, in those of
/// them that have something there.
///
/// The land is one triangulation of the whole map, and whatever changes anywhere
/// numbers its triangles afresh, so its parts (`settle`) are put in an order of their
/// own: a square whose triangles are the same is then the same mesh.
fn tiles(mesh: &Mesh, size: f64, near: Option<&Wanted>, settle: bool) -> Vec<([i32; 2], Mesh)> {
    let whole = || plan_of(bounds_of(mesh.positions.iter().copied()));
    if near.is_some_and(|near| !near.touched(whole())) {
        return Vec::new();
    }
    let mut squares: BTreeMap<[i32; 2], Vec<usize>> = BTreeMap::new();
    for (index, corners) in mesh.faces().enumerate() {
        let at = square_of(corners, size);
        squares.entry(at).or_default().push(index);
    }
    let wanted: Vec<[i32; 2]> = squares
        .iter()
        .filter(|(_, triangles)| {
            let corners = triangles.iter().flat_map(|&index| mesh.corners(index));
            near.is_none_or(|near| near.touched(plan_of(bounds_of(corners))))
        })
        .map(|(&at, _)| at)
        .collect();
    if wanted.is_empty() {
        return Vec::new();
    }
    if !settle && squares.len() == 1 {
        return wanted.into_iter().map(|at| (at, mesh.clone())).collect();
    }
    let mut mesh = mesh.clone();
    if !settle {
        mesh.shading = mesh.normals();
    } else {
        if near.is_some() {
            // Of the others, what shares a point with one that is wanted has a say in how it
            // is lit there.
            let mut theirs = vec![false; mesh.positions.len()];
            for &index in wanted.iter().flat_map(|at| &squares[at]) {
                for corner in mesh.triangles[index] {
                    theirs[corner as usize] = true;
                }
            }
            for triangles in squares.values_mut() {
                triangles.retain(|&index| {
                    let mut corners = mesh.triangles[index].iter();
                    corners.any(|&corner| theirs[corner as usize])
                });
            }
        }
        // Each triangle from its least corner on, and they in the order of their corners.
        let place = |corner: u32| mesh.positions[corner as usize].as_array().map(f64::to_bits);
        for triangle in &mut mesh.triangles {
            let first = (0..3).min_by_key(|&k| place(triangle[k])).unwrap_or(0);
            triangle.rotate_left(first);
        }
        for triangles in squares.values_mut() {
            triangles.sort_by_cached_key(|&index| mesh.triangles[index].map(place));
        }
        // In that order too, since what a sum comes to depends on it in its last digits.
        mesh.shading = mesh.normals_of(squares.values().flatten().copied());
    }
    wanted
        .into_iter()
        .map(|at| (at, mesh.of_triangles(&squares[&at])))
        .collect()
}

/// Those meshes as entries of the scene, each by what it is and draws, and cut into tiles.
fn entries(
    map: &Map,
    meshes: Vec<Arc<Drawn>>,
    land: Option<(usize, Patchwork)>,
    tile: Option<f64>,
    near: Option<&Wanted>,
    kept: &Kept,
) -> Vec<Arc<SceneMesh>> {
    let mut taken: HashMap<String, usize> = HashMap::new();
    let named: Vec<(Arc<Drawn>, SemanticClass, String)> = meshes
        .into_iter()
        .map(|drawn| {
            let class = class_of(map, &drawn.mesh);
            let base = match drawn.mesh.elements.first() {
                Some(element) => format!("{}/{element}", class.as_str()),
                None => class.as_str().to_owned(),
            };
            let count = taken.entry(base.clone()).or_default();
            *count += 1;
            let id = match count {
                1 => base,
                _ => format!("{base}#{count}"),
            };
            (drawn, class, id)
        })
        .collect();
    let in_blocks = |index: usize| {
        let land = land.as_ref().filter(|&&(at, _)| at == index);
        land.map(|(_, land)| land)
    };
    let every: Vec<usize> = (0..named.len()).collect();
    let wanted: Vec<(String, Key)> = crate::blocks::each(&every, |&index| {
        let (drawn, class, id) = &named[index];
        let mesh = &drawn.mesh;
        let mut key = Keyed::new();
        key.value(tile.unwrap_or(0.0)).text(class.as_str());
        key.text(&mesh.name).key(drawn.key());
        if let Some(near) = near {
            key.text("near");
            near.read(plan_of(bounds_of(mesh.positions.iter().copied())), &mut key);
        }
        if let Some(land) = in_blocks(index) {
            land.read(&mut key);
        }
        (id.clone(), key.done())
    });
    let made = kept.meshes.renew(&wanted, |index| {
        let (drawn, class, id) = &named[index];
        let mesh = &drawn.mesh;
        let Some(size) = tile else {
            let mut mesh = mesh.clone();
            if let Some(land) = in_blocks(index) {
                land.fill(&mut mesh);
            }
            return vec![Arc::new(SceneMesh::new(mesh, *class, id.clone()))];
        };
        let parts = tiles(mesh, size, near, *class == SemanticClass::Terrain).into_iter();
        parts
            .map(|(at, part)| {
                let id = format!("{id}@{}_{}", at[0], at[1]);
                let mut entry = SceneMesh::new(part, *class, id);
                entry.tile = Some(at);
                Arc::new(entry)
            })
            .collect()
    });
    let mut out = Vec::new();
    for (index, ((drawn, _, id), made)) in named.iter().zip(made).enumerate() {
        match (in_blocks(index), tile) {
            (Some(land), Some(size)) => {
                out.extend(land.tiles(&drawn.mesh, id, size, &kept.squares));
            }
            _ => out.extend(made.iter().cloned()),
        }
    }
    out
}

/// Every generated mesh of the map's scene as it is drawn: without what an asset
/// replaces, which [`models`] has instead.
///
/// The town is here wherever `config` would have the package put it, unless it is
/// omitted, and the furniture unless there is none.
pub fn scene(map: &ValidatedMap, config: &PackageConfig) -> Vec<Arc<SceneMesh>> {
    Surface::build(map, config, None).drawn(map, &[])
}

/// What a mesh is. Its role, but for a wall or a rail, which CARLA has no role for
/// and the IR names.
pub(crate) fn class_of(map: &Map, mesh: &Mesh) -> SemanticClass {
    match mesh.role {
        Role::Road => SemanticClass::Road,
        Role::Marking => SemanticClass::RoadMarking,
        Role::Sidewalk => SemanticClass::Sidewalk,
        Role::Curb => SemanticClass::Curb,
        Role::Gutter => SemanticClass::Gutter,
        Role::Terrain => SemanticClass::Terrain,
        Role::Water => SemanticClass::Water,
        Role::Building => SemanticClass::Building,
        Role::TrafficLight => SemanticClass::TrafficLight,
        Role::TrafficSign => SemanticClass::TrafficSign,
        Role::Structure => {
            let barrier = mesh.elements.first().and_then(|id| {
                match &map.objects.get(&ObjectId::from_raw(id))?.kind {
                    MapObjectKind::Barrier { kind, .. } => Some(kind.as_str()),
                    _ => None,
                }
            });
            barrier.map_or(SemanticClass::Structure, SemanticClass::of_barrier)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::label_of;
    use roadgen_core::prelude::*;
    use roadgen_core::LaneRef;

    fn map() -> ValidatedMap {
        let lane = |direction| LaneSpec::new(PositiveWidth::new(3.5).unwrap(), direction);
        let mut builder = MapBuilder::default();
        let road = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 5.0),
                    Point3::new(80.0, 0.0, 5.0),
                    vec![lane(Direction::Forward), lane(Direction::Backward)],
                )
                .unwrap()
                .with_name("a"),
            )
            .unwrap();
        builder.add_crosswalk(&road, 0.5, 4.0).unwrap();
        builder
            .add_stop_line(&LaneRef::new(road.clone(), 0), LaneEnd::End)
            .unwrap();
        builder
            .add_traffic_sign(&LaneRef::new(road.clone(), 0), LaneEnd::End, "stop", 2.5)
            .unwrap();
        builder.finish().unwrap().validate().unwrap()
    }

    #[test]
    fn every_triangle_of_a_road_says_which_element_it_is() {
        let map = map();
        for entry in scene(&map, &PackageConfig::new("t")) {
            let mesh = &entry.mesh;
            assert_eq!(mesh.owners.len(), mesh.triangles.len(), "{}", mesh.name);
            if entry.class == SemanticClass::Terrain {
                // No element states the land round these roads.
                assert!(mesh.elements.is_empty());
                continue;
            }
            assert!(mesh.owners.iter().all(Option::is_some), "{}", mesh.name);
            for element in &mesh.elements {
                let known = map.lanes.iter().any(|lane| lane.id.as_str() == element)
                    || map.roads.iter().any(|road| road.id.as_str() == element)
                    || map.objects.iter().any(|o| o.id.as_str() == element);
                assert!(known, "{} names {element}", mesh.name);
            }
        }
    }

    #[test]
    fn each_painted_line_is_the_lanes_whose_boundary_it_is() {
        let map = map();
        let meshes = scene(&map, &PackageConfig::new("t"));
        let lines = meshes
            .iter()
            .find(|entry| entry.class == SemanticClass::RoadMarking)
            .unwrap();
        // Both lanes own some of the one mesh, and the road is named beside them.
        for lane in map.lanes.iter() {
            let index = lines
                .mesh
                .elements
                .iter()
                .position(|e| e == lane.id.as_str());
            assert!(
                lines.mesh.owners.contains(&index),
                "{} owns nothing",
                lane.id
            );
        }
        assert!(lines.mesh.elements.contains(&"road/a".to_owned()));
    }

    #[test]
    fn a_sign_stands_where_the_package_places_it() {
        let map = map();
        let config = PackageConfig::new("t");
        let placed =
            furniture::build(&map, "t", &config.surfaces, &config.furniture.unwrap()).signs;
        let meshes = scene(&map, &config);
        let sign = meshes
            .iter()
            .find(|entry| entry.class == SemanticClass::TrafficSign)
            .unwrap();
        let foot = placed[0].position;
        let near = sign
            .mesh
            .positions
            .iter()
            .map(|p| p.distance_to(foot))
            .fold(f64::INFINITY, f64::min);
        assert!(near < 0.1, "the post is {near} m from its foot");
    }

    #[test]
    fn a_class_is_numbered_as_carla_numbers_it() {
        // Wherever CARLA's import can reach the class at all, the two agree.
        for entry in scene(&map(), &PackageConfig::new("t")) {
            if matches!(entry.class, SemanticClass::TrafficSign) {
                continue;
            }
            assert_eq!(entry.class.id(), label_of(&entry.mesh.name).stencil());
        }
    }
}
