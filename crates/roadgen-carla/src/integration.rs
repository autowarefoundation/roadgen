//! Where a model from outside meets the ground this crate generated.
//!
//! Somebody modelled a sign from a photograph that did not show its foot, or stood a
//! house on a slope. [`Attachment`] says what is to be done about it, and this does
//! it: moves the model to the ground, carries its foot down, stands it on a block,
//! brings the ground up to it, or bends it to the ground.
//!
//! What it makes is a mesh of its own, a [`Join`], beside the model's and the
//! ground's and part of neither, so that either may change and only the join is made
//! again. Nothing is united with anything: the only triangles of the ground that
//! change are the ones under an outline that is to be cut out of it
//! ([`cut`]), and every one of them keeps its material and its element.
//!
//! The road and the land already meet, vertex to vertex: the land is triangulated
//! round the roads' edges. This is about what the generator knows nothing of.
//!
//! An asset may be joined at several places, each to something else: a gantry's two legs
//! to the ground on either side, a sign to the gantry. What it is joined to is worked out
//! first, so an asset stands after those it rests on ([`Around`]).

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use roadgen_buildings::plane::convex_hull;
use roadgen_core::asset::{Asset, Attachment, JoinMode, JoinTarget, Placement, Rests};
use roadgen_core::geometry::plan::bounds;
use roadgen_core::geometry::{Grid, Point3, Vector3};
use roadgen_core::id::AssetId;
use roadgen_core::semantics::SemanticClass;

use crate::assets::ModelMaterial;
use crate::mesh::{between, Corner, Mesh};
use crate::scene::{bounds_of, placed, SceneAsset, SceneMesh};
use crate::seam;
use crate::tags::Role;

/// The side of the squares triangles are looked up by, metres.
const CELL: f64 = 8.0;

/// How far off in a direction that is not down something is looked for, metres.
pub(crate) const REACH: f64 = 50.0;

/// The surfaces a model can be joined to, to be asked how high they are.
#[derive(Debug)]
pub struct Ground {
    meshes: Vec<Arc<SceneMesh>>,
    /// The meshes' places in that by the squares their boxes touch.
    places: Grid<u32>,
    /// What an ID was found to mean, once somebody has asked.
    named: Mutex<HashMap<String, Arc<Ground>>>,
}

impl Default for Ground {
    fn default() -> Ground {
        Ground::new(&[])
    }
}

/// The ground at a place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Footing<'a> {
    pub height: f64,
    pub mesh: &'a SceneMesh,
}

impl Ground {
    pub fn new(meshes: &[Arc<SceneMesh>]) -> Ground {
        let meshes: Vec<Arc<SceneMesh>> = meshes
            .iter()
            .filter(|entry| JoinTarget::Any.takes(entry.class))
            .cloned()
            .collect();
        let mut places = Grid::new(CELL * 4.0);
        for (index, entry) in meshes.iter().enumerate() {
            let [low, high] = entry.bounds;
            places.insert([low[0], low[1]], [high[0], high[1]], index as u32);
        }
        Ground {
            meshes,
            places,
            named: Mutex::default(),
        }
    }

    /// The surfaces an ID means: an element's own triangles, of whatever mesh they are
    /// in, or the mesh that is called that, all its tiles.
    pub(crate) fn named(&self, id: &str) -> Arc<Ground> {
        let mut named = self.named.lock().unwrap_or_else(|held| held.into_inner());
        if let Some(found) = named.get(id) {
            return found.clone();
        }
        let meant = self.meshes.iter().filter_map(|entry| {
            let name = match entry.tile {
                Some(_) => entry
                    .id
                    .rsplit_once('@')
                    .map_or(&entry.id[..], |held| held.0),
                None => &entry.id,
            };
            let whole = name == id || entry.id == id;
            let at = entry.mesh.elements.iter().position(|held| held == id);
            if !whole && at.is_none() {
                return None;
            }
            let own = |owner: &Option<usize>| *owner == at;
            // One that owns nothing by itself is what the whole mesh is part of.
            if whole || entry.mesh.owners.iter().all(own) || !entry.mesh.owners.iter().any(own) {
                return Some(entry.clone());
            }
            let mut mesh = entry.mesh.clone();
            mesh.retain(|mesh, index| mesh.owners[index] == at);
            Some(Arc::new(SceneMesh::new(
                mesh,
                entry.class,
                entry.id.clone(),
            )))
        });
        let found = Arc::new(Ground::new(&meant.collect::<Vec<_>>()));
        named.insert(id.to_owned(), found.clone());
        found
    }

    /// The meshes that are of `target` and come within `reach` of a box.
    pub(crate) fn within(
        &self,
        [low, high]: [[f64; 3]; 2],
        reach: f64,
        target: &JoinTarget,
    ) -> Vec<&Arc<SceneMesh>> {
        let mut found = self.over(
            [low[0] - reach, low[1] - reach],
            [high[0] + reach, high[1] + reach],
            target,
        );
        found.retain(|entry| apart(entry.bounds, [low, high]) <= reach);
        found
    }

    /// The meshes that are of `target` and may be in a box in plan, once each.
    fn over(&self, low: [f64; 2], high: [f64; 2], target: &JoinTarget) -> Vec<&Arc<SceneMesh>> {
        let mut found: Vec<u32> = self.places.covering(low, high).copied().collect();
        found.sort_unstable();
        found.dedup();
        let held = found.into_iter().map(|index| &self.meshes[index as usize]);
        held.filter(|entry| target.takes(entry.class)).collect()
    }

    /// The surfaces of `target` that are before or behind an asset in the direction it is
    /// joined in, turned so that this is down. `about` is the box round the asset once it is
    /// turned.
    fn turned(&self, turn: &Turn, at: Point3, about: [[f64; 3]; 2], target: &JoinTarget) -> Ground {
        let near = self.within([at.as_array(); 2], REACH, target);
        let turned = near.into_iter().filter_map(|entry| {
            let mut mesh = entry.mesh.clone();
            for point in &mut mesh.positions {
                *point = turn.point(*point);
            }
            mesh.retain(|mesh, index| {
                let [low, high] = bounds_of(mesh.corners(index));
                (0..2).all(|axis| low[axis] <= about[1][axis] && high[axis] >= about[0][axis])
            });
            (!mesh.is_empty())
                .then(|| Arc::new(SceneMesh::new(mesh, entry.class, entry.id.clone())))
        });
        Ground::new(&turned.collect::<Vec<_>>())
    }

    /// The ground at `at`: of the surfaces over that spot, the one nearest `near` in
    /// height, which is what tells a bridge's deck from the road under it.
    pub fn at(&self, at: [f64; 2], near: f64, target: &JoinTarget) -> Option<Footing<'_>> {
        let mut best: Option<Footing> = None;
        let over = self
            .places
            .at(at[0], at[1])
            .map(|&index| &self.meshes[index as usize]);
        let triangles = over
            .filter(|entry| target.takes(entry.class))
            .flat_map(|entry| {
                let under = entry.squares.under(&entry.mesh, at);
                under.map(move |corners| (entry, corners))
            });
        for (entry, corners) in triangles {
            let Some(height) = height_in(corners, at) else {
                continue;
            };
            if best.is_none_or(|held| (height - near).abs() < (held.height - near).abs()) {
                best = Some(Footing {
                    height,
                    mesh: entry,
                });
            }
        }
        best
    }
}

/// A mesh's triangles by the squares their boxes touch, once somebody has asked: whoever
/// has the same mesh the next time has them too.
#[derive(Debug, Clone, Default)]
pub(crate) struct Squares(OnceLock<Grid<u32>>);

/// It says nothing of a mesh that the mesh does not.
impl PartialEq for Squares {
    fn eq(&self, _: &Squares) -> bool {
        true
    }
}

impl Squares {
    /// The triangles of the mesh it is of by where they are, but for those that stand on
    /// edge: a kerb's face is no place to stand.
    fn of(&self, mesh: &Mesh) -> &Grid<u32> {
        self.0.get_or_init(|| {
            let mut squares = Grid::new(CELL);
            for index in 0..mesh.triangles.len() as u32 {
                let corners = mesh.corners(index as usize).map(plan);
                if area(corners).abs() >= 1e-12 {
                    let [west, south, east, north] = bounds(&corners);
                    squares.insert([west, south], [east, north], index);
                }
            }
            squares
        })
    }

    /// The triangles of the mesh that may be over a place in plan.
    pub fn under<'a>(
        &'a self,
        mesh: &'a Mesh,
        at: [f64; 2],
    ) -> impl Iterator<Item = [Point3; 3]> + 'a {
        let found = self.of(mesh).at(at[0], at[1]);
        found.map(|&index| mesh.corners(index as usize))
    }
}

impl SceneMesh {
    /// The triangles that may be in a box, once each.
    pub(crate) fn across(
        &self,
        low: [f64; 2],
        high: [f64; 2],
    ) -> impl Iterator<Item = [Point3; 3]> + '_ {
        let squares = self.squares.of(&self.mesh);
        let mut found: Vec<u32> = squares.covering(low, high).copied().collect();
        found.sort_unstable();
        found.dedup();
        found
            .into_iter()
            .map(|index| self.mesh.corners(index as usize))
    }
}

/// How high a triangle is at a place in plan, or `None` outside it.
pub(crate) fn height_in(corners: [Point3; 3], at: [f64; 2]) -> Option<f64> {
    let [a, b, c] = corners.map(plan);
    let whole = area([a, b, c]);
    if whole.abs() < 1e-12 {
        return None;
    }
    let (u, v) = (area([at, b, c]) / whole, area([a, at, c]) / whole);
    let w = 1.0 - u - v;
    // A place on an edge is in both triangles rather than in neither.
    (u.min(v).min(w) > -1e-9).then(|| u * corners[0].z + v * corners[1].z + w * corners[2].z)
}

pub(crate) fn plan(point: Point3) -> [f64; 2] {
    [point.x, point.y]
}

/// Twice the area of a triangle in plan, more than nothing when it goes anticlockwise.
pub(crate) fn area([a, b, c]: [[f64; 2]; 3]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// An outline moved `width` metres outwards, corner by corner: each corner to where
/// its two edges, moved, meet, but no further than two widths.
fn widened(outline: &[[f64; 2]], width: f64) -> Vec<[f64; 2]> {
    if width <= 0.0 {
        return outline.to_vec();
    }
    let count = outline.len();
    let out_of = |a: [f64; 2], b: [f64; 2]| {
        let along = [b[0] - a[0], b[1] - a[1]];
        let length = along[0].hypot(along[1]).max(1e-12);
        [along[1] / length, -along[0] / length]
    };
    (0..count)
        .map(|index| {
            let (before, here, after) = (
                outline[(index + count - 1) % count],
                outline[index],
                outline[(index + 1) % count],
            );
            let (m, n) = (out_of(before, here), out_of(here, after));
            let scale = width / (1.0 + m[0] * n[0] + m[1] * n[1]).max(0.5);
            [
                here[0] + (m[0] + n[0]) * scale,
                here[1] + (m[1] + n[1]) * scale,
            ]
        })
        .collect()
}

/// A simple outline's triangles, by cutting off its ears. The outline goes
/// anticlockwise.
fn ears(outline: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let mut rest: Vec<usize> = (0..outline.len()).collect();
    let mut out = Vec::new();
    while rest.len() > 3 {
        let count = rest.len();
        let ear = (0..count).find(|&k| {
            let corner = [
                rest[(k + count - 1) % count],
                rest[k],
                rest[(k + 1) % count],
            ];
            let [a, b, c] = corner.map(|index| outline[index]);
            area([a, b, c]) > 0.0
                && rest.iter().all(|&other| {
                    let point = outline[other];
                    corner.contains(&other)
                        || area([a, b, point]) < 0.0
                        || area([b, c, point]) < 0.0
                        || area([c, a, point]) < 0.0
                })
        });
        // Nothing sticks out of a sliver; any corner will do.
        let k = ear.unwrap_or(0);
        out.push([
            rest[(k + count - 1) % count],
            rest[k],
            rest[(k + 1) % count],
        ]);
        rest.remove(k);
    }
    if let [a, b, c] = rest[..] {
        out.push([a, b, c]);
    }
    out
}

/// A turn of the axes that makes some direction the way down.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Turn([Vector3; 3]);

impl Turn {
    const NONE: Turn = Turn([
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
    ]);

    /// The turn that has `toward` for its way down, its first axis level and its second as
    /// near up as it can be.
    fn facing(toward: Vector3) -> Turn {
        let up = toward * (-1.0 / toward.norm());
        let level = Vector3::new(-up.y, up.x, 0.0);
        if level.norm() < 1e-9 {
            // Straight down, or straight up, for which it is turned over about the east.
            let side = up.z.signum();
            let y = Vector3::new(0.0, side, 0.0);
            return Turn([Turn::NONE.0[0], y, Vector3::new(0.0, 0.0, side)]);
        }
        let first = level * (1.0 / level.norm());
        Turn([first, up.cross(first), up])
    }

    fn point(&self, point: Point3) -> Point3 {
        let [x, y, z] = self.0.map(|axis| axis.dot(point.to_vector()));
        Point3::new(x, y, z)
    }

    fn back(&self, point: Point3) -> Point3 {
        let [x, y, z] = self.0;
        Point3::ORIGIN + (x * point.x + y * point.y + z * point.z)
    }
}

/// What joining an asset to what is round it came to.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Contact {
    /// How far the asset's anchor was above the ground before anything was done;
    /// below it when less than nothing. `None` where there is no ground. Of the first
    /// attachment that does something, or of its foot when it has none.
    pub gap: Option<f64>,
    /// The identifiers of the scene's meshes and the assets the joins were worked out
    /// from.
    pub grounds: Vec<String>,
    /// How each of its attachments came out, in their order.
    pub sites: Vec<Site>,
}

/// How one attachment came out.
#[derive(Debug, Clone, PartialEq)]
pub struct Site {
    pub name: Option<String>,
    pub mode: JoinMode,
    pub target: JoinTarget,
    /// Where its anchor is on the map once the asset is joined.
    pub at: Point3,
    /// How far that was from what it is joined to when its turn came, metres; less than
    /// nothing when it was inside. For open edges, how far the nearest was.
    pub gap: Option<f64>,
    /// What of that is left now.
    pub left: Option<f64>,
    pub outcome: Outcome,
    /// The other asset it is joined to, by its ID or by that of the element it is drawn in
    /// place of.
    pub asset: Option<AssetId>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// It is joined, to within its tolerance.
    Met,
    /// There is something to be joined to, and it is not: a gap is left that is more
    /// than its tolerance.
    Unmet,
    /// The map has nothing of the ID it is to be joined to.
    NoTarget,
    /// There is none of what it is to be joined to at that place.
    NoSurface,
}

impl Outcome {
    pub fn as_str(self) -> &'static str {
        match self {
            Outcome::Met => "met",
            Outcome::Unmet => "unmet",
            Outcome::NoTarget => "no_target",
            Outcome::NoSurface => "no_surface",
        }
    }
}

/// What is made where an asset meets what is round it.
#[derive(Debug, Clone, PartialEq)]
pub struct Join {
    /// In the map's frame, its materials places in `paints`.
    pub mesh: Mesh,
    pub paints: Vec<ModelMaterial>,
    pub parts: Vec<Part>,
    pub holes: Vec<Hole>,
}

/// The triangles of a join that were made for one attachment.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// The attachment, by its place among the asset's.
    pub attachment: usize,
    pub triangles: std::ops::Range<usize>,
}

/// Ground that is not drawn, because a join is there.
#[derive(Debug, Clone, PartialEq)]
pub struct Hole {
    pub outline: Vec<[f64; 2]>,
    /// West, south, east and north of it.
    pub bounds: [f64; 4],
    pub target: JoinTarget,
    /// The height it is at, and how far from it something is another level.
    pub near: (f64, f64),
}

/// An asset joined: where it stands now, and what was made.
#[derive(Debug, Clone, PartialEq)]
pub struct Joined {
    pub placement: Placement,
    /// The asset's own mesh in the map's frame where it is not the model moved by
    /// `placement`: one that was bent, or had some of it cut off.
    pub draped: Option<Mesh>,
    pub join: Option<Join>,
    pub contact: Contact,
}

impl Joined {
    /// An asset left as it was placed.
    pub(crate) fn untouched(placement: Placement) -> Joined {
        Joined {
            placement,
            draped: None,
            join: None,
            contact: Contact::default(),
        }
    }

    fn touch(&mut self, id: &str) {
        if !self.contact.grounds.iter().any(|held| held == id) {
            self.contact.grounds.push(id.to_owned());
        }
    }
}

/// A named attachment as other assets are joined to it.
#[derive(Debug, Clone)]
struct Marked {
    at: Point3,
    ring: Vec<Point3>,
}

/// Everything an asset may be joined to: what is generated, and the assets that stand
/// already and that others rest on.
#[derive(Debug)]
pub struct Around<'a> {
    rests: &'a Rests<'a>,
    ground: &'a Ground,
    stood: HashMap<AssetId, (Ground, HashMap<String, Marked>)>,
}

/// What a target turned out to be.
enum Found<'a> {
    Surface(&'a Ground),
    Named(Arc<Ground>),
    Asset(AssetId, &'a Ground),
    Place(AssetId, &'a Marked),
}

impl<'a> Around<'a> {
    pub fn new(rests: &'a Rests<'a>, ground: &'a Ground) -> Around<'a> {
        Around {
            rests,
            ground,
            stood: HashMap::new(),
        }
    }

    /// Puts an asset that has been joined where the ones that rest on it find it.
    pub(crate) fn stands(&mut self, entry: &SceneAsset) {
        let id = entry.asset.id.to_string();
        let mesh = |mesh| Arc::new(SceneMesh::new(mesh, SemanticClass::Other, id.clone()));
        let made = entry.join.iter().map(|join| mesh(join.mesh.clone()));
        let meshes: Vec<_> = std::iter::once(mesh(entry.mesh())).chain(made).collect();
        let sites = entry.asset.attachments.iter().zip(&entry.contact.sites);
        let marked = sites.filter_map(|(held, site)| {
            let name = held.name.clone()?;
            let shape = Shape::of(&entry.asset, held, &entry.model.mesh);
            let ring = shape.ring(&entry.asset.placement);
            Some((name, Marked { at: site.at, ring }))
        });
        let marked = marked.collect();
        self.stood
            .insert(entry.asset.id.clone(), (Ground::new(&meshes), marked));
    }

    fn find(&self, target: &JoinTarget) -> Option<Found<'_>> {
        if let Some((id, name)) = self.rests.meant(target) {
            let (ground, marked) = self.stood.get(&id)?;
            return Some(match name {
                Some(name) => Found::Place(id, marked.get(name)?),
                None => Found::Asset(id, ground),
            });
        }
        match target {
            JoinTarget::Id(id) => {
                let named = self.ground.named(id);
                (!named.meshes.is_empty()).then_some(Found::Named(named))
            }
            _ => Some(Found::Surface(self.ground)),
        }
    }
}

/// The part of an asset an attachment is about, with the way it is joined for the way
/// down.
struct Shape {
    /// From the asset's own axes.
    turn: Turn,
    toward: Option<Vector3>,
    anchor: Point3,
    /// How low the lowest of the part is, and its outline, both in `turn`'s axes.
    low: f64,
    outline: Vec<[f64; 2]>,
}

impl Shape {
    /// The whole of an asset, by its foot.
    fn whole(asset: &Asset, model: &Mesh) -> Shape {
        Shape::of(asset, &Attachment::new(JoinMode::Mark), model)
    }

    fn of(asset: &Asset, held: &Attachment, model: &Mesh) -> Shape {
        let toward = held.toward.map(|[x, y, z]| Vector3::new(x, y, z));
        let turn = toward.map_or(Turn::NONE, Turn::facing);
        // Of an asset joined the same way at several places, each has what is nearest it:
        // the foot of a gantry's left leg is not that of its right. A place that has but a
        // name takes nothing from them.
        let place = |held: &Attachment| Some(plan(turn.point(held.anchor?)));
        let others: Vec<[f64; 2]> = asset
            .attachments
            .iter()
            .filter(|other| other.mode != JoinMode::Mark && other.toward == held.toward)
            .filter(|other| other.anchor != held.anchor)
            .filter_map(place)
            .collect();
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        let own = |point: &Point3| {
            let here = plan(*point);
            place(held).is_none_or(|at| {
                let least = far(here, at);
                others.iter().all(|&other| least <= far(here, other))
            })
        };
        let points = model.positions.iter().map(|&point| turn.point(point));
        let points: Vec<Point3> = points.filter(own).collect();
        let (low, under) = foot(&points);
        let outline = match held.outline.is_empty() {
            true => under,
            false => held.outline.clone(),
        };
        let anchor = held.anchor.unwrap_or_else(|| {
            let [x, y] = middle(&outline);
            turn.back(Point3::new(x, y, low))
        });
        Shape {
            turn,
            toward,
            anchor,
            low,
            outline,
        }
    }

    /// The turn from the map's axes, for an asset that stands there.
    fn world(&self, placement: &Placement) -> Turn {
        self.toward.map_or(Turn::NONE, |toward| {
            let turned = placement
                .rotation()
                .map(|[x, y, z]| Vector3::new(x, y, z).dot(toward));
            Turn::facing(Vector3::new(turned[0], turned[1], turned[2]))
        })
    }

    /// The outline where the asset stands, in those axes, anticlockwise whichever way it
    /// was given.
    fn stood(&self, placement: &Placement) -> Vec<[f64; 2]> {
        let height = self.turn.point(self.anchor).z;
        let world = self.world(placement);
        let mut stood: Vec<[f64; 2]> = self
            .outline
            .iter()
            .map(|&[x, y]| {
                let point = self.turn.back(Point3::new(x, y, height));
                plan(world.point(placement.apply(point)))
            })
            .collect();
        if signed(&stood) < 0.0 {
            stood.reverse();
        }
        stood
    }

    /// The same on the map, at the anchor's height.
    fn ring(&self, placement: &Placement) -> Vec<Point3> {
        let world = self.world(placement);
        let height = world.point(placement.apply(self.anchor)).z;
        let stood = self.stood(placement).into_iter();
        stood
            .map(|[x, y]| world.back(Point3::new(x, y, height)))
            .collect()
    }
}

/// The lowest part of a model: every vertex within a twentieth of its height, and no
/// more than ten centimetres, of the lowest.
fn foot(points: &[Point3]) -> (f64, Vec<[f64; 2]>) {
    let heights = || points.iter().map(|point| point.z);
    let low = heights().fold(f64::INFINITY, f64::min);
    let high = heights().fold(f64::NEG_INFINITY, f64::max);
    let up_to = low + ((high - low) * 0.05).min(0.1);
    let points = points.iter().filter(|point| point.z <= up_to);
    let points: Vec<[f64; 2]> = points.map(|&point| plan(point)).collect();
    (low, convex_hull(&points))
}

fn middle(outline: &[[f64; 2]]) -> [f64; 2] {
    let count = outline.len().max(1) as f64;
    let sum = |axis: usize| outline.iter().map(|point| point[axis]).sum::<f64>();
    [sum(0) / count, sum(1) / count]
}

/// Where an asset that stands on something by nothing but its own foot touches it, the
/// corners of each foot as it stands: of one that is moved to the ground, of one that was
/// to be joined and is not, and of one that was only put there. With the attachment each
/// is of, if it is of one.
pub(crate) fn feet(entry: &SceneAsset) -> Vec<(Option<usize>, Vec<Point3>)> {
    let asset = &entry.asset;
    let corners =
        |held: &Attachment| Shape::of(asset, held, &entry.model.mesh).ring(&asset.placement);
    if asset.is_joined_to_nothing() {
        let whole = Shape::whole(asset, &entry.model.mesh);
        return vec![(None, whole.ring(&asset.placement))];
    }
    let sites = asset.attachments.iter().zip(&entry.contact.sites);
    sites
        .enumerate()
        .filter(|(_, (held, site))| {
            held.mode != JoinMode::Mark
                && held.toward.is_none()
                && site.asset.is_none()
                && (held.mode == JoinMode::Snap || site.outcome != Outcome::Met)
        })
        .map(|(index, (held, _))| (Some(index), corners(held)))
        .collect()
}

/// The order an asset's attachments are done in: it is moved first, then cut, and then
/// what fills the gaps that are left is made.
fn turn_of(mode: JoinMode) -> u8 {
    match mode {
        JoinMode::Snap => 0,
        JoinMode::Drape | JoinMode::Trim => 1,
        _ => 2,
    }
}

/// Joins an asset to what is round it as its attachments say. One with none, or with
/// nothing there, stays as it was placed; `gap` is found for it all the same.
///
/// The first attachment that snaps moves the asset. It cannot be moved twice, so another
/// that snaps is only held against where it then stands.
pub fn join(asset: &Asset, model: &Mesh, paints: &[ModelMaterial], around: &Around) -> Joined {
    let mut joiner = Joiner {
        asset,
        model,
        paints,
        around,
        moved: false,
        out: Joined::untouched(asset.placement),
    };
    // A name for a place does nothing, and is not where an asset stands.
    if asset.is_joined_to_nothing() {
        let at = asset.placement.apply(Shape::whole(asset, model).anchor);
        if let Some(footing) = around.ground.at(plan(at), at.z, &JoinTarget::Ground) {
            joiner.out.contact.gap = Some(at.z - footing.height);
            joiner.out.touch(&footing.mesh.id);
        }
    }
    let mut order: Vec<usize> = (0..asset.attachments.len()).collect();
    order.sort_by_key(|&index| turn_of(asset.attachments[index].mode));
    let sites = order.into_iter().map(|index| (index, joiner.join(index)));
    let mut sites: Vec<(usize, Site)> = sites.collect();
    sites.sort_by_key(|&(index, _)| index);
    let mut out = joiner.out;
    if let Some((_, first)) = sites.iter().find(|(_, site)| site.mode != JoinMode::Mark) {
        out.contact.gap = first.gap;
    }
    out.contact.sites = sites.into_iter().map(|(_, site)| site).collect();
    out
}

/// An asset while it is being joined.
struct Joiner<'a> {
    asset: &'a Asset,
    model: &'a Mesh,
    paints: &'a [ModelMaterial],
    around: &'a Around<'a>,
    /// Whether an attachment has had its turn at moving it.
    moved: bool,
    out: Joined,
}

impl Joiner<'_> {
    /// Does one attachment.
    fn join(&mut self, index: usize) -> Site {
        let held = &self.asset.attachments[index];
        let mut site = Site {
            name: held.name.clone(),
            mode: held.mode,
            target: held.target.clone(),
            at: Point3::ORIGIN,
            gap: None,
            left: None,
            outcome: Outcome::Met,
            asset: None,
        };
        if let (JoinMode::Mark, Some(anchor)) = (held.mode, held.anchor) {
            site.at = self.out.placement.apply(anchor);
            return site;
        }
        let shape = Shape::of(self.asset, held, self.model);
        site.at = self.out.placement.apply(shape.anchor);
        if held.mode == JoinMode::Mark {
            return site;
        }
        let around = self.around;
        let found = around.find(&held.target);
        if let Some(Found::Asset(id, _) | Found::Place(id, _)) = &found {
            site.asset = Some(id.clone());
        }
        let ground = match &found {
            None => {
                site.outcome = Outcome::NoTarget;
                return site;
            }
            Some(Found::Place(_, marked)) => {
                self.place(index, marked, &shape, &mut site);
                return site;
            }
            Some(Found::Surface(ground) | Found::Asset(_, ground)) => ground,
            Some(Found::Named(ground)) => ground.as_ref(),
        };
        match held.mode {
            JoinMode::Stitch => self.stitch(index, ground, &shape, &mut site),
            _ => self.surface(index, ground, &shape, &mut site),
        }
        site
    }

    /// Joins the asset to the surface under a place of it, whichever way under is.
    fn surface(&mut self, index: usize, ground: &Ground, shape: &Shape, site: &mut Site) {
        let held = &self.asset.attachments[index];
        let target = &held.target;
        let placement = self.out.placement;
        let turn = shape.world(&placement);
        let turned;
        let ground = match held.toward {
            Some(_) => {
                let own = self.own();
                let own = own.positions.iter().map(|&point| turn.point(point));
                let stood = shape.stood(&placement).into_iter();
                let stood = stood.map(|[x, y]| Point3::new(x, y, 0.0));
                let [mut low, mut high] = bounds_of(own.chain(stood));
                // What is made may reach past the asset by the width it has.
                for axis in 0..2 {
                    low[axis] -= 2.0 * held.width + 1.0;
                    high[axis] += 2.0 * held.width + 1.0;
                }
                turned = ground.turned(&turn, site.at, [low, high], target);
                &turned
            }
            None => ground,
        };
        let at = turn.point(site.at);
        let Some(footing) = ground.at(plan(at), at.z, target) else {
            site.outcome = Outcome::NoSurface;
            return;
        };
        let gap = at.z - footing.height;
        let within = gap.abs() <= held.tolerance;
        let stood = shape.stood(&placement);
        let mut touched: Vec<&str> = vec![&footing.mesh.id];
        // The ground under a place, or at the anchor where there is none.
        let mut under = |place: [f64; 2]| match ground.at(place, at.z, target) {
            Some(footing) => {
                if !touched.contains(&footing.mesh.id.as_str()) {
                    touched.push(&footing.mesh.id);
                }
                footing.height
            }
            None => footing.height,
        };
        let mut left = gap;
        let mut made: Option<Made> = None;
        match held.mode {
            JoinMode::Snap => {
                if !within && !self.moved {
                    let by = turn.back(Point3::new(0.0, 0.0, -gap)).to_vector();
                    self.shift(by, site);
                    left = 0.0;
                }
                self.moved = true;
            }
            JoinMode::Drape => {
                let mut mesh = self.model.clone();
                for point in &mut mesh.positions {
                    let there = turn.point(placement.apply(*point));
                    let rise = under(plan(there)) - at.z;
                    *point = turn.back(Point3::new(there.x, there.y, there.z + rise));
                }
                self.out.draped = Some(mesh);
                site.at = turn.back(Point3::new(at.x, at.y, footing.height));
                left = 0.0;
            }
            JoinMode::Trim => {
                let above = |point: Point3| {
                    let here = turn.point(point);
                    let ground = ground.at(plan(here), at.z, target);
                    ground.map_or(1.0, |footing| here.z - footing.height + held.depth)
                };
                if let Some(cut) = seam::trimmed(&self.own(), above) {
                    self.out.draped = Some(cut);
                }
                left = gap.max(0.0);
            }
            JoinMode::Extend | JoinMode::Foundation if stood.len() >= 3 => {
                let founded = held.mode == JoinMode::Foundation;
                let ring = match founded {
                    true => widened(&stood, held.width),
                    false => stood,
                };
                let bottoms: Vec<f64> = ring.iter().map(|&place| under(place)).collect();
                let lowest = bottoms.iter().copied().fold(f64::INFINITY, f64::min);
                // A foot already in the ground has nothing to be carried on to.
                left = left.min(0.0);
                if at.z - lowest > held.tolerance {
                    let bottoms = bottoms.into_iter().map(|z| z.min(at.z) - held.depth);
                    let mesh = block(&ring, bottoms, at.z);
                    let paint = match founded {
                        true => ModelMaterial {
                            name: "Foundation".into(),
                            color: [0.42, 0.41, 0.39],
                            roughness: 0.9,
                            ..ModelMaterial::default()
                        },
                        false => self.own_paint(shape),
                    };
                    made = Some((mesh, paint, ring));
                }
            }
            JoinMode::Blend if stood.len() >= 3 && !within => {
                let outer = widened(&stood, held.width);
                let mesh = apron(&stood, &outer, at.z, ground, target, &mut under);
                // An asset's materials are its own, and no place in the generator's table.
                let slot = match site.asset {
                    Some(_) => None,
                    None => footing.mesh.mesh.materials.first(),
                };
                let material = &crate::materials::MATERIALS[slot.copied().unwrap_or(0)];
                let paint = ModelMaterial {
                    name: "Apron".into(),
                    color: material.color,
                    roughness: material.roughness,
                    ..ModelMaterial::default()
                };
                left = 0.0;
                made = Some((mesh, paint, outer));
            }
            JoinMode::Fill => {
                let edges = seam::open_edges(self.own().faces());
                let edges = edges
                    .into_iter()
                    .map(|edge| edge.map(|end| turn.point(end)));
                let across = |a, b| ground.crossings(a, b, target);
                let over = |place| ground.at(place, at.z, target).map(|found| found.height);
                if let Some(mesh) = seam::skirt(edges, held.width, across, over) {
                    left = 0.0;
                    if !mesh.is_empty() {
                        made = Some((mesh, self.own_paint(shape), Vec::new()));
                    }
                }
            }
            _ => {}
        }
        for id in touched {
            self.out.touch(id);
        }
        if let Some((mut mesh, paint, ring)) = made {
            for point in &mut mesh.positions {
                *point = turn.back(*point);
            }
            let [low, high] = bounds_of(mesh.positions.iter().copied());
            self.make(index, mesh, paint);
            if let (true, Some(join)) = (held.cut, &mut self.out.join) {
                join.holes.push(Hole {
                    bounds: bounds(&ring),
                    outline: ring,
                    target: target.clone(),
                    near: ((low[2] + high[2]) / 2.0, (high[2] - low[2]) / 2.0 + 3.0),
                });
            }
        }
        site.settle(gap, left, held.tolerance);
    }

    /// Joins the asset to a named place of another: moves it there, or makes what is
    /// between the two outlines.
    fn place(&mut self, index: usize, marked: &Marked, shape: &Shape, site: &mut Site) {
        let held = &self.asset.attachments[index];
        if let Some(id) = &site.asset {
            self.out.touch(id.as_str());
        }
        let gap = site.at.distance_to(marked.at);
        let mut left = gap;
        if held.mode == JoinMode::Snap {
            if gap > held.tolerance && !self.moved {
                self.shift(marked.at - site.at, site);
                left = 0.0;
            }
            self.moved = true;
        } else if let Some(mesh) = seam::between(&shape.ring(&self.out.placement), &marked.ring) {
            self.make(index, mesh, self.own_paint(shape));
            left = 0.0;
        }
        site.settle(gap, left, held.tolerance);
    }

    /// Joins the asset's open edges to those of what it is stitched to.
    fn stitch(&mut self, index: usize, ground: &Ground, shape: &Shape, site: &mut Site) {
        let held = &self.asset.attachments[index];
        let own = self.own();
        let about = bounds_of(own.positions.iter().copied());
        let near = ground.within(about, held.width, &held.target);
        if near.is_empty() {
            site.outcome = Outcome::NoSurface;
            return;
        }
        for entry in &near {
            self.out.touch(&entry.id);
        }
        // An edge that comes in reach has all of its triangles do so.
        let to = near.iter().flat_map(|entry| entry.mesh.faces());
        let to = to.filter(|&face| touches(face, about, held.width + 0.01));
        let edges = seam::open_edges(own.faces());
        site.outcome = Outcome::Unmet;
        // Without a gap nothing of the one is open, or nothing of the other.
        let Some((gap, mesh)) = seam::strip(&edges, &seam::open_edges(to), held.width) else {
            return;
        };
        let left = if mesh.is_some() { 0.0 } else { gap };
        if let Some(mesh) = mesh.filter(|mesh| !mesh.is_empty()) {
            self.make(index, mesh, self.own_paint(shape));
        }
        site.settle(gap, left, held.tolerance);
    }

    fn shift(&mut self, by: Vector3, site: &mut Site) {
        self.out.placement.position = self.out.placement.position + by;
        site.at = site.at + by;
    }

    /// The asset's mesh on the map as it is so far.
    fn own(&self) -> Mesh {
        placed(self.model, &self.out.placement, self.out.draped.as_ref())
    }

    /// Adds a mesh made for an attachment to what is made for the asset.
    fn make(&mut self, index: usize, mut mesh: Mesh, mut paint: ModelMaterial) {
        if let Some(color) = self.asset.attachments[index].color {
            paint.color = color;
        }
        mesh.name = format!("join/{}", self.asset.id);
        for element in &self.asset.elements {
            mesh.also(element);
        }
        if let [element] = &self.asset.elements[..] {
            mesh.belongs_to(element);
        }
        let Some(join) = &mut self.out.join else {
            self.out.join = Some(Join {
                parts: vec![Part {
                    attachment: index,
                    triangles: 0..mesh.triangles.len(),
                }],
                mesh,
                paints: vec![paint],
                holes: Vec::new(),
            });
            return;
        };
        let slot = join.paints.iter().position(|other| *other == paint);
        mesh.materials = vec![slot.unwrap_or(join.paints.len())];
        if slot.is_none() {
            join.paints.push(paint);
        }
        let from = join.mesh.triangles.len();
        join.mesh.absorb(&mesh);
        join.parts.push(Part {
            attachment: index,
            triangles: from..join.mesh.triangles.len(),
        });
    }

    /// The colour of the model where an attachment is about it, for what carries it on.
    fn own_paint(&self, shape: &Shape) -> ModelMaterial {
        let anchor = shape.turn.point(shape.anchor);
        // How far the lowest of a triangle is from the foot, and then from the anchor.
        let off = |corners: [Point3; 3]| {
            let corners = corners.map(|corner| shape.turn.point(corner));
            let lowest = corners.iter().map(|at| at.z).fold(f64::INFINITY, f64::min);
            let beside = corners.iter().map(|at| at.horizontal_distance_to(anchor));
            let beside = beside.fold(f64::INFINITY, f64::min);
            ((lowest - shape.low).abs(), beside)
        };
        let slot = (self.model.faces().map(off).zip(&self.model.slots))
            .min_by(|(a, _), (b, _)| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)))
            .map_or(0, |(_, &slot)| slot);
        let paint = self.paints[self.model.materials[slot]].clone();
        ModelMaterial {
            name: paint.name,
            color: paint.color,
            roughness: paint.roughness,
            ..ModelMaterial::default()
        }
    }
}

/// A mesh for an attachment, what it is made of, and the outline it covers.
type Made = (Mesh, ModelMaterial, Vec<[f64; 2]>);

/// How far apart two boxes are, along the axis they are furthest apart in; nothing or less
/// when they meet.
fn apart([a, b]: [[f64; 3]; 2], [c, d]: [[f64; 3]; 2]) -> f64 {
    let along = |axis: usize| (c[axis] - b[axis]).max(a[axis] - d[axis]);
    (0..3).map(along).fold(f64::NEG_INFINITY, f64::max)
}

/// Whether a triangle's box comes within `reach` of another.
pub(crate) fn touches(face: [Point3; 3], about: [[f64; 3]; 2], reach: f64) -> bool {
    apart(bounds_of(face), about) <= reach
}

impl Site {
    fn settle(&mut self, gap: f64, left: f64, tolerance: f64) {
        self.gap = Some(gap);
        self.left = Some(left);
        // A foot that is carried down has reached the ground however deep it was in it.
        let sunk = matches!(self.mode, JoinMode::Extend | JoinMode::Foundation);
        let far = if sunk { left.max(0.0) } else { left.abs() };
        self.outcome = match far <= tolerance + 1e-6 {
            true => Outcome::Met,
            false => Outcome::Unmet,
        };
    }
}

/// A block under an outline, flat on top and as far down at each corner as is said.
fn block(ring: &[[f64; 2]], bottoms: impl Iterator<Item = f64>, top: f64) -> Mesh {
    let point = |(&[x, y], z): (&[f64; 2], f64)| Point3::new(x, y, z);
    let bottom: Vec<Point3> = ring.iter().zip(bottoms).map(point).collect();
    let top: Vec<Point3> = ring.iter().map(|at| point((at, top))).collect();
    let mut mesh = Mesh::new(String::new(), Role::Structure, 0);
    sides(&mut mesh, &bottom, &top);
    for corners in ears(ring) {
        mesh.face(&corners.map(|index| top[index]), 0);
    }
    mesh
}

/// The faces between two rings one above the other, seen from outside.
fn sides(mesh: &mut Mesh, bottom: &[Point3], top: &[Point3]) {
    for index in 0..bottom.len() {
        let next = (index + 1) % bottom.len();
        mesh.face(&[bottom[index], bottom[next], top[next], top[index]], 0);
    }
}

fn signed(outline: &[[f64; 2]]) -> f64 {
    let count = outline.len();
    (0..count)
        .map(|index| {
            let (a, b) = (outline[index], outline[(index + 1) % count]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum()
}

/// The band between an asset's outline at its own height and a wider one on the
/// ground. Its outer edge has a vertex wherever an edge of the ground's triangles
/// crosses it, which are the very places the ground is cut at, so that the two meet
/// vertex to vertex.
fn apron(
    inner: &[[f64; 2]],
    outer: &[[f64; 2]],
    height: f64,
    ground: &Ground,
    target: &JoinTarget,
    under: &mut impl FnMut([f64; 2]) -> f64,
) -> Mesh {
    let mut mesh = Mesh::new(String::new(), Role::Terrain, 0);
    let count = inner.len();
    for index in 0..count {
        let next = (index + 1) % count;
        let (a, b) = (outer[index], outer[next]);
        let mut along = ground.crossings(a, b, target);
        along.insert(0, 0.0);
        along.push(1.0);
        let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let rim: Vec<Point3> = along
            .iter()
            .map(|&t| {
                let place = at(t);
                Point3::new(place[0], place[1], under(place))
            })
            .collect();
        let lip = |t: f64| {
            let (c, d) = (inner[index], inner[next]);
            Point3::new(c[0] + (d[0] - c[0]) * t, c[1] + (d[1] - c[1]) * t, height)
        };
        for (k, pair) in along.windows(2).enumerate() {
            mesh.sheet(
                &[rim[k], rim[k + 1], lip(pair[1]), lip(pair[0])],
                &[[0, 1, 2], [0, 2, 3]],
                0,
            );
        }
    }
    mesh
}

impl Ground {
    /// Where the edges of the ground's triangles cross a line in plan, as parts of the
    /// way along it, in order.
    fn crossings(&self, from: [f64; 2], to: [f64; 2], target: &JoinTarget) -> Vec<f64> {
        let [west, south, east, north] = bounds(&[from, to]);
        let mut out: Vec<f64> = Vec::new();
        let (low, high) = ([west, south], [east, north]);
        let over = self.over(low, high, target).into_iter();
        let triangles = over.flat_map(|entry| entry.across(low, high));
        for corners in triangles {
            let corners = corners.map(plan);
            for side in 0..3 {
                let (c, d) = (corners[side], corners[(side + 1) % 3]);
                let (p, q) = (area([from, to, c]), area([from, to, d]));
                if (p > 0.0) == (q > 0.0) {
                    continue;
                }
                let (r, s) = (area([c, d, from]), area([c, d, to]));
                if (r - s).abs() < 1e-15 {
                    continue;
                }
                let t = r / (r - s);
                if t > 1e-9 && t < 1.0 - 1e-9 {
                    out.push(t);
                }
            }
        }
        out.sort_by(f64::total_cmp);
        out.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        out
    }
}

/// Takes what is inside an outline, in plan, out of a mesh. A triangle the outline
/// crosses is split along it, each piece with the material, the element and the
/// texture of the whole. Returns whether anything was taken.
///
/// `near` keeps it to surfaces within so many metres in height of the ground the join
/// was made on: a road over a bridge is not cut for what stands beneath.
pub fn cut(mesh: &mut Mesh, outline: &[[f64; 2]], near: (f64, f64)) -> bool {
    if outline.len() < 3 {
        return false;
    }
    let pieces: Vec<[[f64; 2]; 3]> = ears(outline)
        .into_iter()
        .map(|corners| corners.map(|index| outline[index]))
        .filter(|&piece| area(piece) > 1e-12)
        .collect();
    let [west, south, east, north] = bounds(outline);
    let mut changed = false;
    let mut whole = Vec::new();
    // Each piece, and the triangle it is of.
    let mut split: Vec<(usize, Vec<Corner>)> = Vec::new();
    for (index, triangle) in mesh.triangles.iter().enumerate() {
        let corners: [Corner; 3] =
            triangle.map(|at| (mesh.positions[at as usize], mesh.uvs[at as usize]));
        let [x0, y0, x1, y1] = bounds(&corners.map(|corner| plan(corner.0)));
        let apart = (x1 <= west || y1 <= south || x0 >= east || y0 >= north)
            || corners.iter().all(|c| (c.0.z - near.0).abs() > near.1);
        if apart {
            whole.push(index);
            continue;
        }
        let mut rest: Vec<Vec<Corner>> = vec![corners.to_vec()];
        let mut touched = false;
        for piece in &pieces {
            let mut next = Vec::new();
            for polygon in rest {
                let (outside, inside) = subtract(&polygon, piece);
                if inside {
                    touched = true;
                    next.extend(outside);
                } else {
                    next.push(polygon);
                }
            }
            rest = next;
        }
        if !touched {
            whole.push(index);
            continue;
        }
        changed = true;
        split.extend(rest.into_iter().map(|polygon| (index, polygon)));
    }
    if !changed {
        return false;
    }
    let mut out = mesh.of_triangles(&whole);
    for (index, polygon) in split {
        out.piece(mesh, index, &polygon);
    }
    *mesh = out;
    true
}

/// A convex polygon less a triangle, in plan: the pieces outside it, and whether any
/// of the polygon was inside.
fn subtract(polygon: &[Corner], piece: &[[f64; 2]; 3]) -> (Vec<Vec<Corner>>, bool) {
    let mut outside = Vec::new();
    let mut rest = polygon.to_vec();
    for side in 0..3 {
        let (a, b) = (piece[side], piece[(side + 1) % 3]);
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        let from = |corner: &Corner| area([a, b, plan(corner.0)]) / length;
        let (mut within, mut without) = (Vec::new(), Vec::new());
        for index in 0..rest.len() {
            let (here, next) = (rest[index], rest[(index + 1) % rest.len()]);
            let (p, q) = (from(&here), from(&next));
            if p >= -1e-9 {
                within.push(here);
            }
            if p <= 1e-9 {
                without.push(here);
            }
            if (p > 1e-9 && q < -1e-9) || (p < -1e-9 && q > 1e-9) {
                let between = between(here, next, p / (p - q));
                within.push(between);
                without.push(between);
            }
        }
        if extent(&without) > 1e-9 {
            outside.push(without);
        }
        if extent(&within) <= 1e-9 {
            return (outside, false);
        }
        rest = within;
    }
    (outside, true)
}

/// Twice the area of a polygon in plan, or nothing for fewer than three corners.
fn extent(polygon: &[Corner]) -> f64 {
    if polygon.len() < 3 {
        return 0.0;
    }
    let corners: Vec<[f64; 2]> = polygon.iter().map(|corner| plan(corner.0)).collect();
    signed(&corners).abs()
}

/// Whether a class of surface is cut by a join to `target`: the ground alone ever is, and
/// what is painted on it.
pub fn cuts(target: &JoinTarget, class: SemanticClass) -> bool {
    (target.takes(class) && JoinTarget::Ground.takes(class))
        || (*target != JoinTarget::Terrain && class == SemanticClass::RoadMarking)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sloped() -> Arc<SceneMesh> {
        // Twenty metres square, rising a tenth to the east, in two triangles.
        let mut mesh = Mesh::new("t", Role::Terrain, 0);
        let at = |x: f64, y: f64| Point3::new(x, y, x * 0.1);
        mesh.sheet(
            &[at(0.0, 0.0), at(20.0, 0.0), at(20.0, 20.0), at(0.0, 20.0)],
            &[[0, 1, 2], [0, 2, 3]],
            0,
        );
        Arc::new(SceneMesh::new(
            mesh,
            SemanticClass::Terrain,
            "terrain".into(),
        ))
    }

    fn plan_area(mesh: &Mesh) -> f64 {
        let corners = |t: &[u32; 3]| t.map(|at| plan(mesh.positions[at as usize]));
        mesh.triangles.iter().map(|t| area(corners(t)) / 2.0).sum()
    }

    #[test]
    fn the_ground_is_as_high_as_its_triangles_are() {
        let ground = Ground::new(&[sloped()]);
        for at in [[5.0, 1.0], [10.0, 10.0], [19.9, 0.1]] {
            let footing = ground.at(at, 0.0, &JoinTarget::Ground).unwrap();
            assert!((footing.height - at[0] * 0.1).abs() < 1e-12);
        }
        assert!(ground.at([21.0, 1.0], 0.0, &JoinTarget::Ground).is_none());
        assert!(ground.at([5.0, 1.0], 0.0, &JoinTarget::Road).is_none());
    }

    #[test]
    fn a_hole_takes_its_own_area_and_leaves_the_rest_where_it_was() {
        for outline in [
            vec![[4.0, 4.0], [8.0, 4.0], [8.0, 9.0], [4.0, 9.0]],
            // One with a corner that goes in.
            vec![
                [4.0, 4.0],
                [10.0, 4.0],
                [10.0, 6.0],
                [6.0, 6.0],
                [6.0, 10.0],
                [4.0, 10.0],
            ],
        ] {
            let mut mesh = sloped().mesh.clone();
            assert!(cut(&mut mesh, &outline, (0.0, 10.0)));
            let hole = signed(&outline) / 2.0;
            assert!((plan_area(&mesh) - (400.0 - hole)).abs() < 1e-6);
            for point in &mesh.positions {
                assert!((point.z - point.x * 0.1).abs() < 1e-9);
            }
            assert_eq!(mesh.owners.len(), mesh.triangles.len());
        }
        let mut far = sloped().mesh.clone();
        assert!(!cut(
            &mut far,
            &[[30.0, 0.0], [31.0, 0.0], [31.0, 1.0]],
            (0.0, 10.0)
        ));
    }

    #[test]
    fn an_apron_meets_the_ground_it_is_cut_from_vertex_to_vertex() {
        let ground = Ground::new(&[sloped()]);
        let inner = [[8.0, 8.0], [12.0, 8.0], [12.0, 12.0], [8.0, 12.0]];
        let outer = widened(&inner, 1.0);
        let mut under = |at: [f64; 2]| ground.at(at, 0.0, &JoinTarget::Ground).unwrap().height;
        let made = apron(
            &inner,
            &outer,
            2.0,
            &ground,
            &JoinTarget::Ground,
            &mut under,
        );
        let mut left = sloped().mesh.clone();
        cut(&mut left, &outer, (0.0, 10.0));
        let rim = |point: &&Point3| {
            let far = (point.x - 10.0).abs().max((point.y - 10.0).abs());
            (far - 3.0).abs() < 1e-9
        };
        // The diagonal crosses the rim, so there is more to match than its corners.
        let held: Vec<&Point3> = left.positions.iter().filter(rim).collect();
        assert!(held.len() > 4);
        for point in made.positions.iter().filter(rim) {
            assert!(held.iter().any(|other| other.distance_to(*point) < 1e-9));
        }
        for point in held {
            assert!(made
                .positions
                .iter()
                .any(|other| other.distance_to(*point) < 1e-9));
        }
        assert!((plan_area(&made) + plan_area(&left) - (400.0 - 16.0)).abs() < 1e-6);
    }
}
