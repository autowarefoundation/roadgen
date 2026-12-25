//! What is wrong with how the assets stand, in numbers, from the meshes as they are drawn
//! and not from what the joins were meant to do.

use std::cell::{OnceCell, RefCell};
use std::collections::HashMap;

use roadgen_core::asset::{Asset, JoinMode, JoinTarget, Rests};
use roadgen_core::geometry::{Grid, Point3, UnitVector3};
use roadgen_core::id::AssetId;
use roadgen_core::semantics::SemanticClass;
use roadgen_core::ValidatedMap;

use crate::integration::{area, feet, height_in, plan, touches, Ground, Join, Outcome, Squares};
use crate::measure::{Measure, Nearest};
use crate::mesh::Mesh;
use crate::pointcloud;
use crate::scene::{bounds_of, SceneAsset, Surface};
use crate::seam;

/// From where on something is wrong. All in metres, but for `fold`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// A foot this far over the ground floats, or has a gap under it.
    pub floating: f64,
    /// A foot this far under the ground is sunk in it.
    pub sunk: f64,
    /// Two edges that should meet and are this far apart are a crack.
    pub crack: f64,
    /// Two surfaces that should run on into one another and turn by this much at the seam,
    /// degrees.
    pub fold: f64,
    /// Two faces this near one another flicker.
    pub flicker: f64,
    /// How high over a carriageway it has to be clear.
    pub clearance: f64,
    /// Two assets that have a part this thick in common stand in one another.
    pub overlap: f64,
}

impl Default for Limits {
    fn default() -> Limits {
        Limits {
            floating: 0.05,
            sunk: 0.3,
            crack: 0.005,
            fold: 45.0,
            flicker: 0.002,
            clearance: 4.5,
            overlap: 0.05,
        }
    }
}

/// What can be wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Fault {
    /// The map has nothing of the ID an attachment names.
    MissingTarget,
    /// What an attachment is to is not at its place.
    MissingSurface,
    /// An attachment came out further off than its tolerance. By how much is left.
    Unmet,
    /// The whole of a foot is over the ground. By its lowest corner.
    Floating,
    /// Some of a foot is on the ground and some over it. By its highest corner.
    Gap,
    /// A foot is in the ground. By its deepest corner.
    Penetration,
    /// The edge of a join is on nothing. By how far the nearest is.
    BoundaryDiscontinuity,
    /// A join meets the surface it runs on into at an angle. In degrees.
    NormalDiscontinuity,
    /// Faces of the asset or its join lie in the generated ones. In square metres.
    ZFighting,
    /// It is over a carriageway and not clear of it. By how high its lowest part there is.
    RoadIntrusion,
    /// It stands in another asset that it is not joined to. By how thick what they have in
    /// common is.
    Overlap,
}

impl Fault {
    pub fn as_str(self) -> &'static str {
        match self {
            Fault::MissingTarget => "missing_target",
            Fault::MissingSurface => "missing_surface",
            Fault::Unmet => "unmet",
            Fault::Floating => "floating",
            Fault::Gap => "gap",
            Fault::Penetration => "penetration",
            Fault::BoundaryDiscontinuity => "boundary_discontinuity",
            Fault::NormalDiscontinuity => "normal_discontinuity",
            Fault::ZFighting => "z_fighting",
            Fault::RoadIntrusion => "road_intrusion",
            Fault::Overlap => "overlap",
        }
    }
}

/// One thing that is wrong, where it is at its worst.
#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    pub asset: AssetId,
    pub fault: Fault,
    /// What was measured, as the fault says, and the limit it is past.
    pub value: f64,
    pub limit: f64,
    pub at: Point3,
    /// The attachment it is of, by its place among the asset's.
    pub attachment: Option<usize>,
    /// The mesh of the scene, or the asset, that it is with.
    pub with: String,
}

/// How far about an asset what it might meet is looked at, metres.
const ABOUT: f64 = 1.0;
/// How far apart the places are at which its faces are looked at, metres.
const APART: f64 = 0.25;

/// A finding before it is said of whom.
struct Measured {
    fault: Fault,
    value: f64,
    limit: f64,
    at: Point3,
    with: String,
}

impl Measured {
    fn new(fault: Fault, value: f64, limit: f64, at: Point3, with: impl Into<String>) -> Measured {
        Measured {
            fault,
            value,
            limit,
            at,
            with: with.into(),
        }
    }
}

/// Looks at how the assets that are `wanted` stand among all those that do.
pub fn inspect(
    surface: &Surface,
    map: &ValidatedMap,
    standing: &[SceneAsset],
    wanted: impl Fn(&Asset) -> bool,
    limits: &Limits,
) -> Vec<Finding> {
    let drawn = Ground::new(&surface.drawn(map, standing));
    let by_id: HashMap<&AssetId, &SceneAsset> = standing
        .iter()
        .map(|entry| (&entry.asset.id, entry))
        .collect();
    let rests = Rests::new(map);
    let solids = Solids::new(standing);
    let mut out = Vec::new();
    for (place, entry) in standing.iter().enumerate() {
        if !wanted(&entry.asset) {
            continue;
        }
        let mut found: Vec<(Option<usize>, Measured)> = Vec::new();
        for (index, site) in entry.contact.sites.iter().enumerate() {
            let tolerance = entry.asset.attachments[index].tolerance;
            let (fault, value, limit) = match site.outcome {
                Outcome::Met => continue,
                Outcome::Unmet => (Fault::Unmet, site.left.unwrap_or(f64::NAN), tolerance),
                Outcome::NoTarget => (Fault::MissingTarget, f64::NAN, 0.0),
                Outcome::NoSurface => (Fault::MissingSurface, f64::NAN, 0.0),
            };
            let with = site.target.as_str();
            let measured = Measured::new(fault, value, limit, site.at, with);
            found.push((Some(index), measured));
        }
        for (attachment, corners) in feet(entry) {
            let target = attachment.map(|index| &entry.asset.attachments[index].target);
            let foot = Foot::of(&corners, &drawn, target);
            let fault = foot.and_then(|foot| foot.fault(limits));
            found.extend(fault.map(|measured| (attachment, measured)));
        }
        let own = entry.mesh();
        let near = Near::new(entry, &own, &drawn);
        if let Some(join) = &entry.join {
            let others = Others::new(entry, &own, rests.on(&entry.asset), &by_id);
            let seams = near.seams(entry, join, &others, limits);
            found.extend(seams.map(|(index, measured)| (Some(index), measured)));
        }
        let whole: Vec<[Point3; 3]> = own
            .faces()
            .chain(entry.join.iter().flat_map(|join| join.mesh.faces()))
            .collect();
        found.extend(near.flicker(&whole, limits).map(|held| (None, held)));
        // What is of the road itself is meant to lie on it.
        if !matches!(
            entry.asset.class,
            SemanticClass::Road | SemanticClass::RoadMarking
        ) {
            found.extend(clear(&whole, &drawn, limits).map(|held| (None, held)));
        }
        let overlap = solids.overlap(place, &rests, limits);
        found.extend(overlap.map(|held| (None, held)));
        out.extend(found.into_iter().map(|(attachment, held)| Finding {
            asset: entry.asset.id.clone(),
            fault: held.fault,
            value: held.value,
            limit: held.limit,
            at: held.at,
            attachment,
            with: held.with,
        }));
    }
    out
}

/// The heights of a foot's corners over the ground: the lowest and the highest.
struct Foot {
    low: (f64, Point3, String),
    high: (f64, Point3, String),
}

impl Foot {
    fn of(corners: &[Point3], drawn: &Ground, target: Option<&JoinTarget>) -> Option<Foot> {
        let ground = JoinTarget::Ground;
        let target = target.unwrap_or(&ground);
        let named;
        let under = match target {
            JoinTarget::Id(id) => {
                named = drawn.named(id);
                &named
            }
            _ => drawn,
        };
        let count = corners.len();
        let between = |index: usize| corners[index].lerp(corners[(index + 1) % count], 0.5);
        let places = (0..count).flat_map(|index| [corners[index], between(index)]);
        let heights = places.filter_map(|at| {
            let footing = under.at(plan(at), at.z, target)?;
            Some((at.z - footing.height, at, footing.mesh.id.clone()))
        });
        let heights: Vec<_> = heights.collect();
        let by = |a: &&(f64, Point3, String), b: &&(f64, Point3, String)| a.0.total_cmp(&b.0);
        Some(Foot {
            low: heights.iter().min_by(by)?.clone(),
            high: heights.iter().max_by(by)?.clone(),
        })
    }

    /// What is wrong with it, if anything is.
    fn fault(self, limits: &Limits) -> Option<Measured> {
        let Foot { low, high } = self;
        let (fault, far, limit) = if low.0 > limits.floating {
            (Fault::Floating, low, limits.floating)
        } else if high.0 > limits.floating {
            (Fault::Gap, high, limits.floating)
        } else if low.0 < -limits.sunk {
            (Fault::Penetration, (-low.0, low.1, low.2), limits.sunk)
        } else {
            return None;
        };
        Some(Measured::new(fault, far.0, limit, far.1, far.2))
    }
}

/// The triangles about an asset that are generated.
struct Near<'a> {
    surface: Measure,
    /// Each triangle's normal, unless it has no area, and whose it is.
    normals: Vec<Option<UnitVector3>>,
    whose: Vec<&'a str>,
}

/// What a join may be on that is not generated: its own asset, and those it is joined to.
struct Others {
    surface: Measure,
    normals: Vec<Option<UnitVector3>>,
    whose: Vec<String>,
}

fn normal([a, b, c]: [Point3; 3]) -> Option<UnitVector3> {
    (b - a).cross(c - a).normalize().ok()
}

fn measure(faces: &[[Point3; 3]]) -> Measure {
    let triangles: Vec<[u32; 3]> = (0..faces.len() as u32)
        .map(|index| [index * 3, index * 3 + 1, index * 3 + 2])
        .collect();
    Measure::new(faces.as_flattened(), &triangles)
}

impl Others {
    fn new(
        entry: &SceneAsset,
        own: &Mesh,
        on: Vec<AssetId>,
        by_id: &HashMap<&AssetId, &SceneAsset>,
    ) -> Others {
        let mut faces: Vec<[Point3; 3]> = own.faces().collect();
        let mut whose = vec![entry.asset.id.to_string(); faces.len()];
        for other in on.iter().filter_map(|id| by_id.get(id)) {
            faces.extend(other.mesh().faces());
            faces.extend(other.join.iter().flat_map(|join| join.mesh.faces()));
            whose.resize(faces.len(), other.asset.id.to_string());
        }
        Others {
            surface: measure(&faces),
            normals: faces.iter().map(|&face| normal(face)).collect(),
            whose,
        }
    }
}

impl<'a> Near<'a> {
    fn new(entry: &SceneAsset, own: &Mesh, drawn: &'a Ground) -> Near<'a> {
        let made = entry.join.iter().flat_map(|join| &join.mesh.positions);
        let about = bounds_of(own.positions.iter().chain(made).copied());
        let [low, high] = about;
        let mut faces: Vec<[Point3; 3]> = Vec::new();
        let mut whose = Vec::new();
        for mesh in drawn.within(about, ABOUT, &JoinTarget::Any) {
            // The ground is large, and looked up by place; its faces that stand on edge, a
            // kerb's, are left out of that. Of anything else those are what counts.
            match JoinTarget::Ground.takes(mesh.class) {
                true => faces.extend(mesh.across(
                    [low[0] - ABOUT, low[1] - ABOUT],
                    [high[0] + ABOUT, high[1] + ABOUT],
                )),
                false => {
                    let faces_of = mesh.mesh.faces();
                    faces.extend(faces_of.filter(|&face| touches(face, about, ABOUT)));
                }
            }
            whose.resize(faces.len(), mesh.id.as_str());
        }
        Near {
            surface: measure(&faces),
            normals: faces.iter().map(|&face| normal(face)).collect(),
            whose,
        }
    }

    /// The edges of each part of a join that are on nothing, and those of an apron or a
    /// stitched strip that turn sharply from what they run on into: the worst of each, with
    /// the attachment the part was made for.
    fn seams<'s>(
        &'s self,
        entry: &'s SceneAsset,
        join: &'s Join,
        others: &'s Others,
        limits: &'s Limits,
    ) -> impl Iterator<Item = (usize, Measured)> + 's {
        join.parts.iter().flat_map(move |part| {
            let held = &entry.asset.attachments[part.attachment];
            let faces: Vec<[Point3; 3]> = part
                .triangles
                .clone()
                .map(|triangle| join.mesh.corners(triangle))
                .collect();
            let edges = seam::open_edges(faces.iter().copied());
            // What goes into a wall is as far behind its face as it was told to go.
            let buried = held.toward.map_or(0.0, |_| held.depth);
            // What a sheet is carried on by ends where the sheet does: the edge there is on
            // nothing between its ends, and is not meant to be.
            let sheet = matches!(held.mode, JoinMode::Fill | JoinMode::Stitch);
            let places = edges
                .iter()
                .flat_map(|&[a, b]| [Some(a), (!sheet).then(|| a.lerp(b, 0.5))]);
            let cracks = places.flatten().filter_map(|at| {
                let (far, with) = self.off(at, others, limits)?;
                let far = far - buried;
                let fault = Fault::BoundaryDiscontinuity;
                (far > limits.crack).then(|| Measured::new(fault, far, limits.crack, at, with))
            });
            let runs_on = matches!(held.mode, JoinMode::Blend | JoinMode::Stitch);
            let folds = edges.iter().filter(|_| runs_on).filter_map(|edge| {
                let middle = edge[0].lerp(edge[1], 0.5);
                // An apron meets its own asset at whatever angle that stands.
                let nearest = |surface: &Measure| surface.nearest_within(middle, limits.crack);
                let on = |held: Option<Nearest>| held.map(|held| held.triangle as usize);
                let (other, with) = match held.mode {
                    JoinMode::Blend => {
                        let triangle = on(nearest(&self.surface))?;
                        (self.normals[triangle], self.whose[triangle])
                    }
                    _ => {
                        let triangle = on(nearest(&others.surface))?;
                        (others.normals[triangle], others.whose[triangle].as_str())
                    }
                };
                let of_edge = |face: &&[Point3; 3]| {
                    (0..3).any(|side| [face[side], face[(side + 1) % 3]] == *edge)
                };
                let own = normal(*faces.iter().find(of_edge)?)?;
                let turn = own.dot(other?).abs().min(1.0).acos().to_degrees();
                let fault = Fault::NormalDiscontinuity;
                (turn > limits.fold).then(|| Measured::new(fault, turn, limits.fold, middle, with))
            });
            let worst = |a: &Measured, b: &Measured| a.value.total_cmp(&b.value);
            let found = [cracks.max_by(worst), folds.max_by(worst)];
            let attachment = part.attachment;
            let found = found.into_iter().flatten();
            found.map(|held| (attachment, held)).collect::<Vec<_>>()
        })
    }

    /// How far a place is from anything, and from what, unless it is in the ground, where
    /// nobody sees what it ends on.
    fn off<'s>(
        &'s self,
        at: Point3,
        others: &'s Others,
        limits: &Limits,
    ) -> Option<(f64, &'s str)> {
        let under = self.surface.height(at);
        if under.is_some_and(|(height, _)| at.z < height + limits.crack) {
            return None;
        }
        let whose = |held: Nearest| (held.distance, self.whose[held.triangle as usize]);
        let generated = self.surface.nearest(at).map(whose);
        let whose = |held: Nearest| (held.distance, &others.whose[held.triangle as usize][..]);
        let other = others.surface.nearest(at).map(whose);
        let both = generated.into_iter().chain(other);
        both.min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// How much of some faces lies in generated ones and looks the same way.
    fn flicker(&self, faces: &[[Point3; 3]], limits: &Limits) -> Option<Measured> {
        let mut whole = 0.0;
        let mut worst: (f64, Point3, usize) = (0.0, Point3::ORIGIN, 0);
        for &face in faces {
            let Some(own) = normal(face) else { continue };
            // The underside of what stands on the ground is in it and is not seen: nothing
            // there looks its way.
            let alike = |other: &Option<UnitVector3>| other.is_some_and(|to| own.dot(to) > 0.999);
            if !self.normals.iter().any(alike) {
                continue;
            }
            let mut lying = 0.0;
            let mut last = None;
            // Quartered until a part is small or is nowhere near anything, which most of
            // most faces are.
            let mut open = vec![face];
            while let Some([a, b, c]) = open.pop() {
                let middle = a + ((b - a) + (c - a)) * (1.0 / 3.0);
                let far = [a, b, c].map(|corner| corner.distance_to(middle));
                let round = far.into_iter().fold(0.0, f64::max);
                let small = round <= APART / 2.0;
                let reach = limits.flicker + if small { 0.0 } else { round };
                let Some(nearest) = self.surface.nearest_within(middle, reach) else {
                    continue;
                };
                if !small {
                    let [ab, bc, ca] = [a.lerp(b, 0.5), b.lerp(c, 0.5), c.lerp(a, 0.5)];
                    open.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
                    continue;
                }
                let triangle = nearest.triangle as usize;
                if alike(&self.normals[triangle]) {
                    lying += (b - a).cross(c - a).norm() / 2.0;
                    last = Some((middle, triangle));
                }
            }
            whole += lying;
            if let Some((point, triangle)) = last.filter(|_| lying > worst.0) {
                worst = (lying, point, triangle);
            }
        }
        // Less than a hand's breadth is not seen.
        const SEEN: f64 = 0.01;
        let (_, at, triangle) = worst;
        (whole > SEEN)
            .then(|| Measured::new(Fault::ZFighting, whole, SEEN, at, self.whose[triangle]))
    }
}

/// How thick what two assets have in common is where it is thickest, and that place.
type Shared = Option<(f64, Point3)>;

/// The assets, to be asked which of them stand in one another.
struct Solids<'a> {
    standing: &'a [SceneAsset],
    /// The box round each, and their places by the squares it touches.
    bounds: Vec<[[f64; 3]; 2]>,
    places: Grid<usize>,
    solids: Vec<OnceCell<Solid>>,
    /// What two were found to have in common, the one that is first among them first.
    known: RefCell<HashMap<(usize, usize), Shared>>,
}

/// An asset's own mesh, to be asked what is inside it.
struct Solid {
    mesh: Mesh,
    squares: Squares,
    surface: Measure,
}

/// Along how many lines each way what two assets have in common is looked for.
const LINES: usize = 40;

impl<'a> Solids<'a> {
    fn new(standing: &'a [SceneAsset]) -> Solids<'a> {
        let bounds: Vec<_> = standing.iter().map(SceneAsset::bounds).collect();
        let mut places = Grid::new(16.0);
        for (place, [low, high]) in bounds.iter().enumerate() {
            places.insert([low[0], low[1]], [high[0], high[1]], place);
        }
        Solids {
            standing,
            bounds,
            places,
            solids: standing.iter().map(|_| OnceCell::new()).collect(),
            known: RefCell::default(),
        }
    }

    fn solid(&self, place: usize) -> &Solid {
        self.solids[place].get_or_init(|| {
            let mesh = self.standing[place].mesh();
            Solid {
                surface: Measure::new(&mesh.positions, &mesh.triangles),
                squares: Squares::default(),
                mesh,
            }
        })
    }

    /// The other asset one stands in, the one it has the thickest part in common with. Not
    /// one it is joined to, which it may well be let into, or that is drawn for the same
    /// element, of which the two are parts.
    fn overlap(&self, place: usize, rests: &Rests, limits: &Limits) -> Option<Measured> {
        let own = &self.standing[place].asset;
        let [low, high] = self.bounds[place];
        let near = self.places.covering([low[0], low[1]], [high[0], high[1]]);
        let mut near: Vec<usize> = near.copied().filter(|&other| other != place).collect();
        near.sort_unstable();
        near.dedup();
        near.retain(|&other| {
            let [its_low, its_high] = self.bounds[other];
            (0..3).all(|axis| its_low[axis] < high[axis] && its_high[axis] > low[axis])
        });
        let on = rests.on(own);
        let shared = near.into_iter().filter_map(|other| {
            let asset = &self.standing[other].asset;
            if on.contains(&asset.id)
                || rests.on(asset).contains(&own.id)
                || own
                    .elements
                    .iter()
                    .any(|held| asset.elements.contains(held))
            {
                return None;
            }
            // The same whichever of the two is asked.
            let pair = (place.min(other), place.max(other));
            let known = self.known.borrow().get(&pair).copied();
            let (thick, at) = known.unwrap_or_else(|| {
                let shared = self.shared(pair.0, pair.1);
                self.known.borrow_mut().insert(pair, shared);
                shared
            })?;
            let fault = Fault::Overlap;
            let with = asset.id.as_str();
            (thick > limits.overlap).then(|| Measured::new(fault, thick, limits.overlap, at, with))
        });
        shared.max_by(|a, b| a.value.total_cmp(&b.value))
    }

    /// How thick what is inside both of two assets is, where it is thickest.
    fn shared(&self, first: usize, second: usize) -> Shared {
        let (a, b) = (self.bounds[first], self.bounds[second]);
        let low = [0, 1, 2].map(|axis: usize| a[0][axis].max(b[0][axis]));
        let high = [0, 1, 2].map(|axis: usize| a[1][axis].min(b[1][axis]));
        let (first, second) = (self.solid(first), self.solid(second));
        // A little off the middles, which is where a model has its edges.
        let along = |axis: usize, line: usize| {
            let part = (line as f64 + 0.5137) / LINES as f64;
            low[axis] + (high[axis] - low[axis]) * part
        };
        let lines = (0..LINES).flat_map(|i| (0..LINES).map(move |j| (i, j)));
        let mut thickest: Shared = None;
        for (i, j) in lines {
            let at = [along(0, i), along(1, j)];
            let theirs = second.inside(at);
            if theirs.is_empty() {
                continue;
            }
            for (from, to) in first.inside(at) {
                for &(bottom, top) in &theirs {
                    let (bottom, top) = (from.max(bottom), to.min(top));
                    let least = thickest.map_or(0.0, |held| held.0);
                    if top - bottom <= least {
                        continue;
                    }
                    // Twice as far as the middle of it is from the outside of either.
                    let middle = Point3::new(at[0], at[1], (bottom + top) / 2.0);
                    let off = |solid: &Solid| {
                        let nearest = solid.surface.nearest(middle);
                        nearest.map_or(0.0, |held| held.distance)
                    };
                    let thick = 2.0 * off(first).min(off(second));
                    if thick > least {
                        thickest = Some((thick, middle));
                    }
                }
            }
        }
        thickest
    }
}

impl Solid {
    /// From how high to how high an upright line is inside it. Nothing where that cannot be
    /// said, because it comes in and does not go out: a sheet has no inside.
    fn inside(&self, at: [f64; 2]) -> Vec<(f64, f64)> {
        let crossed = self.squares.under(&self.mesh, at).filter_map(|corners| {
            let height = height_in(corners, at)?;
            Some((height, area(corners.map(plan)) < 0.0))
        });
        let mut crossed: Vec<(f64, bool)> = crossed.collect();
        crossed.sort_by(|a, b| a.0.total_cmp(&b.0));
        // From below, a face that looks down is where it comes in; the other way round in a
        // model that is turned inside out. One solid may stand in another of the same model.
        let mut out = Vec::new();
        let (mut deep, mut from) = (0, 0.0);
        for (height, down) in crossed {
            let was = deep;
            deep += if down { 1 } else { -1 };
            if was == 0 {
                from = height;
            } else if deep == 0 {
                out.push((from, height));
            }
        }
        if deep != 0 {
            out.clear();
        }
        out
    }
}

/// The lowest of some faces over a carriageway, when that is not clear of it.
fn clear(faces: &[[Point3; 3]], drawn: &Ground, limits: &Limits) -> Option<Measured> {
    let bounds = bounds_of(faces.iter().flatten().copied());
    // A bridge's own road is a carriageway to what stands on it; `at` takes the nearest.
    let road = JoinTarget::Road;
    let near = drawn.within(bounds, limits.clearance, &road).into_iter();
    let carriageways: Vec<_> = near
        .filter(|entry| entry.class == SemanticClass::Road)
        .map(|entry| entry.bounds)
        .collect();
    let over_one = |face: &&[Point3; 3]| {
        let mut over = carriageways.iter();
        over.any(|&about| touches(**face, about, limits.clearance))
    };
    let mut lowest: Option<(f64, Point3, &str)> = None;
    for &[a, b, c] in faces.iter().filter(over_one) {
        pointcloud::triangle(a, b, c, APART, |point| {
            // Of kerb and carriageway over one place it is the nearer that counts.
            let Some(footing) = drawn.at(plan(point), point.z, &road) else {
                return;
            };
            let over = point.z - footing.height;
            let least = lowest.as_ref().is_none_or(|held| over < held.0);
            if footing.mesh.class == SemanticClass::Road && over > 0.02 && least {
                lowest = Some((over, point, &footing.mesh.id));
            }
        });
    }
    let (over, at, with) = lowest.filter(|held| held.0 < limits.clearance)?;
    let fault = Fault::RoadIntrusion;
    Some(Measured::new(fault, over, limits.clearance, at, with))
}
