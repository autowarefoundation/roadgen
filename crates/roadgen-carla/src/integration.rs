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

use std::collections::HashMap;
use std::sync::Arc;

use roadgen_core::asset::{Asset, Attachment, JoinMode, JoinTarget, Placement};
use roadgen_core::geometry::Point3;
use roadgen_core::semantics::SemanticClass;

use crate::assets::ModelMaterial;
use crate::mesh::Mesh;
use crate::scene::SceneMesh;
use crate::tags::Role;

/// The side of the squares triangles are looked up by, metres.
const CELL: f64 = 8.0;

/// The surfaces a model can stand on, to be asked how high they are.
#[derive(Debug, Default)]
pub struct Ground {
    meshes: Vec<Arc<SceneMesh>>,
    /// `(mesh, triangle)` by the squares their boxes touch.
    cells: HashMap<(i64, i64), Vec<(u32, u32)>>,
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
            .filter(|entry| JoinTarget::Ground.takes(entry.class))
            .cloned()
            .collect();
        let mut cells: HashMap<(i64, i64), Vec<(u32, u32)>> = HashMap::new();
        for (index, entry) in meshes.iter().enumerate() {
            for (number, triangle) in entry.mesh.triangles.iter().enumerate() {
                let corners = triangle.map(|corner| entry.mesh.positions[corner as usize]);
                // A kerb's face is no place to stand.
                if area(corners.map(plan)).abs() < 1e-12 {
                    continue;
                }
                let (low, high) = bounds(corners.map(plan));
                for x in cell(low[0])..=cell(high[0]) {
                    for y in cell(low[1])..=cell(high[1]) {
                        let held = cells.entry((x, y)).or_default();
                        held.push((index as u32, number as u32));
                    }
                }
            }
        }
        Ground { meshes, cells }
    }

    /// The ground at `at`: of the surfaces over that spot, the one nearest `near` in
    /// height, which is what tells a bridge's deck from the road under it.
    pub fn at(&self, at: [f64; 2], near: f64, target: JoinTarget) -> Option<Footing<'_>> {
        let mut best: Option<Footing> = None;
        let held = self.cells.get(&(cell(at[0]), cell(at[1])))?;
        for &(index, number) in held {
            let entry = &self.meshes[index as usize];
            if !target.takes(entry.class) {
                continue;
            }
            let corners = entry.mesh.triangles[number as usize]
                .map(|corner| entry.mesh.positions[corner as usize]);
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

fn plan(point: Point3) -> [f64; 2] {
    [point.x, point.y]
}

fn cell(value: f64) -> i64 {
    (value / CELL).floor() as i64
}

/// Twice the area of a triangle in plan, more than nothing when it goes anticlockwise.
fn area([a, b, c]: [[f64; 2]; 3]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn bounds<const N: usize>(points: [[f64; 2]; N]) -> ([f64; 2], [f64; 2]) {
    let mut out = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for point in points {
        for (axis, at) in point.into_iter().enumerate() {
            out.0[axis] = out.0[axis].min(at);
            out.1[axis] = out.1[axis].max(at);
        }
    }
    out
}

/// The convex hull of points in plan, anticlockwise.
pub fn hull(points: impl IntoIterator<Item = [f64; 2]>) -> Vec<[f64; 2]> {
    let mut points: Vec<[f64; 2]> = points.into_iter().collect();
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    if points.len() < 3 {
        return points;
    }
    let half = |points: &mut dyn Iterator<Item = &[f64; 2]>| {
        let mut out: Vec<[f64; 2]> = Vec::new();
        for &point in points {
            while out.len() >= 2 && area([out[out.len() - 2], out[out.len() - 1], point]) <= 1e-12 {
                out.pop();
            }
            out.push(point);
        }
        out.pop();
        out
    };
    let mut out = half(&mut points.iter());
    out.extend(half(&mut points.iter().rev()));
    out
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

/// What joining an asset to the ground came to.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Contact {
    /// How far the asset's anchor was above the ground before anything was done;
    /// below it when less than nothing. `None` where there is no ground.
    pub gap: Option<f64>,
    /// The identifiers of the scene's meshes the join was worked out from.
    pub grounds: Vec<String>,
}

/// A mesh made where an asset meets the ground.
#[derive(Debug, Clone, PartialEq)]
pub struct Join {
    /// In the map's frame, its one material `paint`.
    pub mesh: Mesh,
    pub paint: ModelMaterial,
    /// The plan outline of the ground that is to be taken away, if any is.
    pub hole: Vec<[f64; 2]>,
}

/// An asset joined: where it stands now, and what was made.
#[derive(Debug, Clone, PartialEq)]
pub struct Joined {
    pub placement: Placement,
    /// The asset's own mesh in the map's frame where it is not the model moved by
    /// `placement`: a draped one.
    pub draped: Option<Mesh>,
    pub join: Option<Join>,
    pub contact: Contact,
}

/// The lowest part of a model: every vertex within a twentieth of its height, and no
/// more than ten centimetres, of the lowest.
fn foot(model: &Mesh) -> (f64, Vec<[f64; 2]>) {
    let heights = || model.positions.iter().map(|point| point.z);
    let low = heights().fold(f64::INFINITY, f64::min);
    let high = heights().fold(f64::NEG_INFINITY, f64::max);
    let up_to = low + ((high - low) * 0.05).min(0.1);
    let points = model.positions.iter().filter(|point| point.z <= up_to);
    (low, hull(points.map(|&point| plan(point))))
}

fn middle(outline: &[[f64; 2]]) -> [f64; 2] {
    let count = outline.len().max(1) as f64;
    let sum = |axis: usize| outline.iter().map(|point| point[axis]).sum::<f64>();
    [sum(0) / count, sum(1) / count]
}

/// Joins an asset to the ground as its attachment says. One with none, or with no
/// ground under it, stays as it was placed.
pub fn join(asset: &Asset, model: &Mesh, paints: &[ModelMaterial], ground: &Ground) -> Joined {
    let placement = asset.placement;
    let mut out = Joined {
        placement,
        draped: None,
        join: None,
        contact: Contact::default(),
    };
    let plain = Attachment::new(JoinMode::Snap);
    let attachment = asset.attachment.as_ref().unwrap_or(&plain);
    let (low, under) = foot(model);
    let outline = match attachment.outline.is_empty() {
        true => under,
        false => attachment.outline.clone(),
    };
    let anchor = attachment.anchor.unwrap_or_else(|| {
        let [x, y] = middle(&outline);
        Point3::new(x, y, low)
    });
    let at = placement.apply(anchor);
    let target = attachment.target;
    let Some(footing) = ground.at(plan(at), at.z, target) else {
        return out;
    };
    let gap = at.z - footing.height;
    out.contact.gap = Some(gap);
    let mut touch = |footing: &Footing| {
        if !out.contact.grounds.contains(&footing.mesh.id) {
            out.contact.grounds.push(footing.mesh.id.clone());
        }
    };
    touch(&footing);
    if asset.attachment.is_none() {
        return out;
    }
    let within = gap.abs() <= attachment.tolerance;
    // The outline where it stands, anticlockwise whichever way it was given.
    let mut stood: Vec<[f64; 2]> = outline
        .iter()
        .map(|&[x, y]| plan(placement.apply(Point3::new(x, y, anchor.z))))
        .collect();
    if signed(&stood) < 0.0 {
        stood.reverse();
    }
    // The ground under a place, or at the anchor where there is none.
    let mut under = |place: [f64; 2]| match ground.at(place, at.z, target) {
        Some(footing) => {
            touch(&footing);
            footing.height
        }
        None => footing.height,
    };
    match attachment.mode {
        JoinMode::Snap => {
            if !within {
                out.placement.position.z -= gap;
            }
        }
        JoinMode::Drape => {
            let mut mesh = model.clone();
            for point in &mut mesh.positions {
                let there = placement.apply(*point);
                let rise = under(plan(there)) - at.z;
                *point = Point3::new(there.x, there.y, there.z + rise);
            }
            out.draped = Some(mesh);
        }
        JoinMode::Extend | JoinMode::Foundation if stood.len() >= 3 => {
            let founded = attachment.mode == JoinMode::Foundation;
            let ring = match founded {
                true => widened(&stood, attachment.width),
                false => stood,
            };
            let bottoms: Vec<f64> = ring.iter().map(|&place| under(place)).collect();
            let lowest = bottoms.iter().copied().fold(f64::INFINITY, f64::min);
            // A foot already in the ground has nothing to be carried on to.
            if at.z - lowest <= attachment.tolerance {
                return out;
            }
            let bottoms = bottoms.into_iter().map(|z| z.min(at.z) - attachment.depth);
            let bottom: Vec<Point3> = ring
                .iter()
                .zip(bottoms)
                .map(|(&[x, y], z)| Point3::new(x, y, z))
                .collect();
            let top: Vec<Point3> = ring.iter().map(|&[x, y]| Point3::new(x, y, at.z)).collect();
            let mut mesh = Mesh::new(String::new(), Role::Structure, 0);
            sides(&mut mesh, &bottom, &top);
            for corners in ears(&ring) {
                mesh.face(&corners.map(|index| top[index]), 0);
            }
            let paint = match founded {
                true => ModelMaterial {
                    name: "Foundation".into(),
                    color: [0.42, 0.41, 0.39],
                    roughness: 0.9,
                    image: None,
                },
                false => own_paint(model, paints, low),
            };
            out.join = Some(made(asset, attachment, mesh, paint, &ring));
        }
        JoinMode::Blend if stood.len() >= 3 && !within => {
            let outer = widened(&stood, attachment.width);
            let mesh = apron(&stood, &outer, at.z, ground, target, &mut under);
            let class = footing.mesh;
            let slot = class.mesh.materials.first().copied().unwrap_or(0);
            let material = &crate::materials::MATERIALS[slot];
            let paint = ModelMaterial {
                name: "Apron".into(),
                color: material.color,
                roughness: material.roughness,
                image: None,
            };
            out.join = Some(made(asset, attachment, mesh, paint, &outer));
        }
        _ => {}
    }
    out
}

fn made(
    asset: &Asset,
    attachment: &Attachment,
    mut mesh: Mesh,
    mut paint: ModelMaterial,
    hole: &[[f64; 2]],
) -> Join {
    mesh.name = format!("join/{}", asset.id);
    for element in &asset.elements {
        mesh.also(element);
    }
    if let [element] = &asset.elements[..] {
        mesh.belongs_to(element);
    }
    if let Some(color) = attachment.color {
        paint.color = color;
    }
    Join {
        mesh,
        paint,
        hole: match attachment.cut {
            true => hole.to_vec(),
            false => Vec::new(),
        },
    }
}

/// The colour of the model at its foot, for what carries the foot on.
fn own_paint(model: &Mesh, paints: &[ModelMaterial], low: f64) -> ModelMaterial {
    let lowest = |triangle: &[u32; 3]| {
        let corners = triangle.map(|corner| model.positions[corner as usize].z);
        corners.into_iter().fold(f64::INFINITY, f64::min) - low
    };
    let slot = model
        .triangles
        .iter()
        .zip(&model.slots)
        .min_by(|a, b| lowest(a.0).total_cmp(&lowest(b.0)))
        .map_or(0, |(_, &slot)| slot);
    let mut paint = paints[model.materials[slot]].clone();
    paint.image = None;
    paint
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
    target: JoinTarget,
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
    fn crossings(&self, from: [f64; 2], to: [f64; 2], target: JoinTarget) -> Vec<f64> {
        let (low, high) = bounds([from, to]);
        let mut out: Vec<f64> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for x in cell(low[0])..=cell(high[0]) {
            for y in cell(low[1])..=cell(high[1]) {
                for &(index, number) in self.cells.get(&(x, y)).into_iter().flatten() {
                    let entry = &self.meshes[index as usize];
                    if !target.takes(entry.class) || !seen.insert((index, number)) {
                        continue;
                    }
                    let corners = entry.mesh.triangles[number as usize]
                        .map(|corner| plan(entry.mesh.positions[corner as usize]));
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
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for &point in outline {
        (low, high) = bounds([low, high, point]);
    }
    let mut changed = false;
    let mut whole = Vec::new();
    // Each piece: its corners with their texture coordinates, and the triangle it is
    // of.
    type Corner = (Point3, [f64; 2]);
    let mut split: Vec<(usize, Vec<Corner>)> = Vec::new();
    for (index, triangle) in mesh.triangles.iter().enumerate() {
        let corners: [Corner; 3] =
            triangle.map(|at| (mesh.positions[at as usize], mesh.uvs[at as usize]));
        let (from, to) = bounds(corners.map(|corner| plan(corner.0)));
        let apart = (0..2).any(|axis| to[axis] <= low[axis] || from[axis] >= high[axis])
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
        let base = out.positions.len() as u32;
        for (point, uv) in &polygon {
            out.positions.push(*point);
            out.uvs.push(*uv);
        }
        for k in 1..polygon.len() as u32 - 1 {
            out.triangles.push([base, base + k, base + k + 1]);
            out.slots.push(mesh.slots[index]);
            out.owners.push(mesh.owners[index]);
            out.parts.push(mesh.parts[index]);
        }
    }
    *mesh = out;
    true
}

/// A convex polygon less a triangle, in plan: the pieces outside it, and whether any
/// of the polygon was inside.
#[allow(clippy::type_complexity)]
fn subtract(
    polygon: &[(Point3, [f64; 2])],
    piece: &[[f64; 2]; 3],
) -> (Vec<Vec<(Point3, [f64; 2])>>, bool) {
    let mut outside = Vec::new();
    let mut rest = polygon.to_vec();
    for side in 0..3 {
        let (a, b) = (piece[side], piece[(side + 1) % 3]);
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        let from = |corner: &(Point3, [f64; 2])| area([a, b, plan(corner.0)]) / length;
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
                let t = p / (p - q);
                let between = (
                    here.0.lerp(next.0, t),
                    [0, 1].map(|axis| here.1[axis] + (next.1[axis] - here.1[axis]) * t),
                );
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
fn extent(polygon: &[(Point3, [f64; 2])]) -> f64 {
    if polygon.len() < 3 {
        return 0.0;
    }
    let corners: Vec<[f64; 2]> = polygon.iter().map(|corner| plan(corner.0)).collect();
    signed(&corners).abs()
}

/// Whether a class of surface is cut by a join to `target`.
pub fn cuts(target: JoinTarget, class: SemanticClass) -> bool {
    target.takes(class) || (target != JoinTarget::Terrain && class == SemanticClass::RoadMarking)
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
            let footing = ground.at(at, 0.0, JoinTarget::Ground).unwrap();
            assert!((footing.height - at[0] * 0.1).abs() < 1e-12);
        }
        assert!(ground.at([21.0, 1.0], 0.0, JoinTarget::Ground).is_none());
        assert!(ground.at([5.0, 1.0], 0.0, JoinTarget::Road).is_none());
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
        let mut under = |at: [f64; 2]| ground.at(at, 0.0, JoinTarget::Ground).unwrap().height;
        let made = apron(&inner, &outer, 2.0, &ground, JoinTarget::Ground, &mut under);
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
