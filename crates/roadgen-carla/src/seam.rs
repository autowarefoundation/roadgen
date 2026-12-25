//! What is made between two edges, and what is cut off along a surface: the geometry
//! [`crate::integration`] joins models by. All of it makes meshes of its own or answers
//! with one, and changes none it is given.

use std::collections::HashMap;

use roadgen_core::geometry::{Point3, Vector3};

use crate::integration::plan;
use crate::measure::Measure;
use crate::mesh::{self, Corner, Mesh};
use crate::tags::Role;

/// Two places this near are one, metres.
const SAME: f64 = 1e-6;

/// The edges only one of some triangles has, each the way that triangle goes round.
/// Corners at one place are one corner, whichever mesh they are of, so the seam between
/// two tiles is no edge.
pub fn open_edges(triangles: impl Iterator<Item = [Point3; 3]>) -> Vec<[Point3; 2]> {
    let mut held: HashMap<[[i64; 3]; 2], (usize, [Point3; 2])> = HashMap::new();
    let place = |point: Point3| point.as_array().map(|m| (m * 1e4).round() as i64);
    let mut order = Vec::new();
    for corners in triangles {
        for side in 0..3 {
            let edge = [corners[side], corners[(side + 1) % 3]];
            let mut key = edge.map(place);
            key.sort_unstable();
            if key[0] == key[1] {
                continue;
            }
            let entry = held.entry(key).or_insert_with(|| {
                order.push(key);
                (0, edge)
            });
            entry.0 += 1;
        }
    }
    let alone = order.into_iter().filter_map(|key| match held[&key] {
        (1, edge) => Some(edge),
        _ => None,
    });
    alone.collect()
}

/// Carries edges straight down to a surface, those of which both ends are within `reach`
/// over it. `across` says where in plan the surface's own edges cross a line, as parts of
/// the way along it, and `height` how high it is at a place; what is made has a vertex at
/// each of the first, so that it follows the surface without a crack.
///
/// An empty mesh is edges that are there already, and `None` that there is none to carry.
pub fn skirt(
    edges: impl Iterator<Item = [Point3; 2]>,
    reach: f64,
    across: impl Fn([f64; 2], [f64; 2]) -> Vec<f64>,
    height: impl Fn([f64; 2]) -> Option<f64>,
) -> Option<Mesh> {
    let mut mesh = Mesh::new("", Role::Structure, 0);
    let mut found = false;
    for [a, b] in edges {
        // An upright edge has nothing under it but itself.
        if a.horizontal_distance_to(b) < SAME {
            continue;
        }
        let over = |point: Point3| height(plan(point)).map(|ground| point.z - ground);
        let (Some(from), Some(to)) = (over(a), over(b)) else {
            continue;
        };
        if from.max(to) > reach {
            continue;
        }
        found = true;
        let mut along = across(plan(a), plan(b));
        along.insert(0, 0.0);
        along.push(1.0);
        let ends = along.iter().map(|&t| {
            let top = a.lerp(b, t);
            // Where it is in the ground already it goes no further.
            let bottom = height(plan(top)).map_or(top.z, |ground| ground.min(top.z));
            (top, Point3::new(top.x, top.y, bottom))
        });
        let ends: Vec<(Point3, Point3)> = ends.collect();
        for pair in ends.windows(2) {
            let [(a, under_a), (b, under_b)] = [pair[0], pair[1]];
            quad(&mut mesh, [b, a, under_a, under_b]);
        }
    }
    found.then_some(mesh)
}

/// Joins edges to other edges, each to the nearest of them where both its ends are within
/// `reach`. Returns how far the nearest is and what was made — empty where they meet
/// already, `None` where nothing is in reach — or `None` when there are not both.
pub fn strip(edges: &[[Point3; 2]], to: &[[Point3; 2]], reach: f64) -> Option<(f64, Option<Mesh>)> {
    // An edge is a triangle that is a line, which is as near as that is.
    let positions: Vec<Point3> = to.iter().flatten().copied().collect();
    let lines: Vec<[u32; 3]> = (0..to.len() as u32)
        .map(|edge| [edge * 2, edge * 2 + 1, edge * 2 + 1])
        .collect();
    let lines = Measure::new(&positions, &lines);
    let mut least = f64::INFINITY;
    let mut mesh = Mesh::new("", Role::Structure, 0);
    let mut found = false;
    for &[a, b] in edges {
        let (from, until) = (lines.nearest(a)?, lines.nearest(b)?);
        let far = from.distance.max(until.distance);
        // Both ends to one place is an edge that leads away from it.
        if from.point.distance_to(until.point) < SAME {
            continue;
        }
        least = least.min(far);
        if far <= reach {
            found = true;
            quad(&mut mesh, [b, a, from.point, until.point]);
        }
    }
    least.is_finite().then(|| (least, found.then_some(mesh)))
}

/// A four-cornered face as two triangles, less whichever of them has no area.
fn quad(mesh: &mut Mesh, corners: [Point3; 4]) {
    let [a, b, c, d] = corners;
    let area = |a: Point3, b: Point3, c: Point3| (b - a).cross(c - a).norm();
    let kept: Vec<[u32; 3]> = [([0, 1, 2], area(a, b, c)), ([0, 2, 3], area(a, c, d))]
        .into_iter()
        .filter(|&(_, area)| area > 1e-9)
        .map(|(triangle, _)| triangle)
        .collect();
    if !kept.is_empty() {
        mesh.sheet(&corners, &kept, 0);
    }
}

/// A closed line, to be asked for the place some part of the way round it.
struct Ring<'a> {
    corners: &'a [Point3],
    /// How far round each corner is, as a part of the whole, and 1 at the end.
    along: Vec<f64>,
}

impl Ring<'_> {
    fn new(corners: &[Point3]) -> Option<Ring<'_>> {
        let count = corners.len();
        let mut far = vec![0.0];
        for index in 0..count {
            let long = corners[index].distance_to(corners[(index + 1) % count]);
            far.push(far[index] + long);
        }
        let whole = far[count];
        (count >= 3 && whole > SAME).then(|| Ring {
            corners,
            along: far.into_iter().map(|at| at / whole).collect(),
        })
    }

    fn at(&self, part: f64) -> Point3 {
        let part = part.rem_euclid(1.0);
        let after = self.along.partition_point(|&at| at <= part);
        let index = after.clamp(1, self.corners.len()) - 1;
        let (from, to) = (self.along[index], self.along[index + 1]);
        let next = self.corners[(index + 1) % self.corners.len()];
        self.corners[index].lerp(next, (part - from) / (to - from).max(1e-12))
    }

    fn middle(&self) -> Point3 {
        let sum = self
            .corners
            .iter()
            .fold(Vector3::new(0.0, 0.0, 0.0), |sum, at| sum + at.to_vector());
        Point3::ORIGIN + sum * (1.0 / self.corners.len() as f64)
    }
}

/// The sides of a solid whose ends are two closed lines, seen from outside. The second is
/// begun where, and gone round the way, that twists it least.
pub fn between(first: &[Point3], second: &[Point3]) -> Option<Mesh> {
    const LOOKS: usize = 24;
    let (one, other) = (Ring::new(first)?, Ring::new(second)?);
    let (here, there) = (one.middle(), other.middle());
    let twist = |begin: f64, way: f64| -> f64 {
        (0..LOOKS)
            .map(|look| look as f64 / LOOKS as f64)
            .map(|t| ((one.at(t) - here) - (other.at(begin + way * t) - there)).norm())
            .sum()
    };
    let starts = other.along[..second.len()].iter();
    let (begin, way) = starts
        .flat_map(|&begin| [(begin, 1.0), (begin, -1.0)])
        .min_by(|a, b| twist(a.0, a.1).total_cmp(&twist(b.0, b.1)))?;
    // A vertex at every corner of either.
    let own = one.along.iter().copied();
    let others = other
        .along
        .iter()
        .map(|at| ((at - begin) * way).rem_euclid(1.0));
    let mut along: Vec<f64> = own.chain(others).collect();
    along.sort_by(f64::total_cmp);
    along.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    // The end is the beginning again.
    if let Some(last) = along.last_mut().filter(|last| **last > 1.0 - 1e-9) {
        *last = 1.0;
    }
    let mut mesh = Mesh::new("", Role::Structure, 0);
    let mut outward = 0.0;
    for pair in along.windows(2) {
        let [a, b] = [one.at(pair[0]), one.at(pair[1])];
        let [d, c] = [pair[0], pair[1]].map(|t| other.at(begin + way * t));
        quad(&mut mesh, [a, b, c, d]);
        let from = here.lerp(there, 0.5);
        let centre = a.lerp(c, 0.5).lerp(b.lerp(d, 0.5), 0.5);
        outward += (c - a).cross(d - b).dot(centre - from);
    }
    if outward < 0.0 {
        for triangle in &mut mesh.triangles {
            triangle.swap(1, 2);
        }
    }
    Some(mesh)
}

/// What of a mesh is above: `height` says by how much a place is, and what it says of a
/// triangle's corners is taken to hold evenly between them. A triangle that is partly
/// below is cut along the line, each piece with the material, the element and the texture
/// of the whole. `None` when all of it is above.
pub fn trimmed(mesh: &Mesh, height: impl Fn(Point3) -> f64) -> Option<Mesh> {
    let heights: Vec<f64> = mesh.positions.iter().map(|&point| height(point)).collect();
    let over = |triangle: &[u32; 3]| triangle.map(|corner| heights[corner as usize] >= -SAME);
    let (mut whole, mut split) = (Vec::new(), Vec::new());
    for (index, triangle) in mesh.triangles.iter().enumerate() {
        match over(triangle) {
            [true, true, true] => whole.push(index),
            [false, false, false] => {}
            _ => split.push(index),
        }
    }
    if whole.len() == mesh.triangles.len() {
        return None;
    }
    let mut out = mesh.of_triangles(&whole);
    for index in split {
        let corners = mesh.triangles[index].map(|corner| corner as usize);
        let corner = |at: usize| (mesh.positions[at], mesh.uvs[at]);
        let mut kept: Vec<Corner> = Vec::new();
        for side in 0..3 {
            let (here, next) = (corners[side], corners[(side + 1) % 3]);
            let (p, q) = (heights[here], heights[next]);
            if p >= 0.0 {
                kept.push(corner(here));
            }
            if (p >= 0.0) != (q >= 0.0) {
                kept.push(mesh::between(corner(here), corner(next), p / (p - q)));
            }
        }
        out.piece(mesh, index, &kept);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(size: f64, at: Point3) -> Vec<Point3> {
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
            .map(|[x, y]| at + Vector3::new(x * size, y * size, 0.0))
            .to_vec()
    }

    fn area(mesh: &Mesh) -> f64 {
        let corners = |t: &[u32; 3]| t.map(|at| mesh.positions[at as usize]);
        let double = mesh.triangles.iter().map(|t| {
            let [a, b, c] = corners(t);
            (b - a).cross(c - a).norm()
        });
        double.sum::<f64>() / 2.0
    }

    #[test]
    fn a_solid_between_two_squares_is_not_twisted_however_they_are_gone_round() {
        let low = square(1.0, Point3::ORIGIN);
        let mut high = square(1.0, Point3::new(0.0, 0.0, 2.0));
        for turn in 0..8 {
            high.rotate_left(1);
            if turn == 4 {
                high.reverse();
            }
            let mesh = between(&low, &high).unwrap();
            assert!((area(&mesh) - 8.0).abs() < 1e-9, "{}", area(&mesh));
            for triangle in &mesh.triangles {
                let [a, b, c] = triangle.map(|at| mesh.positions[at as usize]);
                let out = a.lerp(b, 0.5) - Point3::new(0.5, 0.5, 1.0);
                assert!((b - a).cross(c - a).dot(out) > 0.0);
            }
        }
    }

    #[test]
    fn what_is_below_is_cut_off_along_the_line() {
        let mut mesh = Mesh::new("t", Role::Structure, 0);
        let corners = [[0.0, 0.0], [2.0, 0.0], [2.0, 3.0], [0.0, 3.0]];
        let corners = corners.map(|[x, z]| Point3::new(x, 0.0, z));
        mesh.sheet(&corners, &[[0, 1, 2], [0, 2, 3]], 0);
        let cut = trimmed(&mesh, |at| at.z - 1.0 - at.x * 0.5).unwrap();
        assert!((area(&cut) - 3.0).abs() < 1e-9);
        assert_eq!(cut.slots.len(), cut.triangles.len());
        assert!(trimmed(&mesh, |at| at.z).is_none());
    }

    #[test]
    fn two_sheets_that_share_a_side_are_open_everywhere_else() {
        let sheet = |x: f64| {
            let mut mesh = Mesh::new("t", Role::Structure, 0);
            let corners = square(1.0, Point3::new(x, 0.0, 0.0));
            mesh.sheet(&corners, &[[0, 1, 2], [0, 2, 3]], 0);
            mesh
        };
        let (one, other, far) = (sheet(0.0), sheet(1.0), sheet(1.4));
        let edges = |mesh: &Mesh| open_edges(mesh.faces());
        assert_eq!(open_edges(one.faces().chain(other.faces())).len(), 6);
        let (gap, made) = strip(&edges(&one), &edges(&far), 0.5).unwrap();
        assert!((gap - 0.4).abs() < 1e-9);
        assert!((area(&made.unwrap()) - 0.4).abs() < 1e-9);
        let (_, made) = strip(&edges(&one), &edges(&far), 0.3).unwrap();
        assert!(made.is_none());
    }
}
