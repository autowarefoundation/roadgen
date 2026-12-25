//! Fewer triangles for what is far away.
//!
//! Edges are collapsed one after another, the one that moves the surface least first,
//! after Garland and Heckbert: each vertex knows the planes of the triangles that were
//! round it, and what it costs to have it elsewhere is how far that is from them. A vertex
//! only ever goes to where another is, so that every one that is left was there before and
//! what is not touched is the same to the bit.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use roadgen_core::geometry::{Point3, Vector3};

use crate::mesh::Mesh;

/// How far a mesh may be brought down.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aim {
    /// It is enough when there are no more triangles than this.
    pub triangles: usize,
    /// How far, in metres, the surface may come to be from where it was. It is the mean
    /// over what was round each vertex, and not the most it is anywhere.
    pub error: f64,
    /// Whether the open edges stay as they are, corner by corner: what is beside them is
    /// another mesh, which may not be brought down as far.
    pub edges: bool,
}

/// How far a surface is from planes, by the square: a symmetric matrix, as its ten
/// numbers, and the weight of all of them.
#[derive(Debug, Clone, Copy, Default)]
struct Planes([f64; 10], f64);

impl Planes {
    fn of(normal: Vector3, at: Vector3, weight: f64) -> Planes {
        let (a, b, c) = (normal.x, normal.y, normal.z);
        let d = -normal.dot(at);
        let held = [
            a * a,
            a * b,
            a * c,
            a * d,
            b * b,
            b * c,
            b * d,
            c * c,
            c * d,
            d * d,
        ];
        Planes(held.map(|value| value * weight), weight)
    }

    fn and(mut self, other: &Planes) -> Planes {
        for (held, more) in self.0.iter_mut().zip(&other.0) {
            *held += more;
        }
        self.1 += other.1;
        self
    }

    /// The mean of the squares of how far a point is from each.
    fn from(&self, p: Vector3) -> f64 {
        let [aa, ab, ac, ad, bb, bc, bd, cc, cd, dd] = self.0;
        let (x, y, z) = (p.x, p.y, p.z);
        let sum = aa * x * x
            + bb * y * y
            + cc * z * z
            + dd
            + 2.0 * (ab * x * y + ac * x * z + ad * x + bc * y * z + bd * y + cd * z);
        match self.1 > 0.0 {
            true => sum.max(0.0) / self.1,
            false => 0.0,
        }
    }
}

/// An edge to be collapsed: `from` goes to where `to` is.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Step {
    cost: f64,
    from: u32,
    to: u32,
    /// How often each had changed when the cost was worked out.
    at: [u32; 2],
}

impl Eq for Step {}

impl Ord for Step {
    /// The cheapest is the greatest, which is what the heap gives; of two that cost the
    /// same always the same one.
    fn cmp(&self, other: &Step) -> Ordering {
        let key = |step: &Step| (step.from, step.to, step.at);
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| key(other).cmp(&key(self)))
    }
}

impl PartialOrd for Step {
    fn partial_cmp(&self, other: &Step) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct Work {
    /// The mesh, its vertices as they are and any added since.
    mesh: Mesh,
    /// Where each of its vertices is: an index into `places`.
    place: Vec<u32>,
    /// About the first of them, so that the squares of what is far from the origin keep
    /// their digits.
    places: Vec<Vector3>,
    planes: Vec<Planes>,
    /// The triangles at each place.
    round: Vec<Vec<u32>>,
    gone: Vec<bool>,
    changed: Vec<u32>,
    /// Places on an edge that is open or between two materials or elements, which only
    /// ever move along it.
    edge: Vec<bool>,
    fixed: Vec<bool>,
    /// The square of how far the surface may come to be from where it was.
    limit: f64,
}

/// The mesh with no more triangles than `aim` wants, or as few as it lets it have.
pub fn simplify(mesh: &Mesh, aim: Aim) -> Mesh {
    if mesh.triangles.len() <= aim.triangles {
        return mesh.clone();
    }
    let mut work = Work::new(mesh, aim);
    let mut left = work.gone.iter().filter(|gone| !**gone).count();
    let mut steps = BinaryHeap::new();
    for place in 0..work.places.len() as u32 {
        for other in work.beside(place) {
            steps.extend(work.step(place, other));
        }
    }
    while left > aim.triangles {
        let Some(step) = steps.pop() else { break };
        let now = [step.from, step.to].map(|place| work.changed[place as usize]);
        if step.at != now || !work.allows(step.from, step.to) {
            continue;
        }
        left -= work.collapse(step.from, step.to);
        for other in work.beside(step.to) {
            steps.extend(work.step(step.to, other));
            steps.extend(work.step(other, step.to));
        }
    }
    let kept: Vec<usize> = (0..work.gone.len())
        .filter(|&index| !work.gone[index])
        .collect();
    work.mesh.of_triangles(&kept)
}

impl Work {
    fn new(mesh: &Mesh, aim: Aim) -> Work {
        let mut known = HashMap::with_capacity(mesh.positions.len());
        let mut places = Vec::new();
        let origin = mesh.positions.first().copied().unwrap_or(Point3::ORIGIN);
        let place: Vec<u32> = mesh
            .positions
            .iter()
            .map(|point| {
                // A zero and a minus zero are one place.
                let key = point.as_array().map(|value| (value + 0.0).to_bits());
                *known.entry(key).or_insert_with(|| {
                    places.push(*point - origin);
                    places.len() as u32 - 1
                })
            })
            .collect();
        let count = places.len();
        let mut work = Work {
            mesh: mesh.clone(),
            place,
            places,
            planes: vec![Planes::default(); count],
            round: vec![Vec::new(); count],
            gone: vec![false; mesh.triangles.len()],
            changed: vec![0; count],
            edge: vec![false; count],
            fixed: vec![false; count],
            limit: aim.error * aim.error,
        };
        // Each edge's triangles: how many, the first, and whether they are all alike.
        let mut sides: HashMap<[u32; 2], (u32, usize, bool)> = HashMap::new();
        let kind = |index: usize| (mesh.slots[index], mesh.owners[index], mesh.parts[index]);
        for index in 0..mesh.triangles.len() {
            let corners = work.corners(index);
            let [a, b, c] = corners;
            if a == b || b == c || c == a {
                work.gone[index] = true;
                continue;
            }
            for corner in corners {
                work.round[corner as usize].push(index as u32);
            }
            let normal = work.across(corners);
            if let Ok(unit) = normal.normalize() {
                let at = work.places[a as usize];
                let planes = Planes::of(unit.get(), at, normal.norm() / 2.0);
                for corner in corners {
                    let held = &mut work.planes[corner as usize];
                    *held = held.and(&planes);
                }
            }
            for (from, to) in [(a, b), (b, c), (c, a)] {
                let side = sides.entry([from.min(to), from.max(to)]);
                let held = side.or_insert((0, index, true));
                held.0 += 1;
                held.2 &= kind(held.1) == kind(index);
            }
        }
        // In an order of their own, since what is added up in another is another number.
        let mut sides: Vec<_> = sides.into_iter().collect();
        sides.sort_unstable_by_key(|&(side, _)| side);
        for (side, (count, index, alike)) in sides {
            if count == 2 && alike {
                continue;
            }
            let [from, to] = side.map(|place| work.places[place as usize]);
            let normal = work.across(work.corners(index));
            // A plane upright on the triangle along the edge, to keep it where it is.
            let upright = (to - from).cross(normal).normalize();
            for place in side {
                let place = place as usize;
                work.edge[place] = true;
                work.fixed[place] |= aim.edges && count == 1;
                if let Ok(unit) = upright {
                    let length = (to - from).norm();
                    let planes = Planes::of(unit.get(), from, length * length);
                    work.planes[place] = work.planes[place].and(&planes);
                }
            }
        }
        work
    }

    fn corners(&self, index: usize) -> [u32; 3] {
        self.mesh.triangles[index].map(|vertex| self.place[vertex as usize])
    }

    /// A triangle's normal, twice as long as it has area.
    fn across(&self, corners: [u32; 3]) -> Vector3 {
        let [a, b, c] = corners.map(|place| self.places[place as usize]);
        (b - a).cross(c - a)
    }

    /// The places a place has an edge to, in order.
    fn beside(&self, place: u32) -> Vec<u32> {
        let mut out: Vec<u32> = self.round[place as usize]
            .iter()
            .flat_map(|&index| self.corners(index as usize))
            .filter(|&other| other != place)
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    fn step(&self, from: u32, to: u32) -> Option<Step> {
        let [f, t] = [from, to].map(|place| place as usize);
        if self.fixed[f] || (self.edge[f] && !self.edge[t]) {
            return None;
        }
        let cost = self.planes[f].and(&self.planes[t]).from(self.places[t]);
        (cost <= self.limit).then_some(Step {
            cost,
            from,
            to,
            at: [self.changed[f], self.changed[t]],
        })
    }

    /// Whether the surface is still one, the same way out, with `from` where `to` is.
    fn allows(&self, from: u32, to: u32) -> bool {
        let (mut dying, mut first, mut alike) = (0, None, true);
        for &index in &self.round[from as usize] {
            let index = index as usize;
            let corners = self.corners(index);
            if corners.contains(&to) {
                dying += 1;
                let kind = (self.mesh.slots[index], self.mesh.owners[index]);
                alike &= *first.get_or_insert(kind) == kind;
                continue;
            }
            let was = self.across(corners);
            let is = self.across(corners.map(|c| if c == from { to } else { c }));
            if is.dot(was) <= 0.2 * is.norm() * was.norm() {
                return false;
            }
        }
        // Along an edge and not from one to another across what is between them.
        if self.edge[from as usize] && dying == 2 && alike {
            return false;
        }
        // Another neighbour of both than the corners of what goes would leave two sheets
        // on one edge.
        let near = self.beside(to);
        let both = self
            .beside(from)
            .into_iter()
            .filter(|other| near.binary_search(other).is_ok())
            .count();
        dying > 0 && both <= dying
    }

    /// Moves `from` to `to`, and returns how many triangles that was the end of.
    fn collapse(&mut self, from: u32, to: u32) -> usize {
        let round = std::mem::take(&mut self.round[from as usize]);
        let (mut dying, mut point) = (0, None);
        // What each vertex there becomes: the one at `to` that it had an edge to.
        let mut becomes: HashMap<u32, u32> = HashMap::new();
        for &index in &round {
            let vertices = self.mesh.triangles[index as usize];
            let at = |place: u32| {
                vertices
                    .into_iter()
                    .find(|&v| self.place[v as usize] == place)
            };
            if let (Some(old), Some(new)) = (at(from), at(to)) {
                becomes.entry(old).or_insert(new);
                point = Some(self.mesh.positions[new as usize]);
                self.gone[index as usize] = true;
                dying += 1;
                for corner in self.corners(index as usize) {
                    if corner != from {
                        self.round[corner as usize].retain(|&held| held != index);
                    }
                }
            }
        }
        let Some(point) = point else { return 0 };
        for index in round {
            if self.gone[index as usize] {
                continue;
            }
            let vertices = self.mesh.triangles[index as usize];
            for (corner, old) in vertices.into_iter().enumerate() {
                if self.place[old as usize] != from {
                    continue;
                }
                // The others go on with a picture laid as it was on their own triangle.
                let new = match becomes.get(&old) {
                    Some(&new) => new,
                    None => {
                        let uv = self.laid(vertices, self.places[to as usize]);
                        self.mesh.positions.push(point);
                        self.mesh.uvs.push(uv);
                        self.place.push(to);
                        let new = self.place.len() as u32 - 1;
                        becomes.insert(old, new);
                        new
                    }
                };
                self.mesh.triangles[index as usize][corner] = new;
            }
            self.round[to as usize].push(index);
        }
        self.planes[to as usize] = self.planes[to as usize].and(&self.planes[from as usize]);
        self.changed[to as usize] += 1;
        self.changed[from as usize] += 1;
        dying
    }

    /// The texture coordinates of a point in the plane of a triangle.
    fn laid(&self, vertices: [u32; 3], point: Vector3) -> [f64; 2] {
        let [a, b, c] = vertices.map(|v| self.places[self.place[v as usize] as usize]);
        let [ua, ub, uc] = vertices.map(|v| self.mesh.uvs[v as usize]);
        let (ab, ac, ap) = (b - a, c - a, point - a);
        let (bb, bc, cc) = (ab.dot(ab), ab.dot(ac), ac.dot(ac));
        let (pb, pc) = (ap.dot(ab), ap.dot(ac));
        let whole = bb * cc - bc * bc;
        if whole <= f64::EPSILON * bb * cc {
            return ua;
        }
        let (s, t) = ((cc * pb - bc * pc) / whole, (bb * pc - bc * pb) / whole);
        [0, 1].map(|axis| ua[axis] + s * (ub[axis] - ua[axis]) + t * (uc[axis] - ua[axis]))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;
    use crate::tags::Role;

    /// A square of `count` by `count` cells a metre wide, at the heights `height` says.
    fn sheet(count: usize, height: impl Fn(f64, f64) -> f64) -> Mesh {
        let mut mesh = Mesh::new("sheet", Role::Structure, 0);
        let rows: Vec<Vec<Point3>> = (0..=count)
            .map(|x| {
                let row = (0..=count).rev().map(|y| (x as f64, y as f64));
                row.map(|(x, y)| Point3::new(x, y, height(x, y))).collect()
            })
            .collect();
        mesh.grid(&rows, 0);
        for (point, uv) in mesh.positions.iter().zip(&mut mesh.uvs) {
            *uv = [point.x / 4.0, point.y / 4.0];
        }
        mesh
    }

    fn area(mesh: &Mesh) -> f64 {
        let areas = mesh.faces().map(|[a, b, c]| (b - a).cross(c - a).z / 2.0);
        areas.sum()
    }

    const FREE: Aim = Aim {
        triangles: 0,
        error: 1e-6,
        edges: false,
    };

    #[test]
    fn a_flat_square_is_two_triangles() {
        let mesh = simplify(&sheet(12, |x, y| 0.1 * x + 0.2 * y), FREE);
        assert_eq!(mesh.triangle_count(), 2);
        assert!((area(&mesh) - 144.0).abs() < 1e-9);
        // Its picture lies on it as it did.
        for (point, uv) in mesh.positions.iter().zip(&mesh.uvs) {
            assert!((uv[0] - point.x / 4.0).abs() < 1e-9, "{point:?} {uv:?}");
            assert!((uv[1] - point.y / 4.0).abs() < 1e-9, "{point:?} {uv:?}");
        }
    }

    #[test]
    fn open_edges_stay_as_they_are_if_told() {
        let whole = sheet(12, |x, y| 0.1 * (x * 0.7).sin() * (y * 0.5).cos());
        let mesh = simplify(
            &whole,
            Aim {
                error: 0.2,
                edges: true,
                ..FREE
            },
        );
        assert!(mesh.triangle_count() < whole.triangle_count() / 2);
        let rim = |mesh: &Mesh| {
            let on = |v: f64| v == 0.0 || v == 12.0;
            let points = mesh.positions.iter().filter(|p| on(p.x) || on(p.y));
            points
                .map(|p| p.as_array().map(f64::to_bits))
                .collect::<HashSet<_>>()
        };
        assert_eq!(rim(&whole), rim(&mesh));
        assert!((area(&mesh) - 144.0).abs() < 1e-6);
    }

    #[test]
    fn a_line_between_two_elements_stays_where_it_is() {
        let mut whole = sheet(12, |_, _| 0.0);
        whole.elements = vec!["a".into(), "b".into()];
        for index in 0..whole.triangles.len() {
            let left = whole.corners(index).iter().all(|p| p.x <= 5.0);
            whole.owners[index] = Some(usize::from(!left));
        }
        let mesh = simplify(&whole, FREE);
        assert_eq!(mesh.triangle_count(), 4);
        let left = mesh
            .faces()
            .zip(&mesh.owners)
            .filter(|held| *held.1 == Some(0));
        let areas = left.map(|([a, b, c], _)| (b - a).cross(c - a).z / 2.0);
        assert!((areas.sum::<f64>() - 60.0).abs() < 1e-9);
    }

    #[test]
    fn it_stops_at_what_it_may_be_off_by_and_at_what_is_enough() {
        let whole = sheet(24, |x, y| 0.5 * (x * 0.6).sin() * (y * 0.6).cos());
        let count = |error, triangles| {
            let aim = Aim {
                triangles,
                error,
                edges: false,
            };
            simplify(&whole, aim).triangle_count()
        };
        assert!(count(0.01, 0) > count(0.1, 0));
        assert!((90..=100).contains(&count(f64::INFINITY, 100)));
        assert_eq!(count(0.0, 10_000), whole.triangle_count());
        // The same twice.
        assert_eq!(simplify(&whole, FREE), simplify(&whole, FREE));
    }
}
