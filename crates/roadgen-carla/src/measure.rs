//! How far points are from a surface made of triangles: what a scan of the real place is
//! compared with the generated one by.

use roadgen_core::geometry::{Point3, Vector3};

/// The triangles of a surface, in a tree of boxes to ask by place.
pub struct Measure {
    triangles: Vec<[Point3; 3]>,
    /// The triangles' numbers in the caller's list, in the order the leaves have them.
    numbers: Vec<u32>,
    nodes: Vec<Node>,
}

struct Node {
    low: [f64; 3],
    high: [f64; 3],
    /// A leaf's triangles, or for a branch the two nodes under it.
    held: Held,
}

enum Held {
    Triangles(usize, usize),
    Nodes(usize, usize),
}

/// The point of the surface nearest one that was asked about.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nearest {
    pub distance: f64,
    pub triangle: u32,
    pub point: Point3,
}

const LEAF: usize = 8;

impl Measure {
    /// Every corner a triangle names has to be there. One with no area is a line or a
    /// point, and is as near as that is.
    pub fn new(positions: &[Point3], triangles: &[[u32; 3]]) -> Measure {
        let corners: Vec<[Point3; 3]> = triangles
            .iter()
            .map(|triangle| triangle.map(|corner| positions[corner as usize]))
            .collect();
        let mut order: Vec<u32> = (0..corners.len() as u32).collect();
        let mut nodes = Vec::new();
        if !corners.is_empty() {
            let end = order.len();
            grow(&corners, &mut order, 0, end, &mut nodes);
        }
        Measure {
            triangles: order.iter().map(|&n| corners[n as usize]).collect(),
            numbers: order,
            nodes,
        }
    }

    /// The nearest point of the surface, or `None` if it has no triangle.
    pub fn nearest(&self, to: Point3) -> Option<Nearest> {
        self.nearest_within(to, f64::INFINITY)
    }

    /// The nearest point of the surface that is nearer than `reach`, if one is: the smaller
    /// that is, the less there is to look at.
    pub fn nearest_within(&self, to: Point3, reach: f64) -> Option<Nearest> {
        let mut best: Option<Nearest> = None;
        let mut open = vec![(0.0, self.root()?)];
        while let Some((far, node)) = open.pop() {
            if far >= best.map_or(reach, |held| held.distance) {
                continue;
            }
            match self.nodes[node].held {
                Held::Triangles(start, end) => {
                    for place in start..end {
                        let point = closest(self.triangles[place], to);
                        let distance = point.distance_to(to);
                        if distance < best.map_or(reach, |held| held.distance) {
                            best = Some(Nearest {
                                distance,
                                triangle: self.numbers[place],
                                point,
                            });
                        }
                    }
                }
                Held::Nodes(left, right) => {
                    let mut under = [left, right].map(|n| (self.nodes[n].distance(to), n));
                    // The nearer is looked at first, being last in.
                    under.sort_by(|a, b| b.0.total_cmp(&a.0));
                    open.extend(under);
                }
            }
        }
        best
    }

    /// How high the surface is at a point's place in plan: of the triangles over or under
    /// it, the one nearest it in height, with that triangle's number.
    pub fn height(&self, at: Point3) -> Option<(f64, u32)> {
        let mut best: Option<(f64, u32)> = None;
        let mut open = vec![self.root()?];
        while let Some(node) = open.pop() {
            let held = &self.nodes[node];
            if at.x < held.low[0]
                || at.x > held.high[0]
                || at.y < held.low[1]
                || at.y > held.high[1]
            {
                continue;
            }
            match held.held {
                Held::Triangles(start, end) => {
                    for place in start..end {
                        let Some(z) =
                            crate::integration::height_in(self.triangles[place], [at.x, at.y])
                        else {
                            continue;
                        };
                        if best.is_none_or(|(held, _)| (z - at.z).abs() < (held - at.z).abs()) {
                            best = Some((z, self.numbers[place]));
                        }
                    }
                }
                Held::Nodes(left, right) => open.extend([left, right]),
            }
        }
        best
    }

    fn root(&self) -> Option<usize> {
        self.nodes.len().checked_sub(1)
    }
}

impl Node {
    fn distance(&self, to: Point3) -> f64 {
        [to.x, to.y, to.z]
            .iter()
            .enumerate()
            .map(|(axis, &at)| (self.low[axis] - at).max(at - self.high[axis]).max(0.0))
            .map(|off| off * off)
            .sum::<f64>()
            .sqrt()
    }
}

/// Makes the node of `order[start..end]`, after those under it, and returns its place.
fn grow(
    corners: &[[Point3; 3]],
    order: &mut [u32],
    start: usize,
    end: usize,
    nodes: &mut Vec<Node>,
) -> usize {
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for &number in &order[start..end] {
        for corner in corners[number as usize] {
            for (axis, at) in [corner.x, corner.y, corner.z].into_iter().enumerate() {
                low[axis] = low[axis].min(at);
                high[axis] = high[axis].max(at);
            }
        }
    }
    let held = if end - start <= LEAF {
        Held::Triangles(start, end)
    } else {
        let wide = |axis: usize| high[axis] - low[axis];
        let axis = (0..3)
            .max_by(|&a, &b| wide(a).total_cmp(&wide(b)))
            .unwrap_or(0);
        let middle = |number: &u32| -> f64 {
            corners[*number as usize]
                .iter()
                .map(|c| c.as_array()[axis])
                .sum()
        };
        let half = (end - start) / 2;
        order[start..end]
            .select_nth_unstable_by(half, |a, b| middle(a).total_cmp(&middle(b)).then(a.cmp(b)));
        let left = grow(corners, order, start, start + half, nodes);
        let right = grow(corners, order, start + half, end, nodes);
        Held::Nodes(left, right)
    };
    nodes.push(Node { low, high, held });
    nodes.len() - 1
}

/// The point of a triangle nearest `to`: in its face, or on one of its edges.
fn closest([a, b, c]: [Point3; 3], to: Point3) -> Point3 {
    let normal = (b - a).cross(c - a);
    let square = normal.dot(normal);
    if square > 0.0 {
        let inside =
            |from: Point3, until: Point3| (until - from).cross(normal).dot(to - from) <= 0.0;
        if inside(a, b) && inside(b, c) && inside(c, a) {
            return to - normal * ((to - a).dot(normal) / square);
        }
    }
    [(a, b), (b, c), (c, a)]
        .into_iter()
        .map(|(from, until)| {
            let along: Vector3 = until - from;
            let length = along.dot(along);
            if length == 0.0 {
                return from;
            }
            from + along * ((to - from).dot(along) / length).clamp(0.0, 1.0)
        })
        .min_by(|p, q| p.distance_to(to).total_cmp(&q.distance_to(to)))
        .expect("a triangle has three edges")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A corrugated sheet: enough triangles for the tree to have branches.
    fn sheet() -> (Vec<Point3>, Vec<[u32; 3]>) {
        let height = |x: i32, y: i32| f64::from((x * 7 + y * 3) % 5) * 0.2;
        let positions = (0..20)
            .flat_map(|x| {
                (0..20).map(move |y| Point3::new(f64::from(x), f64::from(y), height(x, y)))
            })
            .collect();
        let triangles = (0..19u32)
            .flat_map(|x| {
                (0..19u32).flat_map(move |y| {
                    let at = x * 20 + y;
                    [[at, at + 20, at + 21], [at, at + 21, at + 1]]
                })
            })
            .collect();
        (positions, triangles)
    }

    #[test]
    fn the_tree_finds_what_looking_at_every_triangle_does() {
        let (positions, triangles) = sheet();
        let measure = Measure::new(&positions, &triangles);
        for step in 0..200 {
            let step = f64::from(step);
            let at = Point3::new(
                (step * 1.37) % 25.0 - 3.0,
                (step * 2.11) % 25.0 - 3.0,
                (step * 0.73) % 4.0 - 1.0,
            );
            let found = measure.nearest(at).expect("there are triangles");
            let least = triangles
                .iter()
                .map(|t| (closest(t.map(|c| positions[c as usize]), at) - at).norm())
                .fold(f64::INFINITY, f64::min);
            assert!((found.distance - least).abs() < 1e-12);
            assert!(((found.point - at).norm() - found.distance).abs() < 1e-12);
        }
    }

    #[test]
    fn a_point_over_a_face_beside_it_and_off_its_corner() {
        let triangle = [[0.0, 0.0], [2.0, 0.0], [0.0, 2.0]].map(|[x, y]| Point3::new(x, y, 1.0));
        let measure = Measure::new(&triangle, &[[0, 1, 2]]);
        let far = |x, y, z| measure.nearest(Point3::new(x, y, z)).unwrap().distance;
        assert!((far(0.5, 0.5, 3.0) - 2.0).abs() < 1e-12);
        assert!((far(1.0, -3.0, 1.0) - 3.0).abs() < 1e-12);
        assert!((far(-3.0, -4.0, 1.0) - 5.0).abs() < 1e-12);
        assert_eq!(measure.height(Point3::new(0.5, 0.5, 9.0)), Some((1.0, 0)));
        assert_eq!(measure.height(Point3::new(3.0, 3.0, 1.0)), None);
    }

    #[test]
    fn no_triangle_is_no_distance() {
        assert!(Measure::new(&[], &[])
            .nearest(Point3::new(0.0, 0.0, 0.0))
            .is_none());
    }
}
