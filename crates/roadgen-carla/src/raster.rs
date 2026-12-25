//! Which triangle is seen at each pixel of a picture.
//!
//! What a photograph shows of a place, and what of a place each texel of a texture is,
//! are the same question asked of two pictures: one through a lens, one laid flat.

use roadgen_core::geometry::Point3;

/// How the points of a mesh, `x` right, `y` down and `z` away, come to be pixels. A
/// pixel's centre is at whole numbers.
#[derive(Debug, Clone, Copy)]
pub enum View {
    /// `x` and `y` are pixels as they are.
    Flat,
    /// Through a lens: focal lengths and principal point in pixels, and how near the
    /// camera something may be and still be seen.
    Lens {
        focal: [f64; 2],
        middle: [f64; 2],
        near: f64,
    },
}

/// The nearest triangle at each pixel, row by row, and how far along `z` it is there:
/// -1 and infinity where there is none.
#[derive(Debug, Clone)]
pub struct Seen {
    pub triangles: Vec<i32>,
    pub depths: Vec<f64>,
}

/// Draws `triangles` of `points` into a picture of `width` by `height`.
pub fn seen(
    points: &[Point3],
    triangles: &[[u32; 3]],
    [width, height]: [usize; 2],
    view: View,
) -> Seen {
    let mut out = Seen {
        triangles: vec![-1; width * height],
        depths: vec![f64::INFINITY; width * height],
    };
    for (index, corners) in triangles.iter().enumerate() {
        let corners = corners.map(|corner| points[corner as usize]);
        match view {
            View::Flat => draw(corners, index as i32, [width, height], &mut out, |z| z),
            View::Lens {
                focal,
                middle,
                near,
            } => {
                let (cut, count) = before(corners, near);
                // One over the depth is what is straight across a picture.
                let on = cut.map(|p| {
                    Point3::new(
                        focal[0] * p.x / p.z + middle[0],
                        focal[1] * p.y / p.z + middle[1],
                        1.0 / p.z,
                    )
                });
                for last in 2..count {
                    let fan = [on[0], on[last - 1], on[last]];
                    draw(fan, index as i32, [width, height], &mut out, |z| 1.0 / z);
                }
            }
        }
    }
    out
}

/// What of a triangle is beyond `near`: up to four corners, and how many.
fn before(corners: [Point3; 3], near: f64) -> ([Point3; 4], usize) {
    let mut out = ([Point3::new(0.0, 0.0, 1.0); 4], 0);
    for (index, &from) in corners.iter().enumerate() {
        let to = corners[(index + 1) % 3];
        let mut put = |point| {
            out.0[out.1] = point;
            out.1 += 1;
        };
        if from.z >= near {
            put(from);
        }
        if (from.z >= near) != (to.z >= near) {
            let mut at = from.lerp(to, (near - from.z) / (to.z - from.z));
            at.z = near;
            put(at);
        }
    }
    out
}

/// Fills in the pixels whose centres are in a triangle, and that nothing nearer is at.
fn draw(
    [a, b, c]: [Point3; 3],
    index: i32,
    [width, height]: [usize; 2],
    out: &mut Seen,
    depth: impl Fn(f64) -> f64,
) {
    let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    if area == 0.0 || !area.is_finite() {
        return;
    }
    let first = |values: [f64; 3]| values.into_iter().fold(f64::INFINITY, f64::min).ceil();
    let last = |values: [f64; 3]| values.into_iter().fold(f64::NEG_INFINITY, f64::max).floor();
    let (left, right) = (
        first([a.x, b.x, c.x]).max(0.0),
        last([a.x, b.x, c.x]).min(width as f64 - 1.0),
    );
    let (top, bottom) = (
        first([a.y, b.y, c.y]).max(0.0),
        last([a.y, b.y, c.y]).min(height as f64 - 1.0),
    );
    if left > right || top > bottom {
        return;
    }
    for row in top as usize..=bottom as usize {
        for column in left as usize..=right as usize {
            let (x, y) = (column as f64, row as f64);
            let across = |p: Point3, q: Point3| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
            // How much of each corner the pixel is; a side is of both that share it.
            let shares = [
                across(b, c) / area,
                across(c, a) / area,
                across(a, b) / area,
            ];
            if shares.iter().any(|&share| share < 0.0) {
                continue;
            }
            let at = depth(shares[0] * a.z + shares[1] * b.z + shares[2] * c.z);
            let pixel = row * width + column;
            if at < out.depths[pixel] {
                out.depths[pixel] = at;
                out.triangles[pixel] = index;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LENS: View = View::Lens {
        focal: [10.0, 10.0],
        middle: [4.0, 4.0],
        near: 0.1,
    };

    /// A square that faces the camera, `z` away.
    fn square(half: f64, z: f64) -> [Point3; 4] {
        [
            Point3::new(-half, -half, z),
            Point3::new(half, -half, z),
            Point3::new(half, half, z),
            Point3::new(-half, half, z),
        ]
    }

    #[test]
    fn the_nearer_of_two_squares_is_seen_and_the_farther_round_it() {
        let points = [square(4.0, 8.0), square(1.0, 5.0)].concat();
        let triangles = [[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]];
        let out = seen(&points, &triangles, [9, 9], LENS);
        // The near one is 2 of 5 metres wide and so 4 pixels, centres on its sides too.
        let near = out.depths.iter().filter(|&&z| (z - 5.0).abs() < 1e-9);
        assert_eq!(near.count(), 25);
        assert!(out.triangles.iter().all(|&index| index >= 0));
        assert!((out.depths[0] - 8.0).abs() < 1e-9);
    }

    #[test]
    fn depth_is_right_on_ground_that_passes_under_the_camera() {
        // Flat ground 1.5 m under it, from behind it to far ahead.
        let points = [
            Point3::new(-50.0, 1.5, -20.0),
            Point3::new(50.0, 1.5, -20.0),
            Point3::new(50.0, 1.5, 200.0),
            Point3::new(-50.0, 1.5, 200.0),
        ];
        let out = seen(&points, &[[0, 1, 2], [0, 2, 3]], [9, 9], LENS);
        for row in 0..9 {
            for column in 0..9 {
                let z = out.depths[row * 9 + column];
                if row <= 4 {
                    assert!(z.is_infinite());
                } else {
                    let expected = 15.0 / (row as f64 - 4.0);
                    assert!((z - expected).abs() < 1e-9, "{row} {column} {z}");
                }
            }
        }
    }

    #[test]
    fn laid_flat_the_pixels_are_the_points_own() {
        let points = [
            Point3::new(0.0, 0.0, 1.0),
            Point3::new(4.0, 0.0, 1.0),
            Point3::new(0.0, 4.0, 5.0),
        ];
        let out = seen(&points, &[[0, 2, 1]], [6, 5], View::Flat);
        assert_eq!(
            out.triangles.iter().filter(|&&index| index == 0).count(),
            15
        );
        assert_eq!(out.depths[2 * 6 + 1], 3.0);
        assert_eq!(out.triangles[2 * 6 + 3], -1);
    }
}
