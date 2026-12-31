//! The land made to agree with the roads on it.
//!
//! The terrain and the roads are two surveys. The terrain is points five metres apart,
//! which take a cutting's wall for a slope and lose an underpass altogether, and the
//! roads have heights of their own; laid together as they are, the land comes up
//! through the road here and falls away under it there. The road's heights are the finer,
//! so it is the land that gives: under a road it is the road's, a little lower, and past
//! the road's edge it is the survey's again.

use roadgen_core::geometry::Point3;
use roadgen_core::map::Map;
use roadgen_core::terrain::Tin;
use spade::{DelaunayTriangulation, Point2, Triangulation};

use crate::surface::Grid;
use crate::{ImportError, Notes};

/// How far under the road the land is, metres.
const DROP: f64 = 0.05;
/// The most the land is brought up to a road. One higher than that is on a bridge.
const LIFT: f64 = 2.5;
/// How far past the road's edge the land goes on level with it, in cells.
const SHOULDER: isize = 1;
/// The widest strip between two roads that goes straight from the one to the other,
/// metres. The survey has a point or none on one that narrow.
const STRIP: f64 = 6.0;
/// How finely the roads are laid out, metres.
const CELL: f64 = 0.5;
/// The most cells, past which the cells are made larger.
const MOST_CELLS: f64 = 4e7;

/// The land with the roads let into it, but where they are in a tunnel.
pub fn bed(tin: Tin, map: &Map, notes: &mut Notes) -> Result<Tin, ImportError> {
    let sampling = map.metadata.sampling;
    let mut strips: Vec<[Point3; 4]> = Vec::new();
    for lane in map.lanes.iter() {
        // Which parts of the road are in a tunnel, out of the whole of it.
        let buried: Vec<[f64; 2]> = (map.structures.iter())
            .filter(|structure| structure.kind.tunnel().is_some())
            .flat_map(|structure| &structure.carries)
            .filter(|span| span.road == lane.road)
            .filter_map(|span| {
                let line = &map.road(&span.road)?.reference_line;
                let length = line.horizontal_length().ok()?;
                Some([span.from / length, span.to / length])
            })
            .collect();
        let sides = [&lane.left_boundary, &lane.right_boundary];
        let [Ok(left), Ok(right)] = sides.map(|side| side.to_polyline(sampling)) else {
            continue;
        };
        let (left, right) = (left.points(), right.points());
        // The two are sampled at the same stations but where one has a vertex more.
        let count = left.len().max(right.len());
        let at = |side: &[Point3], index: usize| {
            side[(index * (side.len() - 1) + (count - 1) / 2) / (count - 1).max(1)]
        };
        let run = |a: Point3, b: Point3| (b.x - a.x).hypot(b.y - a.y);
        let length: f64 = (1..count).map(|i| run(at(left, i - 1), at(left, i))).sum();
        let mut gone = 0.0;
        for index in 1..count {
            let on = run(at(left, index - 1), at(left, index));
            let middle = (gone + on / 2.0) / length;
            gone += on;
            if buried
                .iter()
                .any(|[from, to]| (*from..=*to).contains(&middle))
            {
                continue;
            }
            strips.push([
                at(left, index - 1),
                at(right, index - 1),
                at(right, index),
                at(left, index),
            ]);
        }
    }
    if strips.is_empty() {
        return Ok(tin);
    }
    let bounds = strips.iter().flatten().fold(
        [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ],
        |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)],
    );
    let bounds = [
        bounds[0] - 4.0,
        bounds[1] - 4.0,
        bounds[2] + 4.0,
        bounds[3] + 4.0,
    ];
    let area = (bounds[2] - bounds[0]) * (bounds[3] - bounds[1]);
    let cell = CELL.max((area / MOST_CELLS).sqrt());
    let grid = Grid::new(bounds, cell);
    let land = tin.locator();

    // The lowest road over each cell that is no bridge there.
    let mut road = vec![f32::NAN; grid.cells.len()];
    for [a, b, c, d] in &strips {
        for corners in [[a, b, c], [a, c, d]] {
            let ring = vec![corners.map(|p| [p.x, p.y]).to_vec()];
            let [p, q, r] = corners;
            let across = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            if across.abs() < 1e-6 {
                continue;
            }
            grid.inside(&ring, |run| {
                for index in run {
                    let [x, y] = grid.centre(index);
                    let u = ((x - p.x) * (r.y - p.y) - (y - p.y) * (r.x - p.x)) / across;
                    let v = ((q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x)) / across;
                    let z = p.z + u * (q.z - p.z) + v * (r.z - p.z);
                    let on_the_land = land
                        .height_at(x, y)
                        .is_some_and(|ground| z - ground <= LIFT);
                    if on_the_land && (road[index].is_nan() || z < f64::from(road[index])) {
                        road[index] = z as f32;
                    }
                }
            });
        }
    }

    // What the land is over each cell of the roads' and their shoulders'.
    let steps = |reach: isize| {
        (-reach..=reach).flat_map(move |dy| (-reach..=reach).map(move |dx| (dx, dy)))
    };
    let beside = |index: usize, (dx, dy): (isize, isize)| {
        index.checked_add_signed(dy * grid.columns as isize + dx)
    };
    let mut level = vec![f32::NAN; road.len()];
    let mut moved = 0usize;
    for index in 0..road.len() {
        let lowest = steps(SHOULDER)
            .filter_map(|step| road.get(beside(index, step)?).copied())
            .fold(f32::NAN, f32::min);
        if !lowest.is_nan() {
            level[index] = lowest - DROP as f32;
        }
        if !road[index].is_nan() {
            let [x, y] = grid.centre(index);
            let ground = land.height_at(x, y).unwrap_or_default();
            moved += usize::from((ground - f64::from(road[index])).abs() > 0.5);
        }
    }

    let mut mesh: DelaunayTriangulation<Point2<f64>> = DelaunayTriangulation::new();
    let mut heights: Vec<Point3> = Vec::new();
    let mut put = |point: Point3| -> Result<(), ImportError> {
        let handle = mesh
            .insert(Point2::new(point.x, point.y))
            .map_err(|error| ImportError::Invalid(error.to_string()))?;
        if handle.index() == heights.len() {
            heights.push(point);
        }
        Ok(())
    };
    // Whether a cell off the road has a road close by on both sides of it.
    let between = |index: usize| {
        let reach = (STRIP / cell) as isize;
        let first = |(dx, dy): (isize, isize)| {
            (1..reach).find(|&far| {
                (beside(index, (dx * far, dy * far)).and_then(|at| level.get(at)))
                    .is_some_and(|z| !z.is_nan())
            })
        };
        [(1, 0), (0, 1), (1, 1), (1, -1)].into_iter().any(|(dx, dy)| {
            matches!((first((dx, dy)), first((-dx, -dy))), (Some(a), Some(b)) if a + b <= reach)
        })
    };
    // The survey's own points, but for those a road or its wall is in the place of.
    let clear = |at: &Point3| {
        grid.index_at([at.x, at.y]).is_none_or(|index| {
            steps(SHOULDER + 1).all(|step| {
                (beside(index, step).and_then(|at| level.get(at))).is_none_or(|z| z.is_nan())
            }) && !between(index)
        })
    };
    for node in tin.nodes().iter().filter(|node| clear(node)) {
        put(*node)?;
    }
    for index in 0..level.len() {
        let [x, y] = grid.centre(index);
        let near = |value: &[f32]| {
            steps(1).any(|step| {
                (beside(index, step).and_then(|at| value.get(at))).is_some_and(|z| z.is_nan())
            })
        };
        if !level[index].is_nan() {
            // All of the edge, and inside it enough for the road's own slope.
            let (column, row) = (index % grid.columns, index / grid.columns);
            let inside = column % 4 == 0 && row % 4 == 0;
            // Where one road is under the edge of another there is a wall as well.
            let step = steps(1).any(|step| {
                (beside(index, step).and_then(|at| level.get(at)))
                    .is_some_and(|z| (z - level[index]).abs() > 0.3)
            });
            if inside || step || near(&level) {
                put(Point3::new(x, y, f64::from(level[index])))?;
            }
        } else if steps(1).any(|step| {
            (beside(index, step).and_then(|at| level.get(at))).is_some_and(|z| !z.is_nan())
        }) && !between(index)
        {
            // The top of the wall, or the foot of the bank.
            if let Some(z) = land.height_at(x, y) {
                put(Point3::new(x, y, z))?;
            }
        }
    }
    let triangles = mesh
        .inner_faces()
        .map(|face| face.vertices().map(|vertex| vertex.fix().index() as u32))
        .filter(|triangle| {
            let [a, b, c] = triangle.map(|at| heights[at as usize]);
            // The survey's ragged edge is not filled out to a straight one.
            let middle = [(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0];
            ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs() > 1e-4
                && land.height_at(middle[0], middle[1]).is_some()
        })
        .collect();
    if moved > 0 {
        notes.note(format!(
            "the terrain and the roads are surveyed apart, and over {:.0} m2 of road differ by \
             more than half a metre; the land is brought to the road's height under it",
            moved as f64 * cell * cell
        ));
    }
    Tin::new(heights, triangles).map_err(|error| ImportError::Invalid(error.to_string()))
}
