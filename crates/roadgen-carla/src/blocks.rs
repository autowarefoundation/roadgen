//! The land in blocks: the plan cut along lines that never move, so that what is
//! triangulated on one side of a line needs to know nothing of the other side but where
//! the line is crossed.
//!
//! A triangulation of a whole city's land is one computation: a street raised at one end
//! of it is reason to do all of it again. Cut into blocks, only the ones the street is in
//! or beside are done again, and the others are the ones that were there. Nothing is
//! approximated by that and no block is told which of its neighbours has changed: a block
//! is a function of what is given to it, and the land is every block, whether it was
//! worked out just now or kept.
//!
//! What makes it one land is the seams. A seam is a line along the grid, off its nodes by
//! an awkward fraction of a cell so that nobody's road runs along it. The land has a node
//! on it wherever a line of the land crosses it and, between those, one a cell; both
//! blocks beside it work those out from the same lines, and so have the same ones.

use std::collections::HashMap;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use roadgen_core::geometry::plan::overlap;
use roadgen_core::geometry::Point3;
use roadgen_core::terrain::Tin;

/// How many cells a block is across.
const CELLS: f64 = 12.0;
/// How far past a whole number of cells from the origin the seams are, in cells.
const SHIFT: f64 = 0.381_966_011_25;
/// How near a seam a point is on it, metres.
const ON: f64 = 1e-5;
/// How near one another two crossings of a seam are one, metres.
const SAME: f64 = 1e-5;

/// A digest of what something is worked out from: the same digest, the same outcome.
pub(crate) type Key = (u64, u64);

/// Adds things up to a [`Key`].
pub(crate) struct Keyed(DefaultHasher, DefaultHasher);

impl Keyed {
    pub fn new() -> Keyed {
        let mut other = DefaultHasher::new();
        other.write_u8(1);
        Keyed(DefaultHasher::new(), other)
    }

    pub fn number(&mut self, value: u64) -> &mut Keyed {
        self.0.write_u64(value);
        self.1.write_u64(value);
        self
    }

    pub fn value(&mut self, value: f64) -> &mut Keyed {
        self.number(value.to_bits())
    }

    pub fn text(&mut self, value: &str) -> &mut Keyed {
        self.number(value.len() as u64);
        self.0.write(value.as_bytes());
        self.1.write(value.as_bytes());
        self
    }

    pub fn points(&mut self, points: &[Point3]) -> &mut Keyed {
        self.number(points.len() as u64);
        for point in points {
            self.value(point.x).value(point.y).value(point.z);
        }
        self
    }

    pub fn plan(&mut self, points: &[[f64; 2]]) -> &mut Keyed {
        self.number(points.len() as u64);
        for point in points {
            self.value(point[0]).value(point[1]);
        }
        self
    }

    pub fn key(&mut self, key: Key) -> &mut Keyed {
        self.number(key.0).number(key.1)
    }

    pub fn done(&self) -> Key {
        (self.0.finish(), self.1.finish())
    }
}

/// Which block: how many seams are west and south of it.
pub(crate) type Block = (usize, usize);

/// A block by where it is, which is what it is known by from one land to the next.
pub(crate) type Place = [u64; 4];

pub(crate) fn place(bounds: [f64; 4]) -> Place {
    bounds.map(f64::to_bits)
}

/// The seams over a piece of the plan, its own edges the outermost of them.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Seams {
    xs: Vec<f64>,
    ys: Vec<f64>,
}

/// A stretch of a line within one block, from one seam to the next.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Run {
    pub block: Block,
    /// How many segments of the cut line are before it.
    pub first: usize,
    pub points: Vec<Point3>,
}

/// What of the lines is in a block.
#[derive(Debug, Clone, Default)]
pub(crate) struct Within {
    /// The stretches, each with the number of its line.
    pub runs: Vec<(usize, Run)>,
    /// Where any line comes to the block's edge, from this side or the other.
    pub marks: Vec<Point3>,
}

/// What of the plan is wanted of a scene that is cut into squares: those with anything in
/// them that touches one of some boxes.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Wanted {
    pub boxes: Vec<[f64; 4]>,
    /// The side of the squares, metres.
    pub tile: f64,
}

impl Wanted {
    pub fn touched(&self, bounds: [f64; 4]) -> bool {
        self.boxes.iter().any(|&held| overlap(held, bounds))
    }

    /// Adds up which of it is anywhere near something with those bounds.
    pub fn read(&self, bounds: [f64; 4], key: &mut Keyed) {
        for held in self.boxes.iter().filter(|&&held| overlap(held, bounds)) {
            held.iter().for_each(|&value| {
                key.value(value);
            });
        }
    }
}

/// The square of the plan a triangle is in: the one its middle is.
pub(crate) fn square_of(corners: [Point3; 3], size: f64) -> [i32; 2] {
    let middle = |of: fn(&Point3) -> f64| corners.iter().map(of).sum::<f64>() / 3.0;
    [middle(|p| p.x), middle(|p| p.y)].map(|value| (value / size).floor() as i32)
}

/// The squares of the plan a box is in, by their numbers from the origin.
pub(crate) fn squares_of(bounds: [f64; 4], size: f64) -> impl Iterator<Item = [i32; 2]> {
    let [west, south, east, north] = bounds.map(|value| (value / size).floor() as i32);
    (west..=east).flat_map(move |x| (south..=north).map(move |y| [x, y]))
}

impl Seams {
    /// The seams over `frame`, `[west, south, east, north]`.
    pub fn over(frame: [f64; 4], cell: f64) -> Seams {
        let axis = |low: f64, high: f64| {
            let size = CELLS * cell;
            let mut out = vec![low];
            let mut index = ((low / cell - SHIFT) / CELLS).floor();
            while out[out.len() - 1] < high {
                index += 1.0;
                let at = (index * CELLS + SHIFT) * cell;
                // Not one so near the edge that the block between would be a strip.
                if at - low > size / 8.0 {
                    out.push(if high - at > size / 8.0 { at } else { high });
                }
            }
            out
        };
        Seams {
            xs: axis(frame[0], frame[2]),
            ys: axis(frame[1], frame[3]),
        }
    }

    /// The seams a surface of patches was put together along, or `None` when it is not of
    /// blocks.
    pub fn of(tin: &Tin) -> Option<Seams> {
        tin.seams().map(|[xs, ys]| Seams { xs, ys })
    }

    /// Every block, row by row from the south-west.
    pub fn blocks(&self) -> impl Iterator<Item = Block> + '_ {
        let columns = self.xs.len().saturating_sub(1);
        (0..self.ys.len().saturating_sub(1)).flat_map(move |j| (0..columns).map(move |i| (i, j)))
    }

    pub fn bounds(&self, (i, j): Block) -> [f64; 4] {
        [self.xs[i], self.ys[j], self.xs[i + 1], self.ys[j + 1]]
    }

    fn slot(edges: &[f64], value: f64) -> usize {
        let after = edges.partition_point(|&edge| edge <= value);
        after.clamp(1, edges.len() - 1) - 1
    }

    /// The block a place is in; on a seam, the one east or north of it.
    pub fn block_at(&self, x: f64, y: f64) -> Block {
        (Seams::slot(&self.xs, x), Seams::slot(&self.ys, y))
    }

    /// The blocks a box touches, edges and all.
    pub fn touching(&self, [west, south, east, north]: [f64; 4]) -> impl Iterator<Item = Block> {
        let span = |edges: &[f64], low: f64, high: f64| {
            let last = edges.len() - 1;
            let from = edges[1..].partition_point(|&edge| edge < low);
            let to = edges[..last].partition_point(|&edge| edge <= high);
            from..to.max(from)
        };
        let (columns, rows) = (span(&self.xs, west, east), span(&self.ys, south, north));
        rows.flat_map(move |j| columns.clone().map(move |i| (i, j)))
    }

    /// A block and those round it, in the order of [`Seams::blocks`].
    pub fn round(&self, (i, j): Block) -> impl Iterator<Item = Block> {
        let (columns, rows) = (self.xs.len() - 1, self.ys.len() - 1);
        let about = |at: usize, count: usize| at.saturating_sub(1)..(at + 2).min(count);
        let across = about(i, columns);
        about(j, rows).flat_map(move |j| across.clone().map(move |i| (i, j)))
    }

    /// Where the land's own nodes are inside a block: at every whole cell from the origin,
    /// clear of its edges.
    pub fn inner(&self, block: Block, cell: f64) -> impl Iterator<Item = [f64; 2]> {
        let [west, south, east, north] = self.bounds(block);
        let axis = move |low: f64, high: f64| {
            let first = (low / cell + 0.3).ceil() as i64;
            let last = (high / cell - 0.3).floor() as i64;
            (first..=last).map(move |index| index as f64 * cell)
        };
        axis(south, north).flat_map(move |y| axis(west, east).map(move |x| [x, y]))
    }

    /// Which of some boxes come to each block, by their places among them and in order.
    pub fn filed(&self, boxes: impl Iterator<Item = [f64; 4]>) -> HashMap<Block, Vec<usize>> {
        let mut out: HashMap<Block, Vec<usize>> = HashMap::new();
        for (index, reach) in boxes.enumerate() {
            for block in self.touching(reach) {
                out.entry(block).or_default().push(index);
            }
        }
        out
    }

    fn onto(edges: &[f64], value: f64) -> f64 {
        let after = edges.partition_point(|&edge| edge < value);
        let near = |index: usize| {
            let edge = *edges.get(index)?;
            ((edge - value).abs() < ON).then_some(edge)
        };
        near(after)
            .or_else(|| near(after.checked_sub(1)?))
            .unwrap_or(value)
    }

    /// The point, on a seam if it is within a hair of it.
    fn settled(&self, point: Point3) -> Point3 {
        Point3::new(
            Seams::onto(&self.xs, point.x),
            Seams::onto(&self.ys, point.y),
            point.z,
        )
    }

    /// A line with a point wherever it crosses a seam, exactly on it. A vertex nearer
    /// than `close` to a crossing gives way to it, unless it is the line's end; with
    /// `close` nothing, none does.
    pub fn crossed(&self, line: &[Point3], close: f64) -> Vec<Point3> {
        let mut out: Vec<(Point3, bool)> = Vec::with_capacity(line.len());
        for (index, &point) in line.iter().enumerate() {
            let to = self.settled(point);
            if let Some(&from) = index.checked_sub(1).map(|before| &line[before]) {
                let from = self.settled(from);
                let mut cuts: Vec<(f64, Point3)> = Vec::new();
                let mut cross = |edges: &[f64], a: f64, b: f64, along_x: bool| {
                    let (low, high) = (a.min(b), a.max(b));
                    let first = edges.partition_point(|&edge| edge <= low);
                    for &edge in edges[first..].iter().take_while(|&&edge| edge < high) {
                        let t = (edge - a) / (b - a);
                        let mut at = from.lerp(to, t);
                        match along_x {
                            true => at.x = edge,
                            false => at.y = edge,
                        }
                        cuts.push((t, self.settled(at)));
                    }
                };
                cross(&self.xs, from.x, to.x, true);
                cross(&self.ys, from.y, to.y, false);
                cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
                out.extend(cuts.into_iter().map(|(_, at)| (at, true)));
            }
            out.push((to, index == 0 || index + 1 == line.len()));
        }
        let near = |a: Point3, b: Point3| a.horizontal_distance_to(b) < close;
        let kept = |index: usize| {
            let (point, stays) = out[index];
            let beside = [index.checked_sub(1), Some(index + 1)];
            stays
                || !beside.into_iter().flatten().any(|other| {
                    out.get(other)
                        .is_some_and(|&(at, stays)| stays && self.on_seam(at) && near(at, point))
                })
        };
        let mut points: Vec<Point3> = (0..out.len())
            .filter(|&index| kept(index))
            .map(|index| out[index].0)
            .collect();
        points.dedup_by(|b, a| a.x == b.x && a.y == b.y);
        points
    }

    fn on_seam(&self, point: Point3) -> bool {
        let on =
            |edges: &[f64], value: f64| edges.binary_search_by(|e| e.total_cmp(&value)).is_ok();
        on(&self.xs, point.x) || on(&self.ys, point.y)
    }

    /// Lines that [`Seams::crossed`] made, shared out among the blocks.
    pub fn share<'a>(&self, lines: impl Iterator<Item = &'a [Point3]>) -> HashMap<Block, Within> {
        let mut out: HashMap<Block, Within> = HashMap::new();
        for (number, line) in lines.enumerate() {
            let mut run: Option<Run> = None;
            for (index, pair) in line.windows(2).enumerate() {
                let middle = pair[0].lerp(pair[1], 0.5);
                let block = self.block_at(middle.x, middle.y);
                match &mut run {
                    Some(held) if held.block == block => held.points.push(pair[1]),
                    _ => {
                        let next = Run {
                            block,
                            first: index,
                            points: pair.to_vec(),
                        };
                        if let Some(done) = run.replace(next) {
                            out.entry(done.block).or_default().runs.push((number, done));
                        }
                    }
                }
            }
            if let Some(done) = run {
                out.entry(done.block).or_default().runs.push((number, done));
            }
            for &point in line.iter().filter(|&&point| self.on_seam(point)) {
                for block in self.touching([point.x, point.y, point.x, point.y]) {
                    out.entry(block).or_default().marks.push(point);
                }
            }
        }
        out
    }
}

/// What a block of the land is before any line crosses it.
#[derive(Debug)]
pub(crate) struct Bare {
    /// Its points inside.
    pub free: Vec<Point3>,
    /// The land's own nodes along each side, the south first and then anticlockwise.
    pub stops: [Vec<Point3>; 4],
    /// Its corners, from the south-west anticlockwise.
    pub corners: [Point3; 4],
}

impl Bare {
    /// A block with the nodes `stop` has at the places along its sides, each with whether
    /// it is a whole cell's, and `corner` at its corners.
    pub fn of(
        bounds: [f64; 4],
        cell: f64,
        free: Vec<Point3>,
        stop: impl Fn(f64, f64, bool) -> Option<Point3>,
        corner: impl Fn(f64, f64) -> Point3,
    ) -> Bare {
        let [west, south, east, north] = bounds;
        let along_x = |y: f64| {
            let stops = stops(cell, west, east);
            stops.filter_map(|(x, whole)| stop(x, y, whole)).collect()
        };
        let along_y = |x: f64| {
            let stops = stops(cell, south, north);
            stops.filter_map(|(y, whole)| stop(x, y, whole)).collect()
        };
        Bare {
            free,
            stops: [along_x(south), along_y(east), along_x(north), along_y(west)],
            corners: corners(bounds).map(|[x, y]| corner(x, y)),
        }
    }
}

/// A block's corners in the order [`Bare`] has them.
pub(crate) fn corners([west, south, east, north]: [f64; 4]) -> [[f64; 2]; 4] {
    [[west, south], [east, south], [east, north], [west, north]]
}

/// Where the land's own nodes would be along the edge of a block from `low` to
/// `high`: one a cell, clear of the ends, and three between each two, which are
/// `false`, for where more is known.
fn stops(cell: f64, low: f64, high: f64) -> impl Iterator<Item = (f64, bool)> {
    let first = ((low / cell - SHIFT) * 4.0).ceil() as i64;
    let last = ((high / cell - SHIFT) * 4.0).floor() as i64;
    (first..=last)
        .map(move |index| ((index as f64 / 4.0 + SHIFT) * cell, index % 4 == 0))
        .filter(move |&(at, whole)| {
            let clear = cell * if whole { 0.3 } else { 0.1 };
            at - low > clear && high - at > clear
        })
}

/// The nodes on a block's edge, anticlockwise from its south-west corner: its corners,
/// the lines' crossings, and the stops between that are clear of both.
///
/// `runs`, the lines' stretches in the block, then go through those nodes: two lines that
/// cross a seam at one place, worked out twice, cross it at one node.
pub(crate) fn rim(
    bounds: [f64; 4],
    corners: [Point3; 4],
    stops: &[Vec<Point3>; 4],
    marks: &[Point3],
    runs: &mut [Vec<Point3>],
) -> Vec<Point3> {
    let [west, south, east, north] = bounds;
    // Each side by the axis it runs along, and whether it is run backwards.
    let sides: [(usize, f64, bool); 4] = [
        (0, south, false),
        (1, east, false),
        (0, north, true),
        (1, west, true),
    ];
    let mut out: Vec<Point3> = Vec::new();
    for (index, &(axis, across, backwards)) in sides.iter().enumerate() {
        let along = |p: &Point3| [p.x, p.y][axis];
        let on = |p: &&Point3| [p.y, p.x][axis] == across;
        let order =
            |a: &Point3, b: &Point3| along(a).total_cmp(&along(b)).then(a.z.total_cmp(&b.z));
        // The corners are marks too, and win over a stop; a line through one has it at
        // the line's height.
        let mut held: Vec<Point3> = marks.iter().filter(on).copied().collect();
        held.sort_by(order);
        held.dedup_by(|b, a| along(b) - along(a) < SAME);
        for corner in [corners[index], corners[(index + 1) % 4]] {
            if !held
                .iter()
                .any(|p| (along(p) - along(&corner)).abs() < SAME)
            {
                held.push(corner);
            }
        }
        let fixed = held.len();
        for stop in &stops[index] {
            let clear = |p: &Point3| (along(p) - along(stop)).abs() > 0.05;
            if held[..fixed].iter().all(clear) {
                held.push(*stop);
            }
        }
        held.sort_by(order);
        if backwards {
            held.reverse();
        }
        held.pop();
        out.extend(held);
    }
    let edge = |p: &Point3| p.x == west || p.x == east || p.y == south || p.y == north;
    for run in runs {
        for point in run.iter_mut().filter(|point| edge(point)) {
            let nearest = out
                .iter()
                .filter(|held| held.horizontal_distance_to(*point) < SAME * 2.0)
                .min_by(|a, b| {
                    let far = |p: &Point3| p.horizontal_distance_to(*point);
                    far(a).total_cmp(&far(b))
                });
            if let Some(&nearest) = nearest {
                *point = nearest;
            }
        }
    }
    out
}

/// What was worked out last for each part of something, and from what.
#[derive(Debug)]
pub(crate) struct Held<P, T> {
    parts: Mutex<HashMap<P, (Key, Arc<T>)>>,
    made: AtomicUsize,
}

impl<P, T> Default for Held<P, T> {
    fn default() -> Held<P, T> {
        Held {
            parts: Mutex::default(),
            made: AtomicUsize::new(0),
        }
    }
}

impl<P: Hash + Eq + Clone, T: Send + Sync> Held<P, T> {
    /// How many parts there are, and how many were made the last time.
    pub fn renewed(&self) -> (usize, usize) {
        let parts = self.parts.lock().expect("no thread panicked with it").len();
        (parts, self.made.load(Ordering::Relaxed))
    }

    /// What comes of every part: what is kept where that was worked out from the same,
    /// and `make` of the part's number where it was not. Those are what is kept then.
    pub fn renew(&self, wanted: &[(P, Key)], make: impl Fn(usize) -> T + Sync) -> Vec<Arc<T>> {
        let mut held = std::mem::take(&mut *self.parts.lock().expect("no thread panicked with it"));
        let mut found: Vec<Option<Arc<T>>> = wanted
            .iter()
            .map(|(place, key)| held.remove(place).filter(|(was, _)| was == key))
            .map(|kept| kept.map(|(_, made)| made))
            .collect();
        let stale: Vec<usize> = (0..found.len()).filter(|&n| found[n].is_none()).collect();
        self.made.store(stale.len(), Ordering::Relaxed);
        for (&index, made) in stale.iter().zip(each(&stale, |&index| make(index))) {
            found[index] = Some(Arc::new(made));
        }
        let out: Vec<Arc<T>> = found.into_iter().flatten().collect();
        let entries = wanted.iter().zip(&out);
        *self.parts.lock().expect("no thread panicked with it") = entries
            .map(|((place, key), made)| (place.clone(), (*key, made.clone())))
            .collect();
        out
    }
}

/// Calls `work` for every item, on as many threads as the machine has, and has what came
/// of them in order.
pub(crate) fn each<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    if threads == 1 || items.len() < 4 {
        return items.iter().map(work).collect();
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut done: Vec<(usize, R)> = std::thread::scope(|scope| {
        let worker = || {
            let mut own = Vec::new();
            loop {
                let index = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(item) = items.get(index) else {
                    return own;
                };
                own.push((index, work(item)));
            }
        };
        let threads: Vec<_> = (0..threads.min(items.len()))
            .map(|_| scope.spawn(worker))
            .collect();
        let joined = threads.into_iter().map(|thread| match thread.join() {
            Ok(own) => own,
            Err(panic) => std::panic::resume_unwind(panic),
        });
        joined.flatten().collect()
    });
    done.sort_by_key(|&(index, _)| index);
    done.into_iter().map(|(_, result)| result).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, x + y)
    }

    #[test]
    fn a_seam_is_where_it_was_whatever_the_frame() {
        let small = Seams::over([-300.0, -300.0, 300.0, 300.0], 10.0);
        let large = Seams::over([-300.0, -300.0, 900.0, 500.0], 10.0);
        let inner = |seams: &Seams| seams.xs[1..seams.xs.len() - 1].to_vec();
        assert_eq!(inner(&large)[..inner(&small).len()], inner(&small)[..]);
        for (i, j) in large.blocks() {
            let [west, south, east, north] = large.bounds((i, j));
            assert!(east - west > 14.0 && north - south > 14.0);
            assert_eq!(
                large.block_at((west + east) / 2.0, (south + north) / 2.0),
                (i, j)
            );
        }
    }

    #[test]
    fn a_line_is_cut_where_it_crosses_and_both_sides_know() {
        let seams = Seams::over([-300.0, -300.0, 300.0, 300.0], 10.0);
        let line = seams.crossed(&[at(-250.0, -200.0), at(250.0, 220.0)], 0.0);
        assert!(line.len() > 5);
        // Every point is still on the line, and heights with them.
        for point in &line {
            assert!((point.z - (point.x + point.y)).abs() < 1e-4);
        }
        let shared = seams.share([&line[..]].into_iter());
        let count: usize = shared
            .values()
            .flat_map(|within| &within.runs)
            .map(|(_, run)| run.points.len() - 1)
            .sum();
        assert_eq!(count, line.len() - 1);
        for (&block, within) in &shared {
            let [west, south, east, north] = seams.bounds(block);
            for (_, run) in &within.runs {
                for p in &run.points {
                    assert!((west..=east).contains(&p.x) && (south..=north).contains(&p.y));
                }
            }
        }
        for point in &line[1..line.len() - 1] {
            let blocks = seams.touching([point.x, point.y, point.x, point.y]);
            for block in blocks {
                assert!(shared[&block].marks.contains(point));
            }
        }
    }

    #[test]
    fn a_vertex_beside_a_crossing_gives_way_and_an_end_does_not() {
        let seams = Seams::over([-300.0, -300.0, 300.0, 300.0], 10.0);
        let x = seams.xs[2];
        let line = [at(x - 50.0, 9.0), at(x - 0.4, 9.0), at(x + 50.0, 9.0)];
        let xs = |line: Vec<Point3>| line.iter().map(|p| p.x - x).collect::<Vec<_>>();
        assert_eq!(xs(seams.crossed(&line, 1.0)).len(), 3);
        assert_eq!(xs(seams.crossed(&line, 0.0)).len(), 4);
        assert_eq!(xs(seams.crossed(&line[1..], 1.0)).len(), 3);
        // One on the seam to within a hair is on it, once.
        let line = [at(x - 50.0, 9.0), at(x + 1e-7, 9.0), at(x + 50.0, 9.0)];
        assert_eq!(xs(seams.crossed(&line, 1.0)), [-50.0, 0.0, 50.0]);
    }

    #[test]
    fn what_is_done_side_by_side_comes_back_in_order() {
        let items: Vec<usize> = (0..1000).collect();
        assert_eq!(
            each(&items, |&n| n * 2),
            items.iter().map(|n| n * 2).collect::<Vec<_>>()
        );
    }
}
