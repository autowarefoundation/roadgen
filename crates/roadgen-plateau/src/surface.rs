//! The road surface as a grid, and the line down the middle of it.
//!
//! PLATEAU says where the road surface is and nothing about how traffic runs along it.
//! The polygons are cut wherever the survey happened to cut them, overlap by a
//! hair and leave slivers between them, so they are laid on a grid, where a union is
//! only a cell being set, and the network is read off the union's skeleton: the
//! cells that are as far from one edge of the road as from the other.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// A closed ring in plan, open as stored.
pub type Ring = Vec<[f64; 2]>;

/// A grid over a rectangle of the plan, each cell the number of what covers it.
pub struct Grid {
    pub west: f64,
    pub south: f64,
    pub cell: f64,
    pub columns: usize,
    pub rows: usize,
    /// One more than the index of the surface over the cell, or zero for none.
    pub cells: Vec<u32>,
}

/// The eight neighbours of a cell, in order round it.
const AROUND: [(isize, isize); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

impl Grid {
    pub fn new([west, south, east, north]: [f64; 4], cell: f64) -> Grid {
        // Two empty cells all round, so that no cell that is set has a neighbour missing.
        let columns = ((east - west) / cell).ceil() as usize + 4;
        let rows = ((north - south) / cell).ceil() as usize + 4;
        Grid {
            west: west - 2.0 * cell,
            south: south - 2.0 * cell,
            cell,
            columns,
            rows,
            cells: vec![0; columns * rows],
        }
    }

    pub fn centre(&self, index: usize) -> [f64; 2] {
        [
            self.west + ((index % self.columns) as f64 + 0.5) * self.cell,
            self.south + ((index / self.columns) as f64 + 0.5) * self.cell,
        ]
    }

    pub fn index_at(&self, [x, y]: [f64; 2]) -> Option<usize> {
        let column = ((x - self.west) / self.cell).floor();
        let row = ((y - self.south) / self.cell).floor();
        (column >= 0.0 && row >= 0.0 && column < self.columns as f64 && row < self.rows as f64)
            .then(|| row as usize * self.columns + column as usize)
    }

    /// The number of the surface over a place, less one.
    pub fn over(&self, at: [f64; 2]) -> Option<usize> {
        let held = self.cells[self.index_at(at)?];
        (held > 0).then(|| held as usize - 1)
    }

    fn inner(&self, index: usize) -> bool {
        let (column, row) = (index % self.columns, index / self.columns);
        column > 0 && row > 0 && column + 1 < self.columns && row + 1 < self.rows
    }

    fn beside(&self, index: usize, way: usize) -> usize {
        let (dx, dy) = AROUND[way];
        (index as isize + dy * self.columns as isize + dx) as usize
    }

    /// How far on in the grid each cell within `reach` of another is from it, that one too.
    pub fn window(&self, reach: isize) -> Vec<isize> {
        (-reach..=reach)
            .flat_map(|dy| (-reach..=reach).map(move |dx| dy * self.columns as isize + dx))
            .collect()
    }

    /// A grid of the same shape with nothing on it.
    pub fn empty(&self) -> Grid {
        Grid {
            cells: vec![0; self.cells.len()],
            ..*self
        }
    }

    /// Sets every cell whose middle is inside the rings.
    pub fn fill(&mut self, rings: &[Ring], value: u32) {
        let mut runs = Vec::new();
        self.inside(rings, |run| runs.push(run));
        for run in runs {
            self.cells[run].fill(value);
        }
    }

    /// Each run of cells along a row whose middles are inside the rings, taken even-odd
    /// so that a hole is a hole whichever way round it is written.
    pub fn inside(&self, rings: &[Ring], mut each: impl FnMut(std::ops::RangeInclusive<usize>)) {
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for at in rings.iter().flatten() {
            low = low.min(at[1]);
            high = high.max(at[1]);
        }
        let row_of = |y: f64| (y - self.south) / self.cell - 0.5;
        // The outermost two cells stay empty.
        let first = row_of(low).ceil().max(2.0) as usize;
        let last = row_of(high).floor().min(self.rows as f64 - 3.0);
        if last < 0.0 {
            return;
        }
        let mut crossings = Vec::new();
        for row in first..=last as usize {
            let y = self.south + (row as f64 + 0.5) * self.cell;
            crossings.clear();
            for ring in rings {
                for (index, a) in ring.iter().enumerate() {
                    let b = ring[(index + 1) % ring.len()];
                    if (a[1] <= y) != (b[1] <= y) {
                        crossings.push(a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
                    }
                }
            }
            crossings.sort_by(f64::total_cmp);
            for pair in crossings.chunks_exact(2) {
                let column = |x: f64| (x - self.west) / self.cell - 0.5;
                let from = column(pair[0]).ceil().max(2.0) as usize;
                let to = column(pair[1]).floor().min(self.columns as f64 - 3.0);
                if to < from as f64 {
                    continue;
                }
                each(row * self.columns + from..=row * self.columns + to as usize);
            }
        }
    }

    /// Closes the cracks a cell or two wide between surfaces that were meant to meet:
    /// a cell is taken by what lies on both sides of it. A cell of `kept` is meant to be
    /// there, and is left.
    pub fn close_cracks(&mut self, kept: &Grid) {
        let mut taken = Vec::new();
        for index in 0..self.cells.len() {
            if self.cells[index] != 0 || kept.cells[index] != 0 || !self.inner(index) {
                continue;
            }
            for way in 0..4 {
                let (one, other) = (
                    self.cells[self.beside(index, way)],
                    self.cells[self.beside(index, way + 4)],
                );
                if one != 0 && other != 0 {
                    taken.push((index, one));
                    break;
                }
            }
        }
        for (index, value) in taken {
            self.cells[index] = value;
        }
    }

    /// Fills the holes no longer or wider than `extent`: a traffic island in a
    /// junction, a planter. Traffic goes round it, and the lanes do not divide for it.
    pub fn fill_holes(&mut self, extent: f64) {
        let reach = (extent / self.cell).ceil() as usize;
        let mut seen = vec![false; self.cells.len()];
        for start in 0..self.cells.len() {
            if self.cells[start] != 0 || seen[start] {
                continue;
            }
            let mut hole = vec![start];
            seen[start] = true;
            let mut next = 0;
            let mut open = false;
            let (mut west, mut east) = (usize::MAX, 0);
            let (mut south, mut north) = (usize::MAX, 0);
            let mut value = 0;
            while let Some(&index) = hole.get(next) {
                next += 1;
                let (column, row) = (index % self.columns, index / self.columns);
                west = west.min(column);
                east = east.max(column);
                south = south.min(row);
                north = north.max(row);
                if !self.inner(index) {
                    open = true;
                    continue;
                }
                for way in [0, 2, 4, 6] {
                    let beside = self.beside(index, way);
                    if self.cells[beside] != 0 {
                        value = self.cells[beside];
                    } else if !seen[beside] {
                        seen[beside] = true;
                        hole.push(beside);
                    }
                }
            }
            if !open && east - west < reach && north - south < reach {
                for index in hole {
                    self.cells[index] = value;
                }
            }
        }
    }

    /// How far each set cell is from the nearest that is not, in metres, exactly
    /// (Felzenszwalb and Huttenlocher's lower envelope of parabolas).
    pub fn distances(&self) -> Vec<f32> {
        // Down and up each column first, in cells.
        let mut out = vec![0f32; self.cells.len()];
        let next = |held: Option<&f32>| held.map_or(1e6, |held| held + 1.0);
        for index in 0..out.len() {
            if self.cells[index] != 0 {
                out[index] = next(index.checked_sub(self.columns).map(|above| &out[above]));
            }
        }
        for index in (0..out.len()).rev() {
            out[index] = out[index].min(next(out.get(index + self.columns)));
        }
        // Then along each row, from one empty cell to the next, past which nothing is nearer.
        let mut line: Vec<f64> = Vec::new();
        let mut feet = vec![0usize; self.columns];
        let mut bounds = vec![0.0; self.columns + 1];
        for row in out.chunks_mut(self.columns) {
            let mut from = 0;
            while let Some(set) = row[from..].iter().position(|held| *held > 0.0) {
                let start = (from + set).saturating_sub(1);
                let run = row[from + set..].iter().position(|held| *held == 0.0);
                let end = run.map_or(row.len(), |run| from + set + run + 1);
                from = end - usize::from(run.is_some());
                line.clear();
                line.extend(row[start..end].iter().map(|held| f64::from(*held).powi(2)));
                let mut top = 0;
                feet[0] = 0;
                bounds[0] = f64::NEG_INFINITY;
                bounds[1] = f64::INFINITY;
                for at in 1..line.len() {
                    loop {
                        let foot = feet[top];
                        let meets = ((line[at] + (at * at) as f64)
                            - (line[foot] + (foot * foot) as f64))
                            / (2 * (at - foot)) as f64;
                        if meets > bounds[top] {
                            top += 1;
                            feet[top] = at;
                            bounds[top] = meets;
                            bounds[top + 1] = f64::INFINITY;
                            break;
                        }
                        top -= 1;
                    }
                }
                let mut held = 0;
                for (at, out) in row[start..end].iter_mut().enumerate() {
                    while bounds[held + 1] < at as f64 {
                        held += 1;
                    }
                    let apart = at as f64 - feet[held] as f64;
                    *out = ((apart * apart + line[feet[held]]).sqrt() * self.cell) as f32;
                }
            }
        }
        out
    }

    /// The skeleton: cells taken off the outside in, nearest the edge first, as long as
    /// taking one neither parts what is left nor shortens the end of a line.
    pub fn skeleton(&self, distances: &[f32]) -> Vec<bool> {
        let mut kept: Vec<bool> = self.cells.iter().map(|&held| held != 0).collect();
        let key = |index: usize| (distances[index] * 256.0) as u32;
        let mut queue: BinaryHeap<Reverse<(u32, usize)>> = BinaryHeap::new();
        let mut queued = vec![false; kept.len()];
        for index in 0..kept.len() {
            if kept[index] && distances[index] < 1.5 * self.cell as f32 {
                queue.push(Reverse((key(index), index)));
                queued[index] = true;
            }
        }
        let mut ends = vec![false; kept.len()];
        while let Some(Reverse((_, index))) = queue.pop() {
            queued[index] = false;
            if !kept[index] || ends[index] {
                continue;
            }
            let around: [bool; 8] = std::array::from_fn(|way| kept[self.beside(index, way)]);
            let count = around.iter().filter(|held| **held).count();
            if count <= 1 {
                // The end of a line. It stays, or the line would be eaten from its end.
                ends[index] = true;
                continue;
            }
            if !simple(&around) {
                continue;
            }
            // A cell on the ridge that is all but the last of its line is an end as well.
            if count == 2 && self.on_ridge(index, distances) {
                ends[index] = true;
                continue;
            }
            kept[index] = false;
            for way in 0..8 {
                let beside = self.beside(index, way);
                if kept[beside] && !queued[beside] && !ends[beside] {
                    queued[beside] = true;
                    queue.push(Reverse((key(beside), beside)));
                }
            }
        }
        // The ends held back cells that turned out to be inside a line; one more pass
        // leaves every line one cell wide.
        for index in 0..kept.len() {
            if kept[index] {
                let around: [bool; 8] = std::array::from_fn(|way| kept[self.beside(index, way)]);
                let count = around.iter().filter(|held| **held).count();
                if count > 1 && simple(&around) {
                    kept[index] = false;
                }
            }
        }
        kept
    }

    /// Whether no neighbour is further in than the cell by as much as it is further on.
    fn on_ridge(&self, index: usize, distances: &[f32]) -> bool {
        (0..8).all(|way| {
            let (dx, dy) = AROUND[way];
            let step = self.cell as f32 * ((dx * dx + dy * dy) as f32).sqrt();
            distances[self.beside(index, way)] - distances[index] < 0.75 * step
        })
    }

    /// The set neighbours of a cell.
    pub fn neighbours<'a>(
        &'a self,
        index: usize,
        set: &'a [bool],
    ) -> impl Iterator<Item = usize> + 'a {
        (0..8)
            .map(move |way| self.beside(index, way))
            .filter(move |&beside| set[beside])
    }
}

/// Whether a cell can go without parting its set neighbours from one another or
/// opening a hole: they are one run round it, a corner counting only by itself.
fn simple(around: &[bool; 8]) -> bool {
    // Yokoi's connectivity number for eight-connected cells.
    let empty = |way: usize| i32::from(!around[way % 8]);
    let number: i32 = [0, 2, 4, 6]
        .into_iter()
        .map(|way| empty(way) - empty(way) * empty(way + 1) * empty(way + 2))
        .sum();
    number == 1
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rectangle(west: f64, south: f64, east: f64, north: f64) -> Ring {
        vec![[west, south], [east, south], [east, north], [west, north]]
    }

    #[test]
    fn a_hole_is_a_hole_whichever_way_round_it_is_written() {
        let mut grid = Grid::new([0.0, 0.0, 20.0, 20.0], 0.5);
        let mut hole = rectangle(5.0, 5.0, 10.0, 10.0);
        grid.fill(&[rectangle(0.0, 0.0, 20.0, 20.0), hole.clone()], 1);
        hole.reverse();
        let mut other = Grid::new([0.0, 0.0, 20.0, 20.0], 0.5);
        other.fill(&[rectangle(0.0, 0.0, 20.0, 20.0), hole], 1);
        assert_eq!(grid.cells, other.cells);
        let area = grid.cells.iter().filter(|held| **held != 0).count() as f64 * 0.25;
        assert_eq!(area, 375.0);
        grid.fill_holes(4.0);
        assert_eq!(grid.over([7.0, 7.0]), None, "a hole of five metres is kept");
        grid.fill_holes(6.0);
        assert_eq!(grid.over([7.0, 7.0]), Some(0));
    }

    #[test]
    fn distances_are_to_the_nearest_empty_cell() {
        let mut grid = Grid::new([0.0, 0.0, 40.0, 10.0], 0.5);
        grid.fill(&[rectangle(0.0, 0.0, 40.0, 10.0)], 1);
        let distances = grid.distances();
        let middle = distances[grid.index_at([20.0, 5.1]).unwrap()];
        assert!((middle - 5.0).abs() <= 0.5, "{middle}");
        assert_eq!(distances[0], 0.0);
    }

    #[test]
    fn a_strip_has_a_skeleton_one_cell_wide_down_its_middle() {
        let mut grid = Grid::new([0.0, 0.0, 60.0, 8.0], 0.5);
        grid.fill(&[rectangle(0.0, 0.0, 60.0, 8.0)], 1);
        let distances = grid.distances();
        let kept = grid.skeleton(&distances);
        let middle: Vec<[f64; 2]> = (0..kept.len())
            .filter(|&index| kept[index])
            .map(|index| grid.centre(index))
            .filter(|at| (10.0..50.0).contains(&at[0]))
            .collect();
        assert_eq!(middle.len(), 80);
        assert!(middle.iter().all(|at| (at[1] - 4.0).abs() < 0.6));
    }
}
