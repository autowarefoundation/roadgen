//! Which road surfaces are on a level with each other, and which only cross in plan.
//!
//! A grid has one thing in a cell, and a road under a bridge is two. So before the
//! surfaces are laid on grids they are told apart: every cell keeps each height there
//! is road at, a road spreads from cell to cell where the heights meet, and what comes
//! out is sheets, each of which is over itself nowhere. Sheets that are clear of each
//! other in plan share a grid, and those that are not have a grid each.

use std::collections::{HashMap, HashSet};

use crate::cutting::{cuttings, Instead};
use crate::surface::{Grid, Ring};

/// How far apart two surfaces at one place are when they are two roads, metres.
const CLEAR: f64 = 2.5;
/// The most a road steps up or down from one cell to the next, kerbs and all, metres.
const STEP: f64 = 1.0;
/// The steepest a surface is and still something driven on, rise over run. The
/// triangles of LOD3 take in the odd kerb and retaining wall.
const STEEPEST: f64 = 0.4;
/// The cells within this many of each other touch: what [`Grid::close_cracks`] closes.
const REACH: isize = 2;

/// A piece of road surface to be laid.
pub struct Piece<'a> {
    pub rings: &'a [Ring],
    /// The height of each corner of the first ring; `None` where the model has none.
    pub heights: Option<&'a [f64]>,
    /// Whether it is on a bridge or a viaduct, so that with no height of its own it is
    /// known to be over what it crosses.
    pub aloft: bool,
    /// What the cell is to hold: the road's number.
    pub value: u32,
}

/// Sheets that are clear of each other, on one grid.
pub struct Storey {
    pub grid: Grid,
    /// The height at each cell that has one: its own, or where there is none
    /// one between those of the roads it joins.
    pub heights: Vec<(usize, f64)>,
}

#[derive(Clone, Copy)]
struct Level {
    cell: u32,
    height: Option<f32>,
    /// Whether the height is the land's, which a road is cut into or banked above.
    guessed: bool,
    /// Whether it lies on the land, which is never a storey over itself however steep.
    draped: bool,
    /// For a bridge with no height, the height of what it is over at that place.
    under: Option<f32>,
    aloft: bool,
    value: u32,
}

/// The plane through a ring, as the height at a place. `None` where it is a wall and no road.
fn plane(ring: &Ring, heights: &[f64]) -> Option<impl Fn([f64; 2]) -> f64> {
    let from = [ring[0][0], ring[0][1], heights[0]];
    let (mut a, mut b, mut c) = (0.0, 0.0, 0.0);
    for index in 0..ring.len() {
        let next = (index + 1) % ring.len();
        let p = [
            ring[index][0] - from[0],
            ring[index][1] - from[1],
            heights[index] - from[2],
        ];
        let q = [
            ring[next][0] - from[0],
            ring[next][1] - from[1],
            heights[next] - from[2],
        ];
        a += p[1] * q[2] - p[2] * q[1];
        b += p[2] * q[0] - p[0] * q[2];
        c += p[0] * q[1] - p[1] * q[0];
    }
    let low = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let high = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if a.hypot(b) > STEEPEST * c.abs() {
        return None;
    }
    Some(move |at: [f64; 2]| {
        let z = from[2] - (a * (at[0] - from[0]) + b * (at[1] - from[1])) / c;
        z.clamp(low, high)
    })
}

/// The levels of every cell, in order of cell and height. A piece with no height takes
/// the one `land` has, unless it is a bridge.
fn levels(
    shape: &Grid,
    pieces: &[Piece<'_>],
    land: &dyn Fn([f64; 2]) -> Option<f64>,
) -> Vec<Level> {
    let mut known: Vec<Level> = Vec::new();
    let mut unknown: Vec<(&Piece<'_>, Vec<usize>)> = Vec::new();
    for piece in pieces {
        let mut cells = Vec::new();
        shape.inside(piece.rings, |run| cells.extend(run));
        if let Some(heights) = piece.heights {
            let Some(height) = plane(&piece.rings[0], heights) else {
                continue;
            };
            known.extend(cells.into_iter().map(|cell| Level {
                cell: cell as u32,
                height: Some(height(shape.centre(cell)) as f32),
                guessed: false,
                draped: false,
                under: None,
                aloft: piece.aloft,
                value: piece.value,
            }));
        } else {
            unknown.push((piece, cells));
        }
    }
    let order = |a: &Level, b: &Level| {
        let of = |level: &Level| level.height.unwrap_or(f32::INFINITY);
        (a.cell.cmp(&b.cell)).then(of(a).total_cmp(&of(b)))
    };
    known.sort_by(order);
    known.dedup_by(|b, a| {
        a.cell == b.cell && f64::from(b.height.unwrap() - a.height.unwrap()) < CLEAR
    });

    let alone: HashMap<usize, f64> = known
        .chunk_by(|a, b| a.cell == b.cell)
        .filter_map(|levels| match levels {
            [one] if !one.aloft => Some((one.cell as usize, f64::from(one.height?))),
            _ => None,
        })
        .collect();
    // In order of height, so that the first of a cell is its lowest.
    let mut lowest: HashMap<usize, f64> = HashMap::new();
    for level in &known {
        if let Some(z) = level.height {
            lowest.entry(level.cell as usize).or_insert(z.into());
        }
    }
    let instead = cuttings(shape, &alone, &lowest, land);
    known.retain_mut(|level| match instead.get(&(level.cell as usize)) {
        Some(Instead::Wall) => false,
        Some(Instead::Height(z)) => {
            level.height = Some(*z);
            level.guessed = true;
            true
        }
        None => true,
    });

    let there = |cell: usize| {
        let first = known.partition_point(|level| (level.cell as usize) < cell);
        known[first..]
            .iter()
            .take_while(move |level| level.cell as usize == cell)
    };
    let mut rest: Vec<Level> = Vec::new();
    for (piece, cells) in unknown {
        let under = match piece.aloft {
            true => crossed(shape, &cells, &|cell| there(cell).next()?.height),
            false => HashMap::new(),
        };
        for cell in cells {
            let height = if piece.aloft {
                None
            } else {
                land(shape.centre(cell)).map(|z| z as f32)
            };
            let under = under.get(&cell).copied();
            // Ground the model has twice, once with a height, is there already.
            let twice = there(cell).any(|level| match (height, under) {
                (Some(z), _) => (level.height.unwrap() - z).abs() < CLEAR as f32,
                (None, Some(under)) => f64::from(level.height.unwrap() - under) > CLEAR,
                (None, None) => true,
            });
            if !twice {
                rest.push(Level {
                    cell: cell as u32,
                    height,
                    guessed: true,
                    draped: height.is_some(),
                    under,
                    aloft: piece.aloft,
                    value: piece.value,
                });
            }
        }
    }
    known.extend(rest);
    known.sort_by(order);
    known.dedup_by(|b, a| {
        a.cell == b.cell
            && match (a.height, b.height) {
                (Some(a), Some(b)) => f64::from(b - a) < CLEAR,
                (None, None) => true,
                _ => false,
            }
    });
    known
}

/// The height of what a bridge of these cells passes over, at the cells where it does and
/// those that touch them. Elsewhere it may come down to meet a road as low as that.
///
/// `below` is the lowest road at a cell. Where that is only the edge or the end of the next
/// road lying over the bridge's own, the bridge is not over it.
fn crossed(
    shape: &Grid,
    cells: &[usize],
    below: &dyn Fn(usize) -> Option<f32>,
) -> HashMap<usize, f32> {
    let beside = shape.window(1);
    // Parts of a set of cells that hang together.
    let parts = |mut left: HashSet<usize>| {
        let mut parts: Vec<Vec<usize>> = Vec::new();
        for start in cells {
            if !left.remove(start) {
                continue;
            }
            let mut part = vec![*start];
            let mut next = 0;
            while let Some(&at) = part.get(next) {
                next += 1;
                let around = beside
                    .iter()
                    .filter_map(|&step| at.checked_add_signed(step));
                part.extend(around.filter(|cell| left.remove(cell)));
            }
            parts.push(part);
        }
        parts
    };
    // What is less than that of the bridge is a sliver.
    let much = |part: &Vec<usize>| part.len() * 20 > cells.len();
    let all: HashSet<usize> = cells.iter().copied().collect();
    let lower = (cells.iter().copied()).filter(|&cell| below(cell).is_some());
    let about = shape.window(REACH + 1);
    let mut under = HashMap::new();
    for part in parts(lower.collect()) {
        let through = || {
            let own: HashSet<usize> = part.iter().copied().collect();
            let rest = all.difference(&own).copied();
            parts(rest.collect()).iter().filter(|it| much(it)).count() > 1
        };
        if !much(&part) && !through() {
            continue;
        }
        let mut heights: Vec<f32> = part.iter().filter_map(|&cell| below(cell)).collect();
        heights.sort_by(f32::total_cmp);
        let height = heights[heights.len() / 2];
        for &cell in &part {
            let around = about
                .iter()
                .filter_map(|&step| cell.checked_add_signed(step));
            under.extend(around.map(|cell| (cell, height)));
        }
    }
    under
}

/// Whether a road goes from one of two cells that touch to the other.
fn meet(a: &Level, b: &Level) -> bool {
    let over = |under: Option<f32>, z: f32| under.is_none_or(|under| f64::from(z - under) > CLEAR);
    match (a.height, b.height) {
        _ if a.draped && b.draped => true,
        (Some(p), Some(q)) => {
            let step = if a.guessed || b.guessed { CLEAR } else { STEP };
            f64::from((p - q).abs()) < step
        }
        (None, Some(z)) => over(a.under, z),
        (Some(z), None) => over(b.under, z),
        (None, None) => a.aloft == b.aloft,
    }
}

/// Whether two levels are a storey apart.
fn apart(a: &Level, b: &Level) -> bool {
    !(a.draped && b.draped)
        && matches!((a.height, b.height), (Some(p), Some(q)) if f64::from((p - q).abs()) > CLEAR)
}

/// The heights of the parts of a sheet that have none of their own, a bridge for the
/// most part, from the roads they touch, the nearer counting for more.
fn decked(
    shape: &Grid,
    window: &[isize],
    sheet: impl Iterator<Item = Level> + Clone,
) -> Vec<(usize, f64)> {
    let deck: HashSet<usize> = sheet
        .clone()
        .filter(|level| level.height.is_none())
        .map(|level| level.cell as usize)
        .collect();
    if deck.is_empty() {
        return Vec::new();
    }
    let mut ends: Vec<([f64; 2], f64)> = sheet
        .filter_map(|level| {
            let cell = level.cell as usize;
            let touches = window
                .iter()
                .any(|&step| (cell.checked_add_signed(step)).is_some_and(|it| deck.contains(&it)));
            Some((
                shape.centre(cell),
                f64::from(level.height.filter(|_| touches)?),
            ))
        })
        .collect();
    let every = ends.len().div_ceil(300).max(1);
    ends = ends.into_iter().step_by(every).collect();
    if ends.is_empty() {
        return Vec::new();
    }
    deck.into_iter()
        .map(|cell| {
            let at = shape.centre(cell);
            let (mut sum, mut weights) = (0.0, 0.0);
            for (end, z) in &ends {
                let weight = 1.0 / ((end[0] - at[0]).powi(2) + (end[1] - at[1]).powi(2) + 0.01);
                sum += z * weight;
                weights += weight;
            }
            (cell, sum / weights)
        })
        .collect()
}

/// Lays the pieces on as many grids of the shape of `shape` as it takes for none to
/// have two roads in a cell. The one with the most road comes first.
pub fn storeys(
    shape: &Grid,
    pieces: &[Piece<'_>],
    land: &dyn Fn([f64; 2]) -> Option<f64>,
) -> Vec<Storey> {
    let levels = levels(shape, pieces, land);
    // Where each cell's levels start.
    let mut first = vec![0u32; shape.cells.len() + 1];
    for level in &levels {
        first[level.cell as usize + 1] += 1;
    }
    for index in 1..first.len() {
        first[index] += first[index - 1];
    }
    let mut window = shape.window(REACH);
    window.retain(|step| *step != 0);

    // A sheet spreads as far as it can without coming over itself, or up against
    // itself a storey away; what it could not take, a ramp that has wound round over
    // its own foot, starts another.
    let mut held = vec![false; levels.len()];
    let mut mine = vec![0u32; shape.cells.len()];
    // The level the sheet has at each cell that is its own.
    let mut taken = vec![0u32; shape.cells.len()];
    let mut sheets: Vec<Vec<usize>> = Vec::new();
    for start in 0..levels.len() {
        if held[start] {
            continue;
        }
        let stamp = sheets.len() as u32 + 1;
        held[start] = true;
        mine[levels[start].cell as usize] = stamp;
        taken[levels[start].cell as usize] = start as u32;
        let mut sheet = vec![start];
        let mut next = 0;
        while let Some(&at) = sheet.get(next) {
            next += 1;
            let from = levels[at];
            for &step in &window {
                // The outermost cells are empty, so the window never leaves the grid
                // but over them, where there is nothing.
                let Some(cell) = (from.cell as usize).checked_add_signed(step) else {
                    continue;
                };
                if cell >= mine.len() || mine[cell] == stamp {
                    continue;
                }
                for to in first[cell] as usize..first[cell + 1] as usize {
                    let against_itself = || {
                        window.iter().any(|&step| {
                            (cell.checked_add_signed(step)).is_some_and(|beside| {
                                mine.get(beside) == Some(&stamp)
                                    && apart(&levels[taken[beside] as usize], &levels[to])
                            })
                        })
                    };
                    if !held[to] && meet(&from, &levels[to]) && !against_itself() {
                        held[to] = true;
                        mine[cell] = stamp;
                        taken[cell] = to as u32;
                        sheet.push(to);
                        break;
                    }
                }
            }
        }
        sheets.push(sheet);
    }
    sheets.sort_by_key(|sheet| std::cmp::Reverse(sheet.len()));

    let mut out: Vec<Storey> = Vec::new();
    for sheet in &sheets {
        let clear = |storey: &Storey| {
            sheet.iter().all(|&at| {
                let cell = levels[at].cell as usize;
                storey.grid.cells[cell] == 0
                    && window.iter().all(|&step| {
                        cell.checked_add_signed(step)
                            .and_then(|cell| storey.grid.cells.get(cell))
                            .is_none_or(|&held| held == 0)
                    })
            })
        };
        let place = out.iter().position(clear).unwrap_or_else(|| {
            out.push(Storey {
                grid: shape.empty(),
                heights: Vec::new(),
            });
            out.len() - 1
        });
        let storey = &mut out[place];
        for &at in sheet {
            let level = levels[at];
            let cell = level.cell as usize;
            storey.grid.cells[cell] = level.value;
            if let Some(z) = level.height {
                storey.heights.push((cell, f64::from(z)));
            }
        }
        let on_sheet = |&at: &usize| levels[at];
        storey
            .heights
            .extend(decked(shape, &window, sheet.iter().map(on_sheet)));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ramp_that_comes_round_under_its_own_top_does_not_meet_it() {
        // Along the south at the foot, up the east side, and back west to the edge of
        // where it set out from, six metres up.
        let foot = strip([-40.0, 20.0], [0.0, 8.0]);
        let ramp = strip([20.0, 28.0], [0.0, 40.0]);
        let back = strip([0.0, 28.0], [40.0, 48.0]);
        let over = strip([-8.0, 0.0], [8.5, 48.0]);
        let piece = |rings, heights, value| Piece {
            rings,
            heights: Some(heights),
            aloft: false,
            value,
        };
        let storeys = laid(&[
            piece(&foot, &[0.0; 4], 1),
            piece(&ramp, &[0.0, 0.0, 6.0, 6.0], 2),
            piece(&back, &[6.0; 4], 3),
            piece(&over, &[6.0; 4], 4),
        ]);
        assert_eq!(storeys.len(), 2);
    }

    fn strip(x: [f64; 2], y: [f64; 2]) -> Vec<Ring> {
        vec![vec![[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]]]
    }

    fn laid(pieces: &[Piece<'_>]) -> Vec<Storey> {
        storeys(&Grid::new([-50.0, -50.0, 50.0, 50.0], 0.5), pieces, &|_| {
            None
        })
    }

    #[test]
    fn a_road_under_another_is_on_a_grid_of_its_own() {
        let (one, other) = (
            strip([-40.0, 40.0], [-4.0, 4.0]),
            strip([-4.0, 4.0], [-40.0, 40.0]),
        );
        let piece = |rings, heights, aloft, value| Piece {
            rings,
            heights,
            aloft,
            value,
        };
        let low = Some(&[0.0; 4][..]);
        let high = Some(&[6.0; 4][..]);
        assert_eq!(
            laid(&[piece(&one, low, false, 1), piece(&other, high, false, 2)]).len(),
            2
        );
        assert_eq!(
            laid(&[piece(&one, low, false, 1), piece(&other, low, false, 2)]).len(),
            1
        );
        // With no height, a bridge is known by being one, and is as high as what it joins.
        let approach = strip([-4.0, 4.0], [40.0, 48.0]);
        let bridged = laid(&[
            piece(&one, low, false, 1),
            piece(&other, None, true, 2),
            piece(&approach, high, false, 3),
        ]);
        // The bridge and its approach are the more of the road, and so come first.
        assert_eq!(bridged.len(), 2);
        assert!(bridged[0]
            .heights
            .iter()
            .all(|it| (it.1 - 6.0).abs() < 1e-3));
        assert!(bridged[1].heights.iter().all(|it| it.1.abs() < 1e-3));
        assert_eq!(
            laid(&[piece(&one, low, false, 1), piece(&other, None, true, 2)]).len(),
            2
        );
        assert_eq!(
            laid(&[piece(&one, None, false, 1), piece(&other, None, false, 2)]).len(),
            1
        );
        // It is over even a lane, and comes down to roads as low as that at its ends.
        let lane = strip([-1.0, 1.0], [-40.0, 40.0]);
        let (west, east) = (
            strip([-48.0, -40.0], [-4.0, 4.0]),
            strip([40.0, 48.0], [-4.0, 4.0]),
        );
        let bridged = laid(&[
            piece(&one, None, true, 1),
            piece(&lane, low, false, 2),
            piece(&west, low, false, 3),
            piece(&east, low, false, 4),
        ]);
        assert_eq!(bridged.len(), 2);
        let on = |storey: &Storey, value| storey.grid.cells.contains(&value);
        assert!([1, 3, 4].iter().all(|&value| on(&bridged[0], value)));
        assert!(on(&bridged[1], 2) && !on(&bridged[1], 1));
    }

    #[test]
    fn a_ramp_joins_the_road_it_climbs_from_and_the_one_it_climbs_to() {
        let foot = strip([-40.0, -20.0], [-4.0, 4.0]);
        let ramp = strip([-20.0, 20.0], [-4.0, 4.0]);
        let top = strip([20.0, 40.0], [-4.0, 4.0]);
        let sloping = [0.0, 4.0, 4.0, 0.0];
        let storeys = laid(&[
            Piece {
                rings: &foot,
                heights: Some(&[0.0; 4]),
                aloft: false,
                value: 1,
            },
            Piece {
                rings: &ramp,
                heights: Some(&sloping),
                aloft: false,
                value: 2,
            },
            Piece {
                rings: &top,
                heights: Some(&[4.0; 4]),
                aloft: false,
                value: 3,
            },
        ]);
        assert_eq!(storeys.len(), 1);
    }
}
