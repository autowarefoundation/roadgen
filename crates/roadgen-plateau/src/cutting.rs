//! The way down to a tunnel, which a road surface has wrong and the terrain right.
//!
//! LOD3 gives a road one height from side to side. Where its middle lanes go down into
//! a tunnel between walls and the outer ones stay up, that one height is neither's:
//! lanes and frontage roads are all drawn a few metres down. The terrain is measured
//! point by point and has the cutting as it is, so there the heights are the terrain's,
//! and the walls, which are no road, come out between the lanes that go down and the
//! ones that do not.

use std::collections::HashMap;

use crate::surface::Grid;

/// How far the two surveys are apart where one is not to be believed, metres.
const APART: f64 = 1.0;
/// How far down a cutting is, below the ground on both sides of it, metres.
const DEEP: f64 = 2.5;
/// How far to each side that ground is looked for, metres.
const ACROSS: f64 = 26.0;
/// How far from the cutting the road beside it is still drawn wrong for it, metres.
const ALONGSIDE: f64 = 150.0;
/// How far apart they are where they can go over into one another, metres.
const AGREED: f64 = 0.5;
/// How far what belongs together is from one another, metres.
const NEAR: f64 = 2.0;
/// The least a cutting covers, square metres.
const LEAST: f64 = 80.0;
/// The steepest the terrain is under a road, rise over run; more is a wall.
const STEEPEST: f64 = 0.35;

/// What a cell of road is to be taken for instead.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Instead {
    Height(f32),
    Wall,
}

/// The cells about cuttings and what they are instead, out of the `road`'s heights, for
/// the cells with one road on them and that no bridge. `lowest` is the lowest road of
/// every cell that has any.
pub fn cuttings(
    shape: &Grid,
    road: &HashMap<usize, f64>,
    lowest: &HashMap<usize, f64>,
    land: &dyn Fn([f64; 2]) -> Option<f64>,
) -> HashMap<usize, Instead> {
    let steep = |[x, y]: [f64; 2]| {
        let slope = |dx: f64, dy: f64| {
            let (a, b) = (land([x - dx, y - dy]), land([x + dx, y + dy]));
            a.zip(b).map_or(0.0, |(a, b)| (b - a) / 2.0)
        };
        slope(1.0, 0.0).hypot(slope(0.0, 1.0)) > STEEPEST
    };
    let reach = (NEAR / shape.cell).round() as isize;
    let window: Vec<isize> = (-reach..=reach)
        .flat_map(|dy| (-reach..=reach).map(move |dx| dy * shape.columns as isize + dx))
        .collect();

    // Whether each cell the surveys do not agree on has been come to yet.
    let mut off: HashMap<usize, bool> = HashMap::new();
    let mut deep: HashMap<usize, bool> = HashMap::new();
    for (&cell, &z) in road {
        let at = shape.centre(cell);
        let Some(ground) = land(at) else { continue };
        if (ground - z).abs() < AGREED {
            continue;
        }
        off.insert(cell, false);
        if ground > z - APART || steep(at) {
            continue;
        }
        let rises = |[dx, dy]: [f64; 2]| {
            (2..=(ACROSS / 3.0) as usize).any(|step| {
                let away = step as f64 * 3.0;
                land([at[0] + dx * away, at[1] + dy * away]).is_some_and(|it| it > ground + DEEP)
            })
        };
        let slant = std::f64::consts::FRAC_1_SQRT_2;
        let ways = [[1.0, 0.0], [slant, slant], [0.0, 1.0], [-slant, slant]];
        if (ways.into_iter()).any(|[dx, dy]| rises([dx, dy]) && rises([-dx, -dy])) {
            deep.insert(cell, false);
        }
    }

    // A road over a cutting that has the road in it as well is a bridge, whatever it is
    // called, and has its height right.
    let mut starts: Vec<usize> = deep.keys().copied().collect();
    starts.sort_unstable();
    let mut found: Vec<usize> = Vec::new();
    for start in starts {
        if deep[&start] {
            continue;
        }
        deep.insert(start, true);
        let mut patch = vec![start];
        let mut bridge = false;
        let mut next = 0;
        while next < patch.len() {
            let own = road[&patch[next]];
            for &step in &window {
                let Some(cell) = patch[next].checked_add_signed(step) else {
                    continue;
                };
                bridge |= lowest.get(&cell).is_some_and(|z| *z < own - DEEP);
                if let Some(taken @ false) = deep.get_mut(&cell) {
                    *taken = true;
                    patch.push(cell);
                }
            }
            next += 1;
        }
        if !bridge && patch.len() as f64 * shape.cell * shape.cell >= LEAST {
            found.extend(patch);
        }
    }
    if found.is_empty() {
        return HashMap::new();
    }

    // Out from the cuttings over what else the surveys do not agree on, across the
    // strip along each wall where one height happens to be the other's.
    for cell in &found {
        off.insert(*cell, true);
    }
    let mut edge = 0..found.len();
    for _ in 0..(ALONGSIDE / NEAR) as usize {
        for at in edge.clone() {
            for &step in &window {
                let Some(cell) = found[at].checked_add_signed(step) else {
                    continue;
                };
                if let Some(taken @ false) = off.get_mut(&cell) {
                    *taken = true;
                    found.push(cell);
                }
            }
        }
        edge = edge.end..found.len();
    }
    let mut about: Vec<usize> = (found.iter())
        .flat_map(|near| {
            window
                .iter()
                .filter_map(|&step| near.checked_add_signed(step))
        })
        .filter(|cell| road.contains_key(cell))
        .collect();
    about.sort_unstable();
    about.dedup();

    // The terrain's points are metres apart and make a slope of a wall. The road on a
    // slope is as high as the road it goes on from, up to where another height comes
    // the other way.
    let mut heights: HashMap<usize, Option<f64>> = HashMap::new();
    let mut front: Vec<usize> = Vec::new();
    for &cell in &about {
        let at = shape.centre(cell);
        let ground = land(at).filter(|_| !steep(at));
        heights.insert(cell, ground);
        if ground.is_some() {
            front.push(cell);
        }
    }
    let beside = [1, -1, shape.columns as isize, -(shape.columns as isize)];
    while !front.is_empty() {
        let mut next = Vec::new();
        for cell in front {
            let z = heights[&cell];
            for step in beside {
                let Some(other) = cell.checked_add_signed(step) else {
                    continue;
                };
                if let Some(empty @ None) = heights.get_mut(&other) {
                    *empty = z;
                    next.push(other);
                }
            }
        }
        front = next;
    }
    (about.iter())
        .map(|&cell| {
            let own = heights[&cell];
            let wall = beside.iter().any(|&step| {
                let other = cell
                    .checked_add_signed(step)
                    .and_then(|it| *heights.get(&it)?);
                own.zip(other).is_some_and(|(a, b)| (a - b).abs() > APART)
            });
            match own {
                Some(z) if !wall => (cell, Instead::Height(z as f32)),
                _ => (cell, Instead::Wall),
            }
        })
        .collect()
}
