//! Tunnels through a hill and bridges over a valley, from the ground along a road that
//! is drawn over them.
//!
//! LOD1 says which ground is road and draws a road in a tunnel like any other, over
//! the hill it goes through. Its height is then the hill's, and no road is like that.
//! Where a road does lie on the ground, the ground has been made even for it. So the
//! even parts are the road, those of them that a road with the slopes of one can go
//! through, and between two of them it goes straight: under what is over that line and
//! over what is under it.

use std::ops::Range;

use crate::graph::{Plan, SHORTEST};
use crate::network::smoothed;

/// What the ground rises or falls, metres, and in how many metres of road, where it is
/// no road.
const FACE: f64 = 5.0;
const WITHIN: f64 = 12.0;
/// The least a road is even for, metres; the steepest it is there; and how far off a
/// straight line the survey of it is.
const EVEN: f64 = 24.0;
const STEEPEST: f64 = 0.2;
/// The same at an end of what is known of the road, where more of it may be cut off.
const EVEN_AT_END: f64 = 10.0;
const ROUGH: f64 = 0.5;
/// The steepest a road in a tunnel or on a bridge is from end to end, and what the
/// survey may add to the height between its two ends, metres.
const SLOPE: f64 = 0.09;
const GIVE: f64 = 2.0;
/// How long a stretch of even ground has to be to be worth another tunnel or bridge on
/// each side of it, metres, and what each metre up or down to it adds to that.
const WORTH: f64 = 40.0;
const CLIMB: f64 = 2.0;
/// What it is worth to come to where another road is, metres of even ground.
const JOINED: f64 = 100.0;
/// What it costs to say nothing of ground at an end that is no road, metres of the same.
const UNTOLD: f64 = 100.0;
/// The longest tunnel looked for, metres.
const LONGEST: f64 = 5000.0;
/// How far under a hill it is not seen to come out of a road goes on, metres, before
/// that is taken for a tunnel that is cut off by the edge of the model and not a steep
/// lane to the top, and how far under it is.
const CUT_OFF: f64 = 150.0;
const UNDER: f64 = 3.0;

/// How far over the road of a tunnel the ground is where it goes in: its height and its
/// lining.
const ROOF: f64 = 5.7;
/// How far over the ground a road is that is on a bridge, metres.
const CLEAR_OF: f64 = 2.5;

/// Where a road is under the ground or over it.
#[derive(Debug, Clone, PartialEq)]
pub struct Crossing {
    /// From where to where, as parts of the road's length.
    pub parts: [f64; 2],
    /// Whether it is on a bridge, and not in a tunnel.
    pub over: bool,
}

/// The heights of a road out of the ground's at points `step` metres apart, smoothed,
/// for a road does not climb over what a survey point beside it stands on. With
/// `through`, which says what ends of it are at another road, it goes through hills.
pub fn levelled(
    mut raw: Vec<Option<f64>>,
    step: f64,
    through: Option<[bool; 2]>,
) -> (Vec<f64>, Vec<Crossing>) {
    let ground = bridged(&raw);
    let found = through.map_or_else(Vec::new, |joined| gaps(&ground, step, joined));
    for gap in &found {
        let ends = [gap.points.start, gap.points.end - 1];
        let known = [0, 1].map(|end| gap.known[end].then(|| ground[ends[end]]));
        raw[gap.points.clone()].fill(None);
        for (end, at) in ends.into_iter().enumerate() {
            raw[at] = known[end].or(known[1 - end]);
        }
    }
    let as_plan: Vec<Plan> = bridged(&raw).iter().map(|&z| [z, 0.0]).collect();
    let level: Vec<f64> = (smoothed(&as_plan, 10.0 / step).iter())
        .map(|at| at[0])
        .collect();
    let last = (ground.len() - 1) as f64;
    let mut crossings = Vec::new();
    for gap in found {
        let mut add = |run: Range<usize>, over| {
            let parts = [run.start, run.end - 1].map(|at| at as f64 / last);
            crossings.push(Crossing { parts, over });
        };
        for run in runs(gap.points.clone(), |at| level[at] - ground[at] > CLEAR_OF) {
            add(run, true);
        }
        // In the open up to where there is room over it for a tunnel.
        for run in runs(gap.points, |at| ground[at] >= level[at] + ROOF) {
            if (run.len() - 1) as f64 * step >= SHORTEST {
                add(run, false);
            }
        }
    }
    (level, crossings)
}

/// The runs of points that something is so of.
fn runs(points: Range<usize>, is: impl Fn(usize) -> bool) -> Vec<Range<usize>> {
    let mut out: Vec<Range<usize>> = Vec::new();
    for at in points.filter(|&at| is(at)) {
        match out.last_mut() {
            Some(run) if run.end == at => run.end += 1,
            _ => out.push(at..at + 1),
        }
    }
    out
}

/// The heights with those between two that are known on a line from one to the other.
fn bridged(raw: &[Option<f64>]) -> Vec<f64> {
    let mut out = Vec::with_capacity(raw.len());
    let mut before: Option<(usize, f64)> = None;
    for (index, height) in raw.iter().enumerate() {
        if let Some(z) = *height {
            before = Some((index, z));
            out.push(z);
            continue;
        }
        let after = raw[index..].iter().position(Option::is_some);
        let after = after.and_then(|away| Some((index + away, raw[index + away]?)));
        out.push(match (before, after) {
            (Some((from, a)), Some((to, b))) => {
                a + (b - a) * (index - from) as f64 / (to - from) as f64
            }
            (Some((_, z)), None) | (None, Some((_, z))) => z,
            (None, None) => 0.0,
        });
    }
    out
}

/// The points of a road between which it does not lie on the ground, and whether its
/// height at the first and the last of them is known.
#[derive(Debug, Clone, PartialEq)]
struct Gap {
    points: Range<usize>,
    known: [bool; 2],
}

/// Where a road leaves the ground, by the height of the `ground` along it at points
/// `step` metres apart. `joined` says which of its ends are at another road.
fn gaps(ground: &[f64], step: f64, joined: [bool; 2]) -> Vec<Gap> {
    let count = ground.len();
    let span = |metres: f64| ((metres / step).round() as usize).max(1);
    let within = span(WITHIN);
    // How many faces start before each point.
    let mut faces = vec![0usize; count + 1];
    for at in 0..count {
        let face = (ground.get(at + within)).is_some_and(|z| (z - ground[at]).abs() >= FACE);
        faces[at + 1] = faces[at] + usize::from(face);
    }
    if faces[count] == 0 {
        return Vec::new();
    }
    let broken = |from: usize, to: usize| {
        let to = (to + 1).saturating_sub(within);
        to > from && faces[to] > faces[from]
    };

    let mut runs = even(ground, span(EVEN), step);
    // A road that comes to another is as high as that is.
    let short = span(EVEN_AT_END).min(count - 1);
    let ends = [&ground[..=short], &ground[count - 1 - short..]]
        .map(|end| !even(end, short, step).is_empty());
    if runs.first().is_none_or(|run| run.start > 0) {
        if ends[0] && runs.first().is_none_or(|run| run.start > short) {
            runs.insert(0, 0..short + 1);
        } else if joined[0] {
            runs.insert(0, 0..1);
        }
    }
    if runs.last().is_none_or(|run| run.end < count) {
        let from = count - 1 - short;
        if ends[1] && runs.last().is_none_or(|run| run.end <= from) {
            runs.push(from..count);
        } else if joined[1] {
            runs.push(count - 1..count);
        }
    }
    // The way through them that has the most even ground to it.
    let mut best: Vec<(f64, Option<usize>)> = Vec::with_capacity(runs.len());
    for (to, run) in runs.iter().enumerate() {
        let meets = (joined[0] && run.start == 0) as u8 + (joined[1] && run.end == count) as u8;
        let own = (run.len() - 1) as f64 * step + JOINED * f64::from(meets);
        let untold = |from, to| if broken(from, to) { UNTOLD } else { 0.0 };
        let mut most = (own - untold(0, run.start), None);
        for from in (0..to).rev() {
            let (leave, reach) = (runs[from].end - 1, run.start);
            let length = (reach - leave) as f64 * step;
            if length > LONGEST {
                break;
            }
            let rise = (ground[reach] - ground[leave]).abs();
            let cost = if !broken(leave, reach) {
                // Steeper than a street, and not so steep as to be a wall.
                if rise > STEEPEST * 1.25 * length + 1.0 {
                    continue;
                }
                0.0
            } else if rise <= SLOPE * length + GIVE {
                WORTH + CLIMB * rise
            } else {
                continue;
            };
            let value = best[from].0 + own - cost;
            if value > most.0 {
                most = (value, Some(from));
            }
        }
        best.push(most);
    }
    let value = |at: usize| {
        let rest = broken(runs[at].end - 1, count - 1);
        best[at].0 - if rest { UNTOLD } else { 0.0 }
    };
    let last = (0..runs.len()).max_by(|&a, &b| value(a).total_cmp(&value(b)));
    let mut way: Vec<usize> = std::iter::successors(last, |&at| best[at].1).collect();
    way.reverse();
    let (Some(&first), Some(&last)) = (way.first(), way.last()) else {
        return Vec::new();
    };

    let mut out = Vec::new();
    // Beyond the first and the last of them there is a tunnel if the road ends under a
    // hill, and otherwise nothing is known.
    let under = |mouth: usize, points: Range<usize>| {
        points.len() as f64 * step > CUT_OFF
            && points.filter(|at| at.abs_diff(mouth) > within).all(|at| {
                let away = at.abs_diff(mouth) as f64 * step;
                ground[at] >= ground[mouth] + (SLOPE * away).min(20.0) + UNDER
            })
    };
    let mouth = runs[first].start;
    if !joined[0] && broken(0, mouth) && under(mouth, 0..mouth) {
        out.push(Gap {
            points: 0..mouth + 1,
            known: [false, true],
        });
    }
    for pair in way.windows(2) {
        let (leave, reach) = (runs[pair[0]].end - 1, runs[pair[1]].start);
        if broken(leave, reach) {
            out.push(Gap {
                points: leave..reach + 1,
                known: [true; 2],
            });
        }
    }
    let mouth = runs[last].end - 1;
    if !joined[1] && broken(mouth, count - 1) && under(mouth, mouth + 1..count) {
        out.push(Gap {
            points: mouth..count,
            known: [true, false],
        });
    }
    out
}

/// The runs of points the ground is even over.
fn even(ground: &[f64], window: usize, step: f64) -> Vec<Range<usize>> {
    let n = (window + 1) as f64;
    let middle = window as f64 / 2.0;
    let spread: f64 = (0..=window).map(|i| (i as f64 - middle).powi(2)).sum();
    let mut runs: Vec<Range<usize>> = Vec::new();
    for (start, held) in ground.windows(window + 1).enumerate() {
        let mean = held.iter().sum::<f64>() / n;
        let slope = (held.iter().enumerate())
            .map(|(i, z)| (i as f64 - middle) * z)
            .sum::<f64>()
            / spread;
        let off = (held.iter().enumerate())
            .map(|(i, z)| (z - mean - slope * (i as f64 - middle)).abs())
            .fold(0.0, f64::max);
        if slope.abs() > STEEPEST * step || off > ROUGH {
            continue;
        }
        let end = start + window + 1;
        match runs.last_mut() {
            // One that goes on from it at the same height, and not a step up.
            Some(run) if start < run.end => run.end = end,
            _ => runs.push(start..end),
        }
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ground at every metre through points given as station and height.
    fn ground(points: &[[f64; 2]]) -> Vec<f64> {
        let end = points[points.len() - 1][0] as usize;
        (0..=end)
            .map(|at| {
                let at = at as f64;
                let next = points.iter().position(|p| p[0] >= at).unwrap().max(1);
                let ([a, p], [b, q]) = (points[next - 1], points[next]);
                p + (q - p) * (at - a) / (b - a)
            })
            .collect()
    }

    #[test]
    fn a_hill_between_two_ends_of_a_level_road_is_gone_through() {
        let hill = ground(&[
            [0., 20.],
            [100., 21.],
            [130., 45.],
            [250., 60.],
            [280., 23.],
            [380., 24.],
        ]);
        let found = gaps(&hill, 1.0, [false; 2]);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].known, [true; 2]);
        assert!((97..=103).contains(&found[0].points.start), "{found:?}");
        assert!((277..=284).contains(&found[0].points.end), "{found:?}");
    }

    #[test]
    fn a_steep_street_and_a_terrace_are_not() {
        // A quarter up and down, as streets are in a town on a hillside.
        let street = ground(&[[0., 20.], [100., 45.], [200., 20.]]);
        assert!(gaps(&street, 1.0, [false; 2]).is_empty());
        // A step up that is not come down again.
        let step = ground(&[[0., 20.], [50., 20.], [60., 28.], [90., 28.]]);
        assert!(gaps(&step, 1.0, [false; 2]).is_empty());
    }

    #[test]
    fn a_valley_is_gone_over_and_its_bottom_is_not_the_road() {
        // Out of one tunnel, over a stream and into another.
        let valley = ground(&[
            [0., 40.],
            [60., 41.],
            [90., 80.],
            [200., 70.],
            [230., 12.],
            [262., 12.],
            [280., 42.],
            [400., 44.],
        ]);
        let found = gaps(&valley, 1.0, [false; 2]);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].points.start < 70 && found[0].points.end > 270,
            "{found:?}"
        );
    }

    #[test]
    fn a_tunnel_the_model_ends_in_has_one_mouth() {
        let hill = ground(&[[0., 20.], [100., 20.], [130., 50.], [300., 120.]]);
        assert_eq!(gaps(&hill, 1.0, [false; 2])[0].known, [true, false]);
        let back: Vec<f64> = hill.into_iter().rev().collect();
        let found = gaps(&back, 1.0, [false; 2]);
        assert_eq!((found.len(), found[0].known), (1, [false, true]));
    }
}
