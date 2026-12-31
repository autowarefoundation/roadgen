//! The ends of roads, and how they face one another.

use roadgen_core::geometry::{Curve3, Point3};

use crate::graph::Plan;
use crate::network::Planned;

/// One end of a road.
pub struct End {
    pub road: usize,
    /// 0 for where it starts, 1 for where it ends.
    pub end: usize,
    pub at: Point3,
    /// The way on out of the road there, a unit vector.
    pub out: Plan,
}

/// How one end lies to another.
pub struct Facing {
    /// How far off it is, and how much of that is ahead and how much to a side.
    pub away: f64,
    pub ahead: f64,
    pub aside: f64,
    /// The cosine between the ways out of the two: -1 where they face each other.
    pub facing: f64,
}

impl End {
    pub fn of(road: usize, end: usize, line: &Curve3) -> Option<End> {
        let (tangent, at, sign) = if end == 0 {
            (line.start_tangent(), line.start_point(), -1.0)
        } else {
            (line.end_tangent(), line.end_point(), 1.0)
        };
        let tangent = tangent.ok()?;
        let run = tangent.x().hypot(tangent.y()).max(1e-9) * sign;
        let out = [tangent.x() / run, tangent.y() / run];
        Some(End { road, end, at, out })
    }

    /// The place `away` metres on from it.
    pub fn beyond(&self, away: f64) -> Plan {
        [
            self.at.x + self.out[0] * away,
            self.at.y + self.out[1] * away,
        ]
    }

    pub fn to(&self, other: &End) -> Facing {
        let between = [other.at.x - self.at.x, other.at.y - self.at.y];
        Facing {
            away: between[0].hypot(between[1]),
            ahead: self.out[0] * between[0] + self.out[1] * between[1],
            aside: (self.out[0] * between[1] - self.out[1] * between[0]).abs(),
            facing: self.out[0] * other.out[0] + self.out[1] * other.out[1],
        }
    }
}

/// The ends that are at no junction.
pub fn open(planned: &[Planned]) -> Vec<End> {
    (planned.iter().enumerate())
        .flat_map(|(road, plan)| [0, 1].map(|end| (road, end, plan)))
        .filter(|(_, end, plan)| plan.junctions[*end].is_none())
        .filter_map(|(road, end, plan)| End::of(road, end, &plan.spec.reference_line))
        .collect()
}

/// The pairs of ends that `cost` has something to say of, the cheapest first.
pub fn pairs(
    ends: &[End],
    cost: impl Fn((usize, &End), (usize, &End)) -> Option<f64>,
) -> Vec<(usize, usize)> {
    let mut found: Vec<(f64, usize, usize)> = Vec::new();
    for one in ends.iter().enumerate() {
        for other in ends.iter().enumerate() {
            if let Some(cost) = cost(one, other) {
                found.push((cost, one.0, other.0));
            }
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    found.into_iter().map(|(_, a, b)| (a, b)).collect()
}
