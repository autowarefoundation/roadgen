//! Which lanelets lie side by side as one road.
//!
//! Two lanelets are neighbours when they are drawn from the same bound, which is
//! Lanelet2's own definition of a lane that can be changed into. A bound is shared
//! whole, so a run of neighbours starts and ends together and is one cross-section.

use std::collections::HashMap;

use roadgen_core::map::TrafficHandedness;
use roadgen_core::semantics::BoundaryMarking;

use super::source::{LaneletIndex, SourceLanelet, Vertex};

/// One lane of a strip.
#[derive(Debug, Clone, Copy)]
pub struct StripLane {
    pub lanelet: LaneletIndex,
    /// Whether it runs the way the strip does.
    pub forward: bool,
}

/// Lanelets side by side, left to right as the strip runs.
#[derive(Debug, Clone)]
pub struct Strip {
    pub lanes: Vec<StripLane>,
    /// The lines between them, from the left of the first lane to the right of the
    /// last, each in the strip's own direction.
    pub edges: Vec<(Vec<Vertex>, BoundaryMarking)>,
    /// Which edge the road is laid out from: the one between the two directions,
    /// or the side of the road that would be nearest the oncoming traffic.
    pub reference: usize,
}

/// Who a bound belongs to: the lanelet, and whether it is that lanelet's left one.
type Users = HashMap<Vec<Vertex>, Vec<(LaneletIndex, bool)>>;

fn users(lanelets: &[SourceLanelet]) -> Users {
    let mut users: Users = HashMap::new();
    for (index, lanelet) in lanelets.iter().enumerate() {
        for (bound, is_left) in [(&lanelet.left, true), (&lanelet.right, false)] {
            users
                .entry(bound.undirected())
                .or_default()
                .push((index, is_left));
        }
    }
    users
}

/// Which side of the road the map drives on, by which side the oncoming lanes are.
/// `None` for a map with no two-way road in it to say.
pub fn handedness(lanelets: &[SourceLanelet]) -> Option<TrafficHandedness> {
    let (mut keep_left, mut keep_right) = (0usize, 0usize);
    for shared in users(lanelets).values() {
        match shared.as_slice() {
            [(_, true), (_, true)] => keep_right += 1,
            [(_, false), (_, false)] => keep_left += 1,
            _ => {}
        }
    }
    match keep_left.cmp(&keep_right) {
        std::cmp::Ordering::Greater => Some(TrafficHandedness::LeftHand),
        std::cmp::Ordering::Less => Some(TrafficHandedness::RightHand),
        std::cmp::Ordering::Equal => None,
    }
}

/// Every lanelet in exactly one strip. One `alone` says is a strip of its own.
pub fn strips(
    lanelets: &[SourceLanelet],
    handedness: TrafficHandedness,
    alone: impl Fn(LaneletIndex) -> bool,
) -> Vec<Strip> {
    let users = users(lanelets);
    // The lane beyond one bound of a lane, and whether it runs the same way.
    let beyond = |lane: StripLane, to_the_left: bool| -> Option<StripLane> {
        if alone(lane.lanelet) {
            return None;
        }
        // A backward lane's own left is the strip's right.
        let own_left = to_the_left == lane.forward;
        let lanelet = &lanelets[lane.lanelet];
        let bound = if own_left {
            &lanelet.left
        } else {
            &lanelet.right
        };
        let [a, b] = users.get(&bound.undirected())?.as_slice() else {
            return None;
        };
        let (other, is_its_left) = if a.0 == lane.lanelet { *b } else { *a };
        if other == lane.lanelet || alone(other) {
            return None;
        }
        // A line that is the left of one and the right of the other has both
        // running the same way.
        Some(StripLane {
            lanelet: other,
            forward: lane.forward == (is_its_left != own_left),
        })
    };

    let mut taken = vec![false; lanelets.len()];
    let mut strips = Vec::new();
    for seed in 0..lanelets.len() {
        if taken[seed] {
            continue;
        }
        taken[seed] = true;
        let start = StripLane {
            lanelet: seed,
            forward: true,
        };
        let mut lanes = std::collections::VecDeque::from([start]);
        for to_the_left in [true, false] {
            let mut lane = start;
            while let Some(next) = beyond(lane, to_the_left) {
                if std::mem::replace(&mut taken[next.lanelet], true) {
                    break;
                }
                if to_the_left {
                    lanes.push_front(next);
                } else {
                    lanes.push_back(next);
                }
                lane = next;
            }
        }
        // One road has its forward lanes on one side and its backward ones on the
        // other; where they alternate, the next road begins.
        let first_way = handedness == TrafficHandedness::LeftHand;
        let mut run: Vec<StripLane> = Vec::new();
        for lane in lanes {
            if run
                .last()
                .is_some_and(|last| last.forward != first_way && lane.forward == first_way)
            {
                strips.push(strip(lanelets, std::mem::take(&mut run), first_way));
            }
            run.push(lane);
        }
        strips.push(strip(lanelets, run, first_way));
    }
    strips
}

fn strip(lanelets: &[SourceLanelet], mut lanes: Vec<StripLane>, first_way: bool) -> Strip {
    if lanes.iter().all(|lane| !lane.forward) {
        lanes.reverse();
        for lane in &mut lanes {
            lane.forward = true;
        }
    }
    let edge = |lane: &StripLane, left: bool| {
        let lanelet = &lanelets[lane.lanelet];
        let bound = if left == lane.forward {
            &lanelet.left
        } else {
            &lanelet.right
        };
        let mut vertices = bound.vertices.clone();
        if !lane.forward {
            vertices.reverse();
        }
        (vertices, bound.marking)
    };
    let mut edges = vec![edge(&lanes[0], true)];
    edges.extend(lanes.iter().map(|lane| edge(lane, false)));
    Strip {
        reference: lanes
            .iter()
            .take_while(|lane| lane.forward == first_way)
            .count(),
        lanes,
        edges,
    }
}
