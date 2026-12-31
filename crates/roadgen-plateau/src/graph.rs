//! The skeleton of the road surface as a graph, and which of it is road and which is
//! junction.
//!
//! A skeleton knows nothing of junctions: where two streets cross it has a point, and
//! where two dual carriageways cross it has four. What makes a stretch of it a road is
//! that the surface is a road's width across there; from the nodes up to that is
//! junction, and a stretch with nothing left between its two nodes puts both in the
//! same one.

use std::collections::{BTreeMap, HashMap};

use crate::surface::Grid;

pub type Plan = [f64; 2];

pub fn apart(a: Plan, b: Plan) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// A dead end no further beyond the edge of the road it leaves than this is the
/// surface's outline rather than a street, metres.
const STUB: f64 = 8.0;
/// The shortest road left between two junctions, metres.
pub const SHORTEST: f64 = 8.0;
/// A way out of a junction and back into it no longer than this goes round an island.
const ROUND_AN_ISLAND: f64 = 60.0;
/// The furthest a junction reaches along a road because of how wide the others are.
const FURTHEST_CUT: f64 = 30.0;
/// How far a mouth is set back from where the surfaces meet, for a turn to have room.
const SETBACK: f64 = 2.0;

/// A stretch of skeleton between two nodes.
#[derive(Debug, Clone)]
pub struct Edge {
    pub nodes: [usize; 2],
    pub line: Vec<Plan>,
    /// Half the width of the surface at each point of the line.
    pub reach: Vec<f64>,
    length: f64,
}

impl Edge {
    fn new(nodes: [usize; 2], line: Vec<Plan>, reach: Vec<f64>) -> Edge {
        let length = length(&line);
        Edge {
            nodes,
            line,
            reach,
            length,
        }
    }

    pub fn stations(&self) -> Vec<f64> {
        stations(&self.line)
    }

    fn reverse(&mut self) {
        self.nodes.reverse();
        self.line.reverse();
        self.reach.reverse();
    }
}

#[derive(Debug, Default)]
pub struct Graph {
    pub nodes: Vec<Plan>,
    pub edges: Vec<Edge>,
    /// Closed roads that meet no other.
    pub rings: usize,
}

/// A stretch of road between the junctions at its ends, where there are any.
#[derive(Debug, Clone)]
pub struct Stretch {
    pub line: Vec<Plan>,
    /// The typical width of the surface along it, metres.
    pub width: f64,
    pub junctions: [Option<usize>; 2],
}

impl Graph {
    pub fn trace(grid: &Grid, distances: &[f32], skeleton: &[bool]) -> Graph {
        let set: Vec<usize> = (0..skeleton.len())
            .filter(|&index| skeleton[index])
            .collect();
        let is_node = |index: usize| grid.neighbours(index, skeleton).count() != 2;
        let mut graph = Graph::default();
        let mut node_of: HashMap<usize, usize> = HashMap::new();
        for &index in &set {
            if node_of.contains_key(&index) || !is_node(index) {
                continue;
            }
            let id = graph.nodes.len();
            node_of.insert(index, id);
            let mut members = vec![index];
            let mut next = 0;
            while let Some(&member) = members.get(next) {
                next += 1;
                for beside in grid.neighbours(member, skeleton) {
                    if !node_of.contains_key(&beside) && is_node(beside) {
                        node_of.insert(beside, id);
                        members.push(beside);
                    }
                }
            }
            let sum = members
                .iter()
                .map(|&m| grid.centre(m))
                .fold([0.0; 2], |s, p| [s[0] + p[0], s[1] + p[1]]);
            let count = members.len() as f64;
            graph.nodes.push([sum[0] / count, sum[1] / count]);
        }
        // Half a cell less, for the distance is to the middle of a cell outside.
        let reach = |index: usize| f64::from(distances[index]) - grid.cell / 2.0;
        let reach_at = |at: Plan| grid.index_at(at).map_or(0.0, reach);
        let mut walked = vec![false; skeleton.len()];
        for &start in &set {
            let Some(&from) = node_of.get(&start) else {
                continue;
            };
            for first in grid.neighbours(start, skeleton) {
                if node_of.contains_key(&first) || walked[first] {
                    continue;
                }
                let mut line = vec![graph.nodes[from]];
                let mut widths = vec![reach_at(graph.nodes[from])];
                let (mut before, mut here) = (start, first);
                let to = loop {
                    walked[here] = true;
                    line.push(grid.centre(here));
                    widths.push(reach(here));
                    let Some(next) = grid.neighbours(here, skeleton).find(|&n| n != before) else {
                        break from;
                    };
                    if let Some(&to) = node_of.get(&next) {
                        break to;
                    }
                    if walked[next] {
                        break from;
                    }
                    (before, here) = (here, next);
                };
                line.push(graph.nodes[to]);
                widths.push(reach_at(graph.nodes[to]));
                graph.edges.push(Edge::new([from, to], line, widths));
            }
        }
        for &start in &set {
            if walked[start] || node_of.contains_key(&start) {
                continue;
            }
            graph.rings += 1;
            let mut next = vec![start];
            walked[start] = true;
            while let Some(here) = next.pop() {
                for beside in grid.neighbours(here, skeleton) {
                    if !walked[beside] && !node_of.contains_key(&beside) {
                        walked[beside] = true;
                        next.push(beside);
                    }
                }
            }
        }
        graph
    }

    fn degrees(&self) -> Vec<usize> {
        let mut out = vec![0; self.nodes.len()];
        for edge in &self.edges {
            for node in edge.nodes {
                out[node] += 1;
            }
        }
        out
    }

    /// Takes off what the corners of the outline put on, shortest first, joining the
    /// two stretches left wherever that leaves two.
    pub fn prune(&mut self) {
        loop {
            let degrees = self.degrees();
            let shortest = self
                .edges
                .iter()
                .enumerate()
                .filter_map(|(index, edge)| {
                    let [a, b] = edge.nodes;
                    let root = match (degrees[a], degrees[b]) {
                        (1, other) if other > 1 => edge.reach[edge.reach.len() - 1],
                        (other, 1) if other > 1 => edge.reach[0],
                        _ => return None,
                    };
                    let length = edge.length;
                    (length < root + STUB).then_some((length, index))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((_, index)) = shortest else { break };
            let nodes = self.edges.swap_remove(index).nodes;
            for node in nodes {
                self.join_at(node);
            }
        }
        for node in 0..self.nodes.len() {
            self.join_at(node);
        }
    }

    /// Makes one stretch of the two that meet at a node nothing else does.
    fn join_at(&mut self, node: usize) {
        let at: Vec<usize> = (0..self.edges.len())
            .filter(|&index| self.edges[index].nodes.contains(&node))
            .collect();
        let [one, other] = at[..] else { return };
        if [one, other]
            .iter()
            .any(|&e| self.edges[e].nodes == [node; 2])
        {
            return;
        }
        let mut second = self.edges.swap_remove(other);
        let first = &mut self.edges[one];
        if first.nodes[1] != node {
            first.reverse();
        }
        if second.nodes[0] != node {
            second.reverse();
        }
        first.nodes[1] = second.nodes[1];
        first.line.extend(second.line.into_iter().skip(1));
        first.reach.extend(second.reach.into_iter().skip(1));
        first.length = length(&first.line);
    }

    /// Divides the graph into roads and junctions. The second is how many junctions'
    /// numbers are in use.
    pub fn stretches(&self) -> (Vec<Stretch>, usize) {
        let degrees = self.degrees();
        let halves: Vec<f64> = self.edges.iter().map(half_width).collect();
        let mut arms: BTreeMap<usize, Vec<(usize, Plan)>> = BTreeMap::new();
        for (index, edge) in self.edges.iter().enumerate() {
            for (end, node) in edge.nodes.into_iter().enumerate() {
                if degrees[node] > 2 {
                    arms.entry(node)
                        .or_default()
                        .push((index, way_out(edge, end)));
                }
            }
        }
        let mut group: Vec<usize> = (0..self.nodes.len()).collect();
        fn find(group: &mut [usize], mut node: usize) -> usize {
            while group[node] != node {
                group[node] = group[group[node]];
                node = group[node];
            }
            node
        }
        let mut kept = Vec::new();
        for (index, edge) in self.edges.iter().enumerate() {
            let stations = edge.stations();
            let length = stations[stations.len() - 1];
            let mut cuts = [0.0; 2];
            for (end, node) in edge.nodes.into_iter().enumerate() {
                cuts[end] = match arms.get(&node) {
                    Some(arms) => {
                        let by_width = clear_of(index, way_out(edge, end), arms, &halves);
                        by_width.max(settled(edge, &stations, end)) + SETBACK
                    }
                    None => dead_end(edge, &stations, end, halves[index]),
                };
            }
            if length - cuts[0] - cuts[1] < SHORTEST {
                if edge.nodes.iter().all(|node| arms.contains_key(node)) {
                    let [a, b] = edge.nodes.map(|node| find(&mut group, node));
                    group[a.max(b)] = a.min(b);
                }
                continue;
            }
            kept.push((index, cuts, stations));
        }
        let mut numbers: BTreeMap<usize, usize> = BTreeMap::new();
        let mut out = Vec::new();
        for (index, cuts, stations) in kept {
            let edge = &self.edges[index];
            let junctions = edge.nodes.map(|node| {
                arms.contains_key(&node).then(|| {
                    let next = numbers.len();
                    *numbers.entry(find(&mut group, node)).or_insert(next)
                })
            });
            let length = stations[stations.len() - 1];
            if junctions[0].is_some() && junctions[0] == junctions[1] && length < ROUND_AN_ISLAND {
                continue;
            }
            out.push(Stretch {
                line: between(&edge.line, &stations, cuts[0], length - cuts[1]),
                width: 2.0 * halves[index],
                junctions,
            });
        }
        (out, numbers.len())
    }
}

/// Half the width of the road a stretch is, from the narrower half of it: near a
/// junction the surface only widens.
fn half_width(edge: &Edge) -> f64 {
    let mut reach = edge.reach.clone();
    reach.sort_by(f64::total_cmp);
    reach[(reach.len() * 2) / 5]
}

/// The way a stretch leaves the node at one of its ends, a unit vector, taken far
/// enough out to be clear of the bend a skeleton has where it meets another.
fn way_out(edge: &Edge, end: usize) -> Plan {
    let count = edge.line.len();
    let at = |step: usize| if end == 0 { step } else { count - 1 - step };
    let reach = edge.reach[at(0)];
    let place = |distance: f64| {
        let mut gone = 0.0;
        for step in 1..count {
            gone += apart(edge.line[at(step - 1)], edge.line[at(step)]);
            if gone >= distance {
                return edge.line[at(step)];
            }
        }
        edge.line[at(count - 1)]
    };
    let (near, far) = (place(reach), place(reach + 12.0));
    let (from, to) = if apart(near, far) > 1.0 {
        (near, far)
    } else {
        (edge.line[at(0)], far)
    };
    let length = apart(from, to).max(1e-9);
    [(to[0] - from[0]) / length, (to[1] - from[1]) / length]
}

/// How far out along an arm its edges are clear of every other arm's.
fn clear_of(arm: usize, way: Plan, arms: &[(usize, Plan)], halves: &[f64]) -> f64 {
    let own = halves[arm];
    arms.iter()
        .filter(|(other, theirs)| *other != arm || *theirs != way)
        .map(|(other, theirs)| {
            let cos = way[0] * theirs[0] + way[1] * theirs[1];
            let sin = (way[0] * theirs[1] - way[1] * theirs[0]).abs();
            // The road straight on is in nobody's way, and one that leaves at a sharp
            // angle is clear where the surface has divided.
            if sin < 0.35 {
                return 0.0;
            }
            ((halves[*other] + own * cos) / sin).min(FURTHEST_CUT)
        })
        .fold(0.0, f64::max)
}

/// How far along a stretch the surface stops narrowing: where the corners the
/// junction's edges are cut to have ended and the road has begun.
fn settled(edge: &Edge, stations: &[f64], end: usize) -> f64 {
    const AHEAD: f64 = 8.0;
    let length = stations[stations.len() - 1];
    let count = stations.len();
    let at = |step: usize| if end == 0 { step } else { count - 1 - step };
    let station = |step: usize| (stations[at(step)] - stations[at(0)]).abs();
    for step in 0..count {
        let here = station(step);
        if here > length / 2.0 {
            break;
        }
        let ahead = (step..count)
            .take_while(|&next| station(next) <= here + AHEAD)
            .map(|next| edge.reach[at(next)])
            .fold(f64::INFINITY, f64::min);
        if edge.reach[at(step)] <= ahead * 1.06 + 0.25 {
            return here;
        }
    }
    length / 2.0
}

/// How much of a dead end is the skeleton turning into a corner of the outline.
fn dead_end(edge: &Edge, stations: &[f64], end: usize, half: f64) -> f64 {
    let length = stations[stations.len() - 1];
    let count = stations.len();
    let at = |step: usize| if end == 0 { step } else { count - 1 - step };
    (0..count)
        .find(|&step| edge.reach[at(step)] >= 0.9 * half)
        .map_or(length, |step| (stations[at(step)] - stations[at(0)]).abs())
}

pub fn length(line: &[Plan]) -> f64 {
    line.windows(2).map(|p| apart(p[0], p[1])).sum()
}

/// How far along a line each of its points is.
pub fn stations(line: &[Plan]) -> Vec<f64> {
    let mut out = vec![0.0];
    for pair in line.windows(2) {
        out.push(out[out.len() - 1] + apart(pair[0], pair[1]));
    }
    out
}

/// The place on a line at a station of it.
pub fn place(line: &[Plan], stations: &[f64], station: f64) -> Plan {
    let next = stations
        .partition_point(|&held| held < station)
        .clamp(1, line.len() - 1);
    let (a, b) = (stations[next - 1], stations[next]);
    let t = if b > a { (station - a) / (b - a) } else { 0.0 };
    let (p, q) = (line[next - 1], line[next]);
    [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]
}

/// The part of a line between two stations of it.
pub fn between(line: &[Plan], stations: &[f64], from: f64, to: f64) -> Vec<Plan> {
    let mut out = vec![place(line, stations, from)];
    for (index, &station) in stations.iter().enumerate() {
        if station > from + 1e-6 && station < to - 1e-6 {
            out.push(line[index]);
        }
    }
    out.push(place(line, stations, to));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::Ring;

    fn graph_of(rectangles: &[[f64; 4]]) -> Graph {
        let mut grid = Grid::new([-100.0, -100.0, 100.0, 100.0], 0.5);
        for &[west, south, east, north] in rectangles {
            let ring: Ring = vec![[west, south], [east, south], [east, north], [west, north]];
            grid.fill(&[ring], 1);
        }
        let distances = grid.distances();
        let skeleton = grid.skeleton(&distances);
        let mut graph = Graph::trace(&grid, &distances, &skeleton);
        graph.prune();
        graph
    }

    #[test]
    fn a_street_on_its_own_is_one_road_and_no_junction() {
        let (roads, junctions) = graph_of(&[[-80.0, -4.0, 80.0, 4.0]]).stretches();
        assert_eq!((roads.len(), junctions), (1, 0));
        assert!((roads[0].width - 8.0).abs() < 0.6, "{}", roads[0].width);
        assert_eq!(roads[0].junctions, [None, None]);
    }

    #[test]
    fn two_streets_that_cross_are_four_roads_and_one_junction() {
        let graph = graph_of(&[[-80.0, -4.0, 80.0, 4.0], [-3.0, -80.0, 3.0, 80.0]]);
        let (roads, junctions) = graph.stretches();
        assert_eq!((roads.len(), junctions), (4, 1));
        for road in &roads {
            let mouth = if road.junctions[0].is_some() {
                road.line[0]
            } else {
                road.line[road.line.len() - 1]
            };
            let out = apart(mouth, [0.0, 0.0]);
            assert!((4.0..12.0).contains(&out), "the mouth is {out} m out");
        }
    }

    #[test]
    fn a_dual_carriageway_crossed_is_one_junction() {
        let graph = graph_of(&[
            [-80.0, 2.0, 80.0, 9.0],
            [-80.0, -9.0, 80.0, -2.0],
            [-4.0, -80.0, 4.0, 80.0],
        ]);
        let (roads, junctions) = graph.stretches();
        assert_eq!((roads.len(), junctions), (6, 1));
    }

    #[test]
    fn a_side_street_leaves_the_road_it_joins_in_two() {
        let graph = graph_of(&[[-80.0, -5.0, 80.0, 5.0], [-3.0, 0.0, 3.0, 80.0]]);
        let (roads, junctions) = graph.stretches();
        assert_eq!((roads.len(), junctions), (3, 1));
    }
}
