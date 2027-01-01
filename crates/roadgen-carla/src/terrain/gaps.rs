//! The slivers of ground that the roads through a junction leave between them.
//!
//! A junction in the IR is its movements, each a road as wide as its lanes, and between
//! two that part and meet again there is ground that is on neither. Where that is a few
//! square metres it is no island but more of the carriageway: it is paved, at the height
//! of the roads all round it, and the land is cut out of it as it is out of them.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use roadgen_core::geometry::Point3;

use super::{sheets, Index, Lines, Polygon, Section};

/// The most of a gap that is paved, square metres. What is larger may be an island.
const LARGEST: f64 = 12.0;
/// Of what is smaller than this, nothing would be seen, square metres.
const SMALLEST: f64 = 1e-4;

/// Ground that is paved though it is on no road.
#[derive(Debug, Clone)]
pub(crate) struct Gap {
    pub positions: Vec<Point3>,
    pub triangles: Vec<[u32; 3]>,
    /// What of it the land meets.
    pub section: Arc<Section>,
}

/// The gaps among the roads of one junction, by their sections and those of its arms.
pub(crate) fn gaps(sections: &[Arc<Section>]) -> Vec<Gap> {
    let footprints: Vec<&Polygon> = sections.iter().map(|it| &it.footprint).collect();
    let roads = Index::new(&footprints);
    let lines = Lines {
        lines: sections.iter().map(|it| it.ring.clone()).collect(),
        roads: sections.len(),
        looped: true,
    };
    let Some((_, positions, triangles)) =
        (sheets(Vec::new(), &[], &lines, &roads, |_, _| 0).into_iter()).next()
    else {
        return Vec::new();
    };
    // Which triangle has each edge, the way round that it has it.
    let edges = |triangle: [u32; 3]| [0, 1, 2].map(|k| (triangle[k], triangle[(k + 1) % 3]));
    let mut of: HashMap<(u32, u32), usize> = HashMap::new();
    for (index, &triangle) in triangles.iter().enumerate() {
        of.extend(edges(triangle).map(|edge| (edge, index)));
    }
    let at = |index: u32| positions[index as usize];
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for first in 0..triangles.len() {
        if !seen.insert(first) {
            continue;
        }
        let (mut held, mut next) = (vec![first], 0);
        let mut rim: Vec<(u32, u32)> = Vec::new();
        while let Some(&index) = held.get(next) {
            next += 1;
            for (from, to) in edges(triangles[index]) {
                match of.get(&(to, from)) {
                    Some(&beside) if seen.insert(beside) => held.push(beside),
                    Some(_) => {}
                    None => rim.push((from, to)),
                }
            }
        }
        let area: f64 = (held.iter())
            .map(|&index| {
                let [a, b, c] = triangles[index].map(at);
                ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / 2.0
            })
            .sum();
        // Open to the land outside is what has an edge with no road on the other side.
        let enclosed = rim.iter().all(|&(from, to)| {
            let (a, b) = (at(from), at(to));
            let (x, y) = (b.x - a.x, b.y - a.y);
            let out = 1e-3 / x.hypot(y).max(1e-9);
            roads.contains((a.x + b.x) / 2.0 + y * out, (a.y + b.y) / 2.0 - x * out)
        });
        if !enclosed || !(SMALLEST..LARGEST).contains(&area) {
            continue;
        }
        let Some(ring) = ring_of(&rim) else {
            continue;
        };
        let mut places = HashMap::new();
        let mut own = Vec::new();
        let triangles = (held.iter())
            .map(|&index| {
                triangles[index].map(|corner| {
                    *places.entry(corner).or_insert_with(|| {
                        own.push(at(corner));
                        own.len() as u32 - 1
                    })
                })
            })
            .collect();
        let ring: Vec<Point3> = ring.into_iter().map(at).collect();
        out.push(Gap {
            positions: own,
            triangles,
            section: Arc::new(Section {
                footprint: Polygon::new(ring.iter().map(|at| [at.x, at.y]).collect()),
                ring,
                toes: Vec::new(),
            }),
        });
    }
    out
}

/// The one ring some edges make, or `None` if they make several or meet in a point.
fn ring_of(rim: &[(u32, u32)]) -> Option<Vec<u32>> {
    let next: HashMap<u32, u32> = rim.iter().copied().collect();
    let first = rim.first()?.0;
    let mut ring = vec![first];
    let mut at = *next.get(&first)?;
    while at != first {
        ring.push(at);
        at = *next.get(&at)?;
        if ring.len() > rim.len() {
            return None;
        }
    }
    (ring.len() == rim.len()).then_some(ring)
}

#[cfg(test)]
mod tests {
    use super::super::Flank;
    use super::*;

    /// A strip of road from one place to another, `half` wide to either side.
    fn strip(from: [f64; 2], to: [f64; 2], half: f64) -> Arc<Section> {
        let (x, y) = (to[0] - from[0], to[1] - from[1]);
        let by = half / x.hypot(y);
        let rail = |side: f64| Flank {
            rail: [from, to]
                .map(|[a, b]| Point3::new(a - y * by * side, b + x * by * side, 1.0))
                .into(),
            toe: Vec::new(),
        };
        Arc::new(Section::between(rail(1.0), rail(-1.0)))
    }

    /// Four strips round a square that they leave open, `side` long.
    fn round(side: f64) -> Vec<Arc<Section>> {
        let (at, far) = (side / 2.0 + 1.0, side + 5.0);
        vec![
            strip([-far, -at], [far, -at], 1.0),
            strip([-far, at], [far, at], 1.0),
            strip([-at, -far], [-at, far], 1.0),
            strip([at, -far], [at, far], 1.0),
        ]
    }

    #[test]
    fn a_small_gap_between_roads_is_paved_and_an_island_is_not() {
        let found = gaps(&round(2.0));
        let [gap] = &found[..] else {
            panic!("{} gaps", found.len())
        };
        let area: f64 = (gap.triangles.iter())
            .map(|triangle| {
                let [a, b, c] = triangle.map(|corner| gap.positions[corner as usize]);
                ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / 2.0
            })
            .sum();
        assert!((area - 4.0).abs() < 1e-6, "{area} m² of 4, face up");
        assert!(gap.positions.iter().all(|at| (at.z - 1.0).abs() < 1e-9));
        assert!(gap.section.footprint.contains(0.0, 0.0));
        assert!(gaps(&round(5.0)).is_empty(), "an island of 25 m²");
        // Open to the land on one side it is no gap.
        assert!(gaps(&round(2.0)[..3]).is_empty());
    }
}
