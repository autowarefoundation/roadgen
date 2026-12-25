//! The land as a TIN: a constrained Delaunay triangulation of the ground's points,
//! with every edge the land breaks along kept as an edge of it.
//!
//! The breaklines go in last, after every free point, and the triangulation is then
//! asked which of their segments it actually kept. A segment can fail to become an
//! edge — it would cross another breakline, or a point lies exactly on it — and
//! such a segment is left out of the breakline rather than left in it untrue: the
//! invariant the IR states is that every segment of a breakline is an edge of its
//! surface, and this is the one place that can make it so.

use std::sync::Arc;

use roadgen_core::geometry::{Point3, Polyline3};
use roadgen_core::terrain::{Patch, Tin, TinError};
use spade::handles::FixedVertexHandle;
use spade::{ConstrainedDelaunayTriangulation, HasPosition, Point2, Triangulation};

use crate::blocks::{each, place, rim, Bare, Block, Held, Key, Keyed, Place, Seams, Within};

/// A line the land breaks along, before it is triangulated.
pub struct Constraint {
    /// What it is the edge of: `crest`, `toe`, `road_edge`.
    pub kind: String,
    /// The identifier it is published under, before any split; see [`Breakline`].
    pub key: String,
    pub points: Vec<Point3>,
    /// Whether its last vertex joins back to its first.
    pub closed: bool,
}

/// A breakline as triangulated: the stretch of a constraint the TIN kept whole.
pub struct Breakline {
    pub kind: String,
    /// The constraint's key, with `/<n>` after it when the constraint came out in
    /// several pieces.
    pub key: String,
    pub line: Polyline3,
}

struct Vertex {
    at: Point3,
}

impl HasPosition for Vertex {
    type Scalar = f64;

    fn position(&self) -> Point2<f64> {
        Point2::new(self.at.x, self.at.y)
    }
}

/// One block of the land, triangulated.
#[derive(Debug)]
pub struct Triangulated {
    patch: Arc<Patch>,
    /// Each stretch of a constraint in the block: its nodes, and of every segment between
    /// two of them whether it is an edge.
    runs: Vec<(Vec<Point3>, Vec<bool>)>,
}

/// [`build`], a block at a time, each a function of what is in it and on its edges: the
/// blocks `kept` has of the same are not worked out again.
///
/// `constraints` are thinned already and cut where they cross a seam, and `bare` is every
/// block's, in the order of [`Seams::blocks`].
pub(crate) fn build_in_blocks(
    seams: &Seams,
    constraints: &[Constraint],
    bare: &[Arc<Bare>],
    kept: &Held<Place, Result<Triangulated, TinError>>,
) -> Result<(Tin, Vec<Breakline>), TinError> {
    /// All that a block is triangulated from, and which stretch of which line each run is.
    struct Input<'a> {
        bounds: [f64; 4],
        rim: Vec<Point3>,
        free: &'a [Point3],
        runs: Vec<Vec<Point3>>,
        of: Vec<(usize, usize)>,
    }
    let shared = seams.share(constraints.iter().map(|constraint| &constraint.points[..]));
    let blocks: Vec<(Block, &Arc<Bare>)> = seams.blocks().zip(bare).collect();
    let inputs: Vec<(Input, Key)> = each(&blocks, |&(block, bare)| {
        let bounds = seams.bounds(block);
        let nothing = Within::default();
        let within = shared.get(&block).unwrap_or(&nothing);
        let of = within.runs.iter().map(|(line, run)| (*line, run.first));
        let runs = within.runs.iter().map(|(_, run)| run.points.clone());
        let mut runs: Vec<Vec<Point3>> = runs.collect();
        let rim = rim(bounds, bare.corners, &bare.stops, &within.marks, &mut runs);
        let mut key = Keyed::new();
        key.points(&rim).points(&bare.free);
        for run in &runs {
            key.points(run);
        }
        let input = Input {
            bounds,
            rim,
            free: &bare.free,
            runs,
            of: of.collect(),
        };
        (input, key.done())
    });
    let wanted: Vec<(Place, Key)> = inputs
        .iter()
        .map(|(input, key)| (place(input.bounds), *key))
        .collect();
    let made = kept.renew(&wanted, |index| {
        let input = &inputs[index].0;
        triangulate(input.bounds, &input.rim, input.free, &input.runs)
    });

    let mut patches = Vec::with_capacity(made.len());
    // Every constraint's stretches, from its start.
    let mut stretches: Vec<Vec<_>> = constraints.iter().map(|_| Vec::new()).collect();
    for (block, (input, _)) in made.iter().zip(&inputs) {
        let block = block.as_ref().as_ref().map_err(Clone::clone)?;
        patches.push(block.patch.clone());
        for (&(line, first), run) in input.of.iter().zip(&block.runs) {
            stretches[line].push((first, run));
        }
    }
    let mut breaklines = Vec::new();
    for (constraint, mut stretches) in constraints.iter().zip(stretches) {
        stretches.sort_by_key(|&(first, _)| first);
        let (mut points, mut segments): (Vec<Point3>, Vec<bool>) = Default::default();
        for (_, (own, edges)) in stretches {
            // Where one ends the next begins.
            let joined = points.last().is_some_and(|last| own.first() == Some(last));
            if !joined && !points.is_empty() {
                segments.push(false);
            }
            points.extend(&own[usize::from(joined)..]);
            segments.extend(edges);
        }
        let closed = constraint.closed && points.len() > 1 && points.last() == points.first();
        if closed {
            points.pop();
        }
        publish(
            constraint,
            pieces(&points, &segments, closed),
            &mut breaklines,
        );
    }
    Ok((Tin::of_patches(patches)?, breaklines))
}

fn triangulate(
    bounds: [f64; 4],
    rim: &[Point3],
    free: &[Point3],
    runs: &[Vec<Point3>],
) -> Result<Triangulated, TinError> {
    let points = rim.iter().chain(free).map(|&at| Vertex { at }).collect();
    let mut cdt = ConstrainedDelaunayTriangulation::<Vertex>::bulk_load(points).unwrap_or_default();
    let handles = insert(&mut cdt, runs);
    let kept = constrain(&mut cdt, &handles, |_| false);
    let (nodes, triangles) = faces(&cdt);
    let runs = handles
        .iter()
        .zip(kept)
        .map(|(own, segments)| (own.iter().map(|h| nodes[h.index()]).collect(), segments))
        .collect();
    let patch = Arc::new(Patch::new(bounds, nodes, triangles)?);
    // Validation asks, and here there are threads to find out on.
    patch.flaws();
    Ok(Triangulated { patch, runs })
}

/// Triangulates `free` and `constraints` into one TIN, and says which stretches of
/// each constraint are edges of it.
pub fn build(
    free: Vec<Point3>,
    constraints: Vec<Constraint>,
) -> Result<(Tin, Vec<Breakline>), TinError> {
    let mut cdt: ConstrainedDelaunayTriangulation<Vertex> =
        ConstrainedDelaunayTriangulation::bulk_load(
            free.into_iter().map(|at| Vertex { at }).collect(),
        )
        .unwrap_or_default();

    // Every constraint's vertices first, then its segments: a vertex that lands on
    // a segment already constrained would split it.
    let constraints: Vec<Constraint> = constraints
        .into_iter()
        .map(|constraint| Constraint {
            points: thinned(&constraint.points, constraint.closed),
            ..constraint
        })
        .collect();
    let lines: Vec<&[Point3]> = constraints.iter().map(|c| &c.points[..]).collect();
    let handles = insert(&mut cdt, &lines);
    let kept = constrain(&mut cdt, &handles, |index| constraints[index].closed);
    let (nodes, triangles) = faces(&cdt);

    let mut breaklines = Vec::new();
    for ((constraint, own), segments) in constraints.iter().zip(&handles).zip(&kept) {
        let pieces = pieces(own, segments, constraint.closed)
            .into_iter()
            .map(|piece| piece.iter().map(|h| nodes[h.index()]).collect())
            .collect();
        publish(constraint, pieces, &mut breaklines);
    }
    Ok((Tin::new(nodes, triangles)?, breaklines))
}

type Triangles = ConstrainedDelaunayTriangulation<Vertex>;

/// Puts every line's vertices in, and says which vertex of the triangulation each is.
fn insert(cdt: &mut Triangles, lines: &[impl AsRef<[Point3]>]) -> Vec<Vec<FixedVertexHandle>> {
    let mut handles: Vec<Vec<FixedVertexHandle>> = Vec::with_capacity(lines.len());
    for line in lines {
        let mut own = Vec::with_capacity(line.as_ref().len());
        for &at in line.as_ref() {
            if let Ok(handle) = cdt.insert(Vertex { at }) {
                if own.last() != Some(&handle) {
                    own.push(handle);
                }
            }
        }
        handles.push(own);
    }
    handles
}

/// Constrains every line's segments, and says of each whether it is an edge.
fn constrain(
    cdt: &mut Triangles,
    handles: &[Vec<FixedVertexHandle>],
    closed: impl Fn(usize) -> bool,
) -> Vec<Vec<bool>> {
    let mut kept: Vec<Vec<bool>> = Vec::with_capacity(handles.len());
    for (index, own) in handles.iter().enumerate() {
        let mut segments = Vec::new();
        let count = own.len();
        let pairs = if closed(index) && count > 2 {
            count
        } else {
            count.saturating_sub(1)
        };
        for index in 0..pairs {
            let (from, to) = (own[index], own[(index + 1) % count]);
            let ok = from != to && cdt.can_add_constraint(from, to) && cdt.add_constraint(from, to);
            segments.push(ok);
        }
        kept.push(segments);
    }
    // A segment that went in may still not be one edge — a vertex lying on it splits
    // it into two — and only one edge is a breakline segment.
    for (own, segments) in handles.iter().zip(kept.iter_mut()) {
        let count = own.len();
        for (index, ok) in segments.iter_mut().enumerate() {
            if *ok {
                let (from, to) = (own[index], own[(index + 1) % count]);
                *ok = cdt.get_edge_from_neighbors(from, to).is_some();
            }
        }
    }
    kept
}

/// The nodes in the triangulation's own order, so a handle's index is its node, and the
/// triangles that are more than a sliver.
fn faces(cdt: &Triangles) -> (Vec<Point3>, Vec<[u32; 3]>) {
    let nodes: Vec<Point3> = cdt.vertices().map(|vertex| vertex.data().at).collect();
    let triangles: Vec<[u32; 3]> = cdt
        .inner_faces()
        .map(|face| face.vertices().map(|vertex| vertex.fix().index() as u32))
        .filter(|&[a, b, c]| {
            let (a, b, c) = (nodes[a as usize], nodes[b as usize], nodes[c as usize]);
            ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs() / 2.0 >= Tin::MIN_AREA
        })
        .collect();
    (nodes, triangles)
}

/// Adds the breaklines a constraint came out as.
fn publish(constraint: &Constraint, pieces: Vec<Vec<Point3>>, breaklines: &mut Vec<Breakline>) {
    let several = pieces.len() > 1;
    for (index, piece) in pieces.into_iter().enumerate() {
        let Ok(line) = Polyline3::new(piece) else {
            continue;
        };
        breaklines.push(Breakline {
            kind: constraint.kind.clone(),
            key: if several {
                format!("{}/{index}", constraint.key)
            } else {
                constraint.key.clone()
            },
            line,
        });
    }
}

/// Two vertices of one line nearer each other than this are one, metres.
///
/// A road's edge has a vertex at every station its road is sampled at, and a few
/// of those come in pairs a hand's breadth apart — the curve's own sample beside
/// one a width's taper asked for — as does every line laid out from the edge, the
/// toe of the slope down from it. Each such pair is a segment shorter than the
/// land's triangles are wide, and every triangle on it a sliver, so one of the two
/// is left out: the line between the vertices either side of it is the same line
/// to well under a centimetre.
pub const CLOSEST: f64 = 1.0;

/// `points` with every vertex nearer than [`CLOSEST`] to the one kept before it
/// left out. A line's ends are its ends still: the vertex before the last gives
/// way to it, and on a closed line the last gives way to the first.
pub(crate) fn thinned(points: &[Point3], closed: bool) -> Vec<Point3> {
    let mut out: Vec<Point3> = Vec::with_capacity(points.len());
    for (index, &point) in points.iter().enumerate() {
        let Some(&last) = out.last() else {
            out.push(point);
            continue;
        };
        if last.horizontal_distance_to(point) >= CLOSEST {
            out.push(point);
        } else if index + 1 == points.len() {
            // The end stays: it takes the place of the vertex before it, unless
            // that is the line's start, and a line shorter than this is two ends.
            if out.len() > 1 {
                *out.last_mut().expect("kept") = point;
            } else {
                out.push(point);
            }
        }
    }
    if closed && out.len() > 3 && out[0].horizontal_distance_to(out[out.len() - 1]) < CLOSEST {
        out.pop();
    }
    // A ring smaller across than that — a heap's crest round a narrow top — is
    // kept as it is: thinned, it would be a segment, and no ring at all.
    if closed && out.len() < 3 {
        return points.to_vec();
    }
    out
}

/// The runs of consecutive kept segments, as the vertices along each. A closed
/// constraint kept whole comes back as one run whose last vertex is its first.
fn pieces<T: Copy>(own: &[T], segments: &[bool], closed: bool) -> Vec<Vec<T>> {
    let count = own.len();
    if segments.is_empty() {
        return Vec::new();
    }
    if closed && segments.iter().all(|&ok| ok) {
        let mut ring = own.to_vec();
        ring.push(own[0]);
        return vec![ring];
    }
    // Start just after a broken segment, so that a closed constraint's run across
    // its seam stays one run.
    let start = if closed {
        segments
            .iter()
            .position(|&ok| !ok)
            .map_or(0, |broken| broken + 1)
    } else {
        0
    };
    let mut runs = Vec::new();
    let mut current: Vec<T> = Vec::new();
    for step in 0..segments.len() {
        let index = (start + step) % segments.len();
        if segments[index] {
            if current.is_empty() {
                current.push(own[index]);
            }
            current.push(own[(index + 1) % count]);
        } else if current.len() >= 2 {
            runs.push(std::mem::take(&mut current));
        } else {
            current.clear();
        }
    }
    if current.len() >= 2 {
        runs.push(current);
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_vertex_a_hand_from_the_one_before_it_is_left_out_but_never_an_end() {
        let at = |x: f64| Point3::new(x, 0.0, 0.0);
        let line = [at(0.0), at(0.3), at(5.0), at(5.2), at(10.0), at(10.4)];
        let xs = |points: Vec<Point3>| points.iter().map(|p| p.x).collect::<Vec<_>>();
        assert_eq!(xs(thinned(&line, false)), [0.0, 5.0, 10.4]);
        assert_eq!(xs(thinned(&[at(0.0), at(0.5)], false)), [0.0, 0.5]);
        // Closed, the last gives way to the first it joins back to.
        let ring = [at(0.0), at(5.0), Point3::new(5.0, 5.0, 0.0), at(0.5)];
        assert_eq!(thinned(&ring, true).len(), 3);
        // A ring under a metre across stays a ring.
        let small: Vec<Point3> = (0..12)
            .map(|k| {
                let angle = std::f64::consts::TAU * k as f64 / 12.0;
                Point3::new(0.3 * angle.cos(), 0.3 * angle.sin(), 0.0)
            })
            .collect();
        assert_eq!(thinned(&small, true).len(), 12);
    }

    #[test]
    fn a_breakline_crossing_another_is_cut_where_it_crosses() {
        let free = vec![
            Point3::new(-20.0, -20.0, 0.0),
            Point3::new(20.0, -20.0, 0.0),
            Point3::new(20.0, 20.0, 0.0),
            Point3::new(-20.0, 20.0, 0.0),
        ];
        let constraints = vec![
            Constraint {
                kind: "crest".into(),
                key: "a".into(),
                points: vec![Point3::new(-10.0, 0.0, 1.0), Point3::new(10.0, 0.0, 1.0)],
                closed: false,
            },
            Constraint {
                kind: "toe".into(),
                key: "b".into(),
                points: vec![
                    Point3::new(0.0, -10.0, 2.0),
                    Point3::new(0.0, -5.0, 2.0),
                    Point3::new(0.0, 5.0, 2.0),
                    Point3::new(0.0, 10.0, 2.0),
                ],
                closed: false,
            },
        ];
        let (tin, breaklines) = build(free, constraints).unwrap();
        assert!(!tin.is_empty());
        let edges = tin.edges();
        // `b` crosses `a` between its second and third vertices, so it comes back
        // as the two stretches either side.
        let keys: Vec<&str> = breaklines.iter().map(|line| line.key.as_str()).collect();
        assert_eq!(keys, ["a", "b/0", "b/1"]);
        let index = |point: Point3| {
            tin.nodes()
                .iter()
                .position(|node| node.x == point.x && node.y == point.y)
                .unwrap() as u32
        };
        for breakline in &breaklines {
            for pair in breakline.line.points().windows(2) {
                let (a, b) = (index(pair[0]), index(pair[1]));
                assert!(edges.contains(&(a.min(b), a.max(b))));
            }
        }
    }
}
