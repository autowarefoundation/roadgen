//! The land: one continuous surface from every road's edge out to where a lidar
//! reaches.
//!
//! A road network says nothing about the shape of the country it runs through, and
//! a simulator needs a ground all the same: a lidar reaches a hundred metres or
//! more, and a vehicle that leaves the road should land on something. What it must
//! not be is several somethings. A grass strip beside each road laid over a grid
//! under all of them is two surfaces wherever they overlap and a step wherever they
//! do not quite meet — strips of neighbouring roads cross each other at a junction,
//! a strip round a tight corner folds over itself, and a lidar return or a wheel
//! finds every seam. So the land is one mesh, triangulated once, that meets every
//! road's edge exactly and has nothing under the roads at all.
//!
//! It is a constrained Delaunay triangulation of three kinds of point. The **rails**
//! are the outer edges of every road section, vertex for vertex the same points the
//! road surface ends on, and with the cuts across each section's two ends they are
//! the constraints: no triangle crosses a road's outline. The **toes** are those
//! edges pushed `verge_width` out on the side that has land, at the ground's height
//! there, so the grass slopes down from the road the way a verge does. And the
//! **grid** is the ground's own height field past the verges, out to
//! `ground_extent`. What is inside a road's outline is cut away afterwards, so the
//! junction's roads and the pavements round it sit in a hole cut to their shape, and
//! everything else is one surface.
//!
//! A toe or a grid vertex goes in only where it really is a verge's width from
//! every road's edge — for a toe, every edge but the two chords of its own rail
//! it was pushed out from. That one test is what keeps the land off the roads and
//! free of ledges: a toe on the inside of a bend tighter than the verge is wide
//! has folded back over its own rail and is nearer than a verge to the rest of
//! it; a toe pushed out from a road in a junction lands beside the next road, or
//! the pavement round the corner, and is nearer than a verge to that; a grid
//! vertex just past a kerb would make the slope down from it a step.

mod gaps;
mod patchwork;

use roadgen_core::geometry::{Grid, Point3};
use spade::handles::FixedVertexHandle;
use spade::{ConstrainedDelaunayTriangulation, HasPosition, Point2, Triangulation};
use std::sync::Arc;

use crate::ground::Ground;
use crate::materials;
use crate::mesh::Mesh;
use crate::structures::{Bore, Deck};
use crate::surfaces::Ordinals;
use crate::tags::{mesh_name, Role};

pub(crate) use gaps::gaps;
pub(crate) use patchwork::{Made, Patchwork};

/// One side of one road section, as the land sees it.
pub struct Flank {
    /// The road's edge, at the height the land meets it: the top of a pavement
    /// that faces land, the foot of one that faces a junction.
    pub rail: Vec<Point3>,
    /// The verge's outer edge: `verge_width` out from the rail on the side that
    /// has land, one point per rail vertex, and empty on a side that faces a
    /// junction. The heights are the land's to set, and so is whether each point
    /// is used.
    pub toe: Vec<Point3>,
}

/// One road section as the land sees it: its outline and the toes beside it.
#[derive(Debug)]
pub(crate) struct Section {
    /// The outline, closed: the left rail, then the right rail back. Every edge
    /// of it is a constraint the land's triangles do not cross.
    ring: Vec<Point3>,
    /// The toes, each with the index of the ring vertex it was pushed out from.
    toes: Vec<(usize, Point3)>,
    /// The outline in plan, which the land is cut out of.
    footprint: Polygon,
}

impl Section {
    pub(crate) fn between(left: Flank, right: Flank) -> Section {
        let ring: Vec<Point3> = left
            .rail
            .iter()
            .chain(right.rail.iter().rev())
            .copied()
            .collect();
        // The right rail runs backwards round the ring, so its vertex `k` is the
        // ring's last but `k`.
        let last = ring.len() - 1;
        let toes = left
            .toe
            .into_iter()
            .enumerate()
            .chain(
                right
                    .toe
                    .into_iter()
                    .enumerate()
                    .map(|(index, toe)| (last - index, toe)),
            )
            .collect();
        let footprint = Polygon::new(ring.iter().map(|point| [point.x, point.y]).collect());
        Section {
            ring,
            toes,
            footprint,
        }
    }
}

/// What the land is built round: every road section's outline, every tunnel's
/// bore, which it stays over and whose mouths it leaves open, and every bridge's
/// deck, which it stays under.
#[derive(Default)]
pub struct Land {
    sections: Vec<Arc<Section>>,
    bores: Vec<Bore>,
    decks: Vec<Deck>,
}

impl Land {
    /// Adds the tunnels' bores.
    pub fn bores(&mut self, bores: Vec<Bore>) {
        self.bores.extend(bores);
    }

    /// Adds the bridges' decks.
    pub fn decks(&mut self, decks: Vec<Deck>) {
        self.decks.extend(decks);
    }

    /// Adds one road section from its left and right flanks.
    pub fn section(&mut self, left: Flank, right: Flank) {
        self.sections.push(Arc::new(Section::between(left, right)));
    }

    /// Adds road sections that were made before.
    pub(crate) fn sections(&mut self, sections: &[Arc<Section>]) {
        self.sections.extend(sections.iter().cloned());
    }

    /// The land as one mesh, tagged as terrain, with the ground's height `verge`
    /// metres out from every road. `None` when there is no road to build it round.
    pub fn mesh(
        &self,
        field: Option<&Ground>,
        verge: f64,
        map_name: &str,
        ordinals: &mut Ordinals,
    ) -> Option<Mesh> {
        if self.sections.is_empty() {
            return None;
        }
        // A tunnel's mouths are cut out of the land as a road's outline is, and the
        // land over its bore is raised to clear the headwall wherever the ground
        // is lower: on a hillside running down to a portal it is, and the land
        // would otherwise come down through the bore. The land under a bridge's
        // deck is lowered to its underside wherever the ground is higher, as it is
        // at an abutment on an embankment, and its ends are cut out like mouths.
        let mouths: Vec<Polygon> = self
            .bores
            .iter()
            .flat_map(|bore| &bore.mouths)
            .chain(self.decks.iter().flat_map(|deck| &deck.ends))
            .map(|mouth| Polygon::new(mouth.iter().map(|p| [p.x, p.y]).collect()))
            .collect();
        let over: Vec<(Polygon, &Bore)> = self
            .bores
            .iter()
            .filter(|bore| !bore.outline.is_empty())
            .map(|bore| {
                (
                    Polygon::new(bore.outline.iter().map(|p| [p.x, p.y]).collect()),
                    bore,
                )
            })
            .collect();
        let under: Vec<(Polygon, &Deck)> = self
            .decks
            .iter()
            .map(|deck| {
                (
                    Polygon::new(deck.outline.iter().map(|p| [p.x, p.y]).collect()),
                    deck,
                )
            })
            .collect();
        let nearest = |line: &[Point3], point: Point3| -> Option<f64> {
            line.iter()
                .min_by(|a, b| {
                    a.horizontal_distance_to(point)
                        .total_cmp(&b.horizontal_distance_to(point))
                })
                .map(|nearest| nearest.z)
        };
        let fit = |point: Point3| -> Point3 {
            let z = over
                .iter()
                .filter(|(outline, _)| outline.contains(point.x, point.y))
                .filter_map(|(_, bore)| nearest(&bore.crown, point))
                .fold(point.z, f64::max);
            let z = under
                .iter()
                .filter(|(outline, _)| outline.contains(point.x, point.y))
                .filter_map(|(_, deck)| nearest(&deck.keel, point))
                .fold(z, f64::min);
            Point3::new(point.x, point.y, z)
        };
        let footprints: Vec<&Polygon> = self
            .sections
            .iter()
            .map(|s| &s.footprint)
            .chain(mouths.iter())
            .collect();
        let roads = Index::new(&footprints);
        let sections: Vec<&Section> = self.sections.iter().map(|held| &**held).collect();
        let edges = Edges::new(&sections, verge.max(0.0));
        let clear = |p: &Point3| !roads.contains(p.x, p.y) && !edges.within(p, None);

        // The free points first, in bulk, and the outlines inserted after them,
        // so that an outline vertex that lands on the same spot as a grid or toe
        // point keeps its own height: the road's edge is the one height here that
        // is not negotiable.
        let mut points: Vec<Point3> = Vec::new();
        if let Some(field) = field {
            points.extend(field.vertices().filter(clear).map(fit));
        }
        points.extend(toes(&sections, &roads, &edges).map(|toe| {
            let z = field.map_or(toe.z, |field| field.height(toe.x, toe.y, toe.z));
            fit(Point3::new(toe.x, toe.y, z))
        }));
        // The lines the land is built along: every road's outline, every bore's
        // outline and mouths, every deck's outline, and the lines a stated terrain
        // breaks along — the
        // crest and toe of every bench and heap — kept as edges here too, or a
        // triangle across a crest would round it off. Wherever one of those comes
        // nearer a road than the verge it is left to the road's own edge, which
        // breaks it into the runs clear of every road.
        let ground = |point: Point3| -> f64 {
            field.map_or(point.z, |field| field.height(point.x, point.y, point.z))
        };
        let ground_under =
            |point: Point3| Point3::new(point.x, point.y, ground(point).max(point.z));
        let ground_over = |point: Point3| Point3::new(point.x, point.y, ground(point).min(point.z));
        let mut lines: Vec<Vec<Point3>> = self
            .sections
            .iter()
            .map(|section| section.ring.clone())
            .collect();
        for bore in &self.bores {
            if !bore.outline.is_empty() {
                lines.push(bore.outline.iter().copied().map(ground_under).collect());
            }
            for mouth in &bore.mouths {
                // The portal's edge at the road, the rung's where the outline is.
                lines.push(vec![
                    mouth[0],
                    mouth[1],
                    ground_under(mouth[2]),
                    ground_under(mouth[3]),
                ]);
            }
        }
        for deck in &self.decks {
            lines.push(deck.outline.iter().copied().map(ground_over).collect());
            for end in &deck.ends {
                // The abutment's edge at the road, the rung's where the outline is.
                lines.push(vec![
                    end[0],
                    end[1],
                    ground_over(end[2]),
                    ground_over(end[3]),
                ]);
            }
        }
        let closed = lines.len();
        if let Some(ground) = field {
            for line in ground.breaklines() {
                let runs = line.split(|point| !clear(point));
                let runs = runs.filter(|run| !run.is_empty());
                lines.extend(runs.map(|run| run.iter().copied().map(fit).collect()));
            }
        }
        let mut lines = Lines {
            lines,
            roads: closed,
            looped: true,
        };
        knit(&mut lines, &[], &mut points);
        // The structures' lines before the roads': where a road's outline crosses
        // one (a road over the hill a tunnel goes through, or under a bridge), the
        // crossing takes the height of the line added last, and the road's is the
        // one that matters.
        lines.lines[..closed].rotate_left(self.sections.len());
        let groups = sheets(points, &[], &lines, &roads, |x, y| {
            field.map_or(materials::GRASS, |ground| ground.material_at(x, y))
        });
        if groups.is_empty() {
            return None;
        }
        let mut mesh = named(map_name, ordinals);
        mesh.materials = vec![groups[0].0];
        for (material, positions, triangles) in &groups {
            let slot = mesh.slot_for(*material);
            mesh.sheet(positions, triangles, slot);
        }
        Some(mesh)
    }
}

/// The toes the land slopes down to that are on no road and nearer none than their own.
fn toes<'s>(
    sections: &'s [&Section],
    roads: &'s Index,
    edges: &'s Edges,
) -> impl Iterator<Item = Point3> + 's {
    let all = sections.iter().enumerate();
    all.flat_map(move |(index, section)| {
        let own = section.toes.iter();
        own.filter(move |&&(vertex, toe)| {
            !roads.contains(toe.x, toe.y) && !edges.within(&toe, Some((index, vertex)))
        })
        .map(|&(_, toe)| toe)
    })
}

/// The land's mesh with nothing in it yet.
pub(crate) fn named(map_name: &str, ordinals: &mut Ordinals) -> Mesh {
    let name = mesh_name(map_name, Role::Terrain, ordinals.take(Role::Terrain));
    Mesh::new(name, Role::Terrain, materials::GRASS)
}

/// The land's triangles of one material: the material, their vertices, and them.
pub(crate) type Sheet = (usize, Vec<Point3>, Vec<[u32; 3]>);

/// The land triangulated through `free` and along `lines`, without what is in `roads`;
/// empty when there is none. `rim`, on the edge of a block, goes in as it is.
fn sheets(
    free: Vec<Point3>,
    rim: &[Point3],
    lines: &Lines,
    roads: &Index,
    material_at: impl Fn(f64, f64) -> usize,
) -> Vec<Sheet> {
    let free = free.into_iter().map(Vertex::free);
    // A corner of a block may be on a road, for all that a free point never is.
    let points = free.chain(rim.iter().copied().map(Vertex::on_road));
    let Ok(mut cdt) = ConstrainedDelaunayTriangulation::<Vertex>::bulk_load(points.collect())
    else {
        return Vec::new();
    };
    let (rings, breaklines) = lines.lines.split_at(lines.roads);
    for ring in rings {
        let mut handles = Vec::with_capacity(ring.len());
        for &point in ring {
            if let Ok(handle) = cdt.insert(Vertex::on_road(point)) {
                handles.push((handle, point));
            }
        }
        for pair in handles.windows(2).chain(
            handles
                .last()
                .filter(|_| lines.looped)
                .zip(handles.first())
                .map(|(a, b)| [*a, *b])
                .as_ref()
                .map(|end| end.as_slice()),
        ) {
            let ((from, start), (to, end)) = (pair[0], pair[1]);
            if from == to {
                continue;
            }
            // Outlines of different roads cross inside a junction; where they
            // do, both are split at the crossing, which takes the height of
            // the outline being added at that point.
            split_along(&mut cdt, [from, to], |at| {
                let t = fraction_along(start, end, at);
                Vertex::on_road(Point3::new(at[0], at[1], start.lerp(end, t).z))
            });
        }
    }

    for line in breaklines {
        let mut previous = None;
        for &point in line {
            let handle = cdt.insert(Vertex::free(point)).ok();
            if let (Some(from), Some(to)) = (previous, handle) {
                // A stretch of one that would cross another constraint is
                // left out rather than split: two lines of a stated terrain
                // cross only where it already has a node, and splitting a
                // near-parallel pair is where the triangulation's arithmetic
                // gives out.
                if from != to && cdt.can_add_constraint(from, to) {
                    cdt.add_constraint(from, to);
                }
            }
            previous = handle;
        }
    }

    // Every triangle outside the roads, with the vertices it needs and no other.
    // A triangle with a free corner is outside every road already: a free
    // point is, and no triangle crosses an outline.
    // Grouped by what each triangle is surfaced with: grass, unless a stated
    // terrain says the land there is a pit, a heap or a yard.
    let mut groups: Vec<Group> = Vec::new();
    for face in cdt.inner_faces() {
        let corners = face.vertices();
        let centre = corners.iter().fold([0.0, 0.0], |sum, corner| {
            let at = corner.position();
            [sum[0] + at.x / 3.0, sum[1] + at.y / 3.0]
        });
        if corners.iter().all(|corner| corner.data().on_road)
            && roads.contains(centre[0], centre[1])
        {
            continue;
        }
        let material = material_at(centre[0], centre[1]);
        let group = match groups.iter().position(|group| group.0 == material) {
            Some(index) => index,
            None => {
                groups.push((
                    material,
                    Vec::new(),
                    vec![u32::MAX; cdt.num_vertices()],
                    Vec::new(),
                ));
                groups.len() - 1
            }
        };
        let (_, positions, renumbered, triangles) = &mut groups[group];
        // Spade winds an inner face anticlockwise in the plane, which is
        // anticlockwise seen from above: the face is up.
        let triangle = corners.map(|corner| {
            let slot = &mut renumbered[corner.fix().index()];
            if *slot == u32::MAX {
                *slot = positions.len() as u32;
                positions.push(corner.data().at);
            }
            *slot
        });
        triangles.push(triangle);
    }

    // Grass first, so a map with no stated terrain writes exactly what it did.
    groups.sort_by_key(|group| group.0 != materials::GRASS);
    groups
        .into_iter()
        .map(|(material, positions, _, triangles)| (material, positions, triangles))
        .collect()
}

/// Makes edges of the line between two vertices, splitting those edges of others it crosses.
///
/// Spade has this too, `add_constraint_and_split`, and gives up with a panic where two
/// lines are so nearly parallel that the crossing, rounded, is on the wrong side of one of
/// them. Here what cannot be an edge there is left out, which is a gap of that rounding.
fn split_along(
    cdt: &mut ConstrainedDelaunayTriangulation<Vertex>,
    [mut from, to]: [FixedVertexHandle; 2],
    vertex: impl Fn([f64; 2]) -> Vertex,
) {
    let end = cdt.vertex(to).position();
    // It crosses each edge once at most.
    for _ in 0..=cdt.num_constraints() {
        if from == to {
            return;
        }
        if cdt.can_add_constraint(from, to) {
            cdt.add_constraint(from, to);
            return;
        }
        let start = cdt.vertex(from).position();
        let Some(crossed) = cdt.get_conflicting_edges_between_vertices(from, to).next() else {
            return;
        };
        let ends = crossed.vertices().map(|it| (it.fix(), it.position()));
        let edge = crossed.as_undirected().fix();
        let [(a, p), (b, q)] = ends;
        let (step, side) = ([end.x - start.x, end.y - start.y], [q.x - p.x, q.y - p.y]);
        let turn = step[0] * side[1] - step[1] * side[0];
        let along = ((p.x - start.x) * step[1] - (p.y - start.y) * step[0]) / turn;
        if !along.is_finite() {
            return;
        }
        let along = along.clamp(0.0, 1.0);
        let at = Point2::new(p.x + side[0] * along, p.y + side[1] * along);
        let near = |other: Point2<f64>| (at.x - other.x).hypot(at.y - other.y) < SAME;
        let met = if near(p) {
            a
        } else if near(q) {
            b
        } else if near(start) {
            // It begins on that edge, as good as: from there on it is past it.
            cdt.remove_constraint_edge(edge);
            for other in [a, b] {
                if cdt.can_add_constraint(other, from) {
                    cdt.add_constraint(other, from);
                }
            }
            continue;
        } else {
            cdt.remove_constraint_edge(edge);
            let Ok(met) = cdt.insert(vertex([at.x, at.y])) else {
                return;
            };
            for other in [a, b] {
                if other != met && cdt.can_add_constraint(other, met) {
                    cdt.add_constraint(other, met);
                }
            }
            met
        };
        if met == from {
            return;
        }
        if cdt.can_add_constraint(from, met) {
            cdt.add_constraint(from, met);
        }
        from = met;
    }
}

/// How near two points are to be one point, metres: the same point worked out
/// twice, by two roads that meet there.
const SAME: f64 = 1e-6;

/// How near a point of a stated terrain's breakline is to be taken for another
/// point of the land's lines, or a free point for one of those, and how near a
/// point is to be taken for one on a line, metres, at most.
const NEAR: f64 = 0.05;

/// The share of a line's length a point off it is nearer than to be taken for one
/// on it, when that is less than [`NEAR`].
const SLIVER: f64 = 0.01;

/// The lines the land is triangulated along, the roads' first.
struct Lines {
    lines: Vec<Vec<Point3>>,
    /// How many of them are a road's or a structure's.
    roads: usize,
    /// Whether those are rings, each to be closed.
    looped: bool,
}

/// A point [`knit`] files: one of the lines' points, or a free one.
#[derive(Clone, Copy)]
enum Node {
    Line(usize),
    Free(usize),
}

/// The land's lines made to agree where they all but meet: the first `closed` of
/// them roads' outlines, closed back on themselves, the rest a stated terrain's
/// breaklines, open; and `free`, the points the land is triangulated through
/// besides, rid of every one the lines stand in for.
///
/// Two roads that meet at a junction each bring their own edge to it, and the two
/// are the same line worked out twice — their points a hair apart, or a few
/// millimetres where one road's edge runs along another's. The triangulation takes
/// every one of those points as a point of its own, and between a pair of them, or
/// between a point and the edge it all but lies on, the only triangle there is is
/// one with next to no area. So:
///
/// - Points within [`SAME`] of one another are the first of them, whatever lines
///   they are on. A road's edge is never moved further than that: the road's own
///   surface ends on it, and the land is to meet it there, whatever road is near.
/// - A breakline's point within [`NEAR`] of an earlier point is that point: no
///   road surface ends on a breakline, and the roads come first, so it is a
///   breakline that moves to a road and never the other way.
/// - A free point within [`NEAR`] of a line's point, or as near a line as a
///   line's point would be put on it, is left out: the line stands for it. A stated terrain's nodes are its breaklines' points
///   too, and one left behind where its breakline was moved would be the point
///   a hair off the line all over again.
/// - A line that passes nearer one of the lines' points than [`NEAR`], or than
///   [`SLIVER`] of its own length, goes through it. That moves no point: two
///   roads' edges that run along one another a few millimetres apart then share
///   their points, and the land meets each road at every point of its edge.
///
/// What is left is two roads' points within [`NEAR`] of one another and not the
/// same: each road keeps its own, and the land between them is as thin as the
/// gap between the roads is.
///
/// Points of the `rim` of a block come before all of those, and stay where they are; the
/// block's sides are no lines, and go through nothing.
fn knit(of: &mut Lines, rim: &[Point3], free: &mut Vec<Point3>) {
    let (looped, closed) = (of.looped, of.roads);
    let lines = &mut of.lines;
    // Every point of the lines once, and each line's points as the point they
    // are taken for.
    let mut kept: Vec<Point3> = Vec::new();
    let mut index: Grid<Node> = Grid::new(1.0);
    for &point in rim {
        let at = [point.x, point.y];
        index.insert(at, at, Node::Line(kept.len()));
        kept.push(point);
    }
    for (number, line) in lines.iter_mut().enumerate() {
        let near = if number < closed { SAME } else { NEAR };
        for point in line.iter_mut() {
            let found = index
                .around(point.x, point.y)
                .filter_map(|&node| match node {
                    Node::Line(k) => Some(k),
                    Node::Free(_) => None,
                })
                .find(|&k| kept[k].horizontal_distance_to(*point) < near);
            match found {
                Some(k) => *point = kept[k],
                None => {
                    index.insert(
                        [point.x, point.y],
                        [point.x, point.y],
                        Node::Line(kept.len()),
                    );
                    kept.push(*point);
                }
            }
        }
        line.dedup();
    }
    // The free points not within reach of a line's point.
    let mut dropped = vec![false; free.len()];
    for (k, point) in free.iter().enumerate() {
        dropped[k] = index.around(point.x, point.y).any(|&node| match node {
            Node::Line(j) => kept[j].horizontal_distance_to(*point) < NEAR,
            Node::Free(_) => false,
        });
        if !dropped[k] {
            index.insert([point.x, point.y], [point.x, point.y], Node::Free(k));
        }
    }
    // Then every stretch through the lines' points it all but passes through, in
    // order along it, and every free point it all but passes through left out.
    for (number, line) in lines.iter_mut().enumerate() {
        let count = line.len();
        let around = looped && number < closed;
        let stretches = if around {
            count
        } else {
            count.saturating_sub(1)
        };
        let mut knitted = Vec::with_capacity(count);
        for k in 0..stretches {
            let (a, b) = (line[k], line[(k + 1) % count]);
            knitted.push(a);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let length = (dx * dx + dy * dy).sqrt();
            let reach = NEAR.min(SLIVER * length);
            if reach <= 0.0 {
                continue;
            }
            // The cells along the stretch, a cell at a time: its bounding box
            // would be a field of empty cells for a long diagonal one.
            let cell = index.cell();
            let steps = (length / cell).ceil().max(1.0) as usize;
            let mut on: Vec<(f64, usize)> = Vec::new();
            for step in 0..=steps {
                let f = step as f64 / steps as f64;
                let (x, y) = (a.x + dx * f, a.y + dy * f);
                let half = reach + cell / 2.0;
                for &node in index.covering([x - half, y - half], [x + half, y + half]) {
                    let p = match node {
                        Node::Line(j) => kept[j],
                        Node::Free(j) => free[j],
                    };
                    let t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (length * length);
                    let off = ((p.x - a.x) * dy - (p.y - a.y) * dx).abs() / length;
                    if !(t > 0.0 && t < 1.0 && off < reach && p != a && p != b) {
                        continue;
                    }
                    match node {
                        Node::Line(j) => on.push((t, j)),
                        Node::Free(j) => dropped[j] = true,
                    }
                }
            }
            on.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
            on.dedup_by_key(|(_, j)| *j);
            knitted.extend(on.into_iter().map(|(_, j)| kept[j]));
        }
        if !around {
            knitted.extend(line.last());
        }
        *line = knitted;
    }
    let mut keep = dropped.iter().map(|dropped| !dropped);
    free.retain(|_| keep.next().unwrap_or(true));
}

/// The triangles of the land surfaced with one material: the material, the
/// vertices they use, each land vertex's index among those (or `u32::MAX`), and the
/// triangles.
type Group = (usize, Vec<Point3>, Vec<u32>, Vec<[u32; 3]>);

/// How far along the segment `a..b` the point `p` falls, in plan, clamped to the
/// segment: `0` at `a`, `1` at `b`.
fn fraction_along(a: Point3, b: Point3, p: [f64; 2]) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length = dx * dx + dy * dy;
    if length < 1e-18 {
        return 0.0;
    }
    (((p[0] - a.x) * dx + (p[1] - a.y) * dy) / length).clamp(0.0, 1.0)
}

/// A point of the land, as spade sees it: its plan position is the vertex.
struct Vertex {
    at: Point3,
    /// On a road's outline, as against free on the land.
    on_road: bool,
}

impl Vertex {
    fn free(at: Point3) -> Vertex {
        Vertex { at, on_road: false }
    }

    fn on_road(at: Point3) -> Vertex {
        Vertex { at, on_road: true }
    }
}

impl HasPosition for Vertex {
    type Scalar = f64;

    fn position(&self) -> Point2<f64> {
        Point2::new(self.at.x, self.at.y)
    }
}

/// A closed outline in plan, with the box round it.
#[derive(Debug)]
struct Polygon {
    points: Vec<[f64; 2]>,
    min: [f64; 2],
    max: [f64; 2],
}

impl Polygon {
    fn new(points: Vec<[f64; 2]>) -> Polygon {
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for point in &points {
            for axis in 0..2 {
                min[axis] = min[axis].min(point[axis]);
                max[axis] = max[axis].max(point[axis]);
            }
        }
        Polygon { points, min, max }
    }

    /// Whether the point is inside, by the crossings of a ray cast from it.
    fn contains(&self, x: f64, y: f64) -> bool {
        if x < self.min[0] || x > self.max[0] || y < self.min[1] || y > self.max[1] {
            return false;
        }
        roadgen_core::geometry::plan::ring_contains(&self.points, [x, y])
    }
}

/// One edge of a section's outline, in plan, with the section and the two ring
/// vertices it joins.
type Edge = ([f64; 2], [f64; 2], (usize, usize, usize));

/// Every outline's edges, bucketed so that a point can ask whether a road's edge
/// is within `reach` of it without measuring itself against every edge on the map.
struct Edges {
    reach: f64,
    grid: Grid<Edge>,
}

impl Edges {
    fn new(sections: &[&Section], reach: f64) -> Edges {
        // Cells no smaller than the reach, so that a query never has to look past
        // the cells round its own. No reach, no index: nothing is ever within it.
        let mut grid = Grid::new(reach);
        if reach > 0.0 {
            for (index, section) in sections.iter().enumerate() {
                let count = section.ring.len();
                for (vertex, &from) in section.ring.iter().enumerate() {
                    let next = (vertex + 1) % count;
                    let to = section.ring[next];
                    let (a, b) = ([from.x, from.y], [to.x, to.y]);
                    grid.insert(
                        [a[0].min(b[0]), a[1].min(b[1])],
                        [a[0].max(b[0]), a[1].max(b[1])],
                        (a, b, (index, vertex, next)),
                    );
                }
            }
        }
        Edges { reach, grid }
    }

    /// Whether any outline passes within the reach of the point — leaving out,
    /// for a toe, the two edges that meet at the ring vertex `own` it was pushed
    /// out from: a toe stands exactly a verge from that vertex, and a hair less
    /// from the chords either side of it on a bend, and neither is a fold.
    fn within(&self, point: &Point3, own: Option<(usize, usize)>) -> bool {
        if self.reach <= 0.0 {
            return false;
        }
        let (x, y) = (point.x, point.y);
        // A whisker under the reach, so that a toe's own vertex, on an edge that
        // is not skipped, does not count as within it.
        let square = self.reach * self.reach * (1.0 - 1e-9);
        self.grid.around(x, y).any(|&(a, b, (section, from, to))| {
            if own.is_some_and(|(own_section, own_vertex)| {
                section == own_section && (from == own_vertex || to == own_vertex)
            }) {
                return false;
            }
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let t = fraction_along(
                Point3::new(a[0], a[1], 0.0),
                Point3::new(b[0], b[1], 0.0),
                [x, y],
            );
            let (px, py) = (a[0] + dx * t - x, a[1] + dy * t - y);
            px * px + py * py < square
        })
    }
}

/// Polygons bucketed by the cells their boxes cover.
struct Index<'a> {
    polygons: &'a [&'a Polygon],
    grid: Grid<usize>,
}

impl<'a> Index<'a> {
    const CELL: f64 = 25.0;

    fn new(polygons: &'a [&'a Polygon]) -> Index<'a> {
        let mut grid = Grid::new(Self::CELL);
        for (index, polygon) in polygons.iter().enumerate() {
            grid.insert(polygon.min, polygon.max, index);
        }
        Index { polygons, grid }
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        self.grid
            .at(x, y)
            .any(|&index| self.polygons[index].contains(x, y))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flank(rail: Vec<Point3>, toe: Vec<Point3>) -> Flank {
        Flank { rail, toe }
    }

    fn straight_road() -> Land {
        // A road 40 m long and 8 m wide along x, with a verge each side.
        let rail = |y: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(i as f64 * 10.0, y, 0.0))
                .collect()
        };
        let mut land = Land::default();
        land.section(flank(rail(4.0), rail(12.0)), flank(rail(-4.0), rail(-12.0)));
        land
    }

    /// Outlines that cross at a hair's angle, as those of the roads into one junction do.
    #[test]
    fn lines_that_are_nearly_one_are_split_where_they_cross() {
        let mut state = 7_u64;
        let mut random = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 33) as f64 / (1_u64 << 31) as f64 - 0.5
        };
        let vertex = |at: [f64; 2]| Vertex::on_road(Point3::new(at[0], at[1], 0.0));
        for _ in 0..200 {
            let mut cdt = ConstrainedDelaunayTriangulation::<Vertex>::new();
            for _ in 0..8 {
                let hair = 10_f64.powf(-9.0 * (random() + 0.5));
                let mut from = None;
                for step in 0..8 {
                    let x = 5.0 * f64::from(step) + 4.0 * random();
                    let at = vertex([x, 0.7 * x + random() * hair]);
                    let to = cdt.insert(at).unwrap();
                    if let Some(from) = from {
                        split_along(&mut cdt, [from, to], vertex);
                    }
                    from = Some(to);
                }
            }
            assert!(cdt.num_constraints() >= 24);
        }
        let mut cdt = ConstrainedDelaunayTriangulation::<Vertex>::new();
        let ends = [[-1.0, 0.0], [1.0, 0.0], [0.0, 1.0], [0.0, -1.0]];
        let [a, b, c, d] = ends.map(|at| cdt.insert(vertex(at)).unwrap());
        split_along(&mut cdt, [a, b], vertex);
        split_along(&mut cdt, [c, d], vertex);
        assert_eq!((cdt.num_vertices(), cdt.num_constraints()), (5, 4));
    }

    #[test]
    fn the_land_meets_the_road_at_every_edge_vertex_and_has_nothing_under_it() {
        let land = straight_road();
        let mesh = land
            .mesh(None, 8.0, "t", &mut Ordinals::default())
            .expect("a terrain");
        for i in 0..=4 {
            for y in [4.0, -4.0] {
                let edge = Point3::new(i as f64 * 10.0, y, 0.0);
                assert!(
                    mesh.positions.iter().any(|p| p.distance_to(edge) < 1e-9),
                    "the land misses the road's edge at {edge:?}"
                );
            }
        }
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|i| mesh.positions[i as usize]);
            let centre_y = (a.y + b.y + c.y) / 3.0;
            assert!(
                centre_y.abs() > 4.0 - 1e-9,
                "a land triangle under the road"
            );
            let normal = (b - a).cross(c - a);
            assert!(normal.z > 0.0, "a land triangle facing down");
        }
    }

    #[test]
    fn a_polygon_knows_its_inside() {
        let square = Polygon::new(vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]);
        assert!(square.contains(5.0, 5.0));
        assert!(!square.contains(15.0, 5.0));
        assert!(!square.contains(5.0, -1.0));
        let squares = [&square];
        let index = Index::new(&squares);
        assert!(index.contains(9.0, 9.0));
        assert!(!index.contains(-9.0, 9.0));
    }

    #[test]
    fn the_edges_know_what_is_near_them_and_whose_toe_is_whose() {
        // A road 100 m long and 8 m wide, with a toe 8 m out from each vertex of
        // its left rail.
        let mut land = Land::default();
        let rail = |y: f64| -> Vec<Point3> {
            (0..=10)
                .map(|i| Point3::new(i as f64 * 10.0, y, 0.0))
                .collect()
        };
        // The toes stand a hair under the verge from the rail, as they do from the
        // chords of a bend.
        land.section(flank(rail(4.0), rail(11.9)), flank(rail(-4.0), Vec::new()));
        let edges = Edges::new(
            &land.sections.iter().map(|held| &**held).collect::<Vec<_>>(),
            8.0,
        );
        assert!(edges.within(&Point3::new(50.0, 11.9, 0.0), None));
        assert!(!edges.within(&Point3::new(50.0, 12.1, 0.0), None));
        assert!(
            edges.within(&Point3::new(-3.0, 4.0, 0.0), None),
            "the end of an outline is part of it"
        );
        assert!(!edges.within(&Point3::new(50.0, 30.0, 0.0), None));
        // A toe's own rail does not count against it — not at the end of the rail
        // either, where its vertex is also on the cut across the road's end — but
        // any other edge does.
        for vertex in [0, 5, 10] {
            let toe = land.sections[0].toes[vertex].1;
            assert!(
                edges.within(&toe, None),
                "toe {vertex} is not near its rail"
            );
            assert!(
                !edges.within(&toe, Some((0, vertex))),
                "toe {vertex} is within its own rail"
            );
            assert!(
                edges.within(&toe, Some((0, (vertex + 3) % 11))),
                "toe {vertex} is not within another vertex's rail"
            );
        }
    }

    #[test]
    fn two_roads_whose_edges_all_but_meet_leave_no_flat_triangle_between_them() {
        // Two roads side by side, the one's right edge 7.5 mm off the other's left
        // and its vertices halfway between the other's, with the end of a third
        // a hair from a corner of the first: a junction's roads as they meet.
        let rail = |y: f64, from: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(from + i as f64 * 10.0, y, 0.0))
                .collect()
        };
        let mut land = Land::default();
        land.section(
            flank(rail(8.0, 0.0), rail(16.0, 0.0)),
            flank(rail(0.0, 0.0), Vec::new()),
        );
        land.section(
            flank(rail(-0.0075, -5.0), Vec::new()),
            flank(rail(-8.0, -5.0), rail(-16.0, -5.0)),
        );
        let across = |x: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(x, 8.0 + i as f64 * 2.0, 0.0))
                .collect()
        };
        land.section(
            flank(across(40.0 + 1e-12), Vec::new()),
            flank(across(48.0), across(56.0)),
        );
        let mesh = land
            .mesh(None, 8.0, "t", &mut Ordinals::default())
            .expect("a terrain");
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|i| mesh.positions[i as usize]);
            let longest = [(a, b), (b, c), (c, a)]
                .map(|(p, q)| p.horizontal_distance_to(q))
                .into_iter()
                .fold(0.0, f64::max);
            let height = (b - a).cross(c - a).z.abs() / longest;
            assert!(
                height >= 0.01 * longest,
                "a flat triangle at {a:?}, {b:?}, {c:?}"
            );
        }
        // And the land still meets every road's edge it runs up to, at its every
        // vertex or no farther from it than two roads' edges were apart. Between
        // the first two roads there is no land to meet them.
        for section in &land.sections {
            for &edge in section.ring.iter().filter(|p| p.y.abs() > 1.0) {
                assert!(
                    mesh.positions
                        .iter()
                        .any(|p| p.horizontal_distance_to(edge) < NEAR),
                    "the land misses the road's edge at {edge:?}"
                );
            }
        }
    }

    #[test]
    fn two_roads_a_few_centimetres_apart_each_keep_their_own_edge() {
        // Two roads side by side 3 cm apart, sharing no seam, and a third across
        // their ends, so that the land between it and them runs up to the two
        // roads' corners. Neither road's edge is the other's to move.
        let along = |y: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(i as f64 * 10.0, y, 0.0))
                .collect()
        };
        let across = |x: f64| -> Vec<Point3> {
            (0..=6)
                .map(|i| Point3::new(x, i as f64 * 8.0 - 24.0, 0.0))
                .collect()
        };
        let mut land = Land::default();
        land.section(
            flank(along(8.03), along(16.03)),
            flank(along(0.03), Vec::new()),
        );
        land.section(
            flank(along(0.0), Vec::new()),
            flank(along(-8.0), along(-16.0)),
        );
        land.section(
            flank(across(-12.0), Vec::new()),
            flank(across(-20.0), across(-28.0)),
        );
        let mesh = land
            .mesh(None, 8.0, "t", &mut Ordinals::default())
            .expect("a terrain");
        for section in &land.sections[..2] {
            for &corner in section.ring.iter().filter(|p| p.x == 0.0) {
                assert!(
                    mesh.positions.iter().any(|p| p.distance_to(corner) < 1e-9),
                    "the land misses the road's own corner at {corner:?}"
                );
            }
        }
    }

    #[test]
    fn a_node_of_a_stated_land_goes_where_its_breakline_does() {
        // A stated land whose nodes include every breakline vertex, and one
        // breakline starting 2 cm from a vertex of another: the triangulation
        // keeps one point there, not the breakline's and its node's both.
        let road = |y: f64| -> Vec<Point3> {
            (0..=10)
                .map(|i| Point3::new(i as f64 * 10.0, y, 0.0))
                .collect()
        };
        let mut land = Land::default();
        land.section(
            flank(road(-52.0), Vec::new()),
            flank(road(-60.0), Vec::new()),
        );
        let crest = vec![
            Point3::new(20.0, 0.0, 1.0),
            Point3::new(50.0, 0.0, 1.0),
            Point3::new(80.0, 0.0, 1.0),
        ];
        let toe = vec![Point3::new(50.02, 0.0, 1.0), Point3::new(50.02, 30.0, 0.0)];
        let mut nodes: Vec<Point3> = (0..=10)
            .flat_map(|i| {
                (0..=8).map(move |j| Point3::new(i as f64 * 10.0, j as f64 * 10.0 - 40.0, 0.0))
            })
            .filter(|p| p.y.abs() > 1.0 && p.x != 50.0)
            .collect();
        nodes.extend(crest.iter().chain(&toe).copied());
        let ground = Ground::Stated(crate::ground::Stated::of_parts(nodes, vec![crest, toe]));
        let mesh = land
            .mesh(Some(&ground), 1.0, "t", &mut Ordinals::default())
            .expect("a terrain");
        let there: Vec<&Point3> = mesh
            .positions
            .iter()
            .filter(|p| p.horizontal_distance_to(Point3::new(50.0, 0.0, 0.0)) < 0.5)
            .collect();
        assert_eq!(there.len(), 1, "{there:?}");
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|i| mesh.positions[i as usize]);
            let longest = [(a, b), (b, c), (c, a)]
                .map(|(p, q)| p.horizontal_distance_to(q))
                .into_iter()
                .fold(0.0, f64::max);
            let height = (b - a).cross(c - a).z.abs() / longest;
            assert!(
                height >= 0.01 * longest,
                "a flat triangle at {a:?}, {b:?}, {c:?}"
            );
        }
    }

    #[test]
    fn two_roads_crossing_still_make_one_land() {
        // Two roads through one another, like connectors in a junction: their
        // rails cross, and the land is cut round the union of the two.
        let along = |y: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(i as f64 * 10.0 - 20.0, y, 0.0))
                .collect()
        };
        let across = |x: f64| -> Vec<Point3> {
            (0..=4)
                .map(|i| Point3::new(x, i as f64 * 10.0 - 20.0, 0.0))
                .collect()
        };
        let mut land = Land::default();
        land.section(
            flank(along(4.0), Vec::new()),
            flank(along(-4.0), Vec::new()),
        );
        land.section(
            flank(across(-4.0), Vec::new()),
            flank(across(4.0), Vec::new()),
        );
        let mesh = land
            .mesh(None, 8.0, "t", &mut Ordinals::default())
            .expect("a terrain");
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|i| mesh.positions[i as usize]);
            let (x, y) = ((a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0);
            assert!(
                y.abs() > 4.0 - 1e-9 && x.abs() > 4.0 - 1e-9,
                "a land triangle at ({x}, {y}) is on a road"
            );
        }
    }
}
