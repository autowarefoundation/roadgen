//! The shape of the land: the terrain elevation a road network runs across.
//!
//! A road says what height the road is at and nothing about the ground beside it.
//! Where the ground matters — a quarry's benches, the spoil heaped beside it, the
//! hillside a road is cut into — it has to be stated, and this is where it is.
//!
//! # The shape of the model
//!
//! The model is GDF's Terrain Elevation theme, taken the way the rest of this IR
//! takes GDF: the ideas, not the catalogue.
//!
//! A [`TinSurface`] is a feature: a triangulated irregular network over the land
//! with an identifier of its own. Its [`Tin`] — the nodes and the triangles over
//! them — is that feature's geometry and not a set of features, the way a
//! [`Polyline3`]'s vertices are not: a triangle has nothing to be called that a
//! regenerated map would call it again, so an identifier on each would make two
//! runs of the same input incomparable rather than comparable.
//!
//! A [`TinBreakline`] *is* a feature. It is a line along which the land changes
//! slope abruptly — the crest of a bench, the toe of a heap, the edge of a road
//! cut into a hillside — and it means something: a generator names it after what
//! it is the edge of, and a consumer that draws the land, or drives on it, wants to
//! know where the edges are rather than to rediscover them from the triangles.
//!
//! # A breakline is an edge of its surface
//!
//! The invariant that ties the two together: every segment of a breakline is an
//! edge of its surface's triangulation, and every vertex of one is a node of it.
//! That is what a breakline is for — the triangles do not cross it, so the slope
//! really does change there — and it is what lets a consumer re-triangulate the
//! land round something of its own (a road surface, say) and keep the breaklines
//! as constraints without them disagreeing with the heights it read off the TIN.
//! [`validate`](crate::validation) checks it.
//!
//! # A surface of patches
//!
//! The land of a whole city is one surface and one feature, and an edit of one street
//! moves a few hundred of its million triangles. A [`Tin`] can therefore be put together
//! of [`Patch`]es: rectangles of the plan that tile it, each triangulated by itself, with
//! the same nodes along an edge two of them share. The surface is the same kind of
//! surface, and [`Tin::nodes`] and [`Tin::triangles`] say all there is to say of it; what
//! the patches add is that a patch an edit did not reach is the very same one, with
//! whatever was found out about it — that it does not fold, which edges it has, where
//! its triangles are — found out already.
//!
//! # Not the road
//!
//! The terrain is the ground, and a road is not part of it: the road keeps its own
//! three-dimensional geometry, and where the road is, the TIN is the ground under
//! it. A generator that wants the two to agree — which it should — puts the road's
//! edges into the TIN as breaklines.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, OnceLock};

use crate::geometry::{Grid, Point3, Polyline3};
use crate::id::{SiteId, TinBreaklineId, TinSurfaceId};

/// A place in plan, to be looked up by.
type Spot = (u64, u64);

fn spot(point: Point3) -> Spot {
    // One zero, not two.
    ((point.x + 0.0).to_bits(), (point.y + 0.0).to_bits())
}

/// A rectangle of a [`Tin`], triangulated by itself: all of its triangles are inside its
/// bounds, and the ones round it share the nodes on its edges.
#[derive(Debug, Clone)]
pub struct Patch {
    bounds: [f64; 4],
    nodes: Vec<Point3>,
    triangles: Vec<[u32; 3]>,
    /// What has been found out about it. It never changes, so once is enough.
    index: OnceLock<HashMap<Spot, u32>>,
    edges: OnceLock<Edges>,
    buckets: OnceLock<Buckets>,
    flaws: OnceLock<(usize, usize)>,
}

/// Two patches are equal when they are the same triangles.
impl PartialEq for Patch {
    fn eq(&self, other: &Patch) -> bool {
        self.bounds == other.bounds
            && self.nodes == other.nodes
            && self.triangles == other.triangles
    }
}

impl Patch {
    /// A patch from its nodes and triangles, held to what [`Tin::new`] holds a surface
    /// to and to being inside `bounds`, `[min_x, min_y, max_x, max_y]`. The nodes are put
    /// in the order the triangles come to them, and one that none does is left out, so that
    /// the same triangles are the same patch wherever they were written down.
    pub fn new(
        bounds: [f64; 4],
        nodes: Vec<Point3>,
        triangles: Vec<[u32; 3]>,
    ) -> Result<Patch, TinError> {
        let triangles = oriented(&nodes, triangles)?;
        let [west, south, east, north] = bounds;
        let outside =
            |p: &Point3| !((west..=east).contains(&p.x) && (south..=north).contains(&p.y));
        if let Some(node) = nodes.iter().position(outside) {
            return Err(TinError::OutOfPatch { node });
        }
        let mut ordered = Vec::with_capacity(nodes.len());
        let mut places = vec![u32::MAX; nodes.len()];
        let triangles = triangles.into_iter().map(|triangle| {
            triangle.map(|corner| {
                let place = &mut places[corner as usize];
                if *place == u32::MAX {
                    *place = ordered.len() as u32;
                    ordered.push(nodes[corner as usize]);
                }
                *place
            })
        });
        let triangles = triangles.collect();
        Ok(Patch {
            bounds,
            nodes: ordered,
            triangles,
            index: OnceLock::new(),
            edges: OnceLock::new(),
            buckets: OnceLock::new(),
            flaws: OnceLock::new(),
        })
    }

    pub fn bounds(&self) -> [f64; 4] {
        self.bounds
    }

    pub fn nodes(&self) -> &[Point3] {
        &self.nodes
    }

    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    fn on_edge(&self, p: Point3) -> bool {
        let [west, south, east, north] = self.bounds;
        p.x == west || p.x == east || p.y == south || p.y == north
    }

    /// The node at that place in plan.
    fn node_at(&self, at: Point3) -> Option<u32> {
        let index = self.index.get_or_init(|| {
            let nodes = self.nodes.iter().enumerate();
            nodes.map(|(at, node)| (spot(*node), at as u32)).collect()
        });
        index.get(&spot(at)).copied()
    }

    fn edges(&self) -> &Edges {
        self.edges.get_or_init(|| edges_of(&self.triangles))
    }

    fn buckets(&self) -> &Buckets {
        self.buckets
            .get_or_init(|| Buckets::new(self.bounds, &self.nodes, &self.triangles))
    }

    /// How many of its edges it folds over at, and how many of its triangles overlap
    /// another.
    pub fn flaws(&self) -> (usize, usize) {
        *self
            .flaws
            .get_or_init(|| flaws_of(&self.nodes, &self.triangles))
    }
}

fn flaws_of(nodes: &[Point3], triangles: &[[u32; 3]]) -> (usize, usize) {
    (
        crate::validation::folds(triangles),
        crate::validation::overlapping_triangles(nodes, triangles),
    )
}

/// The patches a surface was put together of.
#[derive(Debug, Clone)]
struct Quilt {
    patches: Vec<Arc<Patch>>,
    /// The number of each one's first triangle in the surface's.
    first: Vec<usize>,
    /// Their places in `patches` by where they are, edges and all.
    places: Grid<usize>,
}

impl Quilt {
    fn at(&self, x: f64, y: f64) -> impl Iterator<Item = (usize, &Arc<Patch>)> {
        self.places.at(x, y).filter_map(move |&index| {
            let patch = &self.patches[index];
            let [west, south, east, north] = patch.bounds;
            ((west..=east).contains(&x) && (south..=north).contains(&y)).then_some((index, patch))
        })
    }
}

/// The nodes and triangles of a triangulated irregular network.
///
/// A 2.5-dimensional surface: one height over each point of its plan, the
/// triangles anticlockwise seen from above and none of them folded over another.
/// [`Tin::new`] establishes the winding and the indices; whether the triangles
/// overlap is validation's to report.
#[derive(Clone)]
pub struct Tin {
    nodes: Vec<Point3>,
    triangles: Vec<[u32; 3]>,
    quilt: Option<Quilt>,
}

impl std::fmt::Debug for Tin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Tin")
            .field("nodes", &self.nodes)
            .field("triangles", &self.triangles)
            .finish()
    }
}

/// Two surfaces are equal when they are the same triangles, however they were put
/// together.
impl PartialEq for Tin {
    fn eq(&self, other: &Tin) -> bool {
        self.nodes == other.nodes && self.triangles == other.triangles
    }
}

/// Why a set of nodes and triangles is not a TIN.
#[derive(Debug, Clone, PartialEq)]
pub enum TinError {
    NonFiniteNode {
        node: usize,
    },
    IndexOutOfRange {
        triangle: usize,
        index: u32,
    },
    /// A triangle whose plan has no area: a sliver, or two corners on one node.
    Degenerate {
        triangle: usize,
    },
    /// A node of a patch outside the patch's own bounds.
    OutOfPatch {
        node: usize,
    },
    /// Two patches lie over one another, or do not have the same nodes where they meet:
    /// the surface would have two heights there, or a gap.
    Torn {
        patch: usize,
        at: [f64; 2],
    },
}

impl std::fmt::Display for TinError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            TinError::NonFiniteNode { node } => write!(f, "node {node} is not finite"),
            TinError::IndexOutOfRange { triangle, index } => {
                write!(
                    f,
                    "triangle {triangle} names node {index}, which is not there"
                )
            }
            TinError::Degenerate { triangle } => {
                write!(f, "triangle {triangle} has no area in plan")
            }
            TinError::OutOfPatch { node } => {
                write!(f, "node {node} is outside the patch it is a node of")
            }
            TinError::Torn { patch, at: [x, y] } => write!(
                f,
                "patch {patch} does not meet the one beside it at ({x:.3}, {y:.3})"
            ),
        }
    }
}

impl std::error::Error for TinError {}

/// Twice the signed area of a triangle's plan: positive when anticlockwise.
fn doubled_area(a: Point3, b: Point3, c: Point3) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

pub(crate) fn edges_of(triangles: &[[u32; 3]]) -> HashSet<(u32, u32)> {
    triangles
        .iter()
        .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)])
        .map(|(a, b)| (a.min(b), a.max(b)))
        .collect()
}

/// The triangles turned anticlockwise seen from above, whichever way round they were given.
fn oriented(nodes: &[Point3], triangles: Vec<[u32; 3]>) -> Result<Vec<[u32; 3]>, TinError> {
    if let Some(node) = nodes.iter().position(|point| !point.is_finite()) {
        return Err(TinError::NonFiniteNode { node });
    }
    let mut oriented = Vec::with_capacity(triangles.len());
    for (index, triangle) in triangles.into_iter().enumerate() {
        for &corner in &triangle {
            if corner as usize >= nodes.len() {
                return Err(TinError::IndexOutOfRange {
                    triangle: index,
                    index: corner,
                });
            }
        }
        let [a, b, c] = triangle.map(|corner| nodes[corner as usize]);
        let area = doubled_area(a, b, c);
        if area.abs() / 2.0 < Tin::MIN_AREA {
            return Err(TinError::Degenerate { triangle: index });
        }
        oriented.push(if area > 0.0 {
            triangle
        } else {
            [triangle[0], triangle[2], triangle[1]]
        });
    }
    Ok(oriented)
}

impl Tin {
    /// Plan area below which a triangle is taken for a sliver, square metres.
    pub const MIN_AREA: f64 = 1e-9;

    /// A TIN from its nodes and the triangles over them. Every triangle is turned
    /// anticlockwise seen from above, whichever way round it was given.
    pub fn new(nodes: Vec<Point3>, triangles: Vec<[u32; 3]>) -> Result<Tin, TinError> {
        let triangles = oriented(&nodes, triangles)?;
        Ok(Tin {
            nodes,
            triangles,
            quilt: None,
        })
    }

    /// A TIN of patches that meet: no two of them over one another, and wherever one's
    /// node is on another's edge, that one's node too, at the same height.
    pub fn of_patches(patches: Vec<Arc<Patch>>) -> Result<Tin, TinError> {
        let widths = patches.iter().map(|patch| {
            (patch.bounds[2] - patch.bounds[0]).max(patch.bounds[3] - patch.bounds[1])
        });
        let mut places = Grid::new(widths.fold(1.0, f64::max));
        for (index, patch) in patches.iter().enumerate() {
            let [west, south, east, north] = patch.bounds;
            let over = places
                .covering([west, south], [east, north])
                .map(|&other: &usize| patches[other].bounds)
                .find(|b| b[0] < east && b[2] > west && b[1] < north && b[3] > south);
            if let Some(other) = over {
                let at = [west.max(other[0]), south.max(other[1])];
                return Err(TinError::Torn { patch: index, at });
            }
            places.insert([west, south], [east, north], index);
        }
        let mut quilt = Quilt {
            patches,
            first: Vec::new(),
            places,
        };
        let mut nodes: Vec<Point3> = Vec::new();
        let mut triangles = Vec::new();
        let mut shared: HashMap<Spot, u32> = HashMap::new();
        let mut placed = Vec::new();
        for (index, patch) in quilt.patches.iter().enumerate() {
            placed.clear();
            for &node in &patch.nodes {
                let next = nodes.len() as u32;
                if !patch.on_edge(node) {
                    nodes.push(node);
                    placed.push(next);
                    continue;
                }
                let torn = TinError::Torn {
                    patch: index,
                    at: [node.x, node.y],
                };
                let mut beside = quilt.at(node.x, node.y);
                if beside.any(|(_, other)| other.node_at(node).is_none()) {
                    return Err(torn);
                }
                let place = *shared.entry(spot(node)).or_insert(next);
                if place == next {
                    nodes.push(node);
                } else if nodes[place as usize].z != node.z {
                    return Err(torn);
                }
                placed.push(place);
            }
            quilt.first.push(triangles.len());
            let own = patch.triangles.iter();
            triangles.extend(own.map(|triangle| triangle.map(|corner| placed[corner as usize])));
        }
        Ok(Tin {
            nodes,
            triangles,
            quilt: Some(quilt),
        })
    }

    /// The surface of patches that `nodes` and `triangles` were, from where the seams
    /// between them are: every `x` and every `y`, ascending, the outermost edges too.
    pub fn along_seams(
        nodes: Vec<Point3>,
        triangles: Vec<[u32; 3]>,
        [xs, ys]: [&[f64]; 2],
    ) -> Result<Tin, TinError> {
        let columns = xs.len().saturating_sub(1);
        let count = columns.saturating_mul(ys.len().saturating_sub(1));
        // A patch has a triangle at the least.
        if count > triangles.len() {
            let at = [xs[0], ys[0]];
            return Err(TinError::Torn { patch: 0, at });
        }
        let mut shares = vec![Vec::new(); count];
        for triangle in oriented(&nodes, triangles)? {
            let corners = triangle.map(|corner| nodes[corner as usize]);
            let slot = |edges: &[f64], of: fn(&Point3) -> f64| {
                let middle = corners.iter().map(of).sum::<f64>() / 3.0;
                let after = edges.partition_point(|&edge| edge <= middle);
                (1..edges.len()).contains(&after).then(|| after - 1)
            };
            let Some((i, j)) = slot(xs, |p| p.x).zip(slot(ys, |p| p.y)) else {
                let node = triangle[0] as usize;
                return Err(TinError::OutOfPatch { node });
            };
            shares[j * columns + i].push(triangle);
        }
        let mut patches = Vec::with_capacity(shares.len());
        // Each patch's own number for a node, by the node, and whose number it is.
        let mut own = vec![(usize::MAX, 0); nodes.len()];
        for (index, share) in shares.into_iter().enumerate() {
            let (i, j) = (index % columns, index / columns);
            let mut within = Vec::new();
            let share = share.into_iter().map(|triangle| {
                triangle.map(|corner| {
                    let held = &mut own[corner as usize];
                    if held.0 != index {
                        *held = (index, within.len() as u32);
                        within.push(nodes[corner as usize]);
                    }
                    held.1
                })
            });
            let share = share.collect();
            let bounds = [xs[i], ys[j], xs[i + 1], ys[j + 1]];
            patches.push(Arc::new(Patch::new(bounds, within, share)?));
        }
        Tin::of_patches(patches)
    }

    /// Where the seams between its patches are, as [`Tin::along_seams`] is given them, if
    /// they are the squares of a grid.
    pub fn seams(&self) -> Option<[Vec<f64>; 2]> {
        let patches = self.patches();
        let [xs, ys] = [0, 1].map(|low| {
            let edges = patches
                .iter()
                .flat_map(|patch| [patch.bounds[low], patch.bounds[low + 2]]);
            let mut edges: Vec<f64> = edges.collect();
            edges.sort_by(f64::total_cmp);
            edges.dedup();
            edges
        });
        let grid = !patches.is_empty() && (xs.len() - 1) * (ys.len() - 1) == patches.len();
        grid.then_some([xs, ys])
    }

    /// The patches it was put together of, or none.
    pub fn patches(&self) -> &[Arc<Patch>] {
        self.quilt.as_ref().map_or(&[], |quilt| &quilt.patches)
    }

    /// Finds nodes and edges by where they are in plan.
    pub(crate) fn index(&self) -> TinIndex<'_> {
        let whole = self.quilt.is_none().then(|| {
            let nodes = self.nodes.iter().enumerate();
            let index = nodes.map(|(at, node)| (spot(*node), at as u32)).collect();
            (index, self.edges())
        });
        TinIndex { tin: self, whole }
    }

    /// How many of its edges it folds over at, and how many of its triangles overlap
    /// another. Patches lie beside one another and each inside its own bounds, or they
    /// would be no surface: only within one can anything be over anything.
    pub(crate) fn flaws(&self) -> (usize, usize) {
        match &self.quilt {
            None => flaws_of(&self.nodes, &self.triangles),
            Some(quilt) => (quilt.patches.iter())
                .map(|patch| patch.flaws())
                .fold((0, 0), |sum, flaws| (sum.0 + flaws.0, sum.1 + flaws.1)),
        }
    }

    pub fn nodes(&self) -> &[Point3] {
        &self.nodes
    }

    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// The corners of triangle `index`.
    pub fn corners(&self, index: usize) -> [Point3; 3] {
        self.triangles[index].map(|corner| self.nodes[corner as usize])
    }

    /// Every edge, once, as its two node indices in ascending order.
    pub fn edges(&self) -> HashSet<(u32, u32)> {
        edges_of(&self.triangles)
    }

    /// The smallest box round the nodes in plan: `[min_x, min_y, max_x, max_y]`.
    pub fn bounds(&self) -> Option<[f64; 4]> {
        let first = self.nodes.first()?;
        Some(self.nodes.iter().fold(
            [first.x, first.y, first.x, first.y],
            |[x0, y0, x1, y1], point| {
                [
                    x0.min(point.x),
                    y0.min(point.y),
                    x1.max(point.x),
                    y1.max(point.y),
                ]
            },
        ))
    }

    /// An index for asking the surface its height, which a TIN of any size needs:
    /// finding the triangle over a point by trying them all is a scan per query.
    pub fn locator(&self) -> TinLocator<'_> {
        TinLocator::new(self)
    }
}

/// Every edge of some triangles, once, as its two nodes in ascending order.
type Edges = HashSet<(u32, u32)>;

/// Answers what of a [`Tin`] is at a place in plan, from one table of the surface, or for
/// a surface of patches each patch's own.
pub(crate) struct TinIndex<'a> {
    tin: &'a Tin,
    whole: Option<(HashMap<Spot, u32>, Edges)>,
}

impl TinIndex<'_> {
    /// The patches over a place, or none of a surface that is not of them.
    fn over(&self, x: f64, y: f64) -> impl Iterator<Item = &Arc<Patch>> {
        let quilt = self.tin.quilt.iter();
        quilt.flat_map(move |quilt| quilt.at(x, y).map(|(_, patch)| patch))
    }

    pub fn node_at(&self, at: Point3) -> Option<Point3> {
        if let Some((index, _)) = &self.whole {
            return Some(self.tin.nodes[*index.get(&spot(at))? as usize]);
        }
        let mut over = self.over(at.x, at.y);
        over.find_map(|patch| Some(patch.nodes[patch.node_at(at)? as usize]))
    }

    /// Whether a stretch between two places is an edge.
    pub fn has_edge(&self, a: Point3, b: Point3) -> bool {
        let edge = |ends: Option<(u32, u32)>, edges: &Edges| {
            ends.is_some_and(|(a, b)| edges.contains(&(a.min(b), a.max(b))))
        };
        if let Some((index, edges)) = &self.whole {
            let at = |p| index.get(&spot(p)).copied();
            return edge(at(a).zip(at(b)), edges);
        }
        let mut over = self.over((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
        over.any(|patch| edge(patch.node_at(a).zip(patch.node_at(b)), patch.edges()))
    }
}

/// Triangles by the squares of a grid their boxes touch.
#[derive(Debug, Clone)]
struct Buckets {
    origin: [f64; 2],
    cell: f64,
    columns: usize,
    rows: usize,
    buckets: Vec<Vec<u32>>,
}

impl Buckets {
    fn new(bounds: [f64; 4], nodes: &[Point3], triangles: &[[u32; 3]]) -> Buckets {
        let width = (bounds[2] - bounds[0]).max(1e-6);
        let height = (bounds[3] - bounds[1]).max(1e-6);
        // About one triangle per cell on average, which keeps both the grid and
        // each bucket small.
        let count = triangles.len().max(1) as f64;
        let cell = ((width * height) / count).sqrt().max(1e-3);
        let columns = ((width / cell).ceil() as usize).clamp(1, 4096);
        let rows = ((height / cell).ceil() as usize).clamp(1, 4096);
        let cell = (width / columns as f64).max(height / rows as f64);
        let mut buckets = vec![Vec::new(); columns * rows];
        let clamp = |value: f64, count: usize| (value.floor().max(0.0) as usize).min(count - 1);
        for (index, triangle) in triangles.iter().enumerate() {
            let corners = triangle.map(|corner| nodes[corner as usize]);
            let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
            for corner in corners {
                x0 = x0.min(corner.x);
                y0 = y0.min(corner.y);
                x1 = x1.max(corner.x);
                y1 = y1.max(corner.y);
            }
            let (i0, i1) = (
                clamp((x0 - bounds[0]) / cell, columns),
                clamp((x1 - bounds[0]) / cell, columns),
            );
            let (j0, j1) = (
                clamp((y0 - bounds[1]) / cell, rows),
                clamp((y1 - bounds[1]) / cell, rows),
            );
            for j in j0..=j1 {
                for i in i0..=i1 {
                    buckets[j * columns + i].push(index as u32);
                }
            }
        }
        Buckets {
            origin: [bounds[0], bounds[1]],
            cell,
            columns,
            rows,
            buckets,
        }
    }

    /// The triangle whose plan holds `(x, y)`, and the point's barycentric weights in it.
    fn locate(
        &self,
        nodes: &[Point3],
        triangles: &[[u32; 3]],
        x: f64,
        y: f64,
    ) -> Option<(usize, [f64; 3])> {
        let i = ((x - self.origin[0]) / self.cell).floor();
        let j = ((y - self.origin[1]) / self.cell).floor();
        // A point a rounding error outside the box still finds the edge triangle.
        let tolerance = 1e-9 * self.cell.max(1.0);
        if i < -1.0 || j < -1.0 || i > self.columns as f64 || j > self.rows as f64 {
            return None;
        }
        let i = (i.max(0.0) as usize).min(self.columns - 1);
        let j = (j.max(0.0) as usize).min(self.rows - 1);
        let probe = Point3::new(x, y, 0.0);
        for &triangle in &self.buckets[j * self.columns + i] {
            let [a, b, c] = triangles[triangle as usize].map(|corner| nodes[corner as usize]);
            let area = doubled_area(a, b, c);
            let wa = doubled_area(probe, b, c) / area;
            let wb = doubled_area(a, probe, c) / area;
            let wc = 1.0 - wa - wb;
            if wa >= -tolerance && wb >= -tolerance && wc >= -tolerance {
                return Some((triangle as usize, [wa, wb, wc]));
            }
        }
        None
    }
}

/// Answers "how high is the land here" of a [`Tin`], from a bucket grid over its
/// triangles: the surface's, or for a surface of patches each patch's own.
pub struct TinLocator<'a> {
    tin: &'a Tin,
    whole: Option<Buckets>,
}

impl<'a> TinLocator<'a> {
    fn new(tin: &'a Tin) -> Self {
        let whole = tin
            .quilt
            .is_none()
            .then(|| Buckets::new(tin.bounds().unwrap_or([0.0; 4]), &tin.nodes, &tin.triangles));
        TinLocator { tin, whole }
    }

    /// The triangle whose plan holds `(x, y)`, and the point's barycentric weights
    /// in it. `None` off the surface.
    pub fn locate(&self, x: f64, y: f64) -> Option<(usize, [f64; 3])> {
        if let Some(whole) = &self.whole {
            return whole.locate(&self.tin.nodes, &self.tin.triangles, x, y);
        }
        let quilt = self.tin.quilt.as_ref()?;
        let mut over = quilt.at(x, y);
        over.find_map(|(index, patch)| {
            let (triangle, weights) =
                patch
                    .buckets()
                    .locate(&patch.nodes, &patch.triangles, x, y)?;
            Some((quilt.first[index] + triangle, weights))
        })
    }

    /// The land's height at `(x, y)`, read off the triangle over it. `None` off
    /// the surface.
    pub fn height_at(&self, x: f64, y: f64) -> Option<f64> {
        let (triangle, [wa, wb, wc]) = self.locate(x, y)?;
        let [a, b, c] = self.tin.corners(triangle);
        Some(wa * a.z + wb * b.z + wc * c.z)
    }
}

/// A TIN surface: the land over some extent, as one feature.
#[derive(Debug, Clone, PartialEq)]
pub struct TinSurface {
    pub id: TinSurfaceId,
    /// The site the surface is part of, when it is part of one.
    pub site: Option<SiteId>,
    /// The breaklines of this surface, in the order they were laid.
    pub breaklines: Vec<TinBreaklineId>,
    pub tin: Tin,
}

/// A line along which the land changes slope abruptly: an edge of its surface's
/// triangulation that means something.
#[derive(Debug, Clone, PartialEq)]
pub struct TinBreakline {
    pub id: TinBreaklineId,
    pub surface: TinSurfaceId,
    /// What the line is the edge of, in the generator's words: `crest`, `toe`,
    /// `ridge`, `valley`, `road_edge`.
    pub kind: String,
    /// Closed when its last vertex is its first.
    pub line: Polyline3,
}

impl TinBreakline {
    pub fn is_closed(&self) -> bool {
        self.line.first().distance_to(self.line.last()) < Polyline3::MIN_SEGMENT
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Tin {
        Tin::new(
            vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(10.0, 0.0, 10.0),
                Point3::new(10.0, 10.0, 20.0),
                Point3::new(0.0, 10.0, 10.0),
            ],
            // The second one clockwise, to be turned round.
            vec![[0, 1, 2], [0, 3, 2]],
        )
        .unwrap()
    }

    #[test]
    fn every_triangle_is_turned_anticlockwise() {
        let tin = square();
        for index in 0..tin.triangles().len() {
            let [a, b, c] = tin.corners(index);
            assert!(doubled_area(a, b, c) > 0.0);
        }
        assert_eq!(tin.edges().len(), 5);
    }

    #[test]
    fn the_height_is_read_off_the_triangle_over_the_point() {
        let tin = square();
        let locator = tin.locator();
        // The plane z = x + y, sampled anywhere on the square.
        for (x, y) in [(0.0, 0.0), (2.5, 7.5), (10.0, 10.0), (9.0, 1.0), (5.0, 5.0)] {
            let height = locator.height_at(x, y).unwrap();
            assert!((height - (x + y)).abs() < 1e-9, "{x},{y} -> {height}");
        }
        assert_eq!(locator.height_at(11.0, 5.0), None);
    }

    /// The square `[x, x + 10]` by `[0, 10]` on the plane `z = x + y`, its middle a node.
    fn patch(x: f64, side: Option<f64>) -> Arc<Patch> {
        let mut ring = vec![[x, 0.0], [x + 10.0, 0.0], [x + 10.0, 10.0], [x, 10.0]];
        if let Some(y) = side {
            ring.insert(2, [x + 10.0, y]);
        }
        let mut nodes = vec![Point3::new(x + 5.0, 5.0, x + 10.0)];
        nodes.extend(ring.iter().map(|&[x, y]| Point3::new(x, y, x + y)));
        let count = ring.len() as u32;
        let triangles = (0..count).map(|k| [0, 1 + k, 1 + (k + 1) % count]);
        let bounds = [x, 0.0, x + 10.0, 10.0];
        Arc::new(Patch::new(bounds, nodes, triangles.collect()).unwrap())
    }

    #[test]
    fn a_surface_of_patches_is_one_surface() {
        let tin = Tin::of_patches(vec![patch(0.0, None), patch(10.0, None)]).unwrap();
        // The two nodes on the edge between them are one each.
        assert_eq!((tin.nodes().len(), tin.triangles().len()), (8, 8));
        let whole = Tin::new(tin.nodes().to_vec(), tin.triangles().to_vec()).unwrap();
        assert_eq!(tin, whole);
        let (ours, theirs) = (tin.locator(), whole.locator());
        for (x, y) in [
            (1.0, 1.0),
            (10.0, 5.0),
            (13.0, 9.0),
            (20.0, 0.0),
            (21.0, 5.0),
        ] {
            assert_eq!(
                ours.height_at(x, y).map(|z| (z * 1e9).round()),
                theirs.height_at(x, y).map(|z| (z * 1e9).round()),
            );
        }
        for (index, _) in tin.triangles().iter().enumerate() {
            let [a, b, c] = tin.corners(index);
            let middle = [(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0];
            assert_eq!(ours.locate(middle[0], middle[1]).unwrap().0, index);
        }
        let at = |x: f64, y: f64| Point3::new(x, y, 0.0);
        for index in [tin.index(), whole.index()] {
            assert!(index.has_edge(at(10.0, 0.0), at(10.0, 10.0)));
            assert!(!index.has_edge(at(5.0, 5.0), at(15.0, 5.0)));
            assert_eq!(index.node_at(at(20.0, 10.0)).unwrap().z, 30.0);
            assert_eq!(index.node_at(at(1.0, 1.0)), None);
        }
    }

    #[test]
    fn a_surface_is_its_patches_again_from_its_seams() {
        let tin = Tin::of_patches(vec![patch(0.0, None), patch(10.0, None)]).unwrap();
        let [xs, ys] = tin.seams().unwrap();
        assert_eq!(
            (&xs[..], &ys[..]),
            (&[0.0, 10.0, 20.0][..], &[0.0, 10.0][..])
        );
        let (nodes, triangles) = (tin.nodes().to_vec(), tin.triangles().to_vec());
        let along = |xs: &[f64]| Tin::along_seams(nodes.clone(), triangles.clone(), [xs, &ys]);
        let again = along(&xs).unwrap();
        assert_eq!(again, tin);
        assert_eq!(again.patches(), tin.patches());
        // A seam that is through a triangle, land outside them all, and more than there are.
        assert!(along(&[0.0, 9.0, 20.0]).is_err());
        assert!(along(&[0.0, 10.0]).is_err());
        assert!(along(&(0..99).map(f64::from).collect::<Vec<_>>()).is_err());
        assert_eq!(square().seams(), None);
    }

    #[test]
    fn patches_that_do_not_meet_are_no_surface() {
        let torn = |a, b| matches!(Tin::of_patches(vec![a, b]), Err(TinError::Torn { .. }));
        // A node on the edge that the patch beside it has not.
        assert!(torn(patch(0.0, Some(4.0)), patch(10.0, None)));
        assert!(torn(patch(10.0, None), patch(0.0, Some(4.0))));
        // One over the other.
        assert!(torn(patch(0.0, None), patch(5.0, None)));
        // Two heights of one node.
        let mut raised = (*patch(10.0, None)).clone();
        for node in &mut raised.nodes {
            node.z += 0.1;
        }
        assert!(torn(patch(0.0, None), Arc::new(raised)));
        let outside = vec![at3(0.0, 0.0), at3(2.0, 0.0), at3(0.0, 2.0)];
        assert_eq!(
            Patch::new([0.0, 0.0, 1.0, 1.0], outside, vec![[0, 1, 2]]),
            Err(TinError::OutOfPatch { node: 1 })
        );
    }

    fn at3(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    #[test]
    fn a_sliver_or_a_missing_node_is_not_a_tin() {
        let nodes = vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ];
        assert_eq!(
            Tin::new(nodes.clone(), vec![[0, 1, 2]]),
            Err(TinError::Degenerate { triangle: 0 })
        );
        assert_eq!(
            Tin::new(nodes, vec![[0, 1, 3]]),
            Err(TinError::IndexOutOfRange {
                triangle: 0,
                index: 3
            })
        );
    }
}
