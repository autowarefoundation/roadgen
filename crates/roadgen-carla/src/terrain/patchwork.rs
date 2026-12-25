//! The land in blocks: the same land, triangulated a block at a time.
//!
//! What is in a block is worked out from the roads that come within a verge of it, the
//! ground in it and the lines the ground breaks along there, and from nothing else. So a
//! block that has the same of all of those as the last time is the one that was made
//! then. [`crate::blocks`] is how they come to be one surface.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::{Arc, OnceLock};

use roadgen_core::geometry::plan::{bounds as box_of, grown, PlanPoint};
use roadgen_core::geometry::{Point3, Vector3};
use roadgen_core::semantics::SemanticClass;

use super::{knit, sheets, toes, Edges, Index, Land, Lines, Polygon, Section, Sheet};
use crate::blocks::{
    each, place, rim, square_of, squares_of, Block, Held, Key, Keyed, Place, Seams, Wanted, Within,
};
use crate::ground::Ground;
use crate::mesh::{upright, Mesh};
use crate::scene::SceneMesh;

/// The land, in pieces that lie beside one another.
pub(crate) struct Patchwork {
    seams: Seams,
    pieces: Vec<Piece>,
    /// The squares of the plan it is wanted in, when that is not everywhere: there it is
    /// whole.
    squares: Option<HashSet<[i32; 2]>>,
}

struct Piece {
    block: Block,
    bounds: [f64; 4],
    key: Key,
    made: Arc<Made>,
}

/// What a block comes to, and once somebody has asked which way it leans.
#[derive(Debug)]
pub(crate) struct Made {
    sheets: Vec<Sheet>,
    lean: OnceLock<Lean>,
}

/// Which way the triangles of a piece face round each of its points: the sum of their
/// normals, each as long as twice the triangle's area.
#[derive(Debug)]
struct Lean {
    /// By the sheet and the point's place in it.
    sums: Vec<Vec<Vector3>>,
    /// Of the points on the piece's edge, by the material and the point.
    rim: HashMap<(usize, [u64; 3]), Vector3>,
}

impl Piece {
    fn on_rim(&self, p: &Point3) -> bool {
        let [west, south, east, north] = self.bounds;
        p.x <= west || p.x >= east || p.y <= south || p.y >= north
    }

    fn lean(&self) -> &Lean {
        self.made.lean.get_or_init(|| {
            let mut rim = HashMap::new();
            let sums = self
                .made
                .sheets
                .iter()
                .map(|(material, points, triangles)| {
                    let mut sums = vec![Vector3::ZERO; points.len()];
                    for triangle in triangles {
                        let [a, b, c] = triangle.map(|corner| points[corner as usize]);
                        let facing = (b - a).cross(c - a);
                        for corner in triangle {
                            let sum = &mut sums[*corner as usize];
                            *sum = *sum + facing;
                        }
                    }
                    for (point, sum) in points.iter().zip(&sums) {
                        if self.on_rim(point) {
                            let held = rim.entry((*material, bits(point))).or_insert(Vector3::ZERO);
                            *held = *held + *sum;
                        }
                    }
                    sums
                });
            let sums = sums.collect();
            Lean { sums, rim }
        })
    }
}

fn bits(p: &Point3) -> [u64; 3] {
    p.as_array().map(f64::to_bits)
}

/// One of the land's lines, with the box round what it reaches and a digest of it.
struct Filed<'a> {
    reach: [f64; 4],
    key: Key,
    line: &'a [Point3],
    /// Whether it joins back to its first point.
    closed: bool,
    /// What of it is in each block, once a block has to be made.
    shares: OnceLock<HashMap<Block, Within>>,
}

impl<'a> Filed<'a> {
    fn road(section: &'a Section, by: f64) -> Filed<'a> {
        // All of a section there is: its footprint is its ring.
        let Section {
            ring,
            toes,
            footprint: _,
        } = section;
        let mut key = Keyed::new();
        key.points(ring);
        for &(vertex, toe) in toes {
            key.number(vertex as u64).points(&[toe]);
        }
        let points = ring.iter().chain(toes.iter().map(|(_, toe)| toe));
        Filed::new(points, by, key.done(), ring, true)
    }

    fn breakline(line: &'a [Point3]) -> Filed<'a> {
        let key = Keyed::new().points(line).done();
        Filed::new(line.iter(), 0.0, key, line, false)
    }

    fn new<'p>(
        points: impl Iterator<Item = &'p Point3>,
        by: f64,
        key: Key,
        line: &'a [Point3],
        closed: bool,
    ) -> Filed<'a> {
        let plan: Vec<PlanPoint> = points.map(|p| [p.x, p.y]).collect();
        Filed {
            reach: grown(box_of(&plan), by),
            key,
            line,
            closed,
            shares: OnceLock::new(),
        }
    }

    fn within(&self, seams: &Seams, block: Block) -> Option<&Within> {
        let shares = self.shares.get_or_init(|| {
            let mut line = self.line.to_vec();
            if self.closed {
                line.extend(self.line.first());
            }
            seams.share([&seams.crossed(&line, 0.0)[..]].into_iter())
        });
        shares.get(&block)
    }
}

impl Patchwork {
    /// `land` over `ground`, or `None` where it is not built in blocks: where the ground's
    /// own points move with whatever is on the map, or a structure is over or under it. With
    /// `wanted`, no more of it than those squares take.
    pub(crate) fn of(
        land: &Land,
        ground: &Ground,
        verge: f64,
        wanted: Option<&Wanted>,
        kept: &Held<Place, Made>,
    ) -> Option<Patchwork> {
        if land.sections.is_empty() || !(land.bores.is_empty() && land.decks.is_empty()) {
            return None;
        }
        let seams = ground.seams()?;
        // A hair more than the verge, so that who is within it is no matter of rounding.
        let by = verge.max(0.0) + 0.1;
        let rings = land.sections.iter().map(|section| Filed::road(section, by));
        let rings: Vec<Filed> = rings.collect();
        let lines = ground
            .breaklines()
            .iter()
            .map(|line| Filed::breakline(line));
        let lines: Vec<Filed> = lines.collect();
        let rings_of = seams.filed(rings.iter().map(|ring| ring.reach));
        let lines_of = seams.filed(lines.iter().map(|line| line.reach));
        let near = |of: &HashMap<Block, Vec<usize>>, block: Block| -> Vec<usize> {
            of.get(&block).cloned().unwrap_or_default()
        };
        let mut blocks: Vec<Block> = seams.blocks().collect();
        let mut squares = None;
        if let Some(wanted) = wanted {
            // Any square a block there has a part in may have a triangle that reaches there.
            // It takes all the blocks it is over, and for their edges those round them.
            let there = blocks.iter().map(|&block| seams.bounds(block));
            let there = there.filter(|&bounds| wanted.touched(bounds));
            let taken: HashSet<[i32; 2]> = there
                .flat_map(|bounds| squares_of(bounds, wanted.tile))
                .collect();
            let mut over = blocks.clone();
            over.retain(|&block| {
                squares_of(seams.bounds(block), wanted.tile).any(|square| taken.contains(&square))
            });
            let round: HashSet<Block> = over.iter().flat_map(|&block| seams.round(block)).collect();
            blocks.retain(|block| round.contains(block));
            squares = Some(taken);
        }
        let wanted: Vec<(Place, Key)> = each(&blocks, |&block| {
            let bounds = seams.bounds(block);
            let mut key = Keyed::new();
            key.value(verge);
            ground.read(bounds, &mut key);
            for index in near(&rings_of, block) {
                key.key(rings[index].key);
            }
            key.number(0);
            for index in near(&lines_of, block) {
                key.key(lines[index].key);
            }
            (place(bounds), key.done())
        });
        let made = kept.renew(&wanted, |index| {
            let block = blocks[index];
            let roads = near(&rings_of, block).into_iter();
            let roads: Vec<_> = roads.map(|at| (&*land.sections[at], &rings[at])).collect();
            let breaks = near(&lines_of, block).into_iter();
            let breaks: Vec<_> = breaks.map(|at| &lines[at]).collect();
            Made {
                sheets: piece(&seams, block, &roads, &breaks, ground, verge),
                lean: OnceLock::new(),
            }
        });
        let pieces = wanted.iter().zip(blocks).zip(made);
        let pieces = pieces.map(|((&(_, key), block), made)| Piece {
            block,
            bounds: seams.bounds(block),
            key,
            made,
        });
        Some(Patchwork {
            pieces: pieces.collect(),
            seams,
            squares,
        })
    }

    /// Adds up everything there is of it.
    pub(crate) fn read(&self, key: &mut Keyed) {
        for piece in &self.pieces {
            key.key(piece.key);
        }
    }

    /// Adds the whole of it to `mesh`, as one surface: a point on a seam is one point.
    pub(crate) fn fill(&self, mesh: &mut Mesh) {
        gather(self.pieces.iter(), mesh, |_| true, |_, _, _| None);
    }

    /// It in squares of the plan `size` metres across, each a mesh as `named` is, which is
    /// one with no triangles; a triangle is in the square its middle is in.
    pub(crate) fn tiles(
        &self,
        named: &Mesh,
        id: &str,
        size: f64,
        kept: &Held<Place, Option<Arc<SceneMesh>>>,
    ) -> Vec<Arc<SceneMesh>> {
        let mut squares: BTreeMap<[i32; 2], Vec<usize>> = Default::default();
        for (index, piece) in self.pieces.iter().enumerate() {
            for at in squares_of(piece.bounds, size) {
                if self.squares.as_ref().is_none_or(|held| held.contains(&at)) {
                    squares.entry(at).or_default().push(index);
                }
            }
        }
        let mut same = Keyed::new();
        same.text(&named.name).text(id);
        named.elements.iter().for_each(|element| {
            same.text(element);
        });
        let same = same.done();
        let squares: Vec<([i32; 2], Vec<usize>)> = squares.into_iter().collect();
        let places = self.pieces.iter().enumerate();
        let places: HashMap<Block, usize> = places.map(|(at, piece)| (piece.block, at)).collect();
        // A piece and those round it, in order.
        let round = |index: usize| {
            let blocks = self.seams.round(self.pieces[index].block);
            blocks.filter_map(|block| places.get(&block).copied())
        };
        // A point's normal is the whole land's: what is over a square's edge has a say in how
        // the land is lit along it.
        let normal = |piece: &Piece, sheet: usize, corner: u32| {
            let (material, points, _) = &piece.made.sheets[sheet];
            let point = &points[corner as usize];
            if !piece.on_rim(point) {
                return Some(upright(piece.lean().sums[sheet][corner as usize]));
            }
            let at = (*material, bits(point));
            let sums = round(places[&piece.block])
                .filter_map(|index| self.pieces[index].lean().rim.get(&at));
            Some(upright(sums.fold(Vector3::ZERO, |a, b| a + *b)))
        };
        let wanted: Vec<(Place, Key)> = squares
            .iter()
            .map(|(at, pieces)| {
                let mut key = Keyed::new();
                key.key(same);
                let used: BTreeSet<usize> = pieces.iter().flat_map(|&index| round(index)).collect();
                used.into_iter().for_each(|index| {
                    key.key(self.pieces[index].key);
                });
                let [x, y] = at.map(|n| f64::from(n) * size);
                (place([x, y, x + size, y + size]), key.done())
            })
            .collect();
        let made = kept.renew(&wanted, |index| {
            let (at, pieces) = &squares[index];
            let mut mesh = named.clone();
            let pieces = pieces.iter().map(|&index| &self.pieces[index]);
            gather(
                pieces,
                &mut mesh,
                |corners| square_of(corners, size) == *at,
                normal,
            );
            if mesh.is_empty() {
                return None;
            }
            let id = format!("{id}@{}_{}", at[0], at[1]);
            let mut entry = SceneMesh::new(mesh, SemanticClass::Terrain, id);
            entry.tile = Some(*at);
            Some(Arc::new(entry))
        });
        made.iter().filter_map(|made| (**made).clone()).collect()
    }
}

/// Adds those triangles of `pieces` that are `wanted` to `mesh`, a sheet to a material, with
/// the `normal` of each point where one is said, by its piece, its sheet and its place there.
fn gather<'p>(
    pieces: impl Iterator<Item = &'p Piece>,
    mesh: &mut Mesh,
    wanted: impl Fn([Point3; 3]) -> bool,
    normal: impl Fn(&Piece, usize, u32) -> Option<Vector3>,
) {
    #[derive(Default)]
    struct Gathered {
        points: Vec<Point3>,
        normals: Vec<Vector3>,
        triangles: Vec<[u32; 3]>,
        placed: HashMap<[u64; 3], u32>,
    }
    let mut sheets: BTreeMap<usize, Gathered> = BTreeMap::new();
    let every = pieces.flat_map(|piece| (0..piece.made.sheets.len()).map(move |at| (piece, at)));
    for (piece, at) in every {
        let (material, positions, triangles) = &piece.made.sheets[at];
        for triangle in triangles {
            if wanted(triangle.map(|corner| positions[corner as usize])) {
                let sheet = sheets.entry(*material).or_default();
                let corners = triangle.map(|corner| {
                    let p = positions[corner as usize];
                    let next = sheet.points.len() as u32;
                    *sheet.placed.entry(bits(&p)).or_insert_with(|| {
                        sheet.points.push(p);
                        sheet.normals.extend(normal(piece, at, corner));
                        next
                    })
                });
                sheet.triangles.push(corners);
            }
        }
    }
    if let Some(&material) = sheets.keys().next() {
        mesh.materials = vec![material];
    }
    for (material, sheet) in &sheets {
        let slot = mesh.slot_for(*material);
        mesh.sheet(&sheet.points, &sheet.triangles, slot);
        mesh.shading.extend(&sheet.normals);
    }
}

/// The land of one block.
fn piece(
    seams: &Seams,
    block: Block,
    roads: &[(&Section, &Filed)],
    breaklines: &[&Filed],
    ground: &Ground,
    verge: f64,
) -> Vec<Sheet> {
    let bounds = seams.bounds(block);
    let [west, south, east, north] = bounds;
    let sections: Vec<&Section> = roads.iter().map(|&(section, _)| section).collect();
    let rings = roads
        .iter()
        .filter_map(|(_, ring)| ring.within(seams, block));
    let mut marks = Vec::new();
    let mut lines: Vec<Vec<Point3>> = Vec::new();
    for ring in rings {
        marks.extend(&ring.marks);
        lines.extend(ring.runs.iter().map(|(_, run)| run.points.clone()));
    }
    let footprints: Vec<&Polygon> = sections.iter().map(|section| &section.footprint).collect();
    let roads = Index::new(&footprints);
    let edges = Edges::new(&sections, verge.max(0.0));
    let clear = |p: &Point3| !roads.contains(p.x, p.y) && !edges.within(p, None);
    let of_roads = lines.len();
    for line in breaklines
        .iter()
        .filter_map(|line| line.within(seams, block))
    {
        marks.extend(line.marks.iter().filter(|point| clear(point)));
        for (_, run) in &line.runs {
            let runs = run.points.split(|point| !clear(point));
            lines.extend(runs.filter(|run| !run.is_empty()).map(<[_]>::to_vec));
        }
    }

    let mut land = ground.within(seams, block);
    land.free.retain(clear);
    for stops in &mut land.stops {
        stops.retain(clear);
    }
    // Toes a step in from the seams, whose own points are what slopes down there.
    let margin = (verge / 4.0).max(0.1);
    let inside = |toe: &Point3| {
        toe.x - west > margin
            && east - toe.x > margin
            && toe.y - south > margin
            && north - toe.y > margin
    };
    land.free
        .extend(toes(&sections, &roads, &edges).filter(inside).map(|toe| {
            let z = ground.height(toe.x, toe.y, toe.z);
            Point3::new(toe.x, toe.y, z)
        }));
    let rim = rim(bounds, land.corners, &land.stops, &marks, &mut lines);
    let mut lines = Lines {
        lines,
        roads: of_roads,
        looped: false,
    };
    knit(&mut lines, &rim, &mut land.free);
    sheets(land.free, &rim, &lines, &roads, |x, y| {
        ground.material_at(x, y)
    })
}
