//! Roads, lanes and junctions out of the surfaces of `tran:Road`.
//!
//! What a city model does not say — which way traffic runs, how many lanes there are
//! and where they go at a junction — is decided here, from the width of the road and
//! from Japan's keeping left, and [`Notes`] says how often.

use std::collections::{BTreeMap, HashMap};

use roadgen_core::builder::{LaneRef, LaneSpec, MapBuilder, RoadSpec};
use roadgen_core::geometry::{Curve3, Grid as Places, Point3, SamplingConfig};
use roadgen_core::id::{JunctionId, RoadId};
use roadgen_core::map::MapMetadata;
use roadgen_core::semantics::{BoundaryMarking, LaneType, MarkingColor, RoadMarking, RoadType};
use roadgen_core::structure::{RoadSpan, TunnelForm, TunnelSpec};
use roadgen_core::terrain::{Tin, TinLocator};
use roadgen_core::topology::{Direction, LateralSide};
use roadgen_core::trace::{Relation, Trace};
use roadgen_core::units::PositiveWidth;

use crate::frame::Frame;
use crate::gml::{Road, Use};
use crate::graph::{apart, between, Graph, Stretch, SHORTEST};
use crate::hill::gaps;
use crate::levels::{self, Piece, Storey};
use crate::surface::{Grid, Ring};
use crate::{ImportError, Notes};

type Plan = [f64; 2];

/// The most cells the grid may have: about fifteen square kilometres at half a metre.
const MOST_CELLS: f64 = 6e7;
/// The narrowest a lane is made, metres; a road takes as many as it has room for.
const NARROWEST_LANE: f64 = 2.75;
const WIDEST_LANE: f64 = 3.5;
/// The narrowest road two cars are taken to pass each other on, metres.
const TWO_WAY: f64 = 4.0;
/// The narrowest whole width of road that is taken to have footways in it.
const WITH_FOOTWAYS: f64 = 12.0;
/// The widest road with nothing down its middle, metres. What is wider is a square, a
/// bus station or a car park, which has a way across it and not lanes.
const WIDEST_ROAD: f64 = 34.0;
/// What the name of a road in a tunnel ends with.
const TUNNEL: &str = "/tunnel";
/// The widest strip between the two halves of a dual carriageway.
const MEDIAN: f64 = 12.0;
/// How far beyond an area its roads are looked at, so that the edge of the area does
/// not look like the end of a street.
pub const MARGIN: f64 = 60.0;

/// A circle the map is cut to: its middle and radius in the map's metres.
#[derive(Debug, Clone, Copy)]
pub struct Circle {
    pub middle: Plan,
    pub radius: f64,
}

impl Circle {
    pub fn holds(&self, at: Plan) -> bool {
        apart(self.middle, at) <= self.radius
    }
}

/// A road's surfaces in the map's metres.
struct Laid<'a> {
    road: &'a Road,
    lod: u8,
    surfaces: Vec<Facet>,
}

/// One polygon of a road.
struct Facet {
    purpose: Use,
    rings: Vec<Ring>,
    /// The height of each corner of the outline, where the model has one.
    heights: Option<Vec<f64>>,
}

/// Where the roads are high, by the best that is known.
struct Heights<'a> {
    grid: &'a Grid,
    /// The height at each cell of the grid, or not a number.
    cells: Vec<f32>,
    /// Some of them again, for places off the road.
    given: Places<Point3>,
    land: Option<&'a TinLocator<'a>>,
}

impl Heights<'_> {
    fn at(&self, at: Plan) -> Option<f64> {
        // What is there comes first: another road on the same grid may be a few metres
        // off and a storey down.
        if let Some(z) = (self.grid.index_at(at)).map(|cell| self.cells[cell]) {
            if !z.is_nan() {
                return Some(f64::from(z));
            }
        }
        let mut sum = 0.0;
        let mut weights = 0.0;
        for point in self.given.around(at[0], at[1]) {
            let away = apart(at, [point.x, point.y]);
            let weight = 1.0 / (away * away + 1.0);
            sum += point.z * weight;
            weights += weight;
        }
        if weights > 0.0 {
            return Some(sum / weights);
        }
        self.land?.height_at(at[0], at[1])
    }
}

/// A stretch with what runs along it decided.
struct Planned {
    spec: RoadSpec,
    junctions: [Option<usize>; 2],
    /// The driving lanes each way, rightmost first, by their place in the spec.
    lanes: [Vec<usize>; 2],
    source: usize,
    /// The width of its carriageway, metres.
    width: f64,
    /// Whether all of it is in a tunnel.
    tunnel: bool,
    /// Where it goes through a hill, from and to which stations.
    bores: Vec<[f64; 2]>,
    /// What to make of a tunnel that does not hold as it is, and its junctions then.
    deep: Option<(RoadSpec, [Option<usize>; 2])>,
}

impl Planned {
    fn dug(&self) -> bool {
        self.tunnel || !self.bores.is_empty()
    }
}

/// A storey once its middle lines are taken.
struct Floor {
    grid: Grid,
    heights: Vec<(usize, f64)>,
    /// Which of all the stretches are on it.
    stretches: std::ops::Range<usize>,
    /// Whether what is on it is said to be in a tunnel.
    tunnel: bool,
}

/// Lays the roads out and joins them, into a builder whose map is known to generate.
#[allow(clippy::too_many_arguments)]
pub fn lay_out(
    roads: &[Road],
    frame: &Frame,
    circle: Option<Circle>,
    cell: f64,
    ground: Option<&Tin>,
    metadata: MapMetadata,
    notes: &mut Notes,
    trace: &mut Trace,
) -> Result<MapBuilder, ImportError> {
    let builder = MapBuilder::new(metadata.clone());
    let locator = ground.map(Tin::locator);
    let land = locator.as_ref();
    let laid = place(roads, frame, circle)?;
    let Some(bounds) = extent(&laid, circle) else {
        return Ok(builder);
    };
    let (width, height) = (bounds[2] - bounds[0], bounds[3] - bounds[1]);
    if width / cell * (height / cell) > MOST_CELLS {
        return Err(ImportError::TooLarge { width, height });
    }

    // What is said to be in a tunnel is kept from the roads over it. Its surfaces have
    // the height of the ground, or none.
    let mut pieces: Vec<Piece<'_>> = Vec::new();
    let mut sunk: Vec<Piece<'_>> = Vec::new();
    for (index, road) in laid.iter().enumerate() {
        for facet in &road.surfaces {
            if matches!(facet.purpose, Use::Whole | Use::Carriageway) {
                let buried = road.road.tunnel;
                let on = if buried { &mut sunk } else { &mut pieces };
                on.push(Piece {
                    rings: &facet.rings,
                    heights: facet.heights.as_deref().filter(|_| !buried),
                    aloft: road.road.aloft,
                    value: index as u32 + 1,
                });
            }
        }
    }
    let storeys = levels::storeys(&Grid::new(bounds, cell), &pieces, &|at| {
        land?.height_at(at[0], at[1])
    });
    if storeys.len() > 1 {
        notes.note(format!(
            "roads pass over one another, up to {} deep, and are joined only where their \
             heights meet",
            storeys.len()
        ));
    }

    let tunnelled = if sunk.is_empty() {
        Vec::new()
    } else {
        levels::storeys(&Grid::new(bounds, cell), &sunk, &|_| None)
    };

    let mut islands = Grid::new(bounds, cell);
    for facet in laid.iter().flat_map(|road| &road.surfaces) {
        if facet.purpose == Use::Island {
            islands.fill(&facet.rings, 1);
        }
    }

    let mut planned: Vec<Planned> = Vec::new();
    let mut names: HashMap<String, usize> = HashMap::new();
    let mut counts = Counts::default();
    // The middle lines of every storey before any is given lanes: which half of a road
    // one is may be told by another a storey up.
    let mut junctions = 0;
    let mut floors: Vec<Floor> = Vec::new();
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut everything = islands.empty();
    // The roads that are not in a tunnel, for those that are to go under.
    let mut over: Places<Point3> = Places::new(10.0);
    let sparse = Grid::new(bounds, cell);
    for (cell, z) in storeys.iter().flat_map(|storey| &storey.heights) {
        if (cell % sparse.columns) % 4 == 0 && (cell / sparse.columns) % 4 == 0 {
            let at = sparse.centre(*cell);
            over.insert(at, at, Point3::new(at[0], at[1], *z));
        }
    }
    drop(sparse);
    let above = Above { land, roads: over };
    let all = (storeys.into_iter().map(|storey| (storey, false)))
        .chain(tunnelled.into_iter().map(|storey| (storey, true)));
    for (storey, tunnel) in all {
        let Storey {
            mut grid,
            heights: known,
        } = storey;
        grid.close_cracks(&islands);
        grid.fill_holes(12.0);
        let distances = grid.distances();
        let skeleton = grid.skeleton(&distances);
        let mut graph = Graph::trace(&grid, &distances, &skeleton);
        drop(skeleton);
        graph.prune();
        counts.rings += graph.rings;
        let (found, joined) = graph.stretches();
        let from = stretches.len();
        stretches.extend(found.into_iter().filter_map(|mut stretch| {
            // The junctions of each grid are counted on from those of the one before.
            for junction in stretch.junctions.iter_mut().flatten() {
                *junction += junctions;
            }
            cut_to(stretch, circle)
        }));
        junctions += joined;
        for (all, held) in everything.cells.iter_mut().zip(&grid.cells) {
            *all = (*all).max(*held);
        }
        floors.push(Floor {
            grid,
            heights: known,
            stretches: from..stretches.len(),
            tunnel,
        });
    }
    let beside = Beside::new(&everything, &stretches);
    for Floor {
        grid,
        heights: known,
        stretches: own,
        tunnel,
    } in floors
    {
        let mut heights = Heights {
            grid: &grid,
            cells: vec![f32::NAN; grid.cells.len()],
            given: Places::new(10.0),
            land,
        };
        // Every fourth cell each way is enough for a road's slope.
        for (cell, z) in known {
            heights.cells[cell] = z as f32;
            if (cell % grid.columns) % 4 == 0 && (cell / grid.columns) % 4 == 0 {
                let at = grid.centre(cell);
                heights.given.insert(at, at, Point3::new(at[0], at[1], z));
            }
        }
        let mut footways = grid.empty();
        for (index, road) in laid.iter().enumerate() {
            for facet in &road.surfaces {
                if facet.purpose == Use::Footway && beside_it(facet, &heights) {
                    footways.fill(&facet.rings, index as u32 + 1);
                }
            }
        }

        for at in own {
            let stretch = &stretches[at];
            let source = owner(&grid, stretch);
            let Some(source) = source else { continue };
            let ways = beside.ways(&everything, &islands, at, stretch);
            let Some(mut plan) = plan(
                stretch,
                ways,
                &laid[source],
                &footways,
                &heights,
                &metadata,
                &mut counts,
            ) else {
                counts.shapeless += 1;
                continue;
            };
            plan.source = source;
            let id = &laid[source].road.id;
            let held = names.entry(id.clone()).or_default();
            plan.tunnel = tunnel;
            let mark = if tunnel { TUNNEL } else { "" };
            plan.spec.name = Some(format!("{id}/{held}{mark}"));
            *held += 1;
            planned.push(plan);
        }
    }
    // The ground for a tunnel is the survey's, for what is over it is not in a cutting.
    sink(&mut planned, &mut junctions, &above, &metadata, notes);
    tunnels(&mut planned, &mut junctions, &above, &metadata, notes);
    resumed(&mut planned, &mut junctions, circle, notes);
    counts.say(notes, laid.iter().any(|road| road.lod >= 2));

    // A tunnel is as deep as the ends of it say, and where those are drawn at the
    // height of the street it comes up through what is over it.
    let mut spoiled = 0;
    let mut loose = 0;
    let mut surfaced = 0;
    let builder = loop {
        let mut said = Notes::default();
        let builder = built(&planned, &metadata, &mut said)?;
        let wrong = if planned.iter().any(Planned::dug) {
            spoilt(&builder, &planned, ground)?
        } else {
            Vec::new()
        };
        if wrong.is_empty() {
            notes.0.append(&mut said.0);
            break builder;
        }
        let mut index = 0;
        planned.retain_mut(|plan| {
            index += 1;
            if !wrong.contains(&(index - 1)) {
                return true;
            }
            let Some((spec, junctions)) = plan.deep.take() else {
                spoiled += 1;
                return false;
            };
            let before = plan.junctions;
            (plan.spec, plan.junctions) = (spec, junctions);
            loose += usize::from(plan.tunnel && plan.junctions != before);
            surfaced += usize::from(!plan.tunnel);
            plan.bores.clear();
            true
        });
    };
    let bores: usize = planned.iter().map(|plan| plan.bores.len()).sum();
    if bores > 0 {
        notes.note(format!(
            "{bores} tunnels are where a road is drawn over a hill it could not climb, and \
             go straight from the one side to the other; the model does not say so"
        ));
    }
    if surfaced > 0 {
        notes.note(format!(
            "{surfaced} roads go up over a hill as they are drawn, for a tunnel through it \
             would have too little over it"
        ));
    }
    if loose > 0 {
        notes.note(format!(
            "{loose} pieces of tunnel are joined to nothing at the mouth: the model has the \
             road outside at the height of the street, and the tunnel is under it"
        ));
    }
    if spoiled > 0 {
        notes.note(format!(
            "{spoiled} pieces of tunnel are left out: with the heights the roads round \
             them have in the model they would come up through the ground or a road"
        ));
    }
    for plan in &planned {
        let name = plan.spec.name.as_deref().unwrap_or_default();
        trace.link(
            RoadId::new(name),
            format!("road:{}", laid[plan.source].road.id),
            Relation::Part,
        );
    }
    Ok(builder)
}

/// A builder with the roads in it, joined.
fn built(
    planned: &[Planned],
    metadata: &MapMetadata,
    notes: &mut Notes,
) -> Result<MapBuilder, ImportError> {
    let refused = |error: roadgen_core::error::BuildError| ImportError::Invalid(error.to_string());
    let mut builder = MapBuilder::new(metadata.clone());
    for plan in planned {
        let id = builder.add_road(plan.spec.clone()).map_err(refused)?;
        if plan.tunnel {
            let length = (plan.spec.reference_line.horizontal_length())
                .map_err(|error| ImportError::Invalid(error.to_string()))?;
            builder
                .add_tunnel(vec![RoadSpan::new(id.clone(), 0.0, length)], bore())
                .map_err(refused)?;
        }
        for [from, to] in &plan.bores {
            builder
                .add_tunnel(vec![RoadSpan::new(id.clone(), *from, *to)], bored_through())
                .map_err(refused)?;
        }
    }
    join(&mut builder, planned, metadata, notes)?;
    Ok(builder)
}

/// The tunnels a map is not valid with.
fn spoilt(
    builder: &MapBuilder,
    planned: &[Planned],
    ground: Option<&Tin>,
) -> Result<Vec<usize>, ImportError> {
    let mut map =
        (builder.clone().finish()).map_err(|error| ImportError::Invalid(error.to_string()))?;
    if let Some(tin) = ground {
        crate::things::put_land(
            map.as_map_mut(),
            tin.clone(),
            "dem",
            &mut Trace::imported(""),
        );
    }
    let Err(error) = map.validate() else {
        return Ok(Vec::new());
    };
    let said = format!("{:?}", error.issues);
    Ok((planned.iter().enumerate())
        .filter(|(_, plan)| {
            let name = plan.spec.name.as_deref().unwrap_or_default();
            plan.dug() && said.contains(name)
        })
        .map(|(index, _)| index)
        .collect())
}

/// The kind of tunnel that is dug from above, as one from a cutting to a cutting is.
fn bore() -> TunnelSpec {
    TunnelSpec {
        form: TunnelForm::CutAndCover,
        // Its walls stand in what is left between the two halves of the road.
        walkway: 0.0,
        ..TunnelSpec::default()
    }
}

/// The kind of tunnel that goes through a hill.
fn bored_through() -> TunnelSpec {
    TunnelSpec {
        form: TunnelForm::Bored,
        ..bore()
    }
}

/// Whether a tunnel round a road generates.
fn holds(spec: &RoadSpec, metadata: &MapMetadata) -> bool {
    let mut trial = MapBuilder::new(metadata.clone());
    let built = trial.add_road(spec.clone()).ok().and_then(|id| {
        let length = spec.reference_line.horizontal_length().ok()?;
        (trial.add_tunnel(vec![RoadSpan::new(id, 0.0, length)], bore())).ok()?;
        trial.finish().ok()?.validate().ok()
    });
    built.is_some()
}

/// How far under the ground ahead of it a road that goes into a tunnel is, metres.
const UNDER: f64 = 3.0;
/// How far under the ground the road of a tunnel is, metres: its height, its lining and
/// a metre of cover.
const COVER: f64 = 6.6;
/// How steeply the road of a tunnel goes down from its mouth, rise over run.
const SLOPE: f64 = 0.08;
/// How far over the road of a tunnel the ground is where it goes in: its height and its
/// lining.
const ROOF: f64 = 5.7;
/// How far over the ground a road is that is on a bridge, metres.
const CLEAR_OF: f64 = 2.5;

/// What a tunnel has over it.
struct Above<'a> {
    land: Option<&'a TinLocator<'a>>,
    roads: Places<Point3>,
}

impl Above<'_> {
    fn ground(&self, at: Plan) -> Option<f64> {
        self.land?.height_at(at[0], at[1])
    }

    /// The lowest of the ground and the roads at a place, of those above `floor`.
    fn lowest(&self, at: Plan, floor: f64) -> Option<f64> {
        /// Half the width of a tunnel and what it is dug in, metres.
        const HALF: f64 = 7.0;
        let ground = [
            [0.0, 0.0],
            [HALF, 0.0],
            [-HALF, 0.0],
            [0.0, HALF],
            [0.0, -HALF],
        ]
        .into_iter()
        .filter_map(|[dx, dy]| self.ground([at[0] + dx, at[1] + dy]));
        (self.roads.around(at[0], at[1]))
            .filter(|road| apart(at, [road.x, road.y]) < 2.0 * HALF)
            .map(|road| road.z)
            .chain(ground)
            .filter(|over| *over > floor)
            .min_by(f64::total_cmp)
    }

    /// A tunnel's line with its middle far enough under what is over it, as far as a
    /// slope a road has gets it there from the ends that are a mouth.
    fn dipped(&self, line: &Curve3, mouths: [bool; 2], slope: f64) -> Option<Curve3> {
        let mut points = (line.to_polyline(SamplingConfig::default()).ok()?)
            .points()
            .to_vec();
        let mut along = vec![0.0];
        for pair in points.windows(2) {
            let run = apart([pair[0].x, pair[0].y], [pair[1].x, pair[1].y]);
            along.push(along[along.len() - 1] + run);
        }
        let length = *along.last()?;
        // How deep it is to be at each point, and then no deeper than its mouths let
        // it be and nowhere steeper than a road is.
        let mut deep: Vec<f64> = (points.iter())
            .map(|at| {
                // What is about as high as it is, by a mouth, is the way down to it.
                let floor = if mouths == [false; 2] {
                    f64::NEG_INFINITY
                } else {
                    at.z + 1.5
                };
                let over = self.lowest([at.x, at.y], floor);
                over.map_or(at.z, |over| at.z.min(over - COVER))
            })
            .collect();
        for index in 1..deep.len() {
            deep[index] =
                deep[index].min(deep[index - 1] + slope * (along[index] - along[index - 1]));
        }
        for index in (1..deep.len()).rev() {
            deep[index - 1] =
                deep[index - 1].min(deep[index] + slope * (along[index] - along[index - 1]));
        }
        let ends = [points.first()?.z, points.last()?.z];
        for ((point, at), deep) in points.iter_mut().zip(&along).zip(deep) {
            let reached = [(0, *at), (1, length - at)]
                .into_iter()
                .filter(|(end, _)| mouths[*end])
                .map(|(end, away)| ends[end] - slope * away)
                .fold(f64::NEG_INFINITY, f64::max);
            point.z = deep.max(reached);
        }
        Curve3::polyline(points).ok()
    }
}

/// A line without `cut` metres at each end, as high at the two as `heights` says and
/// straight from the one to the other.
fn sunk_to(line: &Curve3, cut: [f64; 2], heights: [f64; 2]) -> Option<Curve3> {
    let line = line.to_polyline(SamplingConfig::default()).ok()?;
    let flat: Vec<Plan> = line.points().iter().map(|at| [at.x, at.y]).collect();
    let mut stations = vec![0.0];
    for pair in flat.windows(2) {
        stations.push(stations[stations.len() - 1] + apart(pair[0], pair[1]));
    }
    let (from, to) = (cut[0], stations[stations.len() - 1] - cut[1]);
    let count = ((to - from) / 5.0).ceil().max(1.0) as usize;
    let points = (0..=count).map(|index| {
        let t = index as f64 / count as f64;
        let station = from + (to - from) * t;
        let at = between(&flat, &stations, station, station)[0];
        let z = heights[0] + (heights[1] - heights[0]) * t;
        Point3::new(at[0], at[1], z)
    });
    Curve3::polyline(points.collect::<Vec<_>>()).ok()
}

/// Joins the roads that are said to be in a tunnel to those that go into it, and gives
/// them the heights those have there.
fn sink(
    planned: &mut [Planned],
    junctions: &mut usize,
    above: &Above<'_>,
    metadata: &MapMetadata,
    notes: &mut Notes,
) {
    /// The furthest a road ends from the tunnel it goes into, along it and across.
    const AHEAD: f64 = 100.0;
    const ASIDE: f64 = 10.0;
    /// The room the lanes need to go over from the one into the other.
    const ROOM: f64 = 4.0;
    struct End {
        road: usize,
        end: usize,
        at: Point3,
        out: Plan,
    }
    let marked = planned.iter().filter(|plan| plan.tunnel).count();
    if marked == 0 {
        return;
    }
    let mut ends: Vec<End> = Vec::new();
    for (road, plan) in planned.iter().enumerate() {
        let line = &plan.spec.reference_line;
        let sides = [
            (line.start_tangent(), line.start_point(), -1.0),
            (line.end_tangent(), line.end_point(), 1.0),
        ];
        for (end, (tangent, at, sign)) in sides.into_iter().enumerate() {
            let Ok(tangent) = tangent else { continue };
            let run = tangent.x().hypot(tangent.y()).max(1e-9) * sign;
            let out = [tangent.x() / run, tangent.y() / run];
            if plan.junctions[end].is_none() {
                ends.push(End { road, end, at, out });
            }
        }
    }
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for (a, inside) in ends.iter().enumerate() {
        for (b, outside) in ends.iter().enumerate() {
            if !planned[inside.road].tunnel || planned[outside.road].tunnel {
                continue;
            }
            let between = [outside.at.x - inside.at.x, outside.at.y - inside.at.y];
            let facing = inside.out[0] * outside.out[0] + inside.out[1] * outside.out[1];
            let aside = (inside.out[0] * between[1] - inside.out[1] * between[0]).abs();
            let ahead = inside.out[0] * between[0] + inside.out[1] * between[1];
            // A road at the height of the street does not go into a tunnel under it: the
            // model has not got the way down.
            let goes_in = [10.0, 15.0, 20.0].iter().any(|away| {
                let at = [
                    outside.at.x + outside.out[0] * away,
                    outside.at.y + outside.out[1] * away,
                ];
                (above.ground(at)).is_none_or(|ground| ground > outside.at.z + UNDER)
            });
            if facing < -0.9 && aside < ASIDE && (-ROOM..AHEAD).contains(&ahead) && goes_in {
                pairs.push((ahead.abs() + aside, a, b));
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut taken = vec![false; ends.len()];
    // The height of each junction a road outside is at, and how much a tunnel is cut
    // back at each end.
    let mut known: HashMap<usize, f64> = HashMap::new();
    let mut back: HashMap<(usize, usize), f64> = HashMap::new();
    let mut joined = 0;
    for (_, a, b) in pairs {
        if taken[b] {
            continue;
        }
        taken[b] = true;
        let (inside, outside) = (&ends[a], &ends[b]);
        let here = &mut planned[inside.road].junctions[inside.end];
        let junction = *here.get_or_insert_with(|| {
            *junctions += 1;
            joined += 1;
            *junctions - 1
        });
        planned[outside.road].junctions[outside.end] = Some(junction);
        // Of two halves of a road the lower goes into it.
        let z = known.entry(junction).or_insert(outside.at.z);
        *z = z.min(outside.at.z);
        let ahead = inside.out[0] * (outside.at.x - inside.at.x)
            + inside.out[1] * (outside.at.y - inside.at.y);
        let cut = back.entry((inside.road, inside.end)).or_insert(f64::MIN);
        *cut = cut.max(ROOM - ahead);
    }

    let mouths: std::collections::HashSet<usize> = known.keys().copied().collect();

    // What is between the ends that are known goes from the one to the other, however
    // many ways it parts on the way. An end nothing goes into is under the ground.
    let mut parts: Vec<(usize, [usize; 2], f64)> = Vec::new();
    for (road, plan) in planned.iter().enumerate().filter(|(_, plan)| plan.tunnel) {
        let line = &plan.spec.reference_line;
        let length = line.horizontal_length().unwrap_or(1.0).max(1.0);
        let places = [line.start_point(), line.end_point()];
        let nodes = [0, 1].map(|end| {
            plan.junctions[end].unwrap_or_else(|| {
                *junctions += 1;
                let at = places[end];
                let ground = above.ground([at.x, at.y]);
                known.insert(*junctions - 1, ground.unwrap_or(0.0) - COVER);
                *junctions - 1
            })
        });
        parts.push((road, nodes, length));
    }
    let mut heights = known.clone();
    let start = known.values().sum::<f64>() / known.len().max(1) as f64;
    for _ in 0..200 {
        let mut sums: BTreeMap<usize, [f64; 2]> = BTreeMap::new();
        for &(_, [a, b], length) in &parts {
            for (to, from) in [(a, b), (b, a)] {
                let sum = sums.entry(to).or_default();
                sum[0] += heights.get(&from).copied().unwrap_or(start) / length;
                sum[1] += 1.0 / length;
            }
        }
        for (node, [sum, weight]) in sums {
            if !known.contains_key(&node) {
                heights.insert(node, sum / weight);
            }
        }
    }
    for (road, nodes, length) in parts {
        let [a, b] = nodes.map(|node| heights[&node]);
        // Should it not hold with the heights outside: as deep as it is to be all the
        // way, and joined to nothing there.
        let plan = &mut planned[road];
        let line = &plan.spec.reference_line;
        let [p, q] = [line.start_point(), line.end_point()]
            .map(|at| above.ground([at.x, at.y]).map(|ground| ground - COVER));
        let depth = [p.unwrap_or(a), q.unwrap_or(b)];
        plan.deep = sunk_to(line, [0.0; 2], depth)
            .and_then(|line| above.dipped(&line, [false; 2], SLOPE))
            .map(|line| RoadSpec {
                reference_line: line,
                ..plan.spec.clone()
            })
            .filter(|spec| holds(spec, metadata))
            .map(|spec| {
                (
                    spec,
                    [0, 1].map(|end| plan.junctions[end].filter(|at| !mouths.contains(at))),
                )
            });
        let Ok(line) = (plan.spec.reference_line).to_polyline(SamplingConfig::default()) else {
            continue;
        };
        let mut cut = [0, 1].map(|end| back.get(&(road, end)).copied().unwrap_or(0.0));
        if length < cut[0] + cut[1] + SHORTEST {
            continue;
        }
        // On in line to where the road outside ends, or back from it.
        let mut points = line.points().to_vec();
        for (end, cut) in cut.iter_mut().enumerate().filter(|(_, cut)| **cut < 0.0) {
            let n = points.len();
            let (last, before) = if end == 0 { (0, 1) } else { (n - 1, n - 2) };
            let (p, q) = (points[last], points[before]);
            let run = apart([p.x, p.y], [q.x, q.y]).max(1e-9);
            let on = -*cut / run;
            let further = Point3::new(p.x + (p.x - q.x) * on, p.y + (p.y - q.y) * on, p.z);
            points.insert(if end == 0 { 0 } else { n }, further);
            *cut = 0.0;
        }
        let Some(line) = Curve3::polyline(points)
            .ok()
            .and_then(|it| sunk_to(&it, cut, [a, b]))
        else {
            continue;
        };
        let line =
            (above.dipped(&line, nodes.map(|node| mouths.contains(&node)), SLOPE)).unwrap_or(line);
        let mut spec = plan.spec.clone();
        spec.reference_line = line;
        if holds(&spec, metadata) {
            plan.spec = spec;
        }
    }
    notes.note(format!(
        "{marked} roads are said to be in a tunnel but not how deep: they go down from the \
         roads outside, of which {joined} ends are found, to where there is room over them"
    ));
}

/// Digs the tunnels: where one road ends at the bottom of a cutting and another begins
/// at the bottom of one in line with it, there is a road between them that the model,
/// made from the air, does not have.
fn tunnels(
    planned: &mut Vec<Planned>,
    junctions: &mut usize,
    above: &Above<'_>,
    metadata: &MapMetadata,
    notes: &mut Notes,
) {
    const FURTHEST: f64 = 600.0;
    /// The narrowest road there is a tunnel for, metres.
    const NARROWEST: f64 = 5.0;
    let alike = |a: f64, b: f64| a.min(b) > 0.6 * a.max(b);
    /// How far short of the road's end the tunnel begins, for the two to be joined.
    const MOUTH: f64 = 4.0;
    struct End {
        road: usize,
        end: usize,
        at: Point3,
        out: Plan,
    }
    let mut ends: Vec<End> = Vec::new();
    for (road, plan) in planned.iter().enumerate() {
        let line = &plan.spec.reference_line;
        let sides = [
            (line.start_tangent(), line.start_point(), -1.0),
            (line.end_tangent(), line.end_point(), 1.0),
        ];
        for (end, (tangent, at, sign)) in sides.into_iter().enumerate() {
            let Ok(tangent) = tangent else { continue };
            let run = tangent.x().hypot(tangent.y()).max(1e-9) * sign;
            let out = [tangent.x() / run, tangent.y() / run];
            let covered = [15.0, 20.0, 25.0].iter().all(|away| {
                (above.ground([at.x + out[0] * away, at.y + out[1] * away]))
                    .is_some_and(|ground| ground > at.z + UNDER)
            });
            // A lane that ends at the foot of a hill is a dead end.
            let wide = plan.width >= NARROWEST;
            if plan.junctions[end].is_none() && covered && wide && !plan.tunnel {
                ends.push(End { road, end, at, out });
            }
        }
    }
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for (a, one) in ends.iter().enumerate() {
        for (b, other) in ends.iter().enumerate() {
            // From the end of the one to the start of the other, if need be with the
            // other turned about, which a one-way road cannot be.
            let two_way = |road: usize| planned[road].lanes.iter().all(|way| !way.is_empty());
            let runs = one.end == 1 && other.end == 0;
            let turned = a < b && one.end == other.end && two_way(one.road) && two_way(other.road);
            if one.road == other.road || !(runs || turned) {
                continue;
            }
            let between = [other.at.x - one.at.x, other.at.y - one.at.y];
            let away = between[0].hypot(between[1]);
            let facing = one.out[0] * other.out[0] + one.out[1] * other.out[1];
            let aside = (one.out[0] * between[1] - one.out[1] * between[0]).abs();
            let ahead = one.out[0] * between[0] + one.out[1] * between[1];
            if (3.0 * MOUTH..FURTHEST).contains(&away)
                && facing < -0.94
                && ahead > 0.0
                && aside < 4.0 + 0.15 * away
                && alike(planned[one.road].width, planned[other.road].width)
                && (one.at.z - other.at.z).abs() < 0.08 * away
            {
                pairs.push((away + 10.0 * aside, a, b));
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut taken = vec![false; ends.len()];
    let mut dug = 0;
    for (_, a, b) in pairs {
        if taken[a] || taken[b] {
            continue;
        }
        // Drawn the way the first road is, whose lanes it goes on with.
        let (from, to) = if ends[a].end == 1 { (a, b) } else { (b, a) };
        let (from, to) = (&ends[from], &ends[to]);
        let like = &planned[ends[a].road];
        let (Some(line), Some((lanes, driving))) = (under(from, to, MOUTH), bare(like)) else {
            continue;
        };
        // Should there be too little over it, down as steeply as there is a road at all.
        let steeper = above.dipped(&line, [true; 2], 1.5 * SLOPE);
        let line = above.dipped(&line, [true; 2], SLOPE).unwrap_or(line);
        let mut spec = RoadSpec::new(line, lanes);
        spec.road_type = like.spec.road_type;
        spec.name = (like.spec.name.as_ref()).map(|name| format!("{name}{TUNNEL}"));
        if !holds(&spec, metadata) {
            continue;
        }
        let deep = steeper
            .map(|line| RoadSpec {
                reference_line: line,
                ..spec.clone()
            })
            .filter(|spec| holds(spec, metadata));
        let (source, width) = (like.source, like.width);
        let mouths = [*junctions, *junctions + 1];
        *junctions += 2;
        for (end, junction) in [from, to].into_iter().zip(mouths) {
            planned[end.road].junctions[end.end] = Some(junction);
        }
        planned.push(Planned {
            spec,
            junctions: mouths.map(Some),
            lanes: driving,
            source,
            width,
            tunnel: true,
            bores: Vec::new(),
            deep: deep.map(|spec| (spec, mouths.map(Some))),
        });
        (taken[a], taken[b]) = (true, true);
        dug += 1;
    }
    if dug > 0 {
        notes.note(format!(
            "{dug} tunnels are not in the model but for the cuttings at their two ends, and \
             are drawn from the one to the other; where they run and how deep is a guess"
        ));
    }

    /// The line from one end to the other, leaving and arriving as the roads do.
    fn under(from: &End, to: &End, mouth: f64) -> Option<Curve3> {
        let start = [
            from.at.x + from.out[0] * mouth,
            from.at.y + from.out[1] * mouth,
        ];
        let end = [to.at.x + to.out[0] * mouth, to.at.y + to.out[1] * mouth];
        let length = apart(start, end);
        let count = (length / 8.0).ceil().max(2.0) as usize;
        let points = (0..=count).map(|index| {
            let t = index as f64 / count as f64;
            let (t2, t3) = (t * t, t * t * t);
            let (h0, h1) = (2.0 * t3 - 3.0 * t2 + 1.0, t3 - 2.0 * t2 + t);
            let (h2, h3) = (3.0 * t2 - 2.0 * t3, t3 - t2);
            let plan = |axis: usize| {
                h0 * start[axis] + h1 * length * from.out[axis] + h2 * end[axis]
                    - h3 * length * to.out[axis]
            };
            Point3::new(plan(0), plan(1), from.at.z + (to.at.z - from.at.z) * t)
        });
        Curve3::polyline(points.collect::<Vec<_>>()).ok()
    }

    /// A road's lanes without its footways, and the places of its driving ones.
    fn bare(like: &Planned) -> Option<(Vec<LaneSpec>, [Vec<usize>; 2])> {
        let all = &like.spec.cross_sections.first()?.lanes;
        let kept: Vec<usize> = (0..all.len())
            .filter(|&lane| all[lane].lane_type != LaneType::Sidewalk)
            .collect();
        let place = |lane: &usize| kept.iter().position(|held| held == lane);
        let driving = [0, 1].map(|way| {
            like.lanes[way]
                .iter()
                .filter_map(place)
                .collect::<Vec<usize>>()
        });
        Some((
            kept.iter().map(|&lane| all[lane].clone()).collect(),
            driving,
        ))
    }
}

/// Joins the roads that break off and go on in line: a road under a bridge, which the
/// survey, being made from the air, did not see.
fn resumed(
    planned: &mut [Planned],
    junctions: &mut usize,
    circle: Option<Circle>,
    notes: &mut Notes,
) {
    const FURTHEST: f64 = 60.0;
    struct End {
        road: usize,
        end: usize,
        at: Point3,
        out: Plan,
        free: bool,
    }
    let mut ends: Vec<End> = Vec::new();
    for (road, plan) in planned.iter().enumerate() {
        let line = &plan.spec.reference_line;
        let open = [0, 1].map(|end| plan.junctions[end].is_none());
        let tangents = [line.start_tangent(), line.end_tangent()];
        for (end, tangent) in tangents.into_iter().enumerate() {
            let Ok(tangent) = tangent else { continue };
            let at = if end == 0 {
                line.start_point()
            } else {
                line.end_point()
            };
            let inside = circle.is_none_or(|circle| {
                apart(circle.middle, [at.x, at.y]) < circle.radius - FURTHEST / 4.0
            });
            if !(open[end] && inside) {
                continue;
            }
            let sign = if end == 0 { -1.0 } else { 1.0 };
            let run = tangent.x().hypot(tangent.y()).max(1e-9);
            ends.push(End {
                road,
                end,
                at,
                out: [tangent.x() * sign / run, tangent.y() * sign / run],
                free: true,
            });
        }
    }
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for a in 0..ends.len() {
        for b in a + 1..ends.len() {
            let (one, other) = (&ends[a], &ends[b]);
            let between = [other.at.x - one.at.x, other.at.y - one.at.y];
            let away = between[0].hypot(between[1]);
            let facing = one.out[0] * other.out[0] + one.out[1] * other.out[1];
            // How far each is off the line of the other, and whether it is ahead of it.
            let aside = (one.out[0] * between[1] - one.out[1] * between[0]).abs();
            let ahead = one.out[0] * between[0] + one.out[1] * between[1];
            if one.road != other.road
                && (1.0..FURTHEST).contains(&away)
                && facing < -0.97
                && ahead > 0.0
                && aside < 2.0 + 0.08 * away
                && (one.at.z - other.at.z).abs() < 0.06 * away + 0.5
            {
                pairs.push((away, a, b));
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut count = 0;
    for (_, a, b) in pairs {
        if ends[a].free && ends[b].free {
            for it in [a, b] {
                ends[it].free = false;
                planned[ends[it].road].junctions[ends[it].end] = Some(*junctions);
            }
            *junctions += 1;
            count += 1;
        }
    }
    if count > 0 {
        notes.note(format!(
            "{count} roads break off and go on in line beyond a gap, as one under a bridge \
             does, and are joined across it"
        ));
    }
}

/// Whether a footway is at the height of the road there, and not over or under it.
fn beside_it(facet: &Facet, heights: &Heights<'_>) -> bool {
    let Some(own) = &facet.heights else {
        return true;
    };
    facet.rings[0]
        .iter()
        .zip(own)
        .any(|(&at, z)| heights.at(at).is_some_and(|road| (road - z).abs() < 1.5))
}

/// Puts the surfaces each road is read from in the map's metres: those of the highest
/// level of detail it has, for the ones below say the same less exactly.
fn place<'a>(
    roads: &'a [Road],
    frame: &Frame,
    circle: Option<Circle>,
) -> Result<Vec<Laid<'a>>, ImportError> {
    let mut out = Vec::new();
    for road in roads {
        let lod = road
            .surfaces
            .iter()
            .filter(|it| matches!(it.purpose, Use::Whole | Use::Carriageway))
            .map(|it| it.lod)
            .max();
        let Some(lod) = lod else { continue };
        let mut surfaces = Vec::new();
        let mut near = false;
        for surface in road.surfaces.iter().filter(|it| it.lod == lod) {
            let polygon = &surface.polygon;
            let mut rings = Vec::with_capacity(1 + polygon.interiors.len());
            // LOD1 and LOD2 are drawn at height zero, which is no height.
            let outline = &polygon.exterior;
            let heights = (outline.iter().any(|at| at[2] != 0.0))
                .then(|| outline.iter().map(|at| at[2]).collect());
            for ring in std::iter::once(&polygon.exterior).chain(&polygon.interiors) {
                let mut plan = Ring::with_capacity(ring.len());
                for &position in ring {
                    let point = frame.place(position)?;
                    plan.push([point.x, point.y]);
                }
                rings.push(plan);
            }
            near |= circle.is_none_or(|circle| {
                let [west, south, east, north] = bounds_of(&rings[0]);
                let [x, y] = circle.middle;
                let reach = circle.radius + MARGIN;
                west <= x + reach && x - reach <= east && south <= y + reach && y - reach <= north
            });
            surfaces.push(Facet {
                purpose: surface.purpose,
                rings,
                heights,
            });
        }
        if near {
            out.push(Laid {
                road,
                lod,
                surfaces,
            });
        }
    }
    Ok(out)
}

fn bounds_of(ring: &Ring) -> [f64; 4] {
    ring.iter().fold(
        [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ],
        |b, at| {
            [
                b[0].min(at[0]),
                b[1].min(at[1]),
                b[2].max(at[0]),
                b[3].max(at[1]),
            ]
        },
    )
}

/// What the grid has to cover: the roads there are, inside the area if there is one.
fn extent(laid: &[Laid<'_>], circle: Option<Circle>) -> Option<[f64; 4]> {
    let mut all = laid
        .iter()
        .flat_map(|road| &road.surfaces)
        .map(|facet| bounds_of(&facet.rings[0]))
        .reduce(|a, b| {
            [
                a[0].min(b[0]),
                a[1].min(b[1]),
                a[2].max(b[2]),
                a[3].max(b[3]),
            ]
        })?;
    if let Some(Circle { middle, radius }) = circle {
        let reach = radius + MARGIN;
        all = [
            all[0].max(middle[0] - reach),
            all[1].max(middle[1] - reach),
            all[2].min(middle[0] + reach),
            all[3].min(middle[1] + reach),
        ];
    }
    (all[0] < all[2] && all[1] < all[3]).then_some(all)
}

/// The part of a stretch inside the area: its longest run there. An end that is cut is
/// at no junction.
fn cut_to(mut stretch: Stretch, circle: Option<Circle>) -> Option<Stretch> {
    let Some(circle) = circle else {
        return Some(stretch);
    };
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut start = None;
    for (index, at) in stretch.line.iter().enumerate() {
        match (circle.holds(*at), start) {
            (true, None) => start = Some(index),
            (false, Some(from)) => {
                runs.push((from, index - 1));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(from) = start {
        runs.push((from, stretch.line.len() - 1));
    }
    let &(from, to) = runs.iter().max_by_key(|(from, to)| to - from)?;
    if from > 0 {
        stretch.junctions[0] = None;
    }
    if to + 1 < stretch.line.len() {
        stretch.junctions[1] = None;
    }
    stretch.line = stretch.line[from..=to].to_vec();
    let length: f64 = stretch.line.windows(2).map(|p| apart(p[0], p[1])).sum();
    (length >= SHORTEST).then_some(stretch)
}

/// The road most of a stretch lies on.
fn owner(grid: &Grid, stretch: &Stretch) -> Option<usize> {
    let mut held: BTreeMap<usize, usize> = BTreeMap::new();
    for &at in &stretch.line {
        if let Some(over) = grid.over(at) {
            *held.entry(over).or_default() += 1;
        }
    }
    held.into_iter()
        .max_by_key(|&(over, count)| (count, std::cmp::Reverse(over)))
        .map(|(over, _)| over)
}

/// The way a line runs at one of its points, a unit vector.
fn heading(line: &[Plan], at: usize) -> Plan {
    let (from, to) = (
        line[at.saturating_sub(6)],
        line[(at + 6).min(line.len() - 1)],
    );
    let length = apart(from, to).max(1e-9);
    [(to[0] - from[0]) / length, (to[1] - from[1]) / length]
}

/// Which way traffic runs along a stretch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ways {
    Both,
    /// One way: along the line, or against it.
    Along,
    Against,
}

/// The middle of every stretch, to be looked up by where it is.
struct Beside(HashMap<usize, (usize, Plan)>);

impl Beside {
    fn new(grid: &Grid, stretches: &[Stretch]) -> Beside {
        let mut out = HashMap::new();
        for (index, stretch) in stretches.iter().enumerate() {
            for (at, &place) in stretch.line.iter().enumerate() {
                if let Some(cell) = grid.index_at(place) {
                    out.insert(cell, (index, heading(&stretch.line, at)));
                }
            }
        }
        Beside(out)
    }

    /// One half of a dual carriageway has the other beside it across a strip that is
    /// not road, on its right where traffic keeps left. With a frontage road outside
    /// each half there are more beside it, so what decides is the side with the more.
    fn ways(&self, grid: &Grid, islands: &Grid, own: usize, stretch: &Stretch) -> Ways {
        let step = (stretch.line.len() / 24).max(1);
        let mut looked = 0;
        let mut sides = [0usize; 2];
        for at in (step / 2..stretch.line.len()).step_by(step) {
            looked += 1;
            let along = heading(&stretch.line, at);
            for (side, sign) in [1.0, -1.0].into_iter().enumerate() {
                let across = [-along[1] * sign, along[0] * sign];
                sides[side] += self.across(grid, islands, own, stretch.line[at], along, across);
            }
        }
        let [left, right] = sides;
        if 2 * left.abs_diff(right) < looked {
            Ways::Both
        } else if right > left {
            Ways::Along
        } else {
            Ways::Against
        }
    }

    /// How many roads run beside this one that way, each across a strip no wider than
    /// a median.
    fn across(
        &self,
        grid: &Grid,
        islands: &Grid,
        own: usize,
        from: Plan,
        along: Plan,
        across: Plan,
    ) -> usize {
        let step = grid.cell / 2.0;
        let (mut gap, mut off) = (0.0, 0.0);
        let mut found: Vec<usize> = Vec::new();
        let mut divided = false;
        for count in 1..(80.0 / step) as usize {
            let gone = count as f64 * step;
            let at = [from[0] + across[0] * gone, from[1] + across[1] * gone];
            let Some(cell) = grid.index_at(at) else { break };
            if grid.cells[cell] == 0 {
                // What the model calls an island divides a road however wide it is
                // planted, within reason.
                off += if islands.cells[cell] == 0 {
                    step
                } else {
                    step / 4.0
                };
                gap += step;
                divided |= gap > grid.cell;
                if off > MEDIAN {
                    break;
                }
                continue;
            }
            gap = 0.0;
            off = 0.0;
            if !divided {
                continue;
            }
            let near = [
                cell,
                cell + 1,
                cell - 1,
                cell + grid.columns,
                cell - grid.columns,
            ];
            for (other, theirs) in near.iter().filter_map(|near| self.0.get(near)) {
                let parallel = (along[0] * theirs[0] + along[1] * theirs[1]).abs() > 0.94;
                if *other != own && parallel && !found.contains(other) {
                    found.push(*other);
                    divided = false;
                }
            }
        }
        found.len()
    }
}

/// How often something had to be decided.
#[derive(Default)]
struct Counts {
    roads: usize,
    by_width: usize,
    one_way: usize,
    single: usize,
    footways: usize,
    level: usize,
    shapeless: usize,
    rings: usize,
    squares: usize,
    bridges: usize,
}

impl Counts {
    fn say(&self, notes: &mut Notes, detailed: bool) {
        if self.by_width > 0 {
            notes.note(format!(
                "the lanes of {} of {} roads are not stated, and are as many as fit the \
                 width of the road",
                self.by_width, self.roads
            ));
        }
        if self.one_way > 0 {
            notes.note(format!(
                "{} roads are read as one way, being one half of a road divided by a median; \
                 the rest as two-way, since the model does not say",
                self.one_way
            ));
        } else if self.roads > 0 {
            notes.note("the model does not say which roads are one-way; all are read as two-way");
        }
        if self.bridges > 0 {
            notes.note(format!(
                "in {} places a road is drawn over a valley it could not go down into, and \
                 goes straight over it as on a bridge; the model does not say so",
                self.bridges
            ));
        }
        if self.single > 0 {
            notes.note(format!(
                "{} roads are less than {TWO_WAY} m wide and are given one lane, in a \
                 direction the model does not state",
                self.single
            ));
        }
        if self.footways > 0 {
            notes.note(format!(
                "{} roads have only their whole width stated, {WITH_FOOTWAYS} m or more, and \
                 are given a footway on each side out of it",
                self.footways
            ));
        }
        if self.level > 0 {
            notes.note(format!(
                "{} roads have no height, neither their own nor the land's, and are at zero",
                self.level
            ));
        }
        if self.squares > 0 {
            notes.note(format!(
                "{} stretches of road are over {WIDEST_ROAD} m wide with nothing down the \
                 middle, a square or a bus station, and are given one lane each way across",
                self.squares
            ));
        }
        if self.rings > 0 {
            notes.note(format!(
                "{} roads close on themselves without meeting another and are left out",
                self.rings
            ));
        }
        if self.shapeless > 0 {
            notes.note(format!(
                "{} stretches of road have no shape a lane can be laid along and are left out",
                self.shapeless
            ));
        }
        if self.roads > 0 {
            notes.note(if detailed {
                "lane lines, turning lanes and traffic lights are not read: a road has the \
                 same lanes from end to end"
            } else {
                "the roads are LOD1, which is their outline alone: lane lines, medians and \
                 turning lanes are not in the model"
            });
        }
    }
}

/// The width of footway along one side of a stretch, if it has one most of the way.
fn footway(footways: &Grid, line: &[Plan], half: f64, sign: f64) -> Option<f64> {
    let mut widths = Vec::new();
    let step = (line.len() / 40).max(1);
    let mut looked = 0;
    for at in (0..line.len()).step_by(step) {
        looked += 1;
        let along = heading(line, at);
        let across = [-along[1] * sign, along[0] * sign];
        let mut width = 0.0;
        for count in 0..40 {
            let gone = half + count as f64 * 0.25;
            let place = [
                line[at][0] + across[0] * gone,
                line[at][1] + across[1] * gone,
            ];
            if footways.over(place).is_some() {
                width += 0.25;
            } else if width > 0.0 || count > 12 {
                break;
            }
        }
        if width > 0.0 {
            widths.push(width);
        }
    }
    if widths.len() * 10 < looked * 6 {
        return None;
    }
    widths.sort_by(f64::total_cmp);
    let width = widths[widths.len() / 2];
    (width >= 0.75).then_some(width.min(6.0))
}

/// Decides what a stretch carries and lays its reference line, or `None` where no
/// line the builder can follow is found.
fn plan(
    stretch: &Stretch,
    ways: Ways,
    laid: &Laid<'_>,
    footways: &Grid,
    heights: &Heights<'_>,
    metadata: &MapMetadata,
    counts: &mut Counts,
) -> Option<Planned> {
    let mut line = stretch.line.clone();
    let mut junctions = stretch.junctions;
    // A one-way road is drawn the way it runs, so that its lanes are forward ones.
    if ways == Ways::Against {
        line.reverse();
        junctions.reverse();
    }
    let mut width = stretch.width;
    let square = width > WIDEST_ROAD;
    if square {
        width = 2.0 * WIDEST_LANE;
        counts.squares += 1;
    }
    let mut beside = [None, None];
    let mut assumed = false;
    if square {
        // Whatever is at its edges is too far off to be a footway of a lane.
    } else if laid.lod >= 2 {
        beside = [1.0, -1.0].map(|sign| footway(footways, &line, width / 2.0, sign));
    } else if width >= WITH_FOOTWAYS {
        let each = (width * 0.12).clamp(2.0, 4.0);
        beside = [Some(each); 2];
        width -= 2.0 * each;
        assumed = true;
    }
    let one_way = ways != Ways::Both;
    let fits = |room: f64| ((room / NARROWEST_LANE) as usize).max(1);
    let stated = laid.road.lanes.map(|count| count as usize);
    let single = !one_way && width < TWO_WAY;
    // `numberOfLanes` is for both halves of a divided road together.
    let each_way = match stated {
        _ if single => 1,
        Some(count) => (count / 2).clamp(1, fits(if one_way { width } else { width / 2.0 })),
        None => fits(if one_way { width } else { width / 2.0 }),
    };
    let room = if one_way || single {
        width
    } else {
        width / 2.0
    };
    let lane = (room / each_way as f64).min(WIDEST_LANE);
    let spare = room - lane * each_way as f64;

    // Outwards from the reference line on each side, which for traffic either way is
    // from its right to its left.
    let mut lanes: Vec<LaneSpec> = Vec::new();
    let mut driving = [Vec::new(), Vec::new()];
    let sides = [
        (LateralSide::Left, Direction::Forward, beside[0]),
        (LateralSide::Right, Direction::Backward, beside[1]),
    ];
    let paint = |kind| BoundaryMarking::new(kind, MarkingColor::White);
    let mut left_width = 0.0;
    for (way, (side, direction, walk)) in sides.into_iter().enumerate() {
        let carries = way == 0 || !(one_way || single);
        let mut add = |width: f64, kind: LaneType, inner, outer| {
            let (left, right) = match side {
                LateralSide::Left => (outer, inner),
                LateralSide::Right => (inner, outer),
            };
            let spec = LaneSpec::new(PositiveWidth::new(width).ok()?, direction)
                .with_side(side)
                .with_type(kind)
                .with_markings(paint(left), paint(right));
            lanes.push(spec);
            if way == 0 {
                left_width += width;
            }
            Some(lanes.len() - 1)
        };
        if carries {
            for index in 0..each_way {
                let inner = if index > 0 {
                    RoadMarking::Broken
                } else {
                    RoadMarking::Solid
                };
                let outer = if index + 1 < each_way {
                    RoadMarking::Broken
                } else {
                    RoadMarking::Solid
                };
                driving[way].push(add(lane, LaneType::Driving, inner, outer)?);
            }
            if spare > 0.3 {
                add(
                    spare,
                    LaneType::Shoulder,
                    RoadMarking::Solid,
                    RoadMarking::None,
                )?;
            }
        }
        if let Some(walk) = walk {
            add(
                walk,
                LaneType::Sidewalk,
                RoadMarking::Curbstone,
                RoadMarking::None,
            )?;
        }
    }
    // From the middle of the carriageway to where the two sides meet, leftwards.
    let left_carriageway = left_width - beside[0].unwrap_or(0.0);
    let shift = width / 2.0 - left_carriageway;

    let level = line.iter().all(|&at| heights.at(at).is_none());
    let road_type = match laid.road.function.as_deref() {
        Some("1") => RoadType::Motorway,
        _ => RoadType::Town,
    };
    let laid_out = |through: Option<[bool; 2]>| {
        [4.0, 8.0, 16.0, 30.0].into_iter().find_map(|spread| {
            let (points, Through { bored, bridges }) =
                reference(&line, spread, shift, heights, through)?;
            if through.is_some() && bored.is_empty() && bridges == 0 {
                return None;
            }
            let mut spec = RoadSpec::new(Curve3::polyline(points).ok()?, lanes.clone());
            spec.road_type = road_type;
            let length = spec.reference_line.horizontal_length().ok()?;
            let bores: Vec<[f64; 2]> = (bored.into_iter())
                .map(|ends| ends.map(|part| part * length))
                .collect();
            let mut trial = MapBuilder::new(metadata.clone());
            let id = trial.add_road(spec.clone()).ok()?;
            for [from, to] in &bores {
                (trial.add_tunnel(vec![RoadSpan::new(id.clone(), *from, *to)], bored_through()))
                    .ok()?;
            }
            trial.finish().ok()?.validate().ok()?;
            Some((spec, bores, bridges))
        })
    };
    let (over, ..) = laid_out(None)?;
    // Under the hills it is drawn over, or over them after all if that does not hold.
    // LOD3 has the height of the road itself.
    let through = (laid.lod < 3).then(|| laid_out(Some(junctions.map(|it| it.is_some()))));
    let (spec, bores, deep) = match through.flatten() {
        Some((spec, bores, bridges)) => {
            counts.bridges += bridges;
            (spec, bores, Some((over, junctions)))
        }
        None => (over, Vec::new(), None),
    };
    counts.roads += 1;
    counts.by_width += usize::from(stated.is_none());
    counts.one_way += usize::from(one_way);
    counts.single += usize::from(single);
    counts.footways += usize::from(assumed);
    counts.level += usize::from(level);
    Some(Planned {
        spec,
        junctions,
        lanes: driving,
        source: 0,
        width,
        tunnel: false,
        bores,
        deep,
    })
}

/// Where a road does not lie on the ground it is drawn on.
#[derive(Default)]
struct Through {
    /// Where it is in a tunnel, as parts of its length.
    bored: Vec<[f64; 2]>,
    /// How many valleys it goes over.
    bridges: usize,
}

/// A reference line along the middle of a stretch, `shift` metres to its left, with
/// the steps of the grid smoothed out of it over `spread` metres.
fn reference(
    line: &[Plan],
    spread: f64,
    shift: f64,
    heights: &Heights<'_>,
    through: Option<[bool; 2]>,
) -> Option<(Vec<Point3>, Through)> {
    let mut stations = vec![0.0];
    for pair in line.windows(2) {
        stations.push(stations[stations.len() - 1] + apart(pair[0], pair[1]));
    }
    let length = stations[stations.len() - 1];
    let count = (length.ceil() as usize).max(2);
    let place = |station: f64| between(line, &stations, station, station)[0];
    let even: Vec<Plan> = (0..=count)
        .map(|index| place(length * index as f64 / count as f64))
        .collect();
    let step = length / count as f64;
    let smooth = smoothed(&even, spread / step);

    // Knots far enough apart for a bend between them to be rounded.
    let every = (spread.max(5.0) / step).round().max(1.0) as usize;
    let pieces = (count / every).max(1);
    let mut plan = Vec::with_capacity(pieces + 1);
    for piece in 0..=pieces {
        let at = piece * count / pieces;
        let (from, to) = (smooth[at.saturating_sub(2)], smooth[(at + 2).min(count)]);
        let run = apart(from, to);
        if run < 1e-6 {
            return None;
        }
        let along = [(to[0] - from[0]) / run, (to[1] - from[1]) / run];
        plan.push([
            smooth[at][0] - along[1] * shift,
            smooth[at][1] + along[0] * shift,
        ]);
    }

    // The heights, smoothed the same way: a road does not climb over what a survey
    // point beside it stands on.
    let mut raw: Vec<Option<f64>> = even.iter().map(|&at| heights.at(at)).collect();
    let mut found = Vec::new();
    let ground = bridged(&raw);
    if let Some(joined) = through {
        found = gaps(&ground, step, joined);
        for hill in &found {
            let ends = [hill.points.start, hill.points.end - 1];
            let known = [0, 1].map(|end| hill.known[end].then(|| ground[ends[end]]));
            raw[hill.points.clone()].fill(None);
            for (end, at) in ends.into_iter().enumerate() {
                raw[at] = known[end].or(known[1 - end]);
            }
        }
    }
    let known = bridged(&raw);
    let as_plan: Vec<Plan> = known.iter().map(|&z| [z, 0.0]).collect();
    let level = smoothed(&as_plan, 10.0 / step);
    // In the open up to where there is room over it for a tunnel.
    let mut bored = Vec::new();
    let mut bridges = 0;
    for hill in found {
        // And on a bridge where it is as far over it.
        let mut over = false;
        for at in hill.points.clone() {
            let high = level[at][0] - ground[at] > CLEAR_OF;
            bridges += usize::from(high && !over);
            over = high;
        }
        let covered = |at: &usize| ground[*at] >= level[*at][0] + ROOF;
        let mut from = hill.points.start;
        while let Some(start) = (from..hill.points.end).find(covered) {
            let end = (start..hill.points.end)
                .find(|at| !covered(at))
                .unwrap_or(hill.points.end);
            if (end - 1 - start) as f64 * step >= SHORTEST {
                bored.push([start, end - 1].map(|at| at as f64 / count as f64));
            }
            from = end;
        }
    }
    let points = (plan.iter())
        .enumerate()
        .map(|(piece, at)| Point3::new(at[0], at[1], level[piece * count / pieces][0]))
        .collect();
    Some((points, Through { bored, bridges }))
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

/// A line's points averaged over their neighbours with a Gaussian of `spread` points.
///
/// Past each end the line is carried on through the end point turned about, which is
/// what keeps the end where it is; the end itself is first put on the line its last
/// few metres run along, for one cell's step there would turn the whole mouth.
fn smoothed(points: &[Plan], spread: f64) -> Vec<Plan> {
    let count = points.len();
    let reach = ((3.0 * spread) as usize).clamp(1, count - 1);
    let mut held = points.to_vec();
    let fit = ((1.5 * spread) as usize).clamp(1, count - 1);
    for (end, way) in [(0isize, 1isize), (count as isize - 1, -1)] {
        // Least squares over the last few points, evaluated at the end.
        let n = (fit + 1) as f64;
        let mean = fit as f64 / 2.0;
        let spreads: f64 = (0..=fit).map(|i| (i as f64 - mean).powi(2)).sum();
        let mut value = [0.0; 2];
        for (axis, value) in value.iter_mut().enumerate() {
            let at = |i: usize| points[(end + way * i as isize) as usize][axis];
            let middle = (0..=fit).map(at).sum::<f64>() / n;
            let slope = (0..=fit).map(|i| (i as f64 - mean) * at(i)).sum::<f64>() / spreads;
            *value = middle - slope * mean;
        }
        held[end as usize] = value;
    }
    let get = |index: isize| -> Plan {
        let last = count as isize - 1;
        let turned = |end: Plan, at: Plan| [2.0 * end[0] - at[0], 2.0 * end[1] - at[1]];
        if index < 0 {
            turned(held[0], held[(-index).min(last) as usize])
        } else if index > last {
            turned(held[count - 1], held[(2 * last - index).max(0) as usize])
        } else {
            held[index as usize]
        }
    };
    let weights: Vec<f64> = (0..=reach)
        .map(|away| (-0.5 * (away as f64 / spread.max(1e-6)).powi(2)).exp())
        .collect();
    (0..count as isize)
        .map(|index| {
            let mut sum = [0.0; 2];
            let mut total = 0.0;
            for away in -(reach as isize)..=reach as isize {
                let weight = weights[away.unsigned_abs()];
                let at = get(index + away);
                sum = [sum[0] + at[0] * weight, sum[1] + at[1] * weight];
                total += weight;
            }
            [sum[0] / total, sum[1] / total]
        })
        .collect()
}

/// One road's mouth at a junction.
struct Mouth {
    road: RoadId,
    planned: usize,
    /// Which end of the road it is.
    end: &'static str,
    /// The way out of the junction, a unit vector.
    out: Plan,
    /// The lanes into the junction and those out of it, rightmost first.
    entering: Vec<usize>,
    leaving: Vec<usize>,
}

/// Joins the roads through their junctions.
fn join(
    builder: &mut MapBuilder,
    planned: &[Planned],
    metadata: &MapMetadata,
    notes: &mut Notes,
) -> Result<(), ImportError> {
    let mut mouths: BTreeMap<usize, Vec<Mouth>> = BTreeMap::new();
    for (index, plan) in planned.iter().enumerate() {
        let line = &plan.spec.reference_line;
        for (end, junction) in plan.junctions.iter().enumerate() {
            let Some(junction) = junction else { continue };
            let tangent = if end == 0 {
                line.start_tangent()
            } else {
                line.end_tangent()
            };
            let Ok(tangent) = tangent else { continue };
            let run = tangent.x().hypot(tangent.y()).max(1e-9);
            let sign = if end == 0 { 1.0 } else { -1.0 } / run;
            let name = plan.spec.name.as_deref().unwrap_or_default();
            let [forward, backward] = plan.lanes.clone();
            let (entering, leaving) = if end == 0 {
                (backward, forward)
            } else {
                (forward, backward)
            };
            mouths.entry(*junction).or_default().push(Mouth {
                road: RoadId::new(name),
                planned: index,
                end: ["start", "end"][end],
                out: [tangent.x() * sign, tangent.y() * sign],
                entering,
                leaving,
            });
        }
    }
    let failed = |error: roadgen_core::error::BuildError| ImportError::Invalid(error.to_string());
    let mut dropped = 0;
    for mouths in mouths.values() {
        if mouths.len() < 2 {
            continue;
        }
        let movements = movements(mouths);
        // Named after the first road at it and the end of that it is at, for a junction
        // is no feature of its own in the model.
        let first = &mouths[0];
        let road = first.road.as_str().trim_start_matches("road/");
        let name = format!("{road}/{}", first.end);
        let generates = |movements: &[(LaneRef, LaneRef)]| {
            let mut trial = MapBuilder::new(metadata.clone());
            let mut added: Vec<usize> = Vec::new();
            for mouth in mouths {
                if !added.contains(&mouth.planned) {
                    added.push(mouth.planned);
                    trial.add_road(planned[mouth.planned].spec.clone()).ok()?;
                }
            }
            let junction = trial.add_junction(Some(&name));
            for (from, to) in movements {
                trial.connect_lanes(from, to, Some(&junction)).ok()?;
            }
            trial.finish().ok()?.validate().ok()
        };
        // Nearly every junction generates as it is. Where one does not, the movements
        // are put in one at a time and those that spoil it are left out.
        let kept = if generates(&movements).is_some() {
            movements
        } else {
            let mut kept = Vec::new();
            for movement in movements {
                kept.push(movement);
                if generates(&kept).is_none() {
                    kept.pop();
                    dropped += 1;
                }
            }
            kept
        };
        if kept.is_empty() {
            continue;
        }
        let junction: JunctionId = builder.add_junction(Some(&name));
        for (from, to) in &kept {
            builder
                .connect_lanes(from, to, Some(&junction))
                .map_err(failed)?;
        }
    }
    if dropped > 0 {
        notes.note(format!(
            "{dropped} movements through junctions have no path a lane can follow and are left out"
        ));
    }
    if !mouths.is_empty() {
        notes.note(
            "which way each lane may turn is not in the model: the left lane turns left, the \
             right lane right and every lane goes straight on",
        );
    }
    Ok(())
}

/// Every movement of a junction, lane to lane.
fn movements(mouths: &[Mouth]) -> Vec<(LaneRef, LaneRef)> {
    let mut out = Vec::new();
    for (at, from) in mouths.iter().enumerate() {
        if from.entering.is_empty() {
            continue;
        }
        let turns: Vec<(usize, f64)> = mouths
            .iter()
            .enumerate()
            .filter(|(other, to)| *other != at && !to.leaving.is_empty())
            .map(|(other, to)| {
                let into = [-from.out[0], -from.out[1]];
                let cross = into[0] * to.out[1] - into[1] * to.out[0];
                let dot = into[0] * to.out[0] + into[1] * to.out[1];
                (other, cross.atan2(dot).to_degrees())
            })
            .collect();
        // Turning back is for where there is nothing else to do.
        let onward = turns.iter().any(|(_, angle)| angle.abs() <= 150.0);
        let turns: Vec<(usize, f64)> = turns
            .into_iter()
            .filter(|(_, angle)| !onward || angle.abs() <= 150.0)
            .collect();
        let mut led = vec![false; from.entering.len()];
        // The sharpest turn to each side is the one its spare lanes go with.
        let sharpest = |sign: f64| {
            (turns.iter().copied())
                .filter(|(_, angle)| angle * sign > 40.0)
                .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        };
        let (left, right) = (sharpest(1.0), sharpest(-1.0));
        for &(other, angle) in &turns {
            let to = &mouths[other];
            let (entering, leaving) = (&from.entering, &to.leaving);
            let pairs: Vec<(usize, usize)> = if angle > 40.0 {
                vec![(entering.len() - 1, leaving.len() - 1)]
            } else if angle < -40.0 {
                vec![(0, 0)]
            } else {
                // From the left, where a lane is gained or lost least often.
                (0..entering.len().max(leaving.len()))
                    .map(|rank| {
                        (
                            (entering.len() - 1).saturating_sub(rank),
                            (leaving.len() - 1).saturating_sub(rank),
                        )
                    })
                    .collect()
            };
            out.extend(pairs.into_iter().map(|(a, b)| {
                led[a] = true;
                (
                    LaneRef::new(from.road.clone(), entering[a]),
                    LaneRef::new(to.road.clone(), leaving[b]),
                )
            }));
        }
        // Where no road goes straight on, the lanes between the outermost two turn
        // with the one they are nearer.
        let count = from.entering.len();
        for lane in (0..count).filter(|&lane| !led[lane]) {
            let (from_left, from_right) = (count - 1 - lane, lane);
            let turn = if from_left <= from_right {
                left.or(right)
            } else {
                right.or(left)
            };
            let Some((other, angle)) = turn else { continue };
            let leaving = &mouths[other].leaving;
            let last = leaving.len() - 1;
            let to = if angle > 0.0 {
                last.saturating_sub(from_left)
            } else {
                from_right.min(last)
            };
            out.push((
                LaneRef::new(from.road.clone(), from.entering[lane]),
                LaneRef::new(mouths[other].road.clone(), leaving[to]),
            ));
        }
    }
    out
}
