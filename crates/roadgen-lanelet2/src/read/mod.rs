//! Reading a Lanelet2 map into the IR.
//!
//! A Lanelet2 file holds every lane and no road at all: two bounds per lanelet, and
//! neighbours and successors told by the vertices they share. The IR, like
//! OpenDRIVE, is roads first. So this is a *reconstruction*, not the crate root's
//! lowering read backwards, and what it decides is:
//!
//! - **Roads.** Lanelets drawn from the same bounds are one cross-section
//!   ([`strips`]), and each such strip is one road of one section. Strips are not
//!   joined end to end into longer roads.
//! - **Geometry.** The road's reference line runs along one of the strip's bounds,
//!   square to a cut it shares with the roads it meets ([`ribbon`]).
//! - **Junctions.** OpenDRIVE lets a road end go on into one road, or into a
//!   junction. A `turn_direction` lanelet with one way in and one way out is a
//!   junction's connecting road as it is. Anywhere else traffic splits or merges,
//!   the last metre before (or the first after) is cut off the road and becomes the
//!   connecting roads, one per movement. Movements that share a road end are one
//!   junction.
//!
//! - **Rules.** Traffic lights, stop signs, stop lines and right of way are read off
//!   the regulatory elements onto the lanes that keep them ([`regulations`]).
//!
//! # What is not read
//!
//! Crosswalks and the lights over them, signs other than stop signs, and areas to
//! keep clear; [`Imported::approximations`] says what was left out. Nothing one lanelet does wrong refuses the map: a strip
//! that cannot be laid out, or a link whose lanes do not meet, is left out and said.

mod regulations;
mod ribbon;
mod source;
mod strips;

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt;
use std::path::Path;

use ll2_io::osm::Document;
use roadgen_core::builder::LaneSpec;
use roadgen_core::geometry::{
    Bezier3, Curve3, Frame3, LaneHeight, Point3, Poly3Profile, SamplingConfig, Taper, UnitVector3,
    Vector3, WidthProfile,
};
use roadgen_core::id::{ConnectionId, JunctionId, LaneId, RoadId};
use roadgen_core::layout::{self, RoadGeometry, SectionLayout};
use roadgen_core::map::{
    required_stations, CrossSection, Map, MapMetadata, Projection, Road, TrafficHandedness,
};
use roadgen_core::semantics::{FormOfWay, LaneType, PavementProfile, RoadType};
use roadgen_core::structure::StructureProfile;
use roadgen_core::topology::{
    Direction, Junction, LaneConnection, LaneEndpoint, LateralSide, RoadEnd, RoadEndpoint,
    RoadLink, RoadLinkTarget,
};
use roadgen_core::trace::{Relation, Trace};
use roadgen_core::units::PositiveWidth;
use roadgen_core::validation::{connection_gap, UnvalidatedMap, IMPORTED_POSITION_TOLERANCE};
use roadgen_core::GeometryError;

use ribbon::{Cut, Ribbon, Stub};
use source::{LaneletIndex, Source, Vertex};
use strips::Strip;

/// Errors raised while reading a Lanelet2 map.
#[derive(Debug, Clone, PartialEq)]
pub enum ImportError {
    /// The document is not OSM XML the parser accepts.
    Parse(String),
    /// The document has no lanelet traffic drives.
    Empty,
    /// The nodes cannot be put on one plane.
    Projection(String),
    Geometry(GeometryError),
    Io(String),
}

impl From<GeometryError> for ImportError {
    fn from(value: GeometryError) -> Self {
        ImportError::Geometry(value)
    }
}

impl fmt::Display for ImportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ImportError::Parse(detail) => write!(f, "the document is not a Lanelet2 map: {detail}"),
            ImportError::Empty => write!(f, "the document has no lanelet traffic drives"),
            ImportError::Projection(detail) => write!(f, "the map cannot be projected: {detail}"),
            ImportError::Geometry(error) => write!(f, "{error}"),
            ImportError::Io(detail) => write!(f, "{detail}"),
        }
    }
}

impl std::error::Error for ImportError {}

/// What a caller can tell the reader that the document does not.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ReadOptions {
    /// How finely the lane boundaries are sampled.
    pub sampling: SamplingConfig,
    /// Which side of the road traffic keeps to. Read off the two-way roads when
    /// left out, which a map of one-way roads alone does not have.
    pub handedness: Option<TrafficHandedness>,
}

/// A map read from a document, and what the reading could not keep.
#[derive(Debug, Clone)]
pub struct Imported {
    /// The map, not yet validated.
    pub map: UnvalidatedMap,
    /// Everything the map says less exactly than the document did, or not at all.
    pub approximations: Vec<String>,
    /// Which lanelet each lane was read from: `lanelet:<id>`, `exact` for the lane
    /// that is the lanelet and `part` for a connecting road cut off its end.
    pub trace: Trace,
}

/// Reads a Lanelet2 file.
pub fn read(path: impl AsRef<Path>) -> Result<Imported, ImportError> {
    read_with(path, &ReadOptions::default())
}

/// Reads a Lanelet2 file, with the caller's options.
pub fn read_with(path: impl AsRef<Path>, options: &ReadOptions) -> Result<Imported, ImportError> {
    let path = path.as_ref();
    let xml = std::fs::read_to_string(path)
        .map_err(|error| ImportError::Io(format!("{}: {error}", path.display())))?;
    let mut imported = from_osm_xml(&xml, options)?;
    imported.trace.files.push(path.to_path_buf());
    Ok(imported)
}

/// Reads a Lanelet2 document from a string.
pub fn from_osm_xml(xml: &str, options: &ReadOptions) -> Result<Imported, ImportError> {
    let (document, _) = ll2_io::osm::parse(xml).map_err(ImportError::Parse)?;
    let mut notes = Notes::default();
    let source = source::read(&document, &mut notes)?;
    Reader::new(&source, options, notes).run(&document)
}

fn push_unique<T: PartialEq>(held: &mut Vec<T>, item: T) {
    if !held.contains(&item) {
        held.push(item);
    }
}

/// What the reading could not keep, collected as it goes.
#[derive(Default)]
struct Notes(Vec<String>);

impl Notes {
    fn note(&mut self, line: impl Into<String>) {
        self.0.push(line.into());
    }
}

/// How far the way a road runs where it meets others may be from the way they all
/// run, as a cosine, before it ends square to itself instead: 45 degrees.
const SAME_WAY: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// The narrowest a lane is at its widest and still driven, metres.
///
/// The last of a lane that closes is a lanelet of its own in some maps. CARLA's
/// traffic manager passes over a lane this narrow to the one after it, and where
/// there is none after it, does not come back.
const NARROWEST_DRIVEN: f64 = 1.5;

/// One end of one strip.
type End = (usize, RoadEnd);

const ENDS: [RoadEnd; 2] = [RoadEnd::Start, RoadEnd::End];

fn side(end: RoadEnd) -> usize {
    match end {
        RoadEnd::Start => 0,
        RoadEnd::End => 1,
    }
}

/// One lanelet going on into another, by the strip end each is at.
#[derive(Debug, Clone, Copy)]
struct Movement {
    from: LaneletIndex,
    to: LaneletIndex,
    leaves: End,
    enters: End,
}

/// How the strips join, once decided.
#[derive(Default)]
struct Plan {
    /// Strips that are a junction's connecting road as they stand.
    connectors: HashSet<usize>,
    /// Ends whose last metre is given to connecting roads.
    stubs: HashSet<End>,
    /// Movements that cannot be said, for want of a side to cut.
    dropped: HashSet<(LaneletIndex, LaneletIndex)>,
}

/// Sets that are merged as things turn out to belong together.
struct Groups(Vec<usize>);

impl Groups {
    fn new(count: usize) -> Self {
        Groups((0..count).collect())
    }

    fn find(&mut self, mut item: usize) -> usize {
        while self.0[item] != item {
            self.0[item] = self.0[self.0[item]];
            item = self.0[item];
        }
        item
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        self.0[a.max(b)] = a.min(b);
    }
}

fn slot((strip, end): End) -> usize {
    2 * strip + side(end)
}

struct Reader<'a> {
    source: &'a Source,
    config: SamplingConfig,
    handedness: TrafficHandedness,
    notes: Notes,
    strips: Vec<Strip>,
    /// The strip each lanelet is in, and whether it runs the strip's way.
    place: Vec<(usize, bool)>,
    movements: Vec<Movement>,
    map: Map,
    trace: Trace,
    /// The lanelets too narrow to drive.
    narrow: HashSet<LaneletIndex>,
    /// The lane each lanelet became.
    lanes: HashMap<LaneletIndex, LaneId>,
}

impl<'a> Reader<'a> {
    fn new(source: &'a Source, options: &ReadOptions, mut notes: Notes) -> Self {
        let handedness = options
            .handedness
            .or_else(|| strips::handedness(&source.lanelets))
            .unwrap_or_else(|| {
                notes.note(
                    "the map has no two-way road to say which side traffic keeps to; it is \
                     read as keeping right",
                );
                TrafficHandedness::RightHand
            });
        Reader {
            source,
            config: options.sampling,
            handedness,
            notes,
            strips: Vec::new(),
            place: Vec::new(),
            movements: Vec::new(),
            map: Map::new(MapMetadata {
                name: None,
                origin: source.origin,
                projection: Projection::Utm,
                handedness,
                sampling: options.sampling,
                imported: true,
            }),
            trace: Trace::imported("lanelet2"),
            narrow: HashSet::new(),
            lanes: HashMap::new(),
        }
    }

    fn lane_type(&self, lanelet: LaneletIndex) -> LaneType {
        if self.narrow.contains(&lanelet) {
            LaneType::Shoulder
        } else {
            self.source.lanelets[lanelet].lane_type
        }
    }

    fn run(mut self, document: &Document) -> Result<Imported, ImportError> {
        let successors = successors(self.source);
        let connecting = connecting(self.source, &successors);
        self.strips = strips::strips(&self.source.lanelets, self.handedness, |lanelet| {
            connecting.contains(&lanelet)
        });
        self.place = vec![(0, true); self.source.lanelets.len()];
        for (index, strip) in self.strips.iter().enumerate() {
            for lane in &strip.lanes {
                self.place[lane.lanelet] = (index, lane.forward);
            }
        }
        self.movements = self.movements_of(&successors);
        let cuts = self.cuts()?;

        // Which strips can be laid out at all has to be known before how they join.
        let mut laid_out = Vec::with_capacity(self.strips.len());
        for (index, strip) in self.strips.iter().enumerate() {
            let ribbon = self.ribbon(index, &cuts, [false, false]);
            if let Ok(ribbon) = &ribbon {
                for (at, lane) in strip.lanes.iter().enumerate() {
                    if self.source.lanelets[lane.lanelet].lane_type == LaneType::Driving
                        && ribbon.widest(at) < NARROWEST_DRIVEN
                    {
                        self.narrow.insert(lane.lanelet);
                    }
                }
            }
            laid_out.push(ribbon.is_ok());
        }
        if !self.narrow.is_empty() {
            self.notes.note(format!(
                "{} lanelets are nowhere {NARROWEST_DRIVEN} m wide, which no vehicle drives, \
                 and are read as shoulders",
                self.narrow.len()
            ));
        }
        self.movements
            .retain(|movement| laid_out[movement.leaves.0] && laid_out[movement.enters.0]);
        let candidates = connecting
            .iter()
            .map(|&lanelet| self.place[lanelet].0)
            .filter(|&strip| laid_out[strip])
            .collect();
        let plan = self.plan(candidates);

        let mut stubs: HashMap<End, Stub> = HashMap::new();
        let mut unreadable = Vec::new();
        let mut divided = 0;
        for (strip, &sound) in laid_out.iter().enumerate() {
            let wanted = ENDS.map(|end| plan.stubs.contains(&(strip, end)));
            match self.ribbon(strip, &cuts, wanted) {
                Ok(mut ribbon) if sound => {
                    for (end, stub) in [
                        (RoadEnd::Start, ribbon.start_stub.take()),
                        (RoadEnd::End, ribbon.end_stub.take()),
                    ] {
                        if let Some(stub) = stub {
                            stubs.insert((strip, end), stub);
                        }
                    }
                    self.road_of(strip, &ribbon)?;
                    if !self.is_private(strip) && self.private_lanes(strip).any(|private| private) {
                        divided += 1;
                    }
                }
                _ => unreadable.extend(self.strips[strip].lanes.iter().map(|lane| lane.lanelet)),
            }
        }
        if !unreadable.is_empty() {
            let ids: Vec<String> = unreadable
                .iter()
                .map(|&lanelet| self.source.lanelets[lanelet].id.to_string())
                .collect();
            self.notes.note(format!(
                "{} lanelets have no shape a road can be laid out along and are left out: {}",
                ids.len(),
                ids.join(", ")
            ));
        }
        if divided > 0 {
            self.notes.note(format!(
                "{divided} roads have lanelets with location=private beside others without \
                 it, and are read as public"
            ));
        }
        self.join(&plan, &stubs)?;
        self.drop_unmet();
        self.regulate(document, &self.source.vertex_of, successors)?;
        Ok(Imported {
            map: UnvalidatedMap::from_map(self.map),
            approximations: self.notes.0,
            trace: self.trace,
        })
    }

    fn movements_of(&self, successors: &[Vec<LaneletIndex>]) -> Vec<Movement> {
        let leaves = |lanelet: LaneletIndex| {
            let (strip, forward) = self.place[lanelet];
            (
                strip,
                if forward {
                    RoadEnd::End
                } else {
                    RoadEnd::Start
                },
            )
        };
        successors
            .iter()
            .enumerate()
            .flat_map(|(from, next)| next.iter().map(move |&to| (from, to)))
            .map(|(from, to)| {
                let (strip, end) = leaves(to);
                Movement {
                    from,
                    to,
                    leaves: leaves(from),
                    enters: (strip, end.opposite()),
                }
            })
            .collect()
    }

    fn points(&self, vertices: &[Vertex]) -> Vec<Point3> {
        vertices.iter().map(|&v| self.source.points[v]).collect()
    }

    /// The vertices across one end of a strip, left to right.
    fn across(&self, (strip, end): End) -> Vec<Vertex> {
        self.strips[strip]
            .edges
            .iter()
            .map(|(edge, _)| match end {
                RoadEnd::Start => edge[0],
                RoadEnd::End => edge[edge.len() - 1],
            })
            .collect()
    }

    /// The way a strip runs at one end, averaged over its edges, one metre long in
    /// plan and climbing as the road does.
    fn heading(&self, (strip, end): End) -> Vector3 {
        /// Far enough in to see past digitising noise, metres.
        const REACH: f64 = 2.0;
        let mut sum = Vector3::ZERO;
        for (edge, _) in &self.strips[strip].edges {
            let mut line = self.points(edge);
            if end == RoadEnd::End {
                line.reverse();
            }
            let mut far = line[line.len() - 1];
            let mut gone = 0.0;
            for pair in line.windows(2) {
                let step = pair[0].horizontal_distance_to(pair[1]);
                if gone + step >= REACH {
                    far = pair[0].lerp(pair[1], (REACH - gone) / step);
                    break;
                }
                gone += step;
            }
            sum = sum
                + match end {
                    RoadEnd::Start => far - line[0],
                    RoadEnd::End => line[0] - far,
                };
        }
        let plan = sum.horizontal_norm();
        if plan > 0.0 {
            sum * (1.0 / plan)
        } else {
            Vector3::new(1.0, 0.0, 0.0)
        }
    }

    /// The cut each strip end is square to, seen the way that strip runs.
    fn cuts(&mut self) -> Result<Vec<Cut>, ImportError> {
        let mut groups = Groups::new(2 * self.strips.len());
        for movement in &self.movements {
            groups.join(slot(movement.leaves), slot(movement.enters));
        }
        let mut joints: BTreeMap<usize, Vec<End>> = BTreeMap::new();
        for strip in 0..self.strips.len() {
            for end in ENDS {
                let group = groups.find(slot((strip, end)));
                joints.entry(group).or_default().push((strip, end));
            }
        }
        let mut cuts: Vec<Option<Cut>> = vec![None; 2 * self.strips.len()];
        let mut furthest = 0.0_f64;
        let mut apart = 0usize;
        for ends in joints.values() {
            let along = self.heading(ends[0]);
            // The ends that head the other way are turned to the first one's way.
            let same_way: Vec<bool> = ends
                .iter()
                .map(|&end| {
                    let here = self.heading(end);
                    here.x * along.x + here.y * along.y >= 0.0
                })
                .collect();
            let cut_of = |members: &[usize]| -> Result<(Cut, f64, bool), GeometryError> {
                let mut vertices: Vec<Vertex> =
                    members.iter().flat_map(|&m| self.across(ends[m])).collect();
                vertices.sort_unstable();
                vertices.dedup();
                let points = self.points(&vertices);
                let heading = members.iter().fold(Vector3::ZERO, |sum, &m| {
                    let here = self.heading(ends[m]);
                    sum + if same_way[m] { here } else { -here }
                });
                let plan = heading.horizontal_norm().max(1e-9);
                let cut = Cut::through(&points, heading, heading.z / plan)?;
                let off = points
                    .iter()
                    .map(|&point| cut.ahead(point).abs())
                    .fold(0.0, f64::max);
                let agreed = members.iter().all(|&m| {
                    let here = self.heading(ends[m]);
                    (here.x * heading.x + here.y * heading.y).abs() >= SAME_WAY * plan
                });
                Ok((cut, off, agreed))
            };
            let everyone: Vec<usize> = (0..ends.len()).collect();
            let (cut, off, agreed) = cut_of(&everyone)?;
            if agreed {
                furthest = furthest.max(off);
            } else {
                apart += 1;
            }
            for (member, &end) in ends.iter().enumerate() {
                // Roads whose ends are not in line each keep their own cut, and the
                // links between them are dropped where they then do not meet.
                let own = if agreed { cut } else { cut_of(&[member])?.0 };
                cuts[slot(end)] = Some(if same_way[member] { own } else { own.turned() });
            }
        }
        if furthest > IMPORTED_POSITION_TOLERANCE {
            self.notes.note(format!(
                "a road ends square to itself in the IR, so where lanelets end askew their \
                 last vertices are moved, by up to {furthest:.2} m along the road"
            ));
        }
        if apart > 0 {
            self.notes.note(format!(
                "at {apart} places the lanes that meet do not run the same way, and each road \
                 ends square to itself"
            ));
        }
        Ok(cuts
            .into_iter()
            .map(|cut| cut.expect("every end is in a joint"))
            .collect())
    }

    fn ribbon(
        &self,
        strip: usize,
        cuts: &[Cut],
        stubs: [bool; 2],
    ) -> Result<Ribbon, GeometryError> {
        let edges: Vec<Vec<Point3>> = self.strips[strip]
            .edges
            .iter()
            .map(|(edge, _)| self.points(edge))
            .collect();
        ribbon::lay_out(
            &edges,
            self.strips[strip].reference,
            ENDS.map(|end| &cuts[slot((strip, end))]),
            stubs,
            self.config,
        )
    }

    /// Decides what each split and merge becomes.
    fn plan(&mut self, candidates: HashSet<usize>) -> Plan {
        // A connecting road joins two roads that are not connecting roads, so of two
        // candidates in a row one stays a road.
        let mut beside: HashMap<usize, Vec<usize>> = HashMap::new();
        for movement in &self.movements {
            let (a, b) = (movement.leaves.0, movement.enters.0);
            beside.entry(a).or_default().push(b);
            beside.entry(b).or_default().push(a);
        }
        let mut sorted: Vec<usize> = candidates.into_iter().collect();
        sorted.sort_unstable();
        let mut connectors: HashSet<usize> = HashSet::new();
        for strip in sorted {
            // Both of its movements have to have survived for it to join anything.
            let neighbours = beside.get(&strip).map_or(&[][..], Vec::as_slice);
            if neighbours.len() == 2
                && neighbours
                    .iter()
                    .all(|n| *n != strip && !connectors.contains(n))
            {
                connectors.insert(strip);
            }
        }
        loop {
            match self.sides(&connectors) {
                Ok((stubs, dropped)) => {
                    let looping = self.closing_a_loop(&connectors, &stubs);
                    if !looping.is_empty() {
                        connectors.retain(|strip| !looping.contains(strip));
                        continue;
                    }
                    if !dropped.is_empty() {
                        self.notes.note(format!(
                            "{} movements join road ends no junction can be made of and are \
                             dropped",
                            dropped.len()
                        ));
                    }
                    return Plan {
                        connectors,
                        stubs,
                        dropped,
                    };
                }
                Err(demoted) => connectors.retain(|strip| !demoted.contains(strip)),
            }
        }
    }

    /// The connectors that would put both ends of one road in the same junction.
    ///
    /// A road names the junction at each end and not which of its movements, so a
    /// road that leaves a junction and comes back to it reads as able to turn round
    /// on the spot: CARLA follows it for ever. Left as an ordinary road, such a
    /// connector parts the two ends into two junctions.
    fn closing_a_loop(&self, connectors: &HashSet<usize>, stubs: &HashSet<End>) -> HashSet<usize> {
        let mut groups = Groups::new(2 * self.strips.len());
        let mut strips: HashMap<usize, HashSet<usize>> = HashMap::new();
        let mut reached: BTreeMap<usize, Vec<End>> = BTreeMap::new();
        let mut join = |a: End, b: End, check: bool| -> bool {
            let (one, other) = (groups.find(slot(a)), groups.find(slot(b)));
            if one == other {
                return a.0 != b.0 || a == b;
            }
            let mine = strips.remove(&one).unwrap_or_else(|| HashSet::from([a.0]));
            let theirs = strips
                .remove(&other)
                .unwrap_or_else(|| HashSet::from([b.0]));
            if check && !mine.is_disjoint(&theirs) {
                strips.insert(one, mine);
                strips.insert(other, theirs);
                return false;
            }
            groups.join(one, other);
            strips.insert(groups.find(one), mine.union(&theirs).copied().collect());
            true
        };
        for movement in &self.movements {
            let (a, b) = (movement.leaves, movement.enters);
            if connectors.contains(&a.0) {
                reached.entry(a.0).or_default().push(b);
            } else if connectors.contains(&b.0) {
                reached.entry(b.0).or_default().push(a);
            } else if stubs.contains(&a) || stubs.contains(&b) {
                join(a, b, false);
            }
        }
        reached
            .into_iter()
            .filter(|(_, ends)| ends.len() == 2 && !join(ends[0], ends[1], true))
            .map(|(connector, _)| connector)
            .collect()
    }

    /// Which road ends give up a metre so that every split and merge between roads
    /// has connecting roads to go through, and the movements that cannot be said.
    ///
    /// Every movement of a split needs exactly one of its two ends cut. The ends at
    /// one place face each other across the cut, so cutting all the ends on one side
    /// does it. That side must not be one a `turn_direction` connector stands on,
    /// for the connector reaches the cut itself; when both are, `Err` names the
    /// connectors on the side with the fewer, to be ordinary roads instead.
    #[allow(clippy::type_complexity)]
    fn sides(
        &self,
        connectors: &HashSet<usize>,
    ) -> Result<(HashSet<End>, HashSet<(LaneletIndex, LaneletIndex)>), HashSet<usize>> {
        let mut touching: HashMap<End, Vec<usize>> = HashMap::new();
        let mut across: BTreeMap<usize, Vec<End>> = BTreeMap::new();
        let end_of = |slot: usize| (slot / 2, ENDS[slot % 2]);
        for movement in &self.movements {
            let (a, b) = (movement.leaves, movement.enters);
            match (connectors.contains(&a.0), connectors.contains(&b.0)) {
                (true, _) => touching.entry(b).or_default().push(a.0),
                (_, true) => touching.entry(a).or_default().push(b.0),
                _ => {
                    for (one, other) in [(a, b), (b, a)] {
                        let others = across.entry(slot(one)).or_default();
                        if !others.contains(&other) {
                            others.push(other);
                        }
                    }
                }
            }
        }
        let mut stubs = HashSet::new();
        let mut color: HashMap<End, bool> = HashMap::new();
        let mut odd = HashSet::new();
        let mut demoted = HashSet::new();
        for &seed in across.keys() {
            let seed = end_of(seed);
            if color.contains_key(&seed) {
                continue;
            }
            color.insert(seed, false);
            let mut members = vec![seed];
            let mut next = 0;
            while let Some(&here) = members.get(next) {
                next += 1;
                for &there in &across[&slot(here)] {
                    match color.get(&there) {
                        None => {
                            color.insert(there, !color[&here]);
                            members.push(there);
                        }
                        Some(&held) if held == color[&here] => {
                            odd.insert((here, there));
                        }
                        Some(_) => {}
                    }
                }
            }
            let connectors_on = |side: bool| -> Vec<usize> {
                members
                    .iter()
                    .filter(|end| color[*end] == side)
                    .flat_map(|end| touching.get(end).cloned().unwrap_or_default())
                    .collect()
            };
            let (here, there) = (connectors_on(false), connectors_on(true));
            if members.len() == 2 && here.is_empty() && there.is_empty() {
                // One road going on into one other: a link, and nothing to cut.
                continue;
            }
            let cut = match (here.is_empty(), there.is_empty()) {
                (true, _) => false,
                (_, true) => true,
                _ => {
                    demoted.extend(if here.len() <= there.len() {
                        here
                    } else {
                        there
                    });
                    continue;
                }
            };
            stubs.extend(members.iter().filter(|end| color[*end] == cut));
        }
        if !demoted.is_empty() {
            return Err(demoted);
        }
        let dropped = self
            .movements
            .iter()
            .filter(|movement| odd.contains(&(movement.leaves, movement.enters)))
            .map(|movement| (movement.from, movement.to))
            .collect();
        Ok((stubs, dropped))
    }

    /// The road a strip becomes, named after its leftmost lanelet.
    fn road_of(&mut self, index: usize, ribbon: &Ribbon) -> Result<(), ImportError> {
        let strip = self.strips[index].clone();
        let mut specs = Vec::with_capacity(strip.lanes.len());
        let mut order = Vec::with_capacity(strip.lanes.len());
        // Outwards from the reference on each side, which is the order the layout
        // stacks lanes in.
        let left = (0..strip.reference).rev().map(|at| (at, LateralSide::Left));
        let right = (strip.reference..strip.lanes.len()).map(|at| (at, LateralSide::Right));
        for (at, on) in left.chain(right) {
            let lane = strip.lanes[at];
            let lanelet = &self.source.lanelets[lane.lanelet];
            let direction = if lane.forward {
                Direction::Forward
            } else {
                Direction::Backward
            };
            let mut spec = LaneSpec::new(ribbon.width(at)?, direction)
                .with_type(self.lane_type(lane.lanelet))
                .with_side(on)
                .with_markings(strip.edges[at].1, strip.edges[at + 1].1);
            spec.speed_limit = lanelet.speed_limit;
            // Where the bank is not one plane across the road, the lane stands off
            // it, its inner edge the one nearer the reference line.
            spec.height = ribbon.height(at, on == LateralSide::Right)?;
            specs.push(spec);
            order.push(lane.lanelet);
        }
        let id = self.road_id(index);
        let lanes = self.lay_road(
            id.clone(),
            ribbon.reference.clone(),
            ribbon.length,
            Poly3Profile::default(),
            ribbon.superelevation()?,
            &specs,
        )?;
        self.road_mut(&id).private = self.is_private(index);
        for (lanelet, lane) in order.into_iter().zip(lanes) {
            self.trace.link(
                lane.clone(),
                format!("lanelet:{}", self.source.lanelets[lanelet].id),
                Relation::Exact,
            );
            self.lanes.insert(lanelet, lane);
        }
        Ok(())
    }

    /// Whether each lanelet of a strip says it is on private land.
    fn private_lanes(&self, strip: usize) -> impl Iterator<Item = bool> + '_ {
        self.strips[strip]
            .lanes
            .iter()
            .map(|lane| self.source.lanelets[lane.lanelet].private)
    }

    /// Whether a strip is on private land, which a road is as a whole: every lanelet
    /// of it has to say so.
    fn is_private(&self, strip: usize) -> bool {
        self.private_lanes(strip).all(|private| private)
    }

    fn road_id(&self, strip: usize) -> RoadId {
        let lanelet = self.strips[strip].lanes[0].lanelet;
        RoadId::new(self.source.lanelets[lanelet].id.to_string())
    }

    /// Lays one road of one section out and puts it on the map, unlinked.
    fn lay_road(
        &mut self,
        id: RoadId,
        reference_line: Curve3,
        length: f64,
        lane_offset: Poly3Profile,
        superelevation: Poly3Profile,
        specs: &[LaneSpec],
    ) -> Result<Vec<LaneId>, ImportError> {
        let mut required = required_stations(
            std::iter::once(0.0),
            specs.iter().map(|spec| &spec.width),
            specs.iter().map(|spec| &spec.height),
            self.config,
        );
        required.extend(superelevation.pieces().iter().map(|piece| piece.station));
        let geometry = RoadGeometry::new(&reference_line, &superelevation, self.config, &required)?;
        let layout = SectionLayout::new(specs, (0.0, length), lane_offset.clone(), self.handedness);
        let lanes = layout::section_lanes(&id, &geometry, specs, 0, 0, &layout, None)?;
        let ids: Vec<LaneId> = lanes.iter().map(|lane| lane.id.clone()).collect();
        let road = Road {
            id: id.clone(),
            name: None,
            reference_line,
            lane_offset,
            lanes: ids.clone(),
            sections: vec![CrossSection {
                station: 0.0,
                lanes: ids.clone(),
            }],
            junction: None,
            link: RoadLink::default(),
            road_type: RoadType::Town,
            speed_limit: None,
            superelevation,
            pavement: PavementProfile::unknown(),
            form: FormOfWay::Unspecified,
            private: false,
            structure: StructureProfile::at_grade(),
        };
        self.map
            .roads
            .insert(id, road)
            .map_err(|id| ImportError::Parse(format!("two roads are named {}", id.0)))?;
        for lane in lanes {
            self.map
                .lanes
                .insert(lane.id.clone(), lane)
                .map_err(|id| ImportError::Parse(format!("two lanes are named {}", id.0)))?;
        }
        Ok(ids)
    }

    /// Links the roads: end to end where one goes on into one, through a junction
    /// everywhere else.
    fn join(&mut self, plan: &Plan, stubs: &HashMap<End, Stub>) -> Result<(), ImportError> {
        // Movements that share a road end are one junction.
        let mut groups = Groups::new(2 * self.strips.len());
        let through_stub = |movement: &Movement| {
            [movement.leaves, movement.enters]
                .into_iter()
                .find(|end| plan.stubs.contains(end))
        };
        let mut reached: HashMap<usize, usize> = HashMap::new();
        let mut in_junction: HashSet<usize> = HashSet::new();
        for movement in &self.movements {
            let (a, b) = (movement.leaves, movement.enters);
            let connector = [a.0, b.0]
                .into_iter()
                .find(|strip| plan.connectors.contains(strip));
            if let Some(connector) = connector {
                // The connector has two movements: what each reaches is joined.
                let road_end = slot(if a.0 == connector { b } else { a });
                in_junction.insert(road_end);
                if let Some(other) = reached.insert(connector, road_end) {
                    groups.join(other, road_end);
                }
            } else if through_stub(movement).is_some() {
                groups.join(slot(a), slot(b));
                in_junction.extend([slot(a), slot(b)]);
            }
        }
        let mut names: HashMap<usize, JunctionId> = HashMap::new();
        let mut ends: Vec<usize> = in_junction.into_iter().collect();
        ends.sort_unstable();
        for end in ends {
            let group = groups.find(end);
            let junction = match names.get(&group) {
                Some(junction) => junction.clone(),
                None => {
                    let junction = JunctionId::new(names.len().to_string());
                    self.map
                        .junctions
                        .insert(junction.clone(), Junction::new(junction.clone(), None))
                        .expect("junctions are numbered as they are made");
                    names.insert(group, junction.clone());
                    junction
                }
            };
            let road = self.road_id(end / 2);
            self.road_mut(&road)
                .link
                .set(ENDS[end % 2], RoadLinkTarget::Junction(junction.clone()));
            let entry = self.map.junctions.get_mut(&junction).expect("made above");
            if !entry.incoming_roads.contains(&road) {
                entry.incoming_roads.push(road);
            }
        }

        for movement in self.movements.clone() {
            if plan.dropped.contains(&(movement.from, movement.to)) {
                continue;
            }
            let (a, b) = (movement.leaves, movement.enters);
            let (Some(from), Some(to)) = (
                self.lanes.get(&movement.from).cloned(),
                self.lanes.get(&movement.to).cloned(),
            ) else {
                continue;
            };
            let connector = [(a, b), (b, a)]
                .into_iter()
                .find(|(end, _)| plan.connectors.contains(&end.0));
            if let Some((own, road_end)) = connector {
                let junction = names[&groups.find(slot(road_end))].clone();
                let road = self.road_id(own.0);
                self.enrol(&road, &junction);
                self.link_road(own, road_end);
                self.connect(&from, &to, Some(junction));
            } else if let Some(end) = through_stub(&movement) {
                let Some(stub) = stubs.get(&end) else {
                    continue;
                };
                let junction = names[&groups.find(slot(a))].clone();
                let lane = self.connector(&movement, end, stub, &junction)?;
                self.connect(&from, &lane, Some(junction.clone()));
                self.connect(&lane, &to, Some(junction));
            } else {
                self.link_road(a, b);
                self.link_road(b, a);
                self.connect(&from, &to, None);
            }
        }
        Ok(())
    }

    fn road_mut(&mut self, road: &RoadId) -> &mut Road {
        self.map
            .roads
            .get_mut(road)
            .expect("only strips that became roads have movements left")
    }

    fn link_road(&mut self, (strip, end): End, (other, other_end): End) {
        let target = RoadEndpoint::new(self.road_id(other), other_end);
        let road = self.road_id(strip);
        self.road_mut(&road)
            .link
            .set(end, RoadLinkTarget::Road(target));
    }

    /// Makes a road one of a junction's connecting roads.
    fn enrol(&mut self, road: &RoadId, junction: &JunctionId) {
        let entry = self.road_mut(road);
        if entry.junction.is_some() {
            return;
        }
        entry.junction = Some(junction.clone());
        entry.form = FormOfWay::Unspecified;
        self.map
            .junctions
            .get_mut(junction)
            .expect("the junction was made with its ends")
            .connecting_roads
            .push(road.clone());
    }

    fn connect(&mut self, from: &LaneId, to: &LaneId, junction: Option<JunctionId>) {
        let direction = |lane: &LaneId| self.map.lanes.get(lane).expect("a lane made").direction;
        let connection = LaneConnection {
            id: ConnectionId::between(junction.as_ref(), from, to),
            from: LaneEndpoint::new(from.clone(), direction(from).exit_end()),
            to: LaneEndpoint::new(to.clone(), direction(to).entry_end()),
            junction,
        };
        // The same two lanes joined twice is the same movement.
        self.map
            .connections
            .insert(connection.id.clone(), connection)
            .ok();
    }

    /// A connecting road over the stub cut off `end`, for one movement: one lane,
    /// running the way its traffic does, laid out from its middle.
    fn connector(
        &mut self,
        movement: &Movement,
        end: End,
        stub: &Stub,
        junction: &JunctionId,
    ) -> Result<LaneId, ImportError> {
        let lanelet = if end == movement.leaves {
            movement.from
        } else {
            movement.to
        };
        let strip = &self.strips[end.0];
        let at = strip
            .lanes
            .iter()
            .position(|lane| lane.lanelet == lanelet)
            .expect("the lanelet is in its strip");
        let forward = strip.lanes[at].forward;
        let markings = (strip.edges[at].1, strip.edges[at + 1].1);
        // Through the lane's two edges as the road lane it continues has them,
        // lifted off the section's plane: banked as that lane is, and as wide as
        // it is between them, so it meets it without a step. Where that is
        // steeper than a road is banked, the rest is the lane's `<height>`.
        let mut sections: Vec<(Point3, UnitVector3, f64, f64, [f64; 2])> = stub
            .ends
            .iter()
            .map(|section| {
                let (left, right) = (section.offsets[at], section.offsets[at + 1]);
                let frame: &Frame3 = &section.frame;
                let (high_left, high_right) = if section.lifted[at] {
                    (section.lifts[at], section.lifts[at + 1])
                } else {
                    (0.0, 0.0)
                };
                let middle = frame.offset((left + right) / 2.0)
                    + frame.up.get() * ((high_left + high_right) / 2.0);
                let (across, rise) = (left - right, high_left - high_right);
                let width = across.hypot(rise);
                let banked = section.roll + rise.atan2(across);
                let roll = banked.clamp(-ribbon::MAX_ROLL, ribbon::MAX_ROLL);
                // Turned on past the roll: its edges that much off the plane
                // through its middle, the left one up for more roll.
                let excess = banked - roll;
                let lift = width / 2.0 * excess.sin();
                (
                    middle,
                    section.tangent,
                    roll,
                    width * excess.cos(),
                    [lift, -lift],
                )
            })
            .collect();
        if !forward {
            sections.reverse();
            for section in &mut sections {
                section.1 = section.1.reversed();
                section.2 = -section.2;
                // Its left edge is the strip's right one.
                section.4.reverse();
            }
        }
        let (start, stop) = (sections[0], sections[1]);
        let reference = Curve3::Bezier(Bezier3::hermite(
            start.0,
            start.1,
            stop.0,
            stop.1,
            self.config,
        )?);
        let length = reference.horizontal_length()?;
        let half = |width: f64| match self.handedness.side_for(Direction::Forward) {
            LateralSide::Left => -width / 2.0,
            LateralSide::Right => width / 2.0,
        };
        let width =
            |metres: f64| PositiveWidth::new(metres).map_err(|_| GeometryError::ZeroLengthVector);
        let widths = WidthProfile::new(
            [(0.0, width(start.3)?), (length, width(stop.3)?)],
            Taper::Linear,
        )?;
        let markings = if forward {
            markings
        } else {
            (markings.1, markings.0)
        };
        let source = &self.source.lanelets[lanelet];
        let mut spec = LaneSpec::new(widths, Direction::Forward)
            .with_type(self.lane_type(lanelet))
            .with_markings(markings.0, markings.1);
        spec.speed_limit = source.speed_limit;
        if start
            .4
            .iter()
            .chain(&stop.4)
            .any(|lift| lift.abs() > f64::EPSILON)
        {
            // `[left, right]`; the lane's inner edge is the one at the reference
            // line: its left one where it lies to the right of the line.
            let inner_is_left = self.handedness.side_for(Direction::Forward) == LateralSide::Right;
            let knot = |station: f64, [left, right]: [f64; 2]| {
                if inner_is_left {
                    (station, left, right)
                } else {
                    (station, right, left)
                }
            };
            spec.height = LaneHeight::new([knot(0.0, start.4), knot(length, stop.4)])?;
        }
        let (from, to) = (
            self.source.lanelets[movement.from].id,
            self.source.lanelets[movement.to].id,
        );
        let id = RoadId::new(format!("{from}-{to}"));
        let lane = self
            .lay_road(
                id.clone(),
                reference,
                length,
                Poly3Profile::piecewise_linear([(0.0, half(start.3)), (length, half(stop.3))])?,
                Poly3Profile::piecewise_linear([(0.0, start.2), (length, stop.2)])?,
                &[spec],
            )?
            .remove(0);
        self.trace.link(
            lane.clone(),
            format!("lanelet:{}", self.source.lanelets[lanelet].id),
            Relation::Part,
        );
        // It is the last metre of the road it is cut from, and on the same land.
        self.road_mut(&id).private = self.is_private(end.0);
        self.enrol(&id, junction);
        for (own, there) in [
            (RoadEnd::Start, movement.leaves),
            (RoadEnd::End, movement.enters),
        ] {
            let target = RoadEndpoint::new(self.road_id(there.0), there.1);
            self.road_mut(&id)
                .link
                .set(own, RoadLinkTarget::Road(target));
        }
        Ok(lane)
    }

    /// Drops the connections whose lanes do not meet, as validation measures it, and
    /// the road links nothing joins any more.
    fn drop_unmet(&mut self) {
        let unmet: Vec<ConnectionId> = self
            .map
            .connections
            .iter()
            .filter(|connection| {
                let (from, to) = (&connection.from, &connection.to);
                let lane = |id: &LaneId| self.map.lanes.get(id).expect("a lane made");
                let (centre, edges) =
                    connection_gap(lane(&from.lane), from.end, lane(&to.lane), to.end);
                centre.max(edges) > IMPORTED_POSITION_TOLERANCE
            })
            .map(|connection| connection.id.clone())
            .collect();
        if unmet.is_empty() {
            return;
        }
        self.notes.note(format!(
            "{} links between lanes that do not meet are dropped",
            unmet.len()
        ));
        let unmet: HashSet<ConnectionId> = unmet.into_iter().collect();
        self.map
            .connections
            .retain(|connection| !unmet.contains(&connection.id));
        let mut joined: HashSet<(RoadId, RoadId)> = HashSet::new();
        for connection in self.map.connections.iter() {
            let road = |id: &LaneId| self.map.lanes.get(id).expect("a lane made").road.clone();
            let (from, to) = (road(&connection.from.lane), road(&connection.to.lane));
            joined.insert((to.clone(), from.clone()));
            joined.insert((from, to));
        }
        let roads: Vec<RoadId> = self.map.roads.iter().map(|road| road.id.clone()).collect();
        for id in roads {
            let road = self.road_mut(&id);
            for end in ENDS {
                if let Some(RoadLinkTarget::Road(other)) = road.link.at(end) {
                    if !joined.contains(&(id.clone(), other.road.clone())) {
                        road.link.clear(end);
                    }
                }
            }
        }
    }
}

/// The lanelets each lanelet goes on into: the ones entered by the cut it is left
/// by, which is how Lanelet2 says one follows another.
fn successors(source: &Source) -> Vec<Vec<LaneletIndex>> {
    let mut entered: HashMap<(Vertex, Vertex), Vec<LaneletIndex>> = HashMap::new();
    for (index, lanelet) in source.lanelets.iter().enumerate() {
        entered.entry(lanelet.entry()).or_default().push(index);
    }
    source
        .lanelets
        .iter()
        .enumerate()
        .map(|(index, lanelet)| {
            entered
                .get(&lanelet.exit())
                .into_iter()
                .flatten()
                .copied()
                .filter(|&next| next != index)
                .collect()
        })
        .collect()
}

/// The lanelets that are a movement through an intersection, with one way in and
/// one way out: a connecting road as OpenDRIVE means it.
fn connecting(source: &Source, successors: &[Vec<LaneletIndex>]) -> HashSet<LaneletIndex> {
    let mut entered = vec![0usize; source.lanelets.len()];
    for &next in successors.iter().flatten() {
        entered[next] += 1;
    }
    (0..source.lanelets.len())
        .filter(|&index| {
            source.lanelets[index].in_intersection
                && successors[index].len() == 1
                && entered[index] == 1
        })
        .collect()
}
