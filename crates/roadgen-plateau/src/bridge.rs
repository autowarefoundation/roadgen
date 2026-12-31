//! Bridges: wherever a road is clear of the land and of the roads under it.
//!
//! A road that is further over the land than two surveys of one place differ is on
//! something. That is so whether its height is the survey's, was worked out
//! from what it passes over, or is a straight line from one side of a valley to the
//! other, so all of them are found here and in one way.

use std::collections::{HashMap, HashSet};

use roadgen_core::error::ValidationIssue;
use roadgen_core::geometry::Point3;
use roadgen_core::id::{RoadId, StructureId};
use roadgen_core::map::Map;
use roadgen_core::structure::{
    crossings, derive_separations, place, span_across, BridgeForm, BridgeSpec, RoadSpan,
    StructureKind, StructureSpec, SupportKind, CLEARANCE,
};
use roadgen_core::terrain::TinLocator;
use roadgen_core::trace::Trace;
use roadgen_core::validation::{UnvalidatedMap, ValidationConfig};

use crate::network::NEAR;
use crate::things::{land_about, put_land};
use crate::Notes;

/// How far over the land a road on it is by two surveys of one place, metres.
const LIFT: f64 = 2.5;
/// The same of a road that is said to be on a bridge, which has only to have room for one.
const LIFT_SAID: f64 = 1.0;
/// How far apart along a road its height over the land is looked at, metres.
const STEP: f64 = 2.0;
/// The shortest bridge there is, and the longest stretch between two that is part of one.
const SHORTEST: f64 = 6.0;
const GAP: f64 = 12.0;
/// How far over another road one is that is carried over it, metres.
const OVER: f64 = 3.0;
/// How far over the land a road is that cannot be on a bank, metres.
const HIGH: f64 = 4.5;
/// The thinnest deck, metres.
const THINNEST: f64 = 0.7;
/// The longest bridge that is only an overpass, and the shortest that is a viaduct.
const OVERPASS: f64 = 60.0;
const VIADUCT: f64 = 200.0;
/// The most a deck is over the land at an end that stands on it, metres. One that is
/// higher there goes on.
const LANDS: f64 = 4.5;

/// A bridge to be, and what it carries.
pub type Wanted = (RoadSpan, BridgeSpec);

/// Puts bridges where they are wanted, but for those a map does not hold with.
pub fn bridges(
    mut map: UnvalidatedMap,
    mut wanted: Vec<Wanted>,
    notes: &mut Notes,
) -> UnvalidatedMap {
    let found = wanted.len();
    let bare = roads_alone(map.as_map(), &wanted);
    while !wanted.is_empty() {
        let mut trial = bare.clone();
        let mut placed: HashMap<String, usize> = HashMap::new();
        let mut wrong: HashSet<usize> = HashSet::new();
        for (index, (span, spec)) in wanted.iter().enumerate() {
            let spec = StructureSpec::Bridge(spec.clone());
            match place(trial.as_map_mut(), std::slice::from_ref(span), &spec) {
                Ok(id) => drop(placed.insert(id.to_string(), index)),
                Err(_) => drop(wrong.insert(index)),
            }
        }
        derive_separations(trial.as_map_mut());
        let on = |road: &RoadId| {
            let road = road.clone();
            (wanted.iter().enumerate())
                .filter(move |(_, (span, _))| span.road == road)
                .map(|(index, _)| index)
        };
        for issue in trial.issues(ValidationConfig::for_map(trial.as_map())) {
            match issue {
                ValidationIssue::UnseparatedCrossing { over, under, .. } => {
                    wrong.extend(on(&over).chain(on(&under)));
                }
                ValidationIssue::InsufficientClearance { over, .. } => wrong.extend(on(&over)),
                ValidationIssue::ImplausibleFeature { feature, .. } => {
                    wrong.extend(placed.get(&feature));
                }
                _ => {}
            }
        }
        if wrong.is_empty() {
            break;
        }
        // The land has moved since, and a road slopes across the one it is over: as thin a
        // deck as there is may still do.
        let mut index = 0;
        wanted.retain_mut(|(_, spec)| {
            index += 1;
            let holds = !wrong.contains(&(index - 1));
            let thinner = !holds && spec.deck_depth > THINNEST;
            if thinner {
                spec.deck_depth = THINNEST;
            }
            holds || thinner
        });
    }
    let count = (wanted.into_iter())
        .filter(|(span, spec)| {
            let spec = StructureSpec::Bridge(spec.clone());
            place(map.as_map_mut(), std::slice::from_ref(span), &spec).is_ok()
        })
        .count();
    if count > 0 {
        derive_separations(map.as_map_mut());
        land_on_the_ground(map.as_map_mut());
        notes.note(format!(
            "{count} bridges are where a road is clear of the land or of a road under it; \
             how thick their decks are and where their piers stand is a guess"
        ));
    }
    if found > count {
        notes.note(format!(
            "{} bridges are left out: with the heights the model has there is too little \
             room under them for a deck and what passes below",
            found - count
        ));
    }
    map
}

/// The roads of a map and the land by those that are to have a bridge, which is all that
/// says whether one holds.
fn roads_alone(map: &Map, wanted: &[Wanted]) -> UnvalidatedMap {
    let mut out = Map::new(map.metadata.clone());
    out.roads = map.roads.clone();
    out.lanes = map.lanes.clone();
    out.connections = map.connections.clone();
    out.junctions = map.junctions.clone();
    out.structures = map.structures.clone();
    let tin = (map.tin_surfaces.iter().next())
        .and_then(|land| land_about(&land.tin, map, wanted.iter().map(|(span, _)| span), NEAR));
    if let Some(tin) = tin {
        put_land(&mut out, tin, "dem", &mut Trace::imported(""));
    }
    UnvalidatedMap::from_map(out)
}

/// The stretches of road that are over something, each with a bridge that fits.
/// `said` is where the model says there is one.
pub fn wanted(map: &Map, land: Option<&TinLocator<'_>>, said: &[RoadSpan]) -> Vec<Wanted> {
    // What each road passes over: where, how far down, and the stretch it is over it.
    let mut under: HashMap<RoadId, Vec<(f64, RoadSpan)>> = HashMap::new();
    for crossing in crossings(map) {
        let ((upper, us, uz), (lower, ls, lz)) = crossing.ordered();
        if uz - lz > OVER && crossing.carried_by(map).is_none() {
            let span = span_across(map, upper, us, lower, ls);
            (under.entry(upper.clone()).or_default()).push((uz - lz, span));
        }
    }
    let mut out = Vec::new();
    for road in map.roads.iter().filter(|road| !road.is_connector()) {
        let Ok(length) = road.reference_line.horizontal_length() else {
            continue;
        };
        let count = (length / STEP).ceil().max(1.0) as usize;
        let own = under.get(&road.id).map_or(&[][..], Vec::as_slice);
        let said_at =
            |station: f64| (said.iter()).any(|it| it.road == road.id && it.contains(station));
        // How far it is over the land at each place or over a road, and whether that is
        // far enough to be over it.
        let clear: Vec<Option<(f64, bool)>> = (0..=count)
            .map(|index| {
                let station = length * index as f64 / count as f64;
                if road.structure.at(station).is_some() {
                    return None;
                }
                let at = (road.reference_line)
                    .sample_at(station, map.metadata.sampling)
                    .ok()?
                    .point;
                let ground = land.and_then(|land| land.height_at(at.x, at.y));
                let road = (own.iter().filter(|(_, span)| span.contains(station)))
                    .map(|(over, _)| *over)
                    .min_by(f64::total_cmp);
                let land = ground.map(|z| at.z - z);
                // The land is not seen under a road that is over another.
                let least = match said_at(station) {
                    true => LIFT_SAID,
                    false => LIFT,
                };
                match (land, road) {
                    (Some(over), None) => Some((over, over > least)),
                    (Some(over), Some(road)) if over > least => Some((over.min(road), true)),
                    (_, road) => road.map(|over| (over, true)),
                }
            })
            .collect();
        let step = length / count as f64;
        let mut spans: Vec<[f64; 2]> = Vec::new();
        for (index, _) in clear
            .iter()
            .enumerate()
            .filter(|(_, it)| it.is_some_and(|(_, over)| over))
        {
            let at = index as f64 * step;
            match spans.last_mut() {
                Some(span) if at - span[1] <= GAP => span[1] = at,
                _ => spans.push([at, at]),
            }
        }
        for [from, to] in spans {
            if to - from < SHORTEST {
                continue;
            }
            let span = RoadSpan::new(road.id.clone(), from, to);
            let over_road = own.iter().any(|(_, it)| it.from < to && from < it.to);
            let is_said =
                (said.iter()).any(|it| it.road == road.id && it.from < to && from < it.to);
            // Lower than that, over no road and not said to be one, it is a bank.
            let high = (clear.iter().enumerate())
                .filter(|(index, _)| (from..=to).contains(&(*index as f64 * step)))
                .any(|(_, it)| it.is_some_and(|(over, _)| over > HIGH));
            if !(is_said || over_road || high) {
                continue;
            }
            let form = match to - from {
                length if length >= VIADUCT => BridgeForm::Viaduct,
                length if length <= OVERPASS && over_road => BridgeForm::Overpass,
                _ => BridgeForm::Bridge,
            };
            let mut spec = BridgeSpec::for_form(form);
            // As thick as leaves the roads under it their height.
            let room = (own.iter().filter(|(_, it)| it.from < to && from < it.to))
                .map(|(over, _)| over - CLEARANCE - 0.1)
                .chain(
                    (clear.iter().enumerate())
                        // Its two ends are as near the land as they come to be.
                        .filter(|(index, _)| {
                            let at = *index as f64 * step;
                            from + SHORTEST / 2.0 < at && at < to - SHORTEST / 2.0
                        })
                        .filter_map(|(_, it)| Some(it.as_ref()?.0 - 0.1)),
                )
                .fold(spec.deck_depth, f64::min);
            spec.deck_depth = room.max(THINNEST);
            out.push((span, spec));
        }
    }
    out
}

/// Takes the abutments away from the ends of the bridges that are not on the ground:
/// there the bridge goes on on the next road.
fn land_on_the_ground(map: &mut Map) {
    let Some(tin) = (map.tin_surfaces.iter().next()).map(|surface| surface.tin.clone()) else {
        return;
    };
    let land = tin.locator();
    let ids: Vec<StructureId> = map.structures.iter().map(|it| it.id.clone()).collect();
    for id in ids {
        let Some(structure) = map.structures.get_mut(&id) else {
            continue;
        };
        if let StructureKind::Bridge(bridge) = &mut structure.kind {
            bridge.supports.retain(|support| {
                support.kind == SupportKind::Pier || lands(support.footprint.points(), &land)
            });
        }
    }
}

fn lands(foot: &[Point3], land: &TinLocator<'_>) -> bool {
    let all: Vec<f64> = (foot.iter())
        .filter_map(|at| Some(at.z - land.height_at(at.x, at.y)?))
        .collect();
    all.iter().all(|over| *over < LANDS)
}
