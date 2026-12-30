//! The hairline gaps a document leaves between what it links, closed.
//!
//! A document from another tool can link two roads, or two lanes, whose ends miss
//! each other by a rounding error: CARLA's maps store a road's start in single
//! precision, so a road can begin a millimetre and a half from the end of the road
//! it continues. Validation calls that a gap, and rightly — a Lanelet2 map expresses
//! continuity through shared points, so lanes a millimetre apart are two lanes that
//! do not meet. But the document plainly means them to meet, so a gap of up to
//! [`SNAP_TOLERANCE`] is closed the way the reader closes one between two pieces of
//! one road, and reported. A wider gap is left for validation to find: that is not
//! rounding.
//!
//! Two things are moved, at two moments:
//!
//! - before the roads are laid out, a road whose end is linked to another road is
//!   moved, whole, onto that road's end ([`closing_shifts`]). Whole, so that nothing
//!   along it changes shape — which is only possible if its other end is not linked
//!   to a road as well, since that end would open the same gap again. The lanes are
//!   then laid out where the road now is, and meet the neighbour's.
//! - after the movements are read, a lane that still misses the lane it continues
//!   has its end moved onto that lane's ([`close_lane_gaps`]) — the lane of a
//!   junction's connecting road where there is one, since that road is there only to
//!   join the two, and otherwise the lane entered. The lanes beside it that share the
//!   moved edge move with it, so the cross-section stays one.

use std::collections::{HashMap, HashSet};

use opendrive::core::OpenDrive;

use roadgen_core::geometry::{Curve3, Point3, Polyline3, SamplingConfig, Vector3};
use roadgen_core::id::{LaneId, RoadId};
use roadgen_core::map::{Lane, Map, Road};
use roadgen_core::topology::{Direction, LaneEnd, RoadEnd, RoadEndpoint, RoadLink, RoadLinkTarget};
use roadgen_core::validation::{self, RoadLinkGaps, ValidationConfig};

use super::geometry::{self, SNAP_TOLERANCE};
use super::{links, Approximations, Names};
use crate::error::ImportError;

/// Gaps narrower than this are left alone, metres: they are the arithmetic's, not
/// the document's, and moving anything over them would only disturb a document
/// whose ends already meet.
const NEGLIGIBLE: f64 = 1e-6;

/// How far each road that misses the road it is linked to is moved. A road that is
/// not moved is not listed.
pub fn closing_shifts(
    document: &OpenDrive,
    names: &Names,
    config: SamplingConfig,
    approximations: &mut Approximations,
) -> Result<HashMap<RoadId, Vector3>, ImportError> {
    // What the roads say, read once here only to find their ends: anything this
    // reading would report, the real one reports again.
    let mut scratch = Approximations::default();
    let mut ends: HashMap<RoadId, (Point3, Point3)> = HashMap::new();
    let mut links: HashMap<RoadId, RoadLink> = HashMap::new();
    for road in &document.road {
        // A junction's connecting road is not one of these: its reference line need
        // not meet the road it joins at all — validation compares its lanes, not its
        // line — so its lanes are what is closed.
        if !matches!(road.junction.trim(), "" | "-1") {
            continue;
        }
        let line = geometry::reference_line(road, Vector3::ZERO, config, &mut scratch)?;
        let id = RoadId::new(&road.id);
        ends.insert(id.clone(), (line.start_point(), line.end_point()));
        links.insert(id, links::road_link(road, names, &mut scratch)?);
    }
    let end_of = |(road, end): (&RoadId, RoadEnd)| {
        let (start, finish) = ends[road];
        match end {
            RoadEnd::Start => start,
            RoadEnd::End => finish,
        }
    };
    // A road can be moved whole only if nothing but this one link holds it in
    // place: its other end meets no road.
    let movable = |(road, end): (&RoadId, RoadEnd)| {
        !matches!(
            links[road].at(end.opposite()),
            Some(RoadLinkTarget::Road(_))
        )
    };

    let mut shifts = HashMap::new();
    let mut seen = HashSet::new();
    let (mut moved, mut widest) = (0, 0.0_f64);
    for road in &document.road {
        let id = &names.roads[&road.id];
        if !links.contains_key(id) {
            continue;
        }
        for end in [RoadEnd::Start, RoadEnd::End] {
            let Some(RoadLinkTarget::Road(other)) = links[id].at(end) else {
                continue;
            };
            let here = (id, end);
            let there = (&other.road, other.end);
            let pair = {
                let (a, b) = (
                    (here.0.as_str(), here.1.as_str()),
                    (there.0.as_str(), there.1.as_str()),
                );
                if a < b {
                    (a, b)
                } else {
                    (b, a)
                }
            };
            if !ends.contains_key(there.0) || !seen.insert(pair) {
                continue;
            }
            let gap = end_of(here).distance_to(end_of(there));
            if gap <= NEGLIGIBLE || gap > SNAP_TOLERANCE {
                continue;
            }
            // The road the link continues into moves onto the one it continues
            // from: the one whose start this is, if either can.
            let order = if here.1 == RoadEnd::Start {
                [(here, there), (there, here)]
            } else {
                [(there, here), (here, there)]
            };
            let Some((mover, anchor)) = order
                .into_iter()
                .find(|(mover, _)| movable(*mover) && !shifts.contains_key(mover.0))
            else {
                continue;
            };
            shifts.insert(mover.0.clone(), end_of(anchor) - end_of(mover));
            moved += 1;
            widest = widest.max(gap);
        }
    }
    if moved > 0 {
        approximations.note(format!(
            "{moved} roads end up to {widest:.4} m from the road they are linked to, and are \
             moved, whole, to meet it"
        ));
    }
    Ok(shifts)
}

/// Moves the end of every lane that misses the lane it continues by no more than
/// [`SNAP_TOLERANCE`] onto that lane's.
pub fn close_lane_gaps(map: &mut Map, approximations: &mut Approximations) {
    let config = map.metadata.sampling;
    let connections: Vec<_> = map.connections.iter().cloned().collect();
    let (mut closed, mut widest) = (0, 0.0_f64);
    for connection in connections {
        let (Some(from), Some(to)) = (
            map.lanes.get(&connection.from.lane),
            map.lanes.get(&connection.to.lane),
        ) else {
            continue;
        };
        let on_connector = |lane: &roadgen_core::map::Lane| {
            map.roads
                .get(&lane.road)
                .is_some_and(|road| road.is_connector())
        };
        let ((mover, mover_end), (anchor, anchor_end)) = if on_connector(from) && !on_connector(to)
        {
            ((from, connection.from.end), (to, connection.to.end))
        } else {
            ((to, connection.to.end), (from, connection.from.end))
        };
        // The two lanes' edges on the same side of travel meet; for a lane that
        // runs against its road, the side of travel is the road's other side.
        let moves: Vec<(i32, Vector3)> = [true, false]
            .into_iter()
            .map(|travel_left| {
                let (rank, here) = edge(mover, travel_left, mover_end);
                let (_, there) = edge(anchor, travel_left, anchor_end);
                (rank, there - here)
            })
            .collect();
        let gap = moves
            .iter()
            .map(|(_, delta)| delta.norm())
            .fold(0.0_f64, f64::max);
        if gap <= NEGLIGIBLE || gap > SNAP_TOLERANCE {
            continue;
        }
        let (road, section) = (mover.road.clone(), mover.section);
        let Some(lanes) = map.roads.get(&road).map(|road| road.lanes.clone()) else {
            continue;
        };
        let mut moved = false;
        for lane in lanes {
            let Some(lane) = map.lanes.get_mut(&lane) else {
                continue;
            };
            if lane.section != section {
                continue;
            }
            for &(rank, delta) in &moves {
                if lane.left_edge == rank {
                    moved |= nudge(&mut lane.left_boundary, mover_end, delta, config);
                    nudge(&mut lane.centerline, mover_end, delta * 0.5, config);
                }
                if lane.right_edge == rank {
                    moved |= nudge(&mut lane.right_boundary, mover_end, delta, config);
                    nudge(&mut lane.centerline, mover_end, delta * 0.5, config);
                }
            }
        }
        if moved {
            closed += 1;
            widest = widest.max(gap);
        }
    }
    if closed > 0 {
        approximations.note(format!(
            "{closed} lane connections join lane ends up to {widest:.4} m apart, and the end \
             of one lane of each is moved to meet the other's"
        ));
    }
}

/// The cross-section edge on one side of a lane's travel, and where it is at `end`.
fn edge(lane: &roadgen_core::map::Lane, travel_left: bool, end: LaneEnd) -> (i32, Point3) {
    let left = travel_left == (lane.direction == Direction::Forward);
    let (rank, curve) = if left {
        (lane.left_edge, &lane.left_boundary)
    } else {
        (lane.right_edge, &lane.right_boundary)
    };
    let point = match end {
        LaneEnd::Start => curve.start_point(),
        LaneEnd::End => curve.end_point(),
    };
    (rank, point)
}

/// Moves one end of a lane's line by `delta`. Says whether it could: a line
/// whose end would land on its neighbouring vertex is left as it is.
fn nudge(curve: &mut Curve3, end: LaneEnd, delta: Vector3, config: SamplingConfig) -> bool {
    let Ok(polyline) = curve.to_polyline(config) else {
        return false;
    };
    let mut points = polyline.points().to_vec();
    let index = match end {
        LaneEnd::Start => 0,
        LaneEnd::End => points.len() - 1,
    };
    points[index] = points[index] + delta;
    match Polyline3::new(points) {
        Ok(moved) if moved.len() == polyline.len() => {
            *curve = Curve3::Polyline(moved);
            true
        }
        _ => false,
    }
}

/// Writes the other half of every road link the document states from one side only,
/// where the neighbour's end says nothing and the two roads meet.
///
/// A neighbour whose end already names something else has no room for it: that link
/// stays one-way, and [`drop_unmet`] looks at it.
pub fn complete_links(map: &mut Map, approximations: &mut Approximations) {
    let config = ValidationConfig::imported();
    let gaps = RoadLinkGaps::new(map, config);
    let mut missing: Vec<(RoadEndpoint, RoadLinkTarget)> = Vec::new();
    for (road, end, neighbour, there) in road_links(map) {
        let meets = || {
            gaps.between(road, end)
                .is_some_and(|gap| gap <= config.position_tolerance)
        };
        if neighbour.link.at(there).is_some() || !meets() {
            continue;
        }
        // A road that runs into a junction's connecting road runs into the junction.
        let back = match &road.junction {
            Some(junction) if !neighbour.is_connector() => {
                RoadLinkTarget::Junction(junction.clone())
            }
            _ => RoadLinkTarget::Road(RoadEndpoint::new(road.id.clone(), end)),
        };
        missing.push((RoadEndpoint::new(neighbour.id.clone(), there), back));
    }
    for (at, back) in missing {
        let Some(road) = map.roads.get_mut(&at.road) else {
            continue;
        };
        // Several roads can name the same silent end; it can name one of them.
        if road.link.at(at.end).is_none() {
            road.link.set(at.end, back);
            approximations.count(
                "{n} road ends are linked to by a road that meets them and do not link back; \
                 the link is read as running both ways",
            );
        }
    }
}

/// Every link from a road to a road there is: the road, its end, the neighbour and the
/// neighbour's end.
fn road_links(map: &Map) -> impl Iterator<Item = (&Road, RoadEnd, &Road, RoadEnd)> {
    map.roads.iter().flat_map(move |road| {
        [RoadEnd::Start, RoadEnd::End]
            .into_iter()
            .filter_map(move |end| match road.link.at(end) {
                Some(RoadLinkTarget::Road(other)) => {
                    Some((road, end, map.roads.get(&other.road)?, other.end))
                }
                _ => None,
            })
    })
}

/// Drops every movement whose lane ends still do not meet, and every road link
/// whose roads do not, once the hairline gaps are closed: what is left is a map
/// [`ValidationConfig::imported`] accepts, measured as validation measures it.
///
/// A document can link lanes that plainly do not continue into each other: a
/// pavement twenty metres wide linked to one of two, a shoulder that jumps sideways
/// between two lane sections, a driving lane that keeps its full width to the
/// section's end and is linked to the lane beside it — a merge with no taper. The
/// link says where the lane goes; the geometry says it cannot get there. Validation
/// would refuse the whole map for it, so the link is dropped instead, the lane ends
/// where the document draws it ending, and each is noted with the lanes and the gap.
pub fn drop_unmet(
    map: &mut Map,
    lanes: &HashMap<(RoadId, usize, i64), LaneId>,
    approximations: &mut Approximations,
) {
    let config = ValidationConfig::imported();
    let tolerance = config.position_tolerance;

    // Which lane of the document each IR lane is, built only once a link is dropped.
    let mut names: Option<HashMap<&LaneId, (&RoadId, usize, i64)>> = None;
    let mut describe = |lane: &Lane| {
        let names = names.get_or_insert_with(|| {
            lanes
                .iter()
                .map(|((road, section, number), lane)| (lane, (road, *section, *number)))
                .collect()
        });
        match names.get(&lane.id) {
            Some((road, section, number)) => format!(
                "{} lane {number} of section {section} of road {}",
                lane.lane_type.as_str(),
                road.local_name()
            ),
            None => format!("{} lane {}", lane.lane_type.as_str(), lane.id),
        }
    };
    let ir_lanes = &map.lanes;
    map.connections.retain(|connection| {
        let (Some(from), Some(to)) = (
            ir_lanes.get(&connection.from.lane),
            ir_lanes.get(&connection.to.lane),
        ) else {
            return true;
        };
        let (centres, boundaries) =
            validation::connection_gap(from, connection.from.end, to, connection.to.end);
        let gap = centres.max(boundaries);
        if gap <= tolerance {
            return true;
        }
        let within = connection
            .junction
            .as_ref()
            .map(|junction| format!(" in junction {}", junction.local_name()))
            .unwrap_or_default();
        let linked = format!(
            "{} is linked to {}{within}, but their ends are {gap:.3} m apart",
            describe(from),
            describe(to)
        );
        let note = if from.lane_type.is_drivable() && to.lane_type.is_drivable() {
            format!(
                "{linked}: the lane does not narrow into the one it is linked to, so the link \
                 is dropped and the lane ends there"
            )
        } else {
            let idle = if from.lane_type.is_drivable() {
                to
            } else {
                from
            };
            format!(
                "{linked}, so the link is dropped: no traffic follows a {} lane",
                idle.lane_type.as_str()
            )
        };
        approximations.note(note);
        false
    });

    // A road link whose roads meet neither by their centre lanes nor by any lanes
    // is one whose every movement has just been dropped, or never was. Each link is
    // looked at from one of its ends.
    let gaps = RoadLinkGaps::new(map, config);
    let mut seen = HashSet::new();
    let mut unlinked = Vec::new();
    for (road, end, neighbour, there) in road_links(map) {
        if seen.contains(&(&neighbour.id, there, &road.id, end)) {
            continue;
        }
        seen.insert((&road.id, end, &neighbour.id, there));
        let mutual = validation::links_back(road, end, neighbour, there);
        // Nothing but where the roads are speaks for a link only one of them makes,
        // so there a connecting road is held to it too.
        let gap = if mutual {
            gaps.gap(road, end)
        } else {
            gaps.between(road, end)
        };
        let Some(gap) = gap else {
            continue;
        };
        if gap <= tolerance {
            if !mutual {
                approximations.count(
                    "{n} roads are linked to a road end that meets them and names another; \
                     each link is kept, one way",
                );
            }
            continue;
        }
        approximations.note(format!(
            "the {} of road {} is linked to the {} of road {}, but neither their reference \
             lines nor their lanes meet there: {gap:.3} m apart, so the link is dropped",
            end.as_str(),
            road.id.local_name(),
            there.as_str(),
            neighbour.id.local_name()
        ));
        unlinked.push((road.id.clone(), end));
        if mutual {
            unlinked.push((neighbour.id.clone(), there));
        }
    }
    for (road, end) in unlinked {
        if let Some(road) = map.roads.get_mut(&road) {
            road.link.clear(end);
        }
    }
}
