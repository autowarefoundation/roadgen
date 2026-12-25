//! Out and back through Lanelet2: a map written as lanelets and read again has to
//! have a lane where every lanelet was, joined to the same ones. The roads and the
//! junctions are the reader's own, so they are not compared; what is asked of them
//! is that they validate, and that the OpenDRIVE written from them holds together.

use std::collections::{BTreeSet, HashMap};

use roadgen_core::geometry::{Polyline3, Vector3};
use roadgen_core::map::{Map, TrafficHandedness};
use roadgen_core::prelude::*;
use roadgen_core::semantics::LaneType;
use roadgen_core::topology::RoadLinkTarget;
use roadgen_core::trace::{IrRef, Relation, Trace};
use roadgen_integration_tests::scenarios;
use roadgen_lanelet2::read::{from_osm_xml, ImportError, Imported, ReadOptions};

/// How far a boundary may stand from where the lanelet's was, metres.
const TOLERANCE: f64 = 0.05;

fn scenarios() -> Vec<(&'static str, ValidatedMap)> {
    vec![
        ("straight", scenarios::straight_road()),
        ("bidirectional", scenarios::bidirectional_road()),
        ("multi_lane", scenarios::multi_lane_road()),
        ("two_roads_joined", scenarios::two_roads_joined()),
        ("two_roads_in_line", scenarios::two_roads_in_line()),
        ("split", scenarios::split()),
        ("merge", scenarios::merge()),
        ("crossroads", scenarios::crossroads()),
        ("graded", scenarios::graded_road()),
        ("bent_polyline", scenarios::bent_polyline()),
        ("spiral", scenarios::spiral_transition_road()),
        ("banked", scenarios::banked_curve()),
        ("lane_drop", scenarios::lane_drop()),
        ("widening", scenarios::widening_road()),
        ("controlled", scenarios::controlled_crossroads()),
    ]
}

/// The map measured in UTM metres, as the reader measures one, so that the two
/// differ by a shift and nothing else.
fn in_utm(map: ValidatedMap) -> ValidatedMap {
    let mut map = map.into_map();
    map.metadata.projection = Projection::Utm;
    UnvalidatedMap::from_map(map).validate().unwrap()
}

fn read(xml: &str, handedness: Option<TrafficHandedness>) -> Imported {
    from_osm_xml(
        xml,
        &ReadOptions {
            handedness,
            ..ReadOptions::default()
        },
    )
    .unwrap()
}

/// The lane each lanelet is, by the lanelet's name in a trace.
fn lanes_of(trace: &Trace) -> HashMap<String, LaneId> {
    trace
        .links
        .iter()
        .filter(|link| link.relation == Relation::Exact && link.local.starts_with("lanelet:"))
        .filter_map(|link| match &link.ir {
            IrRef::Lane(lane) => Some((link.local.clone(), lane.clone())),
            _ => None,
        })
        .collect()
}

/// Which lanelet goes on into which, straight through the connecting roads the
/// reader made of a lanelet's end.
fn movements(map: &Map, lanes: &HashMap<String, LaneId>) -> BTreeSet<(String, String)> {
    let named: HashMap<&LaneId, &String> = lanes.iter().map(|(name, lane)| (lane, name)).collect();
    let mut found = BTreeSet::new();
    for connection in map.connections.iter() {
        let Some(from) = named.get(&connection.from.lane) else {
            continue;
        };
        match named.get(&connection.to.lane) {
            Some(to) => {
                found.insert(((*from).clone(), (*to).clone()));
            }
            None => {
                for onward in map.connections_from(&connection.to.lane) {
                    if let Some(to) = named.get(&onward.to.lane) {
                        found.insert(((*from).clone(), (*to).clone()));
                    }
                }
            }
        }
    }
    found
}

/// How far `point` is across from `line`, which goes on straight past its ends: a
/// road's end is square to it, so a vertex may move along the road to get there.
fn off(point: Point3, line: &Polyline3) -> f64 {
    let points = line.points();
    let last = points.len() - 2;
    points
        .windows(2)
        .enumerate()
        .map(|(index, pair)| {
            let (run, d) = (pair[1] - pair[0], point - pair[0]);
            let least = if index == 0 { f64::NEG_INFINITY } else { 0.0 };
            let most = if index == last { f64::INFINITY } else { 1.0 };
            let share = (d.dot(run) / run.dot(run)).clamp(least, most);
            (d - run * share).norm()
        })
        .fold(f64::INFINITY, f64::min)
}

/// What a reader of the OpenDRIVE has to be able to rely on.
fn check_sound(name: &str, imported: &Imported) -> ValidatedMap {
    let map = imported
        .map
        .clone()
        .validate()
        .unwrap_or_else(|error| panic!("{name}: {error}"));
    for road in map.roads.iter() {
        if let (Some(RoadLinkTarget::Junction(start)), Some(RoadLinkTarget::Junction(end))) =
            (&road.link.predecessor, &road.link.successor)
        {
            assert_ne!(
                start, end,
                "{name}: {} leaves the junction it enters",
                road.id
            );
        }
        if road.is_connector() {
            assert_eq!(road.lanes.len(), 1, "{name}: {}", road.id);
            for end in [&road.link.predecessor, &road.link.successor] {
                let Some(RoadLinkTarget::Road(other)) = end else {
                    panic!("{name}: connector {} joins no road at one end", road.id);
                };
                assert!(!map.road(&other.road).unwrap().is_connector(), "{name}");
            }
        }
    }
    assert_eq!(
        roadgen_opendrive::check(&map),
        Vec::<String>::new(),
        "{name}"
    );
    roadgen_opendrive::from_xml(&roadgen_opendrive::to_xml(&map).unwrap())
        .unwrap()
        .map
        .validate()
        .unwrap_or_else(|error| panic!("{name}, from its OpenDRIVE: {error}"));
    map
}

#[test]
fn every_lanelet_comes_back_as_a_lane_in_its_place_joined_to_the_same_ones() {
    for (name, original) in scenarios() {
        let original = in_utm(original);
        let (xml, written) = roadgen_lanelet2::to_osm_xml_traced(&original).unwrap();
        let imported = read(&xml, Some(original.metadata.handedness));
        let map = check_sound(name, &imported);

        let (before, after) = (lanes_of(&written), lanes_of(&imported.trace));
        let driven: BTreeSet<&String> = before
            .iter()
            .filter(|(_, lane)| original.lane(lane).unwrap().lane_type == LaneType::Driving)
            .map(|(lanelet, _)| lanelet)
            .collect();
        assert!(!driven.is_empty(), "{name}");
        assert_eq!(driven, after.keys().collect(), "{name}: lanelets");
        assert_eq!(
            movements(&original, &before),
            movements(&map, &after),
            "{name}"
        );

        // Each of the two maps counts its metres from an origin of its own.
        let utm = |origin: GeoOrigin| {
            let (_, _, x, y) =
                ll2_projection::utmups::forward(origin.latitude(), origin.longitude()).unwrap();
            Vector3::new(x, y, 0.0)
        };
        let shift = utm(map.metadata.origin) - utm(original.metadata.origin);
        for lanelet in driven {
            let config = SamplingConfig::default();
            let here = map.lane(&after[lanelet]).unwrap();
            let there = original.lane(&before[lanelet]).unwrap();
            assert_eq!(
                here.speed_limit.is_some(),
                there.speed_limit.is_some(),
                "{name}"
            );
            let (here, there) = (
                here.travel_geometry(config).unwrap(),
                there.travel_geometry(config).unwrap(),
            );
            for (side, read, drawn) in [
                ("left", &here.left, &there.left),
                ("right", &here.right, &there.right),
            ] {
                let drawn = drawn.to_polyline(config).unwrap();
                for &point in read.to_polyline(config).unwrap().points() {
                    let off = off(point + shift, &drawn);
                    assert!(
                        off < TOLERANCE,
                        "{name}: {lanelet} {side} is {off:.3} m off"
                    );
                }
            }
        }
    }
}

/// A bound, as metres east and north.
type Bound<'a> = &'a [(f64, f64)];

/// A Lanelet2 document drawn by hand: lanelets as `(left, right, tags)`, their
/// bounds as metres east and north. Points at the same place are one node, and a
/// bound given twice is one way, as a map editor would have it.
fn drawn(lanelets: &[(Bound, Bound, &str)]) -> String {
    let mut nodes: Vec<(f64, f64)> = Vec::new();
    let mut ways: Vec<Vec<usize>> = Vec::new();
    let mut relations = String::new();
    for (index, (left, right, tags)) in lanelets.iter().enumerate() {
        let mut members = String::new();
        for (role, line) in [("left", left), ("right", right)] {
            let way: Vec<usize> = line
                .iter()
                .map(|point| {
                    nodes
                        .iter()
                        .position(|node| node == point)
                        .unwrap_or_else(|| {
                            nodes.push(*point);
                            nodes.len() - 1
                        })
                })
                .collect();
            let at = ways
                .iter()
                .position(|held| *held == way)
                .unwrap_or_else(|| {
                    ways.push(way);
                    ways.len() - 1
                });
            members += &format!("<member type='way' ref='{}' role='{role}'/>", 1000 + at);
        }
        relations += &format!(
            "<relation id='{}'>{members}<tag k='type' v='lanelet'/>\
             <tag k='subtype' v='road'/>{tags}</relation>",
            index + 1
        );
    }
    let mut xml = String::from("<?xml version='1.0'?><osm version='0.6'>");
    for (index, (x, y)) in nodes.iter().enumerate() {
        // On the zone's central meridian, where grid north is true north.
        let (lat, lon) =
            ll2_projection::utmups::reverse(54, true, 500_000.0 + x, 3_900_000.0 + y).unwrap();
        xml += &format!("<node id='{}' lat='{lat:.11}' lon='{lon:.11}'/>", index + 1);
    }
    for (index, way) in ways.iter().enumerate() {
        let refs: String = way
            .iter()
            .map(|n| format!("<nd ref='{}'/>", n + 1))
            .collect();
        xml += &format!("<way id='{}'>{refs}</way>", 1000 + index);
    }
    xml + &relations + "</osm>"
}

#[test]
fn a_two_way_road_says_which_side_the_map_drives_on() {
    let (west, middle, east) = (
        [(0.0, 0.0), (0.0, 50.0)],
        [(3.5, 0.0), (3.5, 50.0)],
        [(7.0, 0.0), (7.0, 50.0)],
    );
    // Northbound in the west and southbound in the east is keeping left. The
    // southbound lane's bounds are drawn northwards: the roles decide, not the way.
    let xml = drawn(&[(&west, &middle, ""), (&east, &middle, "")]);
    let map = check_sound("two-way", &read(&xml, None));
    assert_eq!(map.metadata.handedness, TrafficHandedness::LeftHand);
    assert_eq!(map.roads.len(), 1);
    let ways: Vec<Direction> = map.lanes.iter().map(|lane| lane.direction).collect();
    assert_eq!(ways, [Direction::Forward, Direction::Backward]);
}

#[test]
fn a_lane_that_ends_askew_is_moved_along_the_road_and_not_across_it() {
    // The right bound of the first lanelet goes on ten metres past its left.
    let xml = drawn(&[
        (&[(0.0, 0.0), (0.0, 40.0)], &[(3.5, 0.0), (3.5, 50.0)], ""),
        (
            &[(0.0, 40.0), (0.0, 100.0)],
            &[(3.5, 50.0), (3.5, 100.0)],
            "",
        ),
    ]);
    let imported = read(&xml, None);
    assert!(imported
        .approximations
        .iter()
        .any(|note| note.contains("up to 5.00 m along the road")));
    let map = check_sound("askew", &imported);
    assert_eq!(map.connections.len(), 1);
    for lane in map.lanes.iter() {
        for (_, width) in lane.width.knots() {
            assert!((width.metres() - 3.5).abs() < 1e-3);
        }
    }
}

#[test]
fn a_lane_too_narrow_to_drive_is_read_as_a_shoulder() {
    let xml = drawn(&[
        (&[(0.0, 0.0), (0.0, 30.0)], &[(3.0, 0.0), (0.8, 30.0)], ""),
        (&[(0.0, 30.0), (0.0, 50.0)], &[(0.8, 30.0), (0.2, 50.0)], ""),
    ]);
    let imported = read(&xml, None);
    let map = check_sound("closing", &imported);
    let types: Vec<LaneType> = map.lanes.iter().map(|lane| lane.lane_type).collect();
    assert_eq!(types, [LaneType::Driving, LaneType::Shoulder]);
    assert!(imported
        .approximations
        .iter()
        .any(|n| n.contains("read as shoulders")));
}

#[test]
fn a_road_that_leaves_an_intersection_and_comes_back_ends_in_two_junctions() {
    // From the first lanelet either straight to the last through one `turn_direction`
    // lanelet, or round by the road between two others.
    let (a, b) = ((0.0, 20.0), (3.5, 20.0));
    let (c, d) = ((0.0, 80.0), (3.5, 80.0));
    let turn = "<tag k='turn_direction' v='straight'/>";
    let xml = drawn(&[
        (&[(0.0, 0.0), a], &[(3.5, 0.0), b], ""),
        (&[a, c], &[b, d], turn),
        (&[a, (6.0, 40.0)], &[b, (9.5, 40.0)], turn),
        (&[(6.0, 40.0), (6.0, 60.0)], &[(9.5, 40.0), (9.5, 60.0)], ""),
        (&[(6.0, 60.0), c], &[(9.5, 60.0), d], turn),
        (&[c, (0.0, 100.0)], &[d, (3.5, 100.0)], ""),
    ]);
    let imported = read(&xml, None);
    let map = check_sound("loop", &imported);
    let lanes = lanes_of(&imported.trace);
    let expected: BTreeSet<(String, String)> = [(1, 2), (1, 3), (2, 6), (3, 4), (4, 5), (5, 6)]
        .map(|(from, to)| (format!("lanelet:{from}"), format!("lanelet:{to}")))
        .into();
    assert_eq!(movements(&map, &lanes), expected);
}

#[test]
fn a_document_with_no_lane_in_it_is_refused() {
    let read = |xml: &str| from_osm_xml(xml, &ReadOptions::default()).unwrap_err();
    assert_eq!(read("<osm version='0.6'></osm>"), ImportError::Empty);
}
