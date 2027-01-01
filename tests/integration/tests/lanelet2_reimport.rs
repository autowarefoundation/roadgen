//! Out and back through Lanelet2: a map written as lanelets and read again has to
//! have a lane where every lanelet was, joined to the same ones. The roads and the
//! junctions are the reader's own, so they are not compared; what is asked of them
//! is that they validate, and that the OpenDRIVE written from them holds together.

use std::collections::{BTreeSet, HashMap};

use roadgen_core::geometry::{Polyline3, Vector3};
use roadgen_core::id::ObjectId;
use roadgen_core::map::{Map, TrafficHandedness};
use roadgen_core::prelude::*;
use roadgen_core::semantics::{LaneType, LightColor, ObjectGeometry, TrafficRule};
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

/// The lights' and the right-of-way rules of a map, by the lanelets they name.
fn rules(map: &Map, lanes: &HashMap<String, LaneId>) -> BTreeSet<String> {
    let named: HashMap<&LaneId, &String> = lanes.iter().map(|(name, lane)| (lane, name)).collect();
    let names = |lanes: &[LaneId]| -> BTreeSet<&String> {
        lanes
            .iter()
            .filter_map(|lane| named.get(lane).copied())
            .collect()
    };
    let across = |line: &ObjectId| names(&map.objects.get(line).unwrap().lanes);
    map.rules
        .iter()
        .filter_map(|rule| match rule {
            TrafficRule::TrafficLight {
                lights,
                stop_lines,
                lanes,
            } => Some(format!(
                "{} lights over {:?} at {:?}",
                lights.len(),
                names(lanes),
                stop_lines.iter().map(across).collect::<Vec<_>>()
            )),
            TrafficRule::RightOfWay {
                right_of_way,
                yielding,
                stop_line,
            } => Some(format!(
                "{:?} before {:?} at {:?}",
                names(right_of_way),
                names(yielding),
                stop_line.iter().map(across).collect::<Vec<_>>()
            )),
            TrafficRule::SpeedLimit { .. } => None,
        })
        .collect()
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
        assert_eq!(
            rules(&original, &before),
            rules(&map, &after),
            "{name}: rules"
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
    drawn_at(lanelets, |_, _| None)
}

/// [`drawn`], each node at the height `height` gives it (its `ele`), if any.
fn drawn_at(lanelets: &[(Bound, Bound, &str)], height: impl Fn(f64, f64) -> Option<f64>) -> String {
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
        let ele = height(*x, *y).map_or(String::new(), |z| format!("<tag k='ele' v='{z:.4}'/>"));
        xml += &format!(
            "<node id='{}' lat='{lat:.11}' lon='{lon:.11}'>{ele}</node>",
            index + 1
        );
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

/// The highest a lane's edge may stand from where its lanelet's bound was, metres.
const HEIGHT_TOLERANCE: f64 = 0.03;

#[test]
fn a_bank_that_steepens_across_the_road_keeps_every_lane_at_its_height() {
    // Three lanes northbound, banked 0° at the west edge and about 32° at the
    // east: no plane through the road's outer edges holds the two inside ones.
    let height = |x: f64| 0.03 * x * x;
    let bound = |x: f64| -> Vec<(f64, f64)> { (0..=12).map(|k| (x, 5.0 * k as f64)).collect() };
    let edges = [0.0, 3.5, 7.0, 10.5].map(bound);
    let xml = drawn_at(
        &[
            (&edges[0], &edges[1], ""),
            (&edges[1], &edges[2], ""),
            (&edges[2], &edges[3], ""),
        ],
        |x, _| Some(height(x)),
    );
    let map = check_sound("banked across", &read(&xml, None));
    let from_opendrive = roadgen_opendrive::from_xml(&roadgen_opendrive::to_xml(&map).unwrap())
        .unwrap()
        .map
        .validate()
        .unwrap();
    for (name, map) in [("read", &map), ("from its OpenDRIVE", &from_opendrive)] {
        let config = SamplingConfig::default();
        let points: Vec<Point3> = map
            .lanes
            .iter()
            .flat_map(|lane| {
                let travel = lane.travel_geometry(config).unwrap();
                [travel.left, travel.right]
                    .into_iter()
                    .flat_map(|line| line.to_polyline(config).unwrap().points().to_vec())
            })
            .collect();
        // The west edge is where x and the height are both zero.
        let west = points.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let floor = points
            .iter()
            .filter(|p| (p.x - west).abs() < 1e-3)
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
        for point in points {
            let off = point.z - floor - height(point.x - west);
            assert!(
                off.abs() < HEIGHT_TOLERANCE,
                "{name}: {off:+.3} m off at x {:.2}",
                point.x - west
            );
        }
    }
}

/// Every point of every lane of `map`, as it is drawn, is at `height` of its `x`
/// (about the map's west edge, where the height is `height(0)`), and
/// `from_opendrive` is too.
fn every_lane_at(name: &str, map: &ValidatedMap, height: impl Fn(f64) -> f64) {
    let from_opendrive = roadgen_opendrive::from_xml(&roadgen_opendrive::to_xml(map).unwrap())
        .unwrap()
        .map
        .validate()
        .unwrap();
    for (name, map) in [
        (name.to_owned(), map),
        (format!("{name} from its OpenDRIVE"), &from_opendrive),
    ] {
        let config = SamplingConfig::default();
        let points: Vec<Point3> = map
            .lanes
            .iter()
            .flat_map(|lane| {
                let travel = lane.travel_geometry(config).unwrap();
                [travel.left, travel.right]
                    .into_iter()
                    .flat_map(|line| line.to_polyline(config).unwrap().points().to_vec())
            })
            .collect();
        let west = points.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let floor = points
            .iter()
            .filter(|p| (p.x - west).abs() < 1e-3)
            .map(|p| p.z - height(0.0))
            .fold(f64::INFINITY, f64::min);
        for point in points {
            let off = point.z - floor - height(point.x - west);
            assert!(
                off.abs() < HEIGHT_TOLERANCE,
                "{name}: {off:+.3} m off at x {:.2}, y {:.2}",
                point.x - west,
                point.y
            );
        }
    }
}

#[test]
fn a_road_over_a_crest_keeps_its_lanes_on_its_plane() {
    // Three lanes, not banked, over a crest of some 300 m: the reference line
    // runs a little off the vertices, and no lane is lifted for it.
    let bound = |x: f64| -> Vec<(f64, f64)> { (0..=12).map(|k| (x, 5.0 * k as f64)).collect() };
    let edges = [0.0, 3.5, 7.0, 10.5].map(bound);
    let xml = drawn_at(
        &[
            (&edges[0], &edges[1], ""),
            (&edges[1], &edges[2], ""),
            (&edges[2], &edges[3], ""),
        ],
        |_, y| Some(-(y - 30.0).powi(2) / 600.0),
    );
    let map = check_sound("over a crest", &read(&xml, None));
    for lane in map.lanes.iter() {
        assert!(lane.height.is_flat(), "{} is lifted", lane.id);
    }
}

#[test]
#[ignore = "a junction whose cut climbs: each strip lifts the shared vertex along its own \
            plane's normal, which leans back with the climb, so they miss by the lift times the grade"]
fn a_lane_lifted_off_its_road_s_plane_goes_on_into_its_junction_without_a_step() {
    // The bank that steepens across the road, its steepest lane going on
    // straight ahead or off to the right through a junction, every node at
    // the bank's height: the connectors cut off the road's end are lifted as
    // their lane is.
    let height = |x: f64| 0.03 * x * x;
    let bound = |x: f64| -> Vec<(f64, f64)> { (0..=12).map(|k| (x, 5.0 * k as f64)).collect() };
    let edges = [0.0, 3.5, 7.0, 10.5].map(bound);
    let (a, b) = ((7.0, 60.0), (10.5, 60.0));
    let turn = |way: &str| format!("<tag k='turn_direction' v='{way}'/>");
    let xml = drawn_at(
        &[
            (&edges[0], &edges[1], ""),
            (&edges[1], &edges[2], ""),
            (&edges[2], &edges[3], ""),
            (&[a, (7.0, 80.0)], &[b, (10.5, 80.0)], &turn("straight")),
            (&[a, (9.0, 80.0)], &[b, (12.5, 80.0)], &turn("right")),
            (
                &[(7.0, 80.0), (7.0, 100.0)],
                &[(10.5, 80.0), (10.5, 100.0)],
                "",
            ),
            (
                &[(9.0, 80.0), (9.0, 100.0)],
                &[(12.5, 80.0), (12.5, 100.0)],
                "",
            ),
        ],
        |x, _| Some(height(x)),
    );
    let imported = read(&xml, None);
    let map = check_sound("into a junction", &imported);
    let lanes = lanes_of(&imported.trace);
    let movements = movements(&map, &lanes);
    for (from, to) in [(3, 4), (3, 5)] {
        let movement = (format!("lanelet:{from}"), format!("lanelet:{to}"));
        assert!(
            movements.contains(&movement),
            "{movement:?} dropped: {movements:?}"
        );
    }
    every_lane_at("into a junction", &map, height);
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

/// An approach that goes on left (lanelet 2) or straight ahead (3), a light with one
/// lamp across the junction for the left turn alone, its stop line two metres short
/// of the approach's end, and a crossing movement (5) that has right of way over it.
fn signalled() -> String {
    let element =
        |id: i32| format!("<member type='relation' ref='{id}' role='regulatory_element'/>");
    let turn = |way: &str| format!("<tag k='turn_direction' v='{way}'/>");
    let (a, b) = ((0.0, 0.0), (3.5, 0.0));
    let (c, d) = ((-20.0, 16.5), (-20.0, 20.0));
    let xml = drawn(&[
        (&[(0.0, -60.0), a], &[(3.5, -60.0), b], ""),
        (
            &[a, (-6.0, 13.0), c],
            &[b, (-4.0, 17.0), d],
            &(turn("left") + &element(50)),
        ),
        (&[a, (0.0, 30.0)], &[b, (3.5, 30.0)], &turn("straight")),
        (&[c, (-60.0, 16.5)], &[d, (-60.0, 20.0)], ""),
        (
            &[(20.0, 16.5), c],
            &[(20.0, 20.0), d],
            &(turn("straight") + &element(51)),
        ),
        (
            &[(60.0, 16.5), (20.0, 16.5)],
            &[(60.0, 20.0), (20.0, 20.0)],
            "",
        ),
        (&[(0.0, 30.0), (0.0, 60.0)], &[(3.5, 30.0), (3.5, 60.0)], ""),
    ]);
    let node = |id: i32, x: f64, y: f64, z: f64, tags: &str| {
        let (lat, lon) =
            ll2_projection::utmups::reverse(54, true, 500_000.0 + x, 3_900_000.0 + y).unwrap();
        format!(
            "<node id='{id}' lat='{lat:.11}' lon='{lon:.11}'><tag k='ele' v='{z}'/>{tags}</node>"
        )
    };
    let extra = node(901, 0.2, -2.0, 0.0, "")
        + &node(902, 3.3, -2.0, 0.0, "")
        + &node(903, 1.0, 24.0, 5.0, "")
        + &node(904, 2.2, 24.0, 5.0, "")
        + &node(
            905,
            1.6,
            24.0,
            5.2,
            "<tag k='color' v='green'/><tag k='arrow' v='left'/>",
        )
        + "<way id='801'><nd ref='901'/><nd ref='902'/><tag k='type' v='stop_line'/></way>\
           <way id='802'><nd ref='903'/><nd ref='904'/><tag k='type' v='traffic_light'/>\
           <tag k='height' v='0.45'/></way>\
           <way id='803'><nd ref='905'/><tag k='type' v='light_bulbs'/>\
           <tag k='traffic_light_id' v='802'/></way>\
           <relation id='50'><member type='way' ref='802' role='refers'/>\
           <member type='way' ref='801' role='ref_line'/>\
           <member type='way' ref='803' role='light_bulbs'/>\
           <tag k='type' v='regulatory_element'/><tag k='subtype' v='traffic_light'/></relation>\
           <relation id='51'><member type='relation' ref='5' role='right_of_way'/>\
           <member type='relation' ref='2' role='yield'/>\
           <tag k='type' v='regulatory_element'/><tag k='subtype' v='right_of_way'/></relation>";
    xml.replace("</osm>", &(extra + "</osm>"))
}

/// A light whose lanelets begin at its stop line with nothing leading into them,
/// as a map drawn with a gap before the line has it (two of them, so that one
/// carries the signal and the other a reference to it), and a road ahead of the
/// gap that the light does not govern.
fn signalled_past_a_gap() -> String {
    let element =
        |id: i32| format!("<member type='relation' ref='{id}' role='regulatory_element'/>");
    let turn = |way: &str| format!("<tag k='turn_direction' v='{way}'/>");
    let (a, b) = ((0.0, 4.0), (3.5, 4.0));
    let xml = drawn(&[
        (&[(0.0, -60.0), (0.0, 0.0)], &[(3.5, -60.0), (3.5, 0.0)], ""),
        (
            &[a, (0.0, 60.0)],
            &[b, (3.5, 60.0)],
            &(turn("straight") + &element(50)),
        ),
        (
            &[a, (14.0, 30.0), (60.0, 36.0)],
            &[b, (16.0, 27.0), (60.0, 32.5)],
            &(turn("right") + &element(50)),
        ),
    ]);
    let node = |id: i32, x: f64, y: f64, z: f64, tags: &str| {
        let (lat, lon) =
            ll2_projection::utmups::reverse(54, true, 500_000.0 + x, 3_900_000.0 + y).unwrap();
        format!(
            "<node id='{id}' lat='{lat:.11}' lon='{lon:.11}'><tag k='ele' v='{z}'/>{tags}</node>"
        )
    };
    let extra = node(901, 0.2, 4.0, 0.0, "")
        + &node(902, 3.3, 4.0, 0.0, "")
        + &node(903, 1.0, 24.0, 5.0, "")
        + &node(904, 2.2, 24.0, 5.0, "")
        + "<way id='801'><nd ref='901'/><nd ref='902'/><tag k='type' v='stop_line'/></way>\
           <way id='802'><nd ref='903'/><nd ref='904'/><tag k='type' v='traffic_light'/></way>\
           <relation id='50'><member type='way' ref='802' role='refers'/>\
           <member type='way' ref='801' role='ref_line'/>\
           <tag k='type' v='regulatory_element'/><tag k='subtype' v='traffic_light'/></relation>";
    xml.replace("</osm>", &(extra + "</osm>"))
}

#[test]
fn a_light_on_lanes_that_begin_at_its_line_stops_them_there_in_the_opendrive() {
    // CARLA stops a lane where the signal, or a reference to it, has its `s`.
    // The light's lanes begin at the line, so that is where each is stopped:
    // not where it leaves its road, beyond the junction.
    let map = check_sound("signalled_past_a_gap", &read(&signalled_past_a_gap(), None));
    let xml = roadgen_opendrive::to_xml(&map).unwrap();
    let mut stops = 0;
    for (length, orientation, s) in signal_stations(&xml) {
        let start = if orientation == "-" { length } else { 0.0 };
        assert!(
            (s - start).abs() < 1.0,
            "{orientation} {s} of {length}: {xml}"
        );
        stops += 1;
    }
    assert!(stops >= 2, "{xml}");
}

/// The road's length, the orientation and the `s` of every signal and signal
/// reference in `xml`.
fn signal_stations(xml: &str) -> Vec<(f64, String, f64)> {
    let attribute = |tag: &str, key: &str| -> Option<String> {
        let at = tag.find(&format!(" {key}=\""))? + key.len() + 3;
        Some(tag[at..at + tag[at..].find('"')?].to_owned())
    };
    let mut found = Vec::new();
    for (at, _) in xml.match_indices("<road ") {
        let road = &xml[at..at + xml[at..].find("</road>").unwrap()];
        let head = &road[..road.find('>').unwrap()];
        let length: f64 = attribute(head, "length").unwrap().parse().unwrap();
        for (at, _) in road.match_indices("<signal") {
            let tag = &road[at..at + road[at..].find('>').unwrap()];
            if !(tag.starts_with("<signal ") || tag.starts_with("<signalReference ")) {
                continue;
            }
            if let (Some(orientation), Some(s)) =
                (attribute(tag, "orientation"), attribute(tag, "s"))
            {
                found.push((length, orientation, s.parse().unwrap()));
            }
        }
    }
    found
}

/// A road (lanelet 1) that becomes a turn lane (2) thirty metres short of a
/// signalled junction, tagged with its turn as Autoware's maps tag one though it
/// is not in the intersection, and going on left (3) or straight ahead (4). The
/// light hangs on the left turn; its stop line is across the turn lane's end.
fn signalled_from_a_turn_lane() -> String {
    let element =
        |id: i32| format!("<member type='relation' ref='{id}' role='regulatory_element'/>");
    let turn = |way: &str| format!("<tag k='turn_direction' v='{way}'/>");
    let (a, b) = ((0.0, 0.0), (3.5, 0.0));
    let (c, d) = ((-20.0, 16.5), (-20.0, 20.0));
    let xml = drawn(&[
        (
            &[(0.0, -90.0), (0.0, -30.0)],
            &[(3.5, -90.0), (3.5, -30.0)],
            "",
        ),
        (&[(0.0, -30.0), a], &[(3.5, -30.0), b], &turn("left")),
        (
            &[a, (-6.0, 13.0), c],
            &[b, (-4.0, 17.0), d],
            &(turn("left") + &element(50)),
        ),
        (&[a, (0.0, 30.0)], &[b, (3.5, 30.0)], &turn("straight")),
        (&[c, (-60.0, 16.5)], &[d, (-60.0, 20.0)], ""),
        (&[(0.0, 30.0), (0.0, 60.0)], &[(3.5, 30.0), (3.5, 60.0)], ""),
    ]);
    let node = |id: i32, x: f64, y: f64, z: f64| {
        let (lat, lon) =
            ll2_projection::utmups::reverse(54, true, 500_000.0 + x, 3_900_000.0 + y).unwrap();
        format!("<node id='{id}' lat='{lat:.11}' lon='{lon:.11}'><tag k='ele' v='{z}'/></node>")
    };
    let extra = node(901, 0.2, -1.0, 0.0)
        + &node(902, 3.3, -1.0, 0.0)
        + &node(903, -8.0, 24.0, 5.0)
        + &node(904, -6.8, 24.0, 5.0)
        + "<way id='801'><nd ref='901'/><nd ref='902'/><tag k='type' v='stop_line'/></way>\
           <way id='802'><nd ref='903'/><nd ref='904'/><tag k='type' v='traffic_light'/></way>\
           <relation id='50'><member type='way' ref='802' role='refers'/>\
           <member type='way' ref='801' role='ref_line'/>\
           <tag k='type' v='regulatory_element'/><tag k='subtype' v='traffic_light'/></relation>";
    xml.replace("</osm>", &(extra + "</osm>"))
}

#[test]
fn a_light_beyond_a_turn_lane_stops_the_turn_lane_at_its_line() {
    // The turn lane is tagged with its turn but is a road's lane, not a movement
    // through the junction: it is where traffic stops, not the road before it.
    let imported = read(&signalled_from_a_turn_lane(), None);
    let map = check_sound("signalled_from_a_turn_lane", &imported);
    let lanes = lanes_of(&imported.trace);
    let turn_lane = &lanes["lanelet:2"];
    assert!(!map.is_connector_lane(turn_lane));
    let [TrafficRule::TrafficLight {
        lights,
        stop_lines,
        lanes: governed,
    }] = &map.rules[..]
    else {
        panic!("{:?}", map.rules);
    };
    let light = map.objects.get(&lights[0]).unwrap();
    assert_eq!(&light.lanes, std::slice::from_ref(turn_lane));
    let line = map.objects.get(&stop_lines[0]).unwrap();
    assert_eq!(&line.lanes, std::slice::from_ref(turn_lane));
    // The left turn out of the turn lane, and nothing of the road before it.
    let [through] = &governed[..] else {
        panic!("{governed:?}");
    };
    assert!(map.is_connector_lane(through));
    assert!(map.predecessors(through).contains(turn_lane));

    // In the OpenDRIVE the turn lane's road, some thirty metres long, holds the
    // light at its end; the sixty-metre road before it holds nothing.
    let xml = roadgen_opendrive::to_xml(&map).unwrap();
    let stations = signal_stations(&xml);
    assert!(!stations.is_empty(), "{xml}");
    for (length, orientation, s) in stations {
        assert!((length - 30.0).abs() < 2.0, "{length}: {xml}");
        let end = if orientation == "-" { 0.0 } else { length };
        assert!(
            (s - end).abs() < 2.0,
            "{orientation} {s} of {length}: {xml}"
        );
    }
}

#[test]
fn a_light_for_one_movement_is_a_rule_about_that_movement() {
    let imported = read(&signalled(), None);
    let map = check_sound("signalled", &imported);
    let lanes = lanes_of(&imported.trace);
    let approach = &lanes["lanelet:1"];
    let [TrafficRule::TrafficLight {
        lights,
        stop_lines,
        lanes: governed,
    }, TrafficRule::RightOfWay {
        right_of_way,
        yielding,
        stop_line: None,
    }] = &map.rules[..]
    else {
        panic!("{:?}", map.rules);
    };

    let light = map.objects.get(&lights[0]).unwrap();
    assert_eq!(&light.lanes, std::slice::from_ref(approach));
    let head = light.kind.light_head().unwrap();
    assert_eq!(head.height, Some(0.45));
    assert_eq!(head.bulbs.len(), 1);
    assert_eq!(head.bulbs[0].color, LightColor::Green);
    let line = map.objects.get(&stop_lines[0]).unwrap();
    assert_eq!(&line.lanes, std::slice::from_ref(approach));

    // The left turn and not the way straight ahead.
    let [through] = &governed[..] else {
        panic!("{governed:?}");
    };
    assert!(map.is_connector_lane(through));
    let left = &lanes["lanelet:2"];
    assert!(through == left || map.successors(through).contains(left));
    assert!(right_of_way.contains(&lanes["lanelet:5"]));
    assert!(yielding.contains(left));
}

#[test]
fn a_light_across_the_junction_is_where_it_stands_in_the_opendrive_too() {
    let map = check_sound("signalled", &read(&signalled(), None));
    let xml = roadgen_opendrive::to_xml(&map).unwrap();
    assert!(xml.contains("<positionInertial"), "{xml}");
    assert!(xml.contains("<priority"), "{xml}");
    let back = roadgen_opendrive::from_xml(&xml).unwrap().map;
    let bar = |map: &Map| {
        let light = map
            .objects
            .iter()
            .find(|object| object.kind.is_traffic_light())
            .unwrap();
        let ObjectGeometry::Line(bar) = &light.geometry else {
            panic!("{light:?}");
        };
        [bar.start_point(), bar.end_point()]
    };
    for (here, there) in bar(&map).into_iter().zip(bar(back.as_map())) {
        assert!(here.distance_to(there) < 0.02, "{here:?} {there:?}");
    }
}

#[test]
fn a_light_over_two_roads_is_referred_to_by_the_second() {
    let mut map = scenarios::controlled_crossroads().into_map();
    let light = map
        .objects
        .iter()
        .find(|object| object.kind.is_traffic_light())
        .unwrap()
        .clone();
    let other = map
        .lanes
        .iter()
        .find(|lane| {
            lane.road != map.lanes.get(&light.lanes[0]).unwrap().road
                && lane.direction == Direction::Forward
                && !map.is_connector_lane(&lane.id)
        })
        .unwrap()
        .id
        .clone();
    map.objects
        .get_mut(&light.id)
        .unwrap()
        .lanes
        .push(other.clone());
    let map = UnvalidatedMap::from_map(map).validate().unwrap();
    let xml = roadgen_opendrive::to_xml(&map).unwrap();
    assert_eq!(xml.matches("<signalReference").count(), 1);
    let back = roadgen_opendrive::from_xml(&xml).unwrap().map;
    let read = back
        .as_map()
        .objects
        .iter()
        .find(|object| object.kind.is_traffic_light())
        .unwrap();
    assert_eq!(read.lanes.len(), 2);
}

#[test]
fn a_document_with_no_lane_in_it_is_refused() {
    let read = |xml: &str| from_osm_xml(xml, &ReadOptions::default()).unwrap_err();
    assert_eq!(read("<osm version='0.6'></osm>"), ImportError::Empty);
}
