//! A road on private land: `location=private` on its lanelets, a `<userData>` on its
//! OpenDRIVE road, and a flag that comes back from either file and from the IR's own.

use std::collections::BTreeMap;

use roadgen_core::prelude::*;
use roadgen_integration_tests::scenarios;

/// A driveway meeting a public street, joined both ways through a junction.
fn driveway(private: bool) -> ValidatedMap {
    let mut builder = MapBuilder::new(scenarios::metadata("driveway"));
    let drive = builder
        .add_road(
            RoadSpec::line(
                Point3::new(-60.0, 0.0, 0.0),
                Point3::new(-10.0, 0.0, 0.0),
                scenarios::two_way(),
            )
            .unwrap()
            .with_name("drive")
            .with_private(private),
        )
        .unwrap();
    let street = builder
        .add_road(
            RoadSpec::line(
                Point3::new(10.0, 0.0, 0.0),
                Point3::new(60.0, 0.0, 0.0),
                scenarios::two_way(),
            )
            .unwrap()
            .with_name("street"),
        )
        .unwrap();
    let junction = builder.add_junction(Some("mouth"));
    builder
        .connect_lanes(
            &LaneRef::new(drive.clone(), 0),
            &LaneRef::new(street.clone(), 0),
            Some(&junction),
        )
        .unwrap();
    builder
        .connect_lanes(
            &LaneRef::new(street, 1),
            &LaneRef::new(drive, 1),
            Some(&junction),
        )
        .unwrap();
    builder.finish().unwrap().validate().unwrap()
}

/// How many lanelets there are of each `location`, those through a junction apart.
fn locations(xml: &str) -> BTreeMap<(String, bool), usize> {
    let mut found = BTreeMap::new();
    for relation in xml.split("<relation").skip(1) {
        let value = |key: &str| {
            let (_, rest) = relation.split_once(&format!("k=\"{key}\" v=\""))?;
            Some(rest.split('"').next().unwrap().to_owned())
        };
        if value("type").as_deref() == Some("lanelet") {
            let through = value("turn_direction").is_some();
            *found
                .entry((value("location").unwrap(), through))
                .or_default() += 1;
        }
    }
    found
}

fn lanelet2(map: &ValidatedMap) -> String {
    roadgen_lanelet2::to_osm_xml(map).unwrap()
}

fn opendrive(map: &ValidatedMap) -> String {
    roadgen_opendrive::to_xml(map).unwrap()
}

fn expected() -> BTreeMap<(String, bool), usize> {
    BTreeMap::from([
        (("private".to_owned(), false), 2),
        (("urban".to_owned(), false), 2),
        // Out of the drive, and into it.
        (("private".to_owned(), true), 1),
        (("urban".to_owned(), true), 1),
    ])
}

#[test]
fn a_private_roads_lanelets_and_the_way_out_of_it_are_private() {
    assert_eq!(locations(&lanelet2(&driveway(true))), expected());
}

#[test]
fn the_lane_out_is_the_private_one() {
    let map = driveway(true);
    for road in map.roads.iter().filter(|road| road.is_connector()) {
        let Some(roadgen_core::topology::RoadLinkTarget::Road(from)) = &road.link.predecessor
        else {
            panic!("a connector leaves a road");
        };
        assert_eq!(road.private, map.road(&from.road).unwrap().private);
    }
}

#[test]
fn a_public_map_says_nothing_of_it() {
    let map = driveway(false);
    assert!(!lanelet2(&map).contains("private"));
    assert!(!opendrive(&map).contains("private"));
}

#[test]
fn it_survives_lanelet2() {
    let read = roadgen_lanelet2::read::from_osm_xml(
        &lanelet2(&driveway(true)),
        &roadgen_lanelet2::read::ReadOptions::default(),
    )
    .unwrap();
    let again = read.map.validate().unwrap();
    assert_eq!(locations(&lanelet2(&again)), expected());
}

#[test]
fn it_survives_opendrive() {
    let xml = opendrive(&driveway(true));
    assert_eq!(xml.matches("code=\"private\"").count(), 2);
    let read = roadgen_opendrive::read::from_xml(&xml).unwrap();
    let again = read.map.validate().unwrap();
    assert_eq!(locations(&lanelet2(&again)), expected());
}

#[test]
fn a_road_only_some_of_whose_lanelets_are_private_is_public_and_noted() {
    let xml = lanelet2(&driveway(true)).replacen("v=\"private\"", "v=\"urban\"", 1);
    let read =
        roadgen_lanelet2::read::from_osm_xml(&xml, &roadgen_lanelet2::read::ReadOptions::default())
            .unwrap();
    assert!(
        read.approximations
            .iter()
            .any(|note| note.contains("location=private")),
        "{:#?}",
        read.approximations
    );
}

#[test]
fn it_survives_the_irs_own_document() {
    let map = driveway(true);
    let read = roadgen_proto::from_bytes(&roadgen_proto::to_bytes(&map).unwrap()).unwrap();
    assert!(read.validate().unwrap().as_map() == map.as_map());
}
