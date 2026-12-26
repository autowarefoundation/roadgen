//! The IR written as Protocol Buffers and read back is the IR that was written:
//! every scenario map, the motorway with its bridges, tunnels, interchanges and
//! town, the mine with its terrain, and a map read from OpenDRIVE.
//!
//! "The same" is checked twice over: the maps compare equal field for field, and
//! the one read back exports to the same OpenDRIVE and Lanelet2 documents byte for
//! byte, which is what a caller who keeps the document to export later relies on.

use std::sync::LazyLock;

use roadgen_core::map::TrafficHandedness;
use roadgen_core::validation::{ValidatedMap, ValidationConfig};
use roadgen_integration_tests::{highway, mine, scenarios};
use roadgen_proto::{v1, WriteOptions};

/// The motorway, built once: it is the largest map in the suite, and two tests
/// read it.
static HIGHWAY: LazyLock<ValidatedMap> = LazyLock::new(highway::highway);

/// Writes `map` with and without curve samples, reads both back, and checks that
/// each is the map that was written.
fn round_trip(name: &str, map: &ValidatedMap) {
    let opendrive = roadgen_opendrive::to_xml(map).unwrap();
    let lanelet2 = roadgen_lanelet2::to_osm_xml(map).unwrap();
    for curve_samples in [true, false] {
        let options = WriteOptions { curve_samples };
        let bytes = roadgen_proto::to_bytes_with(map, &options)
            .unwrap_or_else(|error| panic!("{name}: the map should write: {error}"));
        let back = roadgen_proto::from_bytes(&bytes)
            .unwrap_or_else(|error| panic!("{name}: the document should read: {error}"))
            .validate()
            .unwrap_or_else(|error| panic!("{name}: what was read should validate: {error}"));
        assert!(
            back.as_map() == map.as_map(),
            "{name}: the map read back differs from the one written"
        );
        assert!(
            roadgen_opendrive::to_xml(&back).unwrap() == opendrive,
            "{name}: the OpenDRIVE export changed"
        );
        assert!(
            roadgen_lanelet2::to_osm_xml(&back).unwrap() == lanelet2,
            "{name}: the Lanelet2 export changed"
        );
    }
}

#[test]
fn every_scenario_comes_back_as_it_was_written() {
    let maps = [
        ("straight_road", scenarios::straight_road()),
        ("bidirectional_road", scenarios::bidirectional_road()),
        ("multi_lane_road", scenarios::multi_lane_road()),
        ("two_roads_joined", scenarios::two_roads_joined()),
        ("split", scenarios::split()),
        ("merge", scenarios::merge()),
        ("crossroads", scenarios::crossroads()),
        ("graded_road", scenarios::graded_road()),
        ("bent_polyline", scenarios::bent_polyline()),
        (
            "spiral_transition_road",
            scenarios::spiral_transition_road(),
        ),
        ("banked_curve", scenarios::banked_curve()),
        ("lane_drop", scenarios::lane_drop()),
        ("lane_type_change", scenarios::lane_type_change()),
        ("backward_lane_drop", scenarios::backward_lane_drop()),
        ("widening_road", scenarios::widening_road()),
        ("controlled_crossroads", scenarios::controlled_crossroads()),
        (
            "sidewalk_crossroads",
            scenarios::sidewalk_crossroads(TrafficHandedness::LeftHand),
        ),
        (
            "signalised_crosswalk_crossroads",
            scenarios::signalised_crosswalk_crossroads(TrafficHandedness::RightHand).0,
        ),
    ];
    for (name, map) in &maps {
        round_trip(name, map);
    }
}

#[test]
fn the_motorway_comes_back_with_its_structures_interchanges_and_town() {
    let map = &*HIGHWAY;
    // What makes this map the one to check: every kind of feature beside the
    // roads is in it.
    assert!(map.structures.iter().any(|s| s.kind.bridge().is_some()));
    assert!(map.structures.iter().any(|s| s.kind.tunnel().is_some()));
    assert!(!map.grade_separations.is_empty());
    assert!(!map.interchanges.is_empty());
    assert!(!map.buildings.is_empty());
    assert!(!map.land_covers.is_empty());
    round_trip("highway", map);
}

#[test]
fn the_mine_comes_back_with_its_terrain() {
    let map = mine::mine();
    assert!(!map.sites.is_empty());
    assert!(!map.tin_surfaces.is_empty());
    assert!(!map.tin_breaklines.is_empty());
    assert!(!map.land_covers.is_empty());
    round_trip("mine", &map);
}

#[test]
fn a_map_read_from_opendrive_comes_back_as_it_was_read() {
    let xml = roadgen_opendrive::to_xml(&scenarios::controlled_crossroads()).unwrap();
    let read = roadgen_opendrive::from_xml(&xml)
        .unwrap()
        .map
        .validate()
        .unwrap();
    round_trip("read", &read);
}

#[test]
fn a_map_read_from_a_file_is_validated_as_one_when_it_comes_back() {
    // A ramp climbing 15 % over a bridge: steeper than any road the builder makes,
    // which a file may draw, and a map read from one keeps.
    let xml = r#"<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="7" name="ramp" version="1.00" north="0" south="0" east="0" west="0"/>
  <road name="" length="100.0" id="1" junction="-1">
    <planView>
      <geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="100.0"><line/></geometry>
    </planView>
    <elevationProfile>
      <elevation s="0.0" a="0.0" b="0.15" c="0.0" d="0.0"/>
    </elevationProfile>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false">
            <width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/>
          </lane>
        </right>
      </laneSection>
    </lanes>
    <objects>
      <bridge s="20.0" length="60.0" id="b1" name="ramp" type="concrete"/>
    </objects>
  </road>
</OpenDRIVE>"#;
    let read = roadgen_opendrive::from_xml(xml).unwrap().map;
    assert!(read.as_map().metadata.imported);
    let strict = read
        .clone()
        .validate_with(ValidationConfig::default())
        .expect_err("15 % is steeper than a generated map may be");
    assert!(
        strict.to_string().contains("no road is that steep"),
        "{strict}"
    );
    let read = read.validate().unwrap_or_else(|error| panic!("{error}"));
    // Read back from the IR, the map is still one read from a file.
    round_trip("steep", &read);
}

/// Every curve in a written document, outermost only, with where it was found.
fn curves(message: &v1::Map) -> Vec<(String, &v1::Curve)> {
    let mut found = Vec::new();
    for road in &message.roads {
        found.push((road.id.clone(), road.reference_line.as_ref().unwrap()));
    }
    for lane in &message.lanes {
        for curve in [&lane.left_boundary, &lane.right_boundary, &lane.centerline] {
            found.push((lane.id.clone(), curve.as_ref().unwrap()));
        }
    }
    found
}

#[test]
fn every_curve_carries_the_vertices_an_importer_needs() {
    let map = &*HIGHWAY;
    let message = roadgen_proto::to_message(map).unwrap();
    let config = map.metadata.sampling;

    let mut kinds = std::collections::HashSet::new();
    for (owner, curve) in curves(&message) {
        kinds.insert(std::mem::discriminant(curve.kind.as_ref().unwrap()));

        // The samples are the polyline every polyline export gets: the curve's own
        // vertices at the map's resolution, in order, ending where it ends.
        assert!(curve.samples.len() >= 2, "{owner}: too few samples");
        assert!(
            curve
                .samples
                .windows(2)
                .all(|pair| pair[0].station < pair[1].station),
            "{owner}: samples should ascend by station"
        );
        for sample in &curve.samples {
            let tangent = sample.tangent.as_ref().unwrap();
            let length =
                (tangent.x * tangent.x + tangent.y * tangent.y + tangent.z * tangent.z).sqrt();
            assert!(
                (length - 1.0).abs() < 1e-9,
                "{owner}: a tangent is not unit"
            );
        }
    }
    // Several kinds of curve occur, so the samples above stood in for more than
    // polylines.
    assert!(kinds.len() >= 3, "{kinds:?}");

    for road in map.roads.iter() {
        let written = message
            .roads
            .iter()
            .find(|candidate| candidate.id == road.id.as_str())
            .unwrap();
        let samples = &written.reference_line.as_ref().unwrap().samples;
        let expected = road.reference_line.samples(config).unwrap();
        assert_eq!(samples.len(), expected.len(), "{}", road.id);
        let last = samples.last().unwrap().point.as_ref().unwrap();
        let end = road.reference_line.end_point();
        assert!(
            (last.x - end.x).abs() < 1e-9 && (last.y - end.y).abs() < 1e-9,
            "{}: the samples should end where the road does",
            road.id
        );
    }

    // The pieces of a composite carry none: the composite's own are the curve's.
    for road in &message.roads {
        if let Some(v1::curve::Kind::Composite(composite)) =
            &road.reference_line.as_ref().unwrap().kind
        {
            assert!(composite
                .pieces
                .iter()
                .all(|piece| piece.samples.is_empty()));
        }
    }
}

#[test]
fn what_a_map_looks_like_comes_back_as_it_was_written() {
    use roadgen_core::look::{Environment, Fog, Look, Overlay, Pictures, Skybox};
    use roadgen_core::SemanticClass;

    let pictures = Pictures {
        color: Some("a.png".into()),
        opacity: Some("/somewhere/else.png".into()),
        ..Pictures::default()
    };
    let look = Look {
        color: Some([0.1, 0.0, 1.0]),
        metallic: Some(0.0),
        pictures: pictures.clone(),
        ..Look::default()
    };
    let overlay = |id: &str| Overlay {
        id: id.to_owned(),
        pictures: pictures.clone(),
        position: [1.0, -2.0],
        height: None,
        size: [3.0, 4.0],
        heading: 0.5,
        normal: None,
        opacity: 0.0,
        roughness: Some(0.0),
        classes: None,
        elements: None,
        reach: 2.0,
    };
    let on_a_wall = Overlay {
        height: Some(0.0),
        normal: Some([0.0, 1.0, 0.0]),
        classes: Some(vec![SemanticClass::Building]),
        elements: Some(vec!["asset/a".to_owned()]),
        ..overlay("a")
    };
    let round = Environment {
        skybox: Some(Skybox::Round("sky.hdr".into())),
        fog: Fog::Volume,
        hdri_rotation_deg: Some(0.0),
        ..Environment::default()
    };
    let cube = Environment {
        skybox: Some(Skybox::Cube(
            ["a", "b", "c", "d", "e", "f"].map(String::from),
        )),
        sun: false,
        ..Environment::default()
    };
    for environment in [round, cube] {
        let mut map = scenarios::straight_road();
        let mut scene = map.scene.clone();
        scene.looks.insert("road".into(), look.clone());
        // The order they are laid in is theirs, and not their names'.
        scene.overlays = vec![overlay("z"), on_a_wall.clone()];
        scene.environment = environment;
        map.draw(scene).unwrap();
        round_trip("dressed", &map);
    }
}
