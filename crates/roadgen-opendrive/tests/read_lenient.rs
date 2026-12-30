//! What a document from another tool states that cannot all be true at once, and
//! how the reader gets a map out of it anyway: a road link whose reference lines
//! are apart but whose lanes meet through their `laneOffset`; lane ends a few
//! millimetres apart once a lane the document takes to nothing is held above it; a
//! pavement linked to one of another width; a lane link to a lane that is not
//! there; a ramp steeper than any road roadgen builds; a driving lane linked to
//! the one beside it with no taper. Each is read, the map validates — as a map
//! read from a file, [`ValidationConfig::imported`] — and what was dropped is said:
//! road, lane and gap. The builder's own checks still refuse what they refused.

mod common;

use common::says;
use roadgen_core::prelude::*;
use roadgen_core::{RoadEndpoint, RoadLink, RoadLinkTarget, ValidationConfig};
use roadgen_opendrive::{from_xml, Imported};

/// A straight road along x at height 0 and `y`, `length` long, with the given
/// `<laneOffset>`, lane sections (the inside of `<lanes>`) and `<link>` content.
fn road(id: &str, x: f64, y: f64, length: f64, offset: f64, link: &str, sections: &str) -> String {
    format!(
        r#"  <road name="" length="{length}" id="{id}" junction="-1">
    <link>{link}</link>
    <planView>
      <geometry s="0.0" x="{x}" y="{y}" hdg="0.0" length="{length}"><line/></geometry>
    </planView>
    <lanes>
      <laneOffset s="0.0" a="{offset}" b="0.0" c="0.0" d="0.0"/>
{sections}
    </lanes>
  </road>
"#
    )
}

/// A right-hand lane: its id, type, `<width>` coefficients and `<link>` content.
fn lane(id: i64, kind: &str, width: (f64, f64, f64, f64), link: &str) -> String {
    let (a, b, c, d) = width;
    format!(
        r#"          <lane id="{id}" type="{kind}" level="false">
            <link>{link}</link>
            <width sOffset="0.0" a="{a}" b="{b}" c="{c}" d="{d}"/>
          </lane>
"#
    )
}

/// A lane section at `s` with the given right-hand lanes.
fn section(s: f64, lanes: &[String]) -> String {
    format!(
        r#"      <laneSection s="{s}">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
{}        </right>
      </laneSection>"#,
        lanes.concat()
    )
}

fn document(roads: &[String]) -> String {
    format!(
        r#"<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="7" name="lenient" version="1.00" north="0" south="0" east="0" west="0"/>
{}</OpenDRIVE>"#,
        roads.concat()
    )
}

const LANE: (f64, f64, f64, f64) = (3.5, 0.0, 0.0, 0.0);

/// The map the document reads as, and what the reader said about it.
fn read(xml: &str) -> (UnvalidatedMap, Vec<String>) {
    let Imported {
        map,
        approximations,
        ..
    } = from_xml(xml).unwrap_or_else(|error| panic!("{error}"));
    (map, approximations)
}

/// The map, validated as a map read from a file is.
fn validated(map: UnvalidatedMap) -> ValidatedMap {
    map.validate().unwrap_or_else(|error| panic!("{error}"))
}

/// What the builder's own checks, which a generated map is held to, refuse.
fn strict_error(map: &UnvalidatedMap) -> String {
    map.clone()
        .validate_with(ValidationConfig::default())
        .expect_err("the builder's own checks refuse it")
        .to_string()
}

fn road_link<'a>(map: &'a ValidatedMap, road: &str) -> &'a RoadLink {
    &map.road(&RoadId::new(road))
        .expect("the road is there")
        .link
}

/// The lane of `road`'s section `section` the document numbers `number` on the
/// right: ordinals count out from the reference line, as the ids do.
fn lane_id(map: &ValidatedMap, road: &str, section: usize, number: i64) -> LaneId {
    map.lanes_of(&RoadId::new(road))
        .into_iter()
        .find(|lane| {
            lane.section == section
                && lane.side == LateralSide::Right
                && lane.ordinal as i64 == -number
        })
        .unwrap_or_else(|| panic!("road {road} section {section} has lane {number}"))
        .id
        .clone()
}

/// Road 2 starts 3.5 m to the left of where road 1 ends, and its `<laneOffset>`
/// takes its lanes 3.5 m back to the right: the reference lines miss, the lanes
/// meet.
fn offset_link(offset: f64) -> String {
    document(&[
        road(
            "1",
            0.0,
            0.0,
            50.0,
            0.0,
            r#"<successor elementType="road" elementId="2" contactPoint="start"/>"#,
            &section(0.0, &[lane(-1, "driving", LANE, r#"<successor id="-1"/>"#)]),
        ),
        road(
            "2",
            50.0,
            3.5,
            50.0,
            offset,
            r#"<predecessor elementType="road" elementId="1" contactPoint="end"/>"#,
            &section(
                0.0,
                &[lane(-1, "driving", LANE, r#"<predecessor id="-1"/>"#)],
            ),
        ),
    ])
}

#[test]
fn linked_roads_are_compared_by_their_lanes_not_their_reference_lines() {
    let (map, notes) = read(&offset_link(-3.5));
    assert!(!says(&notes, &["dropped"]), "{notes:#?}");

    let map = validated(map);
    let from = lane_id(&map, "1", 0, -1);
    let to = lane_id(&map, "2", 0, -1);
    assert_eq!(map.successors(&from), vec![to]);
    assert!(road_link(&map, "1").successor.is_some());
}

#[test]
fn linked_roads_whose_lanes_do_not_meet_either_are_unlinked_and_said() {
    // No offset to make up the 3.5 m: neither the reference lines nor the lanes
    // meet, so the lane link and then the road link are dropped.
    let (map, notes) = read(&offset_link(0.0));
    assert!(
        says(
            &notes,
            &[
                "driving lane -1 of section 0 of road 1",
                "driving lane -1 of section 0 of road 2",
                "3.500 m apart",
                "the lane ends there"
            ]
        ),
        "{notes:#?}"
    );
    assert!(
        says(
            &notes,
            &["the end of road 1", "the start of road 2", "3.500 m apart"]
        ),
        "{notes:#?}"
    );
    let map = validated(map);
    assert!(map.successors(&lane_id(&map, "1", 0, -1)).is_empty());
    assert!(road_link(&map, "1").successor.is_none());
    assert!(road_link(&map, "2").predecessor.is_none());
}

#[test]
fn a_file_is_held_to_a_centimetre_not_a_millimetre() {
    // Road 1 has a `none` lane five millimetres wide between its driving and
    // parking lanes — a rounding residue — and road 2 has no such lane, so road 1's
    // parking lane ends 5 mm out from road 2's. Bringing road 2's onto it moves the
    // edge road 2's driving lane shares, so one of the two movements is left 5 mm
    // open whichever is closed. That is the file's arithmetic, not a gap it means.
    let xml = document(&[
        road(
            "1",
            0.0,
            0.0,
            10.0,
            0.0,
            r#"<successor elementType="road" elementId="2" contactPoint="start"/>"#,
            &section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<successor id="-1"/>"#),
                    lane(-2, "none", (0.005, 0.0, 0.0, 0.0), ""),
                    lane(-3, "parking", LANE, r#"<successor id="-2"/>"#),
                ],
            ),
        ),
        road(
            "2",
            10.0,
            0.0,
            50.0,
            0.0,
            r#"<predecessor elementType="road" elementId="1" contactPoint="end"/>"#,
            &section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<predecessor id="-1"/>"#),
                    lane(-2, "parking", LANE, r#"<predecessor id="-3"/>"#),
                ],
            ),
        ),
    ]);
    let (map, notes) = read(&xml);
    assert!(!says(&notes, &["dropped"]), "{notes:#?}");

    // The millimetre a generated map is held to refuses it.
    let strict = strict_error(&map);
    assert!(strict.contains("connection"), "{strict}");

    let map = validated(map);
    for (from, to) in [(-1, -1), (-3, -2)] {
        assert_eq!(
            map.successors(&lane_id(&map, "1", 0, from)),
            vec![lane_id(&map, "2", 0, to)]
        );
    }
}

#[test]
fn a_pavement_link_that_cannot_be_kept_is_dropped_and_said() {
    // Road 1's pavement is twenty metres wide and road 2's two: the centres of the
    // two are nine metres apart where the document links them.
    let xml = document(&[
        road(
            "1",
            0.0,
            0.0,
            50.0,
            0.0,
            r#"<successor elementType="road" elementId="2" contactPoint="start"/>"#,
            &section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<successor id="-1"/>"#),
                    lane(
                        -2,
                        "sidewalk",
                        (20.0, 0.0, 0.0, 0.0),
                        r#"<successor id="-2"/>"#,
                    ),
                ],
            ),
        ),
        road(
            "2",
            50.0,
            0.0,
            50.0,
            0.0,
            r#"<predecessor elementType="road" elementId="1" contactPoint="end"/>"#,
            &section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<predecessor id="-1"/>"#),
                    lane(
                        -2,
                        "sidewalk",
                        (2.0, 0.0, 0.0, 0.0),
                        r#"<predecessor id="-2"/>"#,
                    ),
                ],
            ),
        ),
    ]);
    let (map, notes) = read(&xml);
    assert!(
        says(
            &notes,
            &[
                "sidewalk lane -2 of section 0 of road 1",
                "sidewalk lane -2 of section 0 of road 2",
                "9.000 m apart",
                "dropped"
            ]
        ),
        "{notes:#?}"
    );
    let map = validated(map);
    assert!(map.successors(&lane_id(&map, "1", 0, -2)).is_empty());
    // The road and its driving lane carry on as the document says.
    assert_eq!(
        map.successors(&lane_id(&map, "1", 0, -1)),
        vec![lane_id(&map, "2", 0, -1)]
    );
}

#[test]
fn a_link_to_a_lane_that_is_not_there_is_dropped_and_said() {
    // The second section's shoulder names a predecessor `2` the first section,
    // which has only right-hand lanes, does not have.
    let xml = document(&[road(
        "1",
        0.0,
        0.0,
        60.0,
        0.0,
        "",
        &[
            section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<successor id="-1"/>"#),
                    lane(
                        -2,
                        "shoulder",
                        (1.0, 0.0, 0.0, 0.0),
                        r#"<successor id="-2"/>"#,
                    ),
                ],
            ),
            section(
                30.0,
                &[
                    lane(-1, "driving", LANE, r#"<predecessor id="-1"/>"#),
                    lane(
                        -2,
                        "shoulder",
                        (1.0, 0.0, 0.0, 0.0),
                        r#"<predecessor id="2"/>"#,
                    ),
                ],
            ),
        ]
        .join("\n"),
    )]);
    let (map, notes) = read(&xml);
    assert!(
        says(
            &notes,
            &[
                "the link of lane -2 of section 1 of road 1",
                "names lane 2 of section 0 of road 1",
                "no such lane",
                "dropped"
            ]
        ),
        "{notes:#?}"
    );
    let map = validated(map);
    // The shoulder's own link, written on the first section, still holds.
    assert_eq!(
        map.successors(&lane_id(&map, "1", 0, -2)),
        vec![lane_id(&map, "1", 1, -2)]
    );
}

#[test]
fn a_ramp_steeper_than_roadgen_builds_is_said_not_refused() {
    let ramp = road(
        "1",
        0.0,
        0.0,
        100.0,
        0.0,
        "",
        &section(0.0, &[lane(-1, "driving", LANE, "")]),
    )
    .replace(
        "    <lanes>",
        r#"    <elevationProfile>
      <elevation s="0.0" a="0.0" b="0.15" c="0.0" d="0.0"/>
    </elevationProfile>
    <lanes>"#,
    )
    .replace(
        "  </road>",
        r#"    <objects>
      <bridge s="20.0" length="60.0" id="b1" name="ramp" type="concrete"/>
    </objects>
  </road>"#,
    );
    let (map, notes) = read(&document(&[ramp]));
    assert!(
        says(&notes, &["road 1 climbs 15.00 %", "steeper than the 12 %"]),
        "{notes:#?}"
    );
    let strict = strict_error(&map);
    assert!(strict.contains("no road is that steep"), "{strict}");
    let map = validated(map);
    assert_eq!(map.structures.len(), 1);
}

#[test]
fn a_merge_with_no_taper_ends_the_lane_that_does_not_narrow() {
    // Two driving lanes become one, and the document links both to it; but the
    // outer one keeps its full width to the section's end, so its end is a lane's
    // width from the lane it is linked to.
    let xml = document(&[road(
        "1",
        0.0,
        0.0,
        60.0,
        0.0,
        "",
        &[
            section(
                0.0,
                &[
                    lane(-1, "driving", LANE, r#"<successor id="-1"/>"#),
                    lane(-2, "driving", LANE, r#"<successor id="-1"/>"#),
                ],
            ),
            section(
                30.0,
                &[lane(-1, "driving", LANE, r#"<predecessor id="-1"/>"#)],
            ),
        ]
        .join("\n"),
    )]);
    let (map, notes) = read(&xml);
    assert!(
        says(
            &notes,
            &[
                "driving lane -2 of section 0 of road 1",
                "driving lane -1 of section 1 of road 1",
                "3.500 m apart",
                "the lane ends there"
            ]
        ),
        "{notes:#?}"
    );
    let map = validated(map);
    assert!(map.successors(&lane_id(&map, "1", 0, -2)).is_empty());
    assert_eq!(
        map.successors(&lane_id(&map, "1", 0, -1)),
        vec![lane_id(&map, "1", 1, -1)]
    );
}

/// Road 1 runs into road 2, which starts `gap` metres past road 1's end. Only road 1
/// says so.
fn one_sided(gap: f64) -> String {
    let lanes = || section(0.0, &[lane(-1, "driving", LANE, "")]);
    document(&[
        road(
            "1",
            0.0,
            0.0,
            50.0,
            0.0,
            r#"<successor elementType="road" elementId="2" contactPoint="start"/>"#,
            &section(0.0, &[lane(-1, "driving", LANE, r#"<successor id="-1"/>"#)]),
        ),
        road("2", 50.0 + gap, 0.0, 50.0, 0.0, "", &lanes()),
    ])
}

#[test]
fn a_road_link_one_side_states_is_read_from_both() {
    let (map, notes) = read(&one_sided(0.0));
    assert!(
        says(&notes, &["1 road ends", "running both ways"]),
        "{notes:#?}"
    );
    // The builder's own checks have nothing against it either.
    map.clone()
        .validate_with(ValidationConfig::default())
        .unwrap_or_else(|error| panic!("{error}"));
    let map = validated(map);
    assert_eq!(
        road_link(&map, "2").at(RoadEnd::Start),
        Some(&RoadLinkTarget::Road(RoadEndpoint::new(
            RoadId::new("1"),
            RoadEnd::End
        )))
    );
    assert_eq!(map.connections.len(), 1);
}

#[test]
fn a_road_link_one_side_states_to_a_road_elsewhere_is_dropped() {
    let (map, notes) = read(&one_sided(3.0));
    assert!(says(&notes, &["3.000 m apart", "dropped"]), "{notes:#?}");
    let map = validated(map);
    assert_eq!(road_link(&map, "1").at(RoadEnd::End), None);
    assert_eq!(road_link(&map, "2").at(RoadEnd::Start), None);
}

/// Inside junction 10, road 2 goes on into both road 3 and road 4, `aside` metres to
/// the side of it: they each name road 2, and it can name only road 3.
fn chained(aside: f64) -> String {
    let after = r#"<predecessor elementType="road" elementId="2" contactPoint="end"/>"#;
    let lanes = |link: &str| section(0.0, &[lane(-1, "driving", LANE, link)]);
    let connecting = |road: String| road.replace(r#"junction="-1""#, r#"junction="10""#);
    document(&[
        road(
            "1",
            0.0,
            0.0,
            50.0,
            0.0,
            r#"<successor elementType="junction" elementId="10"/>"#,
            &lanes(""),
        ),
        connecting(road(
            "2",
            50.0,
            0.0,
            10.0,
            0.0,
            r#"<predecessor elementType="road" elementId="1" contactPoint="end"/>
               <successor elementType="road" elementId="3" contactPoint="start"/>"#,
            &lanes(r#"<predecessor id="-1"/><successor id="-1"/>"#),
        )),
        connecting(road(
            "3",
            60.0,
            0.0,
            10.0,
            0.0,
            after,
            &lanes(r#"<predecessor id="-1"/>"#),
        )),
        connecting(road(
            "4",
            60.0,
            aside,
            20.0,
            0.0,
            after,
            &lanes(r#"<predecessor id="-1"/>"#),
        )),
    ])
    .replace(
        "</OpenDRIVE>",
        r#"<junction id="10" name=""><connection id="0" incomingRoad="1" connectingRoad="2" contactPoint="start"><laneLink from="-1" to="-1"/></connection></junction></OpenDRIVE>"#,
    )
}

#[test]
fn a_road_that_splits_inside_a_junction_is_linked_to_by_each_that_carries_it_on() {
    let (map, notes) = read(&chained(0.0));
    assert!(
        says(&notes, &["1 roads are linked", "kept, one way"]),
        "{notes:#?}"
    );
    assert!(strict_error(&map).contains("does not link back"));

    let map = validated(map);
    let end_of_2 = RoadLinkTarget::Road(RoadEndpoint::new(RoadId::new("2"), RoadEnd::End));
    for road in ["3", "4"] {
        assert_eq!(
            road_link(&map, road).at(RoadEnd::Start),
            Some(&end_of_2),
            "road {road}"
        );
        let from = lane_id(&map, "2", 0, -1);
        let to = lane_id(&map, road, 0, -1);
        assert!(
            map.connections
                .iter()
                .any(|connection| connection.from.lane == from && connection.to.lane == to),
            "road 2's lane goes on into road {road}'s"
        );
    }

    // And out again: the same links, read the same way.
    let xml = roadgen_opendrive::to_xml(&map).unwrap();
    let again = validated(read(&xml).0);
    assert_eq!(again.connections.len(), map.connections.len());
}

#[test]
fn a_one_way_link_dropped_leaves_the_neighbours_own() {
    let (map, notes) = read(&chained(5.0));
    assert!(says(&notes, &["5.000 m apart", "dropped"]), "{notes:#?}");
    let map = validated(map);
    assert_eq!(road_link(&map, "4").at(RoadEnd::Start), None);
    assert_eq!(
        road_link(&map, "2").at(RoadEnd::End),
        Some(&RoadLinkTarget::Road(RoadEndpoint::new(
            RoadId::new("3"),
            RoadEnd::Start
        )))
    );
}

#[test]
fn a_silent_road_a_connecting_road_leaves_runs_into_the_junction() {
    let xml = chained(0.0).replacen(
        r#"<successor elementType="junction" elementId="10"/>"#,
        "",
        1,
    );
    let (map, notes) = read(&xml);
    assert!(says(&notes, &["running both ways"]), "{notes:#?}");
    let map = validated(map);
    assert_eq!(
        road_link(&map, "1").at(RoadEnd::End),
        Some(&RoadLinkTarget::Junction(JunctionId::new("10")))
    );
}
