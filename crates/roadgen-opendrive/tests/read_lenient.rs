//! What a document from another tool states that cannot all be true at once, and
//! how the reader gets a map out of it anyway: a road link whose reference lines
//! are apart but whose lanes meet through their `laneOffset`; lane ends a few
//! millimetres apart once a lane the document takes to nothing is held above it; a
//! pavement linked to one of another width; a lane link to a lane that is not
//! there; a ramp steeper than any road roadgen builds; a driving lane linked to
//! the one beside it with no taper. Each is read, the map validates against
//! [`Imported::validation`], and what was dropped is said — road, lane and gap.
//! The builder's own checks still refuse what they refused.

use roadgen_core::prelude::*;
use roadgen_core::validation::IMPORTED_POSITION_TOLERANCE;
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

fn read(xml: &str) -> Imported {
    from_xml(xml).unwrap_or_else(|error| panic!("{error}"))
}

fn says(notes: &[String], fragments: &[&str]) -> bool {
    notes
        .iter()
        .any(|note| fragments.iter().all(|fragment| note.contains(fragment)))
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
    let imported = read(&offset_link(-3.5));
    let notes = imported.approximations.clone();
    assert!(!says(&notes, &["dropped"]), "{notes:#?}");

    // The builder's own check compares the reference lines, which miss by 3.5 m.
    let strict = imported
        .map
        .clone()
        .validate()
        .expect_err("the reference lines are 3.5 m apart");
    assert!(strict.to_string().contains("do not meet"), "{strict}");

    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    let from = lane_id(&map, "1", 0, -1);
    let to = lane_id(&map, "2", 0, -1);
    assert_eq!(map.successors(&from), vec![to]);
    assert!(map
        .road(&RoadId::new("1"))
        .unwrap()
        .link
        .successor
        .is_some());
}

#[test]
fn linked_roads_whose_lanes_do_not_meet_either_are_unlinked_and_said() {
    // No offset to make up the 3.5 m: neither the reference lines nor the lanes
    // meet, so the lane link and then the road link are dropped.
    let imported = read(&offset_link(0.0));
    let notes = imported.approximations.clone();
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
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    assert!(map.successors(&lane_id(&map, "1", 0, -1)).is_empty());
    assert!(map
        .road(&RoadId::new("1"))
        .unwrap()
        .link
        .successor
        .is_none());
    assert!(map
        .road(&RoadId::new("2"))
        .unwrap()
        .link
        .predecessor
        .is_none());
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
    let imported = read(&xml);
    let notes = imported.approximations.clone();
    assert!(!says(&notes, &["dropped"]), "{notes:#?}");

    let strict = imported
        .map
        .clone()
        .validate()
        .expect_err("the lanes are millimetres apart");
    assert!(strict.to_string().contains("connection"), "{strict}");

    assert!(imported.validation.position_tolerance == IMPORTED_POSITION_TOLERANCE);
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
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
    let imported = read(&xml);
    let notes = imported.approximations.clone();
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
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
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
    let imported = read(&xml);
    let notes = imported.approximations.clone();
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
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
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
    let imported = read(&document(&[ramp]));
    let notes = imported.approximations.clone();
    assert!(
        says(&notes, &["road 1 climbs 15.00 %", "steeper than the 12 %"]),
        "{notes:#?}"
    );
    let strict = imported
        .map
        .clone()
        .validate()
        .expect_err("15 % is steeper than the builder allows");
    assert!(
        strict.to_string().contains("no road is that steep"),
        "{strict}"
    );
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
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
    let imported = read(&xml);
    let notes = imported.approximations.clone();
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
    let map = imported
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    assert!(map.successors(&lane_id(&map, "1", 0, -2)).is_empty());
    assert_eq!(
        map.successors(&lane_id(&map, "1", 0, -1)),
        vec![lane_id(&map, "1", 1, -1)]
    );
}
