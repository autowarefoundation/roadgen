//! A junction's lights as CARLA's Town maps draw them, read and handed to Autoware.
//!
//! CARLA stands a junction's light on a post off the road — valid on no lane of
//! its own road (`fromLane="0" toLane="0"`) — and names the lanes it switches by
//! `<signalReference>`s on the junction's *connecting* roads. Its stop lines are
//! `StopLine` objects of no type on the connecting roads too, drawn by their
//! outline and naming no lane. The IR's traffic light, and Autoware's, is about
//! the lanes that stop for it: the approaches, with the stop line where they
//! enter the junction. So the reader moves the light onto the approaches that
//! feed what the document names, reads each painted line as stopping the mouth it
//! is across, and draws a line at a mouth the document paints none at; these
//! check that it does, and that the Lanelet2 export then hangs the regulatory
//! element, with a `ref_line`, on the lanelets through the junction that the
//! approaches feed — where the document referred to it — and not on the
//! approaches themselves.

use std::collections::{BTreeSet, HashMap};

use ll2_core::map::{as_lanelet, as_regulatory_element};
use ll2_core::regelem::RuleParameter;
use roadgen_core::prelude::*;
use roadgen_core::trace::{IrRef, Relation, Trace};
use roadgen_integration_tests::reload_lanelet2_traced;
use roadgen_opendrive::{from_xml, Imported};

/// Two roads into one junction and one road out of it: road 1 from the west with
/// two lanes straight across, road 3 from the south with one lane turning right
/// into road 2, east. The light stands on road 4, a pavement beside the junction,
/// and the connecting roads 100 and 101 refer to it; one controller switches it.
const CARLA_SHAPED: &str = r#"<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="4" name="carla_shaped" version="1.00" date="2026-10-08" north="0" south="0" east="0" west="0"/>
  <road name="west" length="100.0" id="1" junction="-1">
    <link><successor elementType="junction" elementId="10"/></link>
    <planView>
      <geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="100.0"><line/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false"><width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>
          <lane id="-2" type="driving" level="false"><width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>
        </right>
      </laneSection>
    </lanes>
  </road>
  <road name="east" length="100.0" id="2" junction="-1">
    <link><predecessor elementType="junction" elementId="10"/></link>
    <planView>
      <geometry s="0.0" x="120.0" y="0.0" hdg="0.0" length="100.0"><line/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false"><width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>
          <lane id="-2" type="driving" level="false"><width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>
        </right>
      </laneSection>
    </lanes>
  </road>
  <road name="south" length="100.0" id="3" junction="-1">
    <link><successor elementType="junction" elementId="10"/></link>
    <planView>
      <geometry s="0.0" x="110.0" y="-110.0" hdg="1.5707963267948966" length="100.0"><line/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false"><width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>
        </right>
      </laneSection>
    </lanes>
  </road>
  <road name="post" length="10.0" id="4" junction="-1">
    <planView>
      <geometry s="0.0" x="90.0" y="-12.0" hdg="0.0" length="10.0"><line/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="sidewalk" level="false"><width sOffset="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/></lane>
        </right>
      </laneSection>
    </lanes>
    <signals>
      <signal s="9.0" t="-1.0" id="42" name="Signal_3Light_Post01" dynamic="yes" orientation="-" zOffset="0.0" type="1000001" subtype="-1" country="OpenDRIVE" height="5.0">
        <validity fromLane="0" toLane="0"/>
      </signal>
    </signals>
  </road>
  <road name="" length="20.0" id="100" junction="10">
    <link>
      <predecessor elementType="road" elementId="1" contactPoint="end"/>
      <successor elementType="road" elementId="2" contactPoint="start"/>
    </link>
    <planView>
      <geometry s="0.0" x="100.0" y="0.0" hdg="0.0" length="20.0"><line/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false">
            <link><predecessor id="-1"/><successor id="-1"/></link>
            <width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/>
          </lane>
          <lane id="-2" type="driving" level="false">
            <link><predecessor id="-2"/><successor id="-2"/></link>
            <width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/>
          </lane>
        </right>
      </laneSection>
    </lanes>
    <signals>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-2" toLane="-1"/></signalReference>
    </signals>
  </road>
  <road name="" length="15.707963267948966" id="101" junction="10">
    <link>
      <predecessor elementType="road" elementId="3" contactPoint="end"/>
      <successor elementType="road" elementId="2" contactPoint="start"/>
    </link>
    <planView>
      <geometry s="0.0" x="110.0" y="-10.0" hdg="1.5707963267948966" length="15.707963267948966"><arc curvature="-0.1"/></geometry>
    </planView>
    <lanes>
      <laneSection s="0.0">
        <center><lane id="0" type="none" level="false"/></center>
        <right>
          <lane id="-1" type="driving" level="false">
            <link><predecessor id="-1"/><successor id="-1"/></link>
            <width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/>
          </lane>
        </right>
      </laneSection>
    </lanes>
    <signals>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-1" toLane="-1"/></signalReference>
    </signals>
  </road>
  <controller name="ctrl7" id="7" sequence="0">
    <control signalId="42" type=""/>
    <control signalId="42" type=""/>
  </controller>
  <junction id="10" name="junction">
    <connection id="0" incomingRoad="1" connectingRoad="100" contactPoint="start">
      <laneLink from="-1" to="-1"/>
      <laneLink from="-2" to="-2"/>
    </connection>
    <connection id="1" incomingRoad="3" connectingRoad="101" contactPoint="start">
      <laneLink from="-1" to="-1"/>
    </connection>
    <controller id="7"/>
  </junction>
</OpenDRIVE>"#;

fn lane_of(map: &ValidatedMap, road: &str, ordinal: usize) -> LaneId {
    lane_on(map, road, LateralSide::Right, ordinal)
}

fn lane_on(map: &ValidatedMap, road: &str, side: LateralSide, ordinal: usize) -> LaneId {
    map.lanes_of(&RoadId::new(road))
        .into_iter()
        .find(|lane| lane.side == side && lane.ordinal == ordinal)
        .unwrap_or_else(|| panic!("{road} has a {side:?} lane {ordinal}"))
        .id
        .clone()
}

fn sorted(lanes: &[LaneId]) -> Vec<LaneId> {
    let mut lanes = lanes.to_vec();
    lanes.sort();
    lanes
}

/// How each traffic-light rule of a map reached Lanelet2: the elements it was
/// written as, its lanes whose lanelets through the junction (or, feeding none,
/// whose own) all carry one of them, whether those have a `ref_line` which is a
/// `stop_line` way, and how many elements refer to fewer of the rule's lights than
/// all of them.
#[derive(Debug, PartialEq, Eq)]
struct Reached {
    rules: usize,
    elements: usize,
    lanes: usize,
    lanes_carrying: usize,
    with_ref_line: usize,
    narrowed: usize,
    /// Traffic-light elements in the file that no lanelet holds.
    orphans: usize,
    /// Approach lanelets that hold one themselves rather than leaving it to the
    /// junction's.
    approaches_carrying: usize,
}

/// Exports `map` as Lanelet2, reads the file back with `simple_lanelet2`'s loader
/// — which knows nothing of the IR — and follows each traffic-light rule through
/// the export's trace to the lanelets of its lanes, asking each whether it holds
/// one of the rule's regulatory elements and whether that names its stop line.
fn reach_lanelet2(map: &ValidatedMap) -> Reached {
    let (loaded, trace) = reload_lanelet2_traced(map);
    let written = |ir: IrRef, kind: &str| -> Vec<i64> {
        trace
            .links_of(&ir)
            .filter(|link| link.role.as_deref() != Some("light_bulbs"))
            .filter_map(|link| link.local.strip_prefix(&format!("{kind}:"))?.parse().ok())
            .collect()
    };
    let lanelets: HashMap<i64, _> = loaded
        .lanelets
        .all()
        .iter()
        .filter_map(as_lanelet)
        .map(|lanelet| (lanelet.id(), lanelet.clone()))
        .collect();

    let mut reached = Reached {
        rules: 0,
        elements: 0,
        lanes: 0,
        lanes_carrying: 0,
        with_ref_line: 0,
        narrowed: 0,
        orphans: 0,
        approaches_carrying: 0,
    };
    let held: BTreeSet<i64> = lanelets
        .values()
        .flat_map(|lanelet| lanelet.regulatory_elements())
        .map(|element| element.id())
        .collect();
    reached.orphans = loaded
        .regulatory_elements
        .all()
        .iter()
        .filter_map(as_regulatory_element)
        .filter(|element| element.attributes().read()["subtype"].value() == "traffic_light")
        .filter(|element| !held.contains(&element.id()))
        .count();
    for (index, rule) in map.rules.iter().enumerate() {
        let TrafficRule::TrafficLight { lights, lanes, .. } = rule else {
            continue;
        };
        reached.rules += 1;
        let elements = written(IrRef::Rule(index), "regulatory_element");
        reached.elements += elements.len();
        let every_light: BTreeSet<i64> = lights
            .iter()
            .flat_map(|light| written(IrRef::Object(light.clone()), "linestring"))
            .collect();
        let mut seen: BTreeSet<i64> = BTreeSet::new();
        for lane in lanes {
            reached.lanes += 1;
            let lanelet_of = |lane: &LaneId| {
                written(IrRef::Lane(lane.clone()), "lanelet")
                    .first()
                    .and_then(|id| lanelets.get(id))
            };
            let held_by = |lanelet: &ll2_core::lanelet::Lanelet| -> Vec<_> {
                lanelet
                    .regulatory_elements()
                    .into_iter()
                    .filter(|held| elements.contains(&held.id()))
                    .collect()
            };
            // The element hangs on the junction connectors the lane feeds, or on
            // the lane itself when it feeds none.
            let through: Vec<LaneId> = map
                .successors(lane)
                .into_iter()
                .filter(|next| {
                    map.lane(next)
                        .and_then(|next| map.road(&next.road))
                        .is_some_and(|road| road.is_connector())
                })
                .collect();
            if !through.is_empty()
                && lanelet_of(lane).is_some_and(|lanelet| !held_by(lanelet).is_empty())
            {
                reached.approaches_carrying += 1;
            }
            let carriers = if through.is_empty() {
                vec![lane.clone()]
            } else {
                through
            };
            let (mut carried, mut stopped) = (true, true);
            for carrier in &carriers {
                let Some(lanelet) = lanelet_of(carrier) else {
                    carried = false;
                    continue;
                };
                let held = held_by(lanelet);
                assert!(held.len() <= 1, "a lane stops at one of its rule's lines");
                let Some(held) = held.first() else {
                    carried = false;
                    continue;
                };
                assert_eq!(held.attributes().read()["subtype"].value(), "traffic_light");
                let stops = held.parameters_for("ref_line").iter().any(|parameter| {
                    matches!(parameter, RuleParameter::LineString(line)
                        if line.attributes().read().get("type").map(|v| v.value()) == Some("stop_line"))
                });
                stopped &= stops;
                if seen.insert(held.id()) {
                    let refers: BTreeSet<i64> = held
                        .parameters_for("refers")
                        .iter()
                        .filter_map(|parameter| match parameter {
                            RuleParameter::LineString(line) => Some(line.id()),
                            _ => None,
                        })
                        .collect();
                    assert!(refers.is_subset(&every_light), "{refers:?} {every_light:?}");
                    reached.narrowed += usize::from(refers != every_light);
                }
            }
            if carried {
                reached.lanes_carrying += 1;
                reached.with_ref_line += usize::from(stopped);
            }
        }
    }
    reached
}

/// The traffic-light rules of a map, as `(lights, stop lines, lanes)`.
fn light_rules(map: &ValidatedMap) -> Vec<(&Vec<ObjectId>, &Vec<ObjectId>, &Vec<LaneId>)> {
    map.rules
        .iter()
        .filter_map(|rule| match rule {
            TrafficRule::TrafficLight {
                lights,
                stop_lines,
                lanes,
            } => Some((lights, stop_lines, lanes)),
            _ => None,
        })
        .collect()
}

#[test]
fn a_carla_junction_light_governs_the_approaches_and_stops_them_at_the_mouth() {
    let Imported {
        map,
        approximations: notes,
        trace,
    } = from_xml(CARLA_SHAPED).expect("the document reads");
    let map = map.validate().unwrap_or_else(|error| panic!("{error}"));

    // The light stands where the post is, and governs the lanes that stop for it:
    // both of road 1's and road 3's, not the connecting roads the references are on.
    let light = map
        .objects
        .iter()
        .find(|object| object.kind.is_traffic_light())
        .unwrap_or_else(|| panic!("the light is read: {notes:#?}"));
    let west = vec![lane_of(&map, "1", 1), lane_of(&map, "1", 2)];
    let south = vec![lane_of(&map, "3", 1)];
    let approaches: Vec<LaneId> = west.iter().chain(&south).cloned().collect();
    assert_eq!(sorted(&light.lanes), sorted(&approaches), "{notes:#?}");
    assert!(
        notes
            .iter()
            .any(|note| note.contains("read as governing the approaches")),
        "{notes:#?}"
    );

    // One controller is one rule, over both mouths, stopping at a line the reader
    // drew at each.
    let rules = light_rules(&map);
    assert_eq!(rules.len(), 1, "{:#?}", map.rules);
    let (lights, stop_lines, lanes) = rules[0];
    assert_eq!(lights, &vec![light.id.clone()]);
    assert_eq!(sorted(lanes), sorted(&approaches));
    assert_eq!(
        stop_lines,
        &vec![
            ObjectId::new("stopline/1/end"),
            ObjectId::new("stopline/3/end")
        ]
    );
    for (id, (expected, road)) in stop_lines.iter().zip([(&west, "1"), (&south, "3")]) {
        let line = map.objects.get(id).unwrap();
        assert_eq!(line.kind, MapObjectKind::StopLine);
        assert_eq!(sorted(&line.lanes), sorted(expected));
        // Across the lanes where they leave the road: at its end, from the
        // driver's left to the right, as wide as the lanes are.
        let ObjectGeometry::Line(curve) = &line.geometry else {
            panic!("a stop line is a line");
        };
        let entry = map.road(&RoadId::new(road)).unwrap();
        let end = entry.reference_line.end_point();
        let (from, to) = (curve.start_point(), curve.end_point());
        let width = 3.5 * expected.len() as f64;
        assert!(
            (from.distance_to(to) - width).abs() < 1e-6,
            "{from:?} {to:?}"
        );
        assert!(
            from.distance_to(end) < 1e-6,
            "from the centre line: {from:?}"
        );
        let frame = entry
            .frame_at(
                entry.horizontal_length().unwrap(),
                SamplingConfig::default(),
            )
            .unwrap();
        assert!((frame.to_local(to)[1] + width).abs() < 1e-6, "{to:?}");
    }

    // The trace says where they came from: the rule is the controller, the drawn
    // lines what it implied and the document has no element for, and the light a
    // part of it.
    let links: Vec<_> = trace.links_of(&IrRef::Rule(0)).collect();
    assert_eq!(links.len(), 1);
    assert_eq!(links[0].local, "controller:7");
    assert_eq!(links[0].relation, Relation::Exact);
    for id in stop_lines {
        let links: Vec<_> = trace.links_of(&IrRef::Object(id.clone())).collect();
        assert_eq!(links.len(), 1, "{links:?}");
        assert_eq!(links[0].local, "controller:7");
        assert_eq!(links[0].relation, Relation::Collapsed);
        assert_eq!(links[0].role.as_deref(), Some("stop_line"));
    }
    assert_eq!(
        trace
            .links_of(&IrRef::Object(light.id.clone()))
            .filter(|link| link.role.as_deref() == Some("controller"))
            .count(),
        1,
        "the light is traced once to its controller, though it is listed twice"
    );

    // And Autoware gets it the way it looks for it: every lanelet through the
    // junction holds a regulatory element, one per mouth, with that mouth's stop line as its
    // ref_line — and the light over both mouths is referred to by both.
    assert_eq!(
        reach_lanelet2(&map),
        Reached {
            rules: 1,
            elements: 2,
            lanes: 3,
            lanes_carrying: 3,
            with_ref_line: 3,
            narrowed: 0,
            orphans: 0,
            approaches_carrying: 0,
        }
    );
    assert!(roadgen_lanelet2::check(&map).is_empty());

    // The other formats take the map as they take any other.
    let document = roadgen_opendrive::to_xml(&map).expect("OpenDRIVE writes");
    let again = opendrive::core::OpenDrive::from_xml_str(&document).unwrap();
    assert_eq!(again.controller.len(), 1);
    let written_lines = again
        .road
        .iter()
        .filter_map(|road| road.objects.as_ref())
        .flat_map(|objects| objects.object.iter())
        .count();
    assert_eq!(written_lines, 2);
    let reread = from_xml(&document).unwrap().map.validate().unwrap();
    let rules = light_rules(&reread);
    assert_eq!(rules.len(), 1, "read back as one rule");
    // The light is on the road of its first lane, with a `<signalReference>` on the
    // other, so it comes back over both and its rule stops at both lines.
    assert_eq!(
        rules[0].1,
        &vec![
            ObjectId::new("stopline/1/end"),
            ObjectId::new("stopline/3/end")
        ]
    );
    let sumo = roadgen_sumo::to_plain_xml(&map).expect("SUMO writes");
    assert!(sumo.traffic_lights.is_some(), "the junction is signalised");
    every_other_export(&map, true);
}

/// Two lights in one controller, one over each mouth: the rule still names both,
/// and each mouth's regulatory element refers to the light over it.
#[test]
fn each_mouth_of_a_controller_refers_to_the_lights_over_it() {
    let document = CARLA_SHAPED
        .replace(
            r#"<signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-1" toLane="-1"/>"#,
            r#"<signalReference s="0.0" t="0.0" id="43" orientation="+"><validity fromLane="-1" toLane="-1"/>"#,
        )
        .replace(
            "    </signals>\n  </road>\n  <road name=\"\" length=\"20.0\" id=\"100\"",
            "      <signal s=\"5.0\" t=\"-1.0\" id=\"43\" name=\"Signal_3Light_Post02\" dynamic=\"yes\" \
             orientation=\"-\" zOffset=\"0.0\" type=\"1000001\" subtype=\"-1\" country=\"OpenDRIVE\" \
             height=\"5.0\">\n        <validity fromLane=\"0\" toLane=\"0\"/>\n      </signal>\n    \
             </signals>\n  </road>\n  <road name=\"\" length=\"20.0\" id=\"100\"",
        )
        .replace(
            "<control signalId=\"42\" type=\"\"/>\n  </controller>",
            "<control signalId=\"43\" type=\"\"/>\n  </controller>",
        );
    let map = from_xml(&document)
        .expect("the document reads")
        .map
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    let lights = map
        .objects
        .iter()
        .filter(|object| object.kind.is_traffic_light())
        .count();
    assert_eq!(lights, 2);
    let rules = light_rules(&map);
    assert_eq!(rules.len(), 1, "{:#?}", map.rules);
    assert_eq!(rules[0].0.len(), 2);
    assert_eq!(rules[0].1.len(), 2);
    assert_eq!(
        reach_lanelet2(&map),
        Reached {
            rules: 1,
            elements: 2,
            lanes: 3,
            lanes_carrying: 3,
            with_ref_line: 3,
            narrowed: 2,
            orphans: 0,
            approaches_carrying: 0,
        }
    );
}

/// A driving lane 3.5 m wide, for an OpenDRIVE `<left>`/`<right>`.
fn od_lane(id: i64, links: &str) -> String {
    format!(
        r#"<lane id="{id}" type="driving" level="false">{links}<width sOffset="0.0" a="3.5" b="0.0" c="0.0" d="0.0"/></lane>"#
    )
}

/// The pavement road with the light's post, as in [`CARLA_SHAPED`].
const POST: &str = r#"<road name="post" length="10.0" id="4" junction="-1">
    <planView><geometry s="0.0" x="-10.0" y="-12.0" hdg="0.0" length="10.0"><line/></geometry></planView>
    <lanes><laneSection s="0.0"><center><lane id="0" type="none" level="false"/></center>
      <right><lane id="-1" type="sidewalk" level="false"><width sOffset="0.0" a="2.0" b="0.0" c="0.0" d="0.0"/></lane></right>
    </laneSection></lanes>
    <signals>
      <signal s="9.0" t="-1.0" id="42" name="Signal_3Light_Post01" dynamic="yes" orientation="-" zOffset="0.0" type="1000001" subtype="-1" country="OpenDRIVE" height="5.0">
        <validity fromLane="0" toLane="0"/>
      </signal>
    </signals>
  </road>"#;

/// A straight road along x from `x`, `length` long, with `lanes` on `side` and the
/// given link and extras.
fn od_road(
    id: &str,
    junction: &str,
    (x, length): (f64, f64),
    link: &str,
    side: &str,
    lanes: &[String],
    extra: &str,
) -> String {
    format!(
        r#"<road name="" length="{length}" id="{id}" junction="{junction}">
    <link>{link}</link>
    <planView><geometry s="0.0" x="{x}" y="0.0" hdg="0.0" length="{length}"><line/></geometry></planView>
    <lanes><laneSection s="0.0"><center><lane id="0" type="none" level="false"/></center>
      <{side}>{}</{side}>
    </laneSection></lanes>
    {extra}
  </road>"#,
        lanes.concat()
    )
}

fn od_document(body: &[String]) -> String {
    format!(
        r#"<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="4" name="fixture" version="1.00" date="2026-10-08" north="0" south="0" east="0" west="0"/>
  {POST}
  {}
  <controller name="ctrl7" id="7" sequence="0"><control signalId="42" type=""/></controller>
</OpenDRIVE>"#,
        body.concat()
    )
}

/// A rule the builder makes over two lanes with a stop line across one of them
/// stops both there, as it says: Lanelet2 hangs its one element, with the line as
/// `ref_line`, on both lanelets.
#[test]
fn a_stop_line_across_one_lane_of_a_rule_stops_all_of_its_lanes() {
    let mut builder = MapBuilder::new(roadgen_integration_tests::scenarios::metadata("two"));
    let road = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 0.0, 0.0),
                roadgen_integration_tests::scenarios::one_way(2),
            )
            .unwrap(),
        )
        .unwrap();
    let (first, second) = (LaneRef::new(road.clone(), 0), LaneRef::new(road, 1));
    let stop = builder.add_stop_line(&first, LaneEnd::End).unwrap();
    let light = builder
        .add_traffic_light(&first, LaneEnd::End, 5.0)
        .unwrap();
    builder.add_traffic_light_rule(vec![light], Some(stop), vec![first, second]);
    let map = builder.finish().unwrap().validate().unwrap();
    assert_eq!(
        reach_lanelet2(&map),
        Reached {
            rules: 1,
            elements: 1,
            lanes: 2,
            lanes_carrying: 2,
            with_ref_line: 2,
            narrowed: 0,
            orphans: 0,
            approaches_carrying: 0,
        }
    );
}

/// A document's line across one lane of one mouth is that lane's line, and the
/// mouth's other lane, which it does not name, gets one the reader draws over that
/// lane alone: every lane's element has its `ref_line`.
#[test]
fn a_document_line_across_part_of_a_mouth_is_kept_and_no_lane_goes_bare() {
    let line = r#"<objects><object type="roadMark" subtype="stopLine" name="stopLine" id="900" s="98.0" t="-1.75" zOffset="0.0" hdg="0.0" orientation="+" width="3.5" length="0.3"><validity fromLane="-1" toLane="-1"/></object></objects>
  </road>
  <road name="east""#;
    let document = CARLA_SHAPED.replacen("</road>\n  <road name=\"east\"", line, 1);
    let map = from_xml(&document)
        .expect("the document reads")
        .map
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    let rules = light_rules(&map);
    assert_eq!(rules.len(), 1, "{:#?}", map.rules);
    assert_eq!(
        rules[0].1,
        &vec![
            ObjectId::new("900"),
            ObjectId::new("stopline/1/end"),
            ObjectId::new("stopline/3/end")
        ]
    );
    let line = map.objects.get(&ObjectId::new("stopline/1/end")).unwrap();
    assert_eq!(line.lanes, vec![lane_of(&map, "1", 2)]);
    let ObjectGeometry::Line(curve) = &line.geometry else {
        panic!("a stop line is a line");
    };
    for (point, y) in [(curve.start_point(), -3.5), (curve.end_point(), -7.0)] {
        assert!(
            point.distance_to(Point3::new(100.0, y, 0.0)) < 1e-6,
            "{point:?}"
        );
    }
    assert_eq!(
        reach_lanelet2(&map),
        Reached {
            rules: 1,
            elements: 3,
            lanes: 3,
            lanes_carrying: 3,
            with_ref_line: 3,
            narrowed: 0,
            orphans: 0,
            approaches_carrying: 0,
        }
    );
}

/// A rule of one mouth whose one line is the document's stops all its lanes there,
/// whichever that line names, so the reader draws none beside it.
#[test]
fn a_document_line_that_is_the_only_one_of_its_rule_stays_the_only_one() {
    let line = r#"<objects><object type="roadMark" subtype="stopLine" name="stopLine" id="900" s="98.0" t="-1.75" zOffset="0.0" hdg="0.0" orientation="+" width="3.5" length="0.3"><validity fromLane="-1" toLane="-1"/></object></objects>
  </road>
  <road name="east""#;
    let document = CARLA_SHAPED.replacen("</road>\n  <road name=\"east\"", line, 1);
    // The light is referred to from road 1's connecting road only.
    let last = document.rfind("<signalReference").unwrap();
    let end = last + document[last..].find("</signalReference>").unwrap();
    let document = format!(
        "{}{}",
        &document[..last],
        &document[end + "</signalReference>".len()..]
    );
    let map = from_xml(&document)
        .expect("the document reads")
        .map
        .validate()
        .unwrap_or_else(|error| panic!("{error}"));
    let rules = light_rules(&map);
    assert_eq!(rules.len(), 1, "{:#?}", map.rules);
    assert_eq!(rules[0].1, &vec![ObjectId::new("900")]);
    assert_eq!(rules[0].2.len(), 2);
    let reached = reach_lanelet2(&map);
    assert_eq!((reached.lanes, reached.with_ref_line), (2, 2));
}

/// CARLA's painted lines: a `StopLine` object of no type with a zero width,
/// drawn by its outline, on one of the junction's connecting roads — whichever
/// it lies on, not the road of the lanes it stops. Each is read where it is
/// painted, as the line of the mouth it lies across, and the reader draws none.
#[test]
fn a_carla_stop_line_stops_the_mouth_it_is_painted_across() {
    // Across road 1's mouth 1.5 m into the junction, on road 100; and across
    // road 3's, 2 m in, also on road 100 — which road 3 does not enter.
    let painted = r#"<objects>
      <object id="900" name="StopLine" type="-1" s="1.5" t="-3.5" zOffset="0.0" hdg="1.5707963267948966" pitch="0.0" roll="0.0" orientation="+" length="7.0" width="0.0">
        <outline>
          <cornerLocal u="-3.5" v="0.0" z="0.0"/>
          <cornerLocal u="0.0" v="0.0" z="0.0"/>
          <cornerLocal u="3.5" v="0.0" z="0.0"/>
        </outline>
      </object>
      <object id="901" name="StopLine" type="-1" s="11.75" t="-8.0" zOffset="0.0" hdg="0.0" pitch="0.0" roll="0.0" orientation="+" length="3.5" width="0.0">
        <outline>
          <cornerLocal u="-1.75" v="0.0" z="0.0"/>
          <cornerLocal u="1.75" v="0.0" z="0.0"/>
        </outline>
      </object>
    </objects>
    <signals>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-2" toLane="-1"/></signalReference>"#;
    let document = CARLA_SHAPED.replacen(
        r#"<signals>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-2" toLane="-1"/></signalReference>"#,
        painted,
        1,
    );
    assert_ne!(document, CARLA_SHAPED);
    let Imported {
        map,
        approximations: notes,
        ..
    } = from_xml(&document).expect("the document reads");
    let map = map.validate().unwrap_or_else(|error| panic!("{error}"));

    let rules = light_rules(&map);
    assert_eq!(rules.len(), 1, "{:#?}", map.rules);
    assert_eq!(
        rules[0].1,
        &vec![ObjectId::new("900"), ObjectId::new("901")],
        "{notes:#?}"
    );
    assert!(map.objects.get(&ObjectId::new("stopline/1/end")).is_none());
    assert!(map.objects.get(&ObjectId::new("stopline/3/end")).is_none());
    assert!(
        !notes
            .iter()
            .any(|note| note.contains("no stop line, and are read with one drawn")),
        "{notes:#?}"
    );
    assert!(
        notes
            .iter()
            .any(|note| note.contains("2 stop lines that name no lane are read")),
        "{notes:#?}"
    );

    let west = vec![lane_of(&map, "1", 1), lane_of(&map, "1", 2)];
    let south = vec![lane_of(&map, "3", 1)];
    // Where each is painted: x = 101.5 across both of road 1's lanes (y 0 to -7),
    // and y = -8 across road 3's (x 110 to 113.5).
    for (id, expected, ends) in [
        ("900", &west, [(101.5, -7.0), (101.5, 0.0)]),
        ("901", &south, [(110.0, -8.0), (113.5, -8.0)]),
    ] {
        let line = map.objects.get(&ObjectId::new(id)).unwrap();
        assert_eq!(line.kind, MapObjectKind::StopLine);
        assert_eq!(sorted(&line.lanes), sorted(expected), "{id}");
        let ObjectGeometry::Line(curve) = &line.geometry else {
            panic!("a stop line is a line");
        };
        for (point, (x, y)) in [curve.start_point(), curve.end_point()]
            .into_iter()
            .zip(ends)
        {
            assert!(
                (point.x - x).abs() < 1e-6 && (point.y - y).abs() < 1e-6,
                "{id}: {point:?}, not ({x}, {y})"
            );
        }
    }

    assert_eq!(
        reach_lanelet2(&map),
        Reached {
            rules: 1,
            elements: 2,
            lanes: 3,
            lanes_carrying: 3,
            with_ref_line: 3,
            narrowed: 0,
            orphans: 0,
            approaches_carrying: 0,
        }
    );
    assert!(roadgen_lanelet2::check(&map).is_empty());
    every_other_export(&map, true);

    // Written back, each stays where it is painted and stops the lanes it stopped:
    // on the approach's road, whose lanes its validity names, at the road's end,
    // and drawn from there by its outline (#150).
    let document = roadgen_opendrive::to_xml(&map).expect("OpenDRIVE writes");
    let written = opendrive::core::OpenDrive::from_xml_str(&document).unwrap();
    let (road, object) = written
        .road
        .iter()
        .flat_map(|road| road.objects.iter().map(move |objects| (road, objects)))
        .flat_map(|(road, objects)| objects.object.iter().map(move |object| (road, object)))
        .find(|(_, object)| object.name.as_deref() == Some(ObjectId::new("900").as_str()))
        .expect("the line is written");
    assert_eq!((road.junction.as_str(), road.length.value), ("-1", 100.0));
    assert_eq!((object.s.value, object.t.value), (100.0, -3.5));
    assert_eq!(
        (object.validity[0].from_lane, object.validity[0].to_lane),
        (-2, -1)
    );
    assert_eq!(object.outline.as_ref().unwrap().closed, Some(false));
    let again = from_xml(&document).unwrap().map.validate().unwrap();
    for id in ["900", "901"] {
        assert_same_line(&map, &again, &ObjectId::new(id));
    }
    let kept = light_rules(&again);
    assert_eq!(kept.len(), 1);
    assert_eq!((kept[0].0, kept[0].1), (rules[0].0, rules[0].1));
    assert_eq!(kept[0].2.len(), rules[0].2.len());
}

/// The stop line `id` crosses the same lanes at the same points in both maps. A
/// lane is known by where it ends, since a road read back is named by its number.
fn assert_same_line(map: &ValidatedMap, again: &ValidatedMap, id: &ObjectId) {
    let ends = |map: &ValidatedMap| {
        let line = map
            .objects
            .get(id)
            .unwrap_or_else(|| panic!("{id} is gone"));
        let ObjectGeometry::Line(curve) = &line.geometry else {
            panic!("a stop line is a line");
        };
        (
            line.lanes
                .iter()
                .map(|lane| map.lanes.get(lane).unwrap().centerline.end_point())
                .collect::<Vec<_>>(),
            [curve.start_point(), curve.end_point()],
        )
    };
    let ((lanes, before), (lanes_again, after)) = (ends(map), ends(again));
    assert_eq!(lanes_again.len(), lanes.len(), "{id}");
    let (before, after) = (
        lanes.into_iter().chain(before),
        lanes_again.into_iter().chain(after),
    );
    for (before, after) in before.zip(after) {
        assert!(
            before.distance_to(after) < 1e-6,
            "{id}: {before:?} comes back at {after:?}"
        );
    }
}

/// Lines past either end of a road that climbs and banks, askew to it, come back
/// from OpenDRIVE where they were; one the road reaches is written with no outline.
#[test]
fn a_stop_line_past_the_end_of_a_banked_slope_comes_back_where_it_was() {
    let mut builder = MapBuilder::new(roadgen_integration_tests::scenarios::metadata("slope"));
    let road = builder
        .add_road(
            RoadSpec::line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(80.0, 60.0, 8.0),
                roadgen_integration_tests::scenarios::one_way(2),
            )
            .unwrap()
            .with_superelevation(Poly3Profile::constant(0.05)),
        )
        .unwrap();
    let (lane, beside) = (LaneRef::new(road.clone(), 0), LaneRef::new(road, 1));
    let within = builder
        .add_stop_line_at(&beside, LaneEnd::End, 5.0)
        .unwrap();
    let after = builder.add_stop_line(&lane, LaneEnd::End).unwrap();
    let before = builder.add_stop_line(&lane, LaneEnd::Start).unwrap();
    let mut map = builder.finish().unwrap();
    // Four metres along the road and its grade, one end half a metre further.
    for (id, along) in [(&after, 4.0), (&before, -4.0)] {
        let object = map.as_map_mut().objects.get_mut(id).unwrap();
        let ObjectGeometry::Line(curve) = &object.geometry else {
            panic!("a stop line is a line");
        };
        let moved = |point: Point3, by: f64| {
            Point3::new(point.x + 0.8 * by, point.y + 0.6 * by, point.z + 0.08 * by)
        };
        object.geometry = ObjectGeometry::Line(
            Curve3::line(
                moved(curve.start_point(), along),
                moved(curve.end_point(), along + 0.5),
            )
            .unwrap(),
        );
    }
    let map = map.validate().unwrap();

    let document = roadgen_opendrive::to_xml(&map).expect("OpenDRIVE writes");
    let written = opendrive::core::OpenDrive::from_xml_str(&document).unwrap();
    let outlined: Vec<(&str, bool)> = written.road[0]
        .objects
        .as_ref()
        .unwrap()
        .object
        .iter()
        .map(|object| (object.name.as_deref().unwrap(), object.outline.is_some()))
        .collect();
    assert_eq!(
        outlined,
        vec![
            (within.as_str(), false),
            (after.as_str(), true),
            (before.as_str(), true)
        ]
    );
    let again = from_xml(&document).unwrap().map.validate().unwrap();
    for id in [&within, &after, &before] {
        assert_same_line(&map, &again, id);
    }
}

/// An approach whose *start* meets the junction — its lanes on the left, running
/// against the road — entered by a connecting road from its end: the light moves
/// onto it, and the line is drawn at the road's start from the driver's left,
/// which is the road's centre line, to the right.
#[test]
fn a_mouth_at_the_start_of_a_road_is_crossed_from_the_drivers_left() {
    let left = |id: i64| {
        od_lane(
            id,
            &format!(r#"<link><predecessor id="{id}"/><successor id="{id}"/></link>"#),
        )
    };
    let document = od_document(&[
        od_road(
            "1",
            "-1",
            (20.0, 100.0),
            r#"<predecessor elementType="junction" elementId="10"/>"#,
            "left",
            &[od_lane(2, ""), od_lane(1, "")],
            "",
        ),
        od_road(
            "2",
            "-1",
            (-100.0, 100.0),
            r#"<successor elementType="junction" elementId="10"/>"#,
            "left",
            &[od_lane(2, ""), od_lane(1, "")],
            "",
        ),
        od_road(
            "100",
            "10",
            (0.0, 20.0),
            r#"<predecessor elementType="road" elementId="2" contactPoint="end"/><successor elementType="road" elementId="1" contactPoint="start"/>"#,
            "left",
            &[left(2), left(1)],
            r#"<signals><signalReference s="20.0" t="0.0" id="42" orientation="-"><validity fromLane="1" toLane="2"/></signalReference></signals>"#,
        ),
        r#"<junction id="10" name="junction">
    <connection id="0" incomingRoad="1" connectingRoad="100" contactPoint="end">
      <laneLink from="1" to="1"/><laneLink from="2" to="2"/>
    </connection>
  </junction>"#
            .to_owned(),
    ]);
    let Imported {
        map,
        approximations: notes,
        ..
    } = from_xml(&document).expect("the document reads");
    let map = map.validate().unwrap_or_else(|error| panic!("{error}"));
    let approach = vec![
        lane_on(&map, "1", LateralSide::Left, 1),
        lane_on(&map, "1", LateralSide::Left, 2),
    ];
    let light = map
        .objects
        .iter()
        .find(|object| object.kind.is_traffic_light())
        .unwrap();
    assert_eq!(sorted(&light.lanes), sorted(&approach), "{notes:#?}");
    let rules = light_rules(&map);
    assert_eq!(rules[0].1, &vec![ObjectId::new("stopline/1/start")]);
    let line = map.objects.get(&ObjectId::new("stopline/1/start")).unwrap();
    assert_eq!(sorted(&line.lanes), sorted(&approach));
    let ObjectGeometry::Line(curve) = &line.geometry else {
        panic!("a stop line is a line");
    };
    let (from, to) = (curve.start_point(), curve.end_point());
    assert!(
        from.distance_to(Point3::new(20.0, 0.0, 0.0)) < 1e-6,
        "{from:?}"
    );
    assert!(to.distance_to(Point3::new(20.0, 7.0, 0.0)) < 1e-6, "{to:?}");
    let reached = reach_lanelet2(&map);
    assert_eq!(reached.lanes_carrying, 2);
    assert_eq!(reached.with_ref_line, 2);
    assert_eq!(reached.orphans, 0);
}

/// Two junctions joined connector to connector: a light the document names over
/// the second junction's connector is not walked back through the first junction
/// onto the road that enters *it* — that road stops at the first junction's mouth.
/// With no approach of its own junction to move to, it governs its lane as named.
/// (Before, the walk crossed into the first junction and put the light on road 1.)
#[test]
fn a_light_is_not_moved_onto_the_approaches_of_another_junction() {
    let right = |id: i64| {
        od_lane(
            id,
            &format!(r#"<link><predecessor id="{id}"/><successor id="{id}"/></link>"#),
        )
    };
    let document = od_document(&[
        od_road(
            "1",
            "-1",
            (0.0, 100.0),
            r#"<successor elementType="junction" elementId="20"/>"#,
            "right",
            &[od_lane(-1, "")],
            "",
        ),
        od_road(
            "200",
            "20",
            (100.0, 10.0),
            r#"<predecessor elementType="road" elementId="1" contactPoint="end"/><successor elementType="road" elementId="100" contactPoint="start"/>"#,
            "right",
            &[right(-1)],
            "",
        ),
        od_road(
            "100",
            "10",
            (110.0, 10.0),
            r#"<predecessor elementType="road" elementId="200" contactPoint="end"/><successor elementType="road" elementId="2" contactPoint="start"/>"#,
            "right",
            &[right(-1)],
            r#"<signals><signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-1" toLane="-1"/></signalReference></signals>"#,
        ),
        od_road(
            "2",
            "-1",
            (120.0, 100.0),
            r#"<predecessor elementType="junction" elementId="10"/>"#,
            "right",
            &[od_lane(-1, "")],
            "",
        ),
        r#"<junction id="20" name="first">
    <connection id="0" incomingRoad="1" connectingRoad="200" contactPoint="start"><laneLink from="-1" to="-1"/></connection>
  </junction>
  <junction id="10" name="second">
    <connection id="0" incomingRoad="200" connectingRoad="100" contactPoint="start"><laneLink from="-1" to="-1"/></connection>
  </junction>"#
            .to_owned(),
    ]);
    // The IR validates no connection from one junction's connector into another's,
    // so the reading itself is what is checked.
    let Imported {
        map,
        approximations: notes,
        ..
    } = from_xml(&document).expect("the document reads");
    let map = map.as_map();
    let light = map
        .objects
        .iter()
        .find(|object| object.kind.is_traffic_light())
        .unwrap_or_else(|| panic!("the light is read: {notes:#?}"));
    let inside: Vec<LaneId> = map
        .lanes_of(&RoadId::new("100"))
        .into_iter()
        .map(|lane| lane.id.clone())
        .collect();
    assert_eq!(light.lanes, inside, "{notes:#?}");
    assert!(
        notes
            .iter()
            .any(|note| note.contains("no lane outside it leads into")),
        "{notes:#?}"
    );
}

/// Every export but Lanelet2's, OpenDRIVE's and SUMO's, which have checks of
/// their own: each takes the map as it takes any other. CARLA's meshes too, when
/// `carla`.
fn every_other_export(map: &ValidatedMap, carla: bool) {
    roadgen_osm::to_xml(map).expect("OpenStreetMap writes");
    let clip = roadgen_clipgt::ClipConfig::default();
    roadgen_clipgt::to_layers(map, &clip).expect("ClipGT writes");
    let scene = roadgen_gpudrive::SceneConfig::default();
    roadgen_gpudrive::to_scene(map, &scene).expect("GPUDrive writes");
    if carla {
        let package = roadgen_carla::PackageConfig::default();
        assert!(
            !roadgen_carla::to_meshes(map, &package).is_empty(),
            "CARLA meshes"
        );
    }
}

/// The document's ids of the signals an IR object was read from.
fn imported_trace_names(trace: &Trace, object: &ObjectId) -> Vec<String> {
    trace
        .links_of(&IrRef::Object(object.clone()))
        .filter_map(|link| link.local.strip_prefix("signal:").map(str::to_owned))
        .collect()
}

/// The same question of a real CARLA town. Not run by default: it needs the
/// town's OpenDRIVE, dumped from CARLA and put through the sanitising CARLA's own
/// reader needs no help with but a strict one does (carla_driver_interface's
/// `sanitize_opendrive`). Point `ROADGEN_CARLA_TOWN` at it and run
/// `cargo test -p roadgen-integration-tests --test junction_lights -- --ignored --nocapture`.
#[test]
#[ignore = "needs a CARLA town's OpenDRIVE in ROADGEN_CARLA_TOWN"]
fn a_carla_town_hands_autoware_every_light_on_its_approaches() {
    let path = std::env::var("ROADGEN_CARLA_TOWN").expect("ROADGEN_CARLA_TOWN names the town");
    let Imported {
        map,
        approximations,
        trace,
    } = roadgen_opendrive::read(&path).expect("the town reads");
    for note in &approximations {
        println!("note: {note}");
    }
    let map = map.validate().expect("the town validates");

    let lights: Vec<&roadgen_core::semantics::MapObject> = map
        .objects
        .iter()
        .filter(|object| object.kind.is_traffic_light())
        .collect();
    let on_connectors = |lanes: &[LaneId]| {
        lanes
            .iter()
            .filter(|lane| {
                map.lane(lane)
                    .and_then(|lane| map.road(&lane.road))
                    .is_some_and(|road| road.is_connector())
            })
            .count()
    };
    let light_lanes: usize = lights.iter().map(|light| light.lanes.len()).sum();
    let light_inside: usize = lights.iter().map(|light| on_connectors(&light.lanes)).sum();
    let mut ruled: BTreeSet<&ObjectId> = BTreeSet::new();
    let mut rules_inside = 0;
    let mut without_stop_line = 0;
    let mut stop_lines = 0;
    for (lights, lines, lanes) in light_rules(&map) {
        ruled.extend(lights);
        rules_inside += on_connectors(lanes);
        without_stop_line += usize::from(lines.is_empty());
        stop_lines += lines.len();
    }
    let reached = reach_lanelet2(&map);
    println!(
        "lights {} (in a rule {}), lanes they govern {light_lanes} (inside a junction \
         {light_inside})",
        lights.len(),
        ruled.len()
    );
    println!(
        "traffic-light rules {} (without a stop line {without_stop_line}, stop lines \
         {stop_lines}), rule lanes {} (inside a junction {rules_inside}); regulatory elements \
         {} (referring to fewer than all their rule's lights {}), lanelets holding one {}, of \
         which with a stop_line ref_line {}",
        reached.rules,
        reached.lanes,
        reached.elements,
        reached.narrowed,
        reached.lanes_carrying,
        reached.with_ref_line
    );
    assert_eq!(
        reached.orphans, 0,
        "every traffic-light element is on a lanelet"
    );
    assert_eq!(light_inside, 0);
    assert_eq!(rules_inside, 0);
    assert_eq!(without_stop_line, 0);
    // A light no `<controller>` names is in no rule — the document says nothing
    // of what it switches with — and so has no regulatory element; Town10 has two,
    // halfway along a connecting road. Every light a controller names is ruled.
    let document = std::fs::read_to_string(&path).unwrap();
    let document = opendrive::core::OpenDrive::from_xml_str(&document).unwrap();
    let controlled: BTreeSet<String> = document
        .controller
        .iter()
        .flat_map(|controller| controller.control.iter())
        .map(|control| control.signal_id.clone())
        .collect();
    let named = |light: &&&roadgen_core::semantics::MapObject| {
        imported_trace_names(&trace, &light.id)
            .iter()
            .any(|signal| controlled.contains(signal))
    };
    let controlled_lights: Vec<_> = lights.iter().filter(named).collect();
    println!(
        "lights a controller names {}, and none names {}",
        controlled_lights.len(),
        lights.len() - controlled_lights.len()
    );
    assert!(controlled_lights
        .iter()
        .all(|light| ruled.contains(&light.id)));
    assert_eq!(reached.lanes_carrying, reached.lanes);
    assert_eq!(reached.with_ref_line, reached.lanes);
    assert_eq!(
        roadgen_opendrive::check(&map),
        Vec::<String>::new(),
        "OpenDRIVE writes it"
    );
    roadgen_opendrive::to_xml(&map).expect("OpenDRIVE writes");
    // Not CARLA's meshes: the terrain triangulation fails on Town10 as it did
    // before lights were read this way, which is a question for the surface.
    every_other_export(&map, false);
}

/// A light over one lane of a mouth and a stop sign over the other: the light's
/// line, drawn across its own lane, does not stop the sign's, which gets a line of
/// its own, and the sign's element names it as its `ref_line`.
#[test]
fn a_stop_sign_beside_a_light_at_one_mouth_gets_its_own_line() {
    let document = CARLA_SHAPED.replacen(
        r#"<signals>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-2" toLane="-1"/></signalReference>"#,
        r#"<signals>
      <signal s="0.0" t="-1.75" id="77" name="StopSign_9" dynamic="no" orientation="+" zOffset="0.0" type="206" subtype="-1" country="DE" height="0.0" width="3.5">
        <validity fromLane="-1" toLane="-1"/>
      </signal>
      <signalReference s="0.0" t="0.0" id="42" orientation="+"><validity fromLane="-2" toLane="-2"/></signalReference>"#,
        1,
    );
    assert_ne!(document, CARLA_SHAPED);
    let Imported {
        map,
        approximations: notes,
        ..
    } = from_xml(&document).expect("the document reads");
    let map = map.validate().unwrap_or_else(|error| panic!("{error}"));
    let signed = lane_of(&map, "1", 1);
    let lit = lane_of(&map, "1", 2);
    let crossing = |lane: &LaneId| -> Vec<ObjectId> {
        map.objects
            .iter()
            .filter(|object| object.kind == MapObjectKind::StopLine && object.lanes.contains(lane))
            .map(|object| object.id.clone())
            .collect()
    };
    let (sign_lines, light_lines) = (crossing(&signed), crossing(&lit));
    assert_eq!(sign_lines.len(), 1, "{notes:#?}");
    assert_eq!(light_lines.len(), 1, "{notes:#?}");
    assert_ne!(sign_lines, light_lines);

    let (loaded, trace) = reload_lanelet2_traced(&map);
    let all = loaded.regulatory_elements.all();
    let elements: Vec<_> = all
        .iter()
        .filter_map(as_regulatory_element)
        .filter(|element| element.attributes().read()["subtype"].value() == "traffic_sign")
        .collect();
    assert_eq!(elements.len(), 1);
    let ref_lines: Vec<i64> = elements[0]
        .parameters_for("ref_line")
        .iter()
        .filter_map(|parameter| match parameter {
            RuleParameter::LineString(line) => Some(line.id()),
            _ => None,
        })
        .collect();
    assert!(!ref_lines.is_empty(), "the sign stops at a line");
    let written: Vec<i64> = trace
        .links_of(&IrRef::Object(sign_lines[0].clone()))
        .filter_map(|link| link.local.strip_prefix("linestring:")?.parse().ok())
        .collect();
    assert_eq!(ref_lines, written, "the sign's own line");
}
