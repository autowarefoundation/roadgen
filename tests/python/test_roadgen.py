"""The Python front end.

These tests check the surface a user actually touches, and that it is a front end:
every result comes from the Rust core, and there is no second model of the map on
this side.
"""

import collections
import itertools
import json
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys
import textwrap
import xml.etree.ElementTree as ET

import pytest

import roadgen


def two_way():
    return [
        roadgen.Lane(width=3.5, direction="forward"),
        roadgen.Lane(width=3.5, direction="backward"),
    ]


@pytest.fixture
def joined(tmp_path):
    """The map from the design notes: two roads, a bend and a climb."""
    m = roadgen.Map()
    a = m.add_road(
        start=(0.0, 0.0, 10.0),
        end=(100.0, 0.0, 12.0),
        lanes=two_way(),
    )
    b = m.add_road(
        start=(100.0, 0.0, 12.0),
        end=(200.0, 50.0, 15.0),
        lanes=two_way(),
    )
    m.connect(a, b)
    return m


def test_the_worked_example_runs(tmp_path):
    """Exactly the script the design notes give as the completion condition."""
    m = roadgen.Map()
    a = m.add_road(
        start=(0.0, 0.0, 10.0),
        end=(100.0, 0.0, 12.0),
        lanes=[
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=3.5, direction="backward"),
        ],
    )
    b = m.add_road(
        start=(100.0, 0.0, 12.0),
        end=(200.0, 50.0, 15.0),
        lanes=[
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=3.5, direction="backward"),
        ],
    )
    m.connect(a, b)
    m.export_opendrive(str(tmp_path / "test.xodr"))
    m.export_lanelet2(str(tmp_path / "test.osm"))

    assert (tmp_path / "test.xodr").stat().st_size > 0
    assert (tmp_path / "test.osm").stat().st_size > 0


def test_the_opendrive_file_is_opendrive(joined, tmp_path):
    path = tmp_path / "map.xodr"
    joined.export_opendrive(str(path))
    root = ET.parse(path).getroot()

    assert root.tag == "OpenDRIVE"
    assert root.find("header").get("revMajor") == "1"
    assert root.find("header").get("revMinor") == "7"
    roads = root.findall("road")
    assert len(roads) == 2
    # The climb is in the elevation profile, not thrown away.
    elevation = roads[0].find("elevationProfile/elevation")
    assert float(elevation.get("a")) == pytest.approx(10.0)
    assert float(elevation.get("b")) == pytest.approx(0.02)


def test_the_lanelet2_file_is_an_osm_map(joined, tmp_path):
    path = tmp_path / "map.osm"
    joined.export_lanelet2(str(path))
    root = ET.parse(path).getroot()

    assert root.tag == "osm"
    lanelets = [
        relation
        for relation in root.findall("relation")
        if any(
            tag.get("k") == "type" and tag.get("v") == "lanelet"
            for tag in relation.findall("tag")
        )
    ]
    assert len(lanelets) == 4
    for lanelet in lanelets:
        roles = {member.get("role") for member in lanelet.findall("member")}
        assert {"left", "right"} <= roles

    # Every node carries the metric position Autoware's parsers read, and its height.
    nodes = root.findall("node")
    assert nodes
    for node in nodes:
        keys = {tag.get("k") for tag in node.findall("tag")}
        assert "local_x" in keys and "local_y" in keys


def test_topology_is_readable_from_python(joined):
    connections = joined.connections()
    assert len(connections) == 2
    assert ("lane/r0/0", "lane/r1/0") in connections
    # The opposing carriageway runs the other way.
    assert ("lane/r1/1", "lane/r0/1") in connections
    assert joined.successors("lane/r0/0") == ["lane/r1/0"]


def test_roads_can_be_named_and_lanes_addressed():
    m = roadgen.Map(name="named")
    road = m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(50.0, 0.0, 0.0),
        lanes=two_way(),
        name="main",
    )
    assert road.id == "road/main"
    assert road.lane_count == 2
    assert road.lane(0).id == "lane/main/0"
    assert [lane.index for lane in road.lanes()] == [0, 1]
    assert m.lane_ids() == ["lane/main/0", "lane/main/1"]


def test_a_junction_generates_connectors():
    m = roadgen.Map()
    trunk = m.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0),
        lanes=[roadgen.Lane(width=3.5)], name="trunk",
    )
    straight_on = m.add_road(
        start=(130.0, 0.0, 0.0), end=(230.0, 0.0, 0.0),
        lanes=[roadgen.Lane(width=3.5)], name="straight_on",
    )
    slip = m.add_road(
        start=(130.0, -25.0, 0.0), end=(200.0, -80.0, 0.0),
        lanes=[roadgen.Lane(width=3.5)], name="slip",
    )
    junction = m.add_junction("fork")
    m.connect(trunk, straight_on, junction=junction)
    m.connect(trunk, slip, junction=junction)

    # Two generated connector roads on top of the three the caller added.
    assert len(m.road_ids()) == 5
    first_hop = m.successors("lane/trunk/0")
    assert len(first_hop) == 2
    reached = [lane for hop in first_hop for lane in m.successors(hop)]
    assert sorted(reached) == ["lane/slip/0", "lane/straight_on/0"]
    assert m.format_warnings() == []


def crossroads(ends):
    """Four approaches pointing at a shared centre, joined by the given ends."""
    m = roadgen.Map()
    arms = {}
    for name, start, end in (
        ("north", (0.0, 70.0, 0.0), (0.0, 14.0, 0.0)),
        ("east", (70.0, 0.0, 0.0), (14.0, 0.0, 0.0)),
        ("south", (0.0, -70.0, 0.0), (0.0, -14.0, 0.0)),
        ("west", (-70.0, 0.0, 0.0), (-14.0, 0.0, 0.0)),
    ):
        arms[name] = m.add_road(start=start, end=end, lanes=two_way(), name=name)
    junction = m.add_junction("x")
    for a, b in itertools.combinations(arms, 2):
        # `ends=None` means "don't pass it", so the default can be tested too.
        if ends is None:
            m.connect(arms[a], arms[b], junction=junction)
        else:
            m.connect(arms[a], arms[b], junction=junction, ends=ends)
    return m, arms


def connector_reach(m, arms):
    """How far the generated connectors stray from the junction's centre."""
    connectors = [
        lane
        for lane in m.lane_ids()
        if not any(lane.startswith(f"lane/{name}/") for name in arms)
    ]
    assert len(connectors) == 12, "one connector per movement"
    return max(
        max(max(abs(x), abs(y)) for x, y, _ in m.lane_centerline(lane))
        for lane in connectors
    )


def test_approaches_that_meet_end_to_end_can_say_so():
    # Every arm points at the centre, so every arm meets the joint at its end.
    m, arms = crossroads(("end", "end"))
    assert len(m.road_ids()) == 16, "four arms and twelve connectors"
    # The approaches stop 14 m out, so the connectors belong inside that circle.
    assert connector_reach(m, arms) <= 14.0 + 1e-6
    assert m.format_warnings() == []


def test_the_default_still_joins_one_road_into_the_next():
    # `connect` without `ends` is unchanged: the end of one road, the start of the
    # next. On approaches that all point inwards that is the wrong pairing, and it
    # shows up as connectors running out to the arms' far tips rather than as an
    # error — which is exactly why `ends` has to be sayable.
    m, arms = crossroads(("end", "start"))
    assert connector_reach(m, arms) > 70.0

    default, _ = crossroads(None)
    assert default.connections() == m.connections()


def test_a_lane_list_written_left_to_right_is_caught_at_the_join():
    # Lanes are listed outwards from the reference line on each side. Listed left to
    # right instead, the pavement takes the rank next to the centre, no lane of one
    # arm pairs with the other's, and `connect` says so at the call — rather than
    # returning nothing and leaving validation to fail on the corner pavements.
    def left_to_right():
        return [
            roadgen.Lane(width=2.0, direction="backward", type_="sidewalk"),
            roadgen.Lane(width=3.5, direction="backward"),
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=2.0, direction="forward", type_="sidewalk"),
        ]

    m = roadgen.Map()
    west = m.add_road(start=(-70.0, 0.0, 0.0), end=(-14.0, 0.0, 0.0), lanes=left_to_right())
    south = m.add_road(start=(0.0, -70.0, 0.0), end=(0.0, -14.0, 0.0), lanes=left_to_right())
    junction = m.add_junction("x")
    with pytest.raises(ValueError, match="outwards from the reference line"):
        m.connect(west, south, junction=junction, ends=("end", "end"))

    # Written outwards, the same arms join and get their corner pavement.
    def outwards():
        return [
            roadgen.Lane(width=3.5, direction="backward"),
            roadgen.Lane(width=2.0, direction="backward", type_="sidewalk"),
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=2.0, direction="forward", type_="sidewalk"),
        ]

    m = roadgen.Map()
    west = m.add_road(start=(-70.0, 0.0, 0.0), end=(-14.0, 0.0, 0.0), lanes=outwards())
    south = m.add_road(start=(0.0, -70.0, 0.0), end=(0.0, -14.0, 0.0), lanes=outwards())
    junction = m.add_junction("x")
    assert len(m.connect(west, south, junction=junction, ends=("end", "end"))) == 2
    assert m.issues() == []


def test_an_unknown_road_end_is_refused():
    m = roadgen.Map()
    a = m.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=two_way(), name="a"
    )
    b = m.add_road(
        start=(100.0, 0.0, 0.0), end=(200.0, 0.0, 0.0), lanes=two_way(), name="b"
    )
    with pytest.raises(ValueError, match="'start' or 'end'"):
        m.connect(a, b, ends=("end", "middle"))


def test_a_polyline_road_keeps_its_gradient():
    m = roadgen.Map()
    m.add_road(
        points=[(0.0, 0.0, 0.0), (100.0, 0.0, 6.0), (200.0, 0.0, 6.0)],
        lanes=[roadgen.Lane(width=3.5)],
        name="hill",
    )
    heights = [point[2] for point in m.lane_centerline("lane/hill/0")]
    assert heights[0] == pytest.approx(0.0)
    assert heights[-1] == pytest.approx(6.0)


def test_a_polyline_that_bends_is_rounded_where_it_bends():
    # A vertex of a `points=` road is a corner, and a corner is what OpenDRIVE cannot
    # hold: it is rounded into an arc the way two roads meeting at an angle are.
    m = roadgen.Map()
    m.add_road(
        points=[(0.0, 0.0, 0.0), (60.0, 0.0, 1.0), (100.0, 30.0, 2.0), (160.0, 30.0, 3.0)],
        lanes=two_way(),
        name="wiggle",
    )
    m.add_crosswalk(m.add_road(start=(0.0, 100.0, 0.0), end=(50.0, 100.0, 0.0), lanes=two_way()), fraction=0.5)
    root = ET.fromstring(m.to_opendrive_xml())
    kinds = [list(geometry)[0].tag for geometry in root.find("road").iter("geometry")]
    assert kinds == ["line", "arc", "line", "arc", "line"]
    # The ends stay put; the bends are where the road leaves the chords.
    centre = m.lane_centerline("lane/wiggle/0")
    assert centre[0] == pytest.approx((0.0, -1.75, 0.0))
    assert centre[-1][0] == pytest.approx(160.0)

    # Too tight a corner for the road's width is refused, naming the vertex.
    m = roadgen.Map()
    m.add_road(points=[(0.0, 0.0, 0.0), (3.0, 0.0, 0.0), (3.0, 3.0, 0.0), (6.0, 3.0, 0.0)], lanes=two_way())
    with pytest.raises(ValueError, match="vertex 1"):
        m.validate()


def test_left_hand_traffic_puts_the_forward_lane_on_the_left():
    left = roadgen.Map(handedness="lht")
    left.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0),
        lanes=two_way(), name="main",
    )
    right = roadgen.Map(handedness="rht")
    right.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0),
        lanes=two_way(), name="main",
    )
    # Same input, mirrored cross-section.
    y_left = left.lane_centerline("lane/main/0")[0][1]
    y_right = right.lane_centerline("lane/main/0")[0][1]
    assert y_left == pytest.approx(1.75)
    assert y_right == pytest.approx(-1.75)


def test_regenerating_gives_byte_identical_files():
    def build():
        m = roadgen.Map(name="stable")
        a = m.add_road(
            start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0),
            lanes=two_way(), name="a",
        )
        b = m.add_road(
            start=(100.0, 0.0, 0.0), end=(200.0, 0.0, 0.0),
            lanes=two_way(), name="b",
        )
        m.connect(a, b)
        return m

    first, second = build(), build()
    assert first.lane_ids() == second.lane_ids()
    assert first.to_opendrive_xml() == second.to_opendrive_xml()
    assert first.to_lanelet2_osm() == second.to_lanelet2_osm()


def test_traffic_control_can_be_added():
    m = roadgen.Map()
    north = m.add_road(
        start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=two_way(), name="north",
    )
    east = m.add_road(
        start=(70.0, 0.0, 0.0), end=(14.0, 0.0, 0.0), lanes=two_way(), name="east",
    )
    junction = m.add_junction("x")
    m.connect_lanes(north.lane(0), east.lane(1), junction=junction)

    stop_line = m.add_stop_line(north.lane(0))
    light = m.add_traffic_light(north.lane(0), height=5.0)
    m.add_traffic_light_rule([light], [north.lane(0)], stop_line=stop_line)
    m.add_right_of_way([east.lane(0)], [north.lane(0)], stop_line=stop_line)
    m.add_crosswalk(north, fraction=0.8, width=4.0)
    # A Lanelet2 traffic sign says which sign it is in its subtype.
    m.add_traffic_sign(north.lane(0), code="de205", height=2.5)

    osm = m.to_lanelet2_osm()
    assert 'v="traffic_light"' in osm
    assert 'v="right_of_way"' in osm
    assert 'v="stop_line"' in osm
    assert 'v="crosswalk"' in osm
    assert 'v="traffic_sign"' in osm
    assert 'v="de205"' in osm


def test_a_bad_lane_width_is_refused_at_the_boundary():
    with pytest.raises(ValueError, match="greater than zero"):
        roadgen.Lane(width=0.0)
    with pytest.raises(ValueError, match="greater than zero"):
        roadgen.Lane(width=-3.5)


def test_a_bad_direction_is_refused():
    with pytest.raises(ValueError, match="forward"):
        roadgen.Lane(width=3.5, direction="sideways")


def test_roads_that_do_not_meet_are_reported_not_exported(tmp_path):
    m = roadgen.Map()
    a = m.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=two_way(), name="a",
    )
    b = m.add_road(
        start=(140.0, 0.0, 0.0), end=(200.0, 0.0, 0.0), lanes=two_way(), name="b",
    )
    m.connect(a, b)

    issues = m.issues()
    assert any("do not meet" in issue for issue in issues)
    with pytest.raises(ValueError):
        m.export_opendrive(str(tmp_path / "broken.xodr"))


def test_a_split_without_a_junction_is_refused():
    m = roadgen.Map()
    a = m.add_road(
        start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=two_way(), name="a",
    )
    b = m.add_road(
        start=(100.0, 0.0, 0.0), end=(200.0, 0.0, 0.0), lanes=two_way(), name="b",
    )
    c = m.add_road(
        start=(100.0, 0.0, 0.0), end=(200.0, 80.0, 0.0), lanes=two_way(), name="c",
    )
    m.connect(a, b)
    with pytest.raises(ValueError, match="junction"):
        m.connect(a, c)


def test_an_alignment_chains_lines_bends_and_transitions():
    m = roadgen.Map()
    radius = 120.0
    al = roadgen.Alignment(start=(0.0, 0.0, 4.0), heading=0.0)
    al.line(80.0, rise=1.0)
    al.spiral(60.0, curvature_end=1 / radius, rise=1.0)
    al.arc(140.0, curvature=1 / radius, rise=2.0)
    al.spiral(60.0, curvature_end=0.0, rise=1.0)
    al.line(80.0, rise=1.0)

    # The alignment tracks where it has got to, so the caller never restates it.
    assert al.curvature == pytest.approx(0.0)
    # Each transition turns by half its length times the bend's curvature, and the
    # bend by all of its: (60/2 + 140 + 60/2) / radius.
    assert al.heading == pytest.approx(200.0 / radius, abs=1e-6)
    assert al.point[2] == pytest.approx(10.0)

    m.add_road(lanes=two_way(), alignment=al, name="sweep")
    assert m.format_warnings() == []

    # The transitions reach OpenDRIVE as spirals, not as chains of line segments.
    root = ET.fromstring(m.to_opendrive_xml())
    kinds = [
        child.tag
        for geometry in root.findall("road/planView/geometry")
        for child in geometry
    ]
    assert kinds == ["line", "spiral", "arc", "spiral", "line"]

    # And the lane centreline really follows the bend.
    centre = m.lane_centerline("lane/sweep/0")
    assert centre[0][2] == pytest.approx(4.0, abs=1e-6)
    assert centre[-1][1] > 20.0


def test_a_banked_road_lifts_one_edge():
    m = roadgen.Map()
    al = roadgen.Alignment(start=(0.0, 0.0, 0.0), heading=0.0)
    al.line(50.0)
    al.arc(120.0, curvature=1 / 150)
    m.add_road(
        lanes=two_way(),
        alignment=al,
        name="bend",
        # Flat to 50 m, rolled to -0.06 rad by 100 m, held from there.
        superelevation=[(0.0, 0.0), (50.0, 0.0), (100.0, -0.06), (170.0, -0.06)],
    )

    root = ET.fromstring(m.to_opendrive_xml())
    rolls = root.findall("road/lateralProfile/superelevation")
    assert len(rolls) == 4
    assert float(rolls[2].get("a")) == pytest.approx(-0.06)

    # The two carriageways are no longer at the same height through the bend: the
    # right-hand one rides higher on the banked surface.
    forward_end = m.lane_centerline("lane/bend/0")[-1]
    backward_start = m.lane_centerline("lane/bend/1")[0]
    assert forward_end[2] > backward_start[2]


def test_a_road_cannot_take_two_geometries_at_once():
    m = roadgen.Map()
    al = roadgen.Alignment(start=(0.0, 0.0, 0.0))
    al.line(50.0)
    with pytest.raises(ValueError, match="exactly one"):
        m.add_road(lanes=two_way(), start=(0.0, 0.0, 0.0), end=(1.0, 0.0, 0.0), alignment=al)


def test_an_absurd_bank_is_refused():
    m = roadgen.Map()
    m.add_road(
        lanes=two_way(),
        start=(0.0, 0.0, 0.0),
        end=(100.0, 0.0, 0.0),
        name="wall",
        superelevation=[(0.0, 1.05)],
    )
    assert any("banked" in issue for issue in m.issues())
    with pytest.raises(ValueError):
        m.validate()


def test_a_lane_can_taper_without_becoming_two_lanes():
    m = roadgen.Map()
    m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(260.0, 0.0, 0.0),
        name="layby",
        lanes=[
            roadgen.Lane(width=3.5),
            roadgen.Lane(
                width=2.0,
                type_="shoulder",
                width_profile=[(0.0, 2.0), (60.0, 2.0), (100.0, 5.0), (200.0, 2.0)],
            ),
        ],
    )
    # Lanelet2 has no lanelet for a shoulder, and says so; nothing else is lost.
    assert [w for w in m.format_warnings() if "1 shoulder" not in w] == []
    assert len(m.format_warnings()) == 1

    # Still two lanes, and one lane section: a taper is a width, not a new section.
    assert m.lane_ids() == ["lane/layby/0", "lane/layby/1"]
    root = ET.fromstring(m.to_opendrive_xml())
    assert len(root.findall("road/lanes/laneSection")) == 1

    # The shoulder's centreline swings out as it widens and comes back.
    centre = m.lane_centerline("lane/layby/1")
    offsets = [abs(point[1]) for point in centre]
    assert max(offsets) == pytest.approx(6.0, abs=1e-6)
    assert offsets[0] == pytest.approx(4.5, abs=1e-6)
    assert offsets[-1] == pytest.approx(4.5, abs=1e-6)


def test_a_lane_that_ends_needs_a_new_cross_section():
    m = roadgen.Map()
    lanes = lambda n: [roadgen.Lane(width=3.5) for _ in range(n)]
    road = m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(320.0, 0.0, 0.0),
        name="wide",
        lanes=lanes(3),
        cross_sections=[(200.0, lanes(2))],
    )
    assert road.lane_count == 5
    assert m.format_warnings() == []

    # Two lane sections in the document, at the stations asked for.
    root = ET.fromstring(m.to_opendrive_xml())
    sections = root.findall("road/lanes/laneSection")
    assert [float(section.get("s")) for section in sections] == [
        pytest.approx(0.0),
        pytest.approx(200.0),
    ]
    assert len(sections[0].findall("right/lane")) == 3
    assert len(sections[1].findall("right/lane")) == 2

    # The lanes that carry on are connected; the one that ends is not.
    assert m.successors("lane/wide/0") == ["lane/wide/3"]
    assert m.successors("lane/wide/1") == ["lane/wide/4"]
    assert m.successors("lane/wide/2") == []


def test_a_lane_dropped_from_the_middle_does_not_hand_its_traffic_to_the_shoulder():
    m = roadgen.Map()
    left = roadgen.Lane(width=3.5)
    middle = roadgen.Lane(width=3.5)
    outer = roadgen.Lane(width=3.5)
    shoulder = roadgen.Lane(width=3.5, type_="shoulder")
    m.add_road(
        lanes=[left, middle, outer, shoulder],
        cross_sections=[(200.0, [left, middle, shoulder])],
        start=(0.0, 0.0, 0.0),
        end=(300.0, 0.0, 0.0),
        name="drop",
    )
    assert m.issues() == []
    # The two lanes that carry on are connected; the one that ends, and the shoulder
    # that has moved into its place, are not.
    assert sorted(m.connections()) == [
        ("lane/drop/0", "lane/drop/4"),
        ("lane/drop/1", "lane/drop/5"),
    ]
    assert m.successors("lane/drop/2") == []


def test_a_width_of_zero_is_refused_wherever_it_is_written():
    with pytest.raises(ValueError, match="greater than zero"):
        roadgen.Lane(width=3.5, width_profile=[(0.0, 3.5), (100.0, 0.0)])
    with pytest.raises(ValueError, match="taper"):
        roadgen.Lane(width=3.5, width_profile=[(0.0, 3.5)], taper="wobbly")


def test_traffic_control_reaches_opendrive_too():
    m = roadgen.Map()
    north = m.add_road(
        start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=two_way(), name="north",
    )
    east = m.add_road(
        start=(70.0, 0.0, 0.0), end=(14.0, 0.0, 0.0), lanes=two_way(), name="east",
    )
    junction = m.add_junction("x")
    m.connect_lanes(north.lane(0), east.lane(1), junction=junction)
    m.connect_lanes(east.lane(0), north.lane(1), junction=junction)

    stop_line = m.add_stop_line(north.lane(0))
    light = m.add_traffic_light(north.lane(0), height=5.0)
    m.add_traffic_light_rule([light], [north.lane(0)], stop_line=stop_line)
    m.add_right_of_way([east.lane(0)], [north.lane(0)], stop_line=stop_line)
    m.add_crosswalk(north, fraction=0.6, width=4.0)
    m.add_traffic_sign(north.lane(0), code="de206")

    root = ET.fromstring(m.to_opendrive_xml())

    # The light and the sign are signals on the road they govern, and the light is
    # five metres above the surface, over the middle of its lane.
    signals = root.findall("road/signals/signal")
    assert len(signals) == 2
    by_type = {signal.get("type"): signal for signal in signals}
    assert "de206" in by_type
    light_element = by_type["1000001"]
    # OpenDRIVE spells this one "yes"/"no", not "true"/"false".
    assert light_element.get("dynamic") == "yes"
    assert float(light_element.get("zOffset")) == pytest.approx(5.0, abs=1e-6)
    assert float(light_element.get("t")) == pytest.approx(-1.75, abs=1e-6)
    validity = light_element.find("validity")
    assert validity.get("fromLane") == "-1" and validity.get("toLane") == "-1"

    # The stop line and the crosswalk are objects.
    objects = root.findall("road/objects/object")
    kinds = {obj.get("type") for obj in objects}
    assert kinds == {"roadMark", "crosswalk"}
    crosswalk = next(obj for obj in objects if obj.get("type") == "crosswalk")
    # Written the way CARLA reads a crosswalk: local corners about a pivot turned a
    # quarter turn, the ring closed by repeating its first corner.
    corners = crosswalk.findall("outline/cornerLocal")
    assert len(corners) == 5 and corners[0].attrib == corners[-1].attrib
    assert float(crosswalk.get("hdg")) == pytest.approx(math.pi / 2)

    # And the right-of-way rule becomes a junction priority.
    assert root.findall("junction/priority")


def test_an_mgrs_map_reports_grid_coordinates():
    m = roadgen.Map(origin=(35.68, 139.76, 0.0), projection="mgrs")
    m.add_road(
        start=(0.0, 0.0, 0.0), end=(200.0, 0.0, 2.0), lanes=two_way(), name="main",
    )
    assert m.format_warnings() == []

    # The square's reference, for Autoware's map_projector_info.
    grid = m.mgrs_grid()
    assert grid is not None and grid.startswith("54S")

    # The map is built about (0, 0), but its nodes say where they are in the square.
    root = ET.fromstring(m.to_lanelet2_osm())
    for node in root.findall("node"):
        local = {tag.get("k"): float(tag.get("v")) for tag in node.findall("tag")}
        assert 0.0 <= local["local_x"] < 100_000.0
        assert 0.0 <= local["local_y"] < 100_000.0
        assert local["local_x"] > 1000.0

    # A map that does not use MGRS has no grid, and reports its own metres.
    plain = roadgen.Map(origin=(35.68, 139.76, 0.0))
    plain.add_road(
        start=(0.0, 0.0, 0.0), end=(200.0, 0.0, 2.0), lanes=two_way(), name="main",
    )
    assert plain.mgrs_grid() is None
    root = ET.fromstring(plain.to_lanelet2_osm())
    values = [
        float(tag.get("v"))
        for node in root.findall("node")
        for tag in node.findall("tag")
        if tag.get("k") == "local_x"
    ]
    assert max(values) < 1000.0


def test_a_map_that_leaves_its_mgrs_square_is_reported():
    m = roadgen.Map(origin=(35.68, 139.76, 0.0), projection="mgrs")
    m.add_road(
        start=(0.0, 0.0, 0.0), end=(150_000.0, 0.0, 0.0), lanes=two_way(), name="long",
    )
    assert any("MGRS square" in warning for warning in m.format_warnings())
    with pytest.raises(RuntimeError, match="MGRS square"):
        m.to_lanelet2_osm()


# --------------------------------------------------------------------------- #
# ClipGT
#
# These read the written directory the way ClipGTLoader reads one — the same file
# names, the same columns, the same keys reached through — so that a test failing
# here means a Cosmos reader would have failed too.
# --------------------------------------------------------------------------- #


def clipgt_map():
    """A graded, signalised crossroads: something with every layer in it."""
    m = roadgen.Map(name="demo town")
    arms = {}
    for name, start, end in (
        ("north", (0.0, 70.0, 4.0), (0.0, 14.0, 1.0)),
        ("east", (70.0, 0.0, 0.0), (14.0, 0.0, 1.0)),
        ("south", (0.0, -70.0, 0.0), (0.0, -14.0, 1.0)),
        ("west", (-70.0, 0.0, 2.0), (-14.0, 0.0, 1.0)),
    ):
        arms[name] = m.add_road(start=start, end=end, lanes=two_way(), name=name)
    junction = m.add_junction("x")
    for a, b in itertools.combinations(arms, 2):
        m.connect(arms[a], arms[b], junction=junction, ends=("end", "end"))

    approach = arms["north"].lane(0)
    stop_line = m.add_stop_line(approach)
    light = m.add_traffic_light(approach, height=5.0)
    m.add_traffic_light_rule([light], [approach], stop_line=stop_line)
    m.add_traffic_sign(approach, code="STOP", height=2.4)
    m.add_crosswalk(arms["north"], fraction=0.82, width=4.0)
    return m


def read_layer(directory, clip_id, layer):
    pd = pytest.importorskip("pandas")
    pytest.importorskip("pyarrow")
    return pd.read_parquet(directory / f"{clip_id}.{layer}.parquet")


def test_a_clipgt_directory_is_one_a_reader_would_accept(tmp_path):
    pytest.importorskip("pyarrow")
    clip_id = clipgt_map().export_clipgt(tmp_path)
    # The name comes from the map's, reduced to something a file name can hold.
    assert clip_id == "demo_town"

    # `can_load` looks for exactly these two before it looks at anything else.
    for required in ("calibration_estimate", "egomotion_estimate"):
        assert (tmp_path / f"{clip_id}.{required}.parquet").is_file()

    # And the calibration's first row parses as a rig, which is how it is read.
    calibration = read_layer(tmp_path, clip_id, "calibration_estimate")
    rig = json.loads(str(calibration.iloc[0]["calibration_estimate"]["rig_json"]))
    assert rig["rig"]["sensors"] == [], "the IR knows nothing about cameras"


def test_clipgt_lanes_are_read_as_two_rails_with_heights(tmp_path):
    pytest.importorskip("pyarrow")
    m = clipgt_map()
    clip_id = m.export_clipgt(tmp_path)
    lanes = read_layer(tmp_path, clip_id, "lane")

    heights = []
    for _, row in lanes.iterrows():
        lane = row["lane"]
        for side in ("left_rail", "right_rail"):
            assert side in lane and lane[side] is not None
            points = [(pt["x"], pt["y"], pt["z"]) for pt in lane[side]]
            assert len(points) >= 2
            heights.extend(z for _, _, z in points)

    # The arms run downhill into the junction from 4 m, 2 m and 0 m, so a rail that
    # came out flat would mean the third dimension had been dropped somewhere.
    assert max(heights) - min(heights) > 3.0


def test_a_clipgt_ego_track_drives_the_map(tmp_path):
    pytest.importorskip("pyarrow")
    clip_id = clipgt_map().export_clipgt(tmp_path, speed=15.0, frame_rate=10.0)
    ego = read_layer(tmp_path, clip_id, "egomotion_estimate")

    stamps, positions = [], []
    for _, row in ego.iterrows():
        motion, key = row["egomotion_estimate"], row["key"]
        location, orientation = motion["location"], motion["orientation"]
        positions.append((location["x"], location["y"], location["z"]))
        stamps.append(key["timestamp_micros"])
        norm = sum(orientation[axis] ** 2 for axis in ("x", "y", "z", "w")) ** 0.5
        assert abs(norm - 1.0) < 1e-9, "orientations are unit quaternions"

    assert len(stamps) > 2
    assert all(b - a == 100_000 for a, b in zip(stamps, stamps[1:]))
    # It goes somewhere, and it goes downhill: the route starts on a graded arm.
    start, finish = positions[0], positions[-1]
    assert (start[0] - finish[0]) ** 2 + (start[1] - finish[1]) ** 2 > 100.0
    assert abs(start[2] - finish[2]) > 0.5


def test_clipgt_traffic_control_reaches_its_own_layers(tmp_path):
    pytest.importorskip("pyarrow")
    clip_id = clipgt_map().export_clipgt(tmp_path)

    lights = read_layer(tmp_path, clip_id, "traffic_light")
    assert len(lights) == 1
    centre = lights.iloc[0]["traffic_light"]["center"]
    assert centre["z"] > 4.9, "a light hangs above the road"

    signs = read_layer(tmp_path, clip_id, "traffic_sign")
    assert signs.iloc[0]["traffic_sign"]["category"] == "STOP"

    assert len(read_layer(tmp_path, clip_id, "wait_line")) == 1
    crossing = read_layer(tmp_path, clip_id, "crosswalk").iloc[0]["crosswalk"]
    assert len(crossing["location"]) >= 4

    area = read_layer(tmp_path, clip_id, "intersection_area").iloc[0]
    assert len(area["intersection_area"]["location"]) >= 3


def test_clipgt_says_what_it_cannot_carry(tmp_path):
    m = clipgt_map()
    warnings = m.clipgt_warnings()
    assert any("topology" in warning for warning in warnings)
    # And it stays out of the general warnings, which are about the other two
    # formats and would otherwise be noise for a caller who never writes a clip.
    assert m.format_warnings() == []


def test_a_clip_id_that_would_escape_the_directory_is_refused(tmp_path):
    with pytest.raises(RuntimeError, match="clip id"):
        clipgt_map().export_clipgt(tmp_path, clip_id="../escape")


def write_scenario(tmp_path, text):
    path = tmp_path / "scenario.yaml"
    path.write_text(textwrap.dedent(text))
    return path


def test_a_scenario_file_sets_the_route_and_the_rig(tmp_path):
    pytest.importorskip("pyarrow")
    m = clipgt_map()
    scenario = write_scenario(
        tmp_path,
        """\
        clip_id: from_yaml
        frame_rate: 10.0
        speed: 9.0

        route:
          start: lane/east/0

        sensors:
          - name: camera:front_wide_120fov
            position: [1.7, 0.0, 1.45]
            width: 1920
            height: 1080
            fov_degrees: 120.0
        """,
    )
    out = tmp_path / "clip"
    assert m.export_clipgt(out, scenario=scenario) == "from_yaml"

    # The rig reached the calibration table.
    calibration = read_layer(out, "from_yaml", "calibration_estimate")
    rig = json.loads(str(calibration.iloc[0]["calibration_estimate"]["rig_json"]))
    sensors = rig["rig"]["sensors"]
    assert len(sensors) == 1
    assert sensors[0]["name"] == "camera:front_wide_120fov"
    assert sensors[0]["nominalSensor2Rig_FLU"]["t"] == [1.7, 0.0, 1.45]
    assert sensors[0]["properties"]["width"] == "1920"

    # The route is the one the file named: the east arm points at the junction from
    # (70, 0), which is nowhere near where a default route would have started.
    ego = read_layer(out, "from_yaml", "egomotion_estimate")
    first = ego.iloc[0]["egomotion_estimate"]["location"]
    assert abs(first["x"] - 70.0) < 1.0 and abs(first["y"] - 1.75) < 1.0

    # At 10 Hz, as asked.
    stamps = [row["key"]["timestamp_micros"] for _, row in ego.iterrows()]
    assert all(b - a == 100_000 for a, b in zip(stamps, stamps[1:]))

    # And the camera got a frame per pose.
    frames = json.loads((out / "from_yaml.camera_front_wide_120fov.json").read_text())
    assert [frame["timestamp"] for frame in frames] == stamps


def test_arguments_override_the_scenario_file(tmp_path):
    pytest.importorskip("pyarrow")
    m = clipgt_map()
    scenario = write_scenario(tmp_path, "clip_id: from_yaml\nspeed: 9.0\n")
    out = tmp_path / "clip"
    # What is passed wins; what is not keeps the file's value.
    assert m.export_clipgt(out, scenario=scenario, clip_id="override") == "override"
    assert (out / "override.egomotion_estimate.parquet").is_file()


def test_a_scenario_with_a_mistyped_key_is_refused(tmp_path):
    scenario = write_scenario(tmp_path, "speed_kph: 40.0\n")
    with pytest.raises(ValueError, match="speed_kph"):
        clipgt_map().export_clipgt(tmp_path / "clip", scenario=scenario)


def test_a_scenario_route_is_checked_against_the_map(tmp_path):
    m = clipgt_map()
    scenario = write_scenario(tmp_path, "route:\n  start: lane/nowhere/0\n")
    warnings = m.clipgt_warnings(scenario=scenario)
    assert any("lane/nowhere/0" in warning for warning in warnings)
    with pytest.raises(RuntimeError, match="lane/nowhere/0"):
        m.export_clipgt(tmp_path / "clip", scenario=scenario)


# --------------------------------------------------------------------------- #
# Plain OpenStreetMap
# --------------------------------------------------------------------------- #


def test_the_osm_export_is_osm_not_lanelet2(tmp_path):
    m = clipgt_map()
    path = tmp_path / "town.osm"
    m.export_osm(path)
    root = ET.fromstring(path.read_text())

    assert root.get("generator") == "roadgen"
    ways = {
        way.get("id"): {tag.get("k"): tag.get("v") for tag in way.findall("tag")}
        for way in root.findall("way")
    }
    # One `highway` way per arm, which is the thing a router looks for and the thing
    # the Lanelet2 file does not have.
    roads = [tags for tags in ways.values() if "highway" in tags and tags["highway"] != "footway"]
    assert len(roads) == 4
    for tags in roads:
        assert tags["highway"] == "residential"
        assert tags["lanes"] == "2"
        assert tags["oneway"] == "no"

    # The Lanelet2 file of the same map has no `highway` tag anywhere.
    assert "highway" not in m.to_lanelet2_osm()


def test_the_osm_arms_meet_at_one_node():
    # Its own map, with a real origin, so that the junction node's latitude and
    # longitude are worth asserting rather than being the zero the default gives.
    m = roadgen.Map(name="tokyo", origin=(35.68, 139.76, 0.0))
    arms = {}
    for name, start, end in (
        ("north", (0.0, 70.0, 0.0), (0.0, 14.0, 0.0)),
        ("east", (70.0, 0.0, 0.0), (14.0, 0.0, 0.0)),
        ("south", (0.0, -70.0, 0.0), (0.0, -14.0, 0.0)),
        ("west", (-70.0, 0.0, 0.0), (-14.0, 0.0, 0.0)),
    ):
        arms[name] = m.add_road(start=start, end=end, lanes=two_way(), name=name)
    junction = m.add_junction("x")
    for a, b in itertools.combinations(arms, 2):
        m.connect(arms[a], arms[b], junction=junction, ends=("end", "end"))
    root = ET.fromstring(m.to_osm_xml())

    arms = [
        [nd.get("ref") for nd in way.findall("nd")]
        for way in root.findall("way")
        if any(tag.get("k") == "name" for tag in way.findall("tag"))
    ]
    assert len(arms) == 4
    shared = set(arms[0]).intersection(*(set(arm) for arm in arms[1:]))
    assert len(shared) == 1, "every arm reaches the junction's node"

    # Which is at the crossing, not at the average of the arms' ends.
    junction = shared.pop()
    node = next(n for n in root.findall("node") if n.get("id") == junction)
    assert abs(float(node.get("lat")) - 35.68) < 1e-7
    assert abs(float(node.get("lon")) - 139.76) < 1e-7


def test_osm_says_what_it_cannot_carry():
    m = clipgt_map()
    warnings = m.osm_warnings()
    assert any("lane geometry" in warning for warning in warnings)
    assert any("ele" in warning for warning in warnings), "the arms are at different heights"
    # And it stays out of the general warnings, which are about the two XML formats.
    assert m.format_warnings() == []


# --------------------------------------------------------------------------- #
# SUMO
# --------------------------------------------------------------------------- #


def sumo_tools():
    """netconvert, and SUMO's own Python library for reading what it builds.

    A test that says "SUMO can read this" has to be SUMO reading it. When the tools
    are not installed the test skips, unless ``ROADGEN_REQUIRE_SUMO`` is set — which
    CI does set, so the check never quietly stops running.
    """
    netconvert = shutil.which("netconvert")
    if netconvert is None and os.environ.get("SUMO_HOME"):
        candidate = pathlib.Path(os.environ["SUMO_HOME"]) / "bin" / "netconvert"
        netconvert = str(candidate) if candidate.is_file() else None
    try:
        import sumolib
    except ImportError:
        sumolib = None

    if netconvert is None or sumolib is None:
        missing = ", ".join(
            name
            for name, found in (("netconvert", netconvert), ("sumolib", sumolib))
            if found is None
        )
        if os.environ.get("ROADGEN_REQUIRE_SUMO"):
            raise AssertionError(f"ROADGEN_REQUIRE_SUMO is set but {missing} is not installed")
        pytest.skip(f"{missing} not installed")
    return netconvert, sumolib


def build_with_netconvert(m, directory, **options):
    """Exports, builds with netconvert, and hands back the network SUMO read."""
    netconvert, sumolib = sumo_tools()
    prefix = m.export_sumo(str(directory), **options)
    result = subprocess.run(
        [netconvert, "-c", f"{prefix}.netccfg"],
        cwd=directory,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, f"netconvert rejected the export:\n{result.stderr}"
    built = directory / f"{prefix}.net.xml"
    assert built.is_file()
    # sumolib is SUMO's own reader: if it accepts the file, SUMO accepts the file.
    return prefix, sumolib.net.readNet(str(built), withInternal=True)


def test_a_sumo_export_is_a_network_netconvert_builds(tmp_path):
    m = clipgt_map()
    prefix, net = build_with_netconvert(m, tmp_path)
    assert prefix == "demo_town"

    # Four arms, each carrying traffic both ways, and nothing else: the connectors
    # are movements across the junction rather than edges of their own.
    roads = sorted(edge.getID() for edge in net.getEdges() if edge.getFunction() != "internal")
    assert roads == [
        "east.bwd",
        "east.fwd",
        "north.bwd",
        "north.fwd",
        "south.bwd",
        "south.fwd",
        "west.bwd",
        "west.fwd",
    ]

    # The junction is where the arms would cross, and it is signalised because the
    # map puts a traffic light on the approach to it.
    junction = net.getNode("j_x")
    assert junction.getType() == "traffic_light"
    assert abs(junction.getCoord()[0]) < 0.05 and abs(junction.getCoord()[1]) < 0.05

    # And SUMO found a route through it, which is the thing a network is for.
    north = net.getEdge("north.fwd")
    reachable = {edge.getID() for edge in north.getOutgoing()}
    assert {"east.bwd", "south.bwd", "west.bwd"} <= reachable


def test_a_sumo_lane_is_where_the_export_says_it_is(tmp_path):
    m = clipgt_map()
    _prefix, net = build_with_netconvert(m, tmp_path)

    written = dict(m.sumo_lane_ids())
    assert written, "every drivable lane should reach the network"
    for lane_id, sumo_id in written.items():
        lane = net.getLane(sumo_id)
        shape = [(x, y) for x, y, *_ in lane.getShape3D()]
        centerline = [(x, y) for x, y, *_ in m.lane_centerline(lane_id)]
        # SUMO orders a lane the way traffic drives it, which for a lane running
        # against its road's reference line is the other way round.
        assert len(shape) == len(centerline)
        if shape[0] != pytest.approx(centerline[0], abs=0.02):
            centerline.reverse()
        for found, wanted in zip(shape, centerline):
            assert found == pytest.approx(wanted, abs=0.02)


def test_every_export_writes_a_trace_and_they_join_through_the_ir(tmp_path):
    m = clipgt_map()
    m.export_ir(str(tmp_path / "map.ir.json"))
    m.export_opendrive(str(tmp_path / "map.xodr"))
    m.export_lanelet2(str(tmp_path / "lanelet2_map.osm"))
    m.export_osm(str(tmp_path / "openstreetmap.osm"))
    prefix = m.export_sumo(str(tmp_path / "sumo"))
    clip = m.export_clipgt(str(tmp_path / "clip"))
    m.export_gpudrive(str(tmp_path / "scene.json"))
    traces = [
        "map.xodr.trace.json",
        "lanelet2_map.osm.trace.json",
        "openstreetmap.osm.trace.json",
        f"sumo/{prefix}.sumo.trace.json",
        f"clip/{clip}.clipgt.trace.json",
        "scene.json.trace.json",
    ]
    for name in traces:
        written = json.loads((tmp_path / name).read_text())
        assert written["schema"] == "roadgen-trace/1"
        assert written["links"], name

    t = roadgen.Trace.load(
        str(tmp_path / "map.ir.json"), *(str(tmp_path / name) for name in traces)
    )
    assert t.formats() == ["clipgt", "gpudrive", "lanelet2", "opendrive", "osm", "sumo"]

    # A lanelet, by its bare id, to the SUMO lane the export already reports for the
    # same IR lane.
    sumo_lanes = dict(m.sumo_lane_ids())
    checked = 0
    for lane in m.lane_ids():
        lanelets = [link for link in t.from_ir(lane, "lanelet2") if link["role"] == "lanelet"]
        if not lanelets or lane not in sumo_lanes:
            continue
        lanelet = int(lanelets[0]["ref"].split(":")[1])
        assert [link["ir"] for link in t.to_ir("lanelet2", lanelet) if link["role"] == "lanelet"] == [lane]
        answers = t.translate("lanelet2", lanelet, to="sumo")
        assert [answer["ref"] for answer in answers] == [f"lane:{sumo_lanes[lane]}"]
        assert answers[0]["via"] is None
        checked += 1
    assert checked >= 8


def test_a_sumo_export_can_hold_bends_to_their_curve_speed(tmp_path):
    m = roadgen.Map(name="bend")
    radius = 120.0
    al = roadgen.Alignment(start=(0.0, 0.0, 0.0), heading=0.0)
    al.line(80.0)
    al.spiral(60.0, curvature_end=1 / radius)
    al.arc(140.0, curvature=1 / radius)
    al.spiral(60.0, curvature_end=0.0)
    al.line(80.0)
    m.add_road(lanes=two_way(), alignment=al, name="sweep", speed_limit_kph=80.0)

    prefix, net = build_with_netconvert(m, tmp_path, curve_lateral_acceleration=2.0)
    roads = sorted(edge.getID() for edge in net.getEdges() if edge.getFunction() != "internal")
    assert roads == [
        "sweep.bwd", "sweep.bwd.p1", "sweep.bwd.p2",
        "sweep.fwd", "sweep.fwd.p1", "sweep.fwd.p2",
    ]
    bend = net.getEdge("sweep.fwd.p1").getSpeed()
    assert bend < (2.0 * (radius + 3.5)) ** 0.5
    assert net.getEdge("sweep.fwd").getSpeed() == pytest.approx(80.0 / 3.6, abs=0.01)

    # Every piece of a lane is traced back to it.
    written = json.loads((tmp_path / f"{prefix}.sumo.trace.json").read_text())
    pieces = {link["ref"] for link in written["links"] if link["ref"].startswith("lane:sweep.fwd")}
    assert {piece.split("_")[0] for piece in pieces} == {
        "lane:sweep.fwd", "lane:sweep.fwd.p1", "lane:sweep.fwd.p2",
    }

    with pytest.raises(RuntimeError, match="positive"):
        m.export_sumo(str(tmp_path / "bad"), curve_lateral_acceleration=0.0)


def test_a_sumo_export_can_let_bicycles_ride_the_sidewalks_both_ways(tmp_path):
    def street():
        return [
            roadgen.Lane(width=3.5, direction="backward"),
            roadgen.Lane(width=2.0, direction="backward", type_="sidewalk"),
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=2.0, direction="forward", type_="sidewalk"),
        ]

    m = roadgen.Map(name="cycling")
    west = m.add_road(start=(-70.0, 0.0, 0.0), end=(-14.0, 0.0, 0.0), lanes=street(), name="west")
    south = m.add_road(start=(0.0, -70.0, 0.0), end=(0.0, -14.0, 0.0), lanes=street(), name="south")
    m.connect(west, south, junction=m.add_junction("x"), ends=("end", "end"))

    # Off by default: the sidewalks are the pedestrians' alone.
    _, plain = build_with_netconvert(m, tmp_path / "plain")
    assert not any(".bike" in edge.getID() for edge in plain.getEdges())

    prefix, net = build_with_netconvert(m, tmp_path / "cycling", cycle_on_sidewalks=True)
    # Lane 0 of each carriageway is its kerb lane: the sidewalk.
    sidewalks = ["west.fwd_0", "west.bwd_0"]
    assert set(sidewalks) <= set(dict(m.sumo_lane_ids()).values())
    for sidewalk in sidewalks:
        edge, index = sidewalk.rsplit("_", 1)
        for way in ("", ".rev"):
            for piece in ("", ".p1"):
                cycleway = net.getEdge(f"{edge}.bike{index}{way}{piece}")
                assert cycleway.allows("bicycle") and cycleway.allows("pedestrian")
                assert not cycleway.allows("passenger")
        # The sidewalk lane itself still admits pedestrians only.
        assert not net.getLane(sidewalk).allows("bicycle")

    # The corner pavement is ridden both ways: west's forward sidewalk arrives at the
    # junction and south's backward one leaves it.
    rides = {
        (edge.getID(), to.getID()) for edge in net.getEdges() for to in edge.getOutgoing()
    }
    assert ("west.fwd.bike0.p1", "south.bwd.bike0") in rides
    assert ("south.bwd.bike0.rev.p1", "west.fwd.bike0.rev") in rides
    # Off the sidewalk onto the carriageway it runs beside, and off the carriageway
    # onto the sidewalk of the road it turns into. The 56 m carriageway is cut
    # halfway, where a bicycle changes between it and its sidewalk, so it reaches the
    # junction on its second piece.
    assert ("west.fwd.bike0.p1", "south.bwd") in rides
    assert ("west.fwd.p1", "south.bwd.bike0") in rides
    # And between junctions: on and off the road where it and its sidewalk are cut.
    assert ("west.fwd.bike0", "west.fwd.p1") in rides
    assert ("west.fwd", "west.fwd.bike0.p1") in rides
    # And back the other way at the dead end the west arm's sidewalk runs out to.
    assert ("west.fwd.bike0.rev.p1", "west.fwd.bike0") in rides


def test_an_export_can_be_told_not_to_write_its_trace(tmp_path):
    m = clipgt_map()
    m.export_lanelet2(str(tmp_path / "lanelet2_map.osm"), trace=False)
    m.export_sumo(str(tmp_path / "sumo"), trace=False)
    assert not (tmp_path / "lanelet2_map.osm.trace.json").exists()
    assert not list((tmp_path / "sumo").glob("*.trace.json"))


def test_two_networks_in_one_directory_keep_a_trace_each(tmp_path):
    first = clipgt_map()
    second = roadgen.Map(name="other town")
    second.add_road(start=(0.0, 0.0, 0.0), end=(50.0, 0.0, 0.0), lanes=two_way())
    prefixes = [m.export_sumo(str(tmp_path)) for m in (first, second)]
    assert prefixes[0] != prefixes[1]
    for prefix in prefixes:
        # Each still loads: the second export wrote beside the first, not over it.
        roadgen.Trace.load(str(tmp_path / f"{prefix}.sumo.trace.json"))


def test_a_trace_refuses_a_file_written_again_from_another_map(tmp_path):
    m = clipgt_map()
    m.export_lanelet2(str(tmp_path / "lanelet2_map.osm"))
    other = roadgen.Map()
    other.add_road(start=(0.0, 0.0, 0.0), end=(50.0, 0.0, 0.0), lanes=two_way())
    other.export_lanelet2(str(tmp_path / "lanelet2_map.osm"), trace=False)
    with pytest.raises(ValueError, match="has changed"):
        roadgen.Trace.load(str(tmp_path / "lanelet2_map.osm.trace.json"))
    # Still readable on purpose, for a trace whose files are elsewhere.
    roadgen.Trace.load(str(tmp_path / "lanelet2_map.osm.trace.json"), check_files=False)


def test_netconverts_internal_lanes_trace_back_to_the_junction_connectors(tmp_path):
    m = clipgt_map()
    prefix, net = build_with_netconvert(m, tmp_path)
    t = roadgen.Trace.load(str(tmp_path / f"{prefix}.sumo.trace.json"))
    traced, untraced = t.add_sumo_net(str(tmp_path / f"{prefix}.net.xml"))
    assert traced > 0

    connectors = {lane for lane in m.lane_ids() if lane.startswith("lane/x/")}
    internal = [
        lane.getID()
        for edge in net.getEdges()
        if edge.getFunction() == "internal" and edge.getID().startswith(":j_")
        for lane in edge.getLanes()
    ]
    reached = set()
    for lane in internal:
        irs = {link["ir"] for link in t.to_ir("sumo", lane) if link["ir"].startswith("lane/")}
        assert len(irs) == 1, (lane, irs)
        assert irs <= connectors
        reached |= irs
    assert reached == connectors


def test_sumo_says_what_it_cannot_carry():
    warnings = clipgt_map().sumo_warnings()
    assert any("markings" in warning for warning in warnings)
    assert any("fixed-time program of the export's own" in warning for warning in warnings)
    # And, as with the OpenStreetMap export, it stays out of the general warnings.
    assert clipgt_map().format_warnings() == []


# --------------------------------------------------------------------------- #
# RDS-HQ
#
# These open the tars with the standard library the way a WebDataset reader does —
# a member is `{clip}.{entry}`, decoded by its extension — so that a test failing
# here means the Cosmos-Drive-Dreams toolkit would have failed too.
# --------------------------------------------------------------------------- #


def read_rdshq(root, folder, clip_id):
    import tarfile

    entries = {}
    with tarfile.open(root / folder / f"{clip_id}.tar") as archive:
        for member in archive.getmembers():
            key, entry = member.name.split(".", 1)
            assert key == clip_id, member.name
            entries[entry] = archive.extractfile(member).read()
    return entries


def test_an_rdshq_clip_has_every_folder_the_renderer_opens(tmp_path):
    clip_id = clipgt_map().export_rdshq(tmp_path)
    assert clip_id == "demo_town"
    for layer in (
        "lanelines", "road_boundaries", "crosswalks", "road_markings",
        "wait_lines", "poles", "traffic_signs", "traffic_lights", "lanes",
    ):
        document = json.loads(read_rdshq(tmp_path, f"3d_{layer}", clip_id)[f"{layer}.json"])
        assert isinstance(document["labels"], list), layer
    for folder in ("pose", "vehicle_pose", "timestamp", "all_object_info",
                   "ftheta_intrinsic", "pinhole_intrinsic"):
        assert read_rdshq(tmp_path, folder, clip_id), folder
    assert (tmp_path / f"{clip_id}.rdshq.trace.json").is_file()


def test_rdshq_poses_and_intrinsics_load_as_numpy_arrays(tmp_path):
    np = pytest.importorskip("numpy")
    import io

    clip_id = clipgt_map().export_rdshq(tmp_path, speed=8.0)
    camera = "camera_front_wide_120fov"
    poses = read_rdshq(tmp_path, "pose", clip_id)
    names = sorted(name for name in poses if name.endswith(f".pose.{camera}.npy"))
    assert len(names) > 121, "long enough for one of the toolkit's videos"
    first = np.load(io.BytesIO(poses[names[0]]))
    assert first.shape == (4, 4)
    rotation = first[:3, :3]
    assert np.allclose(rotation.T @ rotation, np.eye(3))
    # OpenCV axes: y is down, so it points against the world's up.
    assert first[2, 1] < -0.9

    ftheta = np.load(io.BytesIO(read_rdshq(tmp_path, "ftheta_intrinsic", clip_id)[f"ftheta_intrinsic.{camera}.npy"]))
    assert ftheta.shape == (14,)
    assert list(ftheta[:4]) == [960.0, 540.0, 1920.0, 1080.0]


def test_rdshq_lines_and_lights_carry_what_the_renderer_reads(tmp_path):
    clip_id = clipgt_map().export_rdshq(tmp_path)

    def labels(layer):
        return json.loads(read_rdshq(tmp_path, f"3d_{layer}", clip_id)[f"{layer}.json"])["labels"]

    line = labels("lanelines")[0]["labelData"]["shape3d"]
    names = {attribute["name"]: attribute["enumsList"]["enumsList"][0] for attribute in line["attributes"]}
    assert names["colors"] in ("WHITE", "YELLOW")
    assert all(len(point) == 3 for point in line["polyline3d"]["vertices"])

    (light,) = labels("traffic_lights")
    corners = light["labelData"]["shape3d"]["cuboid3d"]["vertices"]
    assert len(corners) == 8
    assert sum(corner[2] for corner in corners) / 8 > 4.9, "a light hangs above the road"


def test_rdshq_says_what_the_toolkit_will_do(tmp_path):
    m = clipgt_map()
    warnings = m.rdshq_warnings()
    assert any("topology" in warning for warning in warnings)
    assert any("traffic_lights" in warning for warning in warnings), "one light reads as none"
    with pytest.raises(RuntimeError, match="clip id"):
        m.export_rdshq(tmp_path, clip_id="a.b")


# --------------------------------------------------------------------------- #
# GPUDrive
#
# A GPUDrive scene is JSON with no schema: what makes a file a scene is that the
# simulator's reader accepts it. So these read the written file the way that reader
# does — the keys it insists on, the arrays it steps through in parallel, the type
# strings it compares against — rather than asserting against the exporter's opinion
# of what it wrote. The map is the same signalised crossroads the ClipGT tests use.
# --------------------------------------------------------------------------- #


def export_scene(m, tmp_path, **arguments):
    path = tmp_path / "scene.json"
    m.export_gpudrive(path, **arguments)
    return json.loads(path.read_text())


def test_a_gpudrive_scene_holds_every_key_the_reader_insists_on(tmp_path):
    scene = export_scene(clipgt_map(), tmp_path)

    assert set(scene) >= {"name", "scenario_id", "objects", "roads", "metadata"}
    assert scene["name"] == "demo town"
    assert set(scene["metadata"]) >= {
        "sdc_track_index",
        "tracks_to_predict",
        "objects_of_interest",
    }
    assert scene["metadata"]["sdc_track_index"] == 0

    for obj in scene["objects"]:
        assert set(obj) >= {
            "position",
            "width",
            "length",
            "height",
            "id",
            "heading",
            "velocity",
            "valid",
            "goalPosition",
            "type",
        }
        assert obj["type"] in ("vehicle", "pedestrian", "cyclist")
        steps = len(obj["position"])
        assert steps == len(obj["heading"]) == len(obj["velocity"]) == len(obj["valid"])

    kinds = {road["type"] for road in scene["roads"]}
    assert kinds <= {
        "lane",
        "road_line",
        "road_edge",
        "crosswalk",
        "speed_bump",
        "stop_sign",
    }
    assert {"lane", "road_edge", "crosswalk", "stop_sign"} <= kinds
    for road in scene["roads"]:
        assert road["geometry"], "an element with no points is one the reader misreads"
        # The Waymo map-feature codes, gaps and all: 4 is not one of them.
        assert road["map_element_id"] in set(range(0, 21)) - {4} | {-1}
        assert all(set(point) == {"x", "y"} for point in road["geometry"])


def test_a_gpudrive_agent_drives_the_map(tmp_path):
    scene = export_scene(
        clipgt_map(), tmp_path, steps=30, time_step=0.1, speed=15.0, name="driven"
    )
    assert scene["name"] == "driven"

    agent = scene["objects"][0]
    assert len(agent["position"]) == 30
    assert all(agent["valid"])

    # 15 m/s at a tenth of a second is 1.5 m a step, measured on the ground: the arms
    # of this map are graded, and a track paced along the slope would fall short.
    steps = [
        ((b["x"] - a["x"]) ** 2 + (b["y"] - a["y"]) ** 2) ** 0.5
        for a, b in zip(agent["position"], agent["position"][1:])
    ]
    assert all(step == pytest.approx(1.5, abs=1e-2) for step in steps)
    assert sum(steps) == pytest.approx(29 * 1.5, abs=1e-2)

    # Thirty steps is 43.5 m of a route that is longer than that, so the goal — where
    # the route ends — is somewhere the agent has not reached yet.
    last = agent["position"][-1]
    assert set(agent["goalPosition"]) == {"x", "y"}
    assert agent["goalPosition"] != pytest.approx(last, abs=1.0)


def test_a_gpudrive_scenario_file_says_who_drives_and_where(tmp_path):
    m = clipgt_map()
    scenario = write_scenario(
        tmp_path,
        """\
        name: from_yaml
        scenario_id: from_yaml-1
        steps: 25

        agents:
          - type: vehicle
            speed: 9.0
            route:
              start: lane/east/0
          - type: cyclist
            speed: 4.0
            mark_as_expert: true
            of_interest: true
        """,
    )
    scene = export_scene(m, tmp_path, scenario=scenario)

    assert scene["name"] == "from_yaml"
    assert scene["scenario_id"] == "from_yaml-1"
    assert [obj["type"] for obj in scene["objects"]] == ["vehicle", "cyclist"]
    assert scene["objects"][1]["mark_as_expert"] is True
    assert len(scene["objects"][0]["position"]) == 25
    assert scene["metadata"]["objects_of_interest"] == [scene["objects"][1]["id"]]

    # The route reached the track: the east arm is driven inwards from (70, 0).
    start = scene["objects"][0]["position"][0]
    assert start["x"] == pytest.approx(70.0, abs=2.0)

    # And the same scene comes back as a string, for a caller who does not want a file.
    assert json.loads(m.to_gpudrive_json(scenario=scenario)) == scene


def test_a_gpudrive_scenario_with_an_unknown_key_is_refused(tmp_path):
    scenario = write_scenario(tmp_path, "speed: 3.0\n")
    with pytest.raises(ValueError, match="scenario"):
        clipgt_map().export_gpudrive(tmp_path / "scene.json", scenario=scenario)


def test_gpudrive_says_what_it_cannot_carry():
    m = clipgt_map()
    warnings = m.gpudrive_warnings()
    assert any("no z" in warning for warning in warnings)
    assert any("topology" in warning for warning in warnings)
    assert any("traffic-light element" in warning for warning in warnings)
    # And it stays out of the general warnings, which are about OpenDRIVE and
    # Lanelet2 and would otherwise be noise for a caller who never writes a scene.
    assert m.format_warnings() == []


# --------------------------------------------------------------------------- #
# Drawing what was written
# --------------------------------------------------------------------------- #


def test_every_export_can_be_drawn_back(tmp_path):
    """The `render_*` functions read the files, so they are a check on the files.

    Nothing here passes the map to the renderer: each picture is made from the bytes
    on disk, which is what makes an empty one worth failing over.
    """
    m = clipgt_map()
    m.export_opendrive(tmp_path / "map.xodr")
    m.export_sumo(tmp_path / "sumo")
    m.export_clipgt(tmp_path / "clip")
    m.export_gpudrive(tmp_path / "scene.json")

    pictures = {
        "OpenDRIVE": roadgen.render_opendrive(str(tmp_path / "map.xodr")),
        "SUMO": roadgen.render_sumo(str(tmp_path / "sumo")),
        "ClipGT": roadgen.render_clipgt(str(tmp_path / "clip")),
        "GPUDrive": roadgen.render_gpudrive(str(tmp_path / "scene.json")),
    }

    for name, svg in pictures.items():
        assert svg.startswith("<svg"), name
        assert svg.rstrip().endswith("</svg>"), name
        assert f"<title>{name}</title>" in svg
        # A document a browser will not draw is not a picture.
        ET.fromstring(svg)
        # Something was found. An empty picture parses and says nothing.
        assert "<polyline" in svg or "<polygon" in svg, name
        assert "nothing to draw" not in svg, name


def test_a_picture_explains_what_the_format_could_not_carry(tmp_path):
    m = clipgt_map()
    m.export_gpudrive(tmp_path / "scene.json")
    svg = roadgen.render_gpudrive(str(tmp_path / "scene.json"))
    # The same thing `gpudrive_warnings()` says, said to whoever is looking at the
    # picture rather than to whoever wrote the export.
    assert "no z" in svg


def test_drawing_a_file_that_is_not_there_says_so(tmp_path):
    with pytest.raises(RuntimeError):
        roadgen.render_opendrive(str(tmp_path / "nothing.xodr"))
    with pytest.raises(RuntimeError):
        roadgen.render_sumo(str(tmp_path / "no-such-directory"))


def test_drawing_a_file_that_is_not_the_format_says_so(tmp_path):
    path = tmp_path / "map.xodr"
    path.write_text("<not-opendrive/>")
    with pytest.raises(RuntimeError):
        roadgen.render_opendrive(str(path))


# --------------------------------------------------------------------------- #
# Reading an OpenDRIVE file back
# --------------------------------------------------------------------------- #


def test_an_opendrive_file_reads_back_as_the_map_that_wrote_it(joined, tmp_path):
    joined.export_opendrive(tmp_path / "map.xodr")
    back = roadgen.read_opendrive(str(tmp_path / "map.xodr"))
    # The same roads, lanes and movements — named after the file's ids now, since
    # a road's own name is not in the file — and the same file again, byte for
    # byte; the one warning is that a PROJ string has no altitude in it.
    assert back.road_ids() == ["road/0", "road/1"]
    assert len(back.lane_ids()) == len(joined.lane_ids())
    assert len(back.connections()) == len(joined.connections())
    # Byte for byte but for the last digits of a station recomputed along a bend.
    def rounded(xml):
        return re.sub(r"-?\d\.\d+e-?\d+", lambda m: f"{float(m.group()):.9g}", xml)

    assert rounded(back.to_opendrive_xml()) == rounded(joined.to_opendrive_xml())
    assert back.read_warnings() == [
        "a PROJ string carries no altitude, so the origin is read at 0 m; the map's "
        "own heights are unaffected"
    ]
    # And it exports like any other map.
    back.export_lanelet2(tmp_path / "map.osm")
    assert (tmp_path / "map.osm").stat().st_size > 0


def test_a_lanelet2_file_is_read_as_a_map(tmp_path):
    m = roadgen.Map(origin=(35.6, 139.7, 0.0))
    first = m.add_road(start=(0.0, 0.0, 0.0), end=(50.0, 0.0, 0.0), lanes=two_way())
    second = m.add_road(start=(50.0, 0.0, 0.0), end=(90.0, 0.0, 0.0), lanes=two_way())
    m.connect(first, second)
    m.export_lanelet2(tmp_path / "map.osm")
    back = roadgen.read_lanelet2(str(tmp_path / "map.osm"), handedness="right")
    back.export_opendrive(tmp_path / "map.xodr")
    again = roadgen.read_opendrive(str(tmp_path / "map.xodr"))
    assert len(again.road_ids()) == len(back.road_ids()) == 2
    with pytest.raises(ValueError, match="read from a file"):
        back.add_junction()
    with pytest.raises(ValueError, match="handedness"):
        roadgen.read_lanelet2(str(tmp_path / "map.osm"), handedness="both")


def test_a_lanelet2_light_is_followed_to_its_opendrive_signal(tmp_path):
    """What a consumer holding only the Lanelet2 map's ids needs: the element's rule,
    the rule's light, and the signal the light is in the OpenDRIVE written from it."""
    m = roadgen.Map(origin=(35.6, 139.7, 0.0))
    north = m.add_road(start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=two_way())
    south = m.add_road(start=(0.0, -14.0, 0.0), end=(0.0, -70.0, 0.0), lanes=two_way())
    m.connect(north, south, junction=m.add_junction())
    lane = north.lane(0)
    light = m.add_traffic_light(lane)
    m.add_traffic_light_rule([light], [lane], stop_line=m.add_stop_line(lane))
    m.export_lanelet2(tmp_path / "map.osm")
    back = roadgen.read_lanelet2(str(tmp_path / "map.osm"), handedness="right")
    back.export_opendrive(tmp_path / "map.xodr")
    read = json.loads(back.write_read_trace().read_text())["links"]
    written = json.loads((tmp_path / "map.xodr.trace.json").read_text())["links"]

    assert sum(link["ref"].startswith("regulatory_element:") for link in read) == 1
    signals = {
        str(link["ir"]): link["ref"]
        for link in written
        if link["ref"].startswith("signal:")
    }
    ways = [link for link in read if link["ref"].startswith("linestring:")]
    assert len(ways) == 2  # the light and the stop line
    assert [str(way["ir"]) in signals for way in ways].count(True) == 1


def test_a_lanelet2_light_applies_at_its_stop_line(tmp_path):
    """A consumer stops traffic at a light's `<signal s>` (CARLA builds its stop
    boxes from it), so a light whose housing is not over its rule's stop line
    applies at the line. Its housing over the lane still says its `t` and
    `zOffset`, and no `<positionInertial>`, which would keep CARLA from moving
    the light it spawns there off the lane."""
    m = roadgen.Map(origin=(35.6, 139.7, 0.0))
    north = m.add_road(start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=two_way())
    south = m.add_road(start=(0.0, -14.0, 0.0), end=(0.0, -70.0, 0.0), lanes=two_way())
    m.connect(north, south, junction=m.add_junction())
    lane = north.lane(0)
    light = m.add_traffic_light(lane, setback=8.0)
    m.add_traffic_light_rule([light], [lane], stop_line=m.add_stop_line(lane))
    m.export_lanelet2(tmp_path / "map.osm")
    back = roadgen.read_lanelet2(str(tmp_path / "map.osm"), handedness="right")
    back.export_opendrive(tmp_path / "map.xodr")
    root = ET.parse(tmp_path / "map.xodr").getroot()

    (signal,) = root.iter("signal")
    road = next(road for road in root.iter("road") if signal in road.iter("signal"))
    (line,) = (o for o in road.iter("object") if o.get("subtype") == "stopLine")
    assert float(signal.get("s")) == pytest.approx(float(line.get("s")), abs=1e-6)
    assert float(signal.get("t")) == pytest.approx(-1.75, abs=0.01)
    assert float(signal.get("zOffset")) == pytest.approx(5.0, abs=0.01)
    assert not list(signal.iter("positionInertial"))


def test_a_map_read_from_a_file_cannot_be_added_to(joined, tmp_path):
    joined.export_opendrive(tmp_path / "map.xodr")
    back = roadgen.read_opendrive(str(tmp_path / "map.xodr"))
    with pytest.raises(ValueError, match="read from a file"):
        back.add_road(start=(0.0, 0.0, 0.0), end=(10.0, 0.0, 0.0), lanes=two_way())
    with pytest.raises(ValueError, match="read from a file"):
        back.add_junction()


def test_a_signal_of_a_file_read_is_followed_into_the_sumo_export(tmp_path):
    """What a simulator running both needs: a light of the file, by the file's id,
    to the SUMO movements it switches."""
    m = roadgen.Map()
    north = m.add_road(
        start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=two_way(), name="north",
    )
    east = m.add_road(
        start=(70.0, 0.0, 0.0), end=(14.0, 0.0, 0.0), lanes=two_way(), name="east",
    )
    junction = m.add_junction("x")
    m.connect_lanes(north.lane(0), east.lane(1), junction=junction)
    m.connect_lanes(east.lane(0), north.lane(1), junction=junction)
    light = m.add_traffic_light(north.lane(0), height=5.0)
    m.add_traffic_light_rule([light], [north.lane(0)])
    m.export_opendrive(tmp_path / "town.xodr", trace=False)
    signal = ET.parse(tmp_path / "town.xodr").getroot().find("road/signals/signal")

    back = roadgen.read_opendrive(str(tmp_path / "town.xodr"))
    back.export_ir(tmp_path / "town.ir.json")
    assert back.write_read_trace() == tmp_path / "town.xodr.read.trace.json"
    prefix = back.export_sumo(tmp_path / "sumo")
    trace = roadgen.Trace.load(
        tmp_path / "town.ir.json",
        tmp_path / "town.xodr.read.trace.json",
        tmp_path / "sumo" / f"{prefix}.sumo.trace.json",
    )
    switched = {
        answer["ref"]
        for answer in trace.translate("opendrive", f"signal:{signal.get('id')}", to="sumo")
        if answer["role"] == "link"
    }
    assert switched and all(ref.startswith("tls:") for ref in switched)
    # The roads too, by the file's own ids.
    assert trace.to_ir("opendrive", "road:0")


def test_only_a_map_read_from_a_file_has_a_read_trace(joined, tmp_path):
    with pytest.raises(ValueError, match="not read from a file"):
        joined.write_read_trace(tmp_path / "trace.json")


def test_a_built_map_has_nothing_to_warn_about_reading(joined):
    assert joined.read_warnings() == []


def test_reading_a_file_that_is_not_opendrive_says_so(tmp_path):
    path = tmp_path / "map.xodr"
    path.write_text("<not-opendrive/>")
    with pytest.raises(ValueError):
        roadgen.read_opendrive(str(path))
    with pytest.raises(ValueError):
        roadgen.read_opendrive(str(tmp_path / "nothing.xodr"))


# --------------------------------------------------------------------------- #
# Lane heights
# --------------------------------------------------------------------------- #


def raised_street():
    return [
        roadgen.Lane(width=3.5, direction="backward"),
        roadgen.Lane(width=2.0, direction="backward", type_="sidewalk", height=(0.15, 0.15)),
        roadgen.Lane(width=3.5, direction="forward"),
        roadgen.Lane(
            width=2.0,
            direction="forward",
            type_="sidewalk",
            height_profile=[(0.0, 0.15, 0.15), (50.0, 0.2, 0.25)],
        ),
    ]


def test_a_lane_carries_its_lift_off_the_road():
    assert roadgen.Lane(width=2.0, height=(0.1, 0.2)).height_profile == [(0.0, 0.1, 0.2)]
    assert roadgen.Lane(width=2.0).height_profile == []
    with pytest.raises(ValueError, match="not both"):
        roadgen.Lane(width=2.0, height=(0.1, 0.1), height_profile=[(0.0, 0.1, 0.1)])


def test_a_raised_pavement_is_written_as_opendrive_height(tmp_path):
    m = roadgen.Map()
    m.add_road(start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=raised_street())
    m.export_opendrive(tmp_path / "map.xodr")
    xml = (tmp_path / "map.xodr").read_text()
    assert "<height " in xml
    back = roadgen.read_opendrive(str(tmp_path / "map.xodr"))
    # The pavements come back lifted: one a kerb up all along, the other rising to
    # halfway between 0.2 and 0.25 from station 50; the carriageways on the road.
    lifts = sorted(
        tuple(sorted({round(point[2], 6) for point in back.lane_centerline(lane)}))
        for lane in back.lane_ids()
    )
    assert lifts == [(0.0,), (0.0,), (0.15,), (0.15, 0.225)]


# --------------------------------------------------------------------------- #
# Buildings
# --------------------------------------------------------------------------- #


def street(name="high", length=400.0):
    m = roadgen.Map(name="town", origin=(35.6586, 139.7454, 0.0))
    m.add_road(
        start=(0.0, 0.0, 0.0), end=(length, 0.0, 0.0), lanes=two_way(), name=name,
    )
    return m


def test_buildings_are_off_until_they_are_asked_for():
    m = street()
    assert m.building_ids() == []
    m.generate_buildings()
    assert len(m.building_ids()) > 0


def test_buildings_can_be_switched_back_off():
    m = street()
    m.generate_buildings()
    assert m.building_ids()
    m.generate_buildings(False)
    assert m.building_ids() == []


def test_every_preset_can_be_named_and_its_text_read_back():
    presets = roadgen.building_presets()
    assert "town" in presets and "downtown" in presets
    for name in presets:
        text = roadgen.building_rules(name)
        assert "Lot" in text and "-->" in text
        m = street()
        m.generate_buildings(rules=name)
        assert m.building_ids(), name
        # The text a preset hands back is the preset: generating from either
        # names the same buildings.
        by_text = street()
        by_text.generate_buildings(rules=text)
        assert by_text.building_ids() == m.building_ids()
    # With no name, the set `generate_buildings()` uses when none is given.
    assert roadgen.building_rules() == roadgen.building_rules("town")


def test_rules_of_your_own_decide_what_gets_built():
    m = street()
    m.generate_buildings(rules="""
attr LotWidth = 20
attr LotDepth = 12
attr LotGap = 5
Lot --> Extrude(FloorHeight * 4) I("library")
""")
    ids = m.building_ids()
    assert ids
    for identifier in ids:
        assert m.building_kind(identifier) == "library"
        parts = m.building_parts(identifier)
        assert len(parts) == 1

        base, wall, roof, roof_height, _, levels = m.building_part_shape(parts[0])
        # FloorHeight was not declared, so it is the default 3.2.
        assert wall == pytest.approx(12.8)
        assert levels == 4
        # Nothing asked for a roof, so there is none and the walls are the whole of it.
        assert roof == "flat"
        assert roof_height == 0.0
        # A 20 x 12 lot, whichever way round the frontage runs.
        footprint = m.building_footprint(parts[0])
        assert len(footprint) == 4
        sides = sorted(
            round(math.dist(footprint[i][:2], footprint[(i + 1) % 4][:2]), 3)
            for i in range(4)
        )
        assert sides == pytest.approx([12.0, 12.0, 20.0, 20.0])


def test_a_building_is_a_solid_and_says_which_road_it_faces():
    m = street()
    m.generate_buildings()
    for identifier in m.building_ids():
        road, side, station = m.building_frontage(identifier)
        assert road == "road/high"
        assert side in ("left", "right")
        assert 0.0 <= station <= 400.0

        for part in m.building_parts(identifier):
            base, wall, _, roof_height, _, levels = m.building_part_shape(part)
            assert wall > 0.0 and levels >= 1

            shell = m.building_shell(part)
            outline = m.building_footprint(part)
            # A base, a wall per side, and at least one roof face.
            assert len(shell) >= len(outline) + 2, shell

            # The solid closes: every edge is shared by exactly two faces. This is
            # the whole difference between a building and a pile of panels.
            edges = collections.Counter()
            for face in shell:
                assert len(face) >= 3
                for i in range(len(face)):
                    a = tuple(round(v, 6) for v in face[i])
                    b = tuple(round(v, 6) for v in face[(i + 1) % len(face)])
                    edges[tuple(sorted((a, b)))] += 1
            assert set(edges.values()) == {2}, edges.most_common(3)

            zs = [pt[2] for face in shell for pt in face]
            assert min(zs) == pytest.approx(base)
            assert max(zs) == pytest.approx(base + wall + roof_height)


def test_a_pitched_roof_says_its_shape_its_rise_and_its_ridge():
    m = street()
    m.generate_buildings()
    pitched = [
        (b, p)
        for b in m.building_ids()
        for p in m.building_parts(b)
        if m.building_part_shape(p)[2] != "flat"
    ]
    assert pitched, "the default rules should pitch some roofs"

    for _, part in pitched:
        _, _, shape, roof_height, direction, _ = m.building_part_shape(part)
        assert shape in ("skillion", "gabled", "hipped", "pyramidal")
        assert roof_height > 0.0
        # A ridge has no front and no back, so it is folded into half a turn.
        assert 0.0 <= direction < math.pi


def test_a_building_of_several_parts_stacks_them():
    m = roadgen.Map(name="town", origin=(35.6586, 139.7454, 0.0))
    m.add_road(
        start=(0.0, 0.0, 0.0), end=(600.0, 0.0, 0.0), lanes=two_way(), name="high",
    )
    m.generate_buildings(rules="downtown", seed=2)

    stacked = [b for b in m.building_ids() if len(m.building_parts(b)) > 1]
    assert stacked, "downtown should stack something"
    for identifier in stacked:
        parts = m.building_parts(identifier)
        shapes = [m.building_part_shape(p) for p in parts]
        # Each part starts where the one below it stops.
        for below, above in zip(shapes, shapes[1:]):
            assert above[0] == pytest.approx(below[0] + below[1] + below[3], abs=0.5)
        # The tower is something the podium is not, and says so.
        assert m.building_part_kind(parts[0]) is None
        assert m.building_part_kind(parts[1]) == "office"


def test_a_grammar_that_does_not_parse_is_refused_where_it_is_written():
    m = street()
    with pytest.raises(ValueError) as raised:
        m.generate_buildings(rules="Lot --> Extrude(")
    assert "line 1" in str(raised.value)
    # And a misspelt preset is not silently taken for an empty grammar.
    with pytest.raises(ValueError) as raised:
        m.generate_buildings(rules="dowtnown")
    assert "downtown" in str(raised.value)
    # Nothing was switched on by either attempt.
    assert m.building_ids() == []


def test_the_same_seed_builds_the_same_town():
    def build(seed):
        m = street()
        m.generate_buildings(seed=seed)
        return [
            (i, m.building_kind(i), [m.building_part_shape(p) for p in m.building_parts(i)])
            for i in m.building_ids()
        ]

    assert build(5) == build(5)
    assert build(5) != build(6)


def test_no_building_stands_in_the_road():
    m = street()
    m.generate_buildings()
    # Two 3.5 m lanes and the default 5 m setback: nothing may come nearer the
    # reference line than 8.5 m — and every part is checked, not just the one on
    # the ground.
    for identifier in m.building_ids():
        for part in m.building_parts(identifier):
            for x, y, z in m.building_footprint(part):
                assert abs(y) >= 8.5 - 1e-6


def test_buildings_reach_openstreetmap_and_opendrive(tmp_path):
    m = street()
    m.generate_buildings()
    count = len(m.building_ids())

    osm = ET.fromstring(m.to_osm_xml())

    def tagged(key):
        return [
            way
            for way in osm.findall("way")
            if any(tag.get("k") == key for tag in way.findall("tag"))
        ]

    ways = tagged("building")
    assert len(ways) == count
    for way in ways:
        refs = [node.get("ref") for node in way.findall("nd")]
        # A closed way: the first node is also the last.
        assert refs[0] == refs[-1]
        tags = {tag.get("k"): tag.get("v") for tag in way.findall("tag")}
        assert float(tags["height"]) > 0.0
        assert int(tags["building:levels"]) >= 1
        if "roof:shape" in tags:
            assert float(tags["roof:height"]) > 0.0

    xodr = ET.fromstring(m.to_opendrive_xml())
    objects = [
        obj
        for road in xodr.findall("road")
        for obj in road.findall("objects/object")
        if obj.get("type") == "building"
    ]
    assert len(objects) == count
    for obj, identifier in zip(objects, m.building_ids()):
        # One outline per part, each a ring of local corners.
        outlines = obj.findall("outlines/outline")
        assert len(outlines) == len(m.building_parts(obj.get("name")))
        for outline in outlines:
            assert len(outline.findall("cornerLocal")) >= 3


def test_a_format_that_cannot_hold_a_building_says_so():
    m = street()
    m.generate_buildings()
    for warnings in (m.sumo_warnings(), m.clipgt_warnings(), m.gpudrive_warnings(),
                     m.format_warnings()):
        assert any("buildings" in warning for warning in warnings)
    # And a map without them is not told they were dropped.
    plain = street()
    assert not any("buildings" in warning for warning in plain.sumo_warnings())


def test_the_opendrive_picture_shows_the_town(tmp_path):
    m = street()
    m.generate_buildings()
    m.export_opendrive(tmp_path / "map.xodr")
    svg = roadgen.render_opendrive(str(tmp_path / "map.xodr"))
    assert "rg-building" in svg
    # A plan view draws every part, so the count is of parts and not of buildings.
    parts = sum(len(m.building_parts(b)) for b in m.building_ids())
    assert f"{parts} building parts, drawn from the outlines" in svg


# --------------------------------------------------------------------------- #
# CARLA
# --------------------------------------------------------------------------- #


def carla_street():
    """A street with pavements, which is what exercises every CARLA class.

    Lanes run outwards from the reference line on each side, which is the order the
    builder counts them in: the carriageway first and the pavement beyond it.
    """
    m = roadgen.Map(name="Town01", origin=(35.6586, 139.7454, 0.0))
    m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(240.0, 0.0, 6.0),
        lanes=[
            roadgen.Lane(width=3.5, direction="backward"),
            roadgen.Lane(width=2.0, direction="backward", type_="sidewalk"),
            roadgen.Lane(width=3.5, direction="forward"),
            roadgen.Lane(width=2.0, direction="forward", type_="sidewalk"),
        ],
        name="high",
    )
    return m


def test_a_carla_package_is_a_descriptor_a_mesh_and_a_road_network(tmp_path):
    m = carla_street()
    report = m.export_carla(tmp_path / "Import")

    assert pathlib.Path(report["descriptor"]).exists()
    assert pathlib.Path(report["fbx"]).exists()
    assert pathlib.Path(report["xodr"]).exists()
    # CARLA pairs the mesh and the road network by name, in three separate places.
    assert pathlib.Path(report["fbx"]).stem == pathlib.Path(report["xodr"]).stem

    descriptor = json.loads(pathlib.Path(report["descriptor"]).read_text())
    assert descriptor["maps"][0]["name"] == "Town01"
    assert descriptor["maps"][0]["source"].endswith("Town01.fbx")
    assert descriptor["maps"][0]["xodr"].endswith("Town01.xodr")
    # `GetArrayField("props")` is called without checking whether it is there.
    assert descriptor["props"] == []
    # Running and standing water in slots of their own, each with the Unreal
    # material the package's script puts in it.
    water = descriptor["maps"][0]["water"]
    assert water["flowing"]["slot"] == "M_Water_Flowing"
    assert water["still"]["slot"] == "M_Water_Still"
    assert water["flowing"]["material"] != water["still"]["material"]


def read_pointcloud_map(directory):
    """Every cell of an Autoware divided point-cloud map, checked against its metadata."""
    import struct

    metadata = {}
    for line in (directory / "pointcloud_map_metadata.yaml").read_text().splitlines():
        key, _, value = line.partition(": ")
        metadata[key] = value
    resolution = float(metadata.pop("x_resolution"))
    assert float(metadata.pop("y_resolution")) == resolution
    cells = sorted((directory / "pointcloud_map").glob("*.pcd"))
    assert sorted(metadata) == [cell.name for cell in cells]
    points = []
    for cell in cells:
        corner = metadata[cell.name].strip("[]").split(",")
        # Autoware's loader reads a corner `as<int>`: 0.0 would sink the whole map.
        assert all(re.fullmatch(r"\s*-?\d+", v) for v in corner), metadata[cell.name]
        x0, y0 = (float(v) for v in corner)
        data = cell.read_bytes()
        header, body = data.split(b"DATA binary\n", 1)
        assert b"FIELDS x y z\n" in header and b"TYPE F F F\n" in header
        count = len(body) // 12
        assert f"POINTS {count}\n".encode() in header
        for i in range(count):
            x, y, z = struct.unpack_from("<fff", body, 12 * i)
            # Each point in the cell the metadata says the file covers.
            assert x0 - 1e-3 <= x < x0 + resolution + 1e-3
            assert y0 - 1e-3 <= y < y0 + resolution + 1e-3
            points.append((x, y, z))
    return points


@pytest.mark.parametrize("projection", ["local_cartesian", "mgrs"])
def test_the_pointcloud_map_lies_where_the_lanelet2_map_does(tmp_path, projection):
    """Autoware reads both in one frame: the nodes' local_x, local_y and ele."""
    m = roadgen.Map(name="Town01", origin=(35.6586, 139.7454, 0.0), projection=projection)
    m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(60.0, 0.0, 3.0),
        lanes=[roadgen.Lane(width=3.5, direction="backward"),
               roadgen.Lane(width=3.5, direction="forward")],
    )
    m.set_surface(ground_extent=5.0)
    report = m.export_pointcloud_map(tmp_path, spacing=0.5)
    points = read_pointcloud_map(tmp_path)
    assert report["points"] == len(points) and report["cells"] >= 1

    m.export_lanelet2(tmp_path / "lanelet2_map.osm")
    osm = ET.parse(tmp_path / "lanelet2_map.osm").getroot()
    nodes = []
    for node in osm.iter("node"):
        tags = {t.get("k"): t.get("v") for t in node.iter("tag")}
        nodes.append((float(tags["local_x"]), float(tags["local_y"]),
                      float(tags.get("ele", 0.0))))  # 0 is written as no tag at all
    # Every lane-boundary node stands on the sampled surface.
    grid = {}
    for p in points:
        grid.setdefault((round(p[0]), round(p[1])), []).append(p)
    for x, y, z in nodes:
        near = [p for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                for p in grid.get((round(x) + dx, round(y) + dy), [])]
        closest = min(((p[0] - x) ** 2 + (p[1] - y) ** 2, p) for p in near)
        assert closest[0] ** 0.5 < 0.6, (x, y, closest)
        assert abs(closest[1][2] - z) < 0.3, (z, closest)


def test_a_pointcloud_map_refuses_a_spacing_that_is_not_a_length(tmp_path):
    with pytest.raises(ValueError, match="spacing"):
        carla_street().export_pointcloud_map(tmp_path, spacing=0.0)
    # A cell's corner Autoware's loader could not read as an integer.
    with pytest.raises(ValueError, match="whole number"):
        carla_street().export_pointcloud_map(tmp_path, cell_size=12.5)


def test_the_report_says_what_carla_will_call_each_mesh(tmp_path):
    """The point of the exporter, from Python.

    CARLA reads a mesh's semantic class off its *name*, so the only way to know what a
    package will segment as is to run the names back through CARLA's own classifier.
    That is what the report holds, keyed by the tag a segmentation camera reports.
    """
    m = carla_street()
    report = m.export_carla(tmp_path / "Import")

    labels = report["labels"]
    for tag in ("Roads", "RoadLines", "Sidewalks", "Terrain"):
        assert labels.get(tag, 0) > 0, (tag, labels)
    assert report["meshes"] == sum(labels.values())
    assert report["triangles"] > report["meshes"]


def test_a_map_name_that_would_tag_the_whole_map_is_reported(tmp_path):
    """`Terrain` is tested bare and third in CARLA's classifier.

    Every mesh in a map is named after the map, so a map called for one of the tokens
    decides the class of every mesh in it before the mesh's own role is looked at.
    """
    m = carla_street()
    warnings = m.carla_warnings(name="TerrainTown")
    assert any("Rename the map" in warning for warning in warnings)
    assert not any("Rename the map" in w for w in m.carla_warnings(name="Town01"))

    # And it really would: the pavements come out as ground.
    report = m.export_carla(tmp_path / "Import", name="TerrainTown")
    assert report["labels"].get("Sidewalks") is None


def test_a_town_is_placed_or_tagged_and_never_both(tmp_path):
    m = carla_street()
    m.generate_buildings()
    assert m.building_ids()

    in_map = m.export_carla(tmp_path / "in_map", name="Town01", buildings="in_map")
    as_props = m.export_carla(tmp_path / "props", name="Town01", buildings="props")

    # In the map, and counted as ground: CARLA's MoveAssets commandlet knows six mesh
    # names and none of them is a building.
    assert in_map["props"] is None
    assert "Buildings" not in in_map["labels"]
    # As props, they are tagged, out of the map's own meshes, and listed for the
    # package's script to stand in the level.
    assert as_props["props"] is not None
    assert as_props["meshes"] < in_map["meshes"]
    manifest = json.loads(pathlib.Path(as_props["furniture"]).read_text())
    assert len(manifest["buildings"]) == len(m.building_ids())
    assert in_map["furniture"] is None

    for placement in ("in_map", "props"):
        warnings = m.carla_warnings(name="Town01", buildings=placement)
        assert any("Buildings" in warning for warning in warnings)

    with pytest.raises(ValueError):
        m.carla_warnings(buildings="somewhere else")


def test_a_stop_line_can_stand_back_from_the_lane_end():
    """`setback` puts a stop line (or a light, or a sign) metres back along the
    lane from the end named, which is where one goes when a crosswalk lies
    between it and the junction."""
    m = roadgen.Map()
    road = m.add_road(start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=two_way())
    m.add_stop_line(road.lane(0))
    m.add_stop_line(road.lane(1), setback=8.0)
    root = ET.fromstring(m.to_opendrive_xml())
    stations = sorted(float(obj.get("s")) for obj in root.findall("road/objects/object"))
    assert [round(s, 6) for s in stations] == [92.0, 100.0]


def test_the_furniture_is_built_placed_and_tied_to_the_road_network(tmp_path):
    """A light is a pole on the pavement with an arm over its lane, and CARLA is
    told, in three files that have to agree, to use it rather than its own."""
    m = clipgt_map()
    report = m.export_carla(tmp_path / "Import", name="Town01")
    assert (report["lights"], report["signs"]) == (1, 1)
    assert report["labels"]["TrafficLight"] == 1
    assert report["labels"]["TrafficSigns"] == 1

    # Props, in the folders that tag them.
    descriptor = json.loads(pathlib.Path(report["descriptor"]).read_text())
    assert [prop["tag"] for prop in descriptor["props"]] == ["TrafficLight", "TrafficSign"]
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    assert not report["furniture"].endswith(".json"), "Import.py would take it for a package"
    light = manifest["lights"][0]
    assert light["asset"].startswith("/Game/Town01Package/Static/TrafficLight/")
    # The north approach's forward lane is on the west, so the pole is west of the
    # road, at its end, on the verge — there is no pavement — at the road's height.
    x, y, z = light["position"]
    assert x < -3.5 and abs(y - 14.0) < 0.1 and abs(z - 1.0) < 1e-6
    assert light["arm_length"] > 2.0
    assert manifest["signs"][0]["carla_state"] == "STOP_SIGN"

    # The .xodr puts each signal at its post and groups the light in a controller
    # the junction owns; map_logic names both.
    xodr = pathlib.Path(report["xodr"]).read_text()
    assert "<positionInertial" in xodr and "<controller" in xodr
    assert 'type="206"' in xodr, "the stop sign is written in the catalogue CARLA reads"
    logic = json.loads(pathlib.Path(report["map_logic"]).read_text())
    assert logic["TrafficLights"][0]["SignalID"] == light["signal"]
    assert 'id="%s"' % logic["TrafficLights"][0]["TrafficLightGroupID"] in xodr

    assert any("placed by the package's script" in w for w in m.carla_warnings(name="Town01"))

    # Without furniture, nothing of this — and the report says CARLA will improvise.
    m.set_scene(furniture=False)
    bare = m.export_carla(tmp_path / "bare", name="Town01")
    assert bare["lights"] == 0 and bare["furniture"] is None
    assert any("CARLA spawns its own" in w for w in m.carla_warnings(name="Town01"))


def test_the_textures_are_listed_rather_than_shipped(tmp_path):
    """An exporter that reached for the network could not run in the browser."""
    m = carla_street()
    report = m.export_carla(tmp_path / "Import")

    package = tmp_path / "Import" / "Town01"
    manifest = roadgen.texture_manifest(str(package))
    assert manifest["license"] == "CC0-1.0"
    assert manifest["files"]
    # Nothing has been fetched, so every one of them is still outstanding — and each
    # says which Poly Haven asset it is, so swapping one is editing this file.
    assert len(report["textures"]) == len(manifest["files"])
    for entry in manifest["files"]:
        assert entry["slug"] and entry["map"] and entry["resolution"]
    assert (package / "Textures" / "CREDITS.md").exists()

    # And a folder that is not a package says so rather than raising a KeyError.
    with pytest.raises(roadgen.TextureError):
        roadgen.texture_manifest(str(tmp_path))


def test_the_carla_picture_is_coloured_by_what_carla_will_tag(tmp_path):
    m = carla_street()
    report = m.export_carla(tmp_path / "Import")
    svg = roadgen.render_carla(report["fbx"])

    assert svg.startswith("<svg")
    ET.fromstring(svg)
    assert "<title>CARLA (FBX)</title>" in svg
    assert "nothing to draw" not in svg
    # The pavements are drawn as pavements, which is the thing that goes wrong.
    assert "rg-sidewalk" in svg
    assert "rg-terrain" in svg
    assert "MoveAssets commandlet" in svg


def test_regenerating_a_package_gives_byte_identical_files(tmp_path):
    m = carla_street()
    first = m.export_carla(tmp_path / "one")
    second = m.export_carla(tmp_path / "two")
    assert (
        pathlib.Path(first["fbx"]).read_bytes()
        == pathlib.Path(second["fbx"]).read_bytes()
    )


def test_fetching_textures_reports_every_asset_it_could_not_get(tmp_path):
    """The failure path, which is the one a catalogue that has moved on will hit.

    Pointed at nothing — a port with no listener — so this says what the fetcher does
    when it cannot reach Poly Haven, without reaching Poly Haven. Every asset is
    reported rather than the first: a catalogue has usually moved on for more than one
    of them, and one run should say so once.
    """
    m = carla_street()
    m.export_carla(tmp_path / "Import")
    package = tmp_path / "Import" / "Town01"

    manifest_path = package / "Textures" / "polyhaven.manifest"
    manifest = json.loads(manifest_path.read_text())
    manifest["api"] = "http://127.0.0.1:1"
    manifest_path.write_text(json.dumps(manifest))

    with pytest.raises(roadgen.TextureError) as raised:
        roadgen.fetch_textures(str(package))
    message = str(raised.value)
    for slug in {entry["slug"] for entry in manifest["files"]}:
        assert slug in message
    # And it says where the list it was working from is, because that file is the
    # thing to edit when an asset has been renamed.
    assert "polyhaven.manifest" in message


def test_fetching_textures_leaves_alone_what_is_already_there(tmp_path):
    """Running it twice costs one lookup per asset and no downloads."""
    m = carla_street()
    m.export_carla(tmp_path / "Import")
    package = tmp_path / "Import" / "Town01"

    manifest = roadgen.texture_manifest(str(package))
    for entry in manifest["files"]:
        (package / entry["path"]).write_bytes(b"not really a jpeg")

    manifest_path = package / "Textures" / "polyhaven.manifest"
    unreachable = json.loads(manifest_path.read_text())
    unreachable["api"] = "http://127.0.0.1:1"
    manifest_path.write_text(json.dumps(unreachable))

    # Nothing to do, so nothing is reached for and nothing is raised.
    assert roadgen.fetch_textures(str(package)) == []


def test_growing_textures_fills_the_package_without_the_network(tmp_path):
    """Every file the manifest lists, under its name, and the same again for a seed."""
    m = carla_street()
    m.generate_buildings()
    grown = []
    for folder, seed in (("one", 1), ("again", 1), ("other", 2)):
        m.export_carla(tmp_path / folder)
        package = tmp_path / folder / "Town01"
        # Nothing to fetch from, should anything try.
        manifest_path = package / "Textures" / "polyhaven.manifest"
        manifest = json.loads(manifest_path.read_text())
        manifest["api"] = "http://127.0.0.1:1"
        manifest_path.write_text(json.dumps(manifest))

        written = roadgen.grow_textures(str(package), seed=seed, resolution="128")
        assert sorted(written) == sorted(entry["path"] for entry in manifest["files"])
        assert roadgen.fetch_textures(str(package)) == []
        assert roadgen.grow_textures(str(package), seed=seed, resolution="128") == []
        grown.append({path: (package / path).read_bytes() for path in written})
    one, again, other = grown
    assert all(data.startswith(b"\xff\xd8\xff") for data in one.values())
    assert one == again
    assert one != other


def test_growing_textures_reports_what_it_could_not_grow_and_grows_the_rest(tmp_path):
    m = carla_street()
    m.export_carla(tmp_path / "Import")
    package = tmp_path / "Import" / "Town01"
    manifest_path = package / "Textures" / "polyhaven.manifest"
    manifest = json.loads(manifest_path.read_text())
    slugs = sorted({entry["slug"] for entry in manifest["files"]})
    assert len(slugs) >= 3
    renamed, half = slugs[0], slugs[1]
    for entry in manifest["files"]:
        if entry["slug"] == renamed:
            entry["material"] = "M_Someone_Elses"
    manifest_path.write_text(json.dumps(manifest))
    # One map of three, as a download that was cut short leaves it.
    fetched = next(package / e["path"] for e in manifest["files"] if e["slug"] == half)
    fetched.write_bytes(b"a scan")

    with pytest.raises(roadgen.TextureError) as raised:
        roadgen.grow_textures(str(package), resolution=64)
    assert "M_Someone_Elses" in str(raised.value) and half in str(raised.value)
    assert fetched.read_bytes() == b"a scan"
    for entry in manifest["files"]:
        expected = entry["slug"] not in (renamed, half) or package / entry["path"] == fetched
        assert (package / entry["path"]).exists() == expected, entry["path"]

    with pytest.raises(roadgen.TextureError, match="not a resolution"):
        roadgen.grow_textures(str(package), resolution="big", overwrite=True)


def test_textures_are_grown_from_the_command_line(tmp_path, capsys):
    from roadgen.__main__ import main

    carla_street().export_carla(tmp_path / "Import")
    package = str(tmp_path / "Import" / "Town01")
    assert main(["textures", package, "--grow", "--seed", "3", "--resolution", "64"]) == 0
    assert "textures grown into" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        main(["textures", package, "--seed", "3"])


def test_carla_sky_refuses_to_run_without_an_engine(tmp_path, monkeypatch):
    monkeypatch.delenv("CARLA_UNREAL_ENGINE_PATH", raising=False)
    with pytest.raises(roadgen.CarlaSkyError, match="CARLA_UNREAL_ENGINE_PATH"):
        roadgen.carla_sky(str(tmp_path), "Pkg", "Town")


def test_carla_sky_checks_the_checkout_before_running_anything(tmp_path):
    engine = tmp_path / "engine"
    (engine / "Engine" / "Binaries" / "Linux").mkdir(parents=True)
    (engine / "Engine" / "Binaries" / "Linux" / "UnrealEditor").write_text("")
    with pytest.raises(roadgen.CarlaSkyError, match="CarlaUnreal.uproject"):
        roadgen.carla_sky(str(tmp_path / "not-carla"), "Pkg", "Town", engine=str(engine))


def _carla_checkout(root, version):
    plugin = root / "Unreal" / "CarlaUnreal" / "Plugins" / "Carla"
    plugin.mkdir(parents=True)
    (plugin / "Carla.uplugin").write_text(json.dumps({"FileVersion": 3, "VersionName": version}))
    return root


@pytest.mark.parametrize(
    "version, drives",
    [("1.0", True), ("1.2.3", True), ("2.0", True), ("0.10.0", False), ("0.9.15", False), ("", False)],
)
def test_carla_weather_drives_the_sky_from_carla_1_0(tmp_path, version, drives):
    assert roadgen.carla_weather_drives_sky(str(_carla_checkout(tmp_path, version))) is drives


def test_carla_weather_drives_no_sky_in_a_checkout_without_the_plugin(tmp_path):
    assert roadgen.carla_weather_drives_sky(str(tmp_path)) is False


def _fake_editor(monkeypatch):
    import roadgen.sky

    seen = {}

    def run(editor, uproject, script, environment, log=None, arguments=()):
        seen.update(environment)
        return ["LogPython: Warning: roadgen-sky: saved True", "Python script executed successfully"], 0, True

    monkeypatch.setattr(roadgen.sky, "run_editor_script", run)
    monkeypatch.setattr(roadgen.sky, "editor_paths", lambda carla, engine, error: ("editor", "uproject"))
    return seen


@pytest.mark.parametrize("version, sky", [("1.0", "weather"), ("0.10.0", "daylight")])
def test_carla_sky_picks_the_weather_rig_by_the_carla_version(tmp_path, monkeypatch, version, sky):
    seen = _fake_editor(monkeypatch)
    roadgen.carla_sky(str(_carla_checkout(tmp_path, version)), "Pkg", "Town", engine="engine")
    assert seen["ROADGEN_SKY"] == sky
    assert seen["ROADGEN_LEVEL"] == "/Game/Pkg/Maps/Town/Town"


@pytest.mark.parametrize("weather, sky", [(True, "weather"), (False, "daylight")])
def test_carla_sky_takes_the_sky_it_is_told(tmp_path, monkeypatch, weather, sky):
    seen = _fake_editor(monkeypatch)
    roadgen.carla_sky(str(_carla_checkout(tmp_path, "0.10.0" if weather else "1.0")), "Pkg", "Town", engine="engine", weather=weather)
    assert seen["ROADGEN_SKY"] == sky


def test_the_weather_sky_takes_out_every_light_the_weather_does_not_move():
    import roadgen.sky

    with open(roadgen.sky.EDITOR_SCRIPT, encoding="utf-8") as file:
        text = file.read()
    assert "/Game/Carla/Blueprints/LevelDesign/BP_Carla_Sky" in text
    for name in ("DirectionalLight", "SkyLight", "SkyAtmosphere", "ExponentialHeightFog", "PostProcessVolume"):
        assert '"%s"' % name in text


def test_carla_water_reads_the_descriptors_slots_and_takes_overrides(tmp_path):
    import roadgen.water

    descriptor = tmp_path / "Pkg.json"
    descriptor.write_text(json.dumps({"maps": [{"name": "Town", "water": {
        "flowing": {"slot": "M_Water_Flowing", "material": "/Water/River"},
        "still": {"slot": "M_Water_Still", "material": "/Water/Lake"},
    }}], "props": []}))
    assert roadgen.water.water_slots(str(descriptor), "Town") == {
        "M_Water_Flowing": "/Water/River",
        "M_Water_Still": "/Water/Lake",
    }
    assert roadgen.water.water_slots(str(descriptor), "Town", flowing="/Game/M_Pan") == {
        "M_Water_Flowing": "/Game/M_Pan",
        "M_Water_Still": "/Water/Lake",
    }
    with pytest.raises(roadgen.CarlaWaterError, match="names no water"):
        roadgen.water.water_slots(str(descriptor), "Elsewhere")
    assert os.path.exists(roadgen.water.EDITOR_SCRIPT)


def test_carla_water_dresses_the_levels_actors_as_well_as_the_meshes(tmp_path, monkeypatch):
    # With CARLA's materials, cooking gives every land actor's component the
    # land's material, which wins over the mesh's: the editor script has to set
    # the components' slots in the map's level too, and be told which level.
    import roadgen.water

    descriptor = tmp_path / "Pkg.json"
    descriptor.write_text(json.dumps({"maps": [{"name": "Town", "water": {
        "flowing": {"slot": "M_Water_Flowing", "material": "/Water/River"},
    }}], "props": []}))
    seen = {}

    def run(editor, uproject, script, environment, log=None):
        seen.update(environment)
        return ["roadgen-water: dressed 2 meshes of Town"], 0, True

    monkeypatch.setattr(roadgen.water, "editor_paths", lambda *args: ("ed", "proj"))
    monkeypatch.setattr(roadgen.water, "run_editor_script", run)
    assert roadgen.water.carla_water(str(tmp_path), "Pkg", "Town", descriptor=str(descriptor)) == 2
    assert seen["ROADGEN_LEVEL"] == "/Game/Pkg/Maps/Town/Town"
    with open(roadgen.water.EDITOR_SCRIPT, encoding="utf-8") as file:
        text = file.read()
    for needed in ("ROADGEN_LEVEL", "load_map", "StaticMeshComponent", "save_current_level"):
        assert needed in text


def test_carla_water_refuses_to_run_without_an_engine(tmp_path, monkeypatch):
    monkeypatch.delenv("CARLA_UNREAL_ENGINE_PATH", raising=False)
    with pytest.raises(roadgen.CarlaWaterError, match="CARLA_UNREAL_ENGINE_PATH"):
        roadgen.carla_water(str(tmp_path), "Pkg", "Town")


def test_the_editor_side_sky_script_ships_with_the_package():
    import roadgen.sky

    assert os.path.exists(roadgen.sky.EDITOR_SCRIPT)
    with open(roadgen.sky.EDITOR_SCRIPT, encoding="utf-8") as file:
        text = file.read()
    # It reads the level and the sun from the environment the caller sets up.
    for name in ("ROADGEN_LEVEL", "ROADGEN_SKY", "ROADGEN_SUN_ALTITUDE", "ROADGEN_SUN_AZIMUTH"):
        assert name in text


def test_the_package_has_a_sky_command(capsys):
    import roadgen.__main__ as commands

    assert commands.main([]) == 2
    with pytest.raises(SystemExit):
        commands.main(["sky", "--help"])
    assert "python -m roadgen sky" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        commands.main(["textures", "--help"])
    assert "python -m roadgen textures" in capsys.readouterr().out


def test_a_package_comes_with_the_script_that_imports_it(tmp_path):
    m = roadgen.Map(name="Scripted")
    m.add_road(start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 0.0), lanes=[roadgen.Lane(width=3.5)])
    written = m.export_carla(
        str(tmp_path), package="ScriptedPkg", carla_root="/opt/carla", engine="/opt/ue5",
        use_carla_materials=False, sun_altitude=30.0,
    )
    script = pathlib.Path(written["script"])
    assert script == tmp_path / "ScriptedPkg.py"
    text = script.read_text()
    assert 'CARLA_ROOT = "/opt/carla"' in text and 'ENGINE = "/opt/ue5"' in text
    assert 'PACKAGE = "ScriptedPkg"' in text and 'MAP = "Scripted"' in text
    assert "OWN_TEXTURES = True" in text and "SUN_ALTITUDE = 30" in text
    # It is Python that compiles, and its help works without CARLA around.
    compile(text, str(script), "exec")
    result = subprocess.run([sys.executable, str(script), "--help"], capture_output=True, text=True)
    assert result.returncode == 0 and "--carla" in result.stdout and "--launch" in result.stdout
    # And with nowhere to import into, it says so rather than doing anything.
    result = subprocess.run(
        [sys.executable, str(script), "--carla", str(tmp_path / "nowhere")], capture_output=True, text=True
    )
    assert result.returncode != 0 and "CarlaUnreal.uproject" in result.stderr


def haul_lanes():
    lane = lambda width, direction, type_: roadgen.Lane(
        width=width, direction=direction, type_=type_, left_marking="none", right_marking="none"
    )
    return [
        lane(7.5, "forward", "driving"),
        lane(3.0, "forward", "shoulder"),
        lane(7.5, "backward", "driving"),
        lane(3.0, "backward", "shoulder"),
    ]


def quarry(m, name="North Pit", centre=(0.0, 0.0, 0.0), buildings="industrial"):
    """A pit, the ramp down it and a haul road out to a waste dump, from parts."""
    pit = m.add_pit(name=name, centre=centre)
    ramp = m.add_road(
        points=pit.ramp(start=-90, grade=0.1, clockwise=True, width=21.0),
        lanes=haul_lanes(),
        name=f"{name} ramp",
        type_="low_speed",
        pavement=[(0.0, "gravel")],
        site=name,
    )
    m.add_barrier(ramp.lane(1), kind="berm", height=1.5)
    x, y, z = centre
    haul = m.add_road(
        start=(x + 100.0, y - 260.0, z),
        end=(x + 300.0, y - 260.0, z),
        lanes=haul_lanes(),
        name=f"{name} haul",
        type_="low_speed",
        pavement=[(0.0, "gravel")],
        site=name,
    )
    m.add_heap("waste_dump", centre=(x + 440.0, y - 260.0, z), radius=110.0, height=30.0,
               name=f"{name} dump", site=name)
    m.add_pad(
        [(x + 140.0, y - 320.0, z), (x + 260.0, y - 320.0, z),
         (x + 260.0, y - 272.5, z), (x + 140.0, y - 272.5, z)],
        buildings=buildings, name=f"{name} yard", site=name,
    )
    return pit, ramp, haul


def test_a_mine_is_put_together_from_parts_and_its_roads_lie_on_the_land(tmp_path):
    m = roadgen.Map(name="quarry")
    pit, ramp, haul = quarry(m)
    assert pit.floor_height == -72.0  # six benches of twelve metres
    assert pit.land_cover == "landcover/land/north_pit"

    site = m.site("site/north_pit")
    assert site["kind"] == "open_pit_mine"
    kinds = [m.land_cover(cover)["kind"] for cover in site["land_covers"]]
    assert kinds == ["pit", "waste_dump", "pad"]
    assert set(site["roads"]) == {ramp.id, haul.id}
    assert m.road_pavement(ramp.id) == [(0.0, "gravel")]

    surface = site["surfaces"][0]
    nodes, triangles = m.tin_mesh(surface)
    assert len(triangles) > 1000
    assert min(z for _, _, z in nodes) == -72.0
    kinds = {kind for _, kind, _ in m.tin_breaklines(surface)}
    assert kinds == {"crest", "toe", "edge", "road_edge"}
    # The floor of the pit is where the land is lowest.
    assert m.terrain_height(0.0, 0.0) == -72.0
    # And the ramp's own points are on the land, all the way down.
    for x, y, z in pit.ramp()[::10]:
        assert abs(m.terrain_height(x, y) - z) < 0.3

    package = m.export_carla(str(tmp_path / "carla"), use_carla_materials=False)
    assert package["meshes"] > 0


def test_a_ramp_too_gentle_for_its_pit_is_refused():
    m = roadgen.Map()
    pit = m.add_pit(benches=10)
    with pytest.raises(ValueError, match="cannot reach"):
        pit.ramp(grade=0.01)
    with pytest.raises(ValueError):
        m.add_pit(benches=0)


def test_a_ramp_into_a_long_narrow_pit_is_a_road_that_builds():
    m = roadgen.Map()
    pit = m.add_pit(floor=(200.0, 20.0))
    m.add_road(points=pit.ramp(), lanes=haul_lanes(), site="pit")
    m.validate()
    with pytest.raises(ValueError):
        pit.ramp(approach=float("inf"))


def test_a_part_needs_a_name_to_name_its_features_after():
    m = roadgen.Map()
    for add in (
        lambda: m.add_pit(name="!!!"),
        lambda: m.add_heap("stockpile", centre=(0.0, 0.0, 0.0), radius=20.0, height=5.0, name="  "),
        lambda: m.add_pad([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.0, 0.0)], name="--"),
    ):
        with pytest.raises(ValueError, match="nothing to name"):
            add()


def test_no_town_building_stands_on_a_heap_smaller_than_its_lot():
    m = street(length=400.0)
    m.generate_buildings()
    lots = len(m.building_ids())
    assert lots > 0
    # A small heap in among the lots on one side: every lot it touches goes.
    m.add_heap("stockpile", centre=(200.0, -16.0, 0.0), radius=4.0, height=1.0, repose=30.0)
    heap = [(200.0 + 4.0 * math.cos(a / 8 * math.tau), -16.0 + 4.0 * math.sin(a / 8 * math.tau)) for a in range(8)]
    for building in m.building_ids():
        for part in m.building_parts(building):
            ring = [(x, y) for x, y, _ in m.building_footprint(part)]
            xs, ys = [p[0] for p in ring], [p[1] for p in ring]
            assert not any(min(xs) <= x <= max(xs) and min(ys) <= y <= max(ys) for x, y in heap), building


def test_two_mines_lie_on_one_land():
    m = roadgen.Map(name="quarries")
    quarry(m, "North Pit")
    quarry(m, "South Pit", centre=(0.0, -1200.0, 0.0))
    assert m.site_ids() == ["site/north_pit", "site/south_pit"]
    assert len(m.tin_surface_ids()) == 1
    assert m.terrain_height(0.0, -1200.0) == -72.0
    # Two parts in one place are refused when the map is built.
    m.add_pit(name="Too Close", centre=(50.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="overlap"):
        m.validate()


def test_a_road_can_say_what_it_is_surfaced_with():
    m = roadgen.Map()
    lanes = [roadgen.Lane(width=3.5, direction="forward")]
    road = m.add_road(
        start=(0.0, 0.0, 0.0),
        end=(100.0, 0.0, 0.0),
        lanes=lanes,
        pavement=[(0.0, "asphalt"), (60.0, "gravel")],
    )
    assert m.road_pavement(road.id) == [(0.0, "asphalt"), (60.0, "gravel")]
    with pytest.raises(ValueError):
        m.add_road(start=(0.0, 10.0, 0.0), end=(50.0, 10.0, 0.0), lanes=lanes, pavement=[(0.0, "lava")])


def test_a_mine_and_a_town_share_their_buildings_and_their_land():
    # The mine's yard gets buildings from the same grammar a town's streets do.
    m = roadgen.Map(name="quarry")
    quarry(m)
    assert m.building_ids()
    assert all("haul" in m.building_frontage(b)[0] for b in m.building_ids())
    bare = roadgen.Map(name="quarry")
    quarry(bare, buildings=None)
    assert bare.building_ids() == []

    # A town's land is built the way a mine's is: a TIN with the roads' edges in it.
    t = street()
    t.generate_buildings()
    t.generate_land(relief=4.0, seed=1)
    surfaces = t.tin_surface_ids()
    assert len(surfaces) == 1
    kinds = {kind for _, kind, _ in t.tin_breaklines(surfaces[0])}
    assert kinds == {"road_edge"}
    t.generate_land(False)
    assert t.tin_surface_ids() == []


class _FakeActor:
    tags = ()

    def __init__(self, cls_name, label=None, parent=None):
        self.cls_name = cls_name
        self.label = label or cls_name
        self.parent = parent
        self.destroyed = False

    def get_class(self):
        name = self.cls_name
        return type("Cls", (), {"get_name": staticmethod(lambda: name)})()

    def get_attach_parent_actor(self):
        return self.parent

    def get_actor_label(self):
        return self.label

    def get_component_by_class(self, cls):
        return _FakeSettings()

    def get_components_by_class(self, cls):
        return []

    def set_actor_rotation(self, *args):
        pass

    def set_editor_property(self, *args):
        pass

    def get_editor_property(self, name):
        return _FakeSettings()


class _FakeSettings:
    def set_editor_property(self, *args):
        pass

    def set_world_rotation(self, *args):
        pass


def _run_sky_script(monkeypatch, sky, level_actors):
    """Run the editor script against a fake `unreal` holding *level_actors*;
    return (the actors left in the level, the ones it spawned)."""
    import runpy
    import types

    import roadgen.sky

    spawned, destroyed = [], []

    class Subsystem:
        def get_all_level_actors(self):
            return list(level_actors)

        def spawn_actor_from_class(self, cls, *args):
            actor = _FakeActor(cls.__name__)
            spawned.append(actor)
            return actor

        def destroy_actor(self, actor):
            actor.destroyed = True
            destroyed.append(actor)

    fake = types.ModuleType("unreal")
    for name in ("SkyAtmosphere", "ExponentialHeightFog", "DirectionalLight", "SkyLight",
                 "PostProcessVolume", "DirectionalLightComponent", "SkyLightComponent",
                 "EditorActorSubsystem"):
        setattr(fake, name, type(name, (), {}))
    fake.log_warning = lambda message: None
    fake.get_editor_subsystem = lambda cls: Subsystem()
    fake.EditorLoadingAndSavingUtils = types.SimpleNamespace(
        load_map=lambda level: None, save_current_level=lambda: True)
    fake.EditorAssetLibrary = types.SimpleNamespace(
        does_asset_exist=lambda path: True,
        load_blueprint_class=lambda path: type("BP_Carla_Sky_C", (), {"get_name": staticmethod(lambda: "BP_Carla_Sky_C")}))
    fake.Vector = fake.Rotator = lambda *a, **k: None
    fake.ComponentMobility = types.SimpleNamespace(MOVABLE=1)
    fake.SkyLightSourceType = types.SimpleNamespace(SLS_CAPTURED_SCENE=1)
    fake.AutoExposureMethod = types.SimpleNamespace(AEM_HISTOGRAM=1)
    monkeypatch.setitem(sys.modules, "unreal", fake)
    monkeypatch.setenv("ROADGEN_LEVEL", "/Game/Pkg/Maps/Town/Town")
    monkeypatch.setenv("ROADGEN_SKY", sky)
    runpy.run_path(roadgen.sky.EDITOR_SCRIPT)
    return [a for a in level_actors if not a.destroyed], spawned


def test_daylight_over_a_weather_sky_takes_the_rig_out(monkeypatch):
    rig = _FakeActor("BP_Carla_Sky_C", "BP_Carla_Sky")
    rig_sun = _FakeActor("DirectionalLight", "RigSun", parent=rig)
    level = [rig, rig_sun, _FakeActor("StaticMeshActor", "Road")]
    left, spawned = _run_sky_script(monkeypatch, "daylight", level)
    assert rig.destroyed and rig_sun.destroyed
    assert [a.label for a in left] == ["Road"]
    # The daylight's own sun is a new one, not the rig's.
    assert "DirectionalLight" in [a.cls_name for a in spawned]


def test_daylight_keeps_a_sun_of_the_level_s_own(monkeypatch):
    sun = _FakeActor("DirectionalLight", "BaseSun")
    left, spawned = _run_sky_script(monkeypatch, "daylight", [sun])
    assert left == [sun]
    assert "DirectionalLight" not in [a.cls_name for a in spawned]
