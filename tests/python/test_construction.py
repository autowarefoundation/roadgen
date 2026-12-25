"""What a map was asked to be, written down and read again."""

import math
import tempfile
from pathlib import Path

import pytest

import roadgen
from roadgen.modeling import Model

# Written by `python tests/python/test_construction.py` when the version was 1. It is what
# people have in their projects: it stays readable, and is not written again.
KEPT = Path(__file__).parent / "data" / "construction-1.json"


def street():
    return [
        roadgen.Lane(3.5, "forward", width_profile=[(0, 3.5), (40, 3.2)], left_marking="broken"),
        roadgen.Lane(2.0, "forward", type_="sidewalk", height=(0.12, 0.16)),
        roadgen.Lane(3.5, "backward", speed_limit_kph=30, marking_color="yellow"),
    ]


def town(root):
    m = roadgen.Map(name="town", origin=(35.68, 139.76, 10), projection="mgrs")
    m.asset_root = root
    for name in ("house", "head"):
        model = Model(name)
        model.box((-1, -1, 0), (1, 1, 2), model.material("Paint", "#a04020"))
        model.save(root / (name + ".glb"))
    west = m.add_road(
        start=(-80, 0, 0), end=(-14, 0, 0), lanes=street(), name="w", superelevation=[(0, 0.01)]
    )
    bend = roadgen.Alignment((14, 0, 0), heading=0.0)
    bend.line(30)
    bend.spiral(20, 0.01)
    bend.arc(40, 0.01, rise=1.0)
    east = m.add_road(alignment=bend, lanes=street(), name="e", pavement=[(0, "concrete")])
    north = m.add_road(points=[(0, 14, 0), (0, 40, 1), (5, 80, 2)], lanes=street(), name="n")
    cross = m.add_junction("cross")
    m.connect(west, east, junction=cross)
    m.connect(west, north, junction=cross)
    light, line = m.add_traffic_light(west.lane(0)), m.add_stop_line(west.lane(0))
    m.add_traffic_light_rule([light], [west.lane(0)], line)
    m.add_traffic_sign(west.lane(0), "stop", setback=20.0)
    m.add_crosswalk(east, 0.3)
    m.add_surface_feature(west, "pothole", 20, 1.0, offset=-1.5, width=1.0)
    m.add_surface_feature(west, "bump", 40, 4.0, width=3.0, height=0.08)
    m.set_marking_style("lane/w/0", "left", width=0.12, dash=(6, 9), phase=2.0)
    m.set_evidence("road/w", "observed", confidence=0.9, source="scan")
    m.add_asset("house", "house.glb", position=(20, 30, 1), semantic_class="building")
    m.add_asset(
        "head",
        "head.glb",
        elements=[light],
        component="head",
        attachment=roadgen.Attachment("snap_to_surface"),
    )
    m.add_building("hall", [(-60, 20, 0), (-40, 20, 0), (-40, 35, 0), (-60, 35, 0)], 9.0)
    m.generate_buildings()
    m.generate_land(relief=3.0, seed=4)
    m.set_ground_points([(-100, 60, 3.0), (-90, 70, 3.5)], breaklines=[[(-120, 50, 1), (-60, 60, 2)]])
    m.set_surface(marking_width=0.2, kerb_height=0.12)
    m.fix_ground()
    return m


def mine(root):
    m = roadgen.Map(name="mine", sampling=4.0)
    pit = m.add_pit(name="Pit")
    lanes = [roadgen.Lane(9.0, way) for way in ("forward", "backward")]
    m.add_road(
        points=pit.ramp(start=-90, grade=0.1, clockwise=True, width=21.0),
        lanes=lanes,
        name="ramp",
        type_="low_speed",
        site="Pit",
    )
    m.add_heap("waste_dump", centre=(440, -260, 0), radius=110, height=30, name="Dump", site="Pit")
    yard = [(140, -320, 0), (260, -320, 0), (260, -272, 0), (140, -272, 0)]
    m.add_pad(yard, name="Yard", site="Pit")
    return m


def motorway(root):
    m = roadgen.Map(name="motorway", handedness="lht")
    m.add_river([(-1450, -600, 0), (-1350, 600, 0)], width=80, depth=6, name="River")
    m.add_hill([(1650, 1350, 0), (2350, -650, 0)], width=700, height=50, name="Ridge")
    line = m.add_corridor(
        "E1",
        [(-2000, 0, 0), (1000, 0, 0), (3000, 700, 0)],
        profile=[(0, 0), (500, 10), (800, 10), (1250, 1), (4300, 4), (4900, 0)],
        end_transition=400,
    )
    line.add_interchange(
        "IC",
        at=1700,
        crossroad=[(-300, -450, 0), (-300, 450, 0)],
        crossroad_lanes=[roadgen.Lane(3.5, "backward"), roadgen.Lane(3.5, "forward")],
        terminal=80,
        reach=320,
    )
    m.add_plan(line.plan())
    m.generate_land(cell=30.0)
    return m


@pytest.mark.parametrize("build", [town, mine, motorway])
def test_a_map_read_from_what_it_was_asked_to_be_is_that_map(build, tmp_path):
    m = build(tmp_path)
    text = m.construction()
    again = roadgen.read_construction(text)
    assert again.construction() == text
    assert again.element_digests() == m.element_digests()
    assert again.surface() == m.surface()


def test_a_map_goes_back_to_what_it_was_with_what_was_generated(tmp_path):
    m = town(tmp_path)
    m.validate()
    before, digests, revision = m.snapshot(), m.element_digests(), m.surface_revision
    m.update_lane("lane/n/0", width=3.0)
    m.remove_asset("house")
    assert m.element_digests() != digests
    for _ in range(2):
        m.restore(before)
        # Nothing is generated again: it is the surface that was there.
        assert m.surface_revision == revision
        assert m.element_digests() == digests
        m.update_lane("lane/n/0", width=2.8)
        # No other state has the number of one, or what is kept by it would be mistaken.
        assert m.surface_revision != revision


@pytest.mark.parametrize(
    "was, now",
    [
        ('"direction":"Forward"', '"direction":"Sideways"'),
        ('"knots":[[0.0,3.5]]', '"knots":[]'),
        ('"knots":[[0.0,3.5]]', '"knots":[[0.0,-1.0]]'),
        ('"id":"road/e"', '"id":"road/w"'),
        ('"version":1', '"version":2'),
        ('"version":1', '"version":3'),
    ],
)
def test_a_construction_that_could_not_have_been_asked_for_is_refused(was, now):
    text = KEPT.read_text(encoding="utf-8")
    assert was in text
    with pytest.raises(ValueError, match="no construction"):
        roadgen.read_construction(text.replace(was, now, 1))


def test_a_construction_somebody_has_is_still_read():
    m = roadgen.read_construction(KEPT.read_text(encoding="utf-8"))
    m.validate()
    assert {road.id for road in m.roads()} == {"road/w", "road/e", "road/n"}
    assert math.isclose(m.reference_line("road/n")[-1][1][2], 2.0)
    m.update_lane("lane/n/0", width=3.0)
    m.validate()


if __name__ == "__main__":
    if not KEPT.exists():
        with tempfile.TemporaryDirectory() as folder:
            KEPT.write_text(town(Path(folder)).construction(), encoding="utf-8")
