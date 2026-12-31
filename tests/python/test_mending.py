"""What a log saw of lights, stop lines and crossings, and a map put right by it."""

import itertools
import math

import numpy
import pytest

import roadgen
from roadgen.frames import Transform
from roadgen.mending import mend
from roadgen.modeling import Model, attach
from roadgen.observations import Observations

#: The way in from the west and on to the east, which keeps to the right.
WEST = "lane/west/0"
#: Where a light for it is, across the junction, and one for those from the north.
LIGHT, OTHER = (17.0, -3.0, 5.2), (-2.0, -17.0, 5.2)


def looks(place, way):
    return Transform.from_rpy(place, yaw=way)


def crossroads():
    """Four roads that end at a junction, with a way between every two."""
    m = roadgen.Map(name="crossroads")
    arms = []
    for name, x, y in (("north", 0, 1), ("east", 1, 0), ("south", 0, -1), ("west", -1, 0)):
        lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
        start, end = ((x * far, y * far, 0.0) for far in (70.0, 14.0))
        arms.append(m.add_road(start=start, end=end, lanes=lanes, name=name))
    junction = m.add_junction("x")
    for a, b in itertools.combinations(arms, 2):
        m.connect(a, b, junction=junction, ends=("end", "end"))
    return m


@pytest.fixture
def m():
    return crossroads()


def drive(seen, start=0.0, y=-1.75, off=(0.0, 0.0)):
    """Poses from the west to the east, and when each was, with where it truly was."""
    out = []
    for k in range(60):
        x = -68.0 + 2.0 * k
        seen.pose(start + 0.25 * k, Transform((x + off[0], y + off[1], 0.0)))
        out.append((start + 0.25 * k, x))
    return out


def watch(seen, place, show, off=(0.0, 0.0), start=0.0, noise=0.1, least=5.0, most=45.0):
    """Has the drive see a thing whenever it is ahead."""
    random = numpy.random.default_rng(4)
    for time, x in drive(seen, start, off=off):
        if least <= place[0] - x <= most:
            show(random.normal(0.0, noise, 3) + [*off, 0.0], time)


def light(seen, place, **how):
    def show(error, time):
        seen.light(tuple(numpy.add(place, error)), time=time, source="camera")

    watch(seen, place, show, **how)


def of(report, action):
    return [it for it in report["changes"] if it["action"] == action]


def test_a_light_that_is_not_there_is_added_for_the_lanes_it_looks_at(m):
    seen = Observations(m)
    light(seen, LIGHT)
    line = m.add_stop_line(m.road("road/west").lane(0), setback=2.0)
    report = mend(m, seen)
    [added] = of(report, "added")
    assert added["kind"] == "traffic_light" and added["lanes"] == [WEST]
    assert math.dist(added["position"], LIGHT) < 0.15
    held = {it["id"]: it for it in m.objects()}[added["element"]]
    left, right = held["lines"][0]
    # Those who come from the west have the north on their left.
    assert left[1] - right[1] == pytest.approx(1.2) and left[0] == pytest.approx(right[0])
    assert left[2] + held["height"] / 2.0 == pytest.approx(added["position"][2], abs=1e-3)
    osm = m.to_lanelet2_osm()
    assert osm.count('v="traffic_light"') > crossroads().to_lanelet2_osm().count(
        'v="traffic_light"'
    )
    assert line in {it["id"] for it in m.objects()}
    # What is there now is found there.
    assert {it["action"] for it in mend(m, seen)["changes"]} == {"kept"}


def test_what_is_seen_once_or_from_one_place_of_many_is_no_thing(m):
    seen = Observations(m)
    drive(seen)
    for time in (3.0, 3.25):
        seen.light(LIGHT, time=time, source="camera")
    assert mend(m, seen)["changes"] == []
    seen.light(LIGHT, time=3.5, source="camera")
    [left] = mend(m, seen)["changes"]
    assert left["action"] == "left" and "in view" in left["why"]
    assert [it["action"] for it in mend(m, seen, share=0.0)["changes"]] == ["added"]


def test_what_is_elsewhere_is_moved_with_its_model(m, tmp_path):
    m.asset_root = tmp_path
    lane = m.road("road/west").lane(0)
    x, y, z = LIGHT
    name = m.add_traffic_light_seen(
        "far", (x + 1.5, y + 2.6, z - 0.2), (x + 1.5, y + 1.4, z - 0.2), 0.4, [lane]
    )
    head = Model("head")
    head.box((-0.1, -0.6, 0.0), (0.1, 0.6, 0.4), head.material("Paint", "#303030"))
    attach(m, "asset/head", head, position=(x + 1.5, y + 2.0, z - 0.2), elements=[name])
    seen = Observations(m)
    light(seen, LIGHT)
    report = mend(m, seen)
    [moved] = of(report, "moved")
    assert moved["element"] == name and moved["lanes"] == [WEST]
    assert numpy.allclose(moved["by"], (-1.5, -2.0, 0.0), atol=0.15)
    [asset] = m.asset_states()
    assert numpy.allclose(asset["position"], (x, y, z - 0.2), atol=0.15)


def test_two_back_to_back_are_two_and_each_is_for_its_own(m):
    seen = Observations(m)
    x, y, z = LIGHT
    for k in range(6):
        for shift, way in ((6.0, math.pi), (6.8, 0.0)):
            seen.light(looks((x + shift + 0.05 * k, y, z), way), time=float(k), source="map")
    report = mend(m, seen)
    [added] = of(report, "added")
    assert added["lanes"] == [WEST] and added["sightings"] == 6
    # The other looks away from the junction, where nobody comes from.
    [left] = of(report, "left")
    assert left["sightings"] == 6 and "no lane" in left["why"]


def test_two_that_are_seen_at_one_moment_are_two(m):
    seen, random = Observations(m), numpy.random.default_rng(1)
    for k in range(12):
        for y in (-3.0, -4.3):
            at = random.normal((17.0, y, 5.2), 0.1)
            seen.light(looks(tuple(at), math.pi), time=float(k), source="camera")
    added = of(mend(m, seen), "added")
    assert sorted(round(it["position"][1], 0) for it in added) == [-4.0, -3.0]


def test_a_stop_line_is_put_and_moved_by_how_far_back_it_is(m):
    lane = m.road("road/west").lane(0)
    seen = Observations(m)
    place = (-17.0, -1.75, 0.0)

    def show(error, time):
        # As much of it as is not under another car.
        ends = [(-17.0, 0.0, 0.0), (-17.0, -2.5, 0.0)]
        seen.stop_line(numpy.add(ends, error), time=time, source="camera")

    watch(seen, place, show, most=15.0)
    light(seen, LIGHT, start=100.0)
    report = mend(m, seen)
    line, lit = of(report, "added")
    assert line["kind"] == "stop_line" and line["lanes"] == lit["lanes"] == [WEST]
    [(_, _, setback)] = m.lanes_across((-17.0, 0.0, 0.0), (-17.0, -2.5, 0.0))
    assert setback == pytest.approx(3.0, abs=0.01)
    ends = {it["id"]: it for it in m.objects()}[line["element"]]["lines"][0]
    assert ends[0][0] == pytest.approx(-17.0, abs=0.1)
    m.update_object(line["element"], setback=6.0)
    [moved] = of(mend(m, seen), "moved")
    assert moved["element"] == line["element"] and moved["by"][0] == pytest.approx(3.0, abs=0.1)
    assert not of(mend(m, seen), "moved") and lane.id == WEST


def test_a_crossing_is_put_in_a_junction_and_moved_along_a_road(m):
    def outline(x, wide=5.0):
        return numpy.array([(x + a, y, 0.0) for a in (-2.0, 2.0) for y in (-wide, wide)])

    seen = Observations(m)
    for k in range(5):
        seen.crosswalk(outline(-10.0) + [0.02 * k, 0.0, 0.0], time=float(k), source="camera")
        seen.crosswalk(outline(-40.0, 4.0), time=float(k), source="camera")
        # And one that is on no road.
        seen.crosswalk(outline(-40.0) + [0.0, 40.0, 0.0], time=float(k), source="camera")
    name = m.add_crosswalk(m.road("road/west"), fraction=0.45)
    report = mend(m, seen)
    [added], [moved], [left] = (of(report, action) for action in ("added", "moved", "left"))
    assert numpy.allclose(added["position"][:2], (-9.96, 0.0), atol=0.05) and added["lanes"]
    assert moved["element"] == name and left["element"] is None
    edges = {it["id"]: it for it in m.objects()}[name]["lines"]
    assert numpy.mean(edges, axis=(0, 1))[0] == pytest.approx(-40.0, abs=0.05)
    assert {it["action"] for it in mend(m, seen)["changes"]} == {"kept", "left"}


def test_what_was_not_seen_is_told_and_left(m):
    x, y, z = LIGHT
    lane = m.road("road/west").lane(0)
    name = m.add_traffic_light_seen("gone", (x, y + 8.6, z), (x, y + 7.4, z), 0.4, [lane])
    seen = Observations(m)
    light(seen, LIGHT)
    [unseen] = of(mend(m, seen), "unseen")
    assert unseen["element"] == name
    assert name in {it["id"] for it in m.objects()}


def test_a_log_that_is_off_as_a_whole_is_told(m):
    lane, seen = m.road("road/west").lane(0), Observations(m)
    for k in range(6):
        x, y, z = 17.0, -9.0 + 3.0 * k, 6.0
        m.add_traffic_light_seen("%d" % k, (x, y + 0.6, z), (x, y - 0.6, z), 0.4, [lane])
        for time in range(4):
            seen.light(looks((x + 0.7, y - 0.4, z + 0.2), math.pi), time=float(time), source=str(k))
    before = m.snapshot()
    assert numpy.allclose(mend(m, seen)["shift"], (0.7, -0.4, 0.0), atol=1e-6)
    m.restore(before)
    assert mend(m, seen, tolerance=1.0)["shift"] is None


def test_what_cannot_be_is_refused(m):
    seen = Observations(m)
    seen.light(LIGHT)
    with pytest.raises(ValueError, match="which way they look"):
        mend(m, seen, sightings=1)
    with pytest.raises(ValueError, match="not sign"):
        mend(m, seen, kinds=("sign",))
    with pytest.raises(ValueError, match="somewhere"):
        m.lanes_facing(LIGHT, (0.0, 0.0))
    # As low as one for people on foot.
    assert m.lanes_facing((17.0, -3.0, 3.0), (-1.0, 0.0)) == []
    assert [lane.id for lane in m.lanes_facing(LIGHT, (-1.0, 0.0))] == [WEST]
    assert [lane.id for lane in m.lanes_facing(OTHER, (0.0, 1.0))] == ["lane/north/0"]
    assert isinstance(m, roadgen.Map)
