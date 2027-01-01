"""What a drive says of the lanes: that a map which allows it is not complained of, however
the vehicle wandered, and that one which does not is told where and by which lanes."""

import math

import pytest

import roadgen
from roadgen.frames import Transform
from roadgen.project import Project
from roadgen.scene import SceneManager

numpy = pytest.importorskip("numpy")

from roadgen.driven import driven  # noqa: E402
from roadgen.evaluation import against  # noqa: E402
from roadgen.observations import Observations  # noqa: E402

TWO = ["forward", "backward"]


def lanes(ways):
    return [roadgen.Lane(3.5, way) for way in ways]


def crossing(east=TWO, joined=("we", "sw", "se")):
    """Three roads that meet: from the west, on to the east, and from the south. One keeps
    to the right, so the way out of the west is `lane/w/0` and that into the south
    `lane/s/1`."""
    m = roadgen.Map(name="t", origin=(35.6, 139.7, 0.0))
    roads = {
        "w": m.add_road(start=(-80, 0, 0), end=(-12, 0, 0), lanes=lanes(TWO), name="w"),
        "e": m.add_road(start=(12, 0, 0), end=(80, 0, 0), lanes=lanes(east), name="e"),
        "s": m.add_road(start=(0, -80, 0), end=(0, -12, 0), lanes=lanes(TWO), name="s"),
    }
    junction = m.add_junction("j")
    for a, b in joined:
        ends = ("end", "start" if b == "e" else "end")
        m.connect(roads[a], roads[b], junction=junction, ends=ends)
    return m


EAST = [(-80, -1.75), (80, -1.75)]
#: Out of the west and around the corner into the south.
SOUTH = [
    (-80, -1.75),
    *((-12 + 10.25 * math.sin(a), -12 + 10.25 * math.cos(a)) for a in numpy.linspace(0, 1.57, 9)),
    (-1.75, -80),
]


def drive(line, z=0.0, faces=0.0, speed=8.0, every=0.1):
    """Poses along a line, turned by `faces` from the way it goes."""
    poses = []
    for (x, y), (u, v) in zip(line, line[1:]):
        count = max(1, round(math.dist((x, y), (u, v)) / (speed * every)))
        yaw = math.atan2(v - y, u - x) + faces
        for k in range(count):
            place = x + (u - x) * k / count, y + (v - y) * k / count, z
            poses.append((len(poses) * every, Transform.from_rpy(place, yaw=yaw)))
    return poses


def seen(road_map, *drives):
    observations = Observations(road_map)
    for number, poses in enumerate(drives):
        for time, pose in poses:
            observations.pose(1000.0 * number + time, pose, source="ndt", origin="estimated")
    return observations


@pytest.mark.parametrize("line", [EAST, SOUTH], ids=["on", "around the corner"])
@pytest.mark.parametrize("beside", [-0.8, 0.0, 0.8])
@pytest.mark.parametrize("every", [0.1, 0.9])
def test_a_drive_that_the_map_allows_is_not_complained_of(line, beside, every):
    to = "lane/e/0" if line is EAST else "lane/s/1"
    line = [(x, y + beside) for x, y in line] if line is EAST else line
    found = driven(crossing(), drive(line, every=every))
    assert found["metres"] > 140
    assert found["wrong_way"] == {} and found["missing"] == [] and found["outside"] == []
    assert found["backward"] == 0.0
    assert {"lane/w/0", to} < set(found["lanes"])


def test_to_go_around_something_is_not_to_go_the_wrong_way():
    around = [(-80, -1.75), (-60, -1.75), (-50, -0.6), (-35, -0.6), (-25, -1.75), (80, -1.75)]
    found = driven(crossing(), drive(around))
    assert found["wrong_way"] == {} and found["missing"] == []


def test_a_lane_that_goes_the_other_way_is_told():
    found = driven(crossing(), drive([(80, -1.75), (-80, -1.75)]))
    assert found["missing"] == [] and set(found["wrong_way"]) == {"lane/w/0", "lane/e/0"}
    assert found["wrong_way"]["lane/w/0"] == pytest.approx(68, abs=2)
    assert found["wrong_way"]["lane/e/0"] == pytest.approx(68, abs=2)


def test_a_way_that_the_map_has_not_is_from_road_to_road():
    # Other ways through the junction are over some of it, and are not what is missing.
    for line, joined, to in ((SOUTH, ("we", "se"), "lane/s/1"), (EAST, ("sw", "se"), "lane/e/0")):
        [missing] = driven(crossing(joined=joined), drive(line))["missing"]
        assert (missing["from"], missing["to"], missing["times"]) == ("lane/w/0", to, 1)
        assert math.dist(missing["position"][:2], (0, 0)) < 20


def test_one_changes_lanes_within_a_road_and_not_out_of_it():
    m = roadgen.Map(name="t", origin=(35.6, 139.7, 0.0))
    a = m.add_road(start=(0, 0, 0), end=(60, 0, 0), lanes=lanes(["forward"] * 2), name="a")
    b = m.add_road(start=(60, 0, 0), end=(120, 0, 0), lanes=lanes(["forward"] * 2), name="b")
    m.connect(a, b)
    left, right = (m.lane_centerline("lane/a/%d" % k)[0][1] for k in (0, 1))
    for x in (20, 55, 65):
        found = driven(m, drive([(0, left), (x, left), (x + 25, right), (120, right)]))
        assert found["missing"] == [] and found["wrong_way"] == {} and found["outside"] == []


def test_a_road_under_another_is_not_driven():
    m = roadgen.Map(name="t", origin=(35.6, 139.7, 0.0))
    m.add_road(start=(-50, 0, 0), end=(50, 0, 0), lanes=lanes(["forward"]), name="low")
    high = [roadgen.Lane(3.5, "backward")]
    m.add_road(start=(-50, -3.5, 6), end=(50, -3.5, 6), lanes=high, name="high")
    y = m.lane_centerline("lane/low/0")[0][1]
    assert set(driven(m, drive([(-50, y), (50, y)], z=0.5))["lanes"]) == {"lane/low/0"}


def test_what_was_not_driven_forward_says_nothing():
    m = crossing()
    found = driven(m, drive(EAST, faces=math.pi))
    assert found["metres"] == 0.0 and found["backward"] == pytest.approx(159, abs=1)
    codes = {held["code"] for held in against(m, seen(m, drive(EAST, faces=math.pi)))["warnings"]}
    assert "not-forward" in codes
    # Nor does it where the vehicle was lost for a while, or stood and its pose shook.
    poses = drive(EAST)
    lost = poses[:85] + [(time + 5, pose) for time, pose in poses[115:]]
    assert driven(crossing(joined=("sw", "se")), lost)["missing"] == []
    shook = [(k * 0.1, Transform((-40 + 0.3 * (-1) ** k, -1.75, 0))) for k in range(100)]
    assert driven(m, shook)["metres"] == 0.0
    assert driven(m, [])["metres"] == 0.0


def test_a_map_is_put_right_by_where_was_driven(tmp_path):
    """The way to the east is one way, and the wrong one, and nothing leads into it: one
    after the other is put right. A road that is taken away instead is no better."""
    m = crossing(joined=("sw",))
    m.update_road("road/e", lanes=lanes(["backward"]), start=(12, -3.5, 0), end=(80, -3.5, 0))
    project = Project(tmp_path / "p", SceneManager(m, tile_size=40.0))
    log = seen(m, drive(EAST))

    def look():
        return project.evaluate(observations=log)

    first = look()
    assert first.value("wrong_way") > 0.4 and first.value("missing_connections") == 0
    [worst] = first.worst("wrong_way", by="element", count=1)
    assert worst["of"] == {"element": "lane/e/0"} and worst["value"] == 1.0
    assert worst["origins"] == ["estimated"]
    start = project.commit("as it was")

    with project.transaction():
        project.map.remove_road("road/e")
    gone = look()
    assert gone.value("wrong_way") == 0.0 and gone.value("off_lane") > 0.4
    assert not gone.is_improved(first)
    project.restore(start)

    with project.transaction():
        project.map.update_road(
            "road/e", lanes=lanes(["forward"]), start=(12, 0, 0), end=(80, 0, 0)
        )
    turned = look()
    assert turned.compare(first)["wrong_way"]["verdict"] == "better"
    # What was hidden by that is told now.
    [held] = turned.worst("missing_connections", by="element")
    assert held["of"] == {"element": "lane/w/0"}
    assert [its["to"] for its in held["missing"]] == ["lane/e/0"]
    assert "no-connection" in {held["code"] for held in turned["warnings"]}

    with project.transaction():
        place = project.map
        place.connect(
            place.road("road/w"), place.road("road/e"), junction=place.junction("junction/j")
        )
    joined = look()
    assert joined.is_improved(turned)
    assert joined.value("missing_connections") == joined.value("off_lane") == 0.0
