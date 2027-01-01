"""The numbers: that they are what they say, on things whose answer is known, and that
what was measured brings a map to where it was measured."""

import json
import math

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach

numpy = pytest.importorskip("numpy")

from roadgen import evaluate, fitting  # noqa: E402

LANE = "lane/main/0"


def lanes(width=3.5):
    return [roadgen.Lane(width, "forward"), roadgen.Lane(3.5, "backward")]


def road(**settings):
    m = roadgen.Map(name="m")
    held = {"start": (0, 0, 5), "end": (100, 0, 5), "lanes": lanes(), "name": "main"}
    if "points" in settings:
        del held["start"], held["end"]
    m.add_road(**{**held, **settings})
    return m


def scan(m, spacing=0.5, noise=0.0, seed=1, classes=("road", "gutter")):
    """What a LIDAR would have of the map's surface."""
    surface = evaluate.Surface(m.meshes(classes=classes))
    low, high = surface.vertices.min(axis=0), surface.vertices.max(axis=0)
    grid = numpy.meshgrid(
        numpy.arange(low[0] + 0.01, high[0], spacing), numpy.arange(low[1] + 0.01, high[1], spacing)
    )
    points = numpy.stack([grid[0].ravel(), grid[1].ravel(), numpy.zeros(grid[0].size)], axis=1)
    points[:, 2] = surface.measure(points)["height"]
    points = points[numpy.isfinite(points[:, 2])]
    points[:, 2] += numpy.random.default_rng(seed).normal(0.0, noise, len(points))
    return points


def test_a_cloud_s_distance_is_the_distance():
    m = road()
    points = scan(m) + [0, 0, 0.1]
    found = evaluate.cloud(m, points)
    assert found["count"] == len(points)
    assert found["max"] == pytest.approx(0.1, abs=1e-6)
    assert found["within"] == {
        "0.02": 0.0,
        "0.05": 0.0,
        "0.1": pytest.approx(1.0, abs=1),
        "0.2": 1.0,
    }
    assert {held["element"] for held in found["worst"]} <= {LANE, "lane/main/1"}
    car = [(50, 0, 7.0)] * 10
    found = evaluate.cloud(m, numpy.vstack([points, car]), farthest=0.5)
    assert found["unexplained"] == 10
    json.dumps(found, allow_nan=False)


def test_an_elevation_s_sign_is_the_map_s():
    m = road()
    low = scan(m) - [0, 0, 0.2]
    found = evaluate.elevation(m, numpy.vstack([low, [(0, 500, 5)]]))
    assert found["bias"] == pytest.approx(0.2) and found["unmatched"] == 1


def test_lines_and_assets_are_as_far_off_as_they_were_put(tmp_path):
    m = road()
    left, right = m.lane_boundaries(LANE)
    moved = [(x, y + 0.1, z) for x, y, z in left]
    found = evaluate.boundaries(m, {LANE: {"left": moved, "right": right}})
    # The lane is driven towards +x, so what is at a greater y is to its left.
    assert found["lanes"][LANE]["left"]["bias"] == pytest.approx(0.1)
    assert found["lanes"][LANE]["right"]["max"] < 1e-9
    m.asset_root = tmp_path
    box = Model("box")
    box.box((-1, -1, 0), (1, 1, 1), box.material("Paint", "#808080"))
    attach(m, "box", box, position=(20, 10, 5), heading=0.1, semantic_class="static")
    truth = {"asset/box": Transform.from_rpy((20, 10.3, 5.4), yaw=0.1 + math.radians(5))}
    [entry] = evaluate.poses(m, truth)["assets"].values()
    assert entry["position"] == pytest.approx(0.5)
    assert entry["plan"] == pytest.approx(0.3) and entry["height"] == pytest.approx(-0.4)
    assert entry["angle_deg"] == pytest.approx(5.0)


class Held:
    """A mesh of the test's own."""

    semantic_class, elements = "road", ["lane/x"]

    def __init__(self, name, vertices, triangles):
        self.id, self._vertices, self._triangles = name, vertices, triangles

    def arrays(self):
        return {
            "vertices": numpy.array(self._vertices, float),
            "triangles": numpy.array(self._triangles),
            "elements": numpy.zeros(len(self._triangles), int),
        }


def slab(name, x, width=10.0, z=0.0):
    corners = [(x, 0, z), (x + width, 0, z), (x + width, 10, z), (x, 10, z)]
    return Held(name, corners, [(0, 1, 2), (0, 2, 3)])


def test_a_crack_is_found_and_a_seam_is_not():
    closed = evaluate.scene([slab("a", 0), slab("b", 10)])["seams"]
    assert closed["cracks"] == 0
    # One long edge against two short: there is no gap where they meet.
    halves = [
        Held("b", [(10, 0, 0), (20, 0, 0), (10, 5, 0)], [(0, 1, 2)]),
        Held("c", [(10, 5, 0), (20, 0, 0), (20, 10, 0), (10, 10, 0)], [(0, 1, 2), (0, 2, 3)]),
    ]
    assert evaluate.scene([slab("a", 0), *halves])["seams"]["cracks"] == 0
    for apart in ({"x": 10.1}, {"x": 10, "z": 0.1}):
        found = evaluate.scene([slab("a", 0), slab("b", **apart)])["seams"]
        assert found["cracks"] == 2, apart
        assert found["widest"] == pytest.approx(0.1, abs=1e-6)
        assert found["where"][0]["position"][0] == pytest.approx(10, abs=0.2)


def test_what_is_doubled_and_what_is_no_triangle_is_counted():
    flat = Held("flat", [(0, 0, 0), (1, 0, 0), (2, 0, 0)], [(0, 1, 2)])
    twin = slab("twin", 0)
    found = evaluate.scene([slab("a", 0), twin, flat])
    assert found["doubled"]["count"] == 2 and found["triangles"]["no_area"] == 1


def test_the_generator_s_own_ground_has_no_crack_but_at_its_ends():
    m = road()
    m.generate_land(relief=2.0)
    found = evaluate.scene(m)
    assert found["triangles"]["no_area"] == found["triangles"]["not_finite"] == 0
    assert found["doubled"]["count"] == 0
    # A road that ends has land behind it that a verge raises over it.
    for held in found["seams"]["where"]:
        assert min(abs(held["position"][0]), abs(held["position"][0] - 100)) < 0.1


def test_pictures_and_masks():
    rng = numpy.random.default_rng(0)
    photo = rng.integers(0, 256, (40, 60, 3), dtype="u1")
    same = evaluate.images(photo, photo)
    assert same["psnr"] is None and same["ssim"] == pytest.approx(1.0)
    grey = numpy.full((40, 60), 0.5)
    found = evaluate.images(grey, grey + 0.1)
    assert found["psnr"] == pytest.approx(20.0)
    mask = numpy.zeros((40, 60), bool)
    mask[:, :30] = True
    spoilt = grey.copy()
    spoilt[:, 30:] = 0.0
    assert evaluate.images(grey, spoilt, mask=mask)["mse"] == 0.0
    noisy = numpy.clip(photo / 255 + rng.normal(0, 0.3, photo.shape), 0, 1)
    assert evaluate.images(photo, noisy)["ssim"] < 0.9
    with pytest.raises(ValueError):
        evaluate.images(grey, grey[1:])
    truth = numpy.array([[1, 1, 2, 2], [1, 1, 2, 0]])
    seen = numpy.array([[1, 1, 1, 2], [1, 1, 2, 2]])
    found = evaluate.masks(truth, seen, {"road": 1, "sidewalk": 2}, ignore=[0])
    assert found["iou"] == {"road": 0.8, "sidewalk": pytest.approx(2 / 3)}


def test_a_line_in_a_picture_is_as_many_pixels_off():
    m = road()
    camera = Camera("c", 640, 480, 500, pose=Transform.looking_at((0, -1.75, 7), (30, -1.75, 5)))
    line = evaluate.project_line(camera, m.lane_boundaries(LANE)[0])
    assert len(line) > 50
    shifted = [(u + 3, v) for u, v in line if 0 <= v < 480]
    found = evaluate.markings(m, camera, {LANE: {"left": line}})
    assert found["max"] < 1e-6
    assert 1 < evaluate.markings(m, camera, {LANE: {"left": shifted}})["median"] <= 3 + 1e-6
    away = Camera("c", 640, 480, 500, pose=Transform.looking_at((0, 0, 7), (-30, 0, 7)))
    assert evaluate.markings(m, away, {LANE: {"left": line}})["lanes"][LANE]["left"] is None


@pytest.fixture
def town():
    m = roadgen.Map(name="town", origin=(35.6, 139.7, 10.0), projection="mgrs")
    crossing = m.add_junction("j")
    west = m.add_road(start=(-100, 0, 5), end=(-15, 0, 5), lanes=lanes(), name="west")
    east = m.add_road(start=(15, 0, 5), end=(100, 0, 6), lanes=lanes(), name="east")
    north = m.add_road(start=(0, 15, 5), end=(0, 100, 8), lanes=lanes(), name="north")
    m.connect(west, east, crossing)
    m.connect(west, north, crossing)
    line = m.add_stop_line(west.lane(0))
    light = m.add_traffic_light(west.lane(0))
    m.add_traffic_light_rule([light], [west.lane(0)], line)
    return m


def test_the_hd_maps_and_the_scene_are_of_one_map(town):
    found = evaluate.hd_map(town)
    assert found["ok"], found["problems"]
    for name in ("lanelet2", "opendrive"):
        held = found["connectivity"][name]
        assert held["compared"] == found["connectivity"]["movements"] > 0
    assert found["boundaries"]["max"] < 1e-3 and found["centrelines"]["max"] < 1e-3
    assert found["rules"]["traffic_lights"] == 1
    assert found["rules"]["lights_without_a_stop_line"] == []
    json.dumps(found, allow_nan=False)


def test_pavements_lead_both_ways_and_a_lane_may_turn_right_round():
    road_map = roadgen.Map("turns")
    junction = road_map.add_junction("x")
    lanes = [
        roadgen.Lane(3.5, "backward"),
        roadgen.Lane(2, "backward", type_="sidewalk"),
        roadgen.Lane(3.5, "forward"),
        roadgen.Lane(2, "forward", type_="sidewalk"),
    ]
    # Every arm runs out of the junction, so that each pavement meets the next at its start.
    ends = {"w": (-1, 0), "e": (1, 0), "n": (0, 1)}
    arms = {
        name: road_map.add_road(
            name=name, start=(12 * x, 12 * y, 0), end=(60 * x, 60 * y, 0), lanes=lanes
        )
        for name, (x, y) in ends.items()
    }
    for a, b in ("we", "wn", "en"):
        road_map.connect(arms[a], arms[b], junction=junction, ends=("start", "start"))
    # And one that goes back farther than it came.
    one_way = [roadgen.Lane(3.5, "forward")]
    there = road_map.add_road(name="there", start=(-60, 40, 0), end=(-12, 40, 0), lanes=one_way)
    back = road_map.add_road(name="back", start=(-18, 52, 0), end=(-60, 52, 0), lanes=one_way)
    road_map.connect(there, back, junction=road_map.add_junction("round"))
    walked = [a for a, _ in road_map.connections() if road_map.lane_type(a) == "sidewalk"]
    assert len(walked) == 6
    assert evaluate.hd_map(road_map)["problems"] == []


def test_a_map_that_disagrees_is_found_out(town, monkeypatch):
    """The checks compare with what the map says, so one that says otherwise is caught."""

    class Other:
        def __init__(self, held):
            self._held = held

        def __getattr__(self, name):
            return getattr(self._held, name)

        def connections(self):
            return self._held.connections()[1:] + [(LANE, LANE)]

        def lane_centerline(self, lane):
            return [(x, y, z + 0.3) for x, y, z in self._held.lane_centerline(lane)]

    found = evaluate.hd_map(Other(town))
    assert not found["ok"]
    said = " ".join(found["problems"])
    assert "which the map does not have" in said
    assert "0.300 m off" in said and "the ground is" in said


def test_a_road_is_brought_to_where_it_was_scanned():
    bank = [(0, 0.0), (50, 0.04), (100, 0.0)]
    truth = road()
    heights = [(0, 5), (30, 5.6), (70, 4.7), (100, 5.2)]
    truth.update_road("road/main", elevation=heights, superelevation=bank)
    points = scan(truth, noise=0.01)
    # And a car on it.
    car = [(x, y, 6.2) for x in numpy.arange(40, 44, 0.3) for y in numpy.arange(-2.5, -0.8, 0.3)]
    points = numpy.vstack([points, car])
    m = road()
    before = evaluate.cloud(m, points, farthest=2.0)["rmse"]
    heights, banks = fitting.road_heights(m, "road/main", points)
    m.update_road("road/main", elevation=heights, superelevation=banks)
    after = evaluate.elevation(truth, scan(m))
    assert before > 0.2 and after["rmse"] < 0.05
    assert evaluate.hd_map(m)["ok"]


def test_a_lane_is_made_as_wide_as_it_was_seen():
    truth = road()
    truth.update_lane(LANE, width=[(0, 3.5), (50, 4.4), (100, 3.5)])
    left, right = truth.lane_boundaries(LANE)
    m = road()
    width = fitting.lane_width(m, LANE, left, right)
    m.update_lane(LANE, width=width)
    seen = {LANE: {"left": left, "right": right}}
    assert evaluate.boundaries(m, seen)["max"] < 0.06
    # Seen the other way round, it is the same lane.
    assert fitting.lane_width(road(), LANE, left[::-1], right[::-1]) == pytest.approx(
        [pytest.approx(pair) for pair in width]
    )
    # The inner edge is the line's, and is not moved by a width.
    moved = [(x, y + 0.4, z) for x, y, z in left]
    with pytest.raises(fitting.FitError, match="0.40 m"):
        fitting.lane_width(m, LANE, moved, right)
    with pytest.raises(fitting.FitError, match="wide"):
        fitting.lane_width(m, LANE, left, [(x, y - 0.1, z) for x, y, z in left])


def test_a_line_is_drawn_where_it_was_seen():
    seen = [(x, 3 * math.sin(math.pi * x / 100) ** 2, 0) for x in range(0, 101, 2)]
    m = road()
    m.update_road("road/main", points=fitting.reference_points(m, "road/main", seen))
    line = [point for _, point in m.reference_line("road/main")]
    assert line[0] == pytest.approx((0, 0, 5)) and line[-1] == pytest.approx((100, 0, 5))
    assert numpy.abs(evaluate._along(line, seen)[0]).max() < 0.2


def test_the_land_is_the_scan_s_and_not_the_road_s():
    height = lambda x, y: 5 + 0.05 * abs(y)  # noqa: E731
    grid = [(x, y, height(x, y)) for x in range(-20, 121) for y in range(-40, 41)]
    trees = [(x, 20.0, 12.0) for x in range(0, 100, 7)]
    m = road()
    thin = fitting.ground_points(grid + trees, m, cell=5.0)
    assert len(thin) < len(grid) / 10
    assert min(abs(y) for x, y, _ in thin if 0 <= x <= 100) > 3.5
    m.set_ground_points(thin)
    assert (
        evaluate.elevation(m, [p for p in grid if abs(p[1]) > 12 and 0 < p[0] < 100])["p95"] < 0.15
    )


@pytest.mark.parametrize("stated", [True, False])
def test_a_pavement_is_as_high_in_a_junction_as_before_it(stated):
    """Whether the map says how high it is or the generator does: a kerb up, once."""
    lift = {"height": (0.15, 0.15)} if stated else {}
    street = [
        roadgen.Lane(3.5, "forward"),
        roadgen.Lane(2.0, "forward", type_="sidewalk", **lift),
        roadgen.Lane(3.5, "backward"),
    ]
    m = roadgen.Map(name="m")
    crossing = m.add_junction("j")
    west = m.add_road(start=(-60, 0, 5), end=(-15, 0, 5), lanes=street, name="west")
    east = m.add_road(start=(15, 0, 5), end=(60, 0, 5), lanes=street, name="east")
    m.connect(west, east, crossing)
    surface = evaluate.Surface(m.meshes(classes=evaluate.GROUND))
    places = [(x, -4.5, 5) for x in (-40, -16, -14, 0, 14, 16, 40)]
    assert surface.measure(places)["height"] == pytest.approx([5.15] * len(places), abs=1e-6)
    # And its kerb comes down to the road, with no gap under it.
    for held in evaluate.scene(m)["seams"]["where"]:
        assert abs(abs(held["position"][0]) - 60) < 0.1, held
