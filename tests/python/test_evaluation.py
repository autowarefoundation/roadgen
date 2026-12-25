"""Everything that was seen of a place against the map of it: that each kind of observation
is brought into the map's frame and kept, that each number is what it says and names what
is wrong, and that better is told from worse."""

import json
import math

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.project import Project
from roadgen.scene import SceneManager

numpy = pytest.importorskip("numpy")

from roadgen import evaluate  # noqa: E402
from roadgen.evaluation import METRICS, against  # noqa: E402
from roadgen.observations import Observations  # noqa: E402

LANE = "lane/main/0"
STOP = "object/stopline/main_0/end"
SIGN = "object/trafficsign/main_0/end/274-50"


@pytest.fixture
def town(tmp_path):
    return build(tmp_path)


def build(folder, bank=None):
    m = roadgen.Map(name="t", origin=(35.6, 139.7, 0.0))
    m.asset_root = str(folder)
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    more = {} if bank is None else {"superelevation": bank}
    road = m.add_road(start=(0, 0, 5), end=(100, 0, 5), lanes=lanes, name="main", **more)
    m.add_stop_line(road.lane(0))
    m.add_traffic_sign(road.lane(0), "274-50")
    m.add_traffic_light(road.lane(0))
    m.add_crosswalk(road)
    return m


def grid(z=5.0, spacing=0.25, until=100.0):
    """A scan of the flat road."""
    x, y = numpy.meshgrid(numpy.arange(1, until - 1, spacing), numpy.arange(-3.4, 3.4, spacing))
    return numpy.stack([x.ravel(), y.ravel(), numpy.full(x.size, z)], axis=1)


# Giving them


def test_what_is_seen_from_the_vehicle_is_where_it_was_on_the_map(town):
    seen = Observations(town)
    seen.pose(10.0, Transform.from_rpy((0, 0, 5), yaw=0.0), source="ndt")
    seen.pose(10.5, Transform.from_rpy((10, 0, 5), yaw=math.pi / 2), source="ndt")
    mount = Transform((1.0, 0.0, 2.0))
    held = seen.cloud([(3, 0, -2)], frame="vehicle", time=10.5, mount=mount, source="top lidar")
    assert held.values["points"][0] == pytest.approx((10, 4, 5))
    assert (held.frame, held.time, held.source) == ("vehicle", 10.5, "top lidar")
    # Between two poses it is between them, and turned by half.
    middle = seen.ego(10.25)
    assert middle.position == pytest.approx((5, 0, 5))
    assert middle.heading == pytest.approx(math.pi / 4)
    with pytest.raises(ValueError, match="no pose"):
        seen.cloud([(0, 0, 0)], frame="vehicle", time=11.0)
    with pytest.raises(ValueError, match="has a time"):
        seen.cloud([(0, 0, 0)], frame="vehicle")
    seen.pose(20.0, Transform())
    with pytest.raises(ValueError, match="within 1 s"):
        seen.ego(15.0)


def test_every_frame_is_brought_to_the_maps(town):
    seen = Observations(town)
    here = (30.0, 2.0, 5.0)
    for frame, there in {
        "map": here,
        "unreal": (30.0, -2.0, 5.0),
        "autoware": town.to_autoware([here])[0],
        "wgs84": town.to_wgs84([here])[0],
    }.items():
        held = seen.elevation([there], frame=frame)
        assert held.values["points"][0] == pytest.approx(here, abs=1e-3), frame
        assert held.frame == frame
        pose = Transform.from_rpy(there, yaw=-0.3 if frame == "unreal" else 0.3)
        turned = seen.object(pose, frame=frame).values
        assert turned["position"] == pytest.approx(here, abs=1e-3)
        heading = Transform(turned["position"], turned["orientation"]).heading
        assert heading == pytest.approx(0.3, abs=1e-2), frame
    moved = seen.elevation([(0, 0, 0)], frame=Transform(here))
    assert moved.values["points"][0] == pytest.approx(here) and moved.frame == "given"
    with pytest.raises(ValueError, match="a frame is"):
        seen.elevation([here], frame="utm")
    with pytest.raises(ValueError, match="has no map"):
        Observations().elevation([here], frame="wgs84")


def test_what_was_seen_is_kept_with_all_that_is_known_of_it(town, tmp_path):
    seen = Observations(town)
    seen.cloud(grid(), source="lidar", time=3.0)
    seen.boundary([(0, 0, 5), (50, 0, 5)], LANE, "left", origin="estimated", confidence=0.6)
    seen.reading("imu", 3.0, {"angular_velocity": [0, 0, 0.1]})
    camera = Camera("front", 4, 2, 10)
    (tmp_path / "a.png").write_bytes(b"picture")
    seen.image(camera, tmp_path / "a.png", depth=numpy.ones((2, 4)), source="cam0")
    seen.remove("cloud/0")
    seen.cloud(grid(), origin="generated", source="a model")
    seen.save(tmp_path / "kept")
    again = Observations.load(tmp_path / "kept", town)
    assert [held.told() for held in again] == [held.told() for held in seen]
    assert again["image/3"].values["image"] == str(tmp_path / "a.png")
    assert (again["cloud/4"].values["points"] == grid()).all()
    assert [held.id for held in again.of("cloud", "boundary", origins=("estimated",))] == [
        "boundary/1"
    ]
    assert not again.of("boundary", confidence=0.7)
    assert again.pose(1.0, Transform()).id == "pose/5"
    with pytest.raises(ValueError, match="no normals"):
        seen.cloud([(35.6, 139.7, 0)], normals=[(0, 0, 1)], frame="wgs84")
    with pytest.raises(ValueError, match="on the vehicle"):
        seen.sign((0, 0, 0), mount=Transform())
    for wrong in ({"origin": "guessed"}, {"confidence": 2.0}):
        with pytest.raises(ValueError):
            seen.elevation([(0, 0, 0)], **wrong)


# What they come to


def test_a_scan_says_which_element_and_which_tile_is_off(town):
    seen = Observations(town)
    points = grid()
    raised = (points[:, 0] > 50) & (points[:, 1] < 0)
    points[raised, 2] += 0.2
    seen.cloud(points)
    seen.cloud([(50, 0, 30)] * len(points))
    normals = numpy.tile([0.0, math.sin(0.1), math.cos(0.1)], (len(points), 1))
    seen.cloud(points, normals=normals)
    found = against(town, seen, revision="r")
    assert found["revision"] == "r"
    assert found.value("unexplained_points") == pytest.approx(1 / 3)
    lane = found.value("point_to_plane", element=LANE)
    assert lane == pytest.approx(0.2 / math.sqrt(2), rel=0.02)
    assert found.value("point_to_plane", element="lane/main/1") == pytest.approx(0.0, abs=1e-6)
    assert found.worst("point_to_plane", by="tile")[0]["of"] == {"tile": [1, -1]}
    worst = [held["of"]["element"] for held in found.worst("point_to_plane", by="element")]
    assert worst.index(LANE) < worst.index("lane/main/1")
    assert found.value("surface_normal") == pytest.approx(math.degrees(0.1), rel=1e-3)
    assert 0.0 < found.value("chamfer") < 0.4
    [whole] = [f for f in found["findings"] if f["metric"] == "point_to_plane" and not f["of"]]
    assert whole["observations"] == ["cloud/0", "cloud/1", "cloud/2"]
    assert whole["origins"] == ["measured"] and whole["statistics"]["count"] == 2 * len(points)
    assert {held["metric"] for held in found["findings"]} <= set(METRICS)
    json.dumps(found, allow_nan=False)


def test_a_chamfer_distance_is_about_how_far_apart_the_points_are(town):
    surface = evaluate.Surface(town.meshes(classes=["road"]))
    right = evaluate.chamfer(surface, grid(), spacing=0.1)
    wrong = evaluate.chamfer(surface, grid(5.5), spacing=0.1)
    assert right["to_surface"]["mean"] < 0.06 and right["to_scan"]["mean"] < 0.13
    assert wrong["chamfer"] == pytest.approx(1.0, abs=0.05)
    low, high = numpy.array([0, -3.5, 0]), numpy.array([100, 3.5, 10])
    samples = surface.samples(0.1, low, high)
    assert len(samples) == pytest.approx(70000, rel=0.01)
    assert surface.measure(samples)["distance"].max() < 1e-6
    # A few at a time they are the same, and where nothing looked there are none.
    assert (surface.samples(0.1, low, high, at_once=999) == samples).all()
    some = surface.samples(0.1, low, high, where=lambda at: at[:, 0] < 10)
    assert some[:, 0].max() < 10 and len(some) == pytest.approx(7000, rel=0.01)


def test_a_line_is_near_all_along_and_not_at_its_corners_alone():
    line = [[(0, 0, 0), (10, 0, 0)], [(0, 5, 0)]]
    points = numpy.array([(5, 1, 0), (0, 7, 0)], float)
    assert evaluate._nearest(points, line, joined=True).tolist() == [1.0, 2.0]


def test_what_a_model_made_up_is_not_held_against_the_map(town):
    seen = Observations(town)
    seen.elevation(grid(6.0), origin="generated", source="a model")
    found = against(town, seen)
    assert found.value("elevation") is None
    assert [held["code"] for held in found["warnings"]] == ["origin-left-out"]
    found = against(town, seen, origins=("generated",))
    assert found.value("elevation") == pytest.approx(1.0, abs=1e-3)
    assert [f for f in found["findings"] if f["metric"] == "elevation"][0]["origins"] == [
        "generated"
    ]


def test_a_line_and_a_sign_are_of_the_nearest_there_is(town):
    seen = Observations(town)
    line = [(x, -3.6, 5.0) for x in range(10, 60, 5)]
    seen.boundary(line)
    seen.boundary(line, LANE, "right")
    seen.boundary([(0, 80, 5), (10, 80, 5)])
    seen.boundary(line, "lane/none/0", "left")
    # Its plate is 70 cm across, and the pole under it is not what is seen of a sign.
    [drawn] = [mesh.arrays() for mesh in town.meshes(elements=[SIGN])]
    plate = drawn["vertices"][drawn["triangles"][drawn["materials"] == 1]].reshape(-1, 3)
    middle = (plate.min(axis=0) + plate.max(axis=0)) / 2
    seen.sign(middle + [2.0, 0, 0], code="274-60")
    seen.sign((500, 0, 0))
    seen.stop_line([(99.7, 0, 5), (99.7, -3.5, 5)])
    found = against(town, seen)
    assert found.value("lane_boundary", element=LANE) == pytest.approx(0.1)
    [sign] = [f for f in found["findings"] if f["of"] == {"element": SIGN}]
    assert sign["metric"] == "object_position" and 1.0 < sign["value"] <= 2.0
    # How to move it to be where it was seen.
    assert sign["move"] == pytest.approx([2.0, 0, 0], abs=1e-3)
    assert found.value("stop_line", element=STOP) == pytest.approx(0.0, abs=0.02)
    assert found.value("unmatched_observations") == 3
    codes = [held["code"] for held in found["warnings"]]
    assert sorted(codes) == ["another-sign", "no-such-line", "not-in-the-map"]
    assert [held["code"] for held in found["errors"]] == ["no-such-element"]


def test_a_line_under_a_bridge_is_not_of_the_road_over_it(tmp_path):
    m = build(tmp_path)
    lanes = [roadgen.Lane(3.5, "forward")]
    m.add_road(start=(0, 0, 12), end=(100, 0, 12), lanes=lanes, name="over")
    seen = Observations(m)
    seen.boundary([(20, 0.1, 12), (60, 0.1, 12)], side="left")
    seen.boundary([(20, 0.2, 5), (60, 0.2, 5)], side="left")
    found = against(m, seen)
    assert found.value("lane_boundary", element="lane/over/0") == pytest.approx(0.1)
    lower = [f["of"] for f in found["findings"] if f["metric"] == "lane_boundary"]
    assert len(lower) == 3


def test_an_asset_is_told_where_it_was_seen(town):
    box = Model("box")
    box.box((-0.5, -0.5, 0), (0.5, 0.5, 2), box.material("Paint", "#808080"))
    attach(town, "box", box, position=(50, -8, 5))
    seen = Observations(town)
    seen.object(Transform.from_rpy((50.5, -8, 6), yaw=0.1), element="asset/box", label="box")
    seen.object((3, 3, 3), label="car")
    found = against(town, seen)
    [held] = found.worst("object_position", by="asset")
    assert held["of"] == {"asset": "asset/box"} and held["move"] == pytest.approx([0.5, 0, 1])
    assert found.value("object_angle", asset="asset/box") == pytest.approx(math.degrees(0.1))


# Against pictures


CAMERA = Camera("front", 40, 20, 20, pose=Transform.looking_at((10, -1.7, 7), (30, -1.7, 5)))


def rendered(folder, camera=CAMERA, revision="r", **pictures):
    """What a session would have rendered, without one."""
    from roadgen._roadgen import semantic_classes

    folder.mkdir(exist_ok=True)
    files = {}
    for kind, picture in pictures.items():
        files[kind] = "front_%s.npy" % kind
        numpy.save(folder / files[kind], picture)
    return {
        "revision": revision,
        "directory": str(folder),
        "classes": {**semantic_classes(), "sky": 99},
        "elements": [LANE, "lane/main/1"],
        "objects": [{"instance": 7, "id": "asset/box"}],
        "renders": [
            {
                "camera": camera.to_dict(),
                "files": files,
                "made": {kind: {"how": "drawn", "revision": revision} for kind in files},
            }
        ],
    }


def test_a_photograph_says_which_element_looks_or_stands_wrong(town, tmp_path):
    from roadgen._roadgen import semantic_classes

    shape = CAMERA.height, CAMERA.width
    elements = numpy.ones(shape, int)
    elements[:, 20:] = 2
    depth = numpy.full(shape, 10.0)
    depth[0] = numpy.inf
    road = semantic_classes()["road"]
    classes = numpy.full(shape, road)
    classes[:5] = 99
    instances = numpy.where(elements == 2, 7, 0)
    renders = rendered(
        tmp_path / "r", semantic=classes, element=elements, depth=depth, instance=instances
    )
    seen = Observations(town)
    # Twice as large, as a camera's picture is beside a preview.
    large = Camera("front", 80, 40, 40, pose=CAMERA.pose)
    truth = numpy.full((40, 80), 10.0)
    truth[:, 40:] = 9.5
    labels = numpy.ones((40, 80), int)
    labels[:20] = 5
    things = numpy.zeros((40, 80), int)
    things[:, 60:] = 3
    seen.image(
        large, labels=labels, classes={"road": 1, "sky": 5}, depth=truth,
        instances=things, names={3: "asset/box"},
    )  # fmt: skip
    found = against(town, seen, renders, revision="r")
    assert found.value("depth", element=LANE) == 0.0
    assert found.value("depth", element="lane/main/1") == pytest.approx(0.5)
    assert found.value("depth", camera="front") == pytest.approx(0.5 / math.sqrt(2), rel=1e-3)
    assert found.value("semantic_iou", **{"camera": "front", "class": "sky"}) == 0.5
    assert found.value("semantic_iou", **{"camera": "front", "class": "road"}) == pytest.approx(
        10 / 15
    )
    assert found.value("instance_iou", asset="asset/box") == 0.5
    assert [held["code"] for held in found["warnings"]] == ["sees-nothing"]


def test_a_photograph_and_a_render_that_are_not_of_one_thing_are_not_compared(town, tmp_path):
    depth = numpy.full((20, 40), 10.0)
    renders = rendered(tmp_path / "r", depth=depth)
    codes = lambda seen, **more: [  # noqa: E731
        held["code"]
        for kind in ("warnings", "errors")
        for held in against(town, seen, **more)[kind]
    ]

    def of(camera, **pictures):
        seen = Observations(town)
        seen.image(camera, **pictures)
        return seen

    moved = Camera("front", 40, 20, 20, pose=Transform((10, 0, 7), CAMERA.pose.orientation))
    assert codes(of(moved, depth=depth), renders=renders) == ["another-view"]
    odd = Camera("front", 60, 30, 30, pose=CAMERA.pose)
    assert codes(of(odd, depth=numpy.ones((30, 60))), renders=renders) == ["another-size"]
    assert codes(of(Camera("rear", 4, 2, 3), depth=numpy.ones((2, 4))), renders=renders) == [
        "not-rendered"
    ]
    assert codes(of(CAMERA, depth=depth)) == ["no-renders"]
    assert codes(of(CAMERA, depth=depth), renders=renders, revision="s") == ["another-revision"]
    labels = numpy.ones((20, 40), int)
    assert codes(of(CAMERA, labels=labels, classes={"road": 1}), renders=renders) == ["no-pass"]


def test_an_edge_in_a_picture_is_so_many_pixels_off(town):
    seen = Observations(town)
    line = evaluate.project_line(CAMERA, town.lane_boundaries(LANE)[1])
    seen.marking(CAMERA, numpy.array(line) + [3.0, 0.0], LANE, "right")
    found = against(town, seen)
    assert 0.5 < found.value("marking_alignment", element=LANE) <= 3.0
    assert found.value("marking_alignment", camera="front") == found.value("marking_alignment")


def test_two_colours_differ_by_how_they_look():
    white, black = numpy.ones((1, 1, 3)), numpy.zeros((1, 1, 3))
    assert evaluate.color_difference(white, black)[0, 0] == pytest.approx(100.0, abs=0.01)
    red = numpy.array([[[1.0, 0.0, 0.0]]])
    # Lab of sRGB's red is 53.24, 80.09, 67.20.
    assert evaluate.color_difference(red, black)[0, 0] == pytest.approx(117.34, abs=0.05)


def test_a_session_s_renders_are_held_against_what_the_same_camera_took(tmp_path):
    """With Blender: what it renders of one map, as photographs of another."""
    pytest.importorskip("bpy")
    pytest.importorskip("PIL")
    camera = Camera("front", 96, 64, 60, pose=Transform.looking_at((20, -1.7, 7), (32, -1.7, 5)))
    kinds = ("rgb", "depth", "semantic", "instance", "element")

    def project(name, width):
        m = roadgen.Map(name="t")
        lanes = [roadgen.Lane(width, "forward"), roadgen.Lane(3.5, "backward")]
        m.add_road(start=(0, 0, 5), end=(100, 0, 5), lanes=lanes, name="main")
        made = Project(tmp_path / name, SceneManager(m))
        made.set_camera(camera)
        return made, made.open_blender_session()

    truth, session = project("truth", 3.9)
    photo = session.render(passes=kinds)
    at = lambda kind: "%s/front_%s" % (photo["directory"], kind)  # noqa: E731
    seen = Observations(truth.map)
    seen.image(
        camera,
        at("rgb.png"),
        labels=at("semantic.png"),
        classes=photo["classes"],
        depth=at("depth.npy"),
        instances=at("element.npy"),
        names={1 + photo["elements"].index(LANE): LANE},
        source="cam",
    )
    session.close()
    same = truth.evaluate(observations=seen, renders=photo)
    assert same.value("semantic_iou") == same.value("instance_iou") == 1.0
    assert same.value("depth") == 0.0 and same.value("color_difference") == 0.0
    assert same.value("psnr") == 100.0 and same.value("ssim") == pytest.approx(1.0)

    map_, session = project("map", 3.5)
    first = map_.evaluate(observations=seen, renders=session.render(passes=kinds))
    map_.commit("as drawn")
    assert first.value("instance_iou", element=LANE) < 0.95
    map_.map.update_lane(LANE, width=3.9)
    session.apply(map_.update())
    then = map_.evaluate(observations=seen, renders=session.render(passes=kinds))
    session.close()
    assert not {"another-revision", "no-pass"} & {held["code"] for held in then["warnings"]}
    assert then.is_improved(metrics=["instance_iou", "semantic_iou", "color_difference"])
    assert then.value("instance_iou", element=LANE) > 0.99


# Better or worse


def test_better_is_something_better_and_nothing_worse(tmp_path):
    project = Project(tmp_path / "p", SceneManager(build(tmp_path / "p"), tile_size=40.0))
    seen = Observations(project.map)
    seen.cloud(grid(5.3))
    seen.elevation(grid(5.3, spacing=5.0))
    with pytest.raises(ValueError, match="nothing to compare"):
        project.evaluate(observations=seen).is_improved()
    baseline = project.checkpoint()
    with project.transaction():
        project.map.update_road("road/main", elevation=[(0, 5.2), (100, 5.2)])
    better = project.evaluate(observations=seen)
    assert better.is_improved()
    assert better.compare(better.baseline)["elevation"]["verdict"] == "better"
    # What another process evaluated is worked out again.
    project._evaluated.clear()
    better = project.evaluate(observations=seen)
    assert better.is_improved() and better.baseline["revision"] != better["revision"]
    project.restore(baseline)
    with project.transaction():
        project.map.update_road("road/main", elevation=[(0, 4.0), (100, 4.0)])
    worse = project.evaluate("worse", observations=seen, notes="too low")
    assert not worse.is_improved()
    assert not worse.is_improved(better)
    written = json.loads((tmp_path / "p" / "evaluation" / "worse.json").read_text())
    assert written["format"] == "roadgen-evaluation" and written["notes"] == "too low"
    assert written["findings"] == worse["findings"]


def test_a_map_is_no_better_for_not_having_what_was_seen(town):
    box = Model("box")
    box.box((-0.5, -0.5, 0), (0.5, 0.5, 2), box.material("Paint", "#808080"))
    attach(town, "box", box, position=(50, -8, 5))
    seen = Observations(town)
    seen.object((53, -8, 5), element="asset/box")
    seen.elevation(grid(5.01, spacing=5.0))
    before = against(town, seen)
    town.remove_asset("asset/box")
    after = against(town, seen)
    compared = after.compare(before)
    assert compared["object_position"]["verdict"] == "gone"
    assert compared["unmatched_observations"]["verdict"] == "worse"
    assert not after.is_improved(before)


# The HD maps


def test_what_stands_along_the_road_is_where_every_format_has_it(town):
    found = evaluate.hd_map(town)
    assert found["ok"], found["problems"]
    objects = found["objects"]
    assert objects["kinds"] == {
        "stop_line": 1, "traffic_sign": 1, "traffic_light": 1, "crosswalk": 1,
    }  # fmt: skip
    assert objects["not_drawn"] == []
    assert objects["lanelet2"]["max"] < 1e-3 and objects["opendrive"]["max"] < 1e-3
    assert found["centrelines"]["width"]["max"] < 1e-3


def test_a_bank_is_drawn_as_the_map_has_it(tmp_path):
    town = build(tmp_path, bank=[(0, 0.05), (100, 0.05)])
    assert evaluate.hd_map(town)["surface"]["bank"]["max"] < 0.2


def test_the_road_s_own_cloud_has_nothing_beside_it(town, tmp_path):
    box = Model("box")
    box.box((-0.5, -0.5, 0), (0.5, 0.5, 2), box.material("Paint", "#808080"))
    attach(town, "box", box, position=(50, -30, 5))
    sizes = {}
    for scope in ("road", "scene"):
        sizes[scope] = town.export_pointcloud_map(str(tmp_path / scope), scope=scope)["points"]
    assert 0 < sizes["road"] < sizes["scene"]
    with pytest.raises(ValueError, match="scope"):
        town.export_pointcloud_map(str(tmp_path / "x"), scope="all")
