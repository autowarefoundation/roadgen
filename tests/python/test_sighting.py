"""What was found in pictures, put on the map, and what another drive says of an edit by it."""

import math
import pathlib
import runpy
import sys

import numpy
import pytest

import roadgen
from roadgen import evaluate
from roadgen.evaluate import Surface
from roadgen.frames import Camera, Transform
from roadgen.mending import improve
from roadgen.observations import Observations
from roadgen.project import Project
from roadgen.scene import SceneManager
from roadgen.sighting import lights, on_the_road

FRONT = Camera("front", 1920, 1280, 1400.0)
MOUNT = Transform.looking_at((1.0, 0.0, 1.8), (11.0, 0.0, 2.1))
EXAMPLE = pathlib.Path(__file__).parents[2] / "examples" / "rosbag_loop.py"


def pictures(places, xs=range(0, 50, 2), y=0.0, wide=1.2, high=0.4, noise=1.0):
    """Boxes round things from each place of a drive to the east, and what each is of."""
    random, out, of = numpy.random.default_rng(3), [], []
    poses = [(0.1 * number, Transform((float(x), y, 0.0))) for number, x in enumerate(xs)]
    for camera in FRONT.along(poses, mount=MOUNT):
        for number, place in enumerate(places):
            u, v, depth = camera.project(place)
            across, down = (size * camera.fx / depth / 2.0 for size in (wide, high))
            box = numpy.array([u - across, v - down, u + across, v + down])
            out.append((camera, tuple(box + random.normal(0.0, noise, 4)), 0.9))
            of.append(number)
    return out, numpy.array(of)


def test_a_light_is_where_the_ways_to_it_meet():
    places = [(60.0, -3.0, 5.5), (60.0, 3.5, 5.5), (62.5, -3.0, 5.6)]
    boxes, of = pictures(places)
    found = lights(boxes)
    assert len(found) == 3
    for light in found:
        [which] = {int(of[index]) for index in light["boxes"]}
        assert math.dist(light["position"], places[which]) < 0.3
        assert light["error"] < 0.5
        assert light["size"] == pytest.approx((1.2, 0.4), rel=0.15)


def test_what_is_seen_from_too_few_places_or_only_from_afar_is_not_said_to_be_anywhere():
    assert lights([]) == []
    assert lights(pictures([(60.0, -3.0, 5.5)], xs=(0, 2))[0]) == []
    assert lights(pictures([(75.0, 0.3, 2.3)], xs=(0, 1, 2, 3))[0]) == []


def street():
    m = roadgen.Map(name="street")
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    # Uphill, so that the road is not at the height it has under the vehicle.
    m.add_road(start=(0.0, 0.0, 0.0), end=(100.0, 0.0, 4.0), lanes=lanes, name="up")
    return m


def test_a_place_in_a_picture_is_on_the_road_the_way_it_is_seen():
    surface = Surface(street().meshes(classes=("road",)))
    rise = lambda x, y: (x, y, 0.04 * x)  # noqa: E731
    [camera] = FRONT.along([(0.0, Transform(rise(20.0, -1.75)))], mount=MOUNT)
    # The last is beside the road, where there is none to be on.
    line = [rise(35.0, -0.2), rise(35.0, -4.2)]
    far = [rise(75.0, 0.0), rise(75.0, -3.5)]
    seen = [(camera, [camera.project(at)[:2] for at in line]) for line in (line, far)]
    on, off = on_the_road(surface, seen)
    assert numpy.abs(on - line).max() < 0.05
    assert off is None
    # The sky is on no road.
    assert on_the_road(surface, [(camera, [(900.0, 0.0)])]) == [None]
    assert on_the_road(surface, []) == []


def crossing(m, x):
    return m.add_crosswalk_seen("x", *([(x + a, y, 0.0) for y in (3.0, -3.0)] for a in (0, 3)))


def test_the_opendrive_has_a_crossing_that_reaches_past_the_end_of_its_road():
    m = roadgen.Map(name="end")
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    m.add_road(start=(0.0, 0.0, 0.0), end=(50.0, 0.0, 0.0), lanes=lanes, name="a")
    crossing(m, 48.0)
    assert evaluate.hd_map(m)["problems"] == []


def test_the_opendrive_has_a_light_where_it_is_and_not_at_its_stop_line():
    m = roadgen.Map(name="near")
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    lane = m.add_road(start=(0.0, 0.0, 0.0), end=(50.0, 0.0, 0.0), lanes=lanes, name="a").lane(0)
    line = m.add_stop_line(lane, setback=8.0)
    # By the road, so that its own station can be told, and two on one controller.
    ends = lambda x: ((x, -4.4, 5.0), (x, -5.6, 5.0))  # noqa: E731
    held = [m.add_traffic_light_seen(str(x), *ends(x), 0.4, [lane]) for x in (45.0, 49.0)]
    m.set_traffic_lights(lane, held, stop_line=line)
    assert evaluate.hd_map(m)["problems"] == []


def project(folder):
    m = street()
    m.asset_root = str(folder)
    held = Project(str(folder), SceneManager(m, tile_size=50.0))
    held.commit("as it was")
    return held


def line_seen(m, x):
    seen = Observations(m)
    for number in range(30):
        seen.pose(0.25 * number, Transform((10.0 + 2.0 * number, -1.75, 0.0)))
        if 5.0 < x - 10.0 - 2.0 * number < 20.0:
            ends = [(x, y, 0.04 * x) for y in (0.0, -3.5)]
            seen.stop_line(ends, time=0.25 * number, source="camera")
    return seen


def test_an_edit_is_kept_if_another_drive_bears_it_out_and_taken_back_if_not(tmp_path):
    held = project(tmp_path)
    lines = lambda: [it for it in held.map.objects() if it["kind"] == "stop_line"]  # noqa: E731
    here, there = line_seen(held.map, 60.0), line_seen(held.map, 45.0)
    with pytest.raises(ValueError, match="not those"):
        improve(held, here, here)
    [step] = improve(held, here, there)
    assert not step["kept"] and "no nearer" in step["why"] and lines() == []
    [step] = improve(held, here, Observations(held.map))
    assert not step["kept"] and "saw none" in step["why"] and lines() == []
    [step] = improve(held, here, line_seen(held.map, 60.1))
    assert step["kept"] and step["why"] is None and step["worse"] == {}
    assert step["before"] == pytest.approx(5.0) and step["after"] < 0.2
    assert len(lines()) == 1
    [step] = improve(held, here, line_seen(held.map, 60.1))
    assert not step["kept"] and "nothing to do" in step["why"] and len(lines()) == 1
    assert len(Project.open(str(tmp_path)).map.objects()) == 1


def test_the_whole_way_from_rosbags(tmp_path, monkeypatch, capsys):
    pytest.importorskip("rosbags")
    monkeypatch.setattr(sys, "argv", [str(EXAMPLE), str(tmp_path)])
    runpy.run_path(str(EXAMPLE), run_name="__main__")
    said = capsys.readouterr().out
    assert said.count("  kept  ") >= 3 and "taken back" not in said
    for what in ("traffic_light  2 of 2", "stop_line      4 of 4", "crosswalk      2 of 2"):
        assert what in said


def test_the_boxes_of_a_whole_picture_as_autoware_has_them_are_read(tmp_path):
    pytest.importorskip("rosbags")
    example = runpy.run_path(str(EXAMPLE))
    made = {"x_msgs/msg/Seen": "x_msgs/Of[] feature_objects\n", "x_msgs/msg/Of": ""}
    made["x_msgs/msg/Of"] = "x_msgs/Object object\nx_msgs/Feature feature\n"
    made["x_msgs/msg/Object"] = "float32 existence_probability\n"
    made["x_msgs/msg/Feature"] = "sensor_msgs/RegionOfInterest roi\n"
    for name, text in made.items():
        path = tmp_path / (name + ".msg")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    store = example["messages_in"](tmp_path)
    new = lambda name, **values: store.types[name](**values)  # noqa: E731
    size = [(100, 50, 20, 10), (0, 0, 0, 0)]
    regions = [
        new(
            "sensor_msgs/msg/RegionOfInterest",
            **dict(zip(("x_offset", "y_offset", "width", "height"), it)),
            do_rectify=False,
        )
        for it in size
    ]
    objects = [
        new(
            "x_msgs/msg/Of",
            object=new("x_msgs/msg/Object", existence_probability=0.75),
            feature=new("x_msgs/msg/Feature", roi=roi),
        )
        for roi in regions
    ]
    data = store.serialize_cdr(new("x_msgs/msg/Seen", feature_objects=objects), "x_msgs/msg/Seen")
    message = store.deserialize_cdr(data, "x_msgs/msg/Seen")
    assert list(example["boxes_of"](message)) == [((100, 50, 119.0, 59.0), 0.75)]
