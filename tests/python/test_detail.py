"""What of a large scene is loaded, and at which level."""

import math
import os

import pytest

import roadgen
from roadgen.blender import bev_camera
from roadgen.detail import KEPT, Detail, SpatialIndex
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model
from roadgen.project import Project
from roadgen.scene import SceneManager

# A camera's axes, looking east from a car: x right, y down, z ahead.
EAST = (0.5, -0.5, 0.5, -0.5)


def camera(x=0.0, y=0.0, focal=1000.0, name="front"):
    pose = Transform((x, y, 1.5), EAST)
    return Camera(name, 1000, 600, focal, focal, 499.5, 299.5, pose)


def ball(rings=48, radius=2.0):
    """A ball of `rings` by twice that many squares, on the ground."""
    model = Model("ball")
    paint = model.material("Paint", "#a04020")

    def at(i, j):
        up, round_ = math.pi * i / rings, math.pi * j / rings
        level = radius * math.sin(up)
        return (
            level * math.cos(round_),
            level * math.sin(round_),
            radius - radius * math.cos(up),
        )

    points = [at(i, j) for i in range(rings + 1) for j in range(2 * rings)]
    faces = []
    for i in range(rings):
        for j in range(2 * rings):
            a, b = i * 2 * rings + j, i * 2 * rings + (j + 1) % (2 * rings)
            c, d = b + 2 * rings, a + 2 * rings
            if i > 0:
                faces.append((a, b, c))
            if i < rings - 1:
                faces.append((a, c, d))
    model.add(points, faces, paint)
    return model


@pytest.fixture
def town(tmp_path):
    """A road of a kilometre, with a sign at its end and a ball every hundred metres."""
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward", left_marking="broken")]
    road = m.add_road(start=(0, 0, 0), end=(1000, 0, 0), lanes=lanes, name="main")
    m.add_traffic_sign(road.lane(0), "stop")
    ball().save(tmp_path / "ball.glb")
    for number in range(10):
        m.add_asset("ball%d" % number, "ball.glb", position=(number * 100.0 + 20.0, 20.0, 0.0))
    return m


def manager(town, tmp_path, **detail):
    held = SceneManager(town, tile_size=100.0, cache=tmp_path / "cache")
    held.detail = Detail(**detail)
    return held


def levels(state):
    return {
        name: entry.get("level", "original")
        for name, entry in state.objects.items()
        if name.startswith("asset/")
    }


def test_what_is_far_is_plainer_and_what_matters_is_not(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera()])
    state = held.look()
    assert set(state.objects) == set(held.whole().objects)
    seen = levels(state)
    assert [seen["asset/ball%d" % n] for n in range(10)] == [
        *["original"],
        *["middle"] * 1,
        *["low"] * 4,
        *["proxy"] * 4,
    ]
    for name, entry in state.objects.items():
        if entry["class"] in KEPT:
            assert entry is held.whole().objects[name]
    report = held.levels.report
    assert report["levels"]["proxy"] >= 4 and not report["over"]
    whole = sum(roadgen._roadgen._model_cost(str(tmp_path / "ball.glb"))[1] for _ in range(10))
    assert report["triangles"] < whole / 3


def test_a_longer_lens_sees_as_much_from_farther(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera(focal=4000.0)])
    seen = levels(held.look())
    assert [n for n in range(10) if seen["asset/ball%d" % n] == "original"] == [0, 1, 2]


def test_tiles_come_and_go_with_the_camera(town, tmp_path):
    held = manager(town, tmp_path, reach=250.0, around=60.0)
    held.update(cameras=[camera(x=100.0)])
    near = {name for name in levels(held.state)}
    assert "asset/ball2" in near and "asset/ball6" not in near
    # What a vehicle drives by is there as far as it is seen, and not behind.
    signs = [n for n, e in held.state.objects.items() if e["class"] == "traffic_sign"]
    assert signs
    patch = held.update(cameras=[camera(x=700.0)])
    assert patch.counts()["DELETE_OBJECT"] and patch.counts()["CREATE_OBJECT"]
    assert "asset/ball8" in held.state.objects and "asset/ball2" not in held.state.objects
    assert not any(
        e["class"] in KEPT and e["bounds"][1][0] < 500.0 for e in held.state.objects.values()
    )
    # And back, to the very scene it was.
    before = patch.before
    assert held.update(cameras=[camera(x=100.0)]).after == before


def test_the_same_twice_is_no_patch(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera()], reach=300.0, texture_size=64)
    held.update()
    assert not held.update()
    fresh = manager(town, tmp_path / "other", cameras=[camera()], reach=300.0, texture_size=64)
    assert fresh.look().revision == held.state.revision


def test_everything_is_at_one_level_if_told(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera()], level="original")
    assert held.look().revision == held.whole().revision
    held.detail = Detail(level="low")
    assert set(levels(held.look()).values()) == {"low"}


def test_what_there_is_room_for(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera()], distances=(1e6, 1e6, 1e6))
    held.look()
    whole = held.levels.report["triangles"]
    held.detail = held.detail.replace(triangles=whole - 12_000)
    seen = levels(held.look())
    assert held.levels.report["triangles"] <= whole - 12_000
    assert seen["asset/ball0"] == "original" and seen["asset/ball9"] == "middle"
    # Too little for what is always there, and it says so.
    held.detail = held.detail.replace(triangles=10)
    state = held.look()
    assert held.levels.report["over"] and levels(state) == {}
    assert {e["class"] for e in state.objects.values()} >= {"road", "road_marking", "traffic_sign"}
    held.detail = Detail(cameras=[camera()], memory=1)
    held.look()
    assert held.levels.report["over"]


def test_somebody_elses_levels_are_used(town, tmp_path):
    box = Model("box")
    box.box((-2, -2, 0), (2, 2, 4), box.material("Paint", "#a04020"))
    box.save(tmp_path / "box.glb")
    levels_ = {"middle": "box.glb", "low": "box.glb"}
    town.add_asset("mine", "ball.glb", position=(150.0, 30.0, 0.0), levels=levels_)
    assert town.asset("mine")["levels"] == levels_
    held = manager(town, tmp_path, cameras=[camera()])
    asset = held.look().objects["asset/mine"]
    assert asset["level"] == "middle"
    assert asset["asset"]["file"] == str(tmp_path / "box.glb")
    # Another file for a level that is drawn is another asset to draw.
    held.update()
    ball(rings=6).save(tmp_path / "plain.glb")
    town.update_asset("mine", levels={"middle": "plain.glb"})
    patch = held.update()
    assert set(patch.ids()) == {"asset/mine"} and "REPLACE_ASSET" in patch.counts()
    ball(rings=5).save(tmp_path / "plain.glb")
    os.utime(tmp_path / "plain.glb", ns=(1, 1))
    assert held.update().counts()["REPLACE_ASSET"] == 1
    town.update_asset("mine", levels=levels_)
    town.export_proto(str(tmp_path / "town.pb"))
    assert roadgen.read_proto(str(tmp_path / "town.pb")).asset("mine")["levels"] == levels_
    with pytest.raises(ValueError, match="a level is"):
        town.update_asset("mine", levels={"tiny": "box.glb"})
    # A project has them too, and its own scene is the whole one.
    project = Project(tmp_path / "place", held)
    project.save()
    again = Project.open(tmp_path / "place")
    kept = again.map.asset("mine")["levels"]
    assert os.path.exists(again.path(kept["low"]))
    assert again.manager.detail == held.detail
    assert again.manager.whole().revision == held.whole().revision


def test_a_made_level_looks_like_the_model(town, tmp_path):
    model = tmp_path / "ball.glb"
    counts, bounds = [], []
    for data in roadgen._roadgen._model_levels(str(model)).values():
        (tmp_path / "level.glb").write_bytes(data)
        town.add_asset("made", "level.glb", position=(0, 50, 0))
        held = town.asset_model("made")
        counts.append(held["triangles"])
        bounds.append(held["bounds"])
        assert held["materials"] == town.asset_model("ball0")["materials"]
    whole = town.asset_model("ball0")
    assert whole["triangles"] > counts[0] > counts[1] > counts[2] >= 12
    for low, high in bounds[:2]:
        for axis in range(3):
            assert low[axis] == pytest.approx(whole["bounds"][0][axis], abs=0.1)
            assert high[axis] == pytest.approx(whole["bounds"][1][axis], abs=0.1)


def test_what_is_made_does_not_fill_the_disk(town, tmp_path):
    held = manager(town, tmp_path, cameras=[camera()], cache=0)
    held.look()
    folder = tmp_path / "cache" / "levels"
    made = set(os.listdir(folder))
    assert made  # what is in use stays
    ball(rings=40).save(tmp_path / "ball.glb")
    for number in range(10):
        town.update_asset("ball%d" % number, file="ball.glb")
    held.look()
    assert made.isdisjoint(os.listdir(folder))


def test_things_are_found_by_where_they_are(town, tmp_path):
    objects = manager(town, tmp_path).whole().objects
    index = SpatialIndex(objects)
    slow = {n for n, e in objects.items() if e["bounds"][0][0] <= 330 and e["bounds"][1][0] >= 310}
    assert set(index.within((310, -1e6, 330, 1e6))) == slow
    near = index.near((320.0, 20.0, 0.0), 5.0)
    assert "asset/ball3" in near and "asset/ball4" not in near


def test_a_view_from_above_sees_what_its_pixels_do(town, tmp_path):
    wide = bev_camera("wide", (500, 0, 0), (1000, 200), 1.0)
    close = bev_camera("close", (500, 0, 0), (1000, 200), 0.02)
    held = manager(town, tmp_path, cameras=[wide], reach=10.0)
    assert set(levels(held.look()).values()) == {"proxy"}
    held.detail = held.detail.replace(cameras=[close])
    assert set(levels(held.look()).values()) == {"original"}


def test_a_detail_says_what_is_wrong_with_it():
    for wrong in (
        {"distances": (1, 2)},
        {"distances": (3, 2, 1)},
        {"level": "hidden"},
        {"keep": ["rood"]},
    ):
        with pytest.raises(ValueError):
            Detail(**wrong)
    detail = Detail(cameras=[camera()], reach=5.0)
    assert Detail.from_dict(detail.to_dict()) == detail
