"""The scene as something kept: what an edit makes different, and what it does not."""

import json

import pytest

import roadgen
from roadgen.blender import bev_camera
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.scene import OPERATIONS, DependencyGraph, SceneManager, ScenePatch, SceneState

SIGN = "object/trafficsign/main_0/end/stop"


def lanes():
    return [
        roadgen.Lane(3.5, "forward", left_marking="broken"),
        roadgen.Lane(2.0, "forward", type_="sidewalk", height=(0.15, 0.15)),
        roadgen.Lane(3.5, "backward"),
    ]


def box(size=1.0, color="#808080"):
    model = Model("box")
    model.box((-size, -size, 0), (size, size, size), model.material("Paint", color))
    return model


@pytest.fixture
def town(tmp_path):
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    main = m.add_road(start=(0, 0, 1), end=(200, 0, 1), lanes=lanes(), name="main")
    m.add_road(start=(0, 300, 1), end=(200, 300, 1), lanes=lanes(), name="far")
    m.add_traffic_sign(main.lane(0), "stop")
    m.generate_land(relief=0.0)
    m.fix_ground()
    attach(m, "a", box(), position=(49, 20, 1.5), semantic_class="building")
    attach(
        m,
        "b",
        box(),
        position=(120, 20, 1.5),
        semantic_class="building",
        attachment=roadgen.Attachment("foundation"),
    )
    return m


@pytest.fixture
def manager(town):
    manager = SceneManager(town, tile_size=50.0)
    manager.update()
    return manager


def operations(patch):
    return [(held["op"], held["id"]) for held in patch.operations]


def test_the_first_patch_makes_everything_and_the_second_nothing(town):
    manager = SceneManager(town)
    patch = manager.update()
    assert patch.before is None
    assert set(patch.counts()) == {"CREATE_OBJECT", "UPDATE_ENVIRONMENT"}
    assert set(patch.ids("CREATE_OBJECT")) == set(manager.state.objects)
    again = manager.update()
    assert not again and again.before == again.after == patch.after


def test_two_managers_of_one_map_have_one_revision(town, manager):
    other = SceneManager(town, tile_size=50.0)
    assert other.update().after == manager.state.revision


def test_a_moved_asset_is_moved_and_nothing_else(town, manager):
    town.update_asset("a", position=(52, 20, 1.5))
    assert operations(manager.update()) == [
        ("UPDATE_TRANSFORM", "asset/a"),
        ("UPDATE_SEMANTICS", "asset/a"),  # over the edge of a tile
    ]


def test_a_joined_asset_takes_its_join_along(town, manager):
    town.update_asset("b", position=(121, 20, 1.5))
    assert operations(manager.update()) == [
        ("UPDATE_TRANSFORM", "asset/b"),
        ("UPDATE_MESH", "join/asset/b"),
    ]
    town.remove_asset("b")
    gone = manager.update()
    # And the ground is whole again.
    assert set(gone.ids("DELETE_OBJECT")) == {"asset/b", "join/asset/b"}
    assert set(gone.counts()) <= {"DELETE_OBJECT", "UPDATE_MESH"}


def test_a_swapped_model_is_one_replacement(town, manager):
    attach(town, "a", box(1.5), position=(49, 20, 1.5), semantic_class="building")
    assert operations(manager.update()) == [("REPLACE_ASSET", "asset/a")]


def test_an_asset_for_an_element_takes_its_place(town, manager):
    before = {n for n, e in manager.state.objects.items() if SIGN in e["elements"]}
    attach(town, "stop", box(), elements=[SIGN])
    patch = manager.update()
    assert set(patch.ids("DELETE_OBJECT")) == before
    assert patch.ids("CREATE_OBJECT") == ["asset/stop"]


def test_a_changed_road_is_changed_where_it_is(town, manager):
    held = dict(manager.state.objects)
    town.update_lane("lane/main/0", width=[(0, 3.5), (100, 4.5), (200, 3.5)])
    patch = manager.update()
    assert patch.ids("UPDATE_MESH")
    for name in patch.ids():
        assert manager.state.objects[name]["tile"][1] in (-2, -1, 0, 1), name
    untouched = set(held) - set(patch.ids())
    assert len(untouched) > len(patch)
    assert all(manager.state.objects[name] == held[name] for name in untouched)


def test_a_change_that_draws_nothing_is_no_patch(town, manager):
    town.update_road("road/main", speed_limit_kph=30)
    assert not manager.update()


def test_the_sky_is_not_the_map_s(manager):
    from roadgen.environment import Environment

    manager.environment = Environment.preset("night")
    assert operations(manager.update()) == [("UPDATE_ENVIRONMENT", "environment")]


def test_evidence_is_said_of_the_thing_it_is_of(town, manager):
    town.set_evidence("asset/a", "observed", confidence=0.9)
    assert operations(manager.update()) == [("UPDATE_SEMANTICS", "asset/a")]
    assert manager.state.objects["asset/a"]["evidence"]["kind"] == "observed"


def picture(path, value=0):
    path.write_bytes(b"not a picture %d" % value)
    return path


def test_a_look_changes_what_is_worn_and_no_mesh(manager, tmp_path):
    manager.set_look("road", image=picture(tmp_path / "dirt.png"))
    patch = manager.update()
    assert set(patch.counts()) == {"UPDATE_TEXTURE"}
    assert {manager.state.objects[n]["class"] for n in patch.ids()} == {"road"}
    # The same picture's other contents are the material's to change, once.
    picture(tmp_path / "dirt.png", 1)
    assert [held["on"] for held in manager.update().operations] == ["material"]
    manager.set_look("road", image=tmp_path / "dirt.png", roughness=0.2)
    assert set(manager.update().counts()) == {"UPDATE_MATERIAL"}
    manager.set_look("road")
    assert manager.update() and not manager.looks


def test_a_look_can_be_one_element_s_or_an_asset_s(manager):
    manager.set_look("lane/main/1", color=(1, 0, 0))
    patch = manager.update()
    for name in patch.ids():
        assert "lane/main/1" in manager.state.objects[name]["own"]
    manager.set_look("asset/a", color=(0, 1, 0))
    assert operations(manager.update()) == [("UPDATE_TEXTURE", "asset/a")]
    with pytest.raises(ValueError):
        manager.set_look("tarmac", color=(1, 0, 0))
    with pytest.raises(FileNotFoundError):
        manager.set_look("road", image="nowhere.png")


def test_an_overlay_is_on_what_is_under_it(manager, tmp_path):
    manager.set_overlay("crack", picture(tmp_path / "crack.png"), (75, -2.5), (4, 2))
    patch = manager.update()
    assert set(patch.counts()) == {"UPDATE_TEXTURE"}
    entries = [manager.state.objects[name] for name in patch.ids()]
    assert {tuple(entry["tile"]) for entry in entries} == {(1, -1)}
    assert "building" not in {entry["class"] for entry in entries}
    # Moved a little, it is on the same meshes: only where it is on them changes.
    manager.set_overlay("crack", tmp_path / "crack.png", (76, -2.5), (4, 2))
    assert {held["on"] for held in manager.update().operations} == {"material"}
    # On the bridge and not under it.
    manager.set_overlay("crack", tmp_path / "crack.png", (76, -2, 30.0), (4, 2))
    manager.update()
    assert not any(look["overlays"] for look in manager.state.materials.values())
    manager.remove_overlay("crack")
    assert not manager.update()


def test_a_region_is_all_that_is_loaded(town):
    manager = SceneManager(town, tile_size=50.0, region=(0, -10, 40, 10))
    manager.update()
    few = set(manager.state.objects)
    assert few and "asset/a" not in few
    manager.region = (0, -10, 60, 30)
    patch = manager.update()
    assert set(patch.counts()) == {"CREATE_OBJECT"} and "asset/a" in patch.ids()


def test_tiles_have_every_triangle_once(town):
    whole = town.meshes(assets=True)
    parts = town.meshes(assets=True, tile_size=50.0)
    assert sum(m.triangle_count for m in whole) == sum(m.triangle_count for m in parts)
    area = lambda meshes: sum(m.triangle_count for m in meshes)  # noqa: E731
    for kind in {m.semantic_class for m in whole}:
        of = lambda ms: [m for m in ms if m.semantic_class == kind]  # noqa: E731, B023
        assert area(of(whole)) == area(of(parts))
    names = [m.id for m in parts]
    assert len(set(names)) == len(names)


def test_a_state_written_is_the_state_read(town, manager, tmp_path):
    numpy = pytest.importorskip("numpy")
    folder = tmp_path / "scene"
    first = manager.state.write(folder)
    assert first == len({e["mesh"] for e in manager.state.objects.values()} - {None})
    read = SceneState.read(folder)
    assert read.revision == manager.state.revision
    name = next(iter(manager.state.objects))
    for key, value in manager.state.arrays(name).items():
        numpy.testing.assert_array_equal(read.arrays(name)[key], value)
    # The next is written over it, and only what is new of it.
    town.update_asset("b", position=(125, 20, 1.5))
    manager.update()
    assert manager.state.write(folder) == 1
    assert len(list((folder / "cache" / "meshes").iterdir())) == first
    patch = ScenePatch.between(read, SceneState.read(folder))
    assert "join/asset/b" in patch.ids()
    json.dumps(patch.to_dict())
    assert set(patch.counts()) <= set(OPERATIONS)


def test_settings_are_all_there_is_to_a_manager(town, manager, tmp_path):
    manager.set_look("road", color=(0.1, 0.1, 0.1))
    manager.set_overlay("o", picture(tmp_path / "o.png"), (10, 0), (2, 2))
    manager.update()
    settings = json.loads(json.dumps(manager.settings()))
    assert SceneManager.from_settings(town, settings).update().after == manager.state.revision


def test_what_depends_on_what(manager, tmp_path):
    manager.set_overlay("o", picture(tmp_path / "o.png"), (10, -2), (2, 2))
    manager.update()
    graph = manager.dependencies()
    assert isinstance(graph, DependencyGraph)
    assert "asset/b" in graph.made_from("join/asset/b")
    after = graph.dependents("lane/main/0")
    assert "join/asset/b" in after  # by way of the land it stands on
    assert "asset/a" not in after
    assert not any(name.startswith("road/lane/far") for name in after)
    drawn = graph.dependents("image:%s" % (tmp_path / "o.png"))
    assert any(name.startswith("road/") for name in drawn)


def test_only_the_cameras_that_could_see_it(town, manager):
    look = lambda name, eye, at: Camera(  # noqa: E731
        name, 640, 480, 500, pose=Transform.looking_at(eye, at)
    )
    cameras = [
        look("at", (30, 0, 3), (50, 20, 2)),
        look("away", (30, 0, 3), (0, -20, 2)),
        look("beyond", (200, 300, 3), (100, 300, 2)),
    ]
    before = manager.state
    town.update_asset("a", position=(51, 20, 1.5))
    patch = manager.update()
    over = [bev_camera("over", (51, 20, 0), (4, 4)), bev_camera("beside", (80, 20, 0), (4, 4))]
    for seen in (
        manager.affected_cameras(patch, cameras + over),
        manager.affected_cameras(patch, cameras + over, before),
    ):
        assert seen == [cameras[0], over[0]]
    # Without what was there before, any of them may have seen it.
    patch.was = None
    assert manager.affected_cameras(patch, cameras) == cameras
    assert manager.affected_cameras(manager.update(), cameras, before) == []


def test_another_picture_of_the_sky_is_another_sky(manager, tmp_path):
    from roadgen.environment import Environment

    manager.update()
    for name in "ab":
        (tmp_path / (name + ".hdr")).write_bytes(name.encode())
    a, b = (
        manager.state.with_environment(Environment(skybox=str(tmp_path / (name + ".hdr"))))
        for name in "ab"
    )
    assert a.revision != b.revision
    assert ScenePatch.between(a, b).counts() == {"UPDATE_ENVIRONMENT": 1}
