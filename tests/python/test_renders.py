"""Pictures that are not made again: the ones a cache has, and the ones a change does not
reach.

What needs Blender is skipped without the `bpy` package."""

import os

import pytest

import roadgen
from roadgen.environment import Environment
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.renders import RenderCache
from roadgen.scene import SceneManager, reached

numpy = pytest.importorskip("numpy")

PASSES = ("rgb", "depth", "instance", "element", "semantic")


@pytest.fixture
def town(tmp_path):
    town = roadgen.Map(name="town")
    town.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    town.add_road(start=(0, 0, 0), end=(100, 0, 0), lanes=lanes, name="main")
    for name, x in (("near", 20), ("far", 80)):
        block = Model("block")
        block.box((-1, -1, 0), (1, 1, 3), block.material("Paint", "#a04020"))
        attach(town, name, block, position=(x, 8, 0), semantic_class="building")
    return town


def down(x, name="down"):
    return {
        "name": name,
        "width": 60,
        "height": 40,
        "metres_per_pixel": 0.5,
        "position": [x, 0.0, 50.0],
        "orientation": [0.0, 1.0, 0.0, 0.0],
        "near": 0.01,
        "far": 1000.0,
    }


def overcast(town, **settings):
    return SceneManager(town, environment=Environment.preset("overcast"), **settings)


def test_what_a_change_reaches_is_by_how_careful_one_is(town):
    held = overcast(town)
    held.update()
    town.update_asset("far", position=(80, 9, 0))
    patch = held.update()
    cameras = [down(20, "near"), down(50, "between"), down(80, "far")]
    names = lambda mode: [  # noqa: E731
        camera["name"] for camera in held.affected_cameras(patch, cameras, mode=mode)
    ]
    assert names("fast") == ["far"]
    assert names("conservative") == ["between", "far"]
    assert names("full") == ["near", "between", "far"]
    left, top, right, bottom = reached(patch, cameras[2])
    # The block and where it stood: 2 m by 3 m, in the middle and towards the top.
    assert 0 < left < 30 < right < 60 and 0 <= top < bottom < 20
    with pytest.raises(ValueError, match="mode"):
        held.affected_cameras(patch, cameras, mode="careless")
    # What stands beside the camera has no place in the picture that can be said.
    ahead = Camera("eye", 60, 40, 50, pose=Transform.looking_at((80, -20, 1), (80, 60, 1)))
    wide = Camera("wide", 60, 40, 5, pose=Transform.looking_at((80, 9, 1), (80, 60, 1)))
    assert reached(patch, ahead) != "everywhere" and reached(patch, wide) == "everywhere"


def test_what_mirrors_shows_what_is_elsewhere(town):
    held = overcast(town)
    held.set_look("road", roughness=0.05)
    held.update()
    town.update_asset("far", position=(80, 9, 0))
    patch = held.update()
    assert held.affected_cameras(patch, [down(20)]) == []
    assert held.affected_cameras(patch, [down(20)], mode="conservative") == [down(20)]


def test_a_kept_picture_has_the_numbers_of_whoever_takes_it(tmp_path):
    cache = RenderCache(tmp_path / "cache")
    path, out = str(tmp_path / "a.npy"), str(tmp_path / "b.npy")
    numpy.save(path, numpy.array([[0, 1], [2, 2]], "i4"))
    cache.put("key", "instance", path, "r", {1: "tree", 2: "house", 3: "wall"})
    assert cache.take("key", "instance", out, {"house": 7, "tree": 5}) == "r"
    assert numpy.load(out).tolist() == [[0, 5], [7, 7]]
    assert cache.take("key", "instance", out, {"house": 2, "tree": 1}) == "r"
    assert numpy.load(out).tolist() == [[0, 1], [2, 2]]
    # A house that is gone is no number of anything.
    assert cache.take("key", "instance", out, {"tree": 1}) is None
    assert cache.take("other", "instance", out, {"tree": 1}) is None


def test_a_cache_keeps_to_its_size(tmp_path):
    cache = RenderCache(tmp_path / "cache", size=3000)
    path = str(tmp_path / "a.npy")
    numpy.save(path, numpy.zeros(200, "f4"))
    for at, key in enumerate("abcd"):
        cache.put(key, "depth", path, "r", None)
        for end in (".npy", ".json"):
            os.utime(os.path.join(cache.folder, key + end), (at, at))
    cache.take("a", "depth", str(tmp_path / "b.npy"), None)
    cache.trim()
    assert [key for key in "abcd" if cache.has(key)] == ["a", "c", "d"]
    cache.clear()
    assert not cache.has("a")


def arrays(folder, done):
    from roadgen import blender

    out = {}
    for entry in done["renders"]:
        for kind, name in entry["files"].items():
            path = os.path.join(str(folder), name)
            if name.endswith(".npy"):
                out[entry["camera"]["name"], kind] = numpy.load(path)
            else:
                pixels = blender.Scene._pixels(BPY, path)
                out[entry["camera"]["name"], kind] = numpy.rint(pixels[..., :3] * 255)
    return out


class BPY:
    bpy = None


@pytest.fixture
def scene(town, tmp_path):
    BPY.bpy = pytest.importorskip("bpy")
    from roadgen import blender

    scene = blender.import_map(overcast(town), clear=True)
    scene.cache = RenderCache(tmp_path / "cache")
    return scene


def how(done):
    return {
        (e["camera"]["name"], k): m["how"] for e in done["renders"] for k, m in e["made"].items()
    }


def test_the_same_picture_is_made_once(scene, town, tmp_path):
    settings = {"passes": PASSES, "samples": 2}
    first = scene.render(tmp_path / "a", [down(20)], **settings)
    assert set(how(first).values()) == {"drawn"}
    again = scene.render(tmp_path / "b", [down(20, "other name")], **settings)
    assert set(how(again).values()) == {"cached"} and scene.cache.hits == 5
    old, new = arrays(tmp_path / "a", first), arrays(tmp_path / "b", again)
    for kind in PASSES:
        assert (old["down", kind] == new["other name", kind]).all(), kind

    def drawn(cameras=None, **change):
        done = scene.render(tmp_path / "c", cameras or [down(20)], **{**settings, **change})
        return set(how(done).values()) == {"drawn"}

    # Whatever a picture is of makes another of it.
    assert drawn([down(21)]) and drawn([{**down(20), "width": 50}])
    assert drawn(samples=3) and drawn(seed=1) and drawn(scale=0.5) and drawn(quality="final")
    assert drawn(region=(0, -50, 50, 50)) and drawn(denoise=True) and drawn(cache=False)
    # Another light is only another picture of it: what is there is as it was.
    scene.set_environment(fog_density=0.01)
    foggy = how(scene.render(tmp_path / "c", [down(20)], **settings))
    assert {kind for (_, kind), how_ in foggy.items() if how_ == "drawn"} == {"rgb"}
    scene.set_environment(fog_density=0.0)
    assert not drawn()
    town.update_asset("far", position=(80, 9, 0))
    scene.update()
    assert drawn()
    # Another pass of a view is only that pass.
    done = scene.render(tmp_path / "d", [down(20)], passes=("depth", "normal"), samples=2)
    assert how(done) == {("down", "depth"): "cached", ("down", "normal"): "drawn"}


def test_what_a_change_does_not_reach_is_kept(scene, town, tmp_path):
    cameras = [down(20, "near"), down(50, "between"), down(80, "far")]
    settings = {"passes": PASSES, "samples": 2}
    before = scene.render(tmp_path / "a", cameras, **settings)["revision"]
    town.update_asset("far", position=(80, 10, 0))
    # Another element is another place in the list of them.
    uri, lane = town.assets()[0]["uri"], town.lane_ids()[0]
    town.add_asset(
        "a", uri, position=(84, 8, 0), semantic_class="building", elements=[lane], mode="add"
    )
    after = scene.update().after
    quick = scene.render(tmp_path / "b", cameras, mode="fast", **settings)
    made = how(quick)
    assert {made[name, "rgb"] for name in ("near", "between")} == {"kept"}
    assert made["far", "rgb"] == made["far", "depth"] == "patched"
    assert quick["renders"][0]["made"]["rgb"]["revision"] == before
    careful = scene.render(tmp_path / "c", cameras, mode="conservative", **settings)
    assert how(careful)["near", "rgb"] == "kept" and how(careful)["between", "rgb"] == "drawn"
    assert careful["revision"] == after
    whole = scene.render(tmp_path / "d", cameras, cache=False, **settings)
    assert set(how(whole).values()) == {"drawn"}
    quick, careful = arrays(tmp_path / "b", quick), arrays(tmp_path / "c", careful)
    for key, array in arrays(tmp_path / "d", whole).items():
        # What a pixel is of is right in all of them. The light in one that was kept is
        # too, but for a pixel here and there that a ray came to from what was changed.
        if key[1] != "rgb":
            assert (quick[key] == array).all() and (careful[key] == array).all(), key
        else:
            assert abs(careful[key] - array).mean() < 0.1, key
    # A picture that was patched is nobody's: all of it is made when it is asked for.
    full = scene.render(tmp_path / "e", [cameras[2]], cache=RenderCache(tmp_path / "x"), **settings)
    assert set(how(full).values()) == {"drawn"}
    with pytest.raises(ValueError, match="no cache"):
        scene.render(tmp_path / "f", cameras, mode="fast", cache=False)


def test_what_is_not_of_the_map_is_not_kept(scene, tmp_path):
    bpy = BPY.bpy
    settings = {"passes": ("depth",)}
    scene.render(tmp_path / "a", [down(20)], **settings)
    mesh = bpy.data.meshes.new("mine")
    thing = bpy.data.objects.new("mine", mesh)
    bpy.context.scene.collection.objects.link(thing)
    done = scene.render(tmp_path / "b", [down(20)], **settings)
    assert set(how(done).values()) == {"drawn"}
    bpy.data.objects.remove(thing)
    done = scene.render(tmp_path / "c", [down(20)], **settings)
    assert set(how(done).values()) == {"cached"}


def test_a_worker_keeps_pictures_too(scene, town, tmp_path):
    from roadgen import blender

    settings = {"passes": ("depth", "instance"), "samples": 2}
    here = scene.render(tmp_path / "a", [down(20)], **settings)
    with blender.Worker(overcast(town)) as worker:
        worker.cache = RenderCache(scene.cache.folder)
        there = worker.render(tmp_path / "b", [down(20)], **settings)
        assert set(how(there).values()) == {"cached"}
        town.update_asset("near", position=(20, 6, 0))
        worker.update()
        quick = worker.render(tmp_path / "c", [down(20)], mode="fast", **settings)
        assert set(how(quick).values()) == {"patched"}
        whole = worker.render(tmp_path / "d", [down(20)], cache=False, **settings)
    old, new = arrays(tmp_path / "c", quick), arrays(tmp_path / "d", whole)
    assert all((old[key] == new[key]).all() for key in new)
    assert here["revision"] == there["revision"]


def test_things_are_called_the_same_whatever_becomes_of_them(town, tmp_path):
    bpy = pytest.importorskip("bpy")
    from roadgen import blender
    from roadgen.project import Project

    blender._clear(bpy)
    project = Project(tmp_path / "project", overcast(town), [down(80)])
    session = project.open_blender_session()
    settings = {"passes": ("instance", "element"), "samples": 1}
    done = session.render(tmp_path / "a", **settings)
    was = {held["id"]: held["instance"] for held in done["objects"]}
    first = arrays(tmp_path / "a", done)["down", "instance"]
    assert was["asset/far"] in first
    # One goes and one comes, which is not called what the other was.
    held = town.assets()[0]
    town.remove_asset("near")
    town.add_asset("new", held["uri"], position=(50, 8, 0), semantic_class="building")
    session.apply(project.update())
    new = session.numbers.objects["asset/new"]["number"]
    assert new not in was.values() and len(set(was.values())) == len(was)
    project.save()

    # Another process, which draws all of it anew, and one that is told only the folder.
    blender._clear(bpy)
    again = Project.open(project.directory)
    again.manager.cache = None
    session = again.open_blender_session()
    assert session.numbers.objects["asset/new"]["number"] == new
    town = again.map
    town.add_asset("near", held["uri"], position=held["position"], semantic_class="building")
    session.apply(again.update())
    done = session.render(tmp_path / "b", **settings)
    now = {held["id"]: held["instance"] for held in done["objects"]}
    assert all(now[name] == number for name, number in was.items())
    assert session.object("asset/near")["roadgen_instance"] == was["asset/near"]
    again.save()
    alone = blender.load(project.directory)
    assert alone.numbers.objects == session.numbers.objects
    assert alone.object("asset/new")["roadgen_instance"] == new
    # What there is no word of has no name.
    table = SceneManager(town).numbers
    assert not table and "asset/none" not in session.numbers.objects


def test_a_scene_somebody_may_have_changed_is_not_kept(scene, tmp_path):
    from roadgen import blender

    settings = {"passes": ("depth",)}
    scene.render(tmp_path / "a", [down(20)], **settings)
    scene.save(tmp_path / "a.blend")
    same = blender.open_scene(tmp_path / "a.blend")
    same.cache = scene.cache
    assert set(how(same.render(tmp_path / "b", [down(20)], **settings)).values()) == {"cached"}
    # As it is in a Blender with a window, or drawn by another roadgen.
    same._touched = True
    assert set(how(same.render(tmp_path / "b", [down(20)], **settings)).values()) == {"drawn"}
    same.save(tmp_path / "b.blend")
    other = blender.open_scene(tmp_path / "b.blend")
    other.cache = scene.cache
    assert other._stamp() is None
