"""A Blender that stays open while the map is edited: patches that fail, that are late or come
twice, that are for a scene another process left, or for one in another process.

Skipped without the `bpy` package."""

import os
import signal
import threading

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.project import Project
from roadgen.scene import SceneManager, ScenePatch, SceneState

bpy = pytest.importorskip("bpy")
numpy = pytest.importorskip("numpy")

from test_blender import box, down, fingerprint, scene, town  # noqa: E402, F401

from roadgen import blender  # noqa: E402
from roadgen.modeling import attach  # noqa: E402

KINDS = ("objects", "meshes", "materials", "images", "collections", "worlds", "lights", "scenes")


def held():
    """How many of everything Blender has."""
    return {kind: len(getattr(bpy.data, kind)) for kind in KINDS}


def looks():
    """What `fingerprint` leaves out: where things are kept, and what they say they are."""
    out = {}
    for thing in bpy.data.objects:
        slots = [(s.link, s.material and s.material.name) for s in thing.material_slots]
        faces = []
        if thing.type == "MESH":
            faces = [polygon.material_index for polygon in thing.data.polygons]
        said = {k: v for k, v in thing.items() if k.startswith("roadgen_")}
        kept = sorted(folder.name for folder in thing.users_collection)
        out[thing.name] = (kept, said, slots, faces)
    shades = {}
    for material in bpy.data.materials:
        if material.get("roadgen_material"):
            tree = material.node_tree
            surface = next(n for n in tree.nodes if n.type == "BSDF_PRINCIPLED")
            shades[material.name] = (len(tree.nodes), tuple(surface.inputs["Base Color"].default_value))
    world = bpy.context.scene.world
    return out, shades, world.name, len(world.node_tree.nodes)


def png(path, color=(0, 255, 0)):
    blender._write_png(path, numpy.full((4, 4, 3), color))
    return path


def much(town, scene, tmp_path):  # noqa: F811
    """One edit of every kind there is."""
    town.update_lane("lane/main/0", width=3.9)  # meshes
    town.update_asset("a", position=(55, 11, 0))  # a place, in another tile
    attach(town, "b", box(height=5.0), position=(40, 10, 0), semantic_class="building")
    attach(town, "c", box(0.5), position=(60, 12, 0), semantic_class="building")
    town.remove_asset("old")
    scene.manager.set_look("asset/a", color=(0, 1, 0))
    scene.manager.set_look("road_marking", color=(1, 0, 0))
    scene.manager.set_overlay("dirt", png(tmp_path / "dirt.png"), (70, -1.5), (4, 2))
    from roadgen.environment import Environment

    scene.manager.environment = Environment.preset("overcast")


@pytest.fixture
def ready(town, scene):  # noqa: F811
    attach(town, "old", box(0.4), position=(20, 12, 0), semantic_class="building")
    scene.manager.set_look("asset/b", color=(0, 0, 1))
    scene.update()
    mine = bpy.data.objects.new("mine", bpy.data.meshes.new("mine"))
    bpy.context.scene.collection.objects.link(mine)
    return scene


STEPS = (
    "_create",
    "_delete",
    "_remesh",
    "_move",
    "_relabel",
    "_wear",
    "_material",
    "_surround",
    "_slots",
    "_dress_asset",
    "_draw_sky",
    "_model",
    "_label",
)


@pytest.mark.parametrize("step", STEPS)
@pytest.mark.parametrize("before", (True, False))
def test_a_patch_that_fails_changes_nothing(town, ready, tmp_path, monkeypatch, step, before):  # noqa: F811
    much(town, ready, tmp_path)
    was, seen, count, revision = fingerprint(), looks(), held(), ready.revision
    real, calls = getattr(ready, step), []

    # At each time that step is come to, before it or after it, until it is come through.
    for at in range(200):
        calls.clear()

        def failing(*arguments, **settings):
            calls.append(step)
            if before and len(calls) == at + 1:
                raise MemoryError(step)
            out = real(*arguments, **settings)
            if len(calls) == at + 1:
                raise MemoryError(step)
            return out

        monkeypatch.setattr(ready, step, failing)
        try:
            ready.update()
        except MemoryError:
            assert ready.revision == revision
            assert fingerprint() == was
            assert looks() == seen
            assert held() == count
        else:
            break
        # Not each of a hundred meshes.
        if at > 6:
            monkeypatch.undo()
            ready.update()
            break
    assert at > 0, "the step was never come to"
    after = looks()
    assert not ready.update()
    # And what came of it in the end is what is made at once.
    names = lambda seen: {v[1].get("roadgen_id"): (v[0], v[2], v[3]) for v in seen[0].values()}  # noqa: E731
    made = names(after)
    fresh = blender.import_map(ready.manager, clear=True)
    assert fresh.revision == ready.revision
    del made[None]
    new = names(looks())
    new.pop(None)
    assert made.keys() == new.keys()
    assert all(made[n][2] == new[n][2] and made[n][0] == new[n][0] for n in made)


def test_what_cannot_be_had_back_is_drawn_again(town, ready, monkeypatch):  # noqa: F811
    town.update_asset("a", position=(31, 11, 0))
    monkeypatch.setattr(ready, "_place", lambda *_: 1 / 0)
    with pytest.raises(blender.BlenderError, match="next update"):
        ready.update()
    monkeypatch.undo()
    assert ready.revision is None and bpy.data.objects.get("mine") is not None
    assert [t.name for t in bpy.data.objects if t.get("roadgen_id")] == []
    ready.update()
    assert ready.revision == ready.manager.look().revision
    assert ready.object("asset/a").location.x == 31


def test_a_sky_that_cannot_be_read_changes_nothing(town, ready, tmp_path):  # noqa: F811
    count, was = held(), fingerprint()
    from roadgen.environment import Environment

    with pytest.raises(Exception):  # noqa: B017
        ready.set_environment(Environment(skybox=str(tmp_path / "none.hdr")))
    blend = tmp_path / "bad.blend"
    blend.write_bytes(b"this is no file of Blender's")
    held_sky = ready.manager.environment
    with pytest.raises(Exception):  # noqa: B017
        ready.set_environment(Environment(skybox=str(blend)))
    assert ready.manager.environment is held_sky
    assert held() == count and fingerprint() == was
    assert not ready.update()


def test_a_patch_out_of_date_is_refused(town, scene):  # noqa: F811
    first = scene.revision
    town.update_asset("a", position=(31, 10, 0))
    one = scene.manager.update()
    town.update_asset("a", position=(32, 10, 0))
    two = scene.manager.update()
    scene.apply(one)
    scene.apply(two)
    assert not scene.apply(two)
    with pytest.raises(blender.StalePatch):
        scene.apply(one)
    # Back to where it began: the revision is one that was there, and the patch is new.
    town.update_asset("a", position=(30, 10, 0))
    scene.apply(scene.manager.update())
    assert scene.revision == first
    with pytest.raises(blender.StalePatch):
        scene.apply(one)  # though it is from this very revision
    # A patch nobody numbered is for the revision it is from.
    state = scene.state
    town.update_asset("a", position=(33, 10, 0))
    scene.update()
    with pytest.raises(blender.StalePatch):
        scene.apply(ScenePatch.between(SceneState({**state.document, "name": "?"}, {}), state))
    assert scene.object("asset/a").location.x == 33


def test_blender_is_for_the_main_thread(town, scene):  # noqa: F811
    town.update_asset("a", position=(31, 10, 0))
    wrong = []

    def run():
        try:
            scene.update()
        except blender.BlenderError as error:
            wrong.append(str(error))

    thread = threading.Thread(target=run)
    thread.start()
    thread.join()
    assert "main thread" in wrong[0]
    assert scene.update().ids() == ["asset/a"]


def test_nothing_is_worked_out_while_a_patch_is_applied(town, ready, tmp_path):  # noqa: F811
    times = []
    count = lambda *_: times.append(1)  # noqa: E731
    much(town, ready, tmp_path)
    # Reading a model is Blender's own, in a scene with nothing in it.
    ready._model({"file": str(tmp_path / "assets" / "b.glb"), "sha256": "x"})
    bpy.app.handlers.depsgraph_update_post.append(count)
    town.remove_asset("c")
    attach(town, "b", box(), position=(40, 10, 0), semantic_class="building")
    ready.update()
    bpy.app.handlers.depsgraph_update_post.remove(count)
    assert len(times) <= 2


def test_many_updates_leave_nothing_behind(town, ready, tmp_path):  # noqa: F811
    counts = []
    for turn in range(6):
        up = turn % 2
        town.update_lane("lane/main/0", width=3.5 + 0.2 * up)
        attach(town, "b", box(height=3.0 + up), position=(40, 10, 0), semantic_class="building")
        ready.manager.set_look("road", image=png(tmp_path / ("%d.png" % turn), (turn, 9, 9)))
        ready.set_environment(["sunset", "night"][up])
        ready.update()
        counts.append(held())
    assert counts[0] == counts[2] == counts[4] and counts[1] == counts[3] == counts[5]


def test_an_object_that_comes_back_has_its_number(town, scene):  # noqa: F811
    number = scene.object("asset/a")["roadgen_instance"]
    kept = town.snapshot()
    town.remove_asset("a")
    attach(town, "c", box(), position=(60, 12, 0), semantic_class="building")
    scene.update()
    assert scene.object("asset/c")["roadgen_instance"] != number
    town.restore(kept)
    scene.update()
    assert scene.object("asset/a")["roadgen_instance"] == number


def test_whoever_saves_the_file_the_scene_is_in_it(town, scene, tmp_path):  # noqa: F811
    town.update_asset("a", position=(31, 10, 0))
    scene.update()
    numbers, count = dict(scene.numbers.objects), held()
    bpy.ops.wm.save_as_mainfile(filepath=str(tmp_path / "theirs.blend"))
    blender._clear(bpy)
    assert blender._live(bpy) is None
    again = blender.open_scene(tmp_path / "theirs.blend", town)
    assert again.revision == scene.revision and again.numbers.objects == numbers
    assert not again.update() and held() == count
    # A second asset of a file that was read before the file was saved: the same mesh.
    town.add_asset("twin", tmp_path / "assets" / "a.glb", position=(50, 30, 0))
    again.update()
    assert again._parts("asset/twin")[0].data == again._parts("asset/a")[0].data


@pytest.fixture
def project(town, tmp_path):  # noqa: F811
    away = Transform.looking_at((-50, 0, 3), (-90, 0, 2))
    camera = [Camera("away", 64, 48, 60, pose=away), down()]
    project = Project(tmp_path, SceneManager(town, tile_size=50.0), camera)
    project.save()
    return project


def test_a_project_is_worked_on(project):
    blender._clear(bpy)
    project = Project.open(project.directory)
    session = project.open_blender_session()
    assert isinstance(session, blender.Scene)
    baseline = project.checkpoint()
    first = session.revision
    with project.transaction():
        project.map.update_asset("a", position=(31, 11, 0))
        project.map.update_lane("lane/main/0", width=3.7)
    patch = project.update()
    session.apply(patch)
    cameras = project.affected_cameras(patch)
    assert [c if isinstance(c, dict) else c.name for c in cameras] == [down()]
    done = session.render(cameras=cameras, passes=("semantic",))
    assert os.path.exists(project.path("renders", "session", done["renders"][0]["files"]["semantic"]))
    project.restore(baseline)
    session.apply(project.update())
    assert session.revision == first
    project.map.update_asset("b", position=(41, 11, 0))
    session.apply(project.update())
    project.commit(blend=True)
    assert session.object("asset/b").location.x == 41, "the session is still there"
    numbers = dict(session.numbers.objects)

    # Another process, which has the file.
    blender._clear(bpy)
    again = Project.open(project.directory)
    taken = again.open_blender_session()
    assert taken.revision == session.revision and taken.numbers.objects == numbers
    assert taken.state.document["objects"].keys() == session.state.objects.keys()
    # And once more in the same one: not everything twice.
    count = held()
    assert again.open_blender_session().revision == taken.revision and held() == count

    blender._clear(bpy)
    with open(project.path("scene.blend"), "wb") as file:
        file.write(b"half of it")
    with pytest.warns(UserWarning, match="drawn anew"):
        assert again.open_blender_session().revision == taken.revision


def test_a_worker_is_the_same_scene(project, tmp_path):
    town = project.map  # noqa: F811
    with project.open_blender_session(worker=True) as session:
        assert isinstance(session, blender.Worker)
        process = session._process.pid
        town.update_asset("a", position=(31, 11, 0))
        patch = project.update()
        assert session.apply(patch).ids() == ["asset/a"] and not session.apply(patch)
        session.set_environment("sunset")
        passes = ("depth", "semantic", "element")
        there = session.render(tmp_path / "there", "down", passes=passes)
        assert there["revision"] == session.revision == project.manager.state.revision
        here = blender.import_map(project.manager, clear=True)
        here.render(tmp_path / "here", [down()], passes=passes)
        for name in ("down_depth.npy", "down_element.npy", "down_semantic.png"):
            files = [(tmp_path / where / name).read_bytes() for where in ("here", "there")]
            assert files[0] == files[1], name

        # An error over there is one here, and both are as they were.
        with pytest.raises(blender.BlenderError, match="CyclesRenderSettings.seed"):
            session.render(tmp_path / "there", "down", seed="no-such-seed")
        revision = session.revision
        lost = tmp_path / "none.blend"
        lost.write_bytes(b"nothing")
        with pytest.raises(blender.BlenderError):
            session.set_environment(skybox=str(lost))
        assert session.revision == revision and session._process.pid == process
        assert not session.update()

        # It is killed: the call says so, and the next has the scene in another.
        os.kill(process, signal.SIGKILL)
        session._process.wait()
        town.update_asset("b", position=(41, 11, 0))
        assert session.update().ids() == ["asset/b"]
        assert session._process.pid != process
        session.render(tmp_path / "there", "down", passes=passes)
        project.save(blend=True)
        meshes = {e["mesh"] for e in session.state.objects.values()} - {None}
        assert {n[:-4] for n in os.listdir(session._scratch.name)} == meshes
        process = session._process
    assert process.poll() == 0
    with pytest.raises(blender.BlenderError, match="closed"):
        session.render(tmp_path / "there", "down")
    project.save(blend=True)

    # What the worker saved is gone on from in this process.
    blender._clear(bpy)
    taken = blender.open_scene(project.path("scene.blend"), project.manager)
    assert not taken.update() and set(taken.cameras) == {"away", "down"}
    # And in another worker.
    with project.open_blender_session(worker=True) as session:
        assert session.revision == taken.revision
