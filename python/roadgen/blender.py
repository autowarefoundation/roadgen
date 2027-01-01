"""The map's scene in Blender: kept there, changed only where the map did, and rendered.

Nothing here generates a road. `roadgen.scene` says what the scene is and what is
different in it; this has a Blender object for each of its objects and does to them what
a patch says, so that moving one sign moves one object and leaves ten thousand as they
were.

It is the only part of RoadGen that needs Blender, and only when it is used. In a Python
with the `bpy` package, or inside Blender, the scene stays open between one edit and the
next:

    scene = roadgen.blender.import_map(road_map, tile_size=100.0)
    scene.set_environment("overcast")
    scene.set_camera("front", intrinsics=K, extrinsics=camera_to_map, size=(1920, 1080))
    scene.render("renders/")
    road_map.update_asset("house", position=(12.0, 30.0, 0.0))
    scene.update()                     # one object moved
    scene.render("renders/")
    scene.save("scene.blend")

Without it, a `Worker` is the same with the scene in a Blender beside this process, which
stays open too; and `render` starts one in the background for a scene written to a folder,
and waits for it:

    roadgen.scene.SceneManager(road_map).update().state.write("scene/")
    roadgen.blender.render("scene/", cameras, "renders/")

This file is also the script that Blender is started with. It takes from RoadGen only the
Python files beside it, so the Blender that runs it needs nothing installed:

    blender -b -P roadgen/blender.py -- render scene/ cameras.json renders/

What is in the scene and was not put there from here is somebody's, and is left alone.
Blender's data is not to be touched from two threads, so everything here runs in the
main one. On a machine with no screen and no GPU, Cycles renders on the CPU, which is the
default.
"""

import contextlib
import functools
import hashlib
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import weakref
import zlib

try:
    from . import environment as _environment
    from . import frames as _frames
    from . import lens as _lens
    from . import scene as _scene
except ImportError:
    # Started as a script, by a Blender that has no RoadGen: the files beside this one.
    import importlib.util

    def _beside(name):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".py")
        spec = importlib.util.spec_from_file_location("roadgen_" + name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    _environment, _frames, _lens, _scene = map(_beside, ("environment", "frames", "lens", "scene"))

__all__ = [
    "BlenderError",
    "PASSES",
    "Scene",
    "StalePatch",
    "UnreadableScene",
    "Worker",
    "bev_camera",
    "convert",
    "has_bpy",
    "import_map",
    "load",
    "model_asset",
    "open_scene",
    "render",
    "run",
    "take_up",
]

ROOT = "RoadGen"
STATE = "roadgen_scene.json"
# What a worker's answers begin with, among all that Blender prints.
_ANSWER = "roadgen-answer "
PASSES = (
    *("rgb", "depth", "normal", "semantic", "instance", "element"),
    *("albedo", "roughness", "material", "asset", "position", "object_position", "flow"),
)

# Those that need to know which thing is where.
_NUMBERED = set(PASSES) - {"rgb", "normal", "albedo", "roughness", "material"}

# What every material shows of itself, for others of them.
_BARE = ("albedo", "surface")

_ELEMENT = "roadgen_element"

# Where each picture of a look goes in Blender's own surface.
_SOCKETS = {
    "color": "Base Color",
    "normal": "Normal",
    "roughness": "Roughness",
    "metallic": "Metallic",
    "emission": "Emission Color",
    "opacity": "Alpha",
}

# The collection each class of thing is in.
_KINDS = {
    "road": "Roads",
    "road_marking": "Markings",
    "sidewalk": "Roads",
    "curb": "Roads",
    "gutter": "Roads",
    "terrain": "Terrain",
    "water": "Terrain",
    "building": "Buildings",
    "structure": "Structures",
}


class BlenderError(RuntimeError):
    """Blender could not be found, or did not do what it was started for."""


class StalePatch(BlenderError):
    """A patch that a later one has overtaken, or that was made for another scene."""


class UnreadableScene(BlenderError):
    """A file that Blender cannot open, or in which no scene of RoadGen's was kept."""


# ---------------------------------------------------------------------------
# From outside Blender


def has_bpy():
    """Whether this Python has Blender in it."""
    if "bpy" in sys.modules:
        return True
    import importlib.util

    try:
        return importlib.util.find_spec("bpy") is not None
    except (ImportError, ValueError):
        return False


def _command(blender=None):
    """What starts a Blender with no window, up to this script's own arguments."""
    found = blender or os.environ.get("ROADGEN_BLENDER") or shutil.which("blender")
    if found:
        return [found, "-b", "--factory-startup", "--python-exit-code", "1", "-P", __file__, "--"]
    if has_bpy():
        return [sys.executable, __file__]
    raise BlenderError(
        "no Blender: put `blender` on the PATH, name it in ROADGEN_BLENDER or as "
        "`blender=`, or `pip install bpy` for this Python's version"
    )


def run(arguments, blender=None, log=None):
    """Runs this script in a Blender of its own with `arguments`. `log`, if given,
    receives its output line by line."""
    command = _command(blender) + [os.fspath(argument) for argument in arguments]
    process = subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace"
    )
    lines = []
    for line in process.stdout:
        lines.append(line.rstrip())
        if log is not None:
            log(lines[-1])
    if process.wait() != 0:
        raise BlenderError(
            "Blender stopped with exit code %s:\n%s" % (process.returncode, "\n".join(lines[-25:]))
        )
    return lines


def render(scene, cameras, out, blender=None, log=None, blend=None, **settings):
    """Renders the scene in the folder `scene` from every one of `cameras` into `out`,
    in a Blender started for it, and returns what the scene's own `render` does.

    `cameras` are `roadgen.frames.Camera`s, or what their `to_dict` gives, or
    `bev_camera`s. `blend` is a `.blend` to keep the scene in as well. The settings are
    `Scene.render`'s, which also says what files there are.
    """
    entries = [_scene._plain(camera) for camera in cameras]
    os.makedirs(os.fspath(out), exist_ok=True)
    with tempfile.TemporaryDirectory() as scratch:
        path = os.path.join(scratch, "cameras.json")
        with open(path, "w", encoding="utf-8") as file:
            json.dump({"cameras": entries, "settings": settings}, file)
        arguments = ["render", os.fspath(scene), path, os.fspath(out)]
        if blend is not None:
            arguments += ["--blend", os.fspath(blend)]
        run(arguments, blender=blender, log=log)
    document = _scene._read_json(os.path.join(os.fspath(out), "renders.json"))
    return {**document, "directory": os.path.abspath(os.fspath(out))}


def bev_camera(name, centre, extent, metres_per_pixel=0.1, height=200.0):
    """A camera looking straight down on `extent`, `(east, north)` metres about
    `centre`, with no perspective: a map of what is there, north at the top. `height`
    is how far above `centre`'s own it hangs, and hides nothing below it."""
    x, y, z = (float(value) for value in centre)
    width = max(1, int(round(extent[0] / metres_per_pixel)))
    rows = max(1, int(round(extent[1] / metres_per_pixel)))
    return {
        "name": name,
        "width": width,
        "height": rows,
        "metres_per_pixel": float(metres_per_pixel),
        "position": [x, y, z + height],
        # x right, y down and z forward are east, south and down.
        "orientation": [0.0, 1.0, 0.0, 0.0],
        "near": 0.01,
        "far": 10.0 * height + 1000.0,
    }


def _as_camera(name, intrinsics, extrinsics, size, camera):
    """A camera as plain values, however it was given to `set_camera`."""
    if camera is None:
        if intrinsics is None or extrinsics is None or size is None:
            raise ValueError("a camera has intrinsics, extrinsics and a size")
        if not isinstance(extrinsics, _frames.Transform) and not hasattr(extrinsics, "apply"):
            extrinsics = _frames.Transform.from_matrix(extrinsics)
        camera = _frames.Camera(
            name,
            size[0],
            size[1],
            fx=intrinsics[0][0],
            fy=intrinsics[1][1],
            cx=intrinsics[0][2],
            cy=intrinsics[1][2],
            pose=extrinsics,
        )
    return {**_scene._plain(camera), "name": name}


# ---------------------------------------------------------------------------
# Inside Blender


def _bpy():
    try:
        import bpy
    except ImportError:
        raise BlenderError(
            "this runs inside Blender, or in a Python with the `bpy` package; "
            "`roadgen.blender.render` starts a Blender from outside"
        ) from None
    if threading.current_thread() is not threading.main_thread():
        raise BlenderError("Blender's data is for the main thread alone")
    return bpy


def _clear(bpy):
    bpy.ops.wm.read_factory_settings(use_empty=True)


def _untouched(bpy):
    """Whether Blender has only what it starts with: the cube, the lamp and the camera."""
    names = {thing.name for thing in bpy.data.objects}
    return not bpy.data.filepath and names <= {"Cube", "Light", "Camera"}


def _manager_of(road_map, settings):
    """A map's `SceneManager` with these settings, or the one that was given for it."""
    if not isinstance(road_map, _scene.SceneManager):
        return _scene.SceneManager(road_map, **settings)
    if settings:
        raise ValueError("a manager has its own settings: %s" % ", ".join(settings))
    return road_map


def import_map(road_map, clear=None, **settings):
    """Builds the map's scene in the running Blender and returns it as a `Scene`, which
    `update` keeps like the map from then on. The settings are
    `roadgen.scene.SceneManager`'s: `tile_size`, `environment`, `textures` and the rest.

    In place of the map a `SceneManager` of it will do, which is then the scene's.

    What was in Blender stays there, unless it is what a Blender nobody has used starts
    with; `clear` says one or the other."""
    bpy = _bpy()
    if clear or (clear is None and _untouched(bpy)):
        _clear(bpy)
    manager = _manager_of(road_map, settings)
    manager.state = None
    scene = Scene(bpy, manager)
    scene.update()
    return scene


def load(directory, clear=True):
    """Builds the scene `SceneState.write` put in a folder, in place of what is in the
    running Blender unless `clear` is false. `Scene.sync` with the folder brings it to
    what is written there later."""
    bpy = _bpy()
    if clear:
        _clear(bpy)
    scene = Scene(bpy)
    # A project's, or else such as come.
    scene._own = _scene.Numbers(os.path.join(os.fspath(directory), "ids.json"))
    scene.sync(directory)
    return scene


def open_scene(path=None, road_map=None):
    """Takes up a scene where `Scene.save` left it: opens the `.blend`, or takes the one
    that is open, and finds what is RoadGen's in it. With the map, `update` goes on from
    there, touching only what is different by now."""
    bpy = _bpy()
    if path is not None:
        try:
            bpy.ops.wm.open_mainfile(filepath=os.path.abspath(os.fspath(path)))
        except RuntimeError as error:
            raise UnreadableScene(str(error).strip()) from None
    live = _live(bpy)
    if live is not None:
        held = live._kept()
    else:
        text = bpy.data.texts.get(STATE)
        if text is None:
            raise UnreadableScene("no scene of RoadGen's was kept in this file")
        try:
            held = _read(json.loads(text.as_string()))
        except (ValueError, KeyError) as error:
            raise UnreadableScene("what was kept of the scene is damaged: %r" % error) from None
    manager = road_map
    if road_map is not None and not isinstance(road_map, _scene.SceneManager):
        manager = _scene.SceneManager.from_settings(road_map, held["settings"] or {})
    scene = Scene(bpy, manager)
    scene._take_up(held)
    return scene


def _read(held):
    """What `Scene.keep` wrote, as `Scene._kept` had it."""
    document, numbers = held["document"], held.get("numbers")
    if numbers is None or "format" not in numbers:
        # An older roadgen's has only the objects', or those of what is there.
        if numbers is None:
            numbers = {name: entry["instance"] for name, entry in held["registry"].items()}
        nothing = {"class": None, "elements": []}
        objects = {name: {"number": number, **nothing} for name, number in numbers.items()}
        numbers = {"objects": objects, "elements": {}}
    return {
        **held,
        "state": _scene.SceneState(document, {}),
        "numbers": numbers,
        "drawn_by": held.get("drawn_by"),
        "touched": held.get("touched", False),
        "models": {
            # One kept by an older roadgen says nothing of its pictures' size or its parts.
            (file, digest, *said, *[None] * (2 - len(said))): model
            for file, digest, *said, model in held.get("models", ())
        },
        "masks": held.get("masks", {}),
    }


def take_up(manager, path=None):
    """The manager's scene in the running Blender, as it is now, from as much of it as
    there is: what is kept in the open file already, or in the one at `path` if nobody has
    used this Blender yet, or else nothing."""
    bpy = _bpy()
    if _live(bpy) is None and bpy.data.texts.get(STATE) is None:
        if path is None or not _untouched(bpy):
            return import_map(manager)
    else:
        path = None
    scene = open_scene(path, manager)
    scene.update()
    return scene


def _remove_unused(bpy, items):
    """Removes those of some items that nothing uses, all at once: Blender looks through all
    it has each time it is told to."""
    unused = [item for item in items if item.users == 0]
    if unused:
        bpy.data.batch_remove(unused)


class _Changes:
    """One patch's changes to what Blender has, while they are made. What is replaced is
    put aside and not removed, so that if one of them fails all can be had back; and what
    is there is known by its name, which Blender itself has to look for each time."""

    def __init__(self, bpy):
        self.bpy = bpy
        self._named, self._made, self._aside, self._back = {}, [], [], []

    def named(self, kind):
        """Everything of a kind, `objects` or `meshes` or another of `bpy.data`'s."""
        if kind not in self._named:
            self._named[kind] = {item.name: item for item in getattr(self.bpy.data, kind)}
        return self._named[kind]

    def new(self, kind, *arguments):
        return self.made(kind, getattr(self.bpy.data, kind).new(*arguments))

    def made(self, kind, item):
        """Something that was not there before."""
        self.note(kind, item)
        self._made.append(item)
        return item

    def note(self, kind, item):
        """Something new that is to stay whatever comes of the patch, until it is swept."""
        if kind in self._named:
            self._named[kind][item.name] = item

    def put_aside(self, kind, item):
        """Something that will not be needed, and whose name is free from now on."""
        name = item.name
        if kind in self._named:
            self._named[kind].pop(name, None)
        item.name = "RoadGen Aside"
        self._aside.append((item, name))

    def set(self, thing, name, value):
        """Gives a thing's attribute another value."""
        self.back(setattr, thing, name, getattr(thing, name))
        setattr(thing, name, value)

    def back(self, function, *arguments):
        """What to call to have things as they were, should it come to that."""
        self._back.append((function, arguments))

    def keep(self):
        """They are made: what was put aside is not needed any more."""
        self._remove([item for item, _ in self._aside])

    def undo(self):
        """Has all of it as it was, or as much as can be before it says what cannot."""
        wrong = None
        for function, arguments in reversed(self._back):
            try:
                function(*arguments)
            except Exception as error:
                wrong = wrong or error
        self._remove(self._made)
        if wrong is not None:
            raise wrong

    def name_again(self):
        """Gives what was put aside its name back, once nothing new has it."""
        for item, name in reversed(self._aside):
            item.name = name

    def _remove(self, items):
        """All of a kind at once, since Blender looks at all it has for each time; and
        what wears a thing before the thing."""
        types = self.bpy.types
        kinds = [[], [], []]
        for item in items:
            kind = 0 if isinstance(item, types.Object) else 1 if isinstance(item, types.Mesh) else 2
            kinds[kind].append(item)
        if kinds[0]:
            self.bpy.data.batch_remove(kinds[0])
        for held in kinds[1:]:
            _remove_unused(self.bpy, held)


class _Follower:
    """What follows a map by patches, in this Blender or in another.

    `state` is the `roadgen.scene.SceneState` that is drawn, `manager` the
    `SceneManager` it comes from, `cameras` the cameras by name, and `folder` where
    `render` writes if it is not told."""

    def __init__(self, manager=None):
        self.manager = manager
        self.state = None
        self.cameras = {}
        self.folder = None
        # The number of the last patch there was from each manager.
        self._last = {}
        # Whether all of the scene is wanted, whatever the manager's `detail`.
        self._all = False
        # Where its pictures are kept, and of each the scene that was last rendered.
        self.cache = None
        self._own = _scene.Numbers()
        self._rendered = {}

    @property
    def revision(self):
        return None if self.state is None else self.state.revision

    @property
    def numbers(self):
        """What everything is called in the masks: a `roadgen.scene.Numbers`, the
        manager's if there is one."""
        return self._own if self.manager is None else self.manager.numbers

    def update(self, road_map=None):
        """Looks at the map again — another one, if given — and does to the scene what
        the difference takes. Returns the `ScenePatch` that was applied, which is empty
        when nothing had changed. An object of the scene that somebody deleted from
        Blender is put back."""
        if self.manager is None:
            raise BlenderError("this scene was read from a folder: sync() it with that")
        return self.apply(self.manager.update(road_map, self.cameras.values(), self._all))

    @contextlib.contextmanager
    def whole(self):
        """Within it all of the scene is there, as it is, whatever its manager's `detail`
        says: for a render that is measured or compared."""
        self._all = True
        try:
            self.update()
            yield self
        finally:
            self._all = False
            self.update()

    def sync(self, directory):
        """Brings the scene to what is written in a folder, by the difference."""
        state = _scene.SceneState.read(directory)
        return self._bring(_scene.ScenePatch.between(self.state, state))

    def apply(self, patch):
        """Applies a patch, all of it or, if there is an error, none. Returns what was
        done: nothing for a patch the scene has had, and more than the patch if one
        before it was missed. One that is out of date, since a later patch of the same
        manager was applied, or that is of no manager's and not from this revision, is a
        `StalePatch` and changes nothing; `update` is what brings the scene to the map."""
        name, number = patch.order or (None, 0)
        last, had = self._last.get(name, 0), patch.after == self.revision
        fits = patch.before == self.revision
        if not had and name is not None and number <= last:
            raise StalePatch("the scene has had a later patch than this one: update() it")
        if not had and name is None and not fits:
            raise StalePatch(
                "the patch is from revision %s and the scene is at %s: update() it"
                % (patch.before, self.revision)
            )
        if had or not fits:
            patch = _scene.ScenePatch.between(self.state, patch.state)
        done = self._bring(patch)
        if name is not None:
            self._last[name] = max(number, last)
        return done

    def _bring(self, patch):
        """Does what a patch from this very state says, or nothing."""
        raise NotImplementedError

    def set_environment(self, environment=None, **settings):
        """Changes the sky, the sun and the air, and nothing else: an `Environment`, or
        the name of a preset, or else what there is with these `settings` instead."""
        held = self.manager.environment if self.manager else self._environment()
        if environment is None:
            environment = held.replace(**settings)
        elif isinstance(environment, str):
            environment = _environment.Environment.preset(environment, **settings)
        elif settings:
            environment = environment.replace(**settings)
        state = self.state.with_environment(environment)
        if self.manager is None:
            return self._bring(_scene.ScenePatch.between(self.state, state))
        was, behind = self.manager._at, self.manager.behind()
        self.manager.environment = environment
        try:
            patch = self.manager.advance(state)
            if behind:
                # The sky is not all that is different of it.
                self.manager._at = was
            return self.apply(patch)
        except BaseException:
            self.manager.environment = held
            raise

    def set_cameras(self, cameras):
        """Has these cameras and no others."""
        cameras = {camera["name"]: camera for camera in map(_scene._plain, cameras)}
        for name in set(self.cameras) - set(cameras):
            self.remove_camera(name)
        for name, camera in cameras.items():
            if self.cameras.get(name) != camera:
                self.set_camera(name, camera=camera)

    def close(self):
        """Lets go of the Blender it is in, if that was started for it."""

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _environment(self):
        return _environment.Environment.from_dict(self.state.environment)

    def _seen_from(self, cameras):
        """Cameras as plain values: those named, those given, or all that were set."""
        if cameras is None:
            cameras = list(self.cameras.values())
        elif isinstance(cameras, (str, dict)) or hasattr(cameras, "to_dict"):
            cameras = [cameras]
        cameras = [self.cameras[c] if isinstance(c, str) else _scene._plain(c) for c in cameras]
        if not cameras:
            raise ValueError("there is no camera to render from: set_camera() or cameras=")
        names = [camera["name"] for camera in cameras]
        if len(set(names)) != len(names):
            raise ValueError("two cameras have one name: %s" % names)
        return cameras

    def render(
        self,
        out=None,
        cameras=None,
        passes=("rgb", "depth", "semantic", "instance", "element"),
        quality="preview",
        samples=None,
        scale=1.0,
        engine="cycles",
        region=None,
        gpu=False,
        seed=0,
        denoise=None,
        cache=None,
        mode="full",
    ):
        """Renders into the folder `out` from `cameras` — names of `set_camera`'s, or
        cameras themselves — or from every one that was set. Each has there, of the
        `passes`:

            <name>_rgb.png           what it sees
            <name>_depth.npy         metres along its axis, inf where it sees nothing
            <name>_normal.npy        the surface's unit normal in the map, 0 for none
            <name>_semantic.png      `state.document["classes"]` numbers, the sky's for sky
            <name>_instance.npy      the objects' numbers in `renders.json`, 0 for none
            <name>_element.npy       1 + the place in its `elements`, 0 for none
            <name>_albedo.npy        the colour of the surface itself, linear RGB
            <name>_roughness.npy     how rough it is, from 0 to 1
            <name>_material.npy      1 + the place in its `materials`, 0 for none
            <name>_asset.npy         1 + the place in its `assets`, the files of models,
                                     0 for what is in none
            <name>_position.npy      where on the map it is, nan for the sky
            <name>_object_position.npy  the same from the object's own origin and along
                                     its own axes, before it was turned and scaled
            <name>_flow.npy          how many pixels right and down of here it is for the
                                     next of `cameras`, whatever hides it there; nan for
                                     what that one cannot see, and all for the last

        A camera with a lens has them all through it, pixel for pixel: the colours are
        mixed from pinhole pictures at least as fine, and of the rest the nearest value is
        taken from some twice as fine. Where its lens sees nothing is black, and 0 in every
        mask, `semantic` too.

        and `renders.json`, which is also returned, says what they are of; what is returned
        has the `directory` they are in as well.

        `quality` is `preview`, few samples and few bounces of light, to compare many
        times over; or `final`. `samples` says how many instead. `scale` renders smaller
        pictures of the same view. `engine` is `cycles`, or `eevee` for the colours,
        which needs a GPU or a display driver that draws without one. `region`,
        `(west, south, east, north)`, leaves out what is not in it. The same scene,
        camera and `seed` are the same picture.

        `cache`, or the session's own, is a `roadgen.renders.RenderCache`: a picture it
        has of this very scene, camera and settings is taken from there, and `False` is
        none. With one, `mode` says what else is not made again after a change:

            full          nothing: every picture is of the scene as it is
            conservative  those that the change does not reach, as
                          `SceneManager.affected_cameras` has it
            fast          those that do not show it, and of the others what is not near
                          it in the picture: quick, and near enough to go on by

        What each picture is, is in its `made`, by pass: `how` it was had, `drawn`,
        `cached`, `kept` or `patched`, and the `revision` it was rendered from. The first
        two are what rendering all of it gives, and what a last comparison is to be of.
        What somebody changed by hand in Blender is not looked for: for that, `False`."""
        unknown = set(passes) - set(PASSES)
        if unknown:
            raise ValueError("passes are of %s, not %s" % (", ".join(PASSES), sorted(unknown)))
        if quality not in ("preview", "final"):
            raise ValueError("quality is preview or final, not %r" % quality)
        if engine not in ("cycles", "eevee"):
            raise ValueError("engine is cycles or eevee, not %r" % engine)
        _scene.check_mode(mode)
        final = quality == "final"
        settings = {
            "samples": samples or (256 if final else 16),
            "bounces": 12 if final else 3,
            "denoise": final if denoise is None else bool(denoise),
            "engine": engine,
            "region": None if region is None else [float(side) for side in region],
            "gpu": gpu,
            "seed": seed,
        }
        cameras = [_scaled(camera, scale) for camera in self._seen_from(cameras)]
        if "flow" in passes:
            for camera, following in zip(cameras, cameras[1:]):
                camera["flow_to"] = {k: v for k, v in following.items() if k != "flow_to"}
        passes, out = [kind for kind in PASSES if kind in passes], self._out(out)
        os.makedirs(out, exist_ok=True)
        cache = self.cache if cache is None else cache
        if not cache and mode != "full":
            raise ValueError("%s is to keep pictures, and there is no cache of them" % mode)
        stamp = self._stamp() if cache else None
        if stamp is None:
            self._draw(out, cameras, passes, settings)
            drawn = {kind: {"how": "drawn", "revision": self.revision} for kind in passes}
            made = [drawn] * len(cameras)
        else:
            from . import renders

            made = renders.render(self, cache, stamp, mode, cameras, passes, out, settings)
        objects = self.state.objects
        numbers = self.numbers
        document = {
            "format": "roadgen-renders",
            "version": 1,
            "revision": self.revision,
            "classes": self.state.document["classes"],
            "elements": sorted(numbers.elements, key=numbers.elements.get),
            "materials": sorted(numbers.materials, key=numbers.materials.get),
            "assets": sorted(numbers.assets, key=numbers.assets.get),
            "objects": [
                {
                    "instance": numbers.objects[name]["number"],
                    "id": name,
                    **{key: entry[key] for key in ("class", "generation", "elements")},
                }
                for name, entry in objects.items()
            ],
            "renders": [
                {
                    "camera": camera,
                    "files": {kind: _scene.picture_file(camera, kind) for kind in passes},
                    "made": held,
                }
                for camera, held in zip(cameras, made)
            ],
        }
        _scene._write_json(os.path.join(out, "renders.json"), document)
        # Who comes after is to know what the numbers in the pictures are.
        numbers.save()
        return {**document, "directory": os.path.abspath(out)}

    def _stamp(self):
        """What a picture is of besides its camera and how it is rendered; or `None` if
        there is something in it that is not of the map."""
        about = self._about()
        if about["touched"]:
            return None
        detail = self.manager.detail if self.manager is not None and not self._all else None
        return {
            "revision": self.revision,
            "environment": self.state.environment,
            "detail": None if detail is None else detail.to_dict(),
            "blender": about["blender"],
            "drawn_by": about["drawn_by"],
        }

    def _about(self):
        """Which Blender it is in, what drew it, and whether it was `touched`: may be
        something else than what was drawn."""
        raise NotImplementedError

    def _draw(self, out, cameras, passes, settings, windows=None):
        """Renders those pictures. Of a camera that has a window, `(left, top, right,
        bottom)`, only that is made, and goes into the picture that is there."""
        raise NotImplementedError

    def _out(self, out):
        if out is None and self.folder is None:
            raise ValueError("render() is to be told a folder to write in")
        return os.path.abspath(os.fspath(self.folder if out is None else out))


class Scene(_Follower):
    """The map's scene in the running Blender.

    `state` is the `roadgen.scene.SceneState` that is drawn, `manager` the
    `SceneManager` it comes from, `cameras` the cameras by name. `object(id)` is the
    Blender object of one of the scene's by its ID: a mesh, or for an asset the empty
    its own objects are under. Everything has the custom properties `roadgen_id`,
    `roadgen_elements`, `roadgen_asset`, `roadgen_class`, `roadgen_class_id`,
    `roadgen_instance`, `roadgen_generation`, `roadgen_tile` and `roadgen_evidence`, and
    is in a collection for what it is, within one for its tile.

    Whenever Blender saves the file, whoever asked it to, what `open_scene` needs to take
    the scene up again is in it.
    """

    def __init__(self, bpy, manager=None):
        super().__init__(manager)
        self.bpy = bpy
        # By the object's ID: the names of its Blender object and of those under it.
        self._registry = {}
        # What drew it, and whether somebody may have changed it since.
        self._drawn_by, self._touched = _drawn_by(), False
        # Material names by key, and the models already read, by file and digest.
        self._materials = {}
        self._models = {}
        self._masks = {}
        # While a patch is applied.
        self._changes = None
        # The manager's, for a scene whose manager is in another process.
        self.settings = None
        _on_saving(bpy, self)

    @property
    def is_open(self):
        """Whether it is this scene that Blender has open."""
        return _live(self.bpy) is self

    # Keeping up with the map

    def _bring(self, patch):
        bpy = _bpy()
        self.numbers.give(patch.state)
        self._changes = changes = _Changes(bpy)
        before = dict(self._registry), dict(self._materials)
        try:
            patch = self._with_lost(patch)
            if patch.operations:
                self._change(patch)
        except BaseException as error:
            self._registry, self._materials = before
            self._undo(changes, error)
            raise
        finally:
            self._changes = None
        if patch.operations:
            changes.keep()
            self._sweep(patch.state)
        self.state = patch.state
        return patch

    def _undo(self, changes, error):
        try:
            changes.undo()
            # The models that were read for it have names too, which may be those of what
            # was put aside.
            self._sweep(self.state)
            changes.name_again()
        except Exception:
            changes.name_again()
            self._forget()
            raise BlenderError(
                "a patch failed and what was there could not be had back: the scene is "
                "empty, and the next update() draws all of it"
            ) from error

    def _obey(self, told, folder):
        """Does a patch that was made in another process, whose meshes are in a folder.
        One from nothing is of all there is, and whatever is there already is left."""
        before = told["before"]
        if before is not None and before != self.revision:
            raise StalePatch("the patch is from another revision than the worker's")
        state = _scene.SceneState.after(self.state, told, folder)
        if before is None:
            self._bring(_scene.ScenePatch.between(self.state, state))
        else:
            patch = (before, told["after"], told["operations"], state, self.state)
            self._bring(_scene.ScenePatch(*patch))

    def _change(self, patch):
        state = patch.state
        doing = {
            "CREATE_OBJECT": self._create,
            "UPDATE_MESH": self._remesh,
            "REPLACE_ASSET": self._create,
            "UPDATE_TRANSFORM": self._move,
            "UPDATE_SEMANTICS": self._relabel,
        }
        for name in patch.ids("DELETE_OBJECT"):
            self._delete(name)
        for operation in patch.operations:
            kind, name = operation["op"], operation["id"]
            if kind == "DELETE_OBJECT":
                continue
            if kind == "UPDATE_ENVIRONMENT":
                self._surround(_environment.Environment.from_dict(state.environment))
            elif operation.get("on") == "material":
                self._material(state, name, again=True)
            elif kind in ("UPDATE_TEXTURE", "UPDATE_MATERIAL"):
                self._wear(name, state)
            elif self._object(name) is None:
                self._create(name, state)
            else:
                doing[kind](name, state)

    def _with_lost(self, patch):
        """The patch, and to make again what somebody deleted."""
        named, objects = None, patch.state.objects
        again = []
        for name in self._lost():
            named = set(patch.ids()) if named is None else named
            if name in objects and name not in named:
                again.append({"op": "CREATE_OBJECT", "id": name, "mesh": objects[name]["mesh"]})
        if not again:
            return patch
        return _scene.ScenePatch(
            patch.before, patch.after, patch.operations + again, patch.state, patch.was
        )

    def _forget(self):
        """Has nothing of the scene in Blender."""
        self._changes = changes = _Changes(self.bpy)
        try:
            for name in list(self._registry):
                self._delete(name)
        finally:
            self._changes = None
        changes.keep()
        self._sweep(None)
        self.state = None

    def resync(self):
        """Makes every object of the scene anew, whatever became of it in Blender."""
        state = self.state
        self._forget()
        self._drawn_by, self._touched = _drawn_by(), False
        return self._bring(_scene.ScenePatch.between(None, state))

    def _lost(self):
        """The IDs of the objects that are no longer in Blender."""
        there = self._named("objects")
        lost = [
            name
            for name, held in self._registry.items()
            if held["object"] not in there or any(c not in there for c in held["children"])
        ]
        if not lost:
            return lost
        carrying = {}
        for thing in there.values():
            carrying.setdefault(thing.get("roadgen_id"), []).append(thing)
        return [name for name in lost if not self._found(name, carrying.get(name, ()))]

    def _found(self, name, mine):
        """Whether an object was only given another name, by those that carry its ID."""
        held = self._registry[name]
        tops = [thing for thing in mine if not thing.get("roadgen_part")]
        if len(tops) != 1 or len(mine) != 1 + len(held["children"]):
            return False
        children = [thing.name for thing in mine if thing is not tops[0]]
        self._registry[name] = {**held, "object": tops[0].name, "children": children}
        return True

    def _named(self, kind):
        """What Blender has of a kind, by name."""
        return getattr(self.bpy.data, kind) if self._changes is None else self._changes.named(kind)

    def _object(self, name):
        held = self._registry.get(name)
        return None if held is None else self._named("objects").get(held["object"])

    def object(self, name):
        """The Blender object of the scene's object `name`; an asset's ID, and its own,
        name the same."""
        thing = self._object(name)
        if thing is None:
            raise KeyError(name)
        return thing

    def _parts(self, name):
        held = self._registry[name]
        there = self._named("objects")
        things = [there.get(child) for child in held["children"]]
        return [thing for thing in things if thing is not None]

    # Its objects

    def _create(self, name, state):
        self._delete(name)
        changes, entry = self._changes, state.objects[name]
        held = {"object": None, "children": [], "materials": []}
        self._registry[name] = held
        if entry["mesh"] is None:
            thing = changes.new("objects", name, None)
            thing.empty_display_size = 0.5
            held["object"] = thing.name
            copies = {}
            # Those a model has within one another stay so; the rest are under ours.
            for part, parent in self._model(entry["asset"]):
                copy = changes.made("objects", part.copy())
                copy.use_fake_user = False
                copies[part.name] = copy
                copy.parent = copies.get(parent, thing)
                if parent is not None:
                    copy.matrix_parent_inverse = part.matrix_parent_inverse
                held["children"].append(copy.name)
            self._place(thing, entry["asset"])
        else:
            thing = changes.new("objects", name, changes.new("meshes", name))
            held["object"] = thing.name
            self._fill(thing, name, state)
        parts, folder = [thing, *self._parts(name)], self._collection(entry)
        self._label(name, parts, state)
        for part in parts:
            folder.objects.link(part)
        self._dress_asset(name, entry)

    def _delete(self, name):
        held = self._registry.pop(name, None)
        if held is None:
            return
        there, changes = self._named("objects"), self._changes
        for key in held["children"] + [held["object"]]:
            thing = there.get(key)
            if thing is None or thing.get("roadgen_id") != name:
                continue
            mesh = thing.data
            changes.put_aside("objects", thing)
            if held["children"] == [] and mesh is not None and mesh.users == 1:
                changes.put_aside("meshes", mesh)
        self._drop_materials(held)

    def _drop_materials(self, held):
        for key in held["materials"]:
            material = self._named("materials").get(key)
            if material is not None:
                self._changes.put_aside("materials", material)

    def _place(self, thing, asset):
        """The empty is the only place the placement is, so it is applied once."""
        thing.location = asset["position"]
        thing.rotation_mode = "QUATERNION"
        thing.rotation_quaternion = asset["orientation"]
        thing.scale = asset["scale"]

    def _move(self, name, state):
        entry = state.objects[name]
        if entry["mesh"] is None:
            thing = self._object(name)
            self._changes.back(self._place, thing, self.state.objects[name]["asset"])
            self._place(thing, entry["asset"])

    def _remesh(self, name, state):
        """Gives an object other mesh data, and what it had back if that fails."""
        thing, changes = self._object(name), self._changes
        changes.back(setattr, thing, "matrix_world", thing.matrix_world.copy())
        if thing.data.users == 1:
            changes.put_aside("meshes", thing.data)
        changes.set(thing, "data", changes.new("meshes", name))
        self._fill(thing, name, state)

    def _fill(self, thing, name, state):
        """Puts the mesh its entry has into an object's mesh data, which is empty."""
        import numpy

        entry = state.objects[name]
        arrays = state.arrays(name)
        triangles, mesh = arrays["triangles"], thing.data
        # About a corner of its own, in whole metres: a float holds a millimetre near its
        # origin and not kilometres from it.
        origin = [float(math.floor(value)) for value in entry["bounds"][0]]
        thing.matrix_world = _translation(origin)
        mesh.vertices.add(len(arrays["vertices"]))
        mesh.vertices.foreach_set("co", (arrays["vertices"] - origin).astype("f4").ravel())
        mesh.loops.add(triangles.size)
        mesh.loops.foreach_set("vertex_index", triangles.astype("i4").ravel())
        mesh.polygons.add(len(triangles))
        mesh.polygons.foreach_set("loop_start", numpy.arange(0, triangles.size, 3, dtype="i4"))
        layer = mesh.uv_layers.new(name="UVMap")
        layer.data.foreach_set("uv", arrays["uvs"][triangles.ravel()].astype("f4").ravel())
        # Which of the entry's own elements, from one: 0 is none of them.
        _write_elements(mesh, (arrays["elements"] + 1).astype("f4"))
        self._slots(mesh, entry, arrays, state)
        mesh.update()
        mesh.validate()
        if len(mesh.vertices) == len(arrays["normals"]):
            normals = arrays["normals"].astype("f4")
            mesh.normals_split_custom_set_from_vertices(normals)

    def _slots(self, mesh, entry, arrays, state):
        """The mesh's materials, and after them those of the elements that have their
        own, with every triangle's index."""
        import numpy

        for key in entry["materials"]:
            mesh.materials.append(self._material(state, key))
        slots = arrays["materials"].astype("i4")
        count = len(entry["materials"])
        for element, keys in entry.get("own", {}).items():
            owner = entry["elements"].index(element)
            for slot, key in enumerate(keys):
                own = (arrays["elements"] == owner) & (arrays["materials"] == slot)
                if own.any():
                    slots[own] = count
                    count += 1
                    mesh.materials.append(self._material(state, key))
        mesh.polygons.foreach_set("material_index", numpy.ascontiguousarray(slots))

    def _wear(self, name, state):
        import numpy

        entry = state.objects[name]
        if entry["mesh"] is None:
            self._dress_asset(name, entry)
            return
        mesh = self._object(name).data
        arrays = state.arrays(name)
        if len(mesh.polygons) != len(arrays["triangles"]):
            self._remesh(name, state)
            return
        worn = numpy.empty(len(mesh.polygons), "i4")
        mesh.polygons.foreach_get("material_index", worn)
        self._changes.back(self._wear_again, mesh, list(mesh.materials), worn)
        mesh.materials.clear()
        self._slots(mesh, entry, arrays, state)
        mesh.update()

    def _wear_again(self, mesh, materials, slots):
        mesh.materials.clear()
        for material in materials:
            mesh.materials.append(material)
        mesh.polygons.foreach_set("material_index", slots)
        mesh.update()

    def _relabel(self, name, state):
        """Says on an object, and what is under it, what it is, and has it where that is
        kept."""
        folder, parts = self._collection(state.objects[name]), [self._object(name)]
        parts += self._parts(name)
        self._changes.back(self._label, name, parts, self.state)
        self._label(name, parts, state)
        for part in parts:
            for other in list(part.users_collection):
                if other != folder and other.get("roadgen_collection"):
                    self._changes.back(other.objects.link, part)
                    other.objects.unlink(part)
            if part.name not in folder.objects:
                self._changes.back(folder.objects.unlink, part)
                folder.objects.link(part)

    def _label(self, name, parts, state):
        entry, number = state.objects[name], self.numbers.objects[name]["number"]
        elements = json.dumps(entry["elements"])
        for part in parts:
            part["roadgen_id"] = name
            part["roadgen_part"] = part is not parts[0]
            part["roadgen_elements"] = elements
            part["roadgen_class"] = entry["class"]
            part["roadgen_class_id"] = entry["class_id"]
            part["roadgen_instance"] = number
            part["roadgen_generation"] = entry["generation"]
            part["roadgen_asset"] = entry.get("asset", {}).get("id", entry.get("join_of", ""))
            part["roadgen_evidence"] = entry.get("evidence", {}).get("kind", "")
            part["roadgen_tile"] = "" if entry["tile"] is None else "%d_%d" % tuple(entry["tile"])
            part.pass_index = number % 32768
            # What the shader of the masks reads.
            part.color = (float(number), 0.0, 0.0, 1.0)

    def _collection(self, entry):
        kind = _KINDS.get(entry["class"], "Furniture")
        if entry["generation"] == "external":
            kind = "Assets"
        elif entry["generation"] == "join":
            kind = "Joins"
        parent, name = self._folder(ROOT, None), "%s %s" % (ROOT, kind)
        if entry["tile"] is not None:
            tile = "%s Tile %d_%d" % (ROOT, *entry["tile"])
            parent, name = self._folder(tile, parent), "%s %s" % (tile, kind)
        return self._folder(name, parent)

    def _folder(self, name, parent):
        bpy = self.bpy
        found = self._named("collections").get(name)
        if found is None or not found.get("roadgen_collection"):
            found = bpy.data.collections.new(name)
            if self._changes is not None:
                self._changes.note("collections", found)
            found["roadgen_collection"] = True
            (parent or bpy.context.scene.collection).children.link(found)
        return found

    def _model(self, asset):
        """The objects of a model's file, each with the name of the one it is under:
        read once, and in no collection, to be copied for every asset of the file. A
        copy has an object's own place and shares everything else."""
        key = _model_key(asset)
        held = self._models.get(key)
        if held is not None:
            try:
                return [(self._named("objects")[name], parent) for name, parent in held["parts"]]
            except KeyError:  # purged
                pass
        bpy = self.bpy
        kinds = ("objects", "meshes", "materials", "images")
        made = {kind: set(getattr(bpy.data, kind)) for kind in kinds}
        fresh = lambda kind: [i for i in getattr(bpy.data, kind) if i not in made[kind]]  # noqa: E731, E501
        parts = []
        # In a scene with nothing in it: an importer goes over all that is in the one
        # it is run in, and has Blender work it out again.
        aside = bpy.data.scenes.new("RoadGen Import")
        try:
            with bpy.context.temp_override(
                scene=aside, view_layer=aside.view_layers[0], collection=aside.collection
            ):
                found = _import(bpy, asset["file"])
            for thing in found:
                for collection in list(thing.users_collection):
                    collection.objects.unlink(thing)
                parts.append(thing)
        except BaseException:
            bpy.data.batch_remove(fresh("objects"))
            for kind in kinds[1:]:
                _remove_unused(bpy, fresh(kind))
            raise
        finally:
            bpy.data.scenes.remove(aside)
        for image in fresh("images"):
            self._share(image, asset.get("texture_size"))
        named = {item.name: item for item in fresh("materials")}
        for name, item in named.items():
            # A number after it is Blender's, for another file's of that name.
            plain = re.sub(r"\.\d{3,}$", "", name)
            plain = name if plain in named else plain
            item["roadgen_name"] = "model/%s/%s" % (asset["sha256"], plain)
        if asset.get("parts"):
            self._mark(parts, asset["parts"])
        # Parents before what is under them.
        depth = {thing.name: 0 for thing in parts}
        for thing in parts:
            up = thing.parent
            while up is not None:
                depth[thing.name] += 1
                up = up.parent
        parts.sort(key=lambda thing: depth[thing.name])
        held = {"parts": [], "data": []}
        for thing in parts:
            thing["roadgen_model"] = asset["file"]
            # A `.blend` has only what something uses, or is said to.
            thing.use_fake_user = True
            parent = thing.parent.name if thing.parent is not None else None
            held["parts"].append((thing.name, parent))
        for kind in kinds:
            new = fresh(kind)
            if kind != "objects":
                held["data"].append((kind, [item.name for item in new]))
            for item in new if self._changes is not None else ():
                self._changes.note(kind, item)
        self._models[key] = held
        return [(bpy.data.objects[name], parent) for name, parent in held["parts"]]

    @staticmethod
    def _mark(things, parts):
        """Says of every face of a model's which of the asset's elements it is of: by its
        material or else the nearest object it is under that is one of the `parts`."""
        import numpy

        def of(kind, name):
            # One that was there already has a number after it.
            plain = re.sub(r"\.\d{3,}$", "", name)
            return parts.get("%s:%s" % (kind, name)) or parts.get("%s:%s" % (kind, plain))

        # A mesh that several objects have is another for each that is of another element.
        copies = {}
        for thing in things:
            if thing.type != "MESH":
                continue
            mesh, up, under = thing.data, thing, None
            while up is not None and under is None:
                up, under = up.parent, of("node", up.name)
            worn = [of("material", m.name) if m else None for m in mesh.materials] or [None]
            table = numpy.array([number or under or 0 for number in worn], "f4")
            held = copies.setdefault(mesh.name, {})
            words = table.tobytes()
            if words in held:
                thing.data = held[words]
                continue
            if held:
                mesh = thing.data = mesh.copy()
            held[words] = mesh
            slots = numpy.empty(len(mesh.polygons), "i4")
            mesh.polygons.foreach_get("material_index", slots)
            _write_elements(mesh, table[numpy.minimum(slots, len(table) - 1)])

    def _share(self, image, most):
        """Has a model's picture be the one that is there already, if another model has the
        same: its other levels do. Otherwise it is there from now on, no larger than `most`."""
        data = image.packed_file.data if image.packed_file else None
        file = self.bpy.path.abspath(image.filepath)
        if data is None and os.path.isfile(file):
            with open(file, "rb") as held:
                data = held.read()
        if data is None:
            return
        words = hashlib.sha256(data).hexdigest(), image.colorspace_settings.name, image.alpha_mode
        key = "%s %s %s %s" % (*words, most)
        for held in self.bpy.data.images:
            if held.get("roadgen_picture") == key:
                image.user_remap(held)
                self.bpy.data.images.remove(image)
                return
        image["roadgen_picture"] = key
        if most is not None:
            _shrink(image, most)

    # What they are made of

    def _material(self, state, key, again=False):
        """The Blender material of one of the state's, by its key."""
        material = self._named("materials").get(self._materials.get(key, ""))
        if material is None:
            if again:  # nothing wears it yet
                return None
            material = self._changes.new("materials", key)
            material["roadgen_material"] = key
            self._materials[key] = material.name
        elif not again:
            return material
        else:
            self._changes.back(self._shade, material, self.state.materials[key])
        self._shade(material, state.materials[key])
        return material

    def _shade(self, material, look):
        """Makes a material what `look` says, from nothing."""
        material.use_nodes = True
        tree = material.node_tree
        tree.nodes.clear()
        surface = tree.nodes.new("ShaderNodeBsdfPrincipled")
        output = tree.nodes.new("ShaderNodeOutputMaterial")
        tree.links.new(surface.outputs[0], output.inputs["Surface"])
        surface.inputs["Base Color"].default_value = (*look["color"], 1.0)
        surface.inputs["Roughness"].default_value = look["roughness"]
        surface.inputs["Metallic"].default_value = look["metallic"]
        material.diffuse_color = (*look["color"], 1.0)
        self._pictures(tree, surface, look["images"], look["uv_scale"])
        for overlay in look["overlays"]:
            self._lay(tree, surface, overlay)

    def _picture(self, tree, picture, kind):
        node = tree.nodes.new("ShaderNodeTexImage")
        images = self.bpy.data.images
        data = kind not in _scene._LIGHT
        key = "%s %s" % (picture["sha256"], "data" if data else "color")
        if "limit" in picture:
            key += " %d" % picture["limit"]
        held = next((image for image in images if image.get("roadgen_image") == key), None)
        if held is None:
            held = images.load(picture["file"], check_existing=False)
            held["roadgen_image"] = key
            if data:
                held.colorspace_settings.name = "Non-Color"
                # Its numbers are what they are, whatever the alpha beside them.
                held.alpha_mode = "CHANNEL_PACKED"
            if "limit" in picture:
                _shrink(held, picture["limit"])
        node.image = held
        return node

    def _pictures(self, tree, surface, images, scale):
        link = tree.links.new
        vector = None
        if images and scale != 1.0:
            uv = tree.nodes.new("ShaderNodeUVMap")
            mapping = tree.nodes.new("ShaderNodeMapping")
            mapping.inputs["Scale"].default_value = (1.0 / scale, 1.0 / scale, 1.0)
            link(uv.outputs[0], mapping.inputs["Vector"])
            vector = mapping.outputs[0]
        for kind, picture in images.items():
            node = self._picture(tree, picture, kind)
            if vector is not None:
                link(vector, node.inputs["Vector"])
            if kind != "normal":
                link(node.outputs["Color"], surface.inputs[_SOCKETS[kind]])
            else:
                bump = tree.nodes.new("ShaderNodeNormalMap")
                link(node.outputs["Color"], bump.inputs["Color"])
                link(bump.outputs["Normal"], surface.inputs["Normal"])
            if kind == "emission":
                surface.inputs["Emission Strength"].default_value = 1.0

    def _lay(self, tree, surface, overlay):
        """Mixes pictures laid on the map from above, or from in front, into a material."""
        import mathutils

        link = tree.links.new

        def calculated(operation, first, second):
            node = tree.nodes.new("ShaderNodeMath")
            node.operation = operation
            link(first, node.inputs[0])
            if isinstance(second, float):
                node.inputs[1].default_value = second
            else:
                link(second, node.inputs[1])
            return node.outputs[0]

        turn = mathutils.Matrix(_frames.frame_of(overlay)).transposed().to_euler()
        place = tree.nodes.new("ShaderNodeNewGeometry")
        mapping = tree.nodes.new("ShaderNodeMapping")
        # As a texture is mapped: moved back, turned back and divided by the size.
        mapping.vector_type = "TEXTURE"
        at = overlay["position"]
        mapping.inputs["Location"].default_value = (*at[:2], at[2] if len(at) == 3 else 0.0)
        mapping.inputs["Rotation"].default_value = turn
        mapping.inputs["Scale"].default_value = (*overlay["size"], 1.0)
        middle = tree.nodes.new("ShaderNodeVectorMath")
        middle.inputs[1].default_value = (0.5, 0.5, 0.0)
        link(place.outputs["Position"], mapping.inputs["Vector"])
        link(mapping.outputs[0], middle.inputs[0])
        there = None
        if len(at) == 3:
            # On the front of the building and not its back, on the bridge and not under it.
            split = tree.nodes.new("ShaderNodeSeparateXYZ")
            link(mapping.outputs[0], split.inputs[0])
            off = calculated("ABSOLUTE", split.outputs["Z"], 0.0)
            there = calculated("LESS_THAN", off, overlay["reach"])
        for name, kind in _scene._PICTURES.items():
            if name not in overlay:
                continue
            node = self._picture(tree, overlay[name], kind)
            node.extension = "CLIP"
            link(middle.outputs[0], node.inputs["Vector"])
            share = calculated("MULTIPLY", node.outputs["Alpha"], overlay["opacity"])
            if there is not None:
                share = calculated("MULTIPLY", share, there)
            value = node.outputs["Color"]
            if kind == "normal":
                value = self._directions(tree, value, turn)
                if not surface.inputs["Normal"].is_linked:
                    link(place.outputs["Normal"], surface.inputs["Normal"])
            elif kind == "emission":
                surface.inputs["Emission Strength"].default_value = 1.0
                if not surface.inputs[_SOCKETS[kind]].is_linked:
                    surface.inputs[_SOCKETS[kind]].default_value = (0.0, 0.0, 0.0, 1.0)
            self._mix(tree, surface.inputs[_SOCKETS[kind]], value, share)
            if kind == "color" and overlay["roughness"] is not None:
                wet = [overlay["roughness"]] * 3 + [1.0]
                self._mix(tree, surface.inputs["Roughness"], wet, share)

    def _directions(self, tree, color, turn):
        """The directions a picture has as colours, turned from its frame to the map."""
        spread = tree.nodes.new("ShaderNodeVectorMath")
        spread.operation = "MULTIPLY_ADD"
        spread.inputs[1].default_value = (2.0, 2.0, 2.0)
        spread.inputs[2].default_value = (-1.0, -1.0, -1.0)
        turned = tree.nodes.new("ShaderNodeMapping")
        turned.vector_type = "VECTOR"
        turned.inputs["Rotation"].default_value = turn
        tree.links.new(color, spread.inputs[0])
        tree.links.new(spread.outputs[0], turned.inputs["Vector"])
        return turned.outputs[0]

    def _mix(self, tree, socket, other, share):
        """What goes into `socket` mixed with `other`, a socket or a value."""
        mix = tree.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        # Of the node's sockets, those for colours.
        first, second = (s for s in mix.inputs if s.type == "RGBA")
        result = next(s for s in mix.outputs if s.type == "RGBA")
        if socket.is_linked:
            tree.links.new(socket.links[0].from_socket, first)
        elif socket.type == "RGBA":
            first.default_value = socket.default_value
        else:
            first.default_value = [socket.default_value] * 3 + [1.0]
        if isinstance(other, (list, tuple)):
            second.default_value = other
        else:
            tree.links.new(other, second)
        tree.links.new(share, mix.inputs[0])
        if socket.type == "VECTOR":
            # Between two directions is one that is shorter.
            whole = tree.nodes.new("ShaderNodeVectorMath")
            whole.operation = "NORMALIZE"
            tree.links.new(result, whole.inputs[0])
            result = whole.outputs[0]
        tree.links.new(result, socket)

    def _dress_asset(self, name, entry):
        """Another look for an asset, on its own objects: the mesh, and what it is made
        of anywhere else, are every asset's of the file."""
        held, look = self._registry[name], entry.get("look")
        if entry["mesh"] is not None:
            return
        for part in self._parts(name):
            for slot in part.material_slots:
                if slot.link == "OBJECT":
                    self._changes.back(self._put_on, part, slot.slot_index, slot.material)
                    self._put_on(part, slot.slot_index, None)
        self._drop_materials(held)
        held = self._registry[name] = {**held, "materials": []}
        if look is None:
            return
        copies = {}
        for part in self._parts(name):
            for slot in part.material_slots:
                worn = slot.material
                if worn is None:
                    continue
                if worn.name not in copies:
                    copy = copies[worn.name] = self._changes.made("materials", worn.copy())
                    held["materials"].append(copy.name)
                    self._repaint(copy, look)
                    plain = worn.get("roadgen_name", worn.name).split("/", 2)[-1]
                    copy["roadgen_name"] = "%s/%s" % (name, plain)
                self._changes.back(self._put_on, part, slot.slot_index, None)
                self._put_on(part, slot.slot_index, copies[worn.name])

    def _put_on(self, part, index, material):
        """Has a part wear a material of its own in a slot, or again its mesh's."""
        slot = part.material_slots[index]
        slot.link = "OBJECT"
        slot.material = material
        if material is None:
            slot.link = "DATA"

    def _repaint(self, material, look):
        tree = material.node_tree
        surface = next((n for n in tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if surface is None:
            return
        for name, socket in (
            ("color", "Base Color"),
            ("roughness", "Roughness"),
            ("metallic", "Metallic"),
        ):
            if name in look:
                for link in list(surface.inputs[socket].links):
                    tree.links.remove(link)
                value = (*look[name], 1.0) if name == "color" else look[name]
                surface.inputs[socket].default_value = value
        self._pictures(tree, surface, look["images"], look.get("uv_scale", 1.0))

    def _sweep(self, state):
        """Lets go of what nothing of the scene uses any more, all of a kind at once."""
        bpy = self.bpy

        def named(kind, names):
            return filter(None, map(getattr(bpy.data, kind).get, names))

        worn, files = set(), set()
        for entry in state.objects.values() if state is not None else ():
            worn.update(_scene._keys(entry))
            if "asset" in entry and entry["mesh"] is None:
                files.add(_model_key(entry["asset"]))
        gone = [self._materials.pop(key) for key in set(self._materials) - worn]
        _remove_unused(bpy, named("materials", gone))
        models = [self._models.pop(key) for key in set(self._models) - files]
        if models:
            parts = [name for held in models for name, _ in held["parts"]]
            bpy.data.batch_remove(list(named("objects", parts)))
            data = {}
            for held in models:
                for kind, names in held["data"]:
                    data.setdefault(kind, []).extend(names)
            # What wears a thing is before the thing.
            for kind, names in data.items():
                _remove_unused(bpy, named(kind, names))
        ours = "roadgen_image", "roadgen_picture"
        _remove_unused(bpy, [i for i in bpy.data.images if any(map(i.get, ours))])
        # A tile's folders, and then the tile's own that is empty for that.
        folders, empty = [c for c in bpy.data.collections if c.get("roadgen_collection")], set()
        for folder in sorted(folders, key=lambda c: -len(c.name)):
            if folder.name != ROOT and not folder.objects and empty.issuperset(folder.children):
                empty.add(folder)
        if empty:
            bpy.data.batch_remove(empty)

    # What is round it

    def _surround(self, environment):
        bpy, changes = self.bpy, self._changes
        scene = bpy.context.scene
        sun = self._named("objects").get("RoadGen Sun")
        if sun is not None:
            changes.back(self._shine, sun, self._environment() if self.state else environment)
        if environment.sun and sun is None:
            lamp = bpy.data.lights.new("RoadGen Sun", "SUN")
            sun = changes.new("objects", "RoadGen Sun", changes.made("lights", lamp))
            self._folder("RoadGen Environment", self._folder(ROOT, None)).objects.link(sun)
        elif not environment.sun and sun is not None:
            changes.put_aside("lights", sun.data)
            changes.put_aside("objects", sun)
        if environment.sun:
            self._shine(sun, environment)
        self._develop(environment, changes.set)

        old = scene.world
        if old is not None and old.get("roadgen_world"):
            changes.put_aside("worlds", old)
        if isinstance(environment.skybox, str) and environment.skybox.lower().endswith(".blend"):
            with bpy.data.libraries.load(environment.skybox) as (source, target):
                target.worlds = source.worlds[:1]
            if not target.worlds:
                raise BlenderError("there is no world in %s" % environment.skybox)
            world = changes.made("worlds", target.worlds[0])
        else:
            world = changes.new("worlds", "RoadGen Sky")
            self._draw_sky(world, environment)
        world["roadgen_world"] = True
        changes.set(scene, "world", world)
        world.name = "RoadGen Sky"

    def _develop(self, environment, change=setattr):
        """How light becomes a picture."""
        view = self.bpy.context.scene.view_settings
        change(view, "view_transform", environment.view_transform)
        change(view, "exposure", environment.exposure)
        change(view, "gamma", environment.gamma)
        change(view, "use_white_balance", environment.white_balance_k != 6500.0)
        change(view, "white_balance_temperature", environment.white_balance_k)

    def _shine(self, sun, environment):
        from mathutils import Vector

        sun.data.energy = environment.sun_strength
        sun.data.color = environment.sun_light()
        sun.data.angle = math.radians(environment.sun_angle_deg)
        # A lamp shines along its -z.
        towards = Vector(environment.sun_direction())
        sun.rotation_mode = "QUATERNION"
        sun.rotation_quaternion = towards.to_track_quat("Z", "Y")

    def _draw_sky(self, world, environment):
        world.use_nodes = True
        tree = world.node_tree
        nodes, link = tree.nodes, tree.links.new
        nodes.clear()
        place = nodes.new("ShaderNodeTexCoord")

        def turned(by):
            turn = nodes.new("ShaderNodeMapping")
            # Turning the sky clockwise is looking it up anticlockwise.
            turn.inputs["Rotation"].default_value = (0, 0, math.radians(by))
            link(place.outputs["Generated"], turn.inputs["Vector"])
            return turn.outputs[0]

        def pictured(files, by):
            picture = nodes.new("ShaderNodeTexEnvironment")
            if isinstance(files, str):
                picture.image = self.bpy.data.images.load(files, check_existing=False)
            else:
                picture.image = self._panorama(files)
            picture.image["roadgen_image"] = "sky"
            link(turned(by), picture.inputs["Vector"])
            return picture.outputs["Color"]

        if environment.skybox is not None:
            color = pictured(environment.skybox, environment.rotation_deg)
        else:
            color = self._gradient(tree, turned(environment.rotation_deg), environment)
        light = color
        if environment.hdri is not None:
            by = environment.hdri_rotation_deg
            light = pictured(environment.hdri, environment.rotation_deg if by is None else by)
        # One strength for what a camera sees and one for what lights the scene.
        seen, lit = nodes.new("ShaderNodeBackground"), nodes.new("ShaderNodeBackground")
        seen.inputs["Strength"].default_value = environment.background_strength
        lit.inputs["Strength"].default_value = environment.ambient_strength
        path = nodes.new("ShaderNodeLightPath")
        mix = nodes.new("ShaderNodeMixShader")
        output = nodes.new("ShaderNodeOutputWorld")
        link(color, seen.inputs["Color"])
        link(light, lit.inputs["Color"])
        link(path.outputs["Is Camera Ray"], mix.inputs[0])
        link(lit.outputs[0], mix.inputs[1])
        link(seen.outputs[0], mix.inputs[2])
        link(mix.outputs[0], output.inputs["Surface"])

    def _gradient(self, tree, direction, environment):
        """The sky drawn here: from the horizon's colour to the zenith's, the ground's
        under it, and clouds as if on a sheet overhead."""
        nodes, link = tree.nodes, tree.links.new

        def math_node(operation, first, second=None, clamp=False):
            node = nodes.new("ShaderNodeMath")
            node.operation, node.use_clamp = operation, clamp
            for socket, value in zip(node.inputs, (first, second)):
                if value is None:
                    continue
                if isinstance(value, (int, float)):
                    socket.default_value = value
                else:
                    link(value, socket)
            return node.outputs[0]

        def mixed(share, first, second):
            node = nodes.new("ShaderNodeMix")
            node.data_type = "RGBA"
            sockets = [s for s in node.inputs if s.type == "RGBA"]
            link(share, node.inputs[0])
            for socket, value in zip(sockets, (first, second)):
                if isinstance(value, tuple):
                    socket.default_value = (*value, 1.0)
                else:
                    link(value, socket)
            return next(s for s in node.outputs if s.type == "RGBA")

        split = nodes.new("ShaderNodeSeparateXYZ")
        link(direction, split.inputs[0])
        up = split.outputs["Z"]
        height = math_node("POWER", math_node("MAXIMUM", up, 0.0), 0.5)
        color = mixed(height, environment.horizon, environment.zenith)
        if environment.cloudiness > 0.0:
            above = math_node("MAXIMUM", up, 0.02)
            sheet = nodes.new("ShaderNodeCombineXYZ")
            link(math_node("DIVIDE", split.outputs["X"], above), sheet.inputs["X"])
            link(math_node("DIVIDE", split.outputs["Y"], above), sheet.inputs["Y"])
            noise = nodes.new("ShaderNodeTexNoise")
            noise.inputs["Scale"].default_value = 0.8
            noise.inputs["Detail"].default_value = 6.0
            link(sheet.outputs[0], noise.inputs["Vector"])
            # Noise is nearly all from 0.3 to 0.7: what is over the threshold is cloud.
            threshold = 0.75 - 0.6 * environment.cloudiness
            value = math_node("SUBTRACT", noise.outputs[0], threshold)
            share = math_node("MULTIPLY", value, 6.0, clamp=True)
            bright = max(environment.horizon)
            grey = tuple(0.35 * part + 0.65 * bright for part in environment.horizon)
            color = mixed(share, color, grey)
        below = math_node("MULTIPLY", up, -40.0, clamp=True)
        return mixed(below, color, environment.ground)

    def _panorama(self, faces):
        """The six faces of a cube as one picture in the equirectangular projection."""
        import numpy

        images = self.bpy.data.images
        sides = []
        for face in faces:
            image = images.load(face, check_existing=False)
            width, height = image.size
            pixels = numpy.empty(width * height * image.channels, "f4")
            image.pixels.foreach_get(pixels)
            sides.append(pixels.reshape(height, width, -1)[::-1, :, :3])
            encoded = not image.is_float
            images.remove(image)
        # Blender runs the first row and the last together, so they are kept thin.
        rows = max(512, 2 * sides[0].shape[0])
        columns = 2 * rows
        # As Blender looks a direction up: the middle of the picture is +x of the world
        # turned to -y, and the picture runs clockwise seen from above.
        across = (numpy.arange(columns) + 0.5) / columns * 2 * math.pi - math.pi
        down = (numpy.arange(rows) + 0.5) / rows * math.pi
        x = numpy.sin(down)[:, None] * numpy.cos(across)[None, :]
        y = -numpy.sin(down)[:, None] * numpy.sin(across)[None, :]
        z = numpy.repeat(numpy.cos(down)[:, None], columns, axis=1)
        out = numpy.ones((rows, columns, 4), "f4")
        size = numpy.maximum(numpy.maximum(abs(x), abs(y)), abs(z))
        # Each face seen from inside, with up at the top; the top and bottom have north
        # at the top and at the bottom.
        for side, (on, right, high) in zip(
            sides, ((x, -y, z), (-x, y, z), (y, x, z), (-y, -x, z), (z, x, -y), (-z, x, y))
        ):
            mine = (on >= size - 1e-12) & (on > 0)
            u = (right[mine] / on[mine] + 1) / 2 * side.shape[1]
            v = (1 - high[mine] / on[mine]) / 2 * side.shape[0]
            columns_at = numpy.clip(u.astype(int), 0, side.shape[1] - 1)
            rows_at = numpy.clip(v.astype(int), 0, side.shape[0] - 1)
            out[mine, :3] = side[rows_at, columns_at]
        image = images.new("RoadGen Cube", columns, rows, float_buffer=True)
        if encoded:
            out[..., :3] = _scene._linear(out[..., :3])
        image.pixels.foreach_set(out[::-1].ravel())
        image.pack()
        return image

    # Looking at it

    def set_camera(self, name="camera", intrinsics=None, extrinsics=None, size=None, camera=None):
        """A camera to render from, by name, in place of one of the same name.
        `intrinsics` is the matrix `[[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`; `extrinsics`
        the pose of the camera on the map, a `roadgen.frames.Transform` or a 4x4 matrix
        that takes the camera's frame — x right, y down, z forward — to the map's;
        `size` the picture's width and height. Or `camera`, a `roadgen.frames.Camera` or
        a `bev_camera`. Returns the Blender object."""
        camera = _as_camera(name, intrinsics, extrinsics, size, camera)
        self.remove_camera(name)
        self.cameras[name] = camera
        thing = self._add_camera(camera)
        thing["roadgen_camera"] = json.dumps(camera)
        if self.bpy.context.scene.camera is None:
            self.bpy.context.scene.camera = thing
        return thing

    def remove_camera(self, name):
        if self.cameras.pop(name, None) is not None:
            for thing in list(self.bpy.data.objects):
                if thing.type == "CAMERA" and thing.get("roadgen_camera"):
                    if json.loads(thing["roadgen_camera"])["name"] == name:
                        self.bpy.data.cameras.remove(thing.data)

    def _add_camera(self, camera):
        from mathutils import Matrix, Quaternion

        bpy = self.bpy
        data = bpy.data.cameras.new(camera["name"])
        thing = bpy.data.objects.new(camera["name"], data)
        self._folder("RoadGen Cameras", self._folder(ROOT, None)).objects.link(thing)
        # From x right, y down, z forward to Blender's x right, y up, z backward.
        turn = Matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))
        rotation = Quaternion(camera["orientation"]).to_matrix() @ turn
        thing.matrix_world = Matrix.Translation(camera["position"]) @ rotation.to_4x4()
        data.clip_start = camera.get("near", 0.05)
        data.clip_end = camera.get("far", 5000.0)
        data.sensor_fit = "HORIZONTAL"
        width, height = camera["width"], camera["height"]
        if "metres_per_pixel" in camera:
            data.type = "ORTHO"
            data.ortho_scale = camera["metres_per_pixel"] * width
        else:
            data.sensor_width = 36.0
            data.lens = camera["fx"] * data.sensor_width / width
            # The picture's middle is half a pixel past the middle pixel's number.
            data.shift_x = ((width - 1) / 2.0 - camera["cx"]) / width
            data.shift_y = (camera["cy"] - (height - 1) / 2.0) / width
            data.shift_y *= camera["fx"] / camera["fy"]
        return thing

    @contextlib.contextmanager
    def _aimed(self, camera, window=None):
        """Has Blender look through a camera meanwhile, which has no lens."""
        thing = self._aim(camera, window)
        try:
            yield
        finally:
            self.bpy.data.cameras.remove(thing.data)

    def _aim(self, camera, window=None):
        thing = self._add_camera(camera)
        settings = self.bpy.context.scene.render
        self.bpy.context.scene.camera = thing
        settings.resolution_x, settings.resolution_y = camera["width"], camera["height"]
        settings.resolution_percentage = 100
        # Pixels that are not square: Blender has it as their shape, and takes no
        # number below one.
        aspect = camera["fx"] / camera["fy"] if "fx" in camera else 1.0
        settings.pixel_aspect_x = 1.0 if aspect >= 1.0 else 1.0 / aspect
        settings.pixel_aspect_y = aspect if aspect >= 1.0 else 1.0
        settings.use_border, settings.use_crop_to_border = window is not None, False
        left, top, right, bottom = window or (0, 0, camera["width"], camera["height"])
        settings.border_min_x = left / camera["width"]
        settings.border_max_x = right / camera["width"]
        settings.border_min_y = 1.0 - bottom / camera["height"]
        settings.border_max_y = 1.0 - top / camera["height"]
        return thing

    def _about(self):
        kinds = ("MESH", "CURVE", "SURFACE", "META", "FONT", "VOLUME", "POINTCLOUD", "LIGHT")
        others = any(
            thing.type in kinds
            and not thing.hide_render
            and "roadgen_id" not in thing
            and not any(held.get("roadgen_collection") for held in thing.users_collection)
            for thing in self.bpy.context.scene.objects
        )
        # With a window there is somebody who may do anything to it.
        self._touched = self._touched or not self.bpy.app.background
        return {
            "blender": self.bpy.app.version_string,
            "drawn_by": self._drawn_by,
            "touched": others or self._touched,
        }

    def _draw(self, out, cameras, passes, settings, windows=None):
        bpy = _bpy()
        environment = self._environment()
        scene = bpy.context.scene
        scene.render.engine = "CYCLES"
        scene.cycles.device = _device(bpy, settings["gpu"])
        scene.cycles.seed = settings["seed"]
        scene.cycles.max_bounces = settings["bounces"]
        # What is built once for one picture is there for the next.
        several = len(cameras) > 1 or any(map(_lens.is_distorted, cameras))
        scene.render.use_persistent_data = several
        color = {key: settings[key] for key in ("samples", "denoise", "engine")}
        before = scene.camera
        hidden = self._hide_outside(settings["region"])
        try:
            for camera in cameras:
                window = (windows or {}).get(camera["name"])
                self._render(camera, out, passes, environment, color, window)
        finally:
            scene.camera = before
            for thing in hidden:
                thing.hide_render = False

    def _hide_outside(self, region):
        if region is None:
            return []
        hidden = []
        for name in self._registry:
            if _scene._touches(self.state.objects[name]["bounds"], region):
                continue
            for thing in [self._object(name), *self._parts(name)]:
                if thing is not None and not thing.hide_render:
                    thing.hide_render = True
                    hidden.append(thing)
        return hidden

    def _render(self, camera, out, passes, environment, color, window=None):
        import numpy

        def at(kind):
            return os.path.join(out, _scene.picture_file(camera, kind))

        def into(before, array):
            """The window of a picture, in the one that was there."""
            if window is None:
                return array
            left, top, right, bottom = window
            whole = before.copy()
            whole[top:bottom, left:right] = array[top:bottom, left:right]
            return whole

        def save(kind, array):
            before = numpy.load(at(kind)) if window is not None else None
            numpy.save(at(kind), numpy.ascontiguousarray(into(before, array)))

        thick = "rgb" in passes and environment.fog_density > 0.0
        foggy = thick and environment.fog == "depth"
        if foggy or _lens.is_distorted(camera) or set(passes) & _NUMBERED:
            rays = _lens.rays(camera)
        if foggy or set(passes) & _NUMBERED:
            instance, element, far = self._numbers(camera, window, rays)
        if "rgb" in passes:
            path = at("rgb")
            before = self._pixels(path)[..., :3] if window is not None else None
            bent = _lens.is_distorted(camera)
            done = not (foggy or bent or window is not None)
            misted = self._misted(camera, environment) if thick and not foggy else None
            with misted or contextlib.nullcontext():
                pixels = self._colors(
                    camera, window, path, {**color, "environment": environment}, not done
                )
            if foggy:
                left = numpy.exp(-environment.fog_density * far)[..., None]
                light = _scene._linear(pixels) * left + environment.fog_color * (1.0 - left)
                pixels = _scene._encoded(light)
            if bent:
                # What the lens does not see is not even fog.
                pixels = numpy.where(numpy.isfinite(rays[..., 2:]), pixels, 0.0)
            if not done:
                _write_png(path, numpy.rint(into(before, pixels) * 255.0))
        if "normal" in passes:
            normal = self._looked(camera, window, "normal")[..., :3] * 2.0 - 1.0
            length = numpy.linalg.norm(normal, axis=2, keepdims=True)
            # Nothing there is black: not half way between one direction and another.
            there = (length < 1.5) & (length > 0.5)
            normal = numpy.where(there, normal / numpy.maximum(length, 1e-9), 0.0)
            save("normal", normal.astype("f4"))
        if "albedo" in passes:
            save("albedo", self._looked(camera, window, "albedo")[..., :3].astype("f4"))
        if {"roughness", "material"} & set(passes):
            made = self._looked(camera, window, "surface")
            if "roughness" in passes:
                save("roughness", made[..., 0].astype("f4"))
            if "material" in passes:
                save("material", numpy.rint(made[..., 1]).astype("i4"))
        if not set(passes) & _NUMBERED:
            return

        arrays = {"instance": instance}
        if "depth" in passes:
            arrays["depth"] = numpy.where(instance == 0, numpy.inf, far * rays[..., 2]).astype("f4")
        # Of each object by its number, and of each of its own elements after another.
        known, size = self.numbers, int(instance.max()) + 1
        seen, there, names = set(numpy.unique(instance).tolist()), {}, {}
        for name, entry in self.state.objects.items():
            number = known.objects[name]["number"]
            if number in seen:
                there[number], names[number] = entry, name
        if "semantic" in passes:
            classes = numpy.zeros(size, "u1")
            classes[0] = _scene.SKY_CLASS[1]
            for number, entry in there.items():
                classes[number] = entry["class_id"]
            arrays["semantic"] = numpy.where(numpy.isfinite(rays[..., 2]), classes[instance], 0)
        if "asset" in passes:
            files = numpy.zeros(size, "i4")
            for number, entry in there.items():
                if entry["mesh"] is None:
                    files[number] = known.assets[entry["asset"]["sha256"]]
            arrays["asset"] = files[instance]
        if "element" in passes:
            # An object's own numbers, one after another's, to the scene's.
            starts, table = numpy.zeros(size, "i8"), [0]
            for number, entry in there.items():
                own = [known.elements[element] for element in entry["elements"]]
                starts[number] = len(table)
                # An asset's triangles do not say whose they are; of one thing, its.
                table.append(own[0] if entry["mesh"] is None and len(own) == 1 else 0)
                table.extend(own)
            arrays["element"] = numpy.array(table, "i4")[starts[instance] + element]
        if {"position", "object_position", "flow"} & set(passes):
            arrays.update(self._places(camera, rays, instance, far, names, passes))
        for kind, array in arrays.items():
            if kind not in passes:
                continue
            if kind == "semantic":
                if window is not None:
                    before = numpy.rint(self._pixels(at(kind))[..., 0] * 255.0)
                    array = into(before, array)
                _write_png(at(kind), array)
            else:
                save(kind, array)

    def _looked(self, camera, window, kind):
        """`_exact` through a camera, with its lens if it has one."""
        with self._bare(kind) if kind in _BARE else contextlib.nullcontext():
            return self._through(camera, window, kind)

    def _through(self, camera, window, kind):
        import numpy

        if not _lens.is_distorted(camera):
            with self._aimed(camera, window):
                return self._exact(kind)
        out = numpy.zeros((camera["height"], camera["width"], 3))
        for face in _lens.faces(camera, finer=2.0):
            with self._aimed(face.camera):
                values = _lens.nearest(self._exact(kind)[..., :3], face.at)
            if kind == "numbers":
                # How far it is, which is the same for a camera that looks elsewhere.
                at = numpy.floor(face.at + 0.5) - [face.camera["cx"], face.camera["cy"]]
                values[:, 2] *= numpy.sqrt(1.0 + (at**2).sum(axis=1) / face.camera["fx"] ** 2)
            out[face.where] = values
        return out

    def _numbers(self, camera, window, rays):
        """Of each pixel the number of its object, that of the element within it, and how
        far away it is, which for the sky is infinite."""
        import numpy

        numbers = self._looked(camera, window, "numbers")
        instance, element = (numpy.rint(numbers[..., n]).astype("i4") for n in (0, 1))
        far = numbers[..., 2].astype("f8")
        if not _lens.is_distorted(camera):
            far /= rays[..., 2]
        return instance, element, numpy.where(instance == 0, numpy.inf, far)

    def _colors(self, camera, window, path, color, read):
        """The colours through a camera, with its lens if it has one, as a picture has them.
        Without one they are at `path` as well, and not `read` again unless that is asked."""
        import numpy

        if not _lens.is_distorted(camera):
            with self._aimed(camera, window):
                self._render_color(path, **color)
            return self._pixels(path)[..., :3] if read else None
        out = numpy.zeros((camera["height"], camera["width"], 3))
        with tempfile.TemporaryDirectory() as scratch:
            part = os.path.join(scratch, "part.png")
            for face in _lens.faces(camera):
                with self._aimed(face.camera):
                    self._render_color(part, **color)
                out[face.where] = _lens.mixed(self._pixels(part)[..., :3], face.at)
        return out

    def _places(self, camera, rays, instance, far, names, passes):
        """Where on the map, and on its own object, each pixel is; and how far from it in
        the picture of the camera that comes after this."""
        import numpy

        def turned(held):
            pose = _frames.Transform(held["position"], held["orientation"])
            return numpy.array(pose.rotation()), numpy.array(pose.position)

        rotation, at = turned(camera)
        rows, columns = numpy.indices(instance.shape)
        towards = rays @ rotation.T
        seen = instance > 0
        place = numpy.full((*instance.shape, 3), numpy.nan)
        place[seen] = towards[seen] * far[seen][:, None] + at
        if "metres_per_pixel" in camera:
            # Every pixel looks from a place of its own.
            size = camera["metres_per_pixel"]
            across = (columns - (camera["width"] - 1) / 2.0) * size
            down = (rows - (camera["height"] - 1) / 2.0) * size
            place += numpy.stack([across, down, numpy.zeros(across.shape)], -1) @ rotation.T
        out = {"position": place}
        if "object_position" in passes:
            own = numpy.full((instance.size, 3), numpy.nan, "f4")
            order = instance.argsort(axis=None, kind="stable")
            numbers, first = numpy.unique(instance.flat[order], return_index=True)
            for number, mine in zip(numbers.tolist(), numpy.split(order, first[1:])):
                if number in names:
                    back = numpy.array(self._object(names[number]).matrix_world.inverted())
                    own[mine] = place.reshape(-1, 3)[mine] @ back[:3, :3].T + back[:3, 3]
            out["object_position"] = own.reshape(place.shape)
        if "flow" in passes:
            moved, following = numpy.full((*instance.shape, 2), numpy.nan), camera.get("flow_to")
            if following is not None:
                rotation, at = turned(following)
                points = numpy.where(seen[..., None], place - at, towards) @ rotation
                if "metres_per_pixel" in following:
                    points[~seen] = numpy.nan  # the sky is nowhere to it
                moved = _lens.pixels(following, points) - numpy.stack([columns, rows], axis=-1)
            out["flow"] = moved.astype("f4")
        return out

    @contextlib.contextmanager
    def _misted(self, camera, environment):
        """Has the air round a camera be fog, meanwhile: a box of it, since a sun that is
        infinitely far away would not come through a whole world of it. It goes as far as
        anything could be seen in it, to where a three-thousandth of the light is left."""
        bpy = self.bpy
        bounds = [entry["bounds"][0][2] for entry in self.state.objects.values()]
        low = min(bounds, default=0.0) - 1.0
        reach = 8.0 / environment.fog_density
        if "metres_per_pixel" in camera:
            reach += math.hypot(camera["width"], camera["height"]) * camera["metres_per_pixel"] / 2
        else:
            # From over it one sees farther before there is any.
            reach += 10.0 * max(0.0, camera["position"][2] - low - environment.fog_height)
            reach = min(reach, camera.get("far", 5000.0))
        x, y = camera["position"][:2]
        corners = [
            (x + reach * i, y + reach * j, low + (environment.fog_height + 1.0) * k)
            for k in (0, 1)
            for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
        sides = [
            (3, 2, 1, 0),
            (4, 5, 6, 7),
            *((n, (n + 1) % 4, (n + 1) % 4 + 4, n + 4) for n in range(4)),
        ]
        mesh = bpy.data.meshes.new("RoadGen Fog")
        material = bpy.data.materials.new("RoadGen Fog")
        thing = bpy.data.objects.new("RoadGen Fog", mesh)
        cycles, bounces = bpy.context.scene.cycles, bpy.context.scene.cycles.volume_bounces
        try:
            mesh.from_pydata(corners, [], sides)
            mesh.materials.append(material)
            tree = material.node_tree
            tree.nodes.clear()
            fog = tree.nodes.new("ShaderNodeVolumePrincipled")
            fog.inputs["Color"].default_value = (*environment.fog_color, 1.0)
            fog.inputs["Density"].default_value = environment.fog_density
            fog.inputs["Anisotropy"].default_value = environment.fog_anisotropy
            output = tree.nodes.new("ShaderNodeOutputMaterial")
            tree.links.new(fog.outputs[0], output.inputs["Volume"])
            bpy.context.scene.collection.objects.link(thing)
            cycles.volume_bounces = 4
            yield
        finally:
            cycles.volume_bounces = bounces
            bpy.data.objects.remove(thing)
            bpy.data.meshes.remove(mesh)
            bpy.data.materials.remove(material)

    def _render_color(self, path, samples, denoise, engine, environment):
        scene = self.bpy.context.scene
        scene.view_layers[0].material_override = None
        scene.cycles.samples = samples
        scene.cycles.use_denoising = denoise
        scene.cycles.use_adaptive_sampling = False
        scene.cycles.pixel_filter_type = "BLACKMAN_HARRIS"
        scene.cycles.filter_width = 1.5
        self._develop(environment)
        scene.render.film_transparent = False
        settings = scene.render.image_settings
        settings.file_format = "PNG"
        settings.color_mode = "RGB"
        settings.color_depth = "8"
        scene.render.filepath = path
        if engine == "eevee":
            kinds = scene.render.bl_rna.properties["engine"].enum_items.keys()
            scene.render.engine = next((k for k in kinds if "EEVEE" in k), "BLENDER_EEVEE")
            scene.eevee.taa_render_samples = samples
        try:
            with self._apart():
                self.bpy.ops.render.render(write_still=True)
        finally:
            scene.render.engine = "CYCLES"

    @contextlib.contextmanager
    def _apart(self):
        """Has the road surfaces a little apart meanwhile. The ways through a junction lie
        over each other at one height, and what is exactly in one plane is drawn black:
        each is up to 4 mm higher, by its name."""
        before = []
        try:
            for name in self._registry:
                if self.state.objects[name]["class"] == "road":
                    thing = self._object(name)
                    before.append((thing, thing.location.z))
                    thing.location.z += zlib.crc32(name.encode()) % 100 * 4e-5
            yield
        finally:
            for thing, height in before:
                thing.location.z = height
            # So that whoever reads where they are next is told so.
            self.bpy.context.view_layer.update()

    def _pixels(self, path):
        """A picture's values as they are in the file, its first row the top one."""
        import numpy

        image = self.bpy.data.images.load(path, check_existing=False)
        image.colorspace_settings.name = "Non-Color"
        width, height = image.size
        pixels = numpy.empty(width * height * image.channels, "f4")
        image.pixels.foreach_get(pixels)
        pixels = pixels.reshape(height, width, -1)[::-1].copy()
        self.bpy.data.images.remove(image)
        return pixels

    def _exact(self, kind):
        """One picture whose red, green and blue are numbers of what is at the very
        middle of each pixel: with one sample, so that no pixel is a mixture of two
        things, and no light, so that it is exact."""
        scene = self.bpy.context.scene
        layer, world = scene.view_layers[0], scene.world
        layer.material_override = None if kind in _BARE else self._mask(kind)
        scene.world = None
        scene.cycles.samples = 1
        scene.cycles.use_denoising = False
        scene.cycles.use_adaptive_sampling = False
        scene.cycles.pixel_filter_type = "BOX"
        scene.cycles.filter_width = 0.01
        scene.render.film_transparent = False
        settings = scene.render.image_settings
        settings.file_format = "OPEN_EXR"
        settings.color_mode = "RGB"
        settings.color_depth = "32"
        try:
            with tempfile.TemporaryDirectory() as scratch:
                scene.render.filepath = os.path.join(scratch, "ids.exr")
                self.bpy.ops.render.render(write_still=True)
                return self._pixels(scene.render.filepath)
        finally:
            layer.material_override = None
            scene.world = world

    @contextlib.contextmanager
    def _bare(self, kind):
        """Has every material show, meanwhile and in no light, the colour it has itself; or
        for `surface` how rough it is and its number."""
        numbers, masks, undo = self.numbers.materials, set(self._masks.values()), []
        try:
            for material in sorted(self.bpy.data.materials, key=lambda held: held.name):
                tree = material.node_tree
                output = tree.get_output_node("CYCLES") if tree is not None else None
                if output is None or not material.users or material.name in masks:
                    continue
                name = material.get("roadgen_material") or material.get("roadgen_name")
                number = numbers.setdefault(name or material.name, len(numbers) + 1)
                nodes, link, socket = tree.nodes, tree.links.new, output.inputs["Surface"]
                was = socket.links[0].from_socket if socket.is_linked else None
                emission = nodes.new("ShaderNodeEmission")
                undo.append((tree, [emission], was, socket))
                surface = next((n for n in nodes if n.type == "BSDF_PRINCIPLED"), None)
                into, value = emission.inputs["Color"], material.diffuse_color
                name = "Base Color"
                if kind == "surface":
                    join = nodes.new("ShaderNodeCombineXYZ")
                    undo[-1][1].append(join)
                    join.inputs["Y"].default_value = number
                    link(join.outputs[0], into)
                    into, value, name = join.inputs["X"], material.roughness, "Roughness"
                if surface is None:
                    into.default_value = value
                elif surface.inputs[name].is_linked:
                    link(surface.inputs[name].links[0].from_socket, into)
                else:
                    into.default_value = surface.inputs[name].default_value
                link(emission.outputs[0], socket)
            yield
        finally:
            for tree, made, was, socket in undo:
                for node in made:
                    tree.nodes.remove(node)
                if was is not None:
                    tree.links.new(was, socket)

    def _mask(self, kind):
        """The material that shows, instead of what a thing looks like, its number, the
        number of the element within it and its depth; or its normal."""
        held = self.bpy.data.materials.get(self._masks.get(kind, ""))
        if held is not None:
            return held
        material = self.bpy.data.materials.new("RoadGen Mask " + kind)
        self._masks[kind] = material.name
        material.use_nodes = True
        tree = material.node_tree
        nodes, link = tree.nodes, tree.links.new
        nodes.clear()
        emission = nodes.new("ShaderNodeEmission")
        output = nodes.new("ShaderNodeOutputMaterial")
        link(emission.outputs[0], output.inputs["Surface"])
        if kind == "normal":
            place = nodes.new("ShaderNodeNewGeometry")
            half = nodes.new("ShaderNodeVectorMath")
            half.operation = "MULTIPLY_ADD"
            half.inputs[1].default_value = half.inputs[2].default_value = (0.5, 0.5, 0.5)
            link(place.outputs["Normal"], half.inputs[0])
            link(half.outputs[0], emission.inputs["Color"])
            return material
        thing = nodes.new("ShaderNodeObjectInfo")
        split = nodes.new("ShaderNodeSeparateXYZ")
        element = nodes.new("ShaderNodeAttribute")
        element.attribute_name = _ELEMENT
        view = nodes.new("ShaderNodeCameraData")
        join = nodes.new("ShaderNodeCombineXYZ")
        link(thing.outputs["Color"], split.inputs[0])
        link(split.outputs["X"], join.inputs["X"])
        link(element.outputs["Fac"], join.inputs["Y"])
        link(view.outputs["View Z Depth"], join.inputs["Z"])
        link(join.outputs[0], emission.inputs["Color"])
        return material

    # Keeping it

    def save(self, path):
        """Writes the scene as a `.blend`, its pictures inside it and `open_scene` able to
        take it up again, or as a `.glb`, which has no overlays."""
        bpy = _bpy()
        path = os.path.abspath(os.fspath(path))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if path.lower().endswith(".glb"):
            bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", export_extras=True)
            return path
        if not self.is_open:  # otherwise it is done on saving
            self.keep()
        bpy.ops.file.pack_all()
        bpy.ops.wm.save_as_mainfile(filepath=path)
        return path

    def keep(self):
        """Writes into Blender's file, as a text, what it takes to take the scene up."""
        text = self.bpy.data.texts.get(STATE) or self.bpy.data.texts.new(STATE)
        text.clear()
        held = self._kept()
        held["document"] = held.pop("state").document
        held["models"] = [[*key, model] for key, model in self._models.items()]
        text.write(json.dumps(held, ensure_ascii=False))

    def _kept(self):
        """What another `Scene` takes up."""
        return {
            "state": self.state,
            "settings": self.settings if self.manager is None else self.manager.settings(),
            "registry": self._registry,
            "numbers": self.numbers.to_dict(),
            "drawn_by": self._drawn_by,
            "touched": self._about()["touched"],
            "cameras": self.cameras,
            "materials": self._materials,
            "models": self._models,
            "masks": self._masks,
        }

    def _take_up(self, held):
        self.state, self.cameras = held["state"], held["cameras"]
        self._registry, self._materials = held["registry"], held["materials"]
        self._models, self._masks = held["models"], held["masks"]
        self._drawn_by = held["drawn_by"]
        # What another roadgen drew may not be what this one would.
        self._touched = held["touched"] or held["drawn_by"] != _drawn_by()
        if self.manager is not None:
            self.manager.state = self.state
        self._number_again(held["numbers"], self.numbers.to_dict())

    def _number_again(self, was, now):
        """Has everything called what a table `now` says, if there is anything in it, and
        otherwise what it was."""
        self.numbers.take(now if now["objects"] else was)
        self.numbers.give(self.state)
        numbers = self.numbers.objects
        for name in self._registry:
            if was["objects"].get(name, {}).get("number") != numbers[name]["number"]:
                parts = [self._object(name), *self._parts(name)]
                self._label(name, [part for part in parts if part is not None], self.state)


def _on_saving(bpy, scene):
    """Has a scene keep itself in the file whenever that is saved. Blender forgets it when
    another file is opened, and with that the scene is gone too."""
    held = weakref.ref(scene)

    def roadgen_keep(*_):
        here = held()
        if here is not None and here.state is not None:
            here.keep()

    roadgen_keep.roadgen_scene = held
    saving = bpy.app.handlers.save_pre
    for other in [h for h in saving if hasattr(h, "roadgen_scene")]:
        saving.remove(other)
    saving.append(roadgen_keep)


def _live(bpy):
    """The scene that is kept in the open file by this process, or `None`."""
    for handler in bpy.app.handlers.save_pre:
        scene = handler.roadgen_scene() if hasattr(handler, "roadgen_scene") else None
        if scene is not None and scene.state is not None:
            return scene
    return None


class Worker(_Follower):
    """The map's scene in a Blender of its own, which stays open: for a Python without
    `bpy`, or one that has other things to do in its main thread.

        with roadgen.blender.Worker(road_map, tile_size=100.0) as scene:
            scene.set_camera("front", camera=camera)
            scene.render("before/")
            road_map.update_asset("house", position=(12.0, 30.0, 0.0))
            scene.update()                 # one object moved, in the other process
            scene.render("after/")

    It has a `Scene`'s `update`, `apply`, `sync`, `set_environment`, `set_camera`,
    `render` and `save`, which do what they do there, and each waits until it is done.
    Only what is different is sent: meshes as files in a folder of its own, by their
    digests, and the rest as JSON.

    If that Blender stops, the call it was in is a `BlenderError`, and the next one starts
    another and has the same scene in it. `path` is a `.blend` that `save` wrote, to go on
    from: what is as it was in it is not made again, and has the number it had. The
    worker ends with `close`, with the `with`, or with this process."""

    def __init__(self, road_map=None, path=None, blender=None, log=None, **settings):
        super().__init__(None if road_map is None else _manager_of(road_map, settings))
        self._command, self._log = _command(blender), log
        self._path = None if path is None else os.path.abspath(os.fspath(path))
        self._process = None
        self._scratch = tempfile.TemporaryDirectory(prefix="roadgen-worker-")
        try:
            self._start()
            if self.manager is not None:
                self.update()
        except BaseException:
            self.close()
            raise

    @property
    def is_open(self):
        """Whether it can still be asked for something."""
        return self._scratch is not None

    def _start(self):
        self._process = subprocess.Popen(
            [*self._command, "serve"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        there = self._ask("open", path=self._path, numbers=self.numbers.to_dict())
        self._blender = there["about"]
        if there["numbers"] is not None and not self.numbers:
            self.numbers.take(there["numbers"])
        there = there["revision"]
        if self.state is None and self.manager is not None:
            state = self.manager.look(self.cameras.values())
            if state.revision == there:
                self.state = self.manager.state = state

    def _ask(self, what, **told):
        """Has the other Blender do one thing, and returns what it answers."""
        lines, process, answer = [], self._process, None
        try:
            try:
                process.stdin.write(json.dumps({"do": what, **told}) + "\n")
                process.stdin.flush()
            except OSError:
                pass  # it has stopped, and what it said last is still to be read
            for line in process.stdout:
                if line.startswith(_ANSWER):
                    answer = json.loads(line[len(_ANSWER) :])
                    break
                lines.append(line.rstrip())
                if self._log is not None:
                    self._log(lines[-1])
        finally:
            if answer is None:
                # Whatever it says now would be taken for the answer to something else.
                self._end(wait=0.5)
        if answer is None:
            raise BlenderError(
                "the worker's Blender stopped with exit code %s:\n%s"
                % (process.returncode, "\n".join(lines[-25:]))
            )
        if "error" in answer:
            kinds = {kind.__name__: kind for kind in (StalePatch, UnreadableScene)}
            raise kinds.get(answer["kind"], BlenderError)(answer["error"])
        return answer

    def _ready(self):
        """Has a Blender there, with the scene in it."""
        if not self.is_open:
            raise BlenderError("this worker was closed")
        if self._process is None or self._process.poll() is not None:
            self._end()
            self._start()
            if self.state is not None:
                self._send(_scene.ScenePatch.between(None, self.state))

    def _send(self, patch):
        told, state = patch.told(), patch.state
        self.numbers.give(state)
        told["numbers"] = self.numbers.to_dict(told["objects"])
        entries = told["objects"].values()
        state._write_meshes(self._scratch.name, {e["mesh"] for e in entries} - {None})
        self._ask("apply", patch=told, folder=self._scratch.name)
        _scene._remove_meshes(self._scratch.name, told["gone"]["meshes"])

    def _bring(self, patch):
        if patch.operations:
            self._ready()
            self._send(patch)
        self.state = patch.state
        return patch

    def set_camera(self, name="camera", intrinsics=None, extrinsics=None, size=None, camera=None):
        """A camera to render from, as `Scene.set_camera` has it."""
        self.cameras[name] = _as_camera(name, intrinsics, extrinsics, size, camera)

    def remove_camera(self, name):
        self.cameras.pop(name, None)

    def _about(self):
        self._ready()
        return self._blender

    def _draw(self, out, cameras, passes, settings, windows=None):
        self._ready()
        asked = {"cameras": cameras, "passes": passes, "settings": settings, "windows": windows}
        there = self._ask("render", out=out, materials=self.numbers.materials, **asked)
        self.numbers.materials.update(there["materials"])

    def save(self, path):
        """`Scene.save`, over there: the `.blend` can be gone on from, here or there."""
        path = os.path.abspath(os.fspath(path))
        settings = self.manager.settings() if self.manager is not None else None
        self._ready()
        self._ask("save", path=path, cameras=self.cameras, settings=settings)
        return path

    def close(self):
        """Ends that Blender. What was not saved is gone."""
        self._end()
        if self._scratch is not None:
            self._scratch.cleanup()
            self._scratch = None

    def _end(self, wait=10.0):
        process, self._process = self._process, None
        if process is None:
            return
        try:
            process.stdin.close()  # which is what it stops at
        except OSError:
            pass
        try:
            process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        process.stdout.close()


def _serve(lines):
    """The worker's side: a line of JSON for each thing to do, and one for each answer."""
    scene = None
    for line in lines:
        told = json.loads(line)
        what, answer = told["do"], {"numbers": None}
        try:
            if what == "open":
                if told["path"] is not None:
                    scene = open_scene(told["path"])
                    if told["numbers"]["objects"]:
                        scene._number_again(scene.numbers.to_dict(), told["numbers"])
                    answer["numbers"] = scene.numbers.to_dict()
                else:
                    bpy = _bpy()
                    _clear(bpy)
                    scene = Scene(bpy)
                answer["about"] = scene._about()
            elif what == "apply":
                scene.numbers.take(told["patch"]["numbers"])
                scene._obey(told["patch"], told["folder"])
            elif what == "render":
                asked = (told[key] for key in ("out", "cameras", "passes", "settings", "windows"))
                scene.numbers.materials.update(told["materials"])
                scene._draw(*asked)
                answer["materials"] = scene.numbers.materials
            elif what == "save":
                scene.set_cameras(told["cameras"].values())
                scene.settings = told["settings"]
                scene.save(told["path"])
            else:
                raise ValueError("a worker does not know how to %s" % what)
            answer["revision"] = scene.revision
        except Exception as error:
            import traceback

            traceback.print_exc()
            kind, text = type(error).__name__, str(error)
            known = isinstance(error, BlenderError)
            answer = {"kind": kind, "error": text if known else "%s: %s" % (kind, text)}
        sys.stdout.flush()
        print("\n" + _ANSWER + json.dumps(answer), flush=True)


def _translation(at):
    from mathutils import Matrix

    return Matrix.Translation(at)


def _scaled(camera, scale):
    """A camera with the same view and a smaller, or larger, picture."""
    out = dict(camera)
    if scale == 1.0:
        return out
    for name in ("width", "height"):
        out[name] = max(1, int(round(camera[name] * scale)))
    if "metres_per_pixel" in camera:
        out["metres_per_pixel"] = camera["metres_per_pixel"] * camera["width"] / out["width"]
        return out
    for side, focal, middle in (("width", "fx", "cx"), ("height", "fy", "cy")):
        by = out[side] / camera[side]
        out[focal] = camera[focal] * by
        # A pixel's middle is at a whole number, and its edge half of one before.
        out[middle] = (camera[middle] + 0.5) * by - 0.5
    return out


def _device(bpy, gpu):
    """`GPU` once one is switched on, when it is asked for; an error if there is none,
    rather than a render that takes all night."""
    if not gpu:
        return "CPU"
    preferences = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "HIP", "METAL", "ONEAPI"):
        try:
            preferences.compute_device_type = kind
        except TypeError:
            continue
        preferences.get_devices()
        devices = [device for device in preferences.devices if device.type == kind]
        for device in preferences.devices:
            device.use = device.type == kind
        if devices:
            return "GPU"
    raise BlenderError("no GPU Cycles can render on")


@functools.lru_cache(None)
def _drawn_by():
    """What says that another roadgen may draw the same scene otherwise."""
    digest = hashlib.sha256()
    for module in (sys.modules[__name__], _scene, _environment, _frames, _lens):
        with open(module.__file__, "rb") as file:
            digest.update(file.read())
    return digest.hexdigest()


def _write_png(path, array):
    """An 8-bit PNG of numbers, grey or RGB, which no colour management has been near."""
    height, width = array.shape[:2]
    rows = b"".join(b"\0" + row.tobytes() for row in array.astype("u1"))
    kind = 2 if array.ndim == 3 else 0

    def chunk(name, data):
        check = zlib.crc32(name + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", check)

    with open(path, "wb") as file:
        file.write(
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, kind, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 6))
            + chunk(b"IEND", b"")
        )


def _model_key(asset):
    parts = json.dumps(asset["parts"], sort_keys=True) if asset.get("parts") else None
    return asset["file"], asset["sha256"], asset.get("texture_size"), parts


def _shrink(image, most):
    """Has a picture be no more than so many texels wide or high, in this Blender and in
    the file it saves; the picture's own file is left alone."""
    wide, high = image.size
    if max(wide, high) > most:
        share = most / max(wide, high)
        image.scale(max(1, round(wide * share)), max(1, round(high * share)))
        image.pack()


def _write_elements(mesh, numbers):
    """Writes which element each face is of where the masks' materials read it."""
    held = mesh.attributes.get(_ELEMENT)
    if held is not None:
        mesh.attributes.remove(held)
    mesh.attributes.new(_ELEMENT, "FLOAT", "FACE").data.foreach_set("value", numbers)


def _import(bpy, path):
    """Adds a model's objects to the scene, `z` up, and returns them."""
    if not os.path.exists(path):
        raise BlenderError("no model at %s" % path)
    before = set(bpy.data.objects)
    kind = os.path.splitext(path)[1].lower()
    # An importer takes the picture that is there for one of the same path, whatever is in
    # the file by now: so none has a path meanwhile.
    pictures = {i: i.filepath_raw for i in bpy.data.images if i.filepath_raw and not i.library}
    for image in pictures:
        image.filepath_raw = ""
    try:
        _read_model(bpy, path, kind)
    finally:
        for image, held in pictures.items():
            image.filepath_raw = held
    return [thing for thing in bpy.data.objects if thing not in before and thing.users_collection]


def _read_model(bpy, path, kind):
    if kind in (".glb", ".gltf"):
        # Its importer tells every step of its work otherwise.
        told, bpy.app.debug_value = bpy.app.debug_value, bpy.app.debug_value or 1
        try:
            bpy.ops.import_scene.gltf(filepath=path)
        finally:
            bpy.app.debug_value = told
    elif kind == ".obj":
        # As RoadGen reads one: z up already.
        bpy.ops.wm.obj_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    elif kind in (".usd", ".usda", ".usdc", ".usdz"):
        bpy.ops.wm.usd_import(filepath=path)
    elif kind == ".ply":
        bpy.ops.wm.ply_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".stl":
        bpy.ops.wm.stl_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".blend":
        with bpy.data.libraries.load(path) as (source, target):
            target.objects = list(source.objects)
        for thing in target.objects:
            if thing is not None and thing.type not in ("CAMERA", "LIGHT"):
                bpy.context.scene.collection.objects.link(thing)
    else:
        raise BlenderError("no reader for %s" % path)


def _export(bpy, path):
    path = os.path.abspath(os.fspath(path))
    if not path.lower().endswith(".glb"):
        raise ValueError("a model is written as .glb, not %s" % path)
    if not any(thing.type == "MESH" for thing in bpy.context.scene.objects):
        raise BlenderError("there is no mesh to write in %s" % path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=path,
        export_format="GLB",
        export_apply=True,
        export_cameras=False,
        export_lights=False,
        export_animations=False,
    )
    return path


def model_asset(function, path, *arguments, **settings):
    """Runs `function(bpy, *arguments, **settings)` in an empty Blender scene and writes
    what it made as the `.glb` at `path`, for `Map.add_asset`: modelling by a program,
    with the whole of Blender — modifiers, booleans, bevels, text — to do it with.

    The function models in the asset's frame: metres, `z` up, foot at the origin, facing
    `+x`. `Map.brief(element)` is what to give it. The scene that was open is gone
    afterwards. Outside Blender, put the function in a file and use

        roadgen.blender.run(["model", "signs.py", "stop_sign", "stop.glb", brief_json])
    """
    bpy = _bpy()
    _clear(bpy)
    function(bpy, *arguments, **settings)
    return _export(bpy, path)


def convert(source, target, blender=None):
    """Turns a model Blender can open — `.blend`, `.fbx`, `.usd`, `.ply`, `.stl`,
    `.obj` — into the `.glb` that `Map.add_asset` takes, in a Blender started for it. The
    pictures go inside it. Returns `target`."""
    run(["convert", os.fspath(source), os.fspath(target)], blender=blender)
    return os.fspath(target)


# ---------------------------------------------------------------------------
# As the script a Blender is started with


def _main(arguments):
    import argparse

    parser = argparse.ArgumentParser(prog="blender.py")
    commands = parser.add_subparsers(dest="command", required=True)
    command = commands.add_parser("render", help="render a scene's folder")
    command.add_argument("scene")
    command.add_argument("cameras", help='JSON: {"cameras": […], "settings": {…}}, or the list')
    command.add_argument("out")
    command.add_argument("--blend", help="keep the scene as this .blend or .glb too")
    command = commands.add_parser("build", help="write a scene's folder as a .blend or .glb")
    command.add_argument("scene")
    command.add_argument("out")
    command.add_argument("--cameras", help="JSON: a list of cameras to have in it")
    command = commands.add_parser("convert", help="turn a model into a .glb")
    command.add_argument("source")
    command.add_argument("target")
    command = commands.add_parser("model", help="run a modelling function of a Python file")
    command.add_argument("file")
    command.add_argument("function")
    command.add_argument("target")
    command.add_argument("arguments", nargs="*", help="each JSON, given to it after bpy")
    commands.add_parser("serve", help="keep a scene, and do what stdin says: for `Worker`")
    options = parser.parse_args(arguments)

    if options.command == "render":
        with open(options.cameras, encoding="utf-8") as file:
            asked = json.load(file)
        if isinstance(asked, list):
            asked = {"cameras": asked}
        scene = load(options.scene)
        for camera in asked["cameras"]:
            scene.set_camera(camera["name"], camera=camera)
        scene.render(options.out, **asked.get("settings", {}))
        if options.blend:
            scene.save(options.blend)
    elif options.command == "serve":
        _serve(sys.stdin)
    elif options.command == "build":
        scene = load(options.scene)
        if options.cameras:
            scene.set_cameras(_scene._read_json(options.cameras))
        scene.save(options.out)
    elif options.command == "convert":
        bpy = _bpy()
        _clear(bpy)
        _import(bpy, os.path.abspath(options.source))
        _export(bpy, options.target)
    else:
        import runpy

        names = runpy.run_path(options.file)
        if not callable(names.get(options.function)):
            raise SystemExit("%s has no function %s" % (options.file, options.function))
        given = [json.loads(argument) for argument in options.arguments]
        model_asset(names[options.function], options.target, *given)


if __name__ == "__main__":
    _main(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:])
