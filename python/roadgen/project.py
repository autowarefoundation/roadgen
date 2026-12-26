"""One reconstructed place as a folder that can be taken up again, or made again.

    map.roadgen.pb        the map: roads, rules, assets, and how it is all drawn
    construction.json     what it was asked to be, to go on editing it
    project.json          how its scene is made of it: tiles, detail
    environment.json      the sky, the sun and the air, as the scene has them from the map
    sensors.json          the cameras
    assets/               the models and pictures from outside
    scripts/              the Python that made it, if it was given
    history.jsonl         each time it was saved, and what was different
    checkpoints/          the states it was kept at, to go back to
    scene_manifest.json   \\
    cache/                 | made from the above, and made again if they are not there
    scene.blend            |
    maps/ renders/ evaluation/

`Project.save` writes it, `Project.open` reads it, and `Project.manager` is a scene of the
same revision as the one that was saved, from the files above the line alone. Nothing here
needs Blender but `save(blend=True)`.

    project = Project.open("place/")
    baseline = project.checkpoint("as surveyed")
    with project.transaction():              # all of it, or on any error none of it
        project.map.update_lane("lane/main/0", width=3.7)
        project.map.update_lane("lane/next/0", width=3.7)
    ...                                      # look, measure, and then one of
    project.commit("wider lanes")
    project.restore(baseline)
"""

import copy
import datetime
import hashlib
import json
import os
import shutil
import tempfile
import warnings

from . import _roadgen
from .appearance import Appearance, saved_files
from .checkpoints import Checkpoint, Checkpoints
from .environment import Environment
from .renders import RenderCache
from .scene import (
    Numbers,
    SceneManager,
    ScenePatch,
    SceneState,
    _camera,
    _copy,
    _file_digest,
    _plain,
    _read_json,
    _relative,
    _with_files,
    _write,
    _write_json,
)

MAP = "map.roadgen.pb"
CONSTRUCTION = "construction.json"
BLEND = "scene.blend"
IDS = "ids.json"
SETTINGS = "project.json"


def _sha256(data):
    return "sha256:" + hashlib.sha256(data).hexdigest()


def _now(**precision):
    return datetime.datetime.now(datetime.timezone.utc).isoformat(**precision)


def _differences(before, after):
    """Which names were added, taken away and given another value."""
    return {
        "added": sorted(after.keys() - before.keys()),
        "removed": sorted(before.keys() - after.keys()),
        "changed": sorted(k for k in before.keys() & after.keys() if before[k] != after[k]),
    }


def _read_map(path, surface):
    road_map = _roadgen.read_proto(path)
    if surface is not None:
        # From before the map itself said how it is drawn.
        road_map.set_surface(**surface)
    return road_map


class Transaction:
    """Edits that are all made or none of them: `Project.transaction`. Between `begin` and
    `commit` the map may be anything; at `commit` it is valid, or it is what it was at
    `begin` and the error says what was wrong. `with` calls them."""

    def __init__(self, project):
        self.project = project
        self._before = None

    def begin(self):
        if self._before is not None:
            raise RuntimeError("the transaction has begun already")
        self._before = self.project._state()
        return self

    def commit(self):
        """Checks everything the edits came to, together, and keeps it."""
        self._under_way()
        try:
            self.project.map.validate()
        except BaseException:
            self.rollback()
            raise
        self._before = None

    def rollback(self):
        """Has the project as it was at `begin`. After it, or `commit`, the transaction is
        over."""
        self._under_way()
        before, self._before = self._before, None
        self.project._put_back(*before)

    def _under_way(self):
        if self._before is None:
            raise RuntimeError("the transaction is not under way")

    def __enter__(self):
        return self.begin()

    def __exit__(self, kind, error, trace):
        if self._before is None:
            return  # rolled back, or committed, inside
        if kind is None:
            self.commit()
        else:
            self.rollback()


class Project:
    """A folder with a map and all that its scene is made from."""

    def __init__(self, directory, manager, cameras=()):
        self.directory = os.path.abspath(os.fspath(directory))
        self._manager = None
        if manager is not None:
            self.manager = manager
        self.cameras = {}
        for camera in cameras:
            self.set_camera(camera)
        self.checkpoints = Checkpoints(self.path("checkpoints"))
        # What draws it, once that was opened.
        self.session = None
        self._appearance = None
        # The last two checkpoints' maps as they were, with all that was generated.
        self._kept = {}
        # The last few evaluations, by the scene each is of and what it was held against.
        self._evaluated = {}

    def set_camera(self, camera):
        """Keeps a `Camera`, or a view `blender.bev_camera` made, by its name."""
        self.cameras[camera["name"] if isinstance(camera, dict) else camera.name] = camera

    @property
    def manager(self):
        """The `SceneManager`. What it calls things in the masks is kept in the project."""
        return self._manager

    @manager.setter
    def manager(self, manager):
        kept = Numbers(self.path(IDS))
        if not kept:
            kept.take(manager.numbers.to_dict())
        self._manager, manager.numbers = manager, kept

    @property
    def map(self):
        return self.manager.map

    @property
    def appearance(self):
        """The project's `Appearance`: what photographs show of the scene, in the folder
        `appearance/`. It is saved, checkpointed and restored with the project. A
        transaction that is rolled back has the scene wear what it wore, and leaves the
        photographs."""
        if self._appearance is None:
            self._appearance = Appearance(self.manager, self.path("appearance"))
        return self._appearance

    @property
    def head(self):
        """The ID of the checkpoint the project is at, or `None` before there is one."""
        return self.checkpoints.head

    def path(self, *parts):
        return os.path.join(self.directory, *parts)

    # In and out

    def save(self, scripts=(), note=None, blend=False):
        """Writes the folder. What an asset, a look, an overlay or the sky is a file of is
        copied into `assets/` if it is elsewhere, and named from there. `scripts` are
        copied into `scripts/`. `blend` writes `scene.blend` too. Returns the line that was
        added to `history.jsonl`."""
        return self._save(self._gather(), self._copy_scripts(scripts), note, blend)

    def _save(self, state, copied, note, blend):
        before = self._saved_state()
        kept = self._settings()
        self.map.export_proto(self.path(MAP))
        digest, construction = self._digest(MAP), None
        if self.map.editable:
            data = self.map.construction().encode("utf-8")
            _write(self.path(CONSTRUCTION), data)
            construction = {
                "roadgen": _roadgen.__version__,
                "sha256": _sha256(data),
                "map": digest,
            }
        elif os.path.exists(self.path(CONSTRUCTION)):
            os.remove(self.path(CONSTRUCTION))
        _write_json(
            self.path(SETTINGS),
            {
                "format": "roadgen-project",
                "version": 3,
                "revision": state.revision,
                "construction": construction,
                "scene": kept,
            },
        )
        state.write(self.directory)
        _write_json(self.path("sensors.json"), [_plain(c) for c in self.cameras.values()])
        drawn = self.session
        if blend and drawn is not None and drawn.is_open and drawn.revision == state.revision:
            drawn.set_cameras(self.cameras.values())
            drawn.save(self.path(BLEND))
        elif blend:
            from . import blender

            sensors = self.path("sensors.json")
            blender.run(["build", self.directory, self.path(BLEND), "--cameras", sensors])
        entry = {
            "time": _now(timespec="seconds"),
            "revision": state.revision,
            "map": digest,
            "checkpoint": self.head,
            "note": note,
            "scripts": copied,
            "changed": ScenePatch.between(before, state).counts(),
        }
        with open(self.path("history.jsonl"), "a", encoding="utf-8") as file:
            file.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return entry

    @classmethod
    def open(cls, directory):
        """Takes a folder up again, its map to be edited as it was before it was saved.

        A map that was itself read from a file, or was saved by a roadgen that did not
        keep what it was asked to be, can be given other assets, looks, skies and cameras
        and no other roads: `project.map.editable` says which. So it is, with a warning,
        when `map.roadgen.pb` or `construction.json` was changed by something else and
        the two are not of one map any more: then the first of them is the map."""
        directory = os.path.abspath(os.fspath(directory))
        at = lambda name: os.path.join(directory, name)  # noqa: E731
        held = _read_json(at(SETTINGS))
        if held.get("format") != "roadgen-project" or held.get("version") not in (1, 2, 3):
            raise ValueError("%s is no project this version of roadgen reads" % directory)
        project = cls(directory, None)
        road_map = project._constructed(held.get("construction"))
        if road_map is None:
            road_map = _read_map(at(MAP), held.get("surface"))
        road_map.asset_root = directory
        settings = held["scene"]
        if held["version"] < 3:
            # From before the sky was the map's, which the file is only a copy of now.
            settings = {**settings, "environment": _read_json(at("environment.json"))}
        project.manager = SceneManager.from_settings(
            road_map, _with_files(settings, project._absolute)
        )
        project.manager.cache = at("cache")
        for camera in _read_json(at("sensors.json")):
            project.set_camera(_camera(camera))
        return project

    def _constructed(self, said):
        """The map from `construction.json`, or `None` when there is none to go by."""
        if said is None:
            return None
        text = None
        if os.path.exists(self.path(CONSTRUCTION)):
            with open(self.path(CONSTRUCTION), "rb") as file:
                text = file.read()
        if self._digest(MAP) != said["map"]:
            problem = "%s was changed since it was saved" % MAP
        elif text is None:
            problem = "%s is gone" % CONSTRUCTION
        elif _sha256(text) != said["sha256"]:
            problem = "%s was changed since it was saved" % CONSTRUCTION
        else:
            saved = lambda: _roadgen.read_proto(self.path(MAP)).element_digests()  # noqa: E731
            try:
                return self._built(text, said["roadgen"], saved)
            except ValueError as error:
                problem = str(error)
        message = "%s: %s, so the map is read from %s and its roads cannot be edited"
        warnings.warn(message % (self.directory, problem, MAP), stacklevel=3)
        return None

    def _built(self, text, version, saved):
        """The map of a construction. Says so if this roadgen makes another map of it than
        `version` did, whose elements' digests `saved` gives."""
        road_map = _roadgen.read_construction(text.decode("utf-8"))
        if version == _roadgen.__version__:
            return road_map
        found = _differences(saved(), road_map.element_digests())
        count = sum(map(len, found.values()))
        if count:
            message = "%s: roadgen %s made %d elements otherwise than %s does, such as %s"
            some = next(names[0] for names in found.values() if names)
            values = (self.directory, version, count, _roadgen.__version__, some)
            warnings.warn(message % values, stacklevel=4)
        return road_map

    # Edits that go together

    def transaction(self):
        """A `Transaction`: edits of the map, the scene's settings and the cameras that
        are all made or none of them.

            with project.transaction():
                project.map.update_lane("lane/a/0", width=3.7)   # not valid by itself
                project.map.update_lane("lane/b/0", width=3.7)

        The map is validated once, at the end. An error, that one or any other, leaves
        everything as it was. One inside another goes back to where it began itself. The
        files an asset or a look is of are not looked at: `checkpoint` keeps those."""
        return Transaction(self)

    def _state(self):
        cameras = {name: copy.deepcopy(camera) for name, camera in self.cameras.items()}
        return self.map.snapshot(), self.manager.settings(), cameras, self.head

    def _put_back(self, snapshot, settings, cameras, head):
        self.map.restore(snapshot)
        self.manager.take_settings(settings)
        self.cameras = cameras
        if self.head != head:
            self.checkpoints.head = head

    # The past

    def checkpoint(self, note=None):
        """Keeps the project as it is, in `checkpoints/`, and returns the `Checkpoint`: the
        map, the scene's settings and sky, the cameras, every model and picture it is of,
        and what is in `scripts/` and `evaluation/`. The files outside the folder are
        brought into it first, as `save` does. The map has to be valid."""
        return self._keep(self._gather(), note)

    def _keep(self, state, note):
        store = self.checkpoints.store
        beside = [
            os.path.join(folder, name)
            for part in ("scripts", "evaluation")
            for folder, _, names in os.walk(self.path(part))
            for name in names
        ]
        keep = lambda files: {  # noqa: E731
            _relative(file, self.directory): store.put_file(file, self.manager._hash(file))
            for file in sorted(files)
        }
        relative = lambda file: _relative(file, self.directory)  # noqa: E731
        scene, tiles = store.put_scene(_with_files(state.document, relative))
        documents = {"scene": scene, "elements": store.put(self.map.element_digests())}
        if self.map.editable:
            documents["construction"] = store.put(self.map.construction().encode("utf-8"))
        else:
            with tempfile.TemporaryDirectory() as scratch:
                path = os.path.join(scratch, MAP)
                self.map.export_proto(path)
                with open(path, "rb") as file:
                    documents["map"] = store.put(file.read())
        holds = {
            "roadgen": _roadgen.__version__,
            "revision": state.revision,
            "settings": self._settings(),
            "cameras": [_plain(camera) for camera in self.cameras.values()],
            "files": keep(self._files(state)),
            "beside": keep(beside),
            "documents": documents,
            "tiles": tiles,
        }
        made = self.checkpoints.add(holds, _now(), note)
        self._remember(made.id)
        return made

    def _remember(self, name):
        self._kept.pop(name, None)
        self._kept[name] = self.map.snapshot()
        while len(self._kept) > 2:
            del self._kept[next(iter(self._kept))]

    def _checkpoint(self, which):
        return which if isinstance(which, Checkpoint) else self.checkpoints[which]

    def restore(self, checkpoint):
        """Has the project as it was at a `Checkpoint`, or at the one of that ID: the same
        map, to go on editing, the same settings and cameras, and every model and picture
        with what was in it then. What has not been kept since is lost; `project.map` and
        `project.manager` are the ones they were, so the next `manager.update` is what
        takes a scene drawn from them back. The scripts and evaluations of then are the
        checkpoint's to `read`, and the folder's are left alone. Nothing is touched if
        any of what was kept is not there or is damaged."""
        held = self._checkpoint(checkpoint)
        holds, store = held.holds, self.checkpoints.store
        snapshot = self._kept.get(held.id)
        if snapshot is None:
            snapshot = self._map_of(held).snapshot()
        with tempfile.TemporaryDirectory(dir=self.directory) as waiting:
            stale = []
            for name, digest in holds["files"].items():
                path = self._absolute(name)
                if not os.path.exists(path) or self.manager._hash(path) != digest:
                    stale.append((os.path.join(waiting, str(len(stale))), path))
                    store.take(digest, stale[-1][0])
            for whole, path in stale:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                os.replace(whole, path)
        cameras = {camera["name"]: _camera(camera) for camera in holds["cameras"]}
        settings = _with_files(holds["settings"], self._absolute)
        self._put_back(snapshot, settings, cameras, held.id)
        if os.path.isdir(self.path("appearance")):
            self.appearance.take_up({self._absolute(name) for name in holds["files"]})
        self._remember(held.id)
        return held

    def _map_of(self, checkpoint):
        """The map of a checkpoint, from what was kept alone."""
        holds, store = checkpoint.holds, self.checkpoints.store
        if "construction" in holds["documents"]:
            text = store.get(holds["documents"]["construction"])
            saved = lambda: checkpoint.document_of("elements")  # noqa: E731
            road_map = self._built(text, holds["roadgen"], saved)
        else:
            with tempfile.TemporaryDirectory() as scratch:
                path = os.path.join(scratch, MAP)
                _write(path, store.get(holds["documents"]["map"]))
                road_map = _read_map(path, holds.get("surface"))
        road_map.asset_root = self.directory
        return road_map

    def commit(self, note=None, scripts=(), blend=False):
        """Keeps what there is: `save`, and a checkpoint of it, which is returned."""
        state, copied = self._gather(), self._copy_scripts(scripts)
        made = self._keep(state, note)
        self._save(state, copied, note, blend)
        return made

    def diff(self, before, after=None):
        """What is different between two checkpoints, or one and the project as it is:
        `elements`, the IDs of the map's that were `added`, `removed` and `changed`; and
        `scene`, the `ScenePatch` from one's scene to the other's."""
        old_scene, old_elements = self._past(before)
        if after is None:
            scene, elements = self.manager.whole(), self.map.element_digests()
        else:
            scene, elements = self._past(after)
        return {
            "elements": _differences(old_elements, elements),
            "scene": ScenePatch.between(old_scene, scene),
        }

    def _past(self, which):
        held = self._checkpoint(which)
        scene = _with_files(held.scene(), self._absolute)
        return SceneState(scene, {}), held.document_of("elements")

    def prune(self, keep=()):
        """Forgets every checkpoint but `keep`, by themselves or their IDs, and the one
        the project is at, with the files that only they had. Returns how many went."""
        wanted = {self._checkpoint(which).id for which in keep}
        if self.head is not None:
            wanted.add(self.checkpoints[self.head].id)
        for name in self._kept.keys() - wanted:
            del self._kept[name]
        return self.checkpoints.prune(wanted)

    def history(self):
        """Every time it was saved, the first first."""
        if not os.path.exists(self.path("history.jsonl")):
            return []
        with open(self.path("history.jsonl"), encoding="utf-8") as file:
            return [json.loads(line) for line in file if line.strip()]

    def _copy_scripts(self, scripts):
        copied = []
        os.makedirs(self.path("scripts"), exist_ok=True)
        for script in scripts:
            target = self.path("scripts", os.path.basename(os.fspath(script)))
            if os.path.abspath(os.fspath(script)) != target:
                _copy(script, target)
            copied.append(os.path.basename(target))
        return copied

    def _absolute(self, file):
        return os.path.normpath(self.path(file))

    def _gather(self):
        """Has every file the scene is of in the folder, and returns the `SceneState`."""
        for name in ("assets", "scripts", "maps", "renders", "evaluation", "cache"):
            os.makedirs(self.path(name), exist_ok=True)
        self._bring_assets()
        if self._appearance is not None:
            self._appearance.save()
        # From here on it is the folder's own files that are looked at.
        manager = self.manager
        manager.cache = self.path("cache")
        manager.textures = self._bring_textures(manager.textures)
        manager.looks = _with_files(self.map.looks(), self._bring)
        manager.overlays = _with_files(self.map.overlays(), self._bring)
        environment = manager.environment.to_dict()
        sky = _with_files(environment, self._bring)
        manager.environment = Environment.from_dict(sky)
        state = manager.whole()
        manager.numbers.save()
        return state

    def _settings(self):
        """The scene's settings, with their files named from the folder."""
        settings = self.manager.settings()
        return _with_files(settings, lambda file: _relative(file, self.directory))

    def _files(self, state):
        """Every file the scene is of, or is told of."""
        models = {
            file
            for asset in self.map.assets()
            for file in (asset["uri"], asset["collision"], *asset["levels"].values())
        }
        files = {
            os.path.abspath(held["path"])
            for model in models - {None}
            for held in _roadgen.model_files(self.path(model))
            if held["there"]
        }
        files.update(saved_files(self.path("appearance")))
        told = [self.map.looks(), self.map.overlays(), state.document]
        _with_files(told, lambda file: files.add(os.path.abspath(file)) or file)
        return files

    def _saved_state(self):
        try:
            return SceneState.read(self.directory)
        except (OSError, ValueError, KeyError):
            return None

    def _digest(self, name):
        return "sha256:" + _file_digest(self.path(name))

    def _inside(self, path):
        return not _relative(path, self.directory).startswith("../")

    def _bring(self, file):
        """The file inside the folder, copied there if it is not in it. Two of one name
        and other contents are two files."""
        file = os.path.abspath(os.fspath(file))
        if self._inside(file):
            return file
        with open(file, "rb") as held:
            data = held.read()
        stem, extension = os.path.splitext(os.path.basename(file))
        target = self.path("assets", stem + extension)
        if os.path.exists(target):
            with open(target, "rb") as held:
                if held.read() == data:
                    return target
            target = self.path(
                "assets", "%s-%s%s" % (stem, hashlib.sha256(data).hexdigest()[:8], extension)
            )
        _write(target, data)
        return target

    def _bring_model(self, file):
        """A model inside the folder, with the files it names where it looks for them."""
        file = os.path.abspath(file)
        parts = _roadgen.model_files(file)[1:]
        missing = [held["name"] for held in parts if not held["there"]]
        if missing:
            text = "%s names files that are not there: %s" % (file, ", ".join(missing))
            warnings.warn(text, stacklevel=2)
        parts = [held for held in parts if held["there"]]
        if not parts:
            return self._bring(file)
        paths = {held["name"]: os.path.abspath(held["path"]) for held in parts}
        astray = {name: path for name, path in paths.items() if os.path.isabs(name)}
        if self._inside(file) and all(map(self._inside, paths.values())) and not astray:
            return file
        # All of them under one folder, as they are to one another.
        beside = [file, *(path for name, path in paths.items() if name not in astray)]
        root = os.path.commonpath([os.path.dirname(path) for path in beside])
        stem = os.path.splitext(os.path.basename(file))[0]
        target = self.path("assets", "%s-%s" % (stem, _roadgen.model_digest(file)[:8]))
        at = os.path.join(target, os.path.relpath(file, root))
        if os.path.exists(at):
            return at
        with tempfile.TemporaryDirectory(dir=self.directory) as waiting:
            waiting = os.path.join(waiting, "model")
            for path in beside:
                copy = os.path.join(waiting, os.path.relpath(path, root))
                os.makedirs(os.path.dirname(copy), exist_ok=True)
                _copy(path, copy)
            self._bring_astray(waiting, [os.path.relpath(path, root) for path in beside], astray)
            if os.path.isdir(target):
                shutil.rmtree(target)
            os.replace(waiting, target)
        return at

    def _bring_astray(self, folder, files, astray):
        """Has the files that a copied model names by where they were on this machine beside
        what names them, under names that are good anywhere."""
        names = {
            name: "part%d%s" % (number, os.path.splitext(path)[1])
            for number, (name, path) in enumerate(sorted(astray.items()))
        }
        if not names:
            return
        # A library brought so names its pictures from where it was.
        waiting, found = [(file, "") for file in files], set()
        while waiting:
            file, name = waiting.pop()
            file = os.path.join(folder, file)
            text, named = _roadgen._renamed(file, name, names)
            if named:
                _write(file, text)
            for held in named:
                copy = os.path.join(os.path.dirname(file), names[held])
                _copy(astray[held], copy)
                if held not in found:
                    waiting.append((os.path.relpath(copy, folder), held))
                found.add(held)
        for name in sorted(names.keys() - found):
            warnings.warn("%s is named by a path that is this machine's alone" % name, stacklevel=2)

    def _bring_textures(self, folder):
        """The folder of `fetch_textures` inside this one, copied there if it is not."""
        if folder is None or not os.path.isdir(folder):
            return folder
        if self._inside(folder):
            return folder
        files = sorted(held.path for held in os.scandir(folder) if held.is_file())
        digests = [os.path.basename(file) + self.manager._hash(file) for file in files]
        name = "textures-" + hashlib.sha256("".join(digests).encode("utf-8")).hexdigest()[:8]
        target = self.path("assets", name)
        os.makedirs(target, exist_ok=True)
        for file in files:
            if not os.path.exists(os.path.join(target, os.path.basename(file))):
                _copy(file, os.path.join(target, os.path.basename(file)))
        return target

    def _bring_assets(self):
        """Has the map find its models in the folder."""
        root = os.path.abspath(os.fspath(self.map.asset_root))
        moved, held = [], {}

        def brought(file):
            # Once for each file, whatever number of assets are of it.
            if file not in held:
                there = self._bring_model(os.path.join(root, file))
                held[file] = _relative(there, self.directory)
            return held[file]

        for asset in self.map.assets():
            told = {key: asset[key] for key in ("uri", "collision", "levels") if asset[key]}
            change = {key: brought(told[key]) for key in told if key != "levels"}
            if "levels" in told:
                change["levels"] = {word: brought(file) for word, file in told["levels"].items()}
            if root == self.directory:
                change = {key: file for key, file in change.items() if file != told[key]}
            if "uri" in change:
                change["file"] = change.pop("uri")
            if change:
                moved.append((asset["id"], change))
        self.map._move_pictures(self.directory)
        for asset, change in moved:
            self.map.update_asset(asset, **change)

    # Drawing it

    def update(self):
        """Looks at the map again and returns the `ScenePatch` to what it is now from what
        it was the last time, for the session's `apply`; with a `detail`, to what the
        project's cameras need of it."""
        return self.manager.update(cameras=self.cameras.values())

    def affected_cameras(self, patch, mode="fast"):
        """Those of the project's cameras whose picture the patch may have changed, by a
        `mode` of `SceneManager.affected_cameras`."""
        return self.manager.affected_cameras(patch, self.cameras.values(), mode=mode)

    def open_blender_session(self, worker=None, blender=None, log=None):
        """The project's scene in a Blender that stays open, with its cameras: a
        `blender.Scene` in this process if it has `bpy`, or a `blender.Worker`, in one
        that is started for it. `worker` says which. It draws the map as it is now, and
        `session.apply(project.update())` brings it to what the map is later.

        Where there is a `scene.blend`, from `save(blend=True)`, it is gone on from that,
        changing what is different since. One that Blender cannot read, or that is of
        something else, is made anew. In a Blender that has somebody's work open, that
        stays, and the scene comes beside it.

        Its pictures are kept in `cache/renders/`, and one that would be the same is not
        made again: `session.cache` says how many bytes of them, or none if it is
        `None`."""
        from . import blender as adapter

        if worker is None:
            worker = not adapter.has_bpy()

        def start(path):
            if worker:
                return adapter.Worker(self.manager, path=path, blender=blender, log=log)
            return adapter.take_up(self.manager, path)

        path = self.path(BLEND)
        try:
            session = start(path if os.path.exists(path) else None)
        except adapter.UnreadableScene as error:
            warnings.warn("%s: %s, so it is drawn anew" % (path, error), stacklevel=2)
            session = start(None)
        session.set_cameras(self.cameras.values())
        session.folder = self.path("renders", "session")
        session.cache = RenderCache(self.path("cache", "renders"))
        self.session = session
        return session

    # What is made from it

    def export(self, carla=False, pointcloud=False):
        """Writes the HD maps into `maps/`, each with its trace: `map.xodr`,
        `lanelet2_map.osm` and the IR's elements, `map.ir.json`; and the CARLA package and
        Autoware's point cloud if asked. Returns what each could not carry."""
        at = lambda *parts: self.path("maps", *parts)  # noqa: E731
        os.makedirs(at(), exist_ok=True)
        self.map.export_ir(at("map.ir.json"))
        self.map.export_opendrive(at("map.xodr"))
        self.map.export_lanelet2(at("lanelet2_map.osm"))
        warnings = {"maps": self.map.format_warnings()}
        if carla:
            notices = self.manager.export_carla(at("carla"))["notices"]
            warnings["carla"] = [held["message"] for held in notices]
        if pointcloud:
            self.map.export_pointcloud_map(at("pointcloud"))
        return warnings

    def evaluate(self, name="evaluation", observations=None, renders=None, settings=None, **parts):
        """Writes `evaluation/<name>.json`, and returns what is in it.

        With `observations`, an `Observations`, and the `renders` of a session, that is the
        `Evaluation` of `roadgen.evaluation.against`, whose other arguments are `settings`.
        Its `is_improved()` is against the checkpoint the project is at: what was evaluated
        of that in this process, or else that checkpoint's map against the same
        observations, which has no pictures to compare.

        Without them, `hd_map` and `scene` of `roadgen.evaluate`. `parts` are anything else
        that was evaluated."""
        from . import evaluate

        if observations is not None or renders is not None:
            return self._evaluate(name, observations, renders, settings or {}, parts)
        parts.setdefault("hd_map", evaluate.hd_map(self.map))
        parts.setdefault("scene", evaluate.scene(self.map))
        return evaluate.report(
            self.path("evaluation", name + ".json"),
            revision=self.manager.whole().revision,
            **parts,
        )

    def _evaluate(self, name, observations, renders, settings, parts):
        from . import evaluate, evaluation

        settings = {"tile_size": self.manager.tile_size or 50.0, **settings}
        if self._appearance is not None or os.path.isdir(self.path("appearance")):
            settings.setdefault("appearance", self.appearance)
        revision = self.manager.whole().revision
        found = evaluation.against(self.map, observations, renders, revision=revision, **settings)
        path = self.path("evaluation", name + ".json")
        found.update(evaluate.report(path, **{**parts, **found}))
        head = self.head
        if head is not None:
            found.baseline = lambda: self._baseline(head, observations, settings)
        self._keep_evaluated(revision, observations, settings, found)
        return found

    def _baseline(self, name, observations, settings):
        """What a checkpoint comes to by the same observations."""
        from . import evaluation

        held = self._checkpoint(name)
        revision = SceneState(_with_files(held.scene(), self._absolute), {}).revision
        found = self._evaluated.get(self._question(revision, observations, settings))
        if found is not None:
            return found[0]
        for file, digest in held.holds["files"].items():
            path = self._absolute(file)
            if not os.path.exists(path) or self.manager._hash(path) != digest:
                warnings.warn(
                    "%s is not what it was at checkpoint %s, which is compared as if it were"
                    % (file, name),
                    stacklevel=3,
                )
        asked = {key: value for key, value in settings.items() if key != "appearance"}
        found = evaluation.against(self._map_of(held), observations, revision=revision, **asked)
        self._keep_evaluated(revision, observations, settings, found)
        return found

    @staticmethod
    def _question(revision, observations, settings):
        """What an evaluation is an answer to, whatever pictures there were."""
        seen = (
            None
            if observations is None
            else (id(observations), *(held.id for held in observations))
        )
        settings = {key: value for key, value in settings.items() if key != "appearance"}
        return revision, seen, repr(sorted(settings.items()))

    def _keep_evaluated(self, revision, observations, settings, found):
        # With the observations, which nothing else is then at the address of.
        key = self._question(revision, observations, settings)
        self._evaluated.pop(key, None)
        self._evaluated[key] = found, observations
        while len(self._evaluated) > 8:
            del self._evaluated[next(iter(self._evaluated))]

    def render(self, name="render", cameras=None, blender=None, **settings):
        """Renders the scene as it is into `renders/<name>/`, in a Blender of its own."""
        from . import blender as adapter

        self.manager.whole().write(self.directory)
        return adapter.render(
            self.directory,
            list(self.cameras.values()) if cameras is None else cameras,
            self.path("renders", name),
            blender=blender,
            **settings,
        )
