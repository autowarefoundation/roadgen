"""One reconstructed place as a folder that can be taken up again, or made again.

    map.roadgen.pb        the map: roads, rules, assets and where they stand
    project.json          how its scene is made of it: tiles, looks, overlays, surface
    environment.json      the sky, the sun and the air
    sensors.json          the cameras
    assets/               the models and pictures from outside
    scripts/              the Python that made it, if it was given
    history.jsonl         each time it was saved, and what was different
    scene_manifest.json   \\
    cache/                 | made from the above, and made again if they are not there
    scene.blend            |
    maps/ renders/ evaluation/

`Project.save` writes it, `Project.open` reads it, and `Project.manager` is a scene of the
same revision as the one that was saved, from the files above the line alone. Nothing here
needs Blender but `save(blend=True)`.
"""

import datetime
import hashlib
import json
import os
import shutil

from . import _roadgen
from .environment import Environment
from .frames import Camera
from .scene import SceneManager, ScenePatch, SceneState, _relative, _with_files, _write

MAP = "map.roadgen.pb"
SETTINGS = "project.json"


def _json(path, value):
    text = json.dumps(value, indent=1, ensure_ascii=False) + "\n"
    _write(path, text.encode("utf-8"))


def _read(path):
    with open(path, encoding="utf-8") as file:
        return json.load(file)


def _plain(camera):
    return camera if isinstance(camera, dict) else camera.to_dict()


class Project:
    """A folder with a map and all that its scene is made from."""

    def __init__(self, directory, manager, cameras=()):
        self.directory = os.path.abspath(os.fspath(directory))
        self.manager = manager
        self.cameras = {}
        for camera in cameras:
            self.set_camera(camera)

    def set_camera(self, camera):
        """Keeps a `Camera`, or a view `blender.bev_camera` made, by its name."""
        self.cameras[camera["name"] if isinstance(camera, dict) else camera.name] = camera

    @property
    def map(self):
        return self.manager.map

    def path(self, *parts):
        return os.path.join(self.directory, *parts)

    # In and out

    def save(self, scripts=(), note=None, blend=False):
        """Writes the folder. What an asset, a look, an overlay or the sky is a file of is
        copied into `assets/` if it is elsewhere, and named from there. `scripts` are
        copied into `scripts/`. `blend` writes `scene.blend` too. Returns the line that was
        added to `history.jsonl`."""
        for name in ("assets", "scripts", "maps", "renders", "evaluation", "cache"):
            os.makedirs(self.path(name), exist_ok=True)
        before = self._saved_state()
        self._bring_assets()
        # From here on it is the folder's own files that are looked at.
        manager = self.manager
        manager.cache = self.path("cache")
        manager.looks = _with_files(manager.looks, self._bring)
        manager.overlays = _with_files(manager.overlays, self._bring)
        sky = _with_files(manager.environment.to_dict(), self._bring)
        manager.environment = Environment.from_dict(sky)
        state = manager.look()
        settings = manager.settings()
        del settings["environment"]
        kept = _with_files(settings, lambda file: _relative(file, self.directory))
        if kept["textures"] is not None:
            kept["textures"] = _relative(kept["textures"], self.directory)
        self.map.export_proto(self.path(MAP))
        _json(
            self.path(SETTINGS),
            {
                "format": "roadgen-project",
                "version": 1,
                "revision": state.revision,
                "surface": self.map.surface(),
                "scene": kept,
            },
        )
        state.write(self.directory)
        _json(self.path("sensors.json"), [_plain(c) for c in self.cameras.values()])
        copied = []
        for script in scripts:
            target = self.path("scripts", os.path.basename(os.fspath(script)))
            if os.path.abspath(os.fspath(script)) != target:
                shutil.copyfile(script, target)
            copied.append(os.path.basename(target))
        if blend:
            from . import blender

            blender.load(self.directory).save(self.path("scene.blend"))
        entry = {
            "time": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
            "revision": state.revision,
            "map": self._digest(MAP),
            "note": note,
            "scripts": copied,
            "changed": ScenePatch.between(before, state).counts(),
        }
        with open(self.path("history.jsonl"), "a", encoding="utf-8") as file:
            file.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return entry

    @classmethod
    def open(cls, directory):
        """Takes a folder up again: the map as it was read, which can be given other
        assets, looks, skies and cameras. To change its roads, run its script again."""
        directory = os.path.abspath(os.fspath(directory))
        at = lambda name: os.path.join(directory, name)  # noqa: E731
        held = _read(at(SETTINGS))
        if held.get("format") != "roadgen-project" or held.get("version") != 1:
            raise ValueError("%s is no project this version of roadgen reads" % directory)
        road_map = _roadgen.read_proto(at(MAP))
        road_map.asset_root = directory
        road_map.set_surface(**held["surface"])
        absolute = lambda file: os.path.normpath(at(file))  # noqa: E731
        settings = _with_files(held["scene"], absolute)
        if settings["textures"] is not None:
            settings["textures"] = absolute(settings["textures"])
        environment = _with_files(_read(at("environment.json")), absolute)
        manager = SceneManager.from_settings(road_map, {**settings, "environment": environment})
        manager.cache = os.path.join(directory, "cache")
        cameras = [
            camera if "metres_per_pixel" in camera else Camera.from_dict(camera)
            for camera in _read(at("sensors.json"))
        ]
        return cls(directory, manager, cameras)

    def history(self):
        """Every time it was saved, the first first."""
        if not os.path.exists(self.path("history.jsonl")):
            return []
        with open(self.path("history.jsonl"), encoding="utf-8") as file:
            return [json.loads(line) for line in file if line.strip()]

    def _saved_state(self):
        try:
            return SceneState.read(self.directory)
        except (OSError, ValueError, KeyError):
            return None

    def _digest(self, name):
        with open(self.path(name), "rb") as file:
            return "sha256:" + hashlib.sha256(file.read()).hexdigest()

    def _bring(self, file):
        """The file inside the folder, copied there if it is not in it. Two of one name
        and other contents are two files."""
        file = os.path.abspath(os.fspath(file))
        if not _relative(file, self.directory).startswith("../"):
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

    def _bring_assets(self):
        """Has the map find its models in the folder."""
        root = os.path.abspath(os.fspath(self.map.asset_root))
        if root == self.directory:
            return
        moved = []
        for asset in self.map.assets():
            change = {}
            for name in ("uri", "collision"):
                if asset[name]:
                    brought = self._bring(os.path.join(root, asset[name]))
                    change["file" if name == "uri" else name] = _relative(brought, self.directory)
            moved.append((asset["id"], change))
        self.map.asset_root = self.directory
        for asset, change in moved:
            self.map.update_asset(asset, **change)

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
            self.map.export_carla(at("carla"))
            warnings["carla"] = self.map.carla_warnings()
        if pointcloud:
            self.map.export_pointcloud_map(at("pointcloud"))
        return warnings

    def evaluate(self, name="evaluation", **parts):
        """Writes `evaluation/<name>.json`: `hd_map` and `scene` of `roadgen.evaluate`,
        and `parts`, anything else that was evaluated."""
        from . import evaluate

        parts.setdefault("hd_map", evaluate.hd_map(self.map))
        parts.setdefault("scene", evaluate.scene(self.map))
        return evaluate.report(
            self.path("evaluation", name + ".json"),
            revision=self.manager.update().after,
            **parts,
        )

    def render(self, name="render", cameras=None, blender=None, **settings):
        """Renders the scene as it is into `renders/<name>/`, in a Blender of its own."""
        from . import blender as adapter

        self.manager.update().state.write(self.directory)
        return adapter.render(
            self.directory,
            list(self.cameras.values()) if cameras is None else cameras,
            self.path("renders", name),
            blender=blender,
            **settings,
        )
