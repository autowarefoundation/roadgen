"""The map's 3D scene as a thing that is kept, and what has to change in it when the map
does.

`Map.meshes` says what the scene is. This says what is different: a `SceneManager` holds
the scene's last `SceneState`, looks at the map again when told to, and gives a
`ScenePatch` of the operations between the two, each on an object that has the same name
before and after. Whatever draws the scene applies the patch and touches nothing else.
`roadgen.blender` is one such; nothing here needs Blender, or knows of it.

    manager = SceneManager(road_map, tile_size=100.0)
    road_map.update_road("road/main", speed_limit_kph=40)   # nothing to draw: no patch
    road_map.update_asset("house", position=(12.0, 30.0, 0.0))
    for operation in manager.update().operations:
        print(operation["op"], operation["id"])             # UPDATE_TRANSFORM asset/house

A state is made of plain values and of meshes, which are named by what is in them. The
values are a few hundred bytes an object and go in JSON; the meshes do not, and are read
through `SceneState.arrays`. `SceneState.write` puts both in a folder, for a program that
RoadGen is not in, and `SceneState.read` has them back.

What a surface looks like is the manager's as well: `set_look` puts other colours and
pictures on a material, a class of things or one element, and `set_overlay` lays a picture
on the ground at a place on the map — dirt, a crack, tyre marks, an orthophoto. Neither
moves a vertex, so neither makes a mesh anew.
"""

import copy
import hashlib
import json
import math
import os
import tempfile
import uuid

__all__ = [
    "OPERATIONS",
    "Numbers",
    "SKY_CLASS",
    "DependencyGraph",
    "SceneManager",
    "ScenePatch",
    "SceneState",
]

FORMAT = "roadgen-scene"
VERSION = 1

#: What a patch may ask for.
OPERATIONS = (
    "CREATE_OBJECT",
    "DELETE_OBJECT",
    "UPDATE_TRANSFORM",
    "UPDATE_MESH",
    "REPLACE_ASSET",
    "UPDATE_MATERIAL",
    "UPDATE_TEXTURE",
    "UPDATE_SEMANTICS",
    "UPDATE_ENVIRONMENT",
)

#: The class of a pixel nothing is in, numbered as `roadgen.semantic_classes` numbers the
#: others: CARLA's tag.
SKY_CLASS = ("sky", 11)

# What an overlay is laid on unless it says: what is walked and driven on, with its paint.
_GROUND = ("road", "road_marking", "sidewalk", "gutter", "curb", "terrain")

# What each mesh file holds, one array after another, little-endian.
_ARRAYS = (
    ("vertices", "<f8", 3, "vertex_count"),
    ("normals", "<f8", 3, "vertex_count"),
    ("uvs", "<f8", 2, "vertex_count"),
    ("triangles", "<u4", 3, "triangle_count"),
    ("materials", "<i4", 1, "triangle_count"),
    ("elements", "<i4", 1, "triangle_count"),
)

_PICTURES = {
    "image": "color",
    "normal_image": "normal",
    "roughness_image": "roughness",
    "metallic_image": "metallic",
    "emission_image": "emission",
    "opacity_image": "opacity",
}

# Those of them that are light, as sRGB; the others are numbers.
_LIGHT = ("color", "emission")


def _digest(value):
    text = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _write_json(path, value):
    text = json.dumps(value, indent=1, ensure_ascii=False) + "\n"
    _write(path, text.encode("utf-8"))


def _read_json(path):
    with open(path, encoding="utf-8") as file:
        return json.load(file)


def _copy(source, target):
    """Copies a file, and returns the digest of what was copied. `target` is not there
    until it is whole."""
    partial, hashed = "%s.%d.part" % (target, os.getpid()), hashlib.sha256()
    with open(source, "rb") as read, open(partial, "wb") as write:
        for block in iter(lambda: read.read(1 << 20), b""):
            hashed.update(block)
            write.write(block)
    os.replace(partial, target)
    return hashed.hexdigest()


def _written(file):
    """When a file was written and how long it is, or `None` where there is none."""
    try:
        held = os.stat(file)
    except OSError:
        return None
    return held.st_mtime_ns, held.st_size


def _file_digest(file):
    with open(file, "rb") as source:
        return hashlib.sha256(source.read()).hexdigest()


def _under_sky(environment, digest):
    """What a scene's document has of an `Environment`: its settings, and the digest of
    each picture of the sky, since where that is does not say what it is."""

    def of(files):
        files = [files] if isinstance(files, str) else files or []
        return [digest(file) for file in files]

    sky = of(environment.skybox)
    if environment.hdri is not None:
        sky += ["light", *of(environment.hdri)]
    return {"environment": environment.to_dict(), "sky": sky}


def _contents(value):
    """`value` with no file named that is known by what is in it: the same scene in
    another folder is the same scene."""
    if isinstance(value, dict):
        known = "sha256" in value
        return {
            name: None if name in ("skybox", "hdri") else _contents(held)
            for name, held in value.items()
            if not (known and name == "file")
        }
    return [_contents(held) for held in value] if isinstance(value, list) else value


class SceneState:
    """The scene at one moment. `objects` is every object by its ID, `materials` every
    material they wear by its key, and `environment` an `Environment.to_dict()`: plain
    values all, not to be changed in place. `revision` is a digest of them, so two states
    that are the same have the same one, whoever made them and in whatever order."""

    def __init__(self, document, meshes, before=None):
        self.document = document
        # The entries whose digest is known, and it: those of the state before this one
        # that are in this one too need not be read again.
        self._digests = {} if before is None else before._digests
        # By digest: something with `arrays()`, or the path of a file.
        self._meshes = meshes
        self._revision = self._things = None

    @property
    def objects(self):
        return self.document["objects"]

    @property
    def materials(self):
        return self.document["materials"]

    @property
    def environment(self):
        return self.document["environment"]

    def with_environment(self, environment):
        """This state under another `Environment`."""
        document = {**self.document, **_under_sky(environment, _file_digest)}
        return SceneState(document, self._meshes, self)

    @property
    def around(self):
        """The environment and what its pictures are, to compare."""
        return self.document["environment"], self.document["sky"]

    @property
    def revision(self):
        if self._revision is None:
            known, digests = self._digests, {}
            for name, entry in self.objects.items():
                held = known.get(name)
                if held is None or held[0] is not entry:
                    held = entry, _digest(_contents(entry))
                digests[name] = held
            self._digests = digests
            self._revision = self._digest_without("objects")
        return self._revision

    @property
    def things(self):
        """A `revision` of all but the environment: one for the same things in any light."""
        if self._things is None:
            self.revision  # noqa: B018, it is what the digests are made for
            self._things = self._digest_without("objects", "environment", "sky")
        return self._things

    def _digest_without(self, *names):
        """Of the objects by their digests, and of the rest but for what is named."""
        rest = {name: held for name, held in self.document.items() if name not in names}
        objects = {name: digest for name, (_, digest) in self._digests.items()}
        return _digest([_contents(rest), objects])

    def arrays(self, object_id):
        """An object's mesh as numpy arrays by name: `vertices`, `normals`, `uvs`,
        `triangles`, and for each triangle `materials`, an index into the entry's
        `materials`, and `elements`, one into its `elements` or -1."""
        entry = self.objects[object_id]
        held = self._meshes[entry["mesh"]]
        if not isinstance(held, str):
            return held.arrays()
        import numpy

        with open(held, "rb") as file:
            data = file.read()
        out, start = {}, 0
        for name, kind, width, count in _ARRAYS:
            array = numpy.frombuffer(data, kind, entry[count] * width, start)
            start += array.nbytes
            out[name] = array.reshape(-1, width) if width > 1 else array
        if start != len(data):
            raise ValueError("%s is not the size the scene says" % held)
        return out

    def write(self, directory, cache="cache/meshes", prune=True):
        """Puts the state in a folder: `scene_manifest.json`, `environment.json`, and
        under `cache` each mesh as `<digest>.bin`. A mesh that is there already is not
        written again. Those of the state that was there before and not of this one are
        removed, unless `prune` is false. Returns how many meshes were written."""
        directory = os.path.abspath(os.fspath(directory))
        folder = os.path.join(directory, cache)
        os.makedirs(folder, exist_ok=True)
        stale = set()
        if prune and os.path.exists(os.path.join(directory, "scene_manifest.json")):
            try:
                before = _read_json(os.path.join(directory, "scene_manifest.json"))
                stale = {entry.get("mesh") for entry in before["objects"].values()}
            except (ValueError, KeyError, AttributeError):
                pass
        written = self._write_meshes(folder, self._meshes)
        _remove_meshes(folder, stale - self._meshes.keys() - {None})
        document = _with_files(self.document, lambda file: _relative(file, directory))
        environment = document.pop("environment")
        document["cache"] = cache
        for name, value in (
            ("scene_manifest.json", document),
            ("environment.json", environment),
        ):
            _write_json(os.path.join(directory, name), value)
        return written

    def _write_meshes(self, folder, names):
        """Writes the meshes of these digests that are not in the folder yet, and returns
        how many those were."""
        written = 0
        for name in names:
            path = os.path.join(folder, name + ".bin")
            if os.path.exists(path):
                continue
            held = self._meshes[name]
            if isinstance(held, str):
                with open(held, "rb") as file:
                    data = file.read()
            else:
                data = b"".join(
                    (
                        held.vertex_bytes(),
                        held.normal_bytes(),
                        held.uv_bytes(),
                        held.triangle_bytes(),
                        held.material_bytes(),
                        held.element_bytes(),
                    )
                )
            _write(path, data)
            written += 1
        return written

    @staticmethod
    def after(before, told, folder):
        """The state a patch's `told` leads to from `before`, with its meshes in `folder`."""
        document, meshes = dict(told["document"]), {}
        for part in ("objects", "materials"):
            document[part] = dict(before.document[part]) if told["before"] is not None else {}
            for name in told["gone"][part]:
                del document[part][name]
            document[part].update(told[part])
        if told["before"] is not None:
            meshes.update(before._meshes)
        for name in told["gone"]["meshes"]:
            meshes.pop(name, None)
        for entry in told["objects"].values():
            if entry["mesh"] is not None:
                meshes[entry["mesh"]] = os.path.join(folder, entry["mesh"] + ".bin")
        state = SceneState(document, meshes, before)
        if state.revision != told["after"]:
            raise ValueError("the scene is not the one the patch was made to lead to")
        return state

    @classmethod
    def read(cls, directory):
        """The state `write` put in a folder."""
        directory = os.path.abspath(os.fspath(directory))
        path = os.path.join(directory, "scene_manifest.json")
        document = _read_json(path)
        if document.get("format") != FORMAT or document.get("version") != VERSION:
            raise ValueError("%s is no scene this version of roadgen reads" % path)
        document["environment"] = _read_json(os.path.join(directory, "environment.json"))
        folder = os.path.join(directory, document.pop("cache"))
        document = _with_files(
            document, lambda file: os.path.normpath(os.path.join(directory, file))
        )
        names = {entry["mesh"] for entry in document["objects"].values()} - {None}
        return cls(document, {name: os.path.join(folder, name + ".bin") for name in names})


def _remove_meshes(folder, names):
    for name in names:
        path = os.path.join(folder, name + ".bin")
        if os.path.exists(path):
            os.remove(path)


def _write(path, data):
    # Under another name first: a file half written has the name of a whole one.
    partial = "%s.%d.part" % (path, os.getpid())
    with open(partial, "wb") as file:
        file.write(data)
    os.replace(partial, path)


def _relative(path, directory):
    try:
        return os.path.relpath(path, directory).replace(os.sep, "/")
    except ValueError:  # another drive
        return path.replace(os.sep, "/")


def _with_files(value, change, key=None):
    """`value` with every path of a file in it changed: whatever is called `file`, a
    look's pictures, the sky's or its six, and the folder of `textures`."""
    if isinstance(value, dict):
        return {name: _with_files(held, change, name) for name, held in value.items()}
    if key in ("skybox", "hdri") and isinstance(value, list):
        return [change(file) for file in value]
    if isinstance(value, list):
        return [_with_files(held, change) for held in value]
    if (key in ("file", "skybox", "hdri", "textures") or key in _PICTURES) and value is not None:
        return change(value)
    return value


def picture_file(camera, kind):
    """What a session's `render` calls the file of a camera's pass."""
    ending = "png" if kind in ("rgb", "semantic") else "npy"
    return "%s_%s.%s" % (camera["name"], kind, ending)


class Numbers:
    """The number that every object, and every element of the map, has in the masks: the
    same as long as there is a table of them, whatever is made, moved, unloaded or removed
    meanwhile. What is gone keeps its own, and comes back to it.

    `objects` has of each object ID its `number`, its `class` and its `elements`, as they
    were when it was last there; `elements` the number of each element ID. Both count from
    one, and nothing has zero. The numbers of the classes are the same in every scene:
    `roadgen.semantic_classes`. `path` is the file they are kept in, by `save`."""

    def __init__(self, path=None):
        self.path, self.objects, self.elements = path, {}, {}
        # Of the materials by name, which a renderer gives; and of the files of models by
        # what is in them.
        self.materials, self.assets = {}, {}
        self._given = self._saved = None
        if path is not None and os.path.exists(path):
            told = _read_json(path)
            if told.get("format") != "roadgen-ids" or told.get("version") != 1:
                raise ValueError("%s is no table of IDs this version of roadgen reads" % path)
            self.take(told)
            self._saved = self.to_dict()

    def __bool__(self):
        return bool(self.objects)

    def give(self, state):
        """Gives a number to all in a `SceneState` that has none yet."""
        if state is self._given:
            return
        seen = {} if self._given is None else self._given.objects
        for name, entry in state.objects.items():
            if seen.get(name) is entry:
                continue
            held = self.objects.get(name)
            number = len(self.objects) + 1 if held is None else held["number"]
            if held is None or held["elements"] != entry["elements"]:
                for element in entry["elements"]:
                    self.elements.setdefault(element, len(self.elements) + 1)
            if held is None or (held["class"], held["elements"]) != (
                entry["class"],
                entry["elements"],
            ):
                self.objects[name] = {
                    "number": number,
                    "class": entry["class"],
                    "elements": entry["elements"],
                }
            if entry["mesh"] is None:
                self.assets.setdefault(entry["asset"]["sha256"], len(self.assets) + 1)
        self._given = state

    def take(self, told):
        """Has the numbers of another table, in place of any there are."""
        self.objects.update(told["objects"])
        self.elements.update(told["elements"])
        self.materials.update(told.get("materials", {}))
        self.assets.update(told.get("assets", {}))
        self._given = None

    def to_dict(self, names=None):
        """The table, or what of it is of the objects `names`."""
        objects = dict(self.objects) if names is None else {n: self.objects[n] for n in names}
        elements = dict(self.elements)
        if names is not None:
            of = {element for held in objects.values() for element in held["elements"]}
            elements = {element: self.elements[element] for element in of}
        return {
            "format": "roadgen-ids",
            "version": 1,
            "objects": objects,
            "elements": elements,
            "materials": dict(self.materials),
            "assets": dict(self.assets),
        }

    def save(self):
        """Writes the table to its file, if it has one and is not as it was."""
        told = self.to_dict()
        if self.path is not None and told != self._saved:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            _write_json(self.path, told)
            self._saved = told


class ScenePatch:
    """What takes the scene from one state to another: `operations`, each a dict with its
    `op`, one of `OPERATIONS`, the `id` of the object it is on — or of the material, when
    `on` is `material` — and what is now true of it. `before` and `after` are the two
    states' revisions, and `state` is the second of them, where the meshes are.

    A patch is for a scene at `before`. One that is at `after` has had it already.
    `was` is the state at `before`, if it is known. The patches of one `SceneManager` say
    in `order` whose they are and which of them: of two, the one made later has the higher
    number, whatever the revisions are, and one that was missed can be told from one that
    is out of date.
    """

    def __init__(self, before, after, operations, state, was=None, order=None):
        self.before, self.after = before, after
        self.operations, self.state = operations, state
        self.was, self.order = was, order
        self._reaches = None

    def __bool__(self):
        return bool(self.operations)

    def __len__(self):
        return len(self.operations)

    def ids(self, *kinds):
        """The IDs operated on, by any of `kinds` or by all."""
        return [held["id"] for held in self.operations if not kinds or held["op"] in kinds]

    def counts(self):
        out = {}
        for held in self.operations:
            out[held["op"]] = out.get(held["op"], 0) + 1
        return out

    def to_dict(self):
        """The patch as plain values, for a log: its meshes by their digests."""
        return {"before": self.before, "after": self.after, "operations": self.operations}

    def told(self):
        """The patch as plain values, for a scene in another process: the objects and
        materials that are not as they were, which of them and of the meshes are gone, and
        the rest of the document. `SceneState.after` has the state again."""
        rest, parts = dict(self.state.document), {}
        gone = {"meshes": []}
        if self.was is not None:
            gone["meshes"] = list(self.was._meshes.keys() - self.state._meshes.keys())
        for part in ("objects", "materials"):
            old, new = {} if self.was is None else self.was.document[part], rest.pop(part)
            gone[part] = [name for name in old if name not in new]
            parts[part] = {
                name: held
                for name, held in new.items()
                if old.get(name) is not held and old.get(name) != held
            }
        return {
            "before": self.before,
            "after": self.after,
            "operations": self.operations,
            "gone": gone,
            **parts,
            "document": rest,
        }

    def _reach(self, before):
        """What `reached` asks of every camera: the boxes of what is changed, as it was and
        as it is; how far the shadows go; how far down; whether any of it gives light; and
        the boxes of what mirrors."""
        from .environment import Environment

        if self._reaches is not None and self._reaches[0] is before:
            return self._reaches[1]
        kinds, touched = {}, set()
        for held in self.operations:
            kinds.setdefault(held["id"], set()).add(held["op"])
            if held.get("on") == "material":
                touched.add(held["id"])
        boxes, mirrors, lit = [], [], False
        for state in (before, self.state):
            if state is None:
                continue
            looks = state.document["materials"]
            lights = {key for key, look in looks.items() if _gives_light(look)}
            clear = {key for key, look in looks.items() if _mirrors(look)}
            for name, entry in state.objects.items():
                worn = _keys(entry)
                changed = name in kinds or not touched.isdisjoint(worn)
                lit = lit or (changed and not lights.isdisjoint(worn))
                if not clear.isdisjoint(worn):
                    mirrors.append(entry["bounds"])
                if changed and not self._reshaped(kinds.get(name), before, name):
                    boxes.append(entry["bounds"])
        for name, held in kinds.items():
            if self._reshaped(held, before, name):
                boxes += _differing(name, before, self.state)
        lows = (entry["bounds"][0][2] for entry in self.state.objects.values())
        shadow = _shadow(Environment.from_dict(self.state.environment))
        self._reaches = before, (boxes, shadow, min(lows, default=0.0), lit, mirrors)
        return self._reaches[1]

    def _reshaped(self, kinds, before, name):
        """Whether an object is what it was but for some of its triangles."""
        states = before, self.state
        there = all(state is not None and name in state.objects for state in states)
        return there and kinds == {"UPDATE_MESH"}

    def __repr__(self):
        held = ", ".join("%s=%d" % item for item in self.counts().items())
        return "ScenePatch(%s)" % (held or "nothing")

    @classmethod
    def between(cls, before, after):
        """The patch from one `SceneState` to another. `before` may be `None`: nothing."""
        operations = []
        if before is not None and before.revision == after.revision:
            return cls(before.revision, after.revision, operations, after, before)
        old = before.objects if before is not None else {}
        add = operations.append
        for name in old:
            if name not in after.objects:
                add({"op": "DELETE_OBJECT", "id": name})
        if before is not None:
            for key, look in after.materials.items():
                was = before.materials.get(key)
                if was is not None and was != look:
                    pictures = ("images", "overlays", "uv_scale")
                    changed = any(was.get(part) != look.get(part) for part in pictures)
                    kind = "UPDATE_TEXTURE" if changed else "UPDATE_MATERIAL"
                    add({"op": kind, "on": "material", "id": key})
        for name, entry in after.objects.items():
            was = old.get(name)
            if was is None:
                add({"op": "CREATE_OBJECT", "id": name, "mesh": entry["mesh"]})
            elif was is not entry and was != entry:
                operations.extend(_changes(name, was, entry))
        if before is None or before.around != after.around:
            add({"op": "UPDATE_ENVIRONMENT", "id": "environment"})
        revision = before.revision if before is not None else None
        return cls(revision, after.revision, operations, after, before)


def _changes(name, was, entry):
    def differ(*keys):
        return any(was.get(key) != entry.get(key) for key in keys)

    asset, before = entry.get("asset"), was.get("asset")
    if (asset is None) != (before is None) or was["generation"] != entry["generation"]:
        yield {"op": "DELETE_OBJECT", "id": name}
        yield {"op": "CREATE_OBJECT", "id": name, "mesh": entry["mesh"]}
        return
    drawn = False
    if asset is not None and (
        asset["sha256"] != before["sha256"]
        or asset["file"] != before["file"]
        or asset.get("texture_size") != before.get("texture_size")
        or asset.get("parts") != before.get("parts")
        or (entry["mesh"] is None) != (was["mesh"] is None)
    ):
        drawn = True
        yield {"op": "REPLACE_ASSET", "id": name, "file": asset["file"]}
    elif differ("mesh"):
        drawn = True
        yield {"op": "UPDATE_MESH", "id": name, "mesh": entry["mesh"]}
    if asset is not None and any(
        asset[key] != before[key] for key in ("position", "orientation", "scale")
    ):
        place = {key: asset[key] for key in ("position", "orientation", "scale")}
        yield {"op": "UPDATE_TRANSFORM", "id": name, **place}
    if differ("materials", "own", "look") and not drawn:
        yield {"op": "UPDATE_TEXTURE", "on": "object", "id": name}
    said = differ("name", "class", "elements", "evidence", "tile", "component", "grounds")
    if said or (asset is not None and asset.get("levels") != before.get("levels")):
        yield {"op": "UPDATE_SEMANTICS", "id": name}


class DependencyGraph:
    """What each part of a scene is made from. The nodes are IR elements and objects of
    the scene by their IDs, `material:<key>`, `image:<file>` and `tile:<x>_<y>`."""

    def __init__(self, state):
        self._on = {}
        self._of = {}
        roads = {}
        for name, entry in state.objects.items():
            for element in entry["elements"]:
                self._add(name, element)
            for ground in entry.get("grounds", ()):
                self._add(name, ground)
            if "join_of" in entry:
                self._add(name, entry["join_of"])
            if "asset" in entry:
                self._add(name, "image:%s" % entry["asset"]["file"])
            for key in entry["materials"]:
                self._add(name, "material:%s" % key)
            if entry["tile"] is not None:
                self._add("tile:%d_%d" % tuple(entry["tile"]), name)
            if entry["class"] != "terrain" and entry["generation"] == "procedural":
                roads.setdefault(tuple(entry["tile"] or ()), set()).update(entry["elements"])
        # The land meets whatever stands in its square and in those round it.
        for name, entry in state.objects.items():
            if entry["class"] != "terrain" or entry["generation"] != "procedural":
                continue
            near = [()]
            if entry["tile"] is not None:
                x, y = entry["tile"]
                near = [(x + i, y + j) for i in (-1, 0, 1) for j in (-1, 0, 1)]
            for square in near:
                for element in roads.get(square, ()):
                    self._add(name, element)
        for key, look in state.materials.items():
            pictures = list(look["images"].values())
            for overlay in look["overlays"]:
                pictures += [overlay[name] for name in _PICTURES if overlay.get(name)]
            for picture in pictures:
                self._add("material:%s" % key, "image:%s" % picture["file"])

    def _add(self, node, on):
        if node != on:
            self._on.setdefault(node, set()).add(on)
            self._of.setdefault(on, set()).add(node)

    def made_from(self, node):
        """What `node` is made from, directly."""
        return sorted(self._on.get(node, ()))

    def dependents(self, *nodes):
        """Everything that may be different once any of `nodes` is, near or far."""
        seen, left = set(), list(nodes)
        while left:
            for node in self._of.get(left.pop(), ()):
                if node not in seen:
                    seen.add(node)
                    left.append(node)
        return sorted(seen)


class SceneManager:
    """Keeps the scene of a map. `state` is the one last seen; `update` looks again.

    `tile_size` cuts the generated meshes into squares of the plan that many metres
    across: what an edit changes is then the squares it is in, and `region` can leave the
    rest out. `textures` is a folder `fetch_textures` filled. `buildings` and `furniture`,
    true or false, are the map's own, as `Map.set_scene` has them: given here, they are set
    there, so that whatever the map is exported to is this scene. `environment` is an `Environment` or the name of a preset. `detail`
    is a `Detail`, for a scene that is more than can be drawn at once: `state` is then what
    that leaves of it for the cameras a scene has, and `whole` is all of it.
    """

    def __init__(
        self,
        road_map,
        tile_size=None,
        environment="clear",
        textures=None,
        buildings=None,
        furniture=None,
        region=None,
        cache=None,
        detail=None,
    ):
        from .detail import Levels
        from .environment import Environment

        if isinstance(environment, str):
            environment = Environment.preset(environment)
        self.map = road_map
        self.tile_size = None if tile_size is None else float(tile_size)
        self.environment = environment
        self.textures = None if textures is None else os.path.abspath(os.fspath(textures))
        self.buildings, self.furniture = buildings, furniture
        self.region = region
        self.looks = {}
        self.overlays = {}
        self.detail, self._eyes = detail, []
        # What everything is called in the masks.
        self.numbers = Numbers()
        self.levels = Levels(self)
        self.state = None
        # Whose its patches are, and how many there have been.
        self._name, self._count = uuid.uuid4().hex, 0
        self.cache = cache
        self._files = {}
        self._joined = {}
        # What the generated meshes were given and by what, and which those were.
        self._given = (None, None, {})
        # What the last look was at, what was seen, and the files that were read for it.
        self._seen = (None, None)
        self._read = {}

    def settings(self):
        """Everything it was told, as plain values: `from_settings` has it again."""
        return {
            "tile_size": self.tile_size,
            "environment": self.environment.to_dict(),
            "textures": self.textures,
            "region": self.region,
            "looks": copy.deepcopy(self.looks),
            "overlays": copy.deepcopy(self.overlays),
            "detail": None if self.detail is None else self.detail.to_dict(),
        }

    @classmethod
    def from_settings(cls, road_map, settings, cache=None):
        from .detail import Detail
        from .environment import Environment

        settings = dict(settings)
        if settings.get("detail") is not None:
            settings["detail"] = Detail.from_dict(settings["detail"])
        looks, overlays = settings.pop("looks", {}), settings.pop("overlays", {})
        if "environment" in settings:
            settings["environment"] = Environment.from_dict(settings["environment"])
        manager = cls(road_map, cache=cache, **settings)
        manager.looks.update(looks)
        manager.overlays.update(overlays)
        return manager

    def take_settings(self, settings):
        """Has it told what `settings` gave, and nothing else: `state` stays the scene
        last seen, so that the next `update` is from it."""
        told = SceneManager.from_settings(self.map, settings)
        for name in settings:
            setattr(self, name, getattr(told, name))

    # How it is drawn, which is for the map to say

    @property
    def buildings(self):
        """Whether the map is drawn with its buildings: `Map.set_scene`."""
        return self.map.scene()["buildings"]

    @buildings.setter
    def buildings(self, drawn):
        # It was once where a package puts them, or "omitted".
        if isinstance(drawn, str):
            if drawn not in ("in_map", "props", "omitted"):
                raise ValueError("buildings are drawn, True, or not, False: not %r" % drawn)
            drawn = drawn != "omitted"
        self.map.set_scene(buildings=drawn)

    @property
    def furniture(self):
        """Whether the map is drawn with its lights and signs: `Map.set_scene`."""
        return self.map.scene()["furniture"]

    @furniture.setter
    def furniture(self, drawn):
        self.map.set_scene(furniture=drawn)

    # What it looks like

    def set_look(
        self,
        target,
        color=None,
        roughness=None,
        metallic=None,
        image=None,
        normal_image=None,
        roughness_image=None,
        uv_scale=None,
        metallic_image=None,
        emission_image=None,
        opacity_image=None,
    ):
        """What a surface looks like, in place of what was said of it before, and without
        changing its shape. `target` is one of `roadgen.mesh_materials`, one of
        `roadgen.semantic_classes`, the ID of an element — whose triangles alone it is
        then for — or an asset's. The last of those that says something wins.

        `color` is linear RGB, and `image` a picture laid by the mesh's own UVs, which on
        generated ground are in metres along and across; `uv_scale` lays it that many
        times as large. The other pictures are of what they are called. Nothing given takes
        the look away."""
        look = {}
        if color is not None:
            look["color"] = [float(value) for value in color]
        for name, value in (
            ("roughness", roughness),
            ("metallic", metallic),
            ("uv_scale", uv_scale),
        ):
            if value is not None:
                look[name] = float(value)
        look.update(
            _pictures(
                image=image,
                normal_image=normal_image,
                roughness_image=roughness_image,
                metallic_image=metallic_image,
                emission_image=emission_image,
                opacity_image=opacity_image,
            )
        )
        self._target(target)
        if look:
            self.looks[target] = look
        else:
            self.looks.pop(target, None)

    def _target(self, name):
        from ._roadgen import mesh_materials, semantic_classes

        if name in mesh_materials():
            return "material"
        if name in semantic_classes():
            return "class"
        if name.startswith("asset/"):
            return "asset"
        if "/" in name:
            return "element"
        raise ValueError("%r is no material, no semantic class and no element's ID" % name)

    def set_overlay(
        self,
        overlay_id,
        image=None,
        position=None,
        size=None,
        heading=0.0,
        opacity=1.0,
        roughness=None,
        classes=None,
        elements=None,
        reach=2.0,
        normal=None,
        normal_image=None,
        roughness_image=None,
        metallic_image=None,
        emission_image=None,
        opacity_image=None,
    ):
        """Lays a picture on the ground, straight down: `position` is its middle on the
        map, `(x, y)` or `(x, y, z)`; `size` its width and height in metres, the top of
        the picture towards `heading`, radians anticlockwise from east, so that `pi / 2`
        is north up. Its own transparency is kept, and `opacity` multiplies it.
        `roughness` is what the ground is where the picture is: low for oil or water. The
        other pictures are of what they are called, each with its own transparency; a
        `normal_image` is of directions in the picture's frame, right, up and out of it.

        It is on what is of `classes` — whatever is walked or driven on, unless said — or
        draws one of `elements`, and with a `z`, on what is within `reach` of it: the
        road on the bridge and not the one below. With a `normal` it is laid on what faces
        that way instead, a wall, with its top up. The same `overlay_id` again is the same
        overlay, changed. No mesh is, and of what the map is exported to only this manager's
        `export_carla` has it.
        """
        from ._roadgen import semantic_classes

        position = [float(value) for value in position or ()]
        size = [float(value) for value in size or ()]
        if len(position) not in (2, 3) or len(size) != 2 or min(size) <= 0.0:
            raise ValueError("an overlay has a position and a width and a height")
        pictures = _pictures(
            image=image,
            normal_image=normal_image,
            roughness_image=roughness_image,
            metallic_image=metallic_image,
            emission_image=emission_image,
            opacity_image=opacity_image,
        )
        if not pictures:
            raise ValueError("an overlay has a picture")
        turned = {}
        if normal is not None:
            turned["normal"] = [float(value) for value in normal]
            if len(position) != 3 or len(turned["normal"]) != 3 or not any(turned["normal"]):
                raise ValueError("an overlay with a normal has a position (x, y, z)")
        unknown = set(classes or ()) - set(semantic_classes())
        if unknown:
            raise ValueError("no semantic classes %s" % sorted(unknown))
        self.overlays[str(overlay_id)] = {
            **pictures,
            **turned,
            "position": position,
            "size": size,
            "heading": float(heading),
            "opacity": float(opacity),
            "roughness": None if roughness is None else float(roughness),
            "classes": sorted(classes) if classes is not None else None,
            "elements": sorted(elements) if elements is not None else None,
            "reach": float(reach),
        }

    def remove_overlay(self, overlay_id):
        del self.overlays[overlay_id]

    # Into CARLA

    def export_carla(self, directory, sky=None, **settings):
        """Writes the CARLA package of the map as `Map.export_carla` does, whose `settings`
        it takes, with what the scene has and the map does not: the looks, the overlays and
        the environment: with `sky`, or if it is another than "clear". What it returns has
        the `notices` too, of all that is not carried."""
        from .dressing import export

        return export(self, directory, sky=sky, **settings)

    # Looking again

    def update(self, road_map=None, cameras=None, whole=False):
        """Looks at the map — another one, if given — and returns the `ScenePatch` from
        the last state to this one, which is `state` from now on. With nothing changed it
        is empty. A `detail` that has no cameras of its own goes by the `cameras`, or by
        those of the last time; `whole` has all of the scene in spite of it.

        Another map is drawn as it says itself (`Map.scene`), whatever the one before
        said."""
        if road_map is not None and road_map is not self.map:
            self.map = road_map
            self._joined = {}
        return self.advance(self.whole() if whole else self.look(cameras))

    def advance(self, state):
        """Has `state` as the last one seen, and returns the patch to it from the one
        before."""
        patch = ScenePatch.between(self.state, state)
        self._count += 1
        patch.order = self._name, self._count
        self.state = state
        return patch

    def look(self, cameras=None):
        """The scene as the map has it now, as a `SceneState`: what `detail` leaves of it
        for the `cameras`, if there is one."""
        if cameras is not None:
            self._eyes = [_plain(camera) for camera in cameras]
        whole = self.whole()
        if self.detail is None:
            return whole
        eyes = self._eyes if self.detail.cameras is None else self.detail.cameras
        return self.levels.choose(whole, self.detail, eyes)

    def whole(self):
        """All of the scene, whatever `detail` says. While nothing it is made from is
        different, neither the map's part nor a file's, it is the last one."""
        settings = self.settings()
        del settings["detail"]
        # Before looking: what is written meanwhile is looked at again.
        told = (
            id(self.map),
            self.map.revision,
            json.dumps(settings, sort_keys=True),
            self._textures(),
        )
        seen, state = self._seen
        last = state or self.state
        if seen != told or any(_written(file) != was for file, was in self._read.items()):
            # Nothing was, should this one not come to an end.
            self._seen, self._read = (None, None), {}
            state = self._look(last)
            self._seen = told, state
            self.numbers.give(state)
        return state

    def behind(self):
        """Whether the map is another than the one last looked at."""
        seen = self._seen[0]
        return seen is not None and seen[:2] != (id(self.map), self.map.revision)

    def _look(self, last):
        """The scene as a `SceneState`, with what is as it was in the `last`."""
        from ._roadgen import mesh_materials, semantic_classes

        road_map = self.map
        classes = semantic_classes()
        evidence = {name: dict(held) for name, held in road_map.evidence().items()}
        known = mesh_materials()
        base = {}
        materials = {}
        looked = self._sorted_looks()
        overlays = [self._overlay(name, held) for name, held in self.overlays.items()]

        def wear(name, looks, laid):
            """The key of a material so changed, which is among `materials` from now."""
            key = name
            for target in looks:
                key += " + " + target
            if laid:
                key += " + " + _digest([held["id"] for held in laid])[:12]
            if key not in materials:
                if name not in base:
                    base[name] = self._material(known[name])
                look = {**base[name], "overlays": laid}
                for target in looks:
                    look = self._dressed(look, self.looks[target])
                materials[key] = look
            return key

        worn = {
            target: self._dressed({"images": {}, "overlays": []}, change)
            for target, change in self.looks.items()
        }
        told = _digest([worn, overlays, evidence, self.textures, self._textures()])
        by, seen, before = self._given
        if by != told:
            seen, before = None, {}
        # Only the meshes that are not what they were are looked at.
        seen, names, different = road_map.meshes_since(
            seen,
            region=self.region,
            tile_size=self.tile_size,
        )
        given = {}
        for mesh in different:
            kind, elements = mesh.semantic_class, mesh.elements
            laid = [held for held in overlays if _under(held, kind, elements, mesh.bounds)]
            slots = mesh.materials
            whole = [kind] if kind in looked["class"] else []
            entry = {
                "name": mesh.id,
                "class": kind,
                "class_id": classes[kind],
                "generation": "procedural",
                "tile": None if mesh.tile is None else list(mesh.tile),
                "elements": elements,
                "materials": [
                    wear(name, ([name] if name in self.looks else []) + whole, laid)
                    for name in slots
                ],
                "mesh": mesh.digest,
                "bounds": [list(corner) for corner in mesh.bounds],
                "vertex_count": mesh.vertex_count,
                "triangle_count": mesh.triangle_count,
            }
            own = {
                element: [
                    wear(name, ([name] if name in self.looks else []) + whole + [element], laid)
                    for name in slots
                ]
                for element in elements
                if element in looked["element"]
            }
            if own:
                entry["own"] = own
            # Of the one thing it is, if it is one.
            if len(elements) == 1 and elements[0] in evidence:
                entry["evidence"] = evidence[elements[0]]
            was = None if last is None else last.objects.get(mesh.id)
            worn = {*entry["materials"], *(key for keys in own.values() for key in keys)}
            worn = {key: materials[key] for key in worn}
            given[mesh.id] = was if was == entry else entry, worn, mesh
        # In the map's order, whichever of them were there before.
        given = {name: given[name] if name in given else before[name] for name in names}
        self._given = told, seen, given
        objects = {name: entry for name, (entry, _, _) in given.items()}
        meshes = {entry["mesh"]: mesh for entry, _, mesh in given.values()}
        for _, worn, _ in given.values():
            materials.update(worn)
        self._assets(objects, materials, meshes, classes, evidence)
        latitude, longitude, altitude = road_map.origin
        document = {
            "format": FORMAT,
            "version": VERSION,
            "map": road_map.name,
            "origin": {"latitude": latitude, "longitude": longitude, "altitude": altitude},
            "projection": road_map.projection,
            "frame": "metres, right-handed, x east, y north, z up, about the origin",
            "tile_size": self.tile_size,
            "classes": {**classes, SKY_CLASS[0]: SKY_CLASS[1]},
            "objects": objects,
            "materials": materials,
            **_under_sky(self.environment, self._hash),
        }
        if last is not None:
            # An asset that is as it was is the entry it had, whose digest is known.
            for name in list(objects)[len(given) :]:
                was = last.objects.get(name)
                if objects[name] == was:
                    objects[name] = was
        return SceneState(document, meshes, last)

    def _textures(self):
        """What `fetch_textures` left in the folder, and when."""
        if self.textures is None or not os.path.isdir(self.textures):
            return None
        return sorted(
            (held.name, held.stat().st_mtime_ns, held.stat().st_size)
            for held in os.scandir(self.textures)
            if held.is_file()
        )

    def _sorted_looks(self):
        out = {"material": set(), "class": set(), "element": set(), "asset": set()}
        for target in self.looks:
            out[self._target(target)].add(target)
        return out

    def _material(self, material):
        look = {
            "color": list(material["color"]),
            "roughness": material["roughness"],
            "metallic": 0.0,
            "uv_scale": 1.0,
            "images": {},
            "overlays": [],
        }
        for kind, name in material["textures"].items():
            if self.textures is None:
                break
            file = os.path.join(self.textures, name)
            kind = {"diffuse": "color", "nor_gl": "normal", "rough": "roughness"}.get(kind.lower())
            if kind is not None and os.path.exists(file):
                look["images"][kind] = self._picture(file)
        return look

    def _dressed(self, look, change):
        look = {**look, "images": dict(look["images"])}
        for name in ("color", "roughness", "metallic", "uv_scale"):
            if name in change:
                look[name] = change[name]
                # A stated colour is the colour, and no picture's.
                look["images"].pop(name, None)
        for name, kind in _PICTURES.items():
            if name in change:
                look["images"][kind] = self._picture(change[name])
        return look

    def _overlay(self, name, held):
        pictures = {key: self._picture(held[key]) for key in _PICTURES if key in held}
        return {**held, "id": name, **pictures}

    def _picture(self, file):
        return {"file": file, "sha256": self._hash(file)}

    def _model(self, file):
        from ._roadgen import model_digest

        self._read[file] = _written(file)
        return {"file": file, "sha256": model_digest(file)}

    def _hash(self, file):
        """The file's digest: read again only when it was written since."""
        stamp = self._read[file] = _written(file)
        held = self._files.get(file)
        if held is None or held[0] != stamp:
            held = (stamp, _file_digest(file))
            self._files[file] = held
        return held[1]

    def _assets(self, objects, materials, meshes, classes, evidence):
        states = self.map.asset_states(self.region)
        # The meshes made for the assets are asked for only where they are not the ones
        # that were made last time.
        keys = {
            held["id"]: (held["join"], held["draped"], held["sha256"], held["file"])
            for held in states
        }
        wanted = [
            name
            for name, key in keys.items()
            if (key[0] or key[1]) and self._joined.get(name, (None,))[0] != key
        ]
        self._joined = {
            name: held for name, held in self._joined.items() if keys.get(name) == held[0]
        }
        if wanted:
            made = {name: [] for name in wanted}
            for mesh in self.map.asset_meshes(wanted, self.region):
                made[mesh.asset].append(mesh)
            for name, held in made.items():
                self._joined[name] = (keys[name], held)

        root = os.path.abspath(os.fspath(self.map.asset_root))
        for held in states:
            name = held["id"]
            own, join = None, None
            for mesh in self._joined.get(name, (None, ()))[1]:
                if mesh.generation == "join":
                    join = mesh
                elif held["draped"] is not None:
                    own = mesh
            tile = None
            if self.tile_size is not None:
                x, y, _ = held["position"]
                tile = [math.floor(x / self.tile_size), math.floor(y / self.tile_size)]
            shared = {
                "class": held["semantic_class"],
                "class_id": classes[held["semantic_class"]],
                "tile": tile,
                "elements": held["elements"],
            }
            if name in evidence:
                shared["evidence"] = evidence[name]
            entry = {
                "name": name,
                **shared,
                "generation": "external",
                "materials": [],
                "mesh": None,
                "bounds": [list(corner) for corner in held["bounds"]],
                "asset": {
                    "id": name,
                    "file": os.path.abspath(held["file"]),
                    "sha256": held["sha256"],
                    "position": list(held["position"]),
                    "orientation": list(held["orientation"]),
                    "scale": list(held["scale"]),
                    "mode": held["mode"],
                },
            }
            if held["component"] is not None:
                entry["component"] = held["component"]
            if held["collision"] is not None:
                entry["asset"]["collision"] = held["collision"]
            if held["parts"]:
                # As the masks have it: from one, and what is in none of them zero.
                place = {element: at for at, element in enumerate(held["elements"], 1)}
                entry["asset"]["parts"] = {p: place[e] for p, e in held["parts"].items()}
            if held["levels"]:
                files = {w: os.path.join(root, file) for w, file in held["levels"].items()}
                entry["asset"]["levels"] = {w: self._model(file) for w, file in files.items()}
            hung = [ground for ground in held["grounds"] if ground.startswith("asset/")]
            if hung:
                entry["grounds"] = hung
            if name in self.looks:
                entry["look"] = self._dressed({"images": {}, "overlays": []}, self.looks[name])
            if own is not None:
                self._made(entry, own, materials, meshes)
            objects[name] = entry
            if join is not None:
                entry = {
                    "name": join.name,
                    **shared,
                    "generation": "join",
                    "grounds": list(held["grounds"]),
                    "join_of": name,
                }
                self._made(entry, join, materials, meshes)
                objects["join/" + name] = entry

    def _made(self, entry, mesh, materials, meshes):
        """Fills in the entry of a mesh made for an asset, and what it is painted with."""
        entry["mesh"] = mesh.digest
        entry["bounds"] = [list(corner) for corner in mesh.bounds]
        entry["vertex_count"] = mesh.vertex_count
        entry["triangle_count"] = mesh.triangle_count
        entry["materials"] = []
        meshes[mesh.digest] = mesh
        pictures = mesh.material_images()
        looks = zip(mesh.materials, mesh.material_colors, pictures)
        for slot, (name, color, picture) in enumerate(looks):
            look = {
                "color": list(color[:3]),
                "roughness": color[3],
                "metallic": 0.0,
                "uv_scale": 1.0,
                "images": {},
                "overlays": [],
            }
            if picture is not None:
                look["images"]["color"] = self._kept(picture)
            key = "%s %d %s" % (entry.get("join_of", entry["name"]), slot, name)
            if entry["generation"] == "join":
                key = "join/" + key
            materials[key] = look
            entry["materials"].append(key)

    def _folder(self, name):
        """One for what is made and can be made again."""
        if self.cache is None:
            self.cache = tempfile.mkdtemp(prefix="roadgen-scene-")
        folder = os.path.join(os.path.abspath(os.fspath(self.cache)), name)
        os.makedirs(folder, exist_ok=True)
        return folder

    def _kept(self, data):
        """A picture that is in a model, as a file of its own."""
        folder = self._folder("images")
        digest = hashlib.sha256(data).hexdigest()
        kind = ".png" if data[:4] == b"\x89PNG" else ".jpg"
        path = os.path.join(folder, digest + kind)
        if not os.path.exists(path):
            _write(path, data)
        return {"file": path, "sha256": digest}

    # What follows from what

    def dependencies(self):
        """The `DependencyGraph` of the last state, or of all of the scene if that is what a
        `detail` left of it."""
        if self.detail is not None:
            return DependencyGraph(self.whole())
        if self.state is None:
            self.update()
        return DependencyGraph(self.state)

    def affected_cameras(self, patch, cameras, before=None, mode="fast"):
        """Those of `cameras`, `roadgen.frames.Camera`s or `blender.bev_camera`s, whose
        picture `patch` may have changed, as it is or as it was in `before`, which is the
        state the patch was made from unless another is given. The sky shows everywhere,
        and is all of them.

        `mode` is `fast`, for those that have anything it changed in the view, or the
        shadow of it; `conservative`, for those too that light may reach from it by way of
        something else, or that have in view what mirrors; or `full`, for all of them.
        That something hides the change is not looked for, in any."""
        if not patch:
            return []
        return [c for c in cameras if reached(patch, c, mode, before) is not None]


# What is reached when it may be anything in the picture.
EVERYWHERE = "everywhere"

# How far light goes from what was changed, by way of something else, and still shows: so
# many metres, and so many times as far as the thing is across.
_BOUNCE = (20.0, 2.0)
# What is less rough than this, or more metallic, shows what is somewhere else.
_MIRROR = (0.2, 0.5)
# How much more of the picture is made again than what was changed: a filter's width.
_EDGE = 4


def check_mode(mode):
    if mode not in ("full", "conservative", "fast"):
        raise ValueError("mode is full, conservative or fast, not %r" % mode)


def reached(patch, camera, mode="fast", before=None):
    """How much of a camera's picture a patch may have changed: `None` for nothing of it,
    `EVERYWHERE`, or in the mode `fast` the pixels from and to which, `(left, top, right,
    bottom)`. The arguments are `SceneManager.affected_cameras`'s."""
    check_mode(mode)
    before = patch.was if before is None else before
    if not patch:
        return None
    if mode == "full" or any(held["op"] == "UPDATE_ENVIRONMENT" for held in patch.operations):
        return EVERYWHERE
    if before is None and any(held["op"] != "CREATE_OBJECT" for held in patch.operations):
        # Where it was is not known, and it may have been in the view.
        return EVERYWHERE
    parts = _pinholes(camera)
    if len(parts) != 1 or parts[0] is not camera:
        # Which of its pixels is not worked out: a lens puts them elsewhere.
        seen = any(reached(patch, part, mode, before) is not None for part in parts)
        return EVERYWHERE if seen else None
    boxes, shadow, floor, lit, mirrors = patch._reach(before)
    planes, wide = _planes(camera), mode == "conservative"
    seen = []
    for low, high in boxes:
        if wide:
            by = _BOUNCE[0] + _BOUNCE[1] * math.dist(low, high)
            low, high = [v - by for v in low], [v + by for v in high]
        corners = _corners((low, high))
        if shadow is not None:
            fall = max(0.0, high[2] - floor)
            corners += [
                (x + shadow[0] * fall, y + shadow[1] * fall, z - fall) for x, y, z in corners
            ]
        if _in_view(planes, corners):
            seen.append(corners)
    if wide:
        seen = seen or lit or any(_in_view(planes, _corners(box)) for box in mirrors)
        return EVERYWHERE if seen else None
    return _window(camera, seen) if seen else None


def _window(camera, seen):
    """The pixels that things with those corners take up, or `EVERYWHERE` if that is most
    of them, or cannot be said since one is beside the camera."""
    view, near, _, pixel, (width, height) = _view(camera)
    points = [view(corner) for corners in seen for corner in corners]
    if any(z <= near for _, _, z in points):
        return EVERYWHERE
    across, down = zip(*(pixel(*point) for point in points))
    left, top = (max(0, math.floor(min(held) + 0.5) - _EDGE) for held in (across, down))
    right = min(width, math.ceil(max(across) + 0.5) + _EDGE)
    bottom = min(height, math.ceil(max(down) + 0.5) + _EDGE)
    if (right - left) * (bottom - top) > 0.7 * width * height:
        return EVERYWHERE
    return left, top, right, bottom


def _linear(values):
    """What a picture's sRGB numbers are as light."""
    import numpy

    return numpy.where(values <= 0.04045, values / 12.92, ((values + 0.055) / 1.055) ** 2.4)


def _encoded(light):
    """Light as the sRGB numbers of a picture."""
    import numpy

    light = numpy.clip(light, 0.0, 1.0)
    return numpy.where(light <= 0.0031308, light * 12.92, 1.055 * light ** (1 / 2.4) - 0.055)


def _existing(file):
    file = os.path.abspath(os.fspath(file))
    if not os.path.isfile(file):
        raise FileNotFoundError(file)
    return file


def _pictures(**files):
    """Those of a look's pictures that are given, by their keyword."""
    return {name: _existing(file) for name, file in files.items() if file is not None}


def _touches(bounds, region):
    low, high = bounds
    west, south, east, north = region
    return low[0] <= east and high[0] >= west and low[1] <= north and high[1] >= south


def _differing(name, before, after):
    """The box of the triangles that an object has in only one of two states: a lawn that
    is cut for a house is what it was farther off."""
    import numpy

    try:
        was, now = before.arrays(name), after.arrays(name)
    except (FileNotFoundError, KeyError):
        # It was taken up without its meshes, or was of a folder that has been written since.
        return [state.objects[name]["bounds"] for state in (before, after)]
    rows = []
    for held in (was, now):
        corners = held["triangles"].ravel()
        count = len(held["triangles"])
        parts = [held[name][corners] for name in ("vertices", "normals", "uvs")]
        parts += [held[name] for name in ("materials", "elements")]
        parts = [numpy.ascontiguousarray(part).reshape(count, -1).view("u1") for part in parts]
        row = numpy.ascontiguousarray(numpy.hstack(parts))
        rows.append(row.view("V%d" % row.shape[1]).ravel())
    alone = [
        held["vertices"][held["triangles"][~numpy.isin(row, other)]].reshape(-1, 3)
        for held, row, other in ((was, *rows), (now, *rows[::-1]))
    ]
    points = numpy.concatenate(alone)
    return [[points.min(0).tolist(), points.max(0).tolist()]] if len(points) else []


def _gives_light(look):
    return "emission" in look["images"] or any(look.get("emission") or ())


def _mirrors(look):
    if "metallic" in look["images"] or look.get("metallic", 0.0) > _MIRROR[1]:
        return True
    return "roughness" not in look["images"] and look.get("roughness", 1.0) < _MIRROR[0]


def _corners(box):
    return [(x[0], y[1], z[2]) for x in box for y in box for z in box]


def _in_view(planes, corners):
    """Whether what has those corners may be within a view's `_planes`."""
    return not any(all(plane(corner) < 0.0 for corner in corners) for plane in planes)


def _keys(entry):
    """The material of every slot of an object, for all of it and for its elements."""
    return [*entry["materials"], *(k for keys in entry.get("own", {}).values() for k in keys)]


def _worn_by(overlay, kind, elements):
    """Whether an overlay is for what is of that class and those elements, anywhere."""
    if overlay["elements"] is not None:
        return bool(set(overlay["elements"]).intersection(elements))
    return kind in (overlay["classes"] or _GROUND)


def _under(overlay, kind, elements, bounds):
    """Whether an overlay is on a mesh of that class and those elements, somewhere."""
    if not _worn_by(overlay, kind, elements):
        return False
    from .frames import frame_of

    at, (width, height) = overlay["position"], overlay["size"]
    right, up, out = frame_of(overlay)
    # How far it goes from its middle along each axis of the map; one that is said to be
    # at no height is at every.
    for axis in range(len(at)):
        half = abs(right[axis]) * width / 2 + abs(up[axis]) * height / 2
        half += abs(out[axis]) * overlay["reach"]
        if bounds[0][axis] > at[axis] + half or bounds[1][axis] < at[axis] - half:
            return False
    return True


def _shadow(environment):
    """How far a shadow goes, east and north, for each metre it falls; `None` without a
    sun over the horizon."""
    if not environment.sun or environment.sun_elevation_deg <= 0.0:
        return None
    x, y, z = environment.sun_direction()
    # No farther than a sun three degrees up casts one.
    fall = max(z, 0.05)
    return (-x / fall, -y / fall)


def _plain(camera):
    """A camera as plain values."""
    return dict(camera) if isinstance(camera, dict) else camera.to_dict()


def _camera(held):
    """A `Camera` again from its plain values; a view from above stays those."""
    from .frames import Camera

    return held if "metres_per_pixel" in held else Camera.from_dict(held)


def _pinholes(camera):
    """The cameras without a lens that see what one does: itself, if it has none."""
    from . import lens

    return [face.camera for face in lens.faces(camera)] if lens.is_distorted(camera) else [camera]


def _view(camera):
    """How a camera sees: a function that has a point of the map as the camera does, x
    right, y down and z ahead; how near and how far it sees; one that has the pixel of such
    a point, whose middle is at whole numbers; and how many pixels there are."""
    from .frames import Transform

    if isinstance(camera, dict):
        camera = _camera(camera)
    if isinstance(camera, dict):
        pose = Transform(camera["position"], camera["orientation"])
        ends = camera.get("near", 0.05), camera.get("far", 5000.0)
        pixels, size = (camera["width"], camera["height"]), camera["metres_per_pixel"]

        def pixel(x, y, z):
            return x / size + pixels[0] / 2.0 - 0.5, y / size + pixels[1] / 2.0 - 0.5
    else:
        pose, ends, pixels = camera.pose, (camera.near, camera.far), (camera.width, camera.height)

        def pixel(x, y, z):
            return camera.fx * x / z + camera.cx, camera.fy * y / z + camera.cy

    back = pose.inverse()
    rows, at = back.rotation(), back.position

    def view(point):
        return [sum(a * b for a, b in zip(row, point)) + o for row, o in zip(rows, at)]

    return view, *ends, pixel, pixels


def _planes(camera):
    """The camera's near plane, its far one and its four sides, each as a function that
    is negative outside."""
    view, near, far, pixel, (width, height) = _view(camera)

    def of(function):
        return lambda point: function(*view(point))

    # Where the middle and the edges of the picture are a metre ahead, and how far those
    # are from there two metres ahead: nothing, with no perspective.
    sides = []
    for axis, last in ((0, width - 0.5), (1, height - 0.5)):
        middle, step = pixel(0.0, 0.0, 1.0)[axis], pixel(1.0, 1.0, 1.0)[axis]
        spread = pixel(1.0, 1.0, 2.0)[axis] != step
        for edge, sign in ((-0.5, 1.0), (last, -1.0)):
            at = (edge - middle) / (step - middle)
            sides.append((axis, sign, at, spread))

    def side(axis, sign, at, spread):
        return of(lambda x, y, z: sign * ((x, y)[axis] - (at * z if spread else at)))

    ends = [of(lambda x, y, z: z - near), of(lambda x, y, z: far - z)]
    return ends + [side(*held) for held in sides]
