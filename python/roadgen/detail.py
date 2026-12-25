"""What of a large scene is drawn, and how much there is to each thing.

A map of tens of kilometres is more than a renderer holds. A `Detail` says what is loaded
of it, by where the cameras are, and what is seen from so far that a plainer mesh of it is
as good:

    manager.detail = Detail(reach=400.0, memory=4e9)
    scene.set_camera("front", camera=camera)
    scene.update()                      # what that camera sees, and what is round it

    with scene.whole():                 # everything, as it is, to measure or compare
        scene.render("evaluation/")

It is said of the scene and never of the map: `SceneManager.whole` is always all of it, and
what a project saves, compares and evaluates is that.
"""

import math
import os
import time

from . import _roadgen
from .scene import (
    SceneState,
    _camera,
    _corners,
    _in_view,
    _keys,
    _plain,
    _pinholes,
    _planes,
    _touches,
    _write,
)

#: From the finest to the coarsest. The last is not drawn.
LEVELS = ("original", "middle", "low", "proxy", "hidden")

#: What a vehicle drives by, and is drawn as it is however far away: the lanes and their
#: edges, the paint, the lights and the signs.
KEPT = ("road", "road_marking", "sidewalk", "gutter", "curb", "traffic_light", "traffic_sign")

# Those of them whose pictures say something, and stay as sharp as they are.
_SHARP = ("road_marking", "traffic_light", "traffic_sign")

# What is enough of a generated mesh's triangles, and how many metres it may be off by. Its
# open edges stay, so that a tile fits the next one whatever level that is at.
_GENERATED = {"middle": (0.5, 0.03), "low": (0.15, 0.2)}

# What a renderer is taken to need: bytes for a vertex, for a triangle and what it is found
# by, and for a texel.
_VERTEX, _TRIANGLE, _TEXEL = 48, 100, 4

# Another way to bring a model down is another file.
_MADE = "1"


class Detail:
    """What is drawn of a scene, and how.

    `cameras` are the `roadgen.frames.Camera`s or `blender.bev_camera`s it is for; without,
    those the scene has. With `reach`, tiles are loaded that a camera has in its view within
    that many metres, or that are within `around` metres of it, whichever way it looks: what
    is behind it is in mirrors and throws shadows. Without, all of them are.

    `distances` are how many metres away a thing is drawn at the `middle`, the `low` and the
    `proxy` level, for a camera whose focal length is 1000 pixels: one of twice that sees
    twice as far. `level` instead has everything at that one: `"original"` is what to
    measure by. Whatever has a class of `keep` is always as it is, and is there wherever a
    camera has it in view, beyond `reach` too.

    `triangles` and `memory`, in bytes, are what the scene may take. Beyond that the
    farthest is brought down first, a level at a time; then pictures are halved, down to 256
    texels; then the farthest is left out. `texture_size` is the most texels a picture has on
    a side to begin with. `cache` is how many bytes of made levels are kept on the disk.
    """

    def __init__(
        self,
        cameras=None,
        reach=None,
        around=100.0,
        distances=(60.0, 200.0, 600.0),
        level=None,
        keep=KEPT,
        triangles=None,
        memory=None,
        texture_size=None,
        cache=4e9,
    ):
        distances = tuple(float(far) for far in distances)
        if len(distances) != 3 or list(distances) != sorted(distances) or distances[0] < 0.0:
            raise ValueError("distances are three, each no nearer than the last: %r" % (distances,))
        if level is not None and level not in LEVELS[:-1]:
            raise ValueError("a level is one of %s, not %r" % (", ".join(LEVELS[:-1]), level))
        if keep is None:
            keep = ()
        unknown = set(keep) - set(_roadgen.semantic_classes())
        if unknown:
            raise ValueError("no such class: %s" % ", ".join(sorted(unknown)))
        if texture_size is not None and texture_size < 1:
            raise ValueError("a picture has a texel at least")
        if cameras is not None:
            cameras = [_plain(camera) for camera in cameras]
        self.cameras, self.reach, self.around = cameras, reach, around
        self.distances, self.level, self.keep = distances, level, tuple(keep)
        self.triangles, self.memory = triangles, memory
        self.texture_size, self.cache = texture_size, cache

    def to_dict(self):
        out = dict(vars(self))
        return {**out, "distances": list(self.distances), "keep": list(self.keep)}

    @classmethod
    def from_dict(cls, held):
        return cls(**held)

    def replace(self, **changes):
        return Detail(**{**self.to_dict(), **changes})

    def __eq__(self, other):
        return isinstance(other, Detail) and self.to_dict() == other.to_dict()

    __hash__ = None

    def __repr__(self):
        plain = Detail().to_dict()
        told = ("%s=%r" % held for held in self.to_dict().items() if plain[held[0]] != held[1])
        return "Detail(%s)" % ", ".join(told)


class SpatialIndex:
    """The objects of a scene by where they are: in the tiles they have, or in squares of
    `size` metres by their middles. `cells` has the names in each and the box round them."""

    def __init__(self, objects, size=100.0):
        self.objects, self.cells = objects, {}
        held = {}
        for name, entry in objects.items():
            low, high = entry["bounds"]
            at = entry["tile"]
            if at is None:
                at = [math.floor((low[axis] + high[axis]) / 2.0 / size) for axis in (0, 1)]
            held.setdefault(tuple(at), []).append(name)
        for at, names in held.items():
            boxes = [objects[name]["bounds"] for name in names]
            low = [min(box[0][axis] for box in boxes) for axis in range(3)]
            high = [max(box[1][axis] for box in boxes) for axis in range(3)]
            self.cells[at] = names, (low, high)

    def near(self, point, radius):
        """The names of what is within `radius` metres of a point, by its box."""
        return self._those(lambda box: _apart(point, box) <= radius)

    def within(self, region):
        """The names of what has a part in `(west, south, east, north)`, by its box."""
        return self._those(lambda box: _touches(box, region))

    def _those(self, wanted):
        near = (names for names, box in self.cells.values() if wanted(box))
        return [n for names in near for n in names if wanted(self.objects[n]["bounds"])]


def _apart(point, box):
    low, high = box
    return math.hypot(*(max(a - p, p - b, 0.0) for p, a, b in zip(point, low, high)))


def _farthest(point, box):
    low, high = box
    return math.hypot(*(max(abs(a - p), abs(p - b)) for p, a, b in zip(point, low, high)))


class _Eye:
    """A camera, as far as what it needs to be shown goes."""

    def __init__(self, camera):
        held = _camera(camera)
        self.planes = [_planes(part) for part in _pinholes(held)]
        self.flat = isinstance(held, dict)
        if self.flat:
            self.at = held["position"]
            # It is as far away as another would be to whom a pixel is as wide.
            self.scale = held["metres_per_pixel"] * 1000.0
        else:
            self.at, self.scale = held.pose.position, 1000.0 / max(held.fx, held.fy)

    def sees(self, box):
        corners = _corners(box)
        return any(_in_view(planes, corners) for planes in self.planes)

    def reaches(self, box, reach, around):
        near = _apart(self.at, box)
        return near <= around or ((self.flat or near <= reach) and self.sees(box))

    def far(self, box, measure=_apart):
        return self.scale if self.flat else measure(self.at, box) * self.scale


class Levels:
    """The levels of the things of one manager's scene: made when they are first wanted, and
    kept. `report` says what came of the last choice."""

    def __init__(self, manager):
        self.manager = manager
        self.report = None
        # What the last choice was between, and what it was.
        self._last = (None, None)
        # Of each object its entry and what was made of it, by level, and its entry with
        # smaller pictures; and the meshes of those.
        self._entries, self._smaller, self._meshes = {}, {}, {}
        # What each model takes, how large each picture is, and the files made or wanted
        # since the disk was last looked at.
        self._costs, self._sizes, self._files = {}, {}, set()

    def choose(self, state, detail, cameras):
        """The part of a whole scene, as a `SceneState`, that a `Detail` asks for."""
        told = detail.to_dict(), list(cameras)
        (was, before), last = self._last[0] or (None, None), self._last[1]
        if was is state and before == told:
            return last
        eyes, kept, loaded = [_Eye(camera) for camera in cameras], set(detail.keep), {}
        for names, box in SpatialIndex(state.objects).cells.values():
            # All of a cell is at one level unless a distance falls within it.
            nearest, farthest = (self._level(eyes, box, detail, how) for how in (_apart, _farthest))
            for name in self._in_reach(state, names, box, eyes, detail, kept):
                entry = state.objects[name]
                if entry["class"] in kept:
                    loaded[name] = 0
                elif nearest == farthest:
                    loaded[name] = nearest
                else:
                    loaded[name] = self._level(eyes, entry["bounds"], detail, _apart)
        chosen = {name: self._at(state, name, level) for name, level in loaded.items()}
        limit = detail.texture_size
        if detail.triangles is not None or detail.memory is not None:
            limit = self._fit(state, detail, eyes, chosen, kept)
        # In the order they had, which is the order they are drawn and numbered in.
        objects = {name: chosen[name][0] for name in state.objects if name in chosen}
        for name, entry in list(objects.items()):
            # What joins an asset to the ground is nothing without it.
            if "join_of" in entry and entry["join_of"] not in objects:
                del objects[name]
        materials = self._worn(state, objects)
        if limit is not None:
            objects, materials = self._limited(objects, materials, limit)
        meshes = {}
        for entry in objects.values():
            digest = entry["mesh"]
            if digest is not None:
                meshes[digest] = self._meshes.get(digest) or state._meshes[digest]
        document = {**state.document, "objects": objects, "materials": materials}
        out = SceneState(document, meshes, last or state)
        tally = _Tally(self, materials, objects.values())
        memory = tally.memory()
        counts = dict.fromkeys(LEVELS[:-1], 0)
        for entry in objects.values():
            counts[entry.get("level", "original")] += 1
        self.report = {
            "objects": len(objects),
            "left_out": len(state.objects) - len(objects),
            "levels": counts,
            "triangles": tally.triangles,
            "memory": memory,
            "texture_size": limit,
            "over": _over(detail, tally.triangles, memory),
        }
        self._forget(detail, objects)
        self._last = (state, told), out
        return out

    @staticmethod
    def _in_reach(state, names, box, eyes, detail, kept):
        """Those of a cell that are loaded: all of it or, beyond the reach, what is to be
        there wherever it is in view."""
        if not eyes or detail.reach is None:
            return names
        if any(eye.reaches(box, detail.reach, detail.around) for eye in eyes):
            return names
        eyes = [eye for eye in eyes if eye.sees(box)]
        objects = state.objects
        return [
            name
            for name in names
            if objects[name]["class"] in kept
            and any(eye.sees(objects[name]["bounds"]) for eye in eyes)
        ]

    @staticmethod
    def _level(eyes, box, detail, measure):
        if detail.level is not None:
            return LEVELS.index(detail.level)
        if not eyes:
            return 0
        far = min(eye.far(box, measure) for eye in eyes)
        return sum(far > distance for distance in detail.distances)

    # One thing at a level

    def _at(self, state, name, level):
        """The entry of an object at a level or at the next finer one that it has, and which
        level that is."""
        entry = state.objects[name]
        if level == 0 or entry["generation"] == "join":
            return entry, 0
        held = self._entries.get(name)
        if held is None or held[0] is not entry:
            held = self._entries[name] = entry, {0: (entry, 0)}
        made = held[1]
        if level not in made:
            finer = self._at(state, name, level - 1)
            made[level] = self._made(state, name, entry, level, finer[0]) or finer
        return made[level]

    def _made(self, state, name, entry, level, finer):
        word = LEVELS[level]
        if entry["mesh"] is not None:
            aim = _GENERATED.get(word)
            whole = state._meshes[entry["mesh"]]
            if aim is None or not hasattr(whole, "simplified"):
                return None
            external = entry["generation"] == "external"
            mesh = whole.simplified(*aim, edges=not external)
            if mesh.triangle_count > 0.8 * finer["triangle_count"]:
                return None
            self._meshes[mesh.digest] = mesh
            counts = {"vertex_count": mesh.vertex_count, "triangle_count": mesh.triangle_count}
            return {**entry, "mesh": mesh.digest, **counts, "level": word}, level
        asset = entry["asset"]
        model = asset.get("levels", {}).get(word)
        if model is None:
            model = self._model(asset, word)
            if self.cost(model)[1] > 0.8 * self.cost(finer["asset"])[1]:
                return None
        return {**entry, "asset": {**asset, **model}, "level": word}, level

    def _model(self, asset, word):
        """A model at a level: its file, made unless it is there, and the digest of it."""
        folder, parts = self.manager._folder("levels"), bool(asset.get("parts"))
        made = "%s-parts" % _MADE if parts else _MADE
        name = os.path.join(folder, "%s-%%s-%s.glb" % (asset["sha256"], made))
        file = name % word
        if not os.path.exists(file):
            for other, data in _roadgen._model_levels(asset["file"], parts).items():
                _write(name % other, data)
        self._files.add(file)
        return {"file": file, "sha256": _roadgen.model_digest(file)}

    def cost(self, model):
        """A model's vertices, its triangles, and its pictures' digests and sizes."""
        held = self._costs.get(model["sha256"])
        if held is None:
            held = self._costs[model["sha256"]] = _roadgen._model_cost(model["file"])
        return held

    def size(self, picture):
        held = self._sizes.get(picture["sha256"])
        if held is None:
            held = self._sizes[picture["sha256"]] = _roadgen._picture_size(picture["file"])
        return held or (0, 0)

    # All of them within what there is

    def _fit(self, state, detail, eyes, chosen, kept):
        """Has the farthest at coarser levels until it all fits, or there is nothing left
        to be done. Returns the most texels a picture may have."""
        materials = self._worn(state, {name: held[0] for name, held in chosen.items()})
        tally = _Tally(self, materials, (held[0] for held in chosen.values()))
        tally.limit(detail.texture_size)

        def over():
            return _over(detail, tally.triangles, tally.memory())

        far = {
            name: min((eye.far(held[0]["bounds"]) for eye in eyes), default=0.0)
            for name, held in chosen.items()
            if held[0]["class"] not in kept and held[0]["generation"] != "join"
        }
        order = sorted(far, key=lambda name: (-far[name], name))
        for level in (1, 2, 3) if detail.level is None else ():
            for name in order:
                if not over():
                    return tally.most
                was = chosen[name]
                if was[1] < level:
                    now = chosen[name] = self._at(state, name, level)
                    tally.add(was[0], -1)
                    tally.add(now[0])
        widest = tally.widest()
        while detail.memory is not None and tally.memory() > detail.memory and widest > 256:
            widest = max(widest // 2, 256)
            tally.limit(widest)
        for name in order:
            if not over():
                break
            # The ground is what everything stands on.
            if chosen[name][0]["class"] != "terrain":
                tally.add(chosen.pop(name)[0], -1)
        return tally.most

    # What they wear

    @staticmethod
    def _worn(state, objects):
        worn = {key for entry in objects.values() for key in _keys(entry)}
        return {key: look for key, look in state.materials.items() if key in worn}

    def _limited(self, objects, materials, limit):
        """The same with every picture that is larger said to be `limit` texels at most, but
        for those that say something."""
        sharp = {k for e in objects.values() if e["class"] in _SHARP for k in _keys(e)}

        def less(look):
            def changed(pictures):
                return {
                    kind: {**held, "limit": limit}
                    if _is_picture(held) and max(self.size(held)) > limit
                    else held
                    for kind, held in pictures.items()
                }

            out = {**look, "images": changed(look["images"])}
            return {**out, "overlays": [changed(overlay) for overlay in look["overlays"]]}

        out = {key: look if key in sharp else less(look) for key, look in materials.items()}
        entries, before = {}, self._smaller
        self._smaller = {}
        for name, entry in objects.items():
            changed = entry
            if entry["mesh"] is None and entry["class"] not in _SHARP:
                asset = entry["asset"]
                if any(max(size) > limit for _, size in self.cost(asset)[2]):
                    changed = {**entry, "asset": {**asset, "texture_size": limit}}
                if "look" in entry:
                    changed = {**changed, "look": less(entry["look"])}
            was = before.get(name)
            if was is not None and was[0] is entry and was[1] == changed:
                changed = was[1]
            entries[name] = changed
            self._smaller[name] = entry, changed
        return entries, out

    # What is kept

    def _forget(self, detail, objects):
        """Lets go of what was made of anything that is not loaded, and of the files that
        have not been wanted for longest."""
        self._entries = {n: held for n, held in self._entries.items() if n in objects}
        made = [entry for held in self._entries.values() for entry, _ in held[1].values()]
        used = {entry["mesh"] for entry in made}
        self._meshes = {digest: mesh for digest, mesh in self._meshes.items() if digest in used}
        if not self._files:
            return
        wanted = {entry["asset"]["file"] for entry in made if entry["mesh"] is None}
        for file in self._files:
            # When it was read is ours to say; when it was written tells that it is another.
            os.utime(file, ns=(time.time_ns(), os.stat(file).st_mtime_ns))
        self._files = set()
        folder = self.manager._folder("levels")
        held = [(h.stat().st_atime_ns, h.stat().st_size, h.path) for h in os.scandir(folder)]
        total = sum(size for _, size, _ in held)
        for _, size, file in sorted(held):
            if total <= detail.cache:
                break
            if file not in wanted:
                os.remove(file)
                total -= size


def _over(detail, triangles, memory):
    return (detail.triangles is not None and triangles > detail.triangles) or (
        detail.memory is not None and memory > detail.memory
    )


def _is_picture(held):
    return isinstance(held, dict) and "sha256" in held


class _Tally:
    """What some objects take together: a mesh or a picture that many have, once."""

    def __init__(self, levels, materials, entries):
        self.levels, self.triangles, self.most = levels, 0, None
        self._bytes, self._texels = 0, 0.0
        # How many there are of each mesh or model, and of each picture with its size.
        self._shapes, self._pictures = {}, {}
        for look in materials.values():
            pictures = [look["images"], *look["overlays"]]
            for held in (held for kinds in pictures for held in kinds.values()):
                if _is_picture(held):
                    self._picture(held["sha256"], levels.size(held), held.get("limit"), 1)
        for entry in entries:
            self.add(entry)

    def add(self, entry, times=1):
        """Counts an object, or with -1 no longer does."""
        if entry["mesh"] is not None:
            shape, pictures, limit = entry["mesh"], (), None
            vertices, triangles = entry["vertex_count"], entry["triangle_count"]
        else:
            asset = entry["asset"]
            shape, limit = asset["sha256"], asset.get("texture_size")
            vertices, triangles, pictures = self.levels.cost(asset)
        self.triangles += times * triangles
        if self._counted(self._shapes, shape, times):
            self._bytes += times * (vertices * _VERTEX + triangles * _TRIANGLE)
        for digest, size in pictures:
            self._picture(digest, size, limit, times)

    def _picture(self, digest, size, limit, times):
        if self._counted(self._pictures, (digest, size, limit), times):
            self._texels += times * self._drawn(size, limit)

    @staticmethod
    def _counted(counts, key, times):
        """Counts, and says whether that was the first or the last of them."""
        was = counts.get(key, 0)
        counts[key] = was + times
        return was == 0 or was + times == 0

    def _drawn(self, size, limit):
        most = min((held for held in (limit, self.most) if held is not None), default=None)
        share = 1.0 if most is None else min(1.0, most / max(*size, 1))
        return size[0] * size[1] * share * share

    def limit(self, most):
        """Has no picture larger than that many texels."""
        self.most = most
        there = (key for key, count in self._pictures.items() if count)
        self._texels = sum(self._drawn(size, limit) for _, size, limit in there)

    def widest(self):
        there = (max(size) for (_, size, _), count in self._pictures.items() if count)
        most = max(there, default=0)
        return most if self.most is None else min(most, self.most)

    def memory(self):
        return int(self._bytes + self._texels * _TEXEL)
