"""What the photographs of a drive show of the scene, as pictures laid on its meshes.

    look = Appearance(manager, "place/appearance")
    look.add_ground("crossing", position=(40, 0, 0), size=(20, 20), pixel=0.02)
    for camera, file in log:
        look.observe(Observation(camera, file, mask=no_cars(file)))
    look.balance()          # one exposure and one white for all of them
    look.apply()            # overlays and looks of the scene; no vertex is moved

A canvas is a picture with a place: every texel knows which point of which mesh it is. A
photograph is projected on it through the meshes, so that a wall is not painted on the
road behind it. The canvas keeps the best few views of each texel and not what they came
to, so that one drive can be added to another, one photograph taken out again, and how
they are put together changed, without going back to the log.

A texel nobody photographed stays unobserved: it is transparent, and what is under it is
what the map says. What fills it, if anything is to, is given from outside — see
`complete` — and is told apart from what was seen for as long as it is there.
"""

import hashlib
import io
import itertools
import math
import os
import tempfile

from . import _roadgen, lens
from .evaluate import Surface, _numbers, _numpy, _picture
from .frames import Camera, frame_of
from .scene import (
    _LIGHT,
    _PICTURES,
    _digest,
    _encoded,
    _file_digest,
    _linear,
    _read_json,
    _touches,
    _under,
    _worn_by,
    _write,
    _write_json,
)

__all__ = ["Appearance", "Canvas", "Observation"]

#: What may be observed, and the numbers it takes a pixel. `color` and `emission` are as a
#: photograph has them, sRGB; the others are plain numbers from 0 to 1. A `normal` is one
#: in the camera's own frame, `x` right, `y` down, `z` away, from -1 to 1 as 0 to 1.
CHANNELS = {"color": 3, "normal": 3, "roughness": 1, "metallic": 1, "emission": 3, "opacity": 1}

# What `Canvas.state` says of a texel.
NOTHING, UNOBSERVED, OBSERVED, COMPLETED = range(4)

# A surface seen flatter than this is a smear, and not looked at.
_FLATTEST = 0.08
# Of `blend`: how far a view may be from the median, as a picture has it, and still be of the
# same thing; and over how many metres a colour is of all the views.
_AGREES, _ROUND = 0.15, 0.5
_LARGEST = 8192


class Observation:
    """A photograph, and what is known of it.

    `image` is a file or an array of rows, of the camera's size; one that a lens distorts is
    undistorted here, and so is all that comes with it. `images` are
    the other channels, by name, from whatever estimates them. `mask` is true, or up to 1,
    where the picture may be used: not on a vehicle or a pedestrian. `labels` is a picture
    of class numbers instead, those of `exclude` not being used. `depth` is how far along
    the camera's `z` things were, in metres, if something measured it, and 0 or nan where
    it did not: what stood before the surface is then left out, whatever it was. `quality`
    is what this photograph counts beside another. `name` tells it from the others, and
    observing one of a name again is in place of the first."""

    def __init__(
        self,
        camera,
        image=None,
        images=None,
        mask=None,
        labels=None,
        exclude=(),
        depth=None,
        quality=1.0,
        name=None,
        source="measured",
    ):
        self.taken_by = camera if isinstance(camera, Camera) else Camera.from_dict(camera)
        self.camera = self.taken_by
        if lens.is_distorted(self.taken_by):
            self.camera = lens.undistorted(self.taken_by)
        self.images = dict(images or {})
        if image is not None:
            self.images["color"] = image
        unknown = set(self.images) - set(CHANNELS)
        if unknown or not self.images:
            raise ValueError("an observation is of some of %s" % ", ".join(CHANNELS))
        self.mask, self.labels, self.exclude = mask, labels, tuple(exclude)
        self.depth, self.quality = depth, float(quality)
        self.source = str(source)
        if name is None:
            name = self.camera.name
            if self.camera.time is not None:
                name = "%s@%.6f" % (name, self.camera.time)
        self.name = str(name)
        if not self.quality > 0.0:
            raise ValueError("a quality is more than 0; leave the photograph out")

    def picture(self, channel):
        """One of the pictures, as rows of columns of numbers from 0 to 1."""
        held = _picture(self.images[channel])
        if held.shape[2] < CHANNELS[channel]:
            held = held.repeat(3, axis=2)
        return self._sized(held[..., : CHANNELS[channel]], channel).astype("f4")

    def usable(self):
        """How far each pixel may be used, from 0 to 1."""
        numpy = _numpy()
        out = numpy.ones((self.camera.height, self.camera.width), "f4")
        if self.camera is not self.taken_by:
            out[~lens.covers(self.taken_by, self.camera)] = 0.0
        if self.mask is not None:
            out *= self._sized(_picture(self.mask)[..., 0], "mask").astype("f4")
        if self.labels is not None:
            labels = self.labels
            if isinstance(labels, (str, os.PathLike)):
                labels = _numbers(labels)
            out[numpy.isin(self._sized(numpy.asarray(labels), "labels"), self.exclude)] = 0.0
        return out

    def _sized(self, picture, what):
        if picture.shape[:2] != (self.camera.height, self.camera.width):
            raise ValueError(
                "the %s of %r is %d by %d and its camera %d by %d"
                % (what, self.name, *picture.shape[1::-1], self.camera.width, self.camera.height)
            )
        if self.camera is self.taken_by:
            return picture
        kind = "rgb" if what in CHANNELS else "semantic"
        return lens.remap(picture, self.taken_by, self.camera, kind)

    def told(self):
        """Where it is from, for whoever asks later what a texture was made of."""
        files = {
            name: {"file": os.path.basename(os.fspath(held)), "sha256": _file_digest(held)}
            for name, held in self.images.items()
            if isinstance(held, (str, os.PathLike))
        }
        return {
            "camera": self.camera.to_dict(),
            "channels": sorted(self.images),
            "files": files,
            "quality": self.quality,
            "source": self.source,
        }


class Canvas:
    """A picture whose every texel is a point of the scene: `points` and `normals` on the
    map, `there` where there is a surface at all. Made by `Appearance.add_…`."""

    #: What a texel nobody saw is, by channel, or `None` for what is under the picture.
    under = None

    def __init__(self, name, about, shape, keep):
        self.name, self.about, self.keep = name, about, int(keep)
        self.shape = tuple(int(value) for value in shape)
        if min(self.shape) < 1 or max(self.shape) > _LARGEST or self.keep < 1:
            raise ValueError(
                "%r is %d by %d texels: a canvas has up to %d on a side"
                % (name, *self.shape[::-1], _LARGEST)
            )
        self.held = {}
        self.points = self.normals = self.there = None
        # Its pictures as they were written last, by the keyword of a look, and what they
        # say of each texel, by channel.
        self.pictures, self.states = {}, {}
        # Whether the scene has them, and not something that was there before.
        self.worn = False
        # Whether they are to be written again, and this to be saved.
        self.changed = self.unsaved = True

    def touch(self):
        self.changed = self.unsaved = True

    # What it is of

    def _on(self, surface, normals, triangle, there, points, pitch):
        """Says which triangle of a surface each texel is, and where: its point, its
        normal, how wide it is in metres, and which of the elements `names` it draws."""
        numpy = _numpy()
        self.points, self.there, self.pitch = points, there, pitch
        self.normals = numpy.zeros((*self.shape, 3), "f4")
        self.normals[there] = normals[triangle[there]]
        # The corners of the box it is in, if it is anywhere.
        ends = [points[there].min(axis=0), points[there].max(axis=0)] if there.any() else []
        self.corners = numpy.array(list(itertools.product(*zip(*ends))) if ends else [])
        self.corners = self.corners.reshape(-1, 3)
        self.elements = numpy.full(self.shape, -1, "i4")
        used, inverse = numpy.unique(triangle[there], return_inverse=True)
        names, owners = {}, []
        for element in map(surface.element_of, used.tolist()):
            owners.append(-1 if element is None else names.setdefault(element, len(names)))
        self.elements[there] = numpy.array(owners, "i4")[inverse.reshape(-1)]
        self.names = list(names)
        self.digests = _digests(surface.meshes)

    # What was seen of it

    def _slots(self, channel):
        numpy = _numpy()
        if channel not in self.held:
            slots = (self.keep, *self.shape)
            self.held[channel] = {
                "values": numpy.zeros((*slots, CHANNELS[channel]), "u1"),
                "weights": numpy.zeros(slots, "f4"),
                "sources": numpy.full(slots, -1, "i4"),
            }
        return self.held[channel]

    def forget(self, source=None, where=None):
        """Takes out what came from one observation, or what was seen `where`. Returns the
        observations there was something of."""
        numpy, found = _numpy(), set()
        for held in self.held.values():
            if where is None:
                its = held["sources"] == source
            else:
                its = where & (held["sources"] >= 0)
            found.update(numpy.unique(held["sources"][its]).tolist())
            held["weights"][its], held["sources"][its] = 0.0, -1
        if found:
            self.touch()
        return found

    def add(self, channel, where, values, weights, source):
        """Keeps views of the texels `where`, each in place of the worst there is."""
        numpy = _numpy()
        held = self._slots(channel)
        rows, columns = where
        worst = held["weights"][:, rows, columns].argmin(axis=0)
        better = weights > held["weights"][worst, rows, columns]
        at = worst[better], rows[better], columns[better]
        held["values"][at] = numpy.clip(numpy.rint(values[better] * 255.0), 0, 255)
        held["weights"][at] = weights[better]
        held["sources"][at] = source
        if better.any():
            self.touch()

    def seen(self, channel="color"):
        """Where a channel was observed."""
        if channel not in self.held:
            return _numpy().zeros(self.shape, bool)
        return (self.held[channel]["weights"] > 0.0).any(axis=0)

    def state(self, channel="color"):
        """What each texel is: 0 no surface, 1 unobserved, 2 observed. In `states` and in
        what `Appearance.maps` returns, 3 is completed by something that did not see it."""
        numpy = _numpy()
        out = numpy.where(self.there, UNOBSERVED, NOTHING).astype("u1")
        out[self.seen(channel)] = OBSERVED
        return out

    def merged(self, channel, how="median", gains=None):
        """What the views of each texel come to, from 0 to 1 as the pictures were, and 0
        where there is none. `how` is `median`, by weight, which one view of a car that
        went by does not change; `mean`; `best`, the one of most weight; or `blend`, the
        fine detail of the best of those that agree with the median, on the mean of them all
        over half a metre round it: as sharp as one view, with no line where another begins.
        `gains` are what the light of each observation is multiplied by."""
        numpy = _numpy()
        out = numpy.zeros((*self.shape, CHANNELS[channel]), "f4")
        rows, columns = numpy.nonzero(self.seen(channel))
        if not len(rows):
            return out
        held = self.held[channel]
        values = held["values"][:, rows, columns]
        weights = held["weights"][:, rows, columns]
        lit = channel in _LIGHT
        numbers = numpy.arange(256) / 255.0
        values = (_linear(numbers) if lit else numbers).astype("f4")[values]
        if lit:
            if gains is not None and channel == "color":
                values = values * gains[held["sources"][:, rows, columns]]
        if how == "blend" and channel != "normal":
            values = self._blended(
                values, weights, held["sources"][:, rows, columns], rows, columns
            )
        elif how == "best":
            best = weights.argmax(axis=0)
            values = values[best, numpy.arange(len(rows))]
        elif how == "mean" or channel == "normal":
            values = (values * weights[..., None]).sum(axis=0) / weights.sum(axis=0)[:, None]
        elif how == "median":
            values = _median(values, weights)
        else:
            raise ValueError("views are put together by median, mean, best or blend")
        if channel == "normal":
            values = _shown(_unit(values * 2.0 - 1.0))
        out[rows, columns] = _encoded(values) if lit else values
        return out

    def _blended(self, values, weights, sources, rows, columns):
        numpy = _numpy()
        middle, each = _median(values, weights), numpy.arange(len(rows))
        # One that has something else there, a car, is not the best however near it was.
        off = numpy.abs(_encoded(values) - _encoded(middle)).max(axis=2)
        agrees = (off < _AGREES) & (weights > 0.0)
        shares = numpy.where(agrees, weights, 0.0)
        best = shares.argmax(axis=0)
        chosen = numpy.where(agrees[best, each], sources[best, each], -1)
        mean = (values * shares[..., None]).sum(axis=0)
        mean = numpy.where(
            agrees.any(axis=0)[:, None],
            mean / numpy.maximum(shares.sum(axis=0), 1e-12)[:, None],
            middle,
        )
        out = middle.copy()  # where none agrees with it
        reach = numpy.median(self.pitch[rows, columns])
        reach = int(numpy.clip(round(_ROUND / max(reach, 1e-6)), 2, 256))
        for source in numpy.unique(chosen[chosen >= 0]).tolist():
            mine = chosen == source
            # The part of the canvas that it is taken for, and what is round that.
            top, low = max(rows[mine].min() - reach, 0), rows[mine].max() + reach + 1
            left, right = max(columns[mine].min() - reach, 0), columns[mine].max() + reach + 1
            its = (sources == source) & agrees
            near = (rows >= top) & (rows < low) & (columns >= left) & (columns < right)
            near &= its.any(axis=0)
            slot = its.argmax(axis=0)
            size = min(low, self.shape[0]) - top, min(right, self.shape[1]) - left
            there = numpy.zeros(size, bool)
            there[rows[near] - top, columns[near] - left] = True
            # How far it is from the mean, but for what is fine.
            apart = numpy.zeros((*size, values.shape[2]), "f4")
            apart[there] = (mean - values[slot, each])[near]
            apart = _smooth(apart, there, reach)
            at = rows[mine] - top, columns[mine] - left
            out[mine] = values[best[mine], each[mine]] + apart[at]
        return numpy.maximum(out, 0.0)


class PlaneCanvas(Canvas):
    """One laid on the ground or a wall, which the scene wears as an overlay."""

    def of(self, meshes):
        """Those of the meshes it is on."""
        return [
            mesh
            for mesh in meshes
            if mesh.generation == "procedural"
            and _under(self.about, mesh.semantic_class, mesh.elements, mesh.bounds)
        ]

    def lay(self, meshes):
        """Has it be on what there is of these meshes now."""
        numpy = _numpy()
        about, (rows, columns) = self.about, self.shape
        right, up, normal = (numpy.array(axis) for axis in frame_of(about))
        middle, (width, height) = numpy.array(about["position"]), about["size"]
        reach = about["reach"]
        surface = Surface(self.of(meshes))
        off = surface.vertices - middle
        flat = numpy.stack(
            [
                (off @ right / width + 0.5) * columns - 0.5,
                (0.5 - off @ up / height) * rows - 0.5,
                -(off @ normal),
            ],
            axis=1,
        )
        away = flat[surface.triangles, 2]
        normals = _normals(surface.vertices, surface.triangles)
        kept = (away.min(axis=1) <= reach) & (away.max(axis=1) >= -reach)
        kept &= normals @ normal > 1e-3
        triangle, depth = _seen(flat, surface.triangles[kept], columns, rows)
        there = (triangle >= 0) & (numpy.abs(depth) <= reach)
        triangle = numpy.where(there, numpy.flatnonzero(kept)[triangle] if kept.any() else 0, 0)
        across = ((numpy.arange(columns) + 0.5) / columns - 0.5) * width
        along = (0.5 - (numpy.arange(rows) + 0.5) / rows) * height
        points = (
            middle
            + across[None, :, None] * right
            + along[:, None, None] * up
            - numpy.where(there, depth, 0.0)[..., None] * normal
        )
        pitch = numpy.full(self.shape, max(width / columns, height / rows), "f4")
        self._on(surface, normals, triangle, there, points, pitch)

    def frame(self, where):
        """The right, the up and the way out of the picture, as the overlay is laid."""
        return frame_of(self.about)

    def wear(self, manager):
        if self.pictures:
            about = {key: held for key, held in self.about.items() if key != "kind"}
            manager.set_overlay(self.name, **self.pictures, **about)
        elif self.worn:
            manager.overlays.pop(self.name, None)
        self.worn = bool(self.pictures)


class AssetCanvas(Canvas):
    """One in an asset's own UVs, which the asset wears as its look."""

    def of(self, meshes):
        asset = self.about["asset"]
        return [mesh for mesh in meshes if mesh.asset == asset and mesh.generation == "external"]

    def lay(self, meshes):
        numpy = _numpy()
        asset, (rows, columns) = self.about["asset"], self.shape
        meshes = self.of(meshes)
        if not meshes:
            raise KeyError(asset)
        surface = Surface(meshes)
        uvs = numpy.concatenate([mesh.arrays()["uvs"] for mesh in meshes])
        if uvs.min() < -1e-6 or uvs.max() > 1.0 + 1e-6 or not numpy.ptp(uvs, axis=0).all():
            raise ValueError("%s has UVs that go beyond one picture, or none" % asset)
        flat = numpy.stack(
            [
                uvs[:, 0] * columns - 0.5,
                (1.0 - uvs[:, 1]) * rows - 0.5,
                numpy.zeros(len(uvs)),
            ],
            axis=1,
        )
        triangles = surface.triangles
        corners = flat[triangles]
        sides = corners[:, 1:, :2] - corners[:, :1, :2]
        area = sides[:, 0, 0] * sides[:, 1, 1] - sides[:, 0, 1] * sides[:, 1, 0]
        apart = numpy.arange(len(triangles)).repeat(3)
        # Each triangle by itself, once nearest and once farthest, to find what is on top
        # of something else in the picture.
        single = corners.reshape(-1, 3)
        own = numpy.arange(len(single), dtype="<u4").reshape(-1, 3)
        single[:, 2] = apart
        first, _ = _seen(single, own, columns, rows)
        single[:, 2] = -apart
        last, _ = _seen(single, own, columns, rows)
        there = first >= 0
        shared = float((first != last).sum()) / max(1, int(there.sum()))
        # A texel on the side of two is of both; that is no more than a few.
        if shared > 0.1:
            raise ValueError(
                "%.0f%% of the picture of %s is of more than one part of it: unwrap it first"
                % (100 * shared, asset)
            )
        triangle = numpy.where(there, first, 0)
        places = surface.vertices[triangles]
        edges = places[:, 1:] - places[:, :1]
        # How far a step to the right in the picture goes on each triangle, and one down.
        whole = numpy.where(area == 0.0, 1.0, area)[:, None]
        right = (edges[:, 0] * sides[:, 1, 1:] - edges[:, 1] * sides[:, 0, 1:]) / whole
        down = (edges[:, 1] * sides[:, 0, :1] - edges[:, 0] * sides[:, 1, :1]) / whole
        column, row = numpy.meshgrid(numpy.arange(columns), numpy.arange(rows))
        x, y = column - corners[triangle, 0, 0], row - corners[triangle, 0, 1]
        points = (
            places[triangle, 0] + x[..., None] * right[triangle] + y[..., None] * down[triangle]
        )
        pitch = numpy.linalg.norm(right, axis=1)[triangle].astype("f4")
        normals = _normals(surface.vertices, triangles)
        self._on(surface, normals, triangle, there, points, pitch)
        # Rows go down, so a picture that is not on it as in a mirror has them clockwise.
        right = _unit(right)
        up = numpy.cross(normals, right) * numpy.where(area < 0.0, 1.0, -1.0)[:, None]
        self.right, self.up = right[triangle], up[triangle]
        self.under = {**_PLAIN, **_own_look(surface, triangle)}

    def frame(self, where):
        """The right, the up and the way out of the picture on each triangle."""
        return self.right[where], self.up[where], self.normals[where]

    def wear(self, manager):
        if self.pictures:
            manager.set_look(self.about["asset"], **self.pictures)
        elif self.worn:
            manager.looks.pop(self.about["asset"], None)
        self.worn = bool(self.pictures)


class Appearance:
    """The canvases of a scene and the photographs laid on them, kept in `folder` if one
    is given. `manager` is a `SceneManager`, or a `Project`'s: `project.manager`.

    What is beyond geometry comes from outside, as functions. Each of `prepare` is given
    every observation and returns one: with a mask of what moves, without its shadows, at
    another exposure. Each of `complete` is given `(canvas, maps, state)`, the pictures by
    channel and what `Canvas.state` says, and returns pictures by channel: an inpainted
    `color`, a `roughness` guessed from it. What was observed is kept as it was observed,
    and the rest is marked as completed."""

    def __init__(self, manager, folder=None, prepare=(), complete=(), how="median"):
        self.manager, self.how = manager, how
        self.folder = None if folder is None else os.path.abspath(os.fspath(folder))
        self.prepare, self.complete = list(prepare), list(complete)
        self.take_up()

    # Where it is painted

    def add_ground(self, name, position, size, heading=math.pi / 2, pixel=0.02, **which):
        """A canvas on the ground, seen from straight above: `position` is its middle,
        `size` its width and height in metres, the top towards `heading`, as an overlay's.
        Without a `z` it is on the uppermost there. `classes`, `elements` and `reach` say
        what of the scene it is of, as in `SceneManager.set_overlay`."""
        position = [float(value) for value in position]
        if len(position) == 2:
            position.append(self._height(position, which))
        return self._add_plane(name, position, size, (0.0, 0.0, 1.0), heading, pixel, **which)

    def add_wall(self, name, position, size, normal, pixel=0.02, classes=("building",), **which):
        """A canvas on something upright, seen from where `normal` points to: a front of a
        building, the parapet of a bridge. Its top is up."""
        return self._add_plane(
            name, position, size, normal, 0.0, pixel, classes=classes, **{"reach": 0.5, **which}
        )

    def _add_plane(
        self,
        name,
        position,
        size,
        normal,
        heading,
        pixel,
        classes=None,
        elements=None,
        reach=2.0,
        keep=6,
    ):
        size = [float(value) for value in size]
        if not pixel > 0.0 or min(size) <= 0.0:
            raise ValueError("a canvas has a size and texels of one")
        about = {
            "kind": "plane",
            "position": [float(value) for value in position],
            "size": size,
            "normal": [float(value) for value in normal],
            "heading": float(heading),
            "classes": None if classes is None else sorted(classes),
            "elements": None if elements is None else sorted(elements),
            "reach": float(reach),
        }
        shape = [max(1, round(length / pixel)) for length in size[::-1]]
        return self._put(PlaneCanvas(name, about, shape, keep))

    def add_asset(self, asset, pixels=1024, name=None, keep=6):
        """A canvas that is the picture of an asset's own UVs, in place of the model's.
        They have to give every part of it a place of its own in the picture."""
        about = {"kind": "asset", "asset": asset}
        name = name if name is not None else asset
        return self._put(AssetCanvas(name, about, (pixels, pixels), keep))

    def _put(self, canvas):
        if canvas.name in self.canvases:
            raise ValueError("there is a canvas called %r" % canvas.name)
        canvas.lay(self._meshes()[0])
        if not canvas.there.any():
            raise ValueError("there is nothing of the scene under the canvas %r" % canvas.name)
        self.canvases[canvas.name] = canvas
        return canvas

    def remove(self, name):
        """Takes a canvas away, and what `apply` put in the scene for it."""
        canvas = self.canvases.pop(name)
        canvas.pictures = {}
        canvas.wear(self.manager)

    # The scene it is of

    def _meshes(self):
        """The scene's meshes with its assets', and one `Surface` of them all."""
        manager = self.manager
        if self._scene is None or self._scene[0] != manager.map.revision:
            meshes = manager.map.meshes(
                buildings=manager.buildings, furniture=manager.furniture, assets=True
            )
            self._scene = manager.map.revision, meshes, Surface(meshes)
        return self._scene[1:]

    def _height(self, position, which):
        numpy = _numpy()
        about = {"classes": None, "elements": None, **which}
        surface = Surface(
            mesh
            for mesh in self._meshes()[0]
            if mesh.generation == "procedural"
            and _touches(mesh.bounds, (*position, *position))
            and _worn_by(about, mesh.semantic_class, mesh.elements)
        )
        above = numpy.array([[*position, 1e5]])
        # Asked from high up, what is under a point is the uppermost.
        height = surface.measure(above)["height"][0]
        if not numpy.isfinite(height):
            raise ValueError("there is no ground at %s" % (tuple(position),))
        return float(height)

    # What was seen

    def observe(self, observation, tolerance=0.05):
        """Lays a photograph on every canvas it shows some of, and returns how many texels
        of each it saw. What is hidden by a mesh, more than `tolerance` off the surface,
        is not painted, and neither is the pixel beside it."""
        for change in self.prepare:
            observation = change(observation)
        camera, name = observation.camera, observation.name
        self.forget(name)
        canvases = [canvas for canvas in self.canvases.values() if _may_see(camera, canvas.corners)]
        if not canvases:
            return {}
        sight = _Sight(camera, self._meshes()[1], observation, tolerance)
        pictures = {
            channel: _levels(observation.picture(channel)) for channel in observation.images
        }
        number = self._numbers.setdefault(name, len(self._numbers))
        out = {}
        for canvas in canvases:
            found = sight.of(canvas)
            if found is None:
                continue
            where, u, v, level, weights = found
            for channel, levels in pictures.items():
                values = _sampled(levels, u, v, level)
                if channel == "normal":
                    values = self._turned(canvas, where, camera, values)
                canvas.add(channel, where, values, weights, number)
            out[canvas.name] = len(weights)
        if out:
            self.observations[name] = observation.told()
        return out

    def _turned(self, canvas, where, camera, values):
        """Normals from the camera's frame to the picture's: right, up and out of it."""
        numpy = _numpy()
        rotation = numpy.array(camera.pose.rotation())
        normals = _unit(values * 2.0 - 1.0) @ rotation.T
        return _shown(
            numpy.stack([(normals * axis).sum(axis=1) for axis in canvas.frame(where)], axis=1)
        )

    def _names(self):
        return {number: name for name, number in self._numbers.items()}

    def forget(self, name):
        """Takes one observation out of every canvas, and returns which had some of it.
        A view that it had pushed out does not come back by itself."""
        self.observations.pop(name, None)
        self.gains.pop(name, None)
        number = self._numbers.get(name)
        return [
            canvas.name
            for canvas in self.canvases.values()
            if number is not None and canvas.forget(number)
        ]

    def balance(self, reference=None, least=50):
        """Finds what the light of each photograph is to be multiplied by, red, green and
        blue, for them to agree where they show the same: one exposure and one white.
        `reference` is the one that is left as it is; without it the middle of all is.

        Two are compared by the median over the texels both show, `least` of them or more.
        Those that nothing connects are each by themselves. Returns the gains by name."""
        numpy = _numpy()
        names = self._names()
        pairs = {}
        for canvas in self.canvases.values():
            for (a, b), ratios in _overlaps(canvas):
                pairs.setdefault((a, b), []).append(ratios)
        used = sorted(self._numbers[name] for name in self.observations)
        if reference is not None and reference not in self.observations:
            raise KeyError(reference)
        place = {number: index for index, number in enumerate(used)}
        if not used:
            return {}
        # The least squares of what each pair says, and a little towards 1 for each, which
        # only decides what nothing else does.
        whole, sides = numpy.eye(len(used)) * 1e-6, numpy.zeros((len(used), 3))
        for (a, b), held in pairs.items():
            ratios = numpy.concatenate(held)
            if len(ratios) < least:
                continue
            a, b, weight = place[a], place[b], min(len(ratios), 10000) / 100.0
            whole[[a, b], [a, b]] += weight
            whole[[a, b], [b, a]] -= weight
            middle = weight * numpy.median(ratios, axis=0)
            sides[a] -= middle
            sides[b] += middle
        logs = numpy.linalg.solve(whole, sides)
        if reference is not None:
            logs = logs - logs[place[self._numbers[reference]]]
        gains = {
            names[number]: [float(value) for value in numpy.exp(logs[index])]
            for number, index in place.items()
        }
        # Those there is another gain for now, by more than a picture can show.
        moved = [
            self._numbers[name]
            for name, gain in gains.items()
            if not numpy.allclose(gain, self.gains.get(name, (1, 1, 1)), rtol=1e-3, atol=0)
        ]
        self.gains.update((names[number], gains[names[number]]) for number in moved)
        for canvas in self.canvases.values():
            held = canvas.held.get("color")
            if moved and held is not None and numpy.isin(held["sources"], moved).any():
                canvas.touch()
        return {name: self.gains.get(name, [1.0, 1.0, 1.0]) for name in gains}

    def follow(self):
        """Has the canvases be where the scene is now, after the map was edited. What was
        seen of a texel that is somewhere else now is let go of, and of no other. Returns,
        for each canvas that moved, how many texels did and which observations it had:
        those to `observe` again. The canvas of an asset that is gone goes too."""
        numpy = _numpy()
        names = self._names()
        out = {}
        for canvas in list(self.canvases.values()):
            meshes = canvas.of(self._meshes()[0])
            if canvas.digests == _digests(meshes):
                continue
            points, normals, there = canvas.points, canvas.normals, canvas.there
            if not meshes and canvas.about["kind"] == "asset":
                self.remove(canvas.name)
                continue
            canvas.lay(meshes)
            canvas.unsaved = True
            off = numpy.linalg.norm(canvas.points - points, axis=2) > canvas.pitch / 2
            off |= (canvas.normals * normals).sum(axis=2) < 0.99
            off = (off & there & canvas.there) | (there != canvas.there)
            if not off.any():
                continue
            sources = canvas.forget(where=off)
            canvas.touch()
            out[canvas.name] = {
                "texels": int(off.sum()),
                "observations": sorted(names[number] for number in sources),
            }
        return out

    # What comes of it

    def maps(self, name, how=None):
        """The pictures of a canvas by channel, from 0 to 1, and the state of each: what
        was observed, and then what `complete` makes of the rest."""
        numpy = _numpy()
        canvas = self.canvases[name]
        gains = numpy.ones((max(self._numbers.values(), default=-1) + 2, 3), "f4")
        for held, gain in self.gains.items():
            gains[self._numbers[held]] = gain
        maps = {
            channel: canvas.merged(channel, how or self.how, gains)
            for channel in CHANNELS
            if canvas.seen(channel).any()
        }
        states = {channel: canvas.state(channel) for channel in maps}
        for fill in self.complete:
            given = fill(canvas, dict(maps), dict(states)) or {}
            unknown = set(given) - set(CHANNELS)
            if unknown:
                raise ValueError("no channels %s" % sorted(unknown))
            for channel, picture in given.items():
                picture = numpy.asarray(picture, "f4").reshape(*canvas.shape, -1)
                if picture.shape[2] != CHANNELS[channel]:
                    raise ValueError("a %s has %d numbers" % (channel, CHANNELS[channel]))
                state = states.get(channel, canvas.state(channel)).copy()
                # What was seen is what was seen; nan is what is still not known.
                free = canvas.there & (state != OBSERVED) & numpy.isfinite(picture).all(axis=2)
                merged = maps.get(channel, numpy.zeros_like(picture)).copy()
                merged[free] = picture[free]
                state[free] = COMPLETED
                maps[channel], states[channel] = merged, state
        return maps, states

    def apply(self):
        """Writes the pictures of what changed and has the scene wear them: a canvas on
        the ground or a wall is an overlay of its name, an asset's its look. Returns the
        names of the canvases that were written."""
        written = []
        for name, canvas in self.canvases.items():
            if canvas.changed:
                maps, canvas.states = self.maps(name)
                canvas.pictures = {
                    keyword: self._write_picture(canvas, channel, maps[channel])
                    for keyword, channel in _PICTURES.items()
                    if channel in maps
                }
                canvas.changed, canvas.unsaved = False, True
                written.append(name)
            canvas.wear(self.manager)
        return written

    def _write_picture(self, canvas, channel, picture):
        """A PNG whose alpha is where something is known, or one without that is what is
        said to be under it there."""
        from PIL import Image

        numpy = _numpy()
        known = canvas.states[channel] >= OBSERVED
        under = 0.0 if canvas.under is None else canvas.under[channel]
        numbers = numpy.where(known[..., None], picture, under)
        if canvas.under is not None:
            numbers = _spread(numbers, canvas.there)
        numbers = numpy.rint(numpy.clip(numbers, 0.0, 1.0) * 255.0).astype("u1")
        if numbers.shape[2] == 1:
            numbers = numbers.repeat(3, axis=2)
        if canvas.under is None:
            alpha = numpy.where(known, 255, 0).astype("u1")
            numbers = numpy.concatenate([numbers, alpha[..., None]], axis=2)
        data = io.BytesIO()
        Image.fromarray(numbers).save(data, "PNG", compress_level=4)
        data = data.getvalue()
        name, digest = canvas.name.replace("/", "."), hashlib.sha256(data).hexdigest()
        os.makedirs(self._path("pictures"), exist_ok=True)
        path = self._path("pictures", "%s-%s-%s.png" % (name, channel, digest[:12]))
        if not os.path.exists(path):
            _write(path, data)
        return path

    def report(self):
        """How much of each canvas, and of each element on it, was observed, completed or
        neither, and which observations it is made of with how many texels."""
        numpy = _numpy()
        names = self._names()
        out = {}
        for canvas in self.canvases.values():
            states = canvas.states
            if canvas.changed and self.complete:
                states = self.maps(canvas.name)[1]
            elif canvas.changed:
                states = {channel: canvas.state(channel) for channel in canvas.held}
            channels = {}
            whole = max(1, int(canvas.there.sum()))
            for channel, state in states.items():
                channels[channel] = {
                    "observed": float((state == OBSERVED).sum()) / whole,
                    "completed": float((state == COMPLETED).sum()) / whole,
                }
            state = canvas.state()
            elements = {}
            for index, element in enumerate(canvas.names):
                its = canvas.there & (canvas.elements == index)
                if its.any():
                    elements[element] = float((state[its] == OBSERVED).mean())
            used = {}
            for held in canvas.held.values():
                numbers, counts = numpy.unique(held["sources"], return_counts=True)
                for number, count in zip(numbers.tolist(), counts.tolist()):
                    if number >= 0:
                        used[names[number]] = max(used.get(names[number], 0), count)
            out[canvas.name] = {
                "texels": int(canvas.there.sum()),
                "channels": channels,
                "elements": elements,
                "observations": used,
            }
        return out

    # Kept

    def _path(self, *parts):
        if self.folder is None:
            self.folder = tempfile.mkdtemp(prefix="roadgen-appearance-")
        return os.path.join(self.folder, *parts)

    def save(self):
        """Writes the canvases with every view they keep into the folder, for another
        `Appearance` of it to go on from. One that is as it was saved is not written
        again. Returns the folder."""
        os.makedirs(self._path(), exist_ok=True)
        canvases = {}
        for name, canvas in self.canvases.items():
            file = "%s.npz" % _digest(name)[:16]
            if canvas.unsaved or not os.path.exists(self._path(file)):
                self._save_canvas(canvas, self._path(file))
            canvases[name] = {
                "file": file,
                "about": canvas.about,
                "shape": list(canvas.shape),
                "keep": canvas.keep,
                "changed": canvas.changed,
                "pictures": {key: os.path.basename(at) for key, at in canvas.pictures.items()},
                "digests": canvas.digests,
            }
        _write_json(
            self._path("appearance.json"),
            {
                "format": "roadgen appearance",
                "version": 1,
                "how": self.how,
                "canvases": canvases,
                "observations": self.observations,
                "numbers": self._numbers,
                "gains": self.gains,
            },
        )
        kept = {canvas["file"] for canvas in canvases.values()}
        for file in os.listdir(self._path()):
            if file.endswith(".npz") and file not in kept:
                os.remove(self._path(file))
        return self.folder

    def _save_canvas(self, canvas, path):
        # From a corner of its own, for which a float is enough.
        corner = canvas.points.reshape(-1, 3).min(axis=0)
        arrays = {
            "corner": corner,
            "points": (canvas.points - corner).astype("f4"),
            "normals": canvas.normals,
            "there": canvas.there,
        }
        for channel, held in {**canvas.held, "states": canvas.states}.items():
            arrays.update({"%s.%s" % (channel, part): held[part] for part in held})
        data = io.BytesIO()
        _numpy().savez_compressed(data, **arrays)
        _write(path, data.getvalue())
        canvas.unsaved = False

    def take_up(self, kept=None):
        """Has everything as the folder has it, whatever there was. Of what `save` wrote
        there, only the files that are `kept` are still for it, if that is said."""
        self.canvases, self.observations, self.gains = {}, {}, {}
        self._numbers, self._scene = {}, None
        if self.folder is None:
            return
        for file in saved_files(self.folder) if kept is not None else ():
            if file not in kept:
                os.remove(file)
        if os.path.exists(self._path("appearance.json")):
            self._read(_read_json(self._path("appearance.json")))

    def _read(self, told):
        numpy = _numpy()
        if told.get("format") != "roadgen appearance" or told.get("version") != 1:
            raise ValueError("%s is no appearance this version reads" % self.folder)
        self.how = told["how"]
        self.observations, self.gains = told["observations"], told["gains"]
        self._numbers = told["numbers"]
        for name, held in told["canvases"].items():
            kind = AssetCanvas if held["about"]["kind"] == "asset" else PlaneCanvas
            canvas = kind(name, held["about"], held["shape"], held["keep"])
            canvas.pictures = {
                key: self._path("pictures", at) for key, at in held["pictures"].items()
            }
            canvas.worn = bool(canvas.pictures)
            try:
                canvas.lay(self._meshes()[0])
            except KeyError:  # an asset that is gone
                continue
            with numpy.load(self._path(held["file"])) as arrays:
                # Where it was when it was painted, for `follow` to see if it moved.
                canvas.points = arrays["points"] + arrays["corner"]
                canvas.normals, canvas.there = arrays["normals"], arrays["there"]
                for key in arrays.files:
                    channel, _, part = key.partition(".")
                    if channel == "states":
                        canvas.states[part] = arrays[key]
                    elif part:
                        canvas.held.setdefault(channel, {})[part] = arrays[key]
            canvas.digests, canvas.changed = held["digests"], held["changed"]
            canvas.unsaved = False
            self.canvases[name] = canvas


def saved_files(folder):
    """What `Appearance.save` wrote in a folder; the pictures are the scene's."""
    path = os.path.join(folder, "appearance.json")
    if not os.path.exists(path):
        return []
    canvases = _read_json(path)["canvases"].values()
    return [path, *(os.path.join(folder, canvas["file"]) for canvas in canvases)]


def _may_see(camera, corners):
    """Whether what is in a box may be in a camera's picture: not if it is all beyond one
    of its sides."""
    numpy = _numpy()
    x, y, z = ((corners - camera.pose.position) @ numpy.array(camera.pose.rotation())).T
    # In pixels, times how far away it is.
    x, y = camera.fx * x + camera.cx * z, camera.fy * y + camera.cy * z
    sides = z - camera.near, x, camera.width * z - x, y, camera.height * z - y
    return all((side > 0.0).any() for side in sides)


class _Sight:
    """What of the scene a camera had before it."""

    def __init__(self, camera, surface, observation, tolerance):
        numpy = _numpy()
        self.camera, self.tolerance = camera, tolerance
        self.quality = observation.quality
        self.rotation = numpy.array(camera.pose.rotation())
        self.position = numpy.array(camera.pose.position)
        points = (surface.vertices - self.position) @ self.rotation
        lens = camera.fx, camera.fy, camera.cx, camera.cy, camera.near
        self.triangle, self.depth = _seen(
            points, surface.triangles, camera.width, camera.height, lens
        )
        # Of those that are seen, which are few.
        seen = numpy.unique(self.triangle[self.triangle >= 0])
        self.normals = numpy.zeros((len(surface.triangles) + 1, 3))
        self.normals[seen] = _normals(points, surface.triangles[seen])
        self.usable = _levels(observation.usable(), least=True)
        self.measured = None
        if observation.depth is not None:
            measured = numpy.asarray(observation.depth, "f8")
            measured = observation._sized(measured, "depth")
            measured = numpy.where(measured > 0.0, measured, numpy.inf)
            self.measured = _levels(measured, least=True)

    def of(self, canvas):
        """The texels of a canvas that it saw, where in the picture, at which level of it
        and with what weight; or nothing."""
        numpy = _numpy()
        camera = self.camera
        where = numpy.nonzero(canvas.there)
        points = (canvas.points[where] - self.position) @ self.rotation
        normals = canvas.normals[where] @ self.rotation
        z = points[:, 2]
        far = numpy.linalg.norm(points, axis=1)
        with numpy.errstate(divide="ignore", invalid="ignore"):
            facing = -(points * normals).sum(axis=1) / far
            u = camera.fx * points[:, 0] / z + camera.cx
            v = camera.fy * points[:, 1] / z + camera.cy
        kept = (z > camera.near) & (z < camera.far) & (facing > _FLATTEST)
        # All four of the pixels a value is taken from are in the picture.
        kept &= (u >= 0) & (u < camera.width - 1) & (v >= 0) & (v < camera.height - 1)
        kept = numpy.flatnonzero(kept)
        u, v, points, normals = u[kept], v[kept], points[kept], normals[kept]
        z, facing = z[kept], facing[kept]
        # How many pixels a texel is, across: a small one is a guess between them, and a
        # large one the mean of what is in it, from that level of the picture.
        pixels = canvas.pitch[where][kept] * math.sqrt(camera.fx * camera.fy) / z
        level = numpy.floor(numpy.log2(numpy.maximum(1.0, pixels))).astype(int)
        level = numpy.minimum(level, len(self.usable) - 1)
        plane = (points * normals).sum(axis=1)
        good = numpy.ones(len(kept), bool)
        sized = 2**level
        first = (numpy.maximum(0, (at + 0.5) / sized - 0.5).astype(int) for at in (u, v))
        first = tuple(first)
        for right, down in ((0, 0), (0, 1), (1, 0), (1, 1)):
            # The far corner of each of the four the value is between.
            column = (first[0] + right) * sized + right * (sized - 1)
            row = (first[1] + down) * sized + down * (sized - 1)
            column = numpy.minimum(column, camera.width - 1)
            row = numpy.minimum(row, camera.height - 1)
            triangle, depth = self.triangle[row, column], self.depth[row, column]
            # What is there is of the texel's own surface: in its plane, and not
            # something upright that stands on it.
            good &= triangle >= 0
            depth = numpy.where(triangle >= 0, depth, 0.0)
            x = (column - camera.cx) / camera.fx * depth
            y = (row - camera.cy) / camera.fy * depth
            off = normals[:, 0] * x + normals[:, 1] * y + normals[:, 2] * depth - plane
            good &= numpy.abs(off) <= self.tolerance
            good &= (self.normals[triangle] * normals).sum(axis=1) > 0.5
        least = _least(self.usable, first, level)
        good &= least > 0.0
        if self.measured is not None:
            slack = numpy.maximum(2 * self.tolerance, 0.03 * z)
            good &= _least(self.measured, first, level) >= z - slack
        if not good.any():
            return None
        kept, u, v, level = kept[good], u[good], v[good], level[good]
        weights = numpy.minimum(1.0, pixels) * facing * least * self.quality
        weights = weights[good]
        # Less towards the edge of the picture, so that one runs into the next.
        rim = 0.1 * min(camera.width, camera.height)
        edge = numpy.minimum(
            numpy.minimum(u, camera.width - 1 - u), numpy.minimum(v, camera.height - 1 - v)
        )
        weights = weights * numpy.clip((edge + 1.0) / (rim + 1.0), 0.0, 1.0)
        return tuple(axis[kept] for axis in where), u, v, level, weights.astype("f4")


# What a channel is where a model says nothing of it.
_PLAIN = {
    "color": 0.8,
    "normal": (0.5, 0.5, 1.0),
    "roughness": 0.8,
    "metallic": 0.0,
    "emission": 0.0,
    "opacity": 1.0,
}


def _digests(meshes):
    return {mesh.id: mesh.digest for mesh in meshes}


def _normals(vertices, triangles):
    numpy = _numpy()
    a, b, c = (vertices[triangles[:, corner]] for corner in range(3))
    return _unit(numpy.cross(b - a, c - a))


def _unit(vectors):
    numpy = _numpy()
    length = numpy.linalg.norm(vectors, axis=-1, keepdims=True)
    return vectors / numpy.where(length > 0.0, length, 1.0)


def _shown(normals):
    """Directions from -1 to 1 as a picture has them, from 0 to 1."""
    return normals * 0.5 + 0.5


def _seen(points, triangles, width, height, lens=None):
    numpy = _numpy()
    triangle, depth = _roadgen.seen(
        numpy.ascontiguousarray(points, "<f8").tobytes(),
        numpy.ascontiguousarray(triangles, "<u4").tobytes(),
        width,
        height,
        lens,
    )
    shape = height, width
    return numpy.frombuffer(triangle, "<i4").reshape(shape), numpy.frombuffer(depth, "<f8").reshape(
        shape
    )


def _levels(picture, least=False):
    """A picture and its halves, each pixel the mean of four, or the least of them, down
    to a few pixels."""
    numpy = _numpy()
    out = [picture.reshape(*picture.shape[:2], -1)]
    while min(out[-1].shape[:2]) >= 8 and len(out) < 8:
        last = out[-1]
        rows, columns = (size - size % 2 for size in last.shape[:2])
        four = [last[row:rows:2, column:columns:2] for row in (0, 1) for column in (0, 1)]
        if least:
            upper, lower = numpy.minimum(*four[:2]), numpy.minimum(*four[2:])
            out.append(numpy.minimum(upper, lower))
        else:
            out.append((four[0] + four[1] + four[2] + four[3]) / 4)
    return out


def _least(levels, first, level):
    """The least of the four pixels from `first` on, each from its level of the picture."""
    numpy = _numpy()
    out = numpy.empty(len(level), levels[0].dtype)
    for number in numpy.unique(level):
        its, picture = level == number, levels[number][..., 0]
        height, width = picture.shape
        columns = [numpy.minimum(first[0][its] + step, width - 1) for step in (0, 1)]
        rows = [numpy.minimum(first[1][its] + step, height - 1) for step in (0, 1)]
        four = [picture[row, column] for row in rows for column in columns]
        out[its] = numpy.min(four, axis=0)
    return out


def _sampled(levels, u, v, level):
    """Values between pixels, each from its level of the picture."""
    numpy = _numpy()
    out = numpy.empty((len(u), levels[0].shape[2]), "f4")
    level = numpy.minimum(level, len(levels) - 1)
    for number in numpy.unique(level):
        its, picture = level == number, levels[number]
        height, width = picture.shape[:2]
        x = numpy.clip((u[its] + 0.5) / 2**number - 0.5, 0.0, width - 1.0)
        y = numpy.clip((v[its] + 0.5) / 2**number - 0.5, 0.0, height - 1.0)
        left, top = (
            numpy.minimum(at.astype(int), size - 2) for at, size in ((x, width), (y, height))
        )
        x, y = (x - left)[:, None].astype("f4"), (y - top)[:, None].astype("f4")
        upper = picture[top, left] * (1 - x) + picture[top, left + 1] * x
        lower = picture[top + 1, left] * (1 - x) + picture[top + 1, left + 1] * x
        out[its] = upper * (1 - y) + lower * y
    return out


def _median(values, weights):
    """By weight, of each number by itself, along the first axis. Between two that come to
    half of it together it is their mean."""
    numpy = _numpy()
    out = numpy.empty(values.shape[1:], "f4")
    half = weights.sum(axis=0) / 2
    for channel in range(values.shape[2]):
        order = values[..., channel].argsort(axis=0)
        ranked = numpy.take_along_axis(values[..., channel], order, axis=0)
        reached = numpy.take_along_axis(weights, order, axis=0).cumsum(axis=0)
        low = (reached >= half * (1 - 1e-5)).argmax(axis=0)
        high = (reached > half * (1 + 1e-5)).argmax(axis=0)
        each = numpy.arange(values.shape[1])
        out[:, channel] = (ranked[low, each] + ranked[high, each]) / 2
    return out


def _smooth(picture, there, reach):
    """The mean round each pixel of those that are `there`, over about `reach` pixels."""
    numpy = _numpy()
    share = there.astype("f8")
    total = picture * share[..., None]
    size = max(1, reach // 2)
    # Twice over a square is over something rounder.
    for _ in range(2):
        for axis in (0, 1):
            total, share = (_sums(held, axis, size) for held in (total, share))
    return (total / numpy.maximum(share, 1e-9)[..., None]).astype("f4")


def _sums(values, axis, size):
    """The sum of the `size` on either side of each, and of it, along an axis."""
    numpy = _numpy()
    long = values.shape[axis]
    ends = [(0, 0)] * values.ndim
    ends[axis] = (1, 0)
    so_far = numpy.pad(values.cumsum(axis=axis, dtype="f8"), ends)
    at = numpy.arange(long)
    last, first = numpy.minimum(at + size + 1, long), numpy.maximum(at - size, 0)
    return so_far.take(last, axis=axis) - so_far.take(first, axis=axis)


def _overlaps(canvas, most=200000):
    """For every two observations with texels in common, the logarithm of how much lighter
    the one is than the other at each, red, green and blue."""
    numpy = _numpy()
    if "color" not in canvas.held:
        return
    held = canvas.held["color"]
    both = (held["weights"] > 0.0).sum(axis=0) > 1
    rows, columns = numpy.nonzero(both)
    step = max(1, len(rows) // most)
    rows, columns = rows[::step], columns[::step]
    values = held["values"][:, rows, columns]
    # What is black or burnt out says nothing of the light.
    fair = (values > 8).all(axis=2) & (values < 250).all(axis=2)
    fair &= held["weights"][:, rows, columns] > 0.0
    sources = held["sources"][:, rows, columns]
    logs = numpy.log(numpy.maximum(_linear(numpy.arange(256) / 255.0), 1e-6))
    logs = logs.astype("f4")[values]
    for one in range(canvas.keep):
        for two in range(one + 1, canvas.keep):
            its = fair[one] & fair[two]
            a, b = sources[one][its], sources[two][its]
            ratios = logs[one][its] - logs[two][its]
            turned = a > b
            a, b = numpy.where(turned, b, a), numpy.where(turned, a, b)
            ratios[turned] *= -1.0
            pairs = a.astype("i8") << 32 | b
            order = pairs.argsort(kind="stable")
            each, starts = numpy.unique(pairs[order], return_index=True)
            for pair, its in zip(each.tolist(), numpy.split(ratios[order], starts[1:])):
                yield (pair >> 32, pair & 0xFFFFFFFF), its


def _own_look(surface, triangle):
    """What an asset's own materials are at each texel of a picture of its UVs."""
    from PIL import Image

    numpy = _numpy()
    rows, columns = triangle.shape
    color = numpy.empty((rows, columns, 3), "f4")
    roughness = numpy.empty((rows, columns, 1), "f4")
    of = surface.mesh[triangle]
    slots = numpy.concatenate([mesh.arrays()["materials"] for mesh in surface.meshes])[triangle]
    for index, mesh in enumerate(surface.meshes):
        looks = zip(mesh.material_colors, mesh.material_images())
        for slot, (plain, picture) in enumerate(looks):
            its = (of == index) & (slots == slot)
            color[its] = _encoded(numpy.array(plain[:3]))
            roughness[its] = plain[3]
            if picture is not None:
                picture = _picture(numpy.asarray(Image.open(io.BytesIO(picture)).convert("RGB")))
                row, column = numpy.nonzero(its)
                row = ((row + 0.5) / rows * picture.shape[0]).astype(int)
                column = ((column + 0.5) / columns * picture.shape[1]).astype(int)
                color[its] = picture[row, column]
    return {"color": color, "roughness": roughness}


def _spread(picture, there, far=8):
    """The rim of what a picture is of carried on outwards, for a renderer that takes the
    pixel beside it too."""
    numpy = _numpy()
    picture, there = picture.copy(), there.copy()
    for _ in range(far):
        total = numpy.zeros_like(picture)
        count = numpy.zeros(there.shape, "f4")
        for axis, step in ((0, 1), (0, -1), (1, 1), (1, -1)):
            beside = numpy.roll(there, step, axis)
            edge = [slice(None)] * 2
            edge[axis] = 0 if step == 1 else -1
            beside[tuple(edge)] = False
            total += numpy.roll(picture, step, axis) * beside[..., None]
            count += beside
        new = ~there & (count > 0)
        picture[new] = total[new] / count[new][:, None]
        there |= new
    return picture
