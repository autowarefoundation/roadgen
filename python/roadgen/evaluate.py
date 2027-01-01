"""How near a map's scene is to the place it is of, and to its own HD maps, in numbers.

Three kinds of question, each a function that returns plain values for JSON:

- against a scan or a survey: `cloud`, `elevation`, `boundaries`, `poses`;
- of the scene by itself: `scene`, for gaps, bad triangles, doubled faces and what
  stands on nothing;
- against a photograph: `images`, `masks`, `markings`;
- between the scene and the HD maps written from the same IR: `hd_map`.

`report` puts any of them together and writes the file. Everything is in the map's own
frame, metres; `Map.from_autoware` and `roadgen.frames` bring what is in another into it.

They only look. None changes the map, and a better number is not a reason to have a lane
or a rule that is not there: fit the shape (`roadgen.fitting`), and look at `hd_map` after.

Needs numpy. `lpips` needs the package of that name, and is only used if asked for.
"""

import json
import math
import os
import tempfile
import xml.etree.ElementTree as ElementTree

from . import _roadgen

# What a wheel, a foot or a wall stands on, and so what has to have no gap in it.
GROUND = ("road", "sidewalk", "curb", "gutter", "terrain", "structure")


def _numpy():
    import numpy

    return numpy


def _points(points):
    numpy = _numpy()
    points = numpy.asarray(points, dtype="<f8")
    if points.size == 0:
        return points.reshape(0, 3)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("points are rows of x, y, z")
    return numpy.ascontiguousarray(points[:, :3])


def statistics(errors, within=(0.02, 0.05, 0.1, 0.2)):
    """What a list of errors comes to: `count`, `mean`, `rmse`, `median`, `p95` and `max`
    of how large they are, `bias` with their signs, and the share `within` some."""
    numpy = _numpy()
    errors = numpy.asarray(errors, dtype=float)
    if errors.size == 0:
        return {"count": 0}
    size = numpy.abs(errors)
    return {
        "count": int(errors.size),
        "mean": float(size.mean()),
        "rmse": float(math.sqrt((size**2).mean())),
        "median": float(numpy.median(size)),
        "p95": float(numpy.percentile(size, 95)),
        "max": float(size.max()),
        "bias": float(errors.mean()),
        "within": {"%g" % limit: float((size <= limit).mean()) for limit in within},
    }


class Surface:
    """Meshes as one surface to measure from: `Map.meshes(assets=True)`, or some of them."""

    def __init__(self, meshes):
        numpy = _numpy()
        self.meshes = list(meshes)
        arrays = [mesh.arrays() for mesh in self.meshes]
        starts = numpy.cumsum([0] + [len(a["vertices"]) for a in arrays])
        self.vertices = numpy.concatenate([a["vertices"] for a in arrays] or [numpy.zeros((0, 3))])
        self.triangles = numpy.concatenate(
            [a["triangles"] + start for a, start in zip(arrays, starts)]
            or [numpy.zeros((0, 3), int)]
        ).astype("<u4")
        # Which mesh each triangle is of, and which of its elements it draws.
        self.mesh = numpy.repeat(numpy.arange(len(arrays)), [len(a["triangles"]) for a in arrays])
        self.element = numpy.concatenate(
            [a["elements"] for a in arrays] or [numpy.zeros(0, int)]
        ).astype(int)
        self.classes = numpy.array([mesh.semantic_class for mesh in self.meshes], dtype=object)

    def measure(self, points):
        """For each point `distance`, to the nearest of the surface, and `triangle`, the
        one that is in; `height`, how high the surface is over or under it, nan where there
        is none, and `under`, the triangle that has it. -1 is no triangle."""
        numpy = _numpy()
        points = _points(points)
        distance, triangle, height, under = _roadgen.measure(
            self.vertices.astype("<f8").tobytes(), self.triangles.tobytes(), points.tobytes()
        )
        return {
            "distance": numpy.frombuffer(distance, "<f8"),
            "triangle": numpy.frombuffer(triangle, "<i4"),
            "height": numpy.frombuffer(height, "<f8"),
            "under": numpy.frombuffer(under, "<i4"),
        }

    def normals(self, triangles):
        """The unit normals of some of its triangles, zero for one with no area."""
        numpy = _numpy()
        a, b, c = self.vertices[self.triangles[triangles]].transpose(1, 0, 2)
        normals = numpy.cross(b - a, c - a)
        size = numpy.linalg.norm(normals, axis=1)[:, None]
        return numpy.divide(normals, size, out=numpy.zeros_like(normals), where=size > 0)

    def beyond(self, points, triangles):
        """How far each point is on the outer side of the plane of its triangle."""
        first = self.vertices[self.triangles[triangles][:, 0]]
        return ((points - first) * self.normals(triangles)).sum(axis=1)

    def samples(self, spacing, low, high, where=None, at_once=1000000):
        """Points spread evenly over what of it is in a box, about `spacing` metres apart;
        the same ones every time. `where` says of points, at most `at_once` of them, which
        are kept."""
        numpy = _numpy()
        corners = self.vertices[self.triangles]
        near = ((corners.min(axis=1) <= high) & (corners.max(axis=1) >= low)).all(axis=1)
        if where is not None and near.any():
            near[near] = self._columns(corners[near], low, high, where)
        a, b, c = corners[near].transpose(1, 0, 2)
        area = numpy.linalg.norm(numpy.cross(b - a, c - a), axis=1) / 2.0
        if not area.sum() > 0:
            return numpy.zeros((0, 3))
        # The area so far, a sample at each so much of it, and where in its triangle by a
        # sequence that leaves no two of them near each other.
        ends = numpy.cumsum(area)
        count = int(ends[-1] / spacing**2) + 1
        out = []
        for start in range(0, count, at_once):
            number = numpy.arange(start, min(start + at_once, count))
            which = numpy.searchsorted(ends, (number + 0.5) * ends[-1] / count)
            which = numpy.minimum(which, len(ends) - 1)
            place = (number[:, None] + 1) * [0.7548776662466927, 0.5698402909980532]
            u, v = (place % 1.0).T
            u, v = numpy.where(u + v > 1.0, (1.0 - u, 1.0 - v), (u, v))[..., None]
            points = a[which] * (1.0 - u - v) + b[which] * u + c[which] * v
            points = points[((points >= low) & (points <= high)).all(axis=1)]
            out.append(points if where is None else points[where(points)])
        return numpy.concatenate(out)

    @staticmethod
    def _columns(corners, low, high, where):
        """Which triangles have any place in the box round them, in plan, that `where` has
        something at: so that the land between two scans is not walked over."""
        numpy = _numpy()
        size = numpy.ceil(high - low).astype(int)
        if size[0] * size[1] > 4000000:
            return numpy.ones(len(corners), bool)
        grid = numpy.stack(numpy.meshgrid(*(numpy.arange(n) + 0.5 for n in size)), axis=-1)
        cells = grid.reshape(-1, 3) + low
        # How many there are up to each corner of a square, and so in any box of them.
        there = numpy.zeros(size[:2] + 1, int)
        kept = numpy.floor(cells[where(cells)] - low).astype(int)
        there[kept[:, 0] + 1, kept[:, 1] + 1] = 1
        there = there.cumsum(axis=0).cumsum(axis=1)
        square = lambda at: numpy.floor(at - low).astype(int)[:, :2]  # noqa: E731
        i, j = numpy.clip(square(corners.min(axis=1)), 0, size[:2]).T
        k, m = numpy.clip(square(corners.max(axis=1)) + 1, 0, size[:2]).T
        return there[k, m] - there[i, m] - there[k, j] + there[i, j] > 0

    def element_of(self, triangle):
        """The IR element a triangle draws, or `None`."""
        if triangle < 0 or self.element[triangle] < 0:
            return None
        return self.meshes[self.mesh[triangle]].elements[self.element[triangle]]


def _surface(of, **which):
    if isinstance(of, Surface):
        return of
    if hasattr(of, "meshes"):
        return Surface(of.meshes(assets=True, **which))
    return Surface(of)


# Against a scan or a survey


def cloud(of, points, farthest=None, worst=10):
    """How far scanned `points` are from the surface: of all, of each class of what they
    are nearest, and of the `worst` elements, by how far they are off altogether.

    `of` is a map, some of its meshes or a `Surface`. Points more than `farthest` from
    everything are counted as `unexplained` and left out: a car that went by, or a
    building the map does not have."""
    numpy = _numpy()
    surface = _surface(of)
    found = surface.measure(points)
    kept = numpy.isfinite(found["distance"])
    if farthest is not None:
        kept &= found["distance"] <= farthest
    distance, triangle = found["distance"][kept], found["triangle"][kept]
    classes = surface.classes[surface.mesh[triangle]] if len(triangle) else triangle
    by_element = {}
    order = numpy.argsort(triangle, kind="stable")
    names, starts = numpy.unique(triangle[order], return_index=True)
    for name, held in zip(names, numpy.split(distance[order], starts[1:])):
        element = surface.element_of(name)
        if element is not None:
            by_element.setdefault(element, []).append(held)
    elements = [(name, numpy.concatenate(held)) for name, held in by_element.items()]
    elements.sort(key=lambda held: (-float((held[1] ** 2).sum()), held[0]))
    return {
        **statistics(distance),
        "unexplained": int((~kept).sum()),
        "classes": {
            str(name): statistics(distance[classes == name]) for name in sorted(set(classes))
        },
        "worst": [{"element": name, **statistics(held)} for name, held in elements[:worst]],
    }


def _nearest(points, others, joined=False):
    """How far each point is from the nearest of some others; or, `joined`, from the
    nearest of some lines through them."""
    numpy = _numpy()
    if joined:
        # Each stretch of a line, and a line of one point, is a triangle with no area.
        lines, starts = others, numpy.cumsum([0] + [len(line) for line in others])
        others = numpy.concatenate([numpy.asarray(line, float) for line in lines])
        corners = numpy.concatenate(
            [
                start + numpy.minimum(numpy.arange(max(len(line) - 1, 1))[:, None] + [0, 1, 1],
                                      len(line) - 1)
                for line, start in zip(lines, starts)
            ]
        ).astype("<u4")  # fmt: skip
    else:
        corners = numpy.repeat(numpy.arange(len(others), dtype="<u4"), 3)
    data = numpy.ascontiguousarray(others, dtype="<f8").tobytes()
    points = numpy.ascontiguousarray(points, dtype="<f8").tobytes()
    return numpy.frombuffer(_roadgen.measure(data, corners.tobytes(), points)[0], "<f8")


def chamfer(of, points, spacing=0.1, farthest=2.0):
    """How far apart two clouds are: the scan's points and as many as it takes of the
    surface, one each `spacing` metres. `to_surface`, from the scan's to the nearest of the
    surface's; `to_scan`, from the surface's to the nearest of the scan's; and `chamfer`,
    the two means together.

    Of the surface only what the scan looked at counts, which is what is in a metre's cube
    with a point of it, or over or under one; and nothing counts that is farther than `farthest`.
    Even of a perfect scan none of it is 0, but about half of how far apart points are."""
    numpy = _numpy()
    surface, points = _surface(of), _points(points)
    empty = {"to_surface": {"count": 0}, "to_scan": {"count": 0}, "chamfer": None}
    if not len(points):
        return {**empty, "spacing": spacing}
    low, high = points.min(axis=0) - 1.0, points.max(axis=0) + 1.0
    size = numpy.ceil(high - low).astype("i8") + 3
    cube = lambda at: numpy.ravel_multi_index(  # noqa: E731
        (numpy.floor(at - low).astype("i8") + 1).T, size
    )
    # The last of the three axes goes up, so the cubes over and under are the next ones.
    seen = numpy.unique(numpy.unique(cube(points))[:, None] + [-1, 0, 1])
    seen = lambda at, held=seen: numpy.isin(cube(at), held)  # noqa: E731
    samples = surface.samples(spacing, low, high, where=seen)
    if not len(samples):
        return {**empty, "spacing": spacing}
    out, both = {"spacing": spacing}, 0.0
    for name, off in (
        ("to_surface", _nearest(points, samples)),
        ("to_scan", _nearest(samples, points)),
    ):
        off = off[off <= farthest]
        out[name] = statistics(off)
        both += out[name].get("mean", math.nan)
    out["chamfer"] = both if both == both else None
    return out


def elevation(of, points, reach=1.0, classes=GROUND):
    """How much higher the ground is than surveyed `points` at the same places. Those with
    no ground within `reach` metres of height are `unmatched`."""
    numpy = _numpy()
    surface = of if isinstance(of, Surface) else _surface(of, classes=classes)
    points = _points(points)
    off = surface.measure(points)["height"] - points[:, 2]
    kept = numpy.abs(off) <= reach  # false for nan
    return {**statistics(off[kept]), "unmatched": int((~kept).sum())}


def _along(line, points):
    """For each point, how far it is from the polyline in plan, positive to its left, and
    how far along that is."""
    numpy = _numpy()
    line = numpy.asarray(line, dtype=float)[:, :2]
    points = numpy.asarray(points, dtype=float)[:, :2]
    start, step = line[:-1], numpy.diff(line, axis=0)
    length = numpy.hypot(step[:, 0], step[:, 1])
    start, step, length = start[length > 0], step[length > 0], length[length > 0]
    before = numpy.concatenate([[0.0], numpy.cumsum(length)[:-1]])
    off = numpy.empty(len(points))
    station = numpy.empty(len(points))
    for begin in range(0, len(points), 4096):
        some = points[begin : begin + 4096, None] - start[None]
        share = numpy.clip((some * step).sum(axis=2) / length**2, 0.0, 1.0)
        rest = some - share[..., None] * step
        far = numpy.hypot(rest[..., 0], rest[..., 1])
        best = far.argmin(axis=1)
        rows = numpy.arange(len(best))
        side = step[best, 0] * some[rows, best, 1] - step[best, 1] * some[rows, best, 0]
        off[begin : begin + 4096] = numpy.where(side >= 0, 1.0, -1.0) * far[rows, best]
        station[begin : begin + 4096] = before[best] + share[rows, best] * length[best]
    return off, station


def _chain(line):
    """How far along a polyline each of its points is, in plan."""
    numpy = _numpy()
    return numpy.concatenate([[0.0], numpy.cumsum(numpy.hypot(*numpy.diff(line[:, :2], axis=0).T))])


def _beside(road_map, observed, off, **within):
    """What `off` makes of each lane's edge and what was seen of it, or `None`, as
    statistics: of all, and of each lane's sides."""
    numpy = _numpy()
    everything, lanes = [], {}
    for lane, sides in observed.items():
        edges = dict(zip(("left", "right"), road_map.lane_boundaries(lane)))
        for side, seen in sides.items():
            if side not in edges:
                raise ValueError("a lane has a left and a right side, not %r" % side)
            error = off(edges[side], seen)
            if error is not None:
                everything.append(error)
                error = statistics(error, **within)
            lanes.setdefault(lane, {})[side] = error
    whole = numpy.concatenate(everything) if everything else []
    return {**statistics(whole, **within), "lanes": lanes}


def boundaries(road_map, observed):
    """How far observed lines are from the lane boundaries they are of. `observed` is
    `{lane: {"left": points, "right": points}}`, either side, left and right as one drives.
    Positive is to the left of the map's."""
    return _beside(road_map, observed, lambda edge, points: _along(edge, points)[0])


def poses(road_map, truth):
    """How far placed assets are from where they are known to be: `{asset: Transform}`, or
    a position alone. Joined to the ground, as they stand in the scene."""
    held = {state["id"]: state for state in road_map.asset_states()}
    out = {}
    for name, pose in truth.items():
        if name not in held:
            raise ValueError("no such asset: %s" % name)
        state = held[name]
        position = getattr(pose, "position", pose)
        off = [a - b for a, b in zip(state["position"], position)]
        entry = {"position": math.hypot(*off), "plan": math.hypot(*off[:2]), "height": off[2]}
        if hasattr(pose, "orientation"):
            dot = abs(sum(a * b for a, b in zip(state["orientation"], pose.orientation)))
            entry["angle_deg"] = math.degrees(2 * math.acos(min(dot, 1.0)))
        out[name] = entry
    return {
        "assets": out,
        "position": statistics([entry["position"] for entry in out.values()]),
        "angle_deg": statistics(
            [entry["angle_deg"] for entry in out.values() if "angle_deg" in entry],
            within=(0.5, 1, 5),
        ),
    }


# Of the scene by itself


def scene(of, contacts=None, gap=0.5, closed=1e-3):
    """What is wrong with the surface whatever it is of.

    `triangles`: those with a corner that is no number, and those with no area.
    `doubled`: triangles that are there twice, from two meshes or one.
    `seams`: the ground's open edges — road, pavement, kerb, land — that come within `gap`
    metres of other ground without being within `closed` of it: a crack. The outer edge of
    it all is near nothing, and is none.
    `assets`: how each meets the ground, `Map.contacts`, which float or are sunk, and as
    `faults` all that is wrong with how they stand, `Map.inspect_joins`."""
    numpy = _numpy()
    surface = _surface(of)
    corners = surface.vertices[surface.triangles]
    finite = numpy.isfinite(corners).all(axis=(1, 2))
    area = numpy.linalg.norm(
        numpy.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), axis=1
    )
    # The same three places whatever the order, to a tenth of a millimetre.
    keys = numpy.round(corners * 1e4).astype("i8")
    order = numpy.lexsort((keys[..., 2], keys[..., 1], keys[..., 0]), axis=1)
    keys = numpy.take_along_axis(keys, order[..., None], axis=1).reshape(len(keys), 9)
    flat = finite & (area > 1e-10)
    _, first, count = numpy.unique(keys[flat], axis=0, return_index=True, return_counts=True)
    twice = numpy.flatnonzero(flat)[first[count > 1]]
    out = {
        "triangles": {
            "count": int(len(surface.triangles)),
            "not_finite": int((~finite).sum()),
            "no_area": int((finite & (area <= 1e-10)).sum()),
        },
        "doubled": {
            "count": int((count - 1).sum()),
            "meshes": sorted({surface.meshes[surface.mesh[t]].id for t in twice})[:20],
        },
        "seams": _seams(surface, gap, closed),
    }
    if contacts is None and hasattr(of, "contacts"):
        contacts = of.contacts()
    if contacts is not None:
        out["assets"] = {
            "contacts": contacts,
            "off_the_ground": sorted(
                name for name, held in contacts.items() if not held["joined"] and _off(held) > 0.05
            ),
            "over_none": sorted(n for n, held in contacts.items() if held["gap"] is None),
        }
        if hasattr(of, "inspect_joins"):
            out["assets"]["faults"] = of.inspect_joins()
    return out


def _off(contact):
    """How far an asset is from what it stands on, once it is joined."""
    left = [held["left"] for held in contact["anchors"] if held["mode"] != "mark"]
    left = [far for far in left if far is not None] or [contact["gap"] or 0.0]
    return max(map(abs, left))


def _seams(surface, gap, closed):
    numpy = _numpy()
    ground = numpy.isin(surface.classes, GROUND)
    kept = ground[surface.mesh] if len(surface.meshes) else numpy.zeros(0, bool)
    triangles = surface.triangles[kept]
    if not len(triangles):
        return {"open_edges": 0, "cracks": 0, "widest": 0.0, "where": []}
    # Corners at one place are one corner.
    places = numpy.round(surface.vertices * 1e4).astype("i8")
    _, weld = numpy.unique(places, axis=0, return_inverse=True)
    weld = weld.reshape(-1)
    edges = numpy.concatenate([triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]])
    owners = numpy.tile(numpy.arange(len(triangles)), 3)
    named = numpy.sort(weld[edges], axis=1)
    _, first, count = numpy.unique(named, axis=0, return_index=True, return_counts=True)
    first = first[count == 1]
    length = numpy.linalg.norm(
        surface.vertices[edges[first, 0]] - surface.vertices[edges[first, 1]], axis=1
    )
    first = first[length > 1e-3]
    middle = surface.vertices[edges[first]].mean(axis=1)
    # The nearest ground that is not the edge's own triangle: that is looked for from a
    # little way out of it, square to the edge.
    own = surface.vertices[triangles[owners[first]]].mean(axis=1)
    along = surface.vertices[edges[first, 1]] - surface.vertices[edges[first, 0]]
    along /= numpy.linalg.norm(along, axis=1)[:, None]
    out = middle - own
    out -= (out * along).sum(axis=1)[:, None] * along
    size = numpy.linalg.norm(out, axis=1)
    fine = size > 1e-9
    middle, out, first = middle[fine], out[fine] / size[fine, None], first[fine]
    vertices = surface.vertices.astype("<f8").tobytes()
    data = triangles.tobytes()

    def far(step):
        points = numpy.ascontiguousarray(middle + out * step).astype("<f8")
        return numpy.frombuffer(_roadgen.measure(vertices, data, points.tobytes())[0], "<f8")

    # Just out of the edge the nearest is the edge itself, `closed` away, unless something
    # goes on from there. Half as far out as the gap is wide, the other side is as near.
    open_ = far(2 * closed) > 1.5 * closed
    width = numpy.full(len(middle), numpy.inf)
    for step in (gap / 32, gap / 16, gap / 8, gap / 4, gap / 2, gap):
        off = far(step)
        reached = off < 0.75 * step
        width = numpy.where(reached & ~numpy.isfinite(width), step + off, width)
    crack = open_ & numpy.isfinite(width)
    # That is within twice of how wide it is. The widest are measured.
    exact = width[crack]
    corners = surface.vertices[triangles]
    low, high = corners.min(axis=1), corners.max(axis=1)
    for k in numpy.argsort(-exact)[:50]:
        point = middle[crack][k]
        near = ((low <= point + gap) & (high >= point - gap)).all(axis=1)
        near[owners[first[crack][k]]] = False
        # Those few triangles, each with corners of its own.
        some = corners[near].reshape(-1, 3)
        data = numpy.arange(len(some), dtype="<u4").tobytes()
        found = _roadgen.measure(some.astype("<f8").tobytes(), data, point.astype("<f8").tobytes())[
            0
        ]
        exact[k] = min(exact[k], numpy.frombuffer(found, "<f8")[0])
    width[crack] = exact
    order = numpy.argsort(-exact)[:10]
    return {
        "open_edges": int(len(first)),
        "cracks": int(crack.sum()),
        "widest": float(exact.max()) if crack.any() else 0.0,
        "where": [
            {
                "position": [round(float(v), 3) for v in middle[crack][k]],
                "width": float(width[crack][k]),
                "mesh": surface.meshes[
                    surface.mesh[numpy.flatnonzero(kept)[owners[first[crack][k]]]]
                ].id,
            }
            for k in order
        ],
    }


# Against a photograph


def _picture(image):
    """A picture as rows of columns of colours from 0 to 1."""
    numpy = _numpy()
    if isinstance(image, (str, os.PathLike)):
        try:
            from PIL import Image
        except ImportError:
            raise ImportError("reading %s takes Pillow; or give the array" % image) from None
        image = numpy.asarray(Image.open(image).convert("RGB"))
    image = numpy.asarray(image)
    if image.dtype.kind in "ui":
        image = image / float(numpy.iinfo(image.dtype).max)
    image = image.astype(float)
    return image[..., None] if image.ndim == 2 else image[..., :3]


def _blurred(image, sigma=1.5, reach=5):
    numpy = _numpy()
    weights = numpy.exp(-(numpy.arange(-reach, reach + 1) ** 2) / (2.0 * sigma**2))
    weights /= weights.sum()
    for axis in (0, 1):
        slide = numpy.lib.stride_tricks.sliding_window_view(image, 2 * reach + 1, axis=axis)
        image = slide @ weights
    return image


def color_difference(photo, render):
    """How different two colours look at each pixel, as CIE 1976 has it: 2 or so can just be
    told, and 100 is black from white. Pictures in sRGB."""
    numpy = _numpy()

    def lab(image):
        image = numpy.broadcast_to(image, image.shape[:2] + (3,))
        linear = numpy.where(image <= 0.04045, image / 12.92, ((image + 0.055) / 1.055) ** 2.4)
        xyz = linear @ numpy.transpose(
            [
                [0.4124564 / 0.95047, 0.3575761 / 0.95047, 0.1804375 / 0.95047],
                [0.2126729, 0.7151522, 0.0721750],
                [0.0193339 / 1.08883, 0.1191920 / 1.08883, 0.9503041 / 1.08883],
            ]
        )
        x, y, z = numpy.where(
            xyz > (6 / 29) ** 3, numpy.cbrt(xyz), xyz * (29 / 6) ** 2 / 3 + 4 / 29
        ).transpose(2, 0, 1)
        return numpy.stack([116 * y - 16, 500 * (x - y), 200 * (y - z)], axis=2)

    return numpy.linalg.norm(lab(_picture(photo)) - lab(_picture(render)), axis=2)


def images(photo, render, mask=None, lpips=False):
    """How alike two pictures are: `psnr` in decibels, higher the more, `ssim`, 1 for the
    same, and `color`, the mean `color_difference`. Files or arrays, one size. `mask` is
    true where they are to be compared: not at the car's own bonnet, or somebody else's
    car. `lpips` too, if asked for."""
    numpy = _numpy()
    a, b = _picture(photo), _picture(render)
    if a.shape != b.shape:
        raise ValueError("the pictures are not one size: %s and %s" % (a.shape, b.shape))
    kept = numpy.ones(a.shape[:2], bool) if mask is None else numpy.asarray(mask, bool)
    if kept.shape != a.shape[:2] or not kept.any():
        raise ValueError("a mask is of the pictures' size and leaves something of them")
    error = float(((a - b) ** 2)[kept].mean())
    out = {
        "mse": error,
        # None is no difference at all, which JSON has no number for.
        "psnr": 10 * math.log10(1.0 / error) if error else None,
        "color": float(color_difference(a, b)[kept].mean()),
        "pixels": int(kept.sum()),
    }
    if min(a.shape[:2]) >= 11:
        mean_a, mean_b = _blurred(a), _blurred(b)
        var_a = _blurred(a * a) - mean_a**2
        var_b = _blurred(b * b) - mean_b**2
        both = _blurred(a * b) - mean_a * mean_b
        c1, c2 = 0.01**2, 0.03**2
        like = ((2 * mean_a * mean_b + c1) * (2 * both + c2)) / (
            (mean_a**2 + mean_b**2 + c1) * (var_a + var_b + c2)
        )
        inner = kept[5:-5, 5:-5]
        out["ssim"] = float(like[inner].mean()) if inner.any() else None
    if lpips:
        out["lpips"] = _lpips(a, b)
    return out


def _lpips(a, b):
    try:
        import lpips
        import torch
    except ImportError:
        raise ImportError("this takes `pip install lpips`") from None
    numpy = _numpy()

    def ready(image):
        image = numpy.broadcast_to(image, image.shape[:2] + (3,)).transpose(2, 0, 1)
        return torch.from_numpy((image * 2 - 1).astype("f4"))[None]

    with torch.no_grad():
        return float(lpips.LPIPS(net="alex", verbose=False)(ready(a), ready(b)))


def masks(truth, render, classes=None, ignore=()):
    """How far two pictures of classes agree: the `iou` of each, the area both give it over
    the area either does, and the `mean`. `classes` names the numbers, as `renders.json`
    does; those of `ignore` in `truth` are left out."""
    numpy = _numpy()
    truth, render = (
        numpy.asarray(m) if not isinstance(m, (str, os.PathLike)) else _numbers(m)
        for m in (truth, render)
    )
    if truth.shape != render.shape:
        raise ValueError("the masks are not one size: %s and %s" % (truth.shape, render.shape))
    names = {number: name for name, number in (classes or {}).items()}
    kept = ~numpy.isin(truth, list(ignore))
    truth, render = truth[kept], render[kept]
    iou = {}
    for number in numpy.union1d(truth, render):
        a, b = truth == number, render == number
        iou[names.get(int(number), str(int(number)))] = float((a & b).sum() / (a | b).sum())
    return {
        "iou": iou,
        "mean": float(numpy.mean(list(iou.values()))) if iou else None,
        "accuracy": float((truth == render).mean()) if truth.size else None,
    }


def depths(truth, render, mask=None):
    """How much farther a render has things than they were measured to be, in metres along
    the camera's axis: files or arrays. 0 and what is no number in `truth` was not
    measured, and where the render sees nothing is `unseen`."""
    numpy = _numpy()
    truth, render = (
        numpy.asarray(m if not isinstance(m, (str, os.PathLike)) else _numbers(m), float)
        for m in (truth, render)
    )
    if truth.shape != render.shape:
        raise ValueError("the depths are not one size: %s and %s" % (truth.shape, render.shape))
    kept = numpy.isfinite(truth) & (truth > 0.0)
    if mask is not None:
        kept &= numpy.asarray(mask, bool)
    seen = kept & numpy.isfinite(render)
    return {**statistics((render - truth)[seen]), "unseen": int((kept & ~seen).sum())}


def _numbers(path):
    numpy = _numpy()
    if os.fspath(path).endswith(".npy"):
        return numpy.load(path)
    from PIL import Image

    return numpy.asarray(Image.open(path))


def markings(road_map, camera, observed, spacing=0.25):
    """How many pixels the lines seen in a picture are from where the map's are. `camera`
    is the `Camera` it was taken with; `observed` is `{lane: {"left": pixels, "right":
    pixels}}`, `(u, v)` along the line. `None` for a line the camera cannot see."""

    def off(edge, pixels):
        line = project_line(camera, edge, spacing)
        return _along(line, pixels)[0] if len(line) > 1 else None

    return _beside(road_map, observed, off, within=(1, 2, 5, 10))


def project_line(camera, points, spacing=0.25):
    """Where a camera sees a line, in pixels: the first stretch of it that is in front."""
    points = [tuple(point) for point in points]
    line = []
    for a, b in zip(points, points[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / spacing))
        line += [tuple(p + (q - p) * k / steps for p, q in zip(a, b)) for k in range(steps)]
    out = []
    for point in line + points[-1:]:
        seen = camera.project(point)
        inside = seen is not None and (
            -camera.width <= seen[0] <= 2 * camera.width
            and -camera.height <= seen[1] <= 2 * camera.height
        )
        if inside:
            out.append(seen[:2])
        elif out:
            break
    return out


# Against the HD maps


def hd_map(road_map, tolerance=0.05, surface=None):
    """Whether the OpenDRIVE, the Lanelet2 and the 3D scene written from the map are of one
    map: each is written, read back from its file and compared through the traces.

    `connectivity`: the movements between lanes, by OpenDRIVE's links and by the points
    Lanelet2's lanelets share. `boundaries`: Lanelet2's against the IR's. `centrelines`:
    OpenDRIVE's lanes read back against the IR's, with their `width`. `surface`: how far
    each lane's middle is from the road that is drawn for it, and its `bank`, how far the
    lane is tilted from what is drawn, in degrees. `rules`: the regulatory elements, and
    that each still is what controls its lanes. `objects`: the stop lines, crosswalks,
    signs and lights, where each file has them, and whether each is drawn. `ok` is that
    nothing is over `tolerance` and nothing missing; `problems` says what is, in words.
    `surface` is the map's as a `Surface`, assets and all, if there is one already."""
    problems = []
    with tempfile.TemporaryDirectory() as folder:
        at = lambda name: os.path.join(folder, name)  # noqa: E731
        road_map.export_ir(at("map.ir.json"))
        road_map.export_opendrive(at("map.xodr"))
        road_map.export_lanelet2(at("map.osm"))
        trace = _roadgen.Trace.load(
            at("map.ir.json"), at("map.xodr.trace.json"), at("map.osm.trace.json")
        )
        read = _roadgen.read_opendrive(at("map.xodr"))
        read.write_read_trace(at("read.trace.json"))
        read.export_ir(at("read.ir.json"))
        read_trace = _roadgen.Trace.load(at("read.ir.json"), at("read.trace.json"))
        osm = _osm(at("map.osm"))
    out = {
        "connectivity": _connectivity(road_map, trace, osm, read, read_trace, problems),
        "boundaries": _shared_boundaries(road_map, trace, osm, tolerance, problems),
        "centrelines": _centrelines(road_map, trace, read, read_trace, tolerance, problems),
        "surface": _drawn(road_map, tolerance, problems),
        "rules": _rules(trace, osm, problems),
        "objects": _objects(road_map, trace, osm, read, read_trace, tolerance, problems),
    }
    meshes = road_map.meshes(assets=True) if surface is None else surface.meshes
    drawn = {element for mesh in meshes for element in mesh.elements}
    out["objects"]["not_drawn"] = [
        held["id"] for held in road_map.objects() if held["id"] not in drawn
    ]
    return {"ok": not problems, "problems": problems, **out}


def _osm(path):
    """A Lanelet2 file's nodes, ways and relations."""
    root = ElementTree.parse(path).getroot()
    tags = lambda held: {tag.get("k"): tag.get("v") for tag in held.findall("tag")}  # noqa: E731
    nodes = {}
    for node in root.findall("node"):
        held = tags(node)
        nodes[node.get("id")] = tuple(
            float(held.get(name, 0.0)) for name in ("local_x", "local_y", "ele")
        )
    ways = {
        way.get("id"): ([nd.get("ref") for nd in way.findall("nd")], tags(way))
        for way in root.findall("way")
    }
    relations = {
        relation.get("id"): (
            [(m.get("role"), m.get("type"), m.get("ref")) for m in relation.findall("member")],
            tags(relation),
        )
        for relation in root.findall("relation")
    }
    return {"nodes": nodes, "ways": ways, "relations": relations}


def _lanelets(road_map, trace, osm):
    """The lanelet of each lane that has one to itself."""
    out = {}
    for lane in road_map.lane_ids():
        for held in trace.from_ir(lane, "lanelet2"):
            kind, _, number = held["ref"].partition(":")
            if kind == "lanelet" and number in osm["relations"]:
                out.setdefault(lane, []).append(number)
    return out


def _sides(osm, lanelet):
    """A lanelet's left and right as the nodes of each, both the way it runs."""
    numpy = _numpy()
    members = osm["relations"][lanelet][0]
    sides = {}
    for role in ("left", "right"):
        [way] = [ref for held, kind, ref in members if held == role and kind == "way"]
        sides[role] = osm["ways"][way][0]
    ends = {
        role: [numpy.array(osm["nodes"][nodes[k]][:2]) for k in (0, -1)]
        for role, nodes in sides.items()
    }
    # A way two lanelets share runs one way, and one of them the other.
    left, right = ends["left"], ends["right"]
    same = numpy.linalg.norm(left[0] - right[0]) + numpy.linalg.norm(left[1] - right[1])
    crossed = numpy.linalg.norm(left[0] - right[1]) + numpy.linalg.norm(left[1] - right[0])
    if crossed < same:
        sides["right"] = sides["right"][::-1]
    # Up the left and down the right is clockwise, however far round the lane turns.
    ring = sides["left"] + sides["right"][::-1]
    x, y = numpy.array([osm["nodes"][node][:2] for node in ring], float).T
    x, y = x - x[0], y - y[0]
    if x @ numpy.roll(y, -1) - y @ numpy.roll(x, -1) > 0:
        sides = {role: nodes[::-1] for role, nodes in sides.items()}
    return sides


def _connectivity(road_map, trace, osm, read, read_trace, problems):
    wanted = set(road_map.connections())
    lanelets = _lanelets(road_map, trace, osm)
    starts, ends = {}, {}
    for lane, numbers in lanelets.items():
        for number in numbers:
            sides = _sides(osm, number)
            starts.setdefault((sides["left"][0], sides["right"][0]), set()).add(lane)
            ends.setdefault((sides["left"][-1], sides["right"][-1]), set()).add(lane)
    found = {
        (a, b) for at, before in ends.items() for a in before for b in starts.get(at, ()) if a != b
    }
    # On foot one goes either way: two pavements may meet at the starts of both, or the ends.
    met = {}
    for held in (starts, ends):
        for at, lanes in held.items():
            lanes = {lane for lane in lanes if road_map.lane_type(lane) == "sidewalk"}
            met.setdefault(frozenset(at), set()).update(lanes)
    found |= {(a, b) for lanes in met.values() for a in lanes for b in lanes if (a, b) in wanted}
    names = _read_names(read, read_trace, trace)
    links = {(names[a], names[b]) for a, b in read.connections() if a in names and b in names}

    def walked(lane):
        return road_map.lane_type(lane) == "sidewalk"

    def compared(kind, lanes, found):
        both = {pair for pair in wanted if pair[0] in lanes and pair[1] in lanes}
        # And a file may have the two either way round.
        on_foot = {pair for pair in both | found if all(map(walked, pair))}
        found = {
            pair[::-1] if pair in on_foot and pair not in both and pair[::-1] in both else pair
            for pair in found
        }
        lost, made = sorted(both - found), sorted(found - wanted)
        for a, b in lost:
            problems.append("%s: %s does not lead to %s" % (kind, a, b))
        for a, b in made:
            problems.append("%s: %s leads to %s, which the map does not have" % (kind, a, b))
        return {"compared": len(both), "lost": lost, "made": made}

    return {
        "movements": len(wanted),
        "lanelet2": compared("Lanelet2", lanelets, found),
        "opendrive": compared("OpenDRIVE", set(names.values()), links),
    }


def _read_names(read, read_trace, trace):
    """The lane each lane read back from the OpenDRIVE was written from."""
    out = {}
    for lane in read.lane_ids():
        sources = {
            held["ir"]
            for ref in read_trace.from_ir(lane, "opendrive")
            if ref["ref"].startswith("lane:")
            for held in trace.to_ir("opendrive", ref["ref"])
            if held["ir"].startswith("lane/")
        }
        if len(sources) == 1:
            out[lane] = sources.pop()
    return out


def _between(points, others):
    """How far each point of a line is from another line."""
    numpy = _numpy()
    return numpy.abs(_along(others, points)[0])


def _shared_boundaries(road_map, trace, osm, tolerance, problems):
    numpy = _numpy()
    off, width = [], []
    for lane, numbers in _lanelets(road_map, trace, osm).items():
        if len(numbers) != 1:
            continue
        nodes = _sides(osm, numbers[0])
        lines = {role: _local(road_map, osm, held) for role, held in nodes.items()}
        for role, edge in zip(("left", "right"), road_map.lane_boundaries(lane)):
            error = _between(lines[role], edge)
            off.append(error)
            if error.max() > tolerance:
                problems.append("Lanelet2: the %s of %s is %.3f m off" % (role, lane, error.max()))
        # The middle is between the two: left of the one and right of the other.
        middle = numpy.asarray(road_map.lane_centerline(lane))
        left, right = _along(lines["left"], middle)[0], _along(lines["right"], middle)[0]
        width.append(numpy.abs(numpy.abs(left) - numpy.abs(right)))
        if (left > tolerance).any() or (right < -tolerance).any():
            problems.append("Lanelet2: %s does not run between its own boundaries" % lane)
    return {
        "lanes": len(width),
        **statistics(numpy.concatenate(off) if off else []),
        "centreline_off_middle": statistics(numpy.concatenate(width) if width else []),
    }


def _local(road_map, osm, nodes):
    """Nodes in the map's frame: a file has them in Autoware's."""
    return road_map.from_autoware([osm["nodes"][node] for node in nodes])


def _centrelines(road_map, trace, read, read_trace, tolerance, problems):
    numpy = _numpy()
    off, wide, names = [], [], _read_names(read, read_trace, trace)
    for lane, source in names.items():
        points = numpy.asarray(read.lane_centerline(lane))
        line = numpy.asarray(road_map.lane_centerline(source))
        plan, station = _along(line, points)
        heights = numpy.interp(station, _chain(line), line[:, 2])
        error = numpy.hypot(plan, points[:, 2] - heights)
        off.append(error)
        if error.max() > tolerance:
            problems.append("OpenDRIVE: the middle of %s is %.3f m off" % (source, error.max()))
        theirs, ours = _widths(read, lane), _widths(road_map, source)
        error = numpy.interp(ours[0], *theirs) - ours[1]
        wide.append(error)
        if numpy.abs(error).max() > tolerance:
            problems.append(
                "OpenDRIVE: %s is %.3f m off its width" % (source, numpy.abs(error).max())
            )
    lost = sorted(set(road_map.lane_ids()) - set(names.values()))
    return {
        "lanes": len(names),
        "not_read_back": lost,
        "width": statistics(numpy.concatenate(wide) if wide else []),
        **statistics(numpy.concatenate(off) if off else []),
    }


def _widths(road_map, lane):
    """How wide a lane is, by how far along its left edge, as a share of all of it."""
    numpy = _numpy()
    left, right = (numpy.asarray(edge) for edge in road_map.lane_boundaries(lane))
    along = _chain(left)
    return along / max(along[-1], 1e-9), _between(left, right)


def _objects(road_map, trace, osm, read, read_trace, tolerance, problems):
    """Where Lanelet2 and OpenDRIVE have what stands along the road, and is painted on it."""
    numpy = _numpy()
    theirs = {}
    for held in read.objects():
        # Not by what has a role in it: a controller is of every light it switches.
        for ref in read_trace.from_ir(held["id"], "opendrive"):
            for source in trace.to_ir("opendrive", ref["ref"]) if ref["role"] is None else ():
                if source["role"] is None:
                    theirs.setdefault(source["ir"], held["lines"])
    off, kinds = {"lanelet2": [], "opendrive": []}, {}
    for held in road_map.objects():
        name, kind = held["id"], held["kind"]
        kinds[kind] = kinds.get(kind, 0) + 1
        lines = {"opendrive": theirs.get(name)}
        ways = [
            ref["ref"].partition(":")[2]
            for ref in trace.from_ir(name, "lanelet2")
            if ref["ref"].startswith("linestring:") and ref["role"] is None
        ]
        lines["lanelet2"] = [_local(road_map, osm, osm["ways"][way][0]) for way in ways]
        ours = numpy.concatenate([numpy.asarray(line) for line in held["lines"]])
        for where, found in lines.items():
            word = "OpenDRIVE" if where == "opendrive" else "Lanelet2"
            if not found:
                if kind != "barrier":
                    problems.append("%s: %s is not there" % (word, name))
                continue
            error = _nearest(ours, found, joined=True)
            off[where].append(error)
            if error.max() > tolerance:
                problems.append("%s: %s is %.3f m off" % (word, name, error.max()))
    return {
        "kinds": kinds,
        **{where: statistics(numpy.concatenate(held or [[]])) for where, held in off.items()},
    }


def _drawn(road_map, tolerance, problems):
    """How far under or over each lane's middle the surface drawn for it is. A pavement
    the map says no height of is drawn a kerb up, `kerb_height`, so those are apart."""
    numpy = _numpy()
    surface = Surface(road_map.meshes(classes=GROUND))
    off, raised, bare = [], [], []
    names = road_map.lane_ids()
    lines = [numpy.asarray(road_map.lane_centerline(lane)) for lane in names]
    points = numpy.concatenate(lines) if lines else numpy.zeros((0, 3))
    found = surface.measure(points)
    ends = numpy.cumsum([len(line) for line in lines])[:-1]
    errors = numpy.split(found["height"] - points[:, 2], ends)
    for lane, error, under in zip(names, errors, numpy.split(found["under"], ends)):
        inside = numpy.isfinite(error)
        if inside.mean() < 0.5:
            bare.append(lane)
            continue
        under = surface.classes[surface.mesh[under[inside]]]
        pavement = numpy.isin(under, ("sidewalk", "curb"))
        off.append(error[inside][~pavement])
        raised.append(error[inside][pavement])
    whole = numpy.concatenate(off) if off else numpy.zeros(0)
    out = {
        **statistics(whole),
        "bank": _banks(road_map, surface, [name for name in names if name not in set(bare)]),
        "pavements": statistics(numpy.concatenate(raised) if raised else []),
        "lanes": len(off),
        "lanes_not_drawn": bare,
    }
    for lane in bare:
        problems.append("3D: there is no ground under %s" % lane)
    # A rut or a hump is meant to be off the plain road, so that is told and no fault;
    # the most of it is on it.
    if len(whole) and out["median"] > tolerance:
        problems.append("3D: the ground is %.3f m off the lanes" % out["median"])
    return out


def _banks(road_map, surface, lanes):
    """How far lanes are tilted from the ground that is drawn, in degrees: both looked at
    a fifth in from either edge."""
    numpy = _numpy()
    sides, tilted = [], []
    for lane in lanes:
        left, right = (numpy.asarray(edge) for edge in road_map.lane_boundaries(lane))
        share = _along(right, left)[1]
        along = _chain(right)
        right = numpy.stack([numpy.interp(share, along, right[:, k]) for k in range(3)], axis=1)
        sides += [left * 0.8 + right * 0.2, left * 0.2 + right * 0.8]
    if not sides:
        return statistics([])
    heights = numpy.split(
        surface.measure(numpy.concatenate(sides))["height"],
        numpy.cumsum([len(side) for side in sides])[:-1],
    )
    for k in range(0, len(sides), 2):
        a, b = sides[k], sides[k + 1]
        far = numpy.hypot(*(a - b)[:, :2].T)
        drawn, meant = heights[k] - heights[k + 1], a[:, 2] - b[:, 2]
        kept = numpy.isfinite(drawn) & (far > 0.5)
        tilted.append(numpy.degrees(numpy.arctan2(drawn, far) - numpy.arctan2(meant, far))[kept])
    return statistics(numpy.concatenate(tilted), within=(0.1, 0.5, 1))


def _rules(trace, osm, problems):
    """The regulatory elements, and that each is of a lane, a line and what is seen."""
    referred = {}
    for number, (members, tags) in osm["relations"].items():
        if tags.get("type") == "lanelet":
            for role, kind, ref in members:
                if role == "regulatory_element" and kind == "relation":
                    referred.setdefault(ref, []).append(number)
    kinds, lights, unlined = {}, 0, []
    for number, (members, tags) in osm["relations"].items():
        if tags.get("type") != "regulatory_element":
            continue
        kind = tags.get("subtype", "other")
        kinds[kind] = kinds.get(kind, 0) + 1
        said = trace.to_ir("lanelet2", "regulatory_element:%s" % number)
        name = said[0]["ir"] if said else "regulatory element %s" % number
        if number not in referred:
            problems.append("Lanelet2: no lane has %s" % name)
        for role, member, ref in members:
            held = {"way": osm["ways"], "relation": osm["relations"], "node": osm["nodes"]}
            if ref not in held[member]:
                problems.append("Lanelet2: the %s of %s is not there" % (role, name))
        if kind == "traffic_light":
            lights += 1
            if not any(role == "ref_line" for role, _, _ in members):
                unlined.append(name)
            if not any(role == "refers" for role, _, _ in members):
                problems.append("Lanelet2: %s has no light" % name)
    return {
        "regulatory_elements": kinds,
        "traffic_lights": lights,
        # Which the map may well say: it is told, and is no disagreement.
        "lights_without_a_stop_line": unlined,
    }


def report(path=None, **parts):
    """The parts that were evaluated, as one document: `report("evaluation.json",
    cloud=cloud(m, points), hd_map=hd_map(m))`. Written to `path` if one is given."""
    document = {"format": "roadgen-evaluation", "version": 1, **parts}
    if path is not None:
        os.makedirs(os.path.dirname(os.path.abspath(os.fspath(path))), exist_ok=True)
        with open(path, "w", encoding="utf-8") as file:
            json.dump(document, file, indent=1, ensure_ascii=False, allow_nan=False)
            file.write("\n")
    return document
