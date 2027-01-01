"""Where things are that were found in pictures.

    for time, boxes in detections:                   # what a detector says of each picture
        camera = front.along([(time, seen.ego(time))], mount=camera_to_base_link)[0]
        found += [(camera, box, 0.9) for box in boxes]
    for light in lights(found):
        for index in light["boxes"]:
            camera = found[index][0]
            seen.light(light["position"], size=light["size"], time=camera.time, ...)

    [points] = on_the_road(surface, [(camera, [(u0, v0), (u1, v1)])])
    if points is not None:
        seen.stop_line(points, time=camera.time)

A box in one picture says which way a thing is and not how far. From places some metres apart
it is where the ways meet, and `lights` works out which boxes are of one thing by whether they
do. What is painted on the road is where the way to it meets the road of the map.

Needs numpy.
"""

import math

from .evaluate import _numpy
from .lens import rays

__all__ = ["lights", "on_the_road"]

#: How high a light's housing is, in metres: three lamps side by side, or one over another.
_HIGH = (0.2, 2.0)
#: How much larger one box may have a thing than another of the same thing.
_LIKE = 1.6
#: How many of the others are tried with each box.
_PAIRS = 60


def lights(boxes, error=0.004, sure=0.5, least=3, far=80.0):
    """The things that boxes in pictures are of. `boxes` are `(camera, (left, top, right,
    bottom), confidence)`, in pixels whose middles are at whole numbers, each `Camera` with
    its pose on the map and its `time`.

    `error` is how far off the way to a box is, in radians: the detector's, the camera's and
    the pose's together. What is known no better than to `sure` metres is left out, which is
    what was seen from too few places or from too far; so is what fewer than `least` pictures
    have. Nothing is looked for further than `far` metres away.

    Returns a dictionary each: `position`, the middle; `size`, how wide and high; `error`, in
    metres, the way it is known the worst; and `boxes`, the indices of those that are of it."""
    numpy = _numpy()
    if not boxes:
        return []
    eyes = numpy.array([camera.pose.position for camera, *_ in boxes], dtype=float)
    ways = numpy.array([_way(camera, box) for camera, box, *_ in boxes])
    # How wide and how high each is at a metre's distance.
    sizes = numpy.array([
        ((right - left + 1.0) / camera.fx, (bottom - top + 1.0) / camera.fy)
        for camera, (left, top, right, bottom), *_ in boxes
    ])  # fmt: skip
    weights = numpy.array([float(rest[0]) if rest else 1.0 for _, _, *rest in boxes])
    # Two boxes in one picture are two things.
    known = {}
    pictures = numpy.array([
        known.setdefault((camera.name, camera.time, camera.pose.position), len(known))
        for camera, *_ in boxes
    ])  # fmt: skip
    left = numpy.isfinite(ways).all(axis=1)
    finder = _Finder(eyes, ways, sizes, weights, pictures, left, error, far)
    out = []
    # The largest first, which are the nearest, and the best known.
    for seed in numpy.argsort(-sizes[:, 1], kind="stable").tolist():
        if not finder.left[seed]:
            continue
        found = finder.about(seed)
        if found is None:
            continue
        place, own, off = found
        if len(own) < least or off > sure:
            continue
        finder.left[own] = False
        depth = numpy.linalg.norm(eyes[own] - place, axis=1)[:, None]
        # From the side it looks narrower than it is.
        wide, high = numpy.quantile(sizes[own] * depth, (0.75, 0.5), axis=0).diagonal()
        out.append({
            "position": tuple(place.tolist()), "size": (float(wide), float(high)),
            "error": off, "boxes": own.tolist(),
        })  # fmt: skip
    return out


class _Finder:
    def __init__(self, eyes, ways, sizes, weights, pictures, left, error, far):
        self.eyes, self.ways, self.sizes, self.weights = eyes, ways, sizes, weights
        self.pictures, self.left, self.error, self.far = pictures, left, error, far

    def about(self, seed):
        """The place that most of the boxes agree on that the one of `seed` is of."""
        numpy = _numpy()
        eye, way = self.eyes[seed], self.ways[seed]
        near = self.left & (numpy.linalg.norm(self.eyes - eye, axis=1) < self.far)
        near &= self.ways @ way > 0.2
        its = numpy.flatnonzero(near)
        others = its[self.pictures[its] != self.pictures[seed]]
        # Where the two ways are nearest to each other.
        between = self.eyes[others] - eye
        cosine = self.ways[others] @ way
        sine = 1.0 - cosine**2
        with numpy.errstate(divide="ignore", invalid="ignore"):
            a, b = between @ way, (between * self.ways[others]).sum(axis=1)
            depth, other = (a - b * cosine) / sine, (a * cosine - b) / sine
        good = (sine > (2.0 * self.error) ** 2) & (depth > 2.0) & (depth < self.far) & (other > 2.0)
        if not good.any():
            return None
        depth, sine = depth[good], sine[good]
        # The pairs that say the most are those from the most different sides.
        depth = depth[numpy.argsort(-sine, kind="stable")]
        depth = depth[numpy.linspace(0, len(depth) - 1, min(_PAIRS, len(depth))).astype(int)]
        best = None
        for middle in eye + depth[:, None] * way:
            own, score = self.agree(its, middle, seed)
            if best is None or score > best[0]:
                best = score, middle, own
        _, place, own = best
        for _ in range(6):
            if len(own) < 2:
                return None
            place, off = self.meet(own, place)
            again, _ = self.agree(its, place, seed)
            if numpy.array_equal(again, own):
                break
            own = again
        return (place, own, off) if seed in own else None

    def agree(self, its, place, seed):
        """Which boxes have something of the size of the seed's there, one of each picture,
        and how well they do."""
        numpy = _numpy()
        away = place - self.eyes[its]
        depth = numpy.linalg.norm(away, axis=1)
        turn = numpy.linalg.norm(numpy.cross(away / depth[:, None], self.ways[its]), axis=1)
        high = self.sizes[its, 1] * depth
        own = numpy.linalg.norm(place - self.eyes[seed]) * self.sizes[seed, 1]
        good = (turn < 3.0 * self.error) & (depth > 2.0) & (depth < self.far)
        good &= (
            (high < own * _LIKE) & (high * _LIKE > own) & (away * self.ways[its] > 0).any(axis=1)
        )
        if not _HIGH[0] <= own <= _HIGH[1]:
            good[:] = False
        order = numpy.flatnonzero(good)[numpy.argsort(turn[good], kind="stable")]
        _, first = numpy.unique(self.pictures[its[order]], return_index=True)
        order = order[first]
        score = float(
            (self.weights[its[order]] * (1.0 - (turn[order] / self.error) ** 2 / 9)).sum()
        )
        return numpy.sort(its[order]), score

    def meet(self, own, place):
        """Where some ways meet as well as they do, and how well that is known the way it is
        known the worst."""
        numpy = _numpy()
        depth = numpy.linalg.norm(place - self.eyes[own], axis=1)
        across = numpy.eye(3) - self.ways[own][:, :, None] * self.ways[own][:, None, :]
        weight = self.weights[own] / (depth * self.error) ** 2
        whole = (across * weight[:, None, None]).sum(axis=0)
        held = (across @ self.eyes[own][:, :, None])[:, :, 0]
        place = numpy.linalg.solve(whole, (held * weight[:, None]).sum(axis=0))
        return place, float(1.0 / math.sqrt(max(numpy.linalg.eigvalsh(whole)[0], 1e-12)))


def on_the_road(surface, places, far=40.0):
    """Where on the road what pictures show of it is. `places` are `(camera, pixels)`, and
    what is returned is for each the points of the map, for `Observations`, or None if one
    of them is further than `far` metres: the further it is, the more a small turn of the
    camera does. `surface` is an `evaluate.Surface` of the map's roads. All of a log at once
    takes little longer than one picture."""
    numpy = _numpy()
    places = [
        (camera, numpy.asarray(pixels, dtype=float).reshape(-1, 2)) for camera, pixels in places
    ]
    if not places:
        return []
    ways = numpy.concatenate([
        rays(camera, pixels) @ numpy.array(camera.pose.rotation()).T for camera, pixels in places
    ])  # fmt: skip
    eyes = numpy.array([camera.pose.position for camera, _ in places], dtype=float)
    counts = [len(pixels) for _, pixels in places]
    # The height of the road under where the way has come to is where it goes to next; and
    # beside the road, where the end of what is painted may be, that of the nearest road
    # as it would go on.
    down = numpy.where(ways[:, 2] < -1e-3, ways[:, 2], numpy.nan)
    height = numpy.repeat(surface.measure(eyes)["height"], counts)
    eyes = numpy.repeat(eyes, counts, axis=0)
    for _ in range(12):
        points = eyes + ways * ((height - eyes[:, 2]) / down)[:, None]
        there = numpy.linalg.norm(points - eyes, axis=1) < 2.0 * far
        if not there.any():
            break
        now = numpy.full(len(points), numpy.nan)
        now[there] = _height(surface, points[there])
        # Half way each time, so that a kerb does not have it go to and fro.
        height = numpy.where(numpy.isfinite(now), (height + now) / 2.0, height)
    good = numpy.linalg.norm(points - eyes, axis=1) <= far
    ends = numpy.cumsum(counts)[:-1]
    return [
        part if fine.all() else None
        for part, fine in zip(numpy.split(points, ends), numpy.split(good, ends))
    ]


def _height(surface, points, beside=5.0):
    numpy = _numpy()
    found = surface.measure(points)
    height = found["height"].copy()
    off = ~numpy.isfinite(height) & (found["triangle"] >= 0) & (found["distance"] < beside)
    if off.any():
        nearest = found["triangle"][off]
        normals = surface.normals(nearest)
        flat = numpy.where(numpy.abs(normals[:, 2]) > 0.5, normals[:, 2], numpy.nan)
        first = surface.vertices[surface.triangles[nearest][:, 0]]
        across = ((points[off] - first)[:, :2] * normals[:, :2]).sum(axis=1)
        height[off] = first[:, 2] - across / flat
    return height


def _way(camera, box):
    """The way to the middle of a box, on the map."""
    left, top, right, bottom = box
    way = rays(camera, ((left + right) / 2.0, (top + bottom) / 2.0))
    return _numpy().array(camera.pose.rotation()) @ way
