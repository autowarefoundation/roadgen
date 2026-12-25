"""What the lens of a real camera does to its picture, there and back.

A `roadgen.frames.Camera` says which `model` its lens is of and the `distortion` it has, in
OpenCV's numbers and their order:

    pinhole         none
    brown_conrady   k1 k2 p1 p2 k3 k4 k5 k6, as many as there are: `cv2.projectPoints`
    fisheye         k1 k2 k3 k4: `cv2.fisheye`, the equidistant lens

A session renders through any of them, every pass alike. Or a photograph is made what a
pinhole would have taken, and compared with a render of that:

    straight = lens.undistorted(camera)
    photograph = lens.remap(photograph, camera, straight, "rgb")
    labels = lens.remap(labels, camera, straight, "semantic")

A pixel's middle is at whole numbers, as everywhere in RoadGen.
"""

import functools
import math

__all__ = ["BLENDED", "Face", "covers", "faces", "pixels", "rays", "remap", "undistorted"]

#: The passes whose values may be mixed: between two colours is a colour. Between the
#: numbers of two classes is a third class, and between two depths a place where nothing is.
BLENDED = ("rgb", "albedo", "roughness")

# A single flat picture does for what is within so much of straight ahead; what sees more is
# put together from the sides of a cube.
_FLAT = math.tan(math.radians(60.0))
# No side of a picture that is only on the way to another is larger.
_LARGEST = 8192


def _numpy():
    import numpy

    return numpy


def _plain(camera):
    return camera if isinstance(camera, dict) else camera.to_dict()


def is_distorted(camera):
    return _plain(camera).get("model", "pinhole") != "pinhole"


def _coefficients(camera):
    held = [float(value) for value in camera.get("distortion", ())]
    return held + [0.0] * (8 - len(held))


def _limit(camera):
    return _farthest(camera["model"], tuple(camera.get("distortion", ())))


@functools.lru_cache(64)
def _farthest(model, distortion):
    """How far off the axis a lens sees: the largest angle, or for `brown_conrady` its
    tangent, up to which what is farther out in the scene is farther out in the picture.
    Beyond it the numbers mean nothing, and would show things a second time."""
    numpy = _numpy()
    fisheye, held = model == "fisheye", _coefficients({"distortion": distortion})
    at = numpy.linspace(0.0, math.pi if fisheye else 20.0, 20001)
    out = _angle(at, held)[0] if fisheye else at * _radial(at * at, held)[0]
    back = numpy.flatnonzero(~(numpy.diff(out) > 0.0))
    return float(at[back[0]] if len(back) else at[-1])


def _angle(angle, held):
    """What a fisheye makes of an angle, and how fast that grows with it."""
    square = angle * angle
    out, slope = 0.0, 0.0
    for power in (4, 3, 2, 1):
        out = (out + held[power - 1]) * square
        slope = slope * square + (2 * power + 1) * held[power - 1]
    return angle * (1.0 + out), 1.0 + slope * square


def _radial(square, held):
    """The part of Brown and Conrady's that is the same all round, by the square of the
    distance from the axis, and its slope by that."""
    k1, k2, _, _, k3, k4, k5, k6 = held
    above = 1.0 + square * (k1 + square * (k2 + square * k3))
    below = 1.0 + square * (k4 + square * (k5 + square * k6))
    rise = k1 + square * (2.0 * k2 + square * 3.0 * k3)
    fall = k4 + square * (2.0 * k5 + square * 3.0 * k6)
    return above / below, (rise * below - above * fall) / (below * below)


def _bent(x, y, held):
    """Where Brown and Conrady have a point of the plane a metre ahead, and how that moves
    with it: `x`, `y` and the slopes, x by x, x by y (which is y by x) and y by y."""
    p1, p2 = held[2:4]
    square = x * x + y * y
    radial, slope = _radial(square, held)
    across = x * radial + 2.0 * p1 * x * y + p2 * (square + 2.0 * x * x)
    down = y * radial + p1 * (square + 2.0 * y * y) + 2.0 * p2 * x * y
    mixed = 2.0 * (x * y * slope + p1 * x + p2 * y)
    by_x = radial + 2.0 * x * x * slope + 2.0 * p1 * y + 6.0 * p2 * x
    by_y = radial + 2.0 * y * y * slope + 6.0 * p1 * y + 2.0 * p2 * x
    return across, down, by_x, mixed, by_y


def pixels(camera, points):
    """Where a camera has points of its own frame in its picture: an array of `u` and `v`,
    nan for what it cannot see at all. They may be beyond the picture's edge."""
    numpy = _numpy()
    camera, points = _plain(camera), numpy.asarray(points, float)
    x, y, z = numpy.moveaxis(points, -1, 0)
    if "metres_per_pixel" in camera:
        size = camera["metres_per_pixel"]
        out = [x / size + camera["width"] / 2 - 0.5, y / size + camera["height"] / 2 - 0.5]
        return numpy.stack(out, axis=-1)
    model = camera.get("model", "pinhole")
    with numpy.errstate(divide="ignore", invalid="ignore"):
        if model == "fisheye":
            off = numpy.hypot(x, y)
            angle = numpy.arctan2(off, z)
            there = angle <= _limit(camera)
            by = _angle(angle, _coefficients(camera))[0] / off
            x, y = numpy.where(off > 0.0, x * by, 0.0), numpy.where(off > 0.0, y * by, 0.0)
        else:
            there = z > 0.0
            x, y = x / z, y / z
            if model != "pinhole":
                there &= numpy.hypot(x, y) <= _limit(camera)
                x, y = _bent(x, y, _coefficients(camera))[:2]
    out = numpy.stack([camera["fx"] * x + camera["cx"], camera["fy"] * y + camera["cy"]], axis=-1)
    out[~there] = numpy.nan
    return out


def rays(camera, at=None):
    """Which way each pixel of a camera looks, in its own frame, as unit vectors by row and
    column; or each of the places `at`, `u` and `v`. Nan is where the lens shows nothing."""
    camera = _plain(camera)
    if at is None and is_distorted(camera):
        return _all_rays(_known_by(camera))
    return _rays(camera, at)


# What of a camera its rays are by, wherever it is.
_LENS = ("model", "distortion", "fx", "fy", "cx", "cy", "width", "height")


def _known_by(camera):
    held = {"distortion": (), **camera}
    return tuple(tuple(held[k]) if k == "distortion" else held[k] for k in _LENS)


@functools.lru_cache(4)
def _all_rays(known_by):
    """Of a lens that many pictures are through, worked out once; not to be written on."""
    out = _rays(dict(zip(_LENS, known_by)), None)
    out.flags.writeable = False
    return out


def _rays(camera, at):
    numpy = _numpy()
    if at is None:
        at = numpy.stack(
            numpy.meshgrid(*map(numpy.arange, (camera["width"], camera["height"]))), -1
        )
    at = numpy.asarray(at, float)
    if "metres_per_pixel" in camera:
        return numpy.broadcast_to([0.0, 0.0, 1.0], (*at.shape[:-1], 3))
    x = (at[..., 0] - camera["cx"]) / camera["fx"]
    y = (at[..., 1] - camera["cy"]) / camera["fy"]
    model = camera.get("model", "pinhole")
    if model == "fisheye":
        held, limit, far = _coefficients(camera), _limit(camera), numpy.hypot(x, y)
        angle = numpy.minimum(far, limit)
        for _ in range(20):
            out, slope = _angle(angle, held)
            angle = numpy.clip(
                angle - (out - far) / numpy.where(slope > 1e-6, slope, 1.0), 0, limit
            )
        seen = numpy.abs(_angle(angle, held)[0] - far) < 1e-9
        by = numpy.sin(angle) / numpy.where(far > 0.0, far, 1.0)
        out = numpy.stack([x * by, y * by, numpy.cos(angle)], axis=-1)
    else:
        seen = numpy.ones(x.shape, bool)
        if model != "pinhole":
            x, y, seen = _straight(x, y, camera)
        out = numpy.stack([x, y, numpy.ones(x.shape)], axis=-1)
        out /= numpy.linalg.norm(out, axis=-1, keepdims=True)
    out[~seen] = numpy.nan
    return out


def _straight(across, down, camera):
    """`_bent` the other way, by Newton's method, and where there is such a way."""
    numpy = _numpy()
    held, limit = _coefficients(camera), _limit(camera)
    x, y = across, down
    for _ in range(30):
        far = numpy.hypot(x, y)
        by = numpy.where(far > limit, limit / numpy.maximum(far, 1e-12), 1.0)
        x, y = x * by, y * by
        got, low, by_x, mixed, by_y = _bent(x, y, held)
        size = by_x * by_y - mixed * mixed
        size = numpy.where(numpy.abs(size) > 1e-9, size, 1.0)
        got, low = got - across, low - down
        x = x - (by_y * got - mixed * low) / size
        y = y - (by_x * low - mixed * got) / size
    got, low = _bent(x, y, held)[:2]
    off = numpy.hypot(got - across, low - down)
    return x, y, (off < 1e-9) & (numpy.hypot(x, y) <= limit)


def undistorted(camera):
    """The pinhole with the same place, size and matrix. What it sees less of than the lens,
    or more, is `covers`'s to say; any other `Camera` in the same place does as well."""
    data = {name: value for name, value in camera.to_dict().items() if name != "distortion"}
    return type(camera).from_dict({**data, "model": "pinhole"})


def covers(camera, to):
    """Which pixels of `to` are within the picture of `camera`: where `remap` has something."""
    return _known(camera, _sources(camera, to))


def _sources(camera, to):
    """Where in the picture of `camera` each pixel of `to`, in the same place, looks."""
    if "metres_per_pixel" in _plain(camera) or "metres_per_pixel" in _plain(to):
        raise ValueError("a view with no perspective has no lens")
    return pixels(camera, rays(to))


def _known(camera, at):
    camera = _plain(camera)
    with _numpy().errstate(invalid="ignore"):
        inside = (at >= -0.5) & (at < [camera["width"] - 0.5, camera["height"] - 0.5])
    return inside.all(axis=-1)


def remap(picture, camera, to, kind, outside=0):
    """The picture that `camera` took as `to`, another in the same place and looking the
    same way, would have: undistorted if `to` is a pinhole, distorted if `camera` is one.
    `kind` is the pass it is of. Those of `BLENDED` are mixed between pixels; of any other
    the nearest pixel's is taken, so that no number comes out that did not go in. What
    `camera` did not see is `outside`."""
    numpy = _numpy()
    picture, plain = numpy.asarray(picture), _plain(camera)
    if picture.shape[:2] != (plain["height"], plain["width"]):
        raise ValueError(
            "a picture %d by %d, of a camera that is %d by %d"
            % (*picture.shape[1::-1], plain["width"], plain["height"])
        )
    at = _sources(camera, to)
    known = _known(camera, at)
    out = numpy.full((*known.shape, *picture.shape[2:]), outside, picture.dtype)
    out[known] = (mixed if kind in BLENDED else nearest)(picture, at[known])
    return out


def nearest(picture, at):
    """The values of the pixels that places `u`, `v` are in."""
    numpy = _numpy()
    column, row = numpy.floor(at + 0.5).astype(int).T
    return picture[row, column]


def mixed(picture, at):
    """The values at places `u`, `v`, between those of the four pixels round each."""
    numpy = _numpy()
    last = numpy.array(picture.shape[1::-1]) - 1
    at = numpy.clip(at, 0.0, last)
    first = numpy.minimum(at.astype(int), numpy.maximum(last - 1, 0))
    share = (at - first).reshape(len(at), 2, *[1] * (picture.ndim - 2))
    (left, top), (right, low) = first.T, numpy.minimum(first + 1, last).T
    across, down = share[:, 0], share[:, 1]
    upper = picture[top, left] * (1.0 - across) + picture[top, right] * across
    lower = picture[low, left] * (1.0 - across) + picture[low, right] * across
    out = upper * (1.0 - down) + lower * down
    whole = numpy.issubdtype(picture.dtype, numpy.integer)
    return (numpy.rint(out) if whole else out).astype(picture.dtype)


# The sides of a cube, as rotations of a camera that looks ahead, a quaternion and a matrix
# of each: ahead, right, left, down, up and behind.
_HALF = math.sqrt(0.5)
_SIDES = (
    ((1.0, 0.0, 0.0, 0.0), ((1, 0, 0), (0, 1, 0), (0, 0, 1))),
    ((_HALF, 0.0, _HALF, 0.0), ((0, 0, 1), (0, 1, 0), (-1, 0, 0))),
    ((_HALF, 0.0, -_HALF, 0.0), ((0, 0, -1), (0, 1, 0), (1, 0, 0))),
    ((_HALF, -_HALF, 0.0, 0.0), ((1, 0, 0), (0, 0, 1), (0, -1, 0))),
    ((_HALF, _HALF, 0.0, 0.0), ((1, 0, 0), (0, 0, -1), (0, 1, 0))),
    ((0.0, 0.0, 1.0, 0.0), ((-1, 0, 0), (0, 1, 0), (0, 0, -1))),
)


class Face:
    """One of the pinholes that a picture with a distorting lens is put together from:
    `camera` as plain values; `where`, the pixels of the picture that are from it, rows and
    columns; and `at`, the places in its own each of those looks."""

    def __init__(self, camera, where, at):
        self.camera, self.where, self.at = camera, where, at


def faces(camera, finer=1.0):
    """The pinhole cameras that see, between them, all that one with a lens does, none of
    whose pixels is wider than one of its own; `finer` times narrower."""
    camera = _plain(camera)
    a, b, c, d = camera["orientation"]
    out = []
    for number, lens, where, at in _sides(_known_by(camera), finer):
        (w, i, j, k), _ = _SIDES[number]
        view = {
            "name": "%s side %d" % (camera["name"], number),
            **lens,
            "position": camera["position"],
            # One rotation after the other, as `frames.Transform` has them.
            "orientation": [
                a * w - b * i - c * j - d * k,
                a * i + b * w + c * k - d * j,
                a * j - b * k + c * w + d * i,
                a * k + b * j - c * i + d * w,
            ],
            **{name: camera[name] for name in ("near", "far") if name in camera},
        }
        out.append(Face(view, where, at))
    return out


@functools.lru_cache(4)
def _sides(known_by, finer):
    """What `faces` has of a lens wherever it is: the side of the cube, the lens of the
    pinhole that sees it, and a `Face`'s two."""
    numpy = _numpy()
    seen = _all_rays(known_by)
    there = numpy.isfinite(seen[..., 2])
    if not there.any():
        raise ValueError("nothing is seen through that lens")
    with numpy.errstate(invalid="ignore", divide="ignore"):
        ahead = seen[..., 2] * _FLAT >= numpy.abs(seen[..., :2]).max(axis=-1)
    if (ahead | ~there).all():
        side = numpy.where(there, 0, -1)
    else:
        x, y, z = numpy.moveaxis(numpy.where(there[..., None], seen, 0.0), -1, 0)
        side = numpy.argmax(numpy.stack([z, x, -x, y, -y, -z]), axis=0)
        side[~there] = -1
    out = []
    for number, (_, rotation) in enumerate(_SIDES):
        mine = side == number
        if not mine.any():
            continue
        plane = numpy.where(mine[..., None], seen, numpy.nan) @ numpy.array(rotation, float)
        plane = plane[..., :2] / plane[..., 2:]
        steps = [numpy.linalg.norm(numpy.diff(plane, axis=axis), axis=-1) for axis in (0, 1)]
        steps = numpy.concatenate([step[numpy.isfinite(step)] for step in steps])
        # Nearly the narrowest: a lens at the end of what it does may squeeze a few to nothing.
        step = numpy.percentile(steps, 2) if len(steps) else 1.0 / known_by[2]
        plane = plane[mine]
        low, high = plane.min(axis=0), plane.max(axis=0)
        focal = float(min(finer / step, (_LARGEST - 8) / max(*(high - low), 1e-9)))
        # With a pixel or two to spare all round, to mix with.
        first = numpy.floor(low * focal) - 2
        width, height = (numpy.ceil(high * focal) + 2 - first + 1).astype(int).tolist()
        cx, cy = (-first).tolist()
        lens = {"width": width, "height": height, "fx": focal, "fy": focal, "cx": cx, "cy": cy}
        out.append((number, lens, numpy.nonzero(mine), plane * focal - first))
    return out
