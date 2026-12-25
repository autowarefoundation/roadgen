"""The frames a digital twin is made of, each defined once, and the way between them.

All are metres and right-handed but Unreal's. Orientations are unit quaternions
`(w, x, y, z)`; angles are radians, anticlockwise seen from above.

=================  =========================================================
frame              axes, origin
=================  =========================================================
map                `x` east, `y` north, `z` up, about the map's origin. What
                   every RoadGen call takes and gives, Blender's world, the
                   OpenDRIVE file.
wgs84              latitude and longitude in degrees, and the map's own `z`:
                   `Map.to_wgs84`, `Map.from_wgs84`.
autoware           Autoware's `map`: the Lanelet2 nodes' `local_x`, `local_y`
                   and `ele`, and the point-cloud map. The map frame, or for an
                   `mgrs` map metres within the MGRS square: `Map.to_autoware`,
                   `Map.from_autoware`.
base_link          the vehicle: `x` forward, `y` left, `z` up, on the ground
                   under the middle of the rear axle.
camera             a camera as OpenCV and a ROS optical frame have it: `x`
                   right, `y` down, `z` forward, about its centre. A pixel's
                   centre is at whole numbers: the first is `(0, 0)`.
camera (Blender)   `x` right, `y` up, looking along `-z`.
asset              `z` up, `+x` the way it faces, its foot at the origin. A
                   glTF file's own axes are `y` up; its readers turn it.
unreal             CARLA's world: `x` east, `y` **south**, `z` up,
                   left-handed. Unreal counts centimetres, CARLA's API metres.
=================  =========================================================

A log's own `map` frame is often none of these — another origin, another square. Bring
it into RoadGen's once, on the way in, with `Transform` or `Map.from_autoware`, and
nothing after that needs to know.
"""

import math

__all__ = ["LENSES", "Camera", "Transform", "from_unreal", "to_unreal"]

#: The models a camera's lens may be of, and how many numbers each may have.
LENSES = {"pinhole": 0, "brown_conrady": 8, "fisheye": 4}


class Transform:
    """A rigid motion: `Transform(position, orientation)` takes a point of the child
    frame — the sensor, the vehicle — to the parent's. `a * b` does `b` first:

        camera_to_map = base_link_to_map * camera_to_base_link
    """

    __slots__ = ("position", "orientation")

    def __init__(self, position=(0.0, 0.0, 0.0), orientation=(1.0, 0.0, 0.0, 0.0)):
        self.position = tuple(float(value) for value in position)
        w, x, y, z = (float(value) for value in orientation)
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if not norm > 1e-12:
            raise ValueError("an orientation is a quaternion (w, x, y, z), not all zeros")
        self.orientation = (w / norm, x / norm, y / norm, z / norm)

    @classmethod
    def from_rpy(cls, position=(0.0, 0.0, 0.0), roll=0.0, pitch=0.0, yaw=0.0):
        """Roll about `x`, then pitch about `y`, then yaw about `z`, all fixed axes:
        what a URDF and ROS mean by `rpy`."""
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        return cls(
            position,
            (
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ),
        )

    @classmethod
    def from_matrix(cls, matrix):
        """From a 4x4 (or 3x4) matrix as rows, whose 3x3 part is a rotation."""
        m = [[float(value) for value in row] for row in matrix]
        trace = m[0][0] + m[1][1] + m[2][2]
        # The largest component first, so that nothing is divided by a small one.
        candidates = [trace, m[0][0], m[1][1], m[2][2]]
        best = candidates.index(max(candidates))
        if best == 0:
            s = 2.0 * math.sqrt(1.0 + trace)
            q = (s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
        else:
            i = best - 1
            j, k = (i + 1) % 3, (i + 2) % 3
            s = 2.0 * math.sqrt(1.0 + m[i][i] - m[j][j] - m[k][k])
            q = [(m[k][j] - m[j][k]) / s, 0.0, 0.0, 0.0]
            q[1 + i] = s / 4
            q[1 + j] = (m[j][i] + m[i][j]) / s
            q[1 + k] = (m[k][i] + m[i][k]) / s
        return cls((m[0][3], m[1][3], m[2][3]), q)

    @classmethod
    def looking_at(cls, eye, target, up=(0.0, 0.0, 1.0)):
        """The pose of a camera at `eye` with `target` in the middle of its picture."""
        forward = _unit([t - e for t, e in zip(target, eye)])
        side = _cross(forward, up)
        if math.sqrt(sum(value * value for value in side)) < 1e-9:
            # Straight down or up: north is the top of the picture.
            side = _cross(forward, (0.0, 1.0, 0.0))
        right = _unit(side)
        down = _cross(forward, right)
        columns = (right, down, forward)
        return cls.from_matrix(
            [[column[row] for column in columns] + [eye[row]] for row in range(3)]
        )

    def rotation(self):
        """The 3x3 rotation, as rows."""
        w, x, y, z = self.orientation
        return (
            (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
        )

    def matrix(self):
        """The 4x4 matrix, as rows."""
        rows = [(*row, at) for row, at in zip(self.rotation(), self.position)]
        return (*rows, (0.0, 0.0, 0.0, 1.0))

    def apply(self, point):
        return tuple(
            sum(a * b for a, b in zip(row, point)) + at
            for row, at in zip(self.rotation(), self.position)
        )

    def inverse(self):
        w, x, y, z = self.orientation
        back = Transform((0.0, 0.0, 0.0), (w, -x, -y, -z))
        return Transform([-value for value in back.apply(self.position)], back.orientation)

    def __mul__(self, other):
        a, b, c, d = self.orientation
        e, f, g, h = other.orientation
        return Transform(
            self.apply(other.position),
            (
                a * e - b * f - c * g - d * h,
                a * f + b * e + c * h - d * g,
                a * g - b * h + c * e + d * f,
                a * h + b * g - c * f + d * e,
            ),
        )

    @property
    def heading(self):
        """The direction the child's `x` points in, seen from above."""
        rotation = self.rotation()
        return math.atan2(rotation[1][0], rotation[0][0])

    def __eq__(self, other):
        return (
            isinstance(other, Transform)
            and self.position == other.position
            and self.orientation == other.orientation
        )

    def __repr__(self):
        return "Transform(position=%r, orientation=%r)" % (self.position, self.orientation)


class Camera:
    """A camera in the map: its size in pixels, its focal lengths and principal
    point in pixels, and `pose`, the `Transform` from its own frame to the map's. `time`
    is when that was where it was, in the log's own seconds, if it was from one.

    It is a pinhole, unless `model` says which lens it has and `distortion` the numbers of
    that: `roadgen.lens` has them, and makes a photograph what a pinhole would have taken.
    """

    __slots__ = (
        *("name", "width", "height", "fx", "fy", "cx", "cy", "pose", "near", "far", "time"),
        *("model", "distortion"),
    )

    def __init__(
        self,
        name,
        width,
        height,
        fx,
        fy=None,
        cx=None,
        cy=None,
        pose=None,
        near=0.05,
        far=5000.0,
        time=None,
        model="pinhole",
        distortion=(),
    ):
        self.name = str(name)
        self.width, self.height = int(width), int(height)
        self.fx = float(fx)
        self.fy = float(fx if fy is None else fy)
        # The middle of the picture, pixel centres being at whole numbers.
        self.cx = (self.width - 1) / 2.0 if cx is None else float(cx)
        self.cy = (self.height - 1) / 2.0 if cy is None else float(cy)
        self.pose = pose if pose is not None else Transform()
        self.near, self.far = float(near), float(far)
        self.time = None if time is None else float(time)
        if min(self.width, self.height) < 1 or not (self.fx > 0 and self.fy > 0):
            raise ValueError("a camera has pixels and a positive focal length")
        self.model, self.distortion = str(model), tuple(float(value) for value in distortion)
        if self.model not in LENSES:
            raise ValueError("no lens %r: %s" % (model, ", ".join(LENSES)))
        if len(self.distortion) > LENSES[self.model]:
            what = "a %s lens has no more than %d numbers"
            raise ValueError(what % (self.model, LENSES[self.model]))
        if not all(map(math.isfinite, self.distortion)):
            raise ValueError("a lens's numbers are finite")

    def along(self, poses, mount=None):
        """This camera at each of a log's `poses`, `(time, Transform)` pairs: the
        vehicle's `base_link` on the map, `mount` being the camera on the vehicle. One
        camera for each, called `<name>_0000` and so on, with its `time`."""
        mount = mount if mount is not None else self.pose
        out = []
        for number, (time, pose) in enumerate(poses):
            data = {**self.to_dict(), "name": "%s_%04d" % (self.name, number), "time": time}
            camera = Camera.from_dict(data)
            camera.pose = pose * mount
            out.append(camera)
        return out

    def project(self, point):
        """`(u, v, depth)` of a point of the map, or `None` for one behind the camera, or
        that its lens does not see. It may fall outside the picture."""
        x, y, z = self.pose.inverse().apply(point)
        if self.model != "pinhole":
            from . import lens

            u, v = lens.pixels(self, (x, y, z)).tolist()
            return None if math.isnan(u) else (u, v, z)
        if z <= 0.0:
            return None
        return (self.fx * x / z + self.cx, self.fy * y / z + self.cy, z)

    def ray(self, u, v):
        """The camera's centre and the unit direction, in the map, seen at a pixel."""
        if self.model != "pinhole":
            from . import lens

            direction = lens.rays(self, (u, v)).tolist()
            if math.isnan(direction[2]):
                raise ValueError("nothing is seen at (%g, %g) through that lens" % (u, v))
        else:
            direction = _unit([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        rotation = self.pose.rotation()
        return self.pose.position, tuple(
            sum(a * b for a, b in zip(row, direction)) for row in rotation
        )

    def to_dict(self):
        """What `roadgen.blender` and the JSON files take."""
        kept = [name for name in self.__slots__ if name not in ("pose", "model", "distortion")]
        out = {name: getattr(self, name) for name in kept}
        if self.model != "pinhole":
            out["model"], out["distortion"] = self.model, list(self.distortion)
        out["position"] = list(self.pose.position)
        out["orientation"] = list(self.pose.orientation)
        return out

    @classmethod
    def from_dict(cls, data):
        data = dict(data)
        pose = Transform(data.pop("position"), data.pop("orientation"))
        known = {name: data[name] for name in cls.__slots__ if name in data}
        return cls(pose=pose, **known)


def to_unreal(point, centimetres=False):
    """A point of the map in CARLA's world: the `y` axis turned over."""
    x, y, z = point
    scale = 100.0 if centimetres else 1.0
    return (x * scale, -y * scale, z * scale)


def from_unreal(point, centimetres=False):
    """A point of CARLA's world in the map."""
    x, y, z = point
    scale = 0.01 if centimetres else 1.0
    return (x * scale, -y * scale, z * scale)


def frame_of(overlay):
    """Which way an overlay's picture goes: its right, its up and out of it, on the map.
    Up is the `heading` for one that is laid down, and up for one that stands."""
    normal, turn = overlay.get("normal"), overlay["heading"]
    ahead = (math.cos(turn), math.sin(turn), 0.0)
    if normal is None:
        return (ahead[1], -ahead[0], 0.0), ahead, (0.0, 0.0, 1.0)
    normal = _unit(normal)
    up = ahead if abs(normal[2]) > math.sqrt(0.5) else (0.0, 0.0, 1.0)
    along = sum(a * b for a, b in zip(up, normal))
    up = _unit([a - along * b for a, b in zip(up, normal)])
    return _cross(up, normal), up, normal


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _unit(vector):
    length = math.sqrt(sum(value * value for value in vector))
    if length < 1e-12:
        raise ValueError("a direction has a length")
    return tuple(value / length for value in vector)
