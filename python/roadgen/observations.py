"""What was seen of a place, whatever saw it, to build and to judge a map by.

    seen = Observations(road_map)
    for time, pose in poses:                                # base_link, in Autoware's frame
        seen.pose(time, pose, frame="autoware", source="ndt")
    seen.cloud(points, frame="vehicle", time=t, mount=lidar, source="top lidar")
    seen.boundary(line, lane="lane/main/0", side="left", confidence=0.8, origin="estimated")
    seen.sign((41.2, -5.1, 2.4), code="274-50", source="sign detector", origin="estimated")
    seen.image(camera, "0001.png", labels="0001_seg.png", classes={"road": 1})
    seen.save("observations/")

    evaluation = project.evaluate(observations=seen, renders=session.render())

RoadGen reads no log format and detects nothing: a script of yours decodes the log and runs
whatever finds things in it, and gives the results here. Each is told

- `source`, who says so, in any words;
- `origin`: `measured` by a sensor, `estimated` from what was, or `generated` by a model that
  made it up. What is generated is kept and is not held against a map unless that is asked;
- `time`, in the log's own seconds, and `confidence`, from 0 to 1;
- `element`, the ID of what of the map it is of, if that is known.

`frame` is what the numbers given are in, and what is kept is always in the map's own, in
metres, with the frame it came in noted:

    map        the map's own
    autoware   the Lanelet2 file's `local_x`, `local_y`, `ele`
    wgs84      latitude, longitude, altitude
    unreal     a CARLA world, metres, `y` to the right
    vehicle    `base_link` at `time`, by the poses given before; `mount` is the sensor on it
    Transform  any other, by what takes it to the map's

Needs numpy.
"""

import json
import math
import os
from bisect import bisect_left

from .evaluate import _numpy, _points
from .frames import Camera, Transform, from_unreal

__all__ = ["KINDS", "ORIGINS", "Observation", "Observations"]

ORIGINS = ("measured", "estimated", "generated")
KINDS = (
    "pose cloud elevation boundary marking stop_line crosswalk sign light object image reading"
).split()
_FRAMES = ("map", "autoware", "wgs84", "unreal", "vehicle")
_FILE = "observations.json"


class Observation:
    """One thing that was seen. `values` is what it is, by name: numbers, words, files, and
    numpy arrays, in the map's frame; the rest is what is known of it."""

    __slots__ = "id kind element source origin time confidence frame values".split()

    def __init__(self, id, kind, values, element, source, origin, time, confidence, frame):
        if origin not in ORIGINS:
            raise ValueError("an origin is %s, not %r" % (", ".join(ORIGINS), origin))
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("a confidence is from 0 to 1, not %r" % confidence)
        self.id, self.kind, self.values, self.element = id, kind, values, element
        self.source, self.origin = None if source is None else str(source), origin
        self.time = None if time is None else float(time)
        self.confidence, self.frame = float(confidence), frame

    def told(self):
        """All that is known of it but what it is."""
        return {name: getattr(self, name) for name in self.__slots__ if name != "values"}

    def __repr__(self):
        return "Observation(%s, %s by %s)" % (self.id, self.origin, self.source)


class Observations:
    """All that was seen of a place, in the frame of its map. `road_map` is only asked where
    its frame is, and is needed for the frames `autoware` and `wgs84`. Between two poses
    more than `gap` seconds apart it is not known where the vehicle was."""

    def __init__(self, road_map=None, gap=1.0):
        self.map, self.gap = road_map, float(gap)
        self._held, self._made = {}, 0
        self._path, self._times = None, None

    def __len__(self):
        return len(self._held)

    def __iter__(self):
        return iter(self._held.values())

    def __getitem__(self, id):
        return self._held[id]

    def remove(self, id):
        if self._held.pop(id).kind == "pose":
            self._path = None

    def of(self, *kinds, origins=ORIGINS, confidence=0.0):
        """Those of some kinds and origins that are at least that sure."""
        return [
            held
            for held in self
            if held.kind in kinds and held.origin in origins and held.confidence >= confidence
        ]

    # Giving them. `about` is `source`, `origin`, `time`, `confidence` and `element`; and
    # `where` is `frame` and `mount`.

    def pose(self, time, pose, frame="map", **about):
        """Where the vehicle's `base_link` was: a `Transform`. In `wgs84` its orientation is
        by the map's axes all the same."""
        if frame == "vehicle":
            raise ValueError("where the vehicle is cannot be told from the vehicle")
        pose = self._pose(pose, frame, None, None)
        values = {"position": list(pose.position), "orientation": list(pose.orientation)}
        self._path = None
        return self._add("pose", values, frame, time=time, **about)

    def cloud(self, points, normals=None, **where):
        """Points of a scan, rows of x, y, z; with the surface's `normals` if they are known."""
        move, frame, about = self._mover(where)
        points = _points(points)
        values = {"points": move(points)}
        if normals is not None and frame == "wgs84":
            raise ValueError("a direction is not so many degrees of latitude: give no normals")
        if normals is not None:
            normals = _points(normals)
            if len(normals) != len(points):
                raise ValueError("there are %d normals of %d points" % (len(normals), len(points)))
            values["normals"] = move(points + normals) - values["points"]
        return self._add("cloud", values, frame, **about)

    def elevation(self, points, **where):
        """Points that are known to be on the ground, such as a survey's."""
        return self._line("elevation", points, where, {}, least=1)

    def boundary(self, points, lane=None, side=None, **where):
        """A line along a lane's edge: its `left` or `right`, as one drives. With no lane, it
        is of whichever's is nearest."""
        if side not in (None, "left", "right"):
            raise ValueError("a lane has a left and a right side, not %r" % side)
        if lane is not None:
            if side is None:
                raise ValueError("say which side of %s it is" % lane)
            where["element"] = lane
        return self._line("boundary", points, where, {"side": side})

    def stop_line(self, points, **where):
        return self._line("stop_line", points, where, {})

    def crosswalk(self, points, **where):
        """The outline of a crosswalk, or whatever points of it there are."""
        return self._line("crosswalk", points, where, {})

    def sign(self, position, code=None, **where):
        """The middle of a traffic sign, and what it says in the map's own `code`s."""
        return self._thing("sign", position, where, {"code": code})

    def light(self, position, size=None, **where):
        """The middle of a traffic light's housing; as a `Transform`, whose `x` is the way it
        looks, if that is known. `size` is how wide and how high the housing is."""
        size = None if size is None else [float(side) for side in size]
        return self._thing("light", position, where, {"size": size})

    def object(self, pose, label=None, size=None, **where):
        """Anything else that stands there: a `Transform`, or a position alone. `element`
        is the asset it is of, and then the position is that of the asset's own origin."""
        size = None if size is None else [float(side) for side in size]
        return self._thing("object", pose, where, {"label": label, "size": size})

    def image(
        self,
        camera,
        image=None,
        labels=None,
        classes=None,
        instances=None,
        names=None,
        depth=None,
        mask=None,
        **about,
    ):
        """A photograph and what is known of its pixels, as files or arrays of the camera's
        size. `camera` is the `Camera`, in the map, that took it, with its lens if they are
        not undistorted: it may be rendered through that, or as a pinhole of the same name.

        `labels` has a class at each pixel, and `classes` the number of each by RoadGen's
        names, those of `semantic_classes()`; a number that is not there is of no class of
        the map's, and not compared. `instances` has things' numbers, and `names` the ID
        of the element or the asset that each is. `depth` is metres along the camera's `z`,
        0 or nan where there is none. `mask` is true where the picture may be used."""
        camera = camera if isinstance(camera, Camera) else Camera.from_dict(camera)
        if labels is not None and not classes:
            raise ValueError("say which class each of the labels is: classes={'road': 1}")
        if instances is not None and not names:
            raise ValueError("say what each of the instances is: names={7: 'object/...'}")
        pictures = {
            "image": image, "labels": labels, "instances": instances, "depth": depth, "mask": mask,
        }  # fmt: skip
        values = {"camera": camera.to_dict()}
        if classes:
            values["classes"] = {str(name): int(number) for name, number in classes.items()}
        if names:
            values["names"] = {str(int(number)): str(name) for number, name in names.items()}
        for name, picture in pictures.items():
            if isinstance(picture, (str, os.PathLike)):
                values[name] = os.path.abspath(os.fspath(picture))
            elif picture is not None:
                values[name] = _numpy().asarray(picture)
        about.setdefault("time", camera.time)
        return self._add("image", values, "map", **about)

    def marking(self, camera, pixels, lane, side, **about):
        """A lane's edge as it is in a picture: `(u, v)` along it."""
        if side not in ("left", "right"):
            raise ValueError("a lane has a left and a right side, not %r" % side)
        camera = camera if isinstance(camera, Camera) else Camera.from_dict(camera)
        pixels = _numpy().asarray(pixels, dtype=float)
        if pixels.ndim != 2 or pixels.shape[1] != 2:
            raise ValueError("pixels are rows of u, v")
        values = {"camera": camera.to_dict(), "pixels": pixels, "side": side}
        about.setdefault("time", camera.time)
        return self._add("marking", values, "map", element=lane, **about)

    def reading(self, name, time, values, **about):
        """What an instrument said, such as an IMU or a GNSS receiver: kept with the rest,
        and used by nothing here."""
        return self._add("reading", {"name": str(name), "values": values}, None, time=time, **about)

    def _line(self, kind, points, where, values, least=2):
        move, frame, about = self._mover(where)
        points = _points(points)
        if len(points) < least:
            raise ValueError("a %s is %d points or more" % (kind.replace("_", " "), least))
        return self._add(kind, {"points": move(points), **values}, frame, **about)

    def _thing(self, kind, pose, where, values):
        frame, mount = where.pop("frame", "map"), where.pop("mount", None)
        turned = isinstance(pose, Transform)
        pose = pose if turned else Transform(pose)
        pose = self._pose(pose, frame, where.get("time"), mount)
        values["position"] = list(pose.position)
        if turned:
            values["orientation"] = list(pose.orientation)
        return self._add(kind, values, frame, **where)

    def _add(
        self,
        kind,
        values,
        frame,
        element=None,
        source=None,
        origin="measured",
        time=None,
        confidence=1.0,
    ):
        name = "%s/%d" % (kind, self._made)
        if isinstance(frame, Transform):
            frame = "given"
        held = Observation(name, kind, values, element, source, origin, time, confidence, frame)
        self._made += 1
        self._held[name] = held
        return held

    # Where things are

    def ego(self, time):
        """Where the vehicle was then, between the poses before and after."""
        if self._path is None:
            poses = {
                held.time: Transform(held.values["position"], held.values["orientation"])
                for held in sorted(self.of("pose"), key=lambda held: held.confidence)
            }
            self._path = [(time, poses[time]) for time in sorted(poses)]
            self._times = [time for time, _ in self._path]
        after = bisect_left(self._times, time)
        if after < len(self._path) and self._path[after][0] == time:
            return self._path[after][1]
        if after in (0, len(self._path)):
            raise ValueError("there is no pose of the vehicle at %s" % time)
        (first, a), (last, b) = self._path[after - 1], self._path[after]
        if last - first > self.gap:
            raise ValueError("there is no pose of the vehicle within %g s of %s" % (self.gap, time))
        return _between(a, b, (time - first) / (last - first))

    def _mover(self, where):
        """What takes points given in a frame to the map's, the frame, and what is left of
        `where`."""
        numpy = _numpy()
        frame, mount = where.pop("frame", "map"), where.pop("mount", None)
        _check_mount(mount, frame)
        if frame in ("autoware", "wgs84"):
            into = self._into(frame)
            move = lambda points: numpy.array(  # noqa: E731
                into([tuple(point) for point in points.tolist()]), dtype="<f8"
            ).reshape(-1, 3)
        elif frame == "unreal":
            move = lambda points: points * [1.0, -1.0, 1.0]  # noqa: E731
        else:
            matrix = numpy.array(self._rigid(frame, where.get("time"), mount).matrix())
            move = lambda points: points @ matrix[:3, :3].T + matrix[:3, 3]  # noqa: E731
        return move, frame, where

    def _rigid(self, frame, time, mount):
        if isinstance(frame, Transform):
            return frame
        if frame == "map":
            return Transform()
        if frame != "vehicle":
            raise ValueError("a frame is a Transform or %s, not %r" % (", ".join(_FRAMES), frame))
        if time is None:
            raise ValueError("what is in the vehicle's frame has a time")
        ego = self.ego(time)
        return ego if mount is None else ego * mount

    def _into(self, frame):
        if self.map is None:
            raise ValueError(
                "Observations(road_map) knows where %s is, and this has no map" % frame
            )
        return self.map.from_wgs84 if frame == "wgs84" else self.map.from_autoware

    def _pose(self, pose, frame, time, mount):
        _check_mount(mount, frame)
        if frame == "wgs84":
            [position] = self._into(frame)([pose.position])
            return Transform(position, pose.orientation)
        if frame == "autoware":
            # Its axes are turned from the map's by a little, which is not the same
            # everywhere, so where they go is looked for at the place itself.
            x, y, z = pose.position
            into = self._into(frame)([(x, y, z), (x + 1.0, y, z)])
            east = [b - a for a, b in zip(*into)]
            turn = Transform.from_rpy(into[0], yaw=math.atan2(east[1], east[0]))
            return turn * Transform((0.0, 0.0, 0.0), pose.orientation)
        if frame == "unreal":
            w, x, y, z = pose.orientation
            return Transform(from_unreal(pose.position), (w, -x, y, -z))
        return self._rigid(frame, time, mount) * pose

    # Kept

    def save(self, folder):
        """Writes them into a folder, `observations.json` and an array each in `arrays/`.
        Files of pictures stay where they are, and are named from the folder."""
        numpy, folder = _numpy(), os.path.abspath(os.fspath(folder))
        os.makedirs(os.path.join(folder, "arrays"), exist_ok=True)
        entries = []
        for held in self:
            values = {}
            for name, value in held.values.items():
                if isinstance(value, numpy.ndarray):
                    file = "arrays/%s_%s.npy" % (held.id.replace("/", "_"), name)
                    numpy.save(os.path.join(folder, file), value)
                    value = {"array": file}
                elif name in _PICTURES:
                    value = {"file": os.path.relpath(value, folder).replace(os.sep, "/")}
                values[name] = value
            entries.append({**held.told(), "values": values})
        document = {
            "format": "roadgen-observations",
            "version": 1,
            "frame": "map",
            "made": self._made,
            "observations": entries,
        }
        with open(os.path.join(folder, _FILE), "w", encoding="utf-8") as file:
            json.dump(document, file, indent=1, ensure_ascii=False)
            file.write("\n")
        return folder

    @classmethod
    def load(cls, folder, road_map=None, **settings):
        """What `save` wrote."""
        numpy, folder = _numpy(), os.path.abspath(os.fspath(folder))
        with open(os.path.join(folder, _FILE), encoding="utf-8") as file:
            document = json.load(file)
        if document.get("format") != "roadgen-observations" or document["version"] != 1:
            raise ValueError("%s has no observations this can read" % folder)
        out = cls(road_map, **settings)
        for entry in document["observations"]:
            values = entry["values"]
            for name, value in values.items():
                if isinstance(value, dict) and set(value) == {"array"}:
                    path = os.path.join(folder, value["array"])
                    values[name] = numpy.load(path, allow_pickle=False)
                elif name in _PICTURES:
                    values[name] = os.path.normpath(os.path.join(folder, value["file"]))
            out._held[entry["id"]] = Observation(**entry)
        out._made = document["made"]
        return out


_PICTURES = ("image", "labels", "instances", "depth", "mask")


def _check_mount(mount, frame):
    if mount is not None and not (isinstance(frame, str) and frame == "vehicle"):
        raise ValueError("a mount is where a sensor is on the vehicle: frame='vehicle'")


def _between(a, b, share):
    """A pose on the way from one to another."""
    dot = sum(p * q for p, q in zip(a.orientation, b.orientation))
    turned = [math.copysign(1.0, dot) * q for q in b.orientation]
    angle = math.acos(min(abs(dot), 1.0))
    if angle < 1e-6:
        parts = 1.0 - share, share
    else:
        parts = [math.sin(part * angle) / math.sin(angle) for part in (1.0 - share, share)]
    mix = lambda p, q, parts: [parts[0] * u + parts[1] * v for u, v in zip(p, q)]  # noqa: E731
    return Transform(
        mix(a.position, b.position, (1.0 - share, share)), mix(a.orientation, turned, parts)
    )
