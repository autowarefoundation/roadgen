"""Mends a map by the rosbags of a vehicle, and keeps only what another drive bears out.

    python examples/rosbag_loop.py out/                              # with bags it makes up
    python examples/rosbag_loop.py out/ --map project/ BAG BAG ...   # with your own

A bag is a rosbag2, `.mcap` or `.db3`, with

    /localization/kinematic_state   nav_msgs/Odometry of `base_link`, in Autoware's map frame
    /tf_static                      where each camera is on the vehicle
    <camera>/camera_info            sensor_msgs/CameraInfo of each camera
    --lights TOPIC                  boxes round traffic lights in the pictures
    --stop-lines, --crosswalks      geometry_msgs/PolygonStamped of what is on the road

The first three any Autoware vehicle records. The others are a detector's. For the lights it
has to be one that looks at the whole picture, as Autoware's does with
`high_accuracy_detection_type:=whole_image_detection`: what it says before the lights of the
map are picked from it, `DetectedObjectsWithFeature`. Otherwise Autoware looks where its map
has lights, and finds none that the map has not. `vision_msgs/Detection2DArray` will do too.
Nothing of Autoware's is known here that says where stop lines and crossings are. A polygon in
a camera's frame is in pixels, `x` and `y`, and one in any other is in metres. All have the
time and the frame of the picture in their header.

The last bag is held out: the map is mended by the others, one kind of thing after another,
and what does not bring it nearer to what the last one saw is taken back. The bags are to be
of one place, and of more than one drive. A `.db3` of ROS 2 Humble or before does not say what
its messages are made of: for those that are not ROS's own give `--messages`, a folder with
`tier4_perception_msgs/msg/*.msg` and what they need.

Needs numpy and `rosbags`, which needs no ROS. No bag of a real vehicle has been tried.
"""

import argparse
import itertools
import math
import pathlib

import numpy
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

import roadgen
from roadgen.evaluate import Surface
from roadgen.frames import Camera, Transform
from roadgen.mending import improve
from roadgen.observations import Observations
from roadgen.project import Project
from roadgen.scene import SceneManager
from roadgen.sighting import lights, on_the_road

POSES = "/localization/kinematic_state"
LIGHTS, STOP_LINES, CROSSWALKS = "/detector/lights", "/detector/stop_lines", "/detector/crosswalks"
#: Lens of ROS's name: RoadGen's, whose numbers are in the same order.
LENSES = {"plumb_bob": "brown_conrady", "rational_polynomial": "brown_conrady"}
LENSES.update(equidistant="fisheye", fisheye="fisheye")


# Reading


def transform(place, turn):
    return Transform((place.x, place.y, place.z), (turn.w, turn.x, turn.y, turn.z))


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def mounts(links, base="base_link"):
    """Where each frame is on the vehicle, by what each one is fixed to."""
    out = {base: Transform()}
    while True:
        more = {
            child: out[parent] * pose
            for child, (parent, pose) in links.items()
            if parent in out and child not in out
        }
        if not more:
            return out
        out.update(more)


def camera_of(info):
    model, held = "pinhole", list(map(float, info.d))
    if any(held):
        model = LENSES.get(info.distortion_model)
        if model is None:
            raise ValueError("%s has a lens %r" % (info.header.frame_id, info.distortion_model))
    k = info.k
    return Camera(
        info.header.frame_id, info.width, info.height, k[0], k[4], k[2], k[5],
        model=model, distortion=held[:8] if any(held) else (),
    )  # fmt: skip


def boxes_of(message):
    """`(left, top, right, bottom)` in pixels whose middles are whole, and how sure."""
    for held in getattr(message, "detections", ()):
        middle = getattr(held.bbox.center, "position", held.bbox.center)
        across, down = (held.bbox.size_x - 1.0) / 2.0, (held.bbox.size_y - 1.0) / 2.0
        sure = max((getattr(it, "hypothesis", it).score for it in held.results), default=1.0)
        yield (middle.x - across, middle.y - down, middle.x + across, middle.y + down), sure
    for held in getattr(message, "feature_objects", ()):
        roi = held.feature.roi
        if roi.width and roi.height:
            left, top = roi.x_offset, roi.y_offset
            box = left, top, left + roi.width - 1.0, top + roi.height - 1.0
            yield box, held.object.existence_probability


def messages_in(folder):
    """ROS's own messages, and those of a folder of `<package>/msg/<name>.msg`."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    for path in sorted(folder.glob("**/msg/*.msg")) if folder else ():
        name = "%s/msg/%s" % (path.parts[-3], path.stem)
        if name not in store.types:
            store.register(get_types_from_msg(path.read_text(encoding="utf-8"), name))
    return store


def read(bag, road_map, surface, topics, store=None, least=0.3):
    """What is in one bag, as `Observations` of the map."""
    seen, links, cameras, found = Observations(road_map), {}, {}, []
    boxes, polygons = [], []
    wanted = {POSES, "/tf_static", *topics.values()}
    with AnyReader([pathlib.Path(bag)], default_typestore=store or messages_in(None)) as log:
        its = [
            it for it in log.connections
            if it.topic in wanted or it.topic.endswith("/camera_info")
        ]  # fmt: skip
        missing = {POSES, "/tf_static"} - {it.topic for it in its}
        if missing:
            raise ValueError("%s has no %s" % (bag, " and no ".join(sorted(missing))))
        for its_topic, _, data in log.messages(connections=its):
            topic = its_topic.topic
            if topic.endswith("/camera_info") and topic in cameras:
                continue  # The same each time.
            message = log.deserialize(data, its_topic.msgtype)
            if topic == POSES:
                pose = message.pose.pose
                seen.pose(
                    seconds(message.header), transform(pose.position, pose.orientation),
                    frame="autoware", source="localisation", origin="estimated",
                )  # fmt: skip
            elif topic == "/tf_static":
                for held in message.transforms:
                    pose = transform(held.transform.translation, held.transform.rotation)
                    links[held.child_frame_id] = held.header.frame_id, pose
            elif topic.endswith("/camera_info"):
                cameras[topic] = camera_of(message)
            elif topic == topics["light"]:
                boxes.append((seconds(message.header), message.header.frame_id, message))
            else:
                polygons.append((topic, seconds(message.header), message))
    on_vehicle = mounts(links)
    by_frame = {camera.name: camera for camera in cameras.values()}

    def ego(time):
        """Where the vehicle was then, or None if nobody knows."""
        try:
            return seen.ego(time)
        except ValueError:
            return None

    def at(time, frame):
        pose = ego(time)
        if pose is not None:
            return by_frame[frame].along([(time, pose)], mount=on_vehicle[frame])[0]

    for time, frame, message in boxes:
        camera = at(time, frame)
        if camera is not None:
            found += [(camera, box, sure) for box, sure in boxes_of(message) if sure >= least]
    for light in lights(found):
        for index in light["boxes"]:
            camera, _, sure = found[index]
            seen.light(
                light["position"], size=light["size"], time=camera.time, confidence=float(sure),
                source="boxes", origin="estimated",
            )  # fmt: skip
    painted, on_road = [], []
    for topic, time, message in polygons:
        points = numpy.array([(it.x, it.y, it.z) for it in message.polygon.points], dtype=float)
        frame = message.header.frame_id
        told = {"time": time, "source": topic, "origin": "estimated"}
        if frame in by_frame:
            camera = at(time, frame)
            if camera is not None:
                on_road.append((camera, points[:, :2]))
                painted.append((topic, None, told))
        elif ego(time) is not None:
            painted.append(
                (topic, points, {**told, "frame": "vehicle", "mount": on_vehicle[frame]})
            )
    placed = iter(on_the_road(surface, on_road))
    for topic, points, told in painted:
        points = next(placed) if points is None else points
        if points is not None:
            give = seen.stop_line if topic == topics["stop_line"] else seen.crosswalk
            give(points, **told)
    return seen


def together(all_, road_map):
    """The observations of several bags as those of one."""
    out = Observations(road_map)
    for seen in all_:
        for held in seen:
            told = held.told()
            for name in ("id", "kind", "frame"):
                del told[name]
            out._add(held.kind, held.values, held.frame, **told)
    return out


# The bags that are made up

VISION = {
    "vision_msgs/msg/Point2D": "float64 x\nfloat64 y\n",
    "vision_msgs/msg/Pose2D": "vision_msgs/Point2D position\nfloat64 theta\n",
    "vision_msgs/msg/BoundingBox2D": "vision_msgs/Pose2D center\nfloat64 size_x\nfloat64 size_y\n",
    "vision_msgs/msg/ObjectHypothesis": "string class_id\nfloat64 score\n",
    "vision_msgs/msg/ObjectHypothesisWithPose": "vision_msgs/ObjectHypothesis hypothesis\n"
    "geometry_msgs/PoseWithCovariance pose\n",
    "vision_msgs/msg/Detection2D": "std_msgs/Header header\n"
    "vision_msgs/ObjectHypothesisWithPose[] results\nvision_msgs/BoundingBox2D bbox\nstring id\n",
    "vision_msgs/msg/Detection2DArray": "std_msgs/Header header\n"
    "vision_msgs/Detection2D[] detections\n",
}
#: The camera on the vehicle, and a frame between, as a sensor kit has one.
KIT = Transform((0.9, 0.0, 1.6))
FRONT = Transform.looking_at((0.1, 0.0, 0.2), (10.1, 0.0, 0.5))


def town(furnished):
    """A crossroads, with lights, stop lines and crossings or with next to none."""
    m = roadgen.Map(name="town", origin=(35.6, 139.7, 0.0))
    arms = []
    for name, x, y in (("north", 0, 1), ("east", 1, 0), ("south", 0, -1), ("west", -1, 0)):
        lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
        start, end = ((x * far, y * far, 0.0) for far in (90.0, 14.0))
        arms.append(m.add_road(start=start, end=end, lanes=lanes, name=name))
    junction = m.add_junction("x")
    for a, b in itertools.combinations(arms, 2):
        m.connect(a, b, junction=junction, ends=("end", "end"))
    west, south = arms[3].lane(0), arms[2].lane(0)
    if furnished:
        for arm in arms:
            m.add_stop_line(arm.lane(0), setback=5.0)
        for number, x in enumerate((-15.5, 15.5)):
            edges = ([(x + a, y, 0.0) for y in (4.0, -4.0)] for a in (-1.5, 1.5))
            m.add_crosswalk_seen(str(number), *edges)
        m.add_traffic_light_seen("west", (17.0, -3.4, 5.0), (17.0, -4.6, 5.0), 0.4, [west])
        m.add_traffic_light_seen("south", (4.6, 17.0, 5.0), (5.8, 17.0, 5.0), 0.4, [south])
    else:
        # What the map does have is not where it is.
        m.add_stop_line(west, setback=1.0)
        m.add_traffic_light_seen("west", (18.5, -1.4, 5.3), (18.5, -2.6, 5.3), 0.4, [west])
    return m


def drives():
    """From the west on to the east, and from the south on to the north: where `base_link`
    is each tenth of a second."""
    along = numpy.arange(-80.0, 80.0, 0.8)
    yield [Transform((x, -1.75, 0.0)) for x in along]
    yield [Transform.from_rpy((1.75, y, 0.0), yaw=math.pi / 2.0) for y in along]


def make(path, place, drives, seed):
    """A bag of a vehicle that drove through a place, with a detector that errs."""
    from rosbags.rosbag2 import Writer

    random, store = numpy.random.default_rng(seed), get_typestore(Stores.ROS2_HUMBLE)
    for name, text in VISION.items():
        store.register(get_types_from_msg(text, name))
    types, front = store.types, Camera("front_optical", 1920, 1280, 1400.0)

    def new(name, **values):
        return types[name](**values)

    def header(time, frame):
        whole = int(time)
        stamp = new(
            "builtin_interfaces/msg/Time", sec=whole, nanosec=int(round((time - whole) * 1e9))
        )
        return new("std_msgs/msg/Header", stamp=stamp, frame_id=frame)

    def turn(of):
        w, x, y, z = map(float, of.orientation)
        return new("geometry_msgs/msg/Quaternion", x=x, y=y, z=z, w=w)

    def xyz(name, place):
        x, y, z = map(float, place)
        return new("geometry_msgs/msg/" + name, x=x, y=y, z=z)

    def pose(of):
        held = new(
            "geometry_msgs/msg/Pose", position=xyz("Point", of.position), orientation=turn(of)
        )
        return new("geometry_msgs/msg/PoseWithCovariance", pose=held, covariance=numpy.zeros(36))

    def box(left, top, right, bottom, score):
        middle = new("vision_msgs/msg/Point2D", x=(left + right) / 2, y=(top + bottom) / 2)
        bounds = new(
            "vision_msgs/msg/BoundingBox2D", size_x=right - left + 1.0, size_y=bottom - top + 1.0,
            center=new("vision_msgs/msg/Pose2D", position=middle, theta=0.0),
        )  # fmt: skip
        said = new("vision_msgs/msg/ObjectHypothesis", class_id="traffic_light", score=score)
        said = new(
            "vision_msgs/msg/ObjectHypothesisWithPose", hypothesis=said, pose=pose(Transform())
        )
        return new(
            "vision_msgs/msg/Detection2D",
            header=header(0.0, ""),
            results=[said],
            bbox=bounds,
            id="",
        )

    things = {"traffic_light": [], "stop_line": [], "crosswalk": []}
    for held in place.objects():
        things[held["kind"]].append((numpy.concatenate(held["lines"]), held.get("height")))
    with Writer(path, version=9) as bag:
        links = {}

        def write(topic, time, message, kind):
            if topic not in links:
                links[topic] = bag.add_connection(topic, kind, typestore=store)
            data = store.serialize_cdr(message, kind)
            bag.write(links[topic], int(time * 1e9), data)

        time = 1.7e9 + 1000.0 * seed
        fixed = [("base_link", "kit", KIT), ("kit", front.name, FRONT)]
        fixed = [
            new(
                "geometry_msgs/msg/TransformStamped", header=header(time, parent),
                child_frame_id=child,
                transform=new(
                    "geometry_msgs/msg/Transform", translation=xyz("Vector3", of.position),
                    rotation=turn(of),
                ),
            )
            for parent, child, of in fixed
        ]  # fmt: skip
        kind = "tf2_msgs/msg/TFMessage"
        write("/tf_static", time, new(kind, transforms=fixed), kind)
        kind = "sensor_msgs/msg/CameraInfo"
        roi = dict(x_offset=0, y_offset=0, height=0, width=0, do_rectify=False)
        k = numpy.array([front.fx, 0, front.cx, 0, front.fy, front.cy, 0, 0, 1.0])
        info = new(
            kind, header=header(time, front.name), height=front.height, width=front.width,
            distortion_model="plumb_bob", d=numpy.zeros(5), k=k, r=numpy.eye(3).ravel(),
            p=numpy.zeros(12), binning_x=0, binning_y=0,
            roi=new("sensor_msgs/msg/RegionOfInterest", **roi),
        )  # fmt: skip
        write("/sensing/camera/front/camera_info", time, info, kind)
        for drive in drives:
            time += 100.0
            # How far off the localisation is all the way.
            off = numpy.append(random.normal(0.0, 0.1, 2), 0.0)
            for ego in drive:
                time += 0.1
                said = ego * Transform.from_rpy((0.0, 0.0, 0.0), yaw=random.normal(0.0, 0.001))
                said = Transform(tuple(ego.position + off), said.orientation)
                [there] = place.to_autoware([said.position])
                kind = "nav_msgs/msg/Odometry"
                still = new(
                    "geometry_msgs/msg/Twist", linear=xyz("Vector3", (8, 0, 0)),
                    angular=xyz("Vector3", (0, 0, 0)),
                )  # fmt: skip
                still = new(
                    "geometry_msgs/msg/TwistWithCovariance", twist=still, covariance=numpy.zeros(36)
                )
                message = new(
                    kind, header=header(time, "map"), child_frame_id="base_link", twist=still,
                    pose=pose(Transform(there, said.orientation)),
                )  # fmt: skip
                write(POSES, time, message, kind)
                [camera] = front.along([(time, ego)], mount=KIT * FRONT)

                def shown(points):
                    """Where they are in the picture, if all of them are."""
                    out = [camera.project(tuple(point)) for point in points]  # noqa: B023
                    if any(
                        at is None or not (0 < at[0] < front.width and 0 < at[1] < front.height)
                        for at in out
                    ):
                        return None
                    return numpy.array(out)

                found = []
                for line, high in things["traffic_light"]:
                    a, b = line[0], line[-1]
                    looks = numpy.array([b[1] - a[1], a[0] - b[0]])
                    before = numpy.subtract(camera.pose.position, a)[:2]
                    far = numpy.linalg.norm(before)
                    if far > 70.0 or looks @ before < 0.6 * numpy.linalg.norm(looks) * far:
                        continue
                    at = shown([a, b, a + [0, 0, high], b + [0, 0, high]])
                    if at is not None and random.random() < 0.7:
                        low, top = at[:, :2].min(axis=0), at[:, :2].max(axis=0)
                        found.append(box(*low + random.normal(0, 1, 2),
                                         *top + random.normal(0, 1, 2), 0.9))  # fmt: skip
                if random.random() < 0.1:
                    u, v = random.uniform((100, 100), (1700, 600))
                    found.append(box(u, v, u + 40.0, v + 14.0, 0.5))
                kind = "vision_msgs/msg/Detection2DArray"
                message = new(kind, header=header(time, front.name), detections=found)
                write(LIGHTS, time, message, kind)
                kind = "geometry_msgs/msg/PolygonStamped"
                for topic, name in ((STOP_LINES, "stop_line"), (CROSSWALKS, "crosswalk")):
                    for line, _ in things[name]:
                        if math.dist(line[0], ego.position) > 60.0:
                            continue
                        at = shown(line)
                        if at is None or at[:, 2].max() > 25.0 or random.random() < 0.3:
                            continue
                        at[:, :2] += random.normal(0.0, 2.0, (len(at), 2))
                        points = [
                            new("geometry_msgs/msg/Point32", x=float(u), y=float(v), z=0.0)
                            for u, v, _ in at
                        ]
                        polygon = new("geometry_msgs/msg/Polygon", points=points)
                        message = new(kind, header=header(time, front.name), polygon=polygon)
                        write(topic, time, message, kind)


# All of it


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out", type=pathlib.Path)
    parser.add_argument("bags", nargs="*", type=pathlib.Path)
    parser.add_argument("--map", type=pathlib.Path, help="a `Project`, which is changed")
    parser.add_argument("--lights", default=LIGHTS)
    parser.add_argument("--stop-lines", default=STOP_LINES)
    parser.add_argument("--crosswalks", default=CROSSWALKS)
    parser.add_argument("--messages", type=pathlib.Path, help="a folder of `.msg` files")
    options = parser.parse_args()
    if bool(options.bags) != bool(options.map) or len(options.bags) == 1:
        parser.error("give --map and two bags or more, or neither")
    options.out.mkdir(parents=True, exist_ok=True)
    place = None
    if options.map:
        project = Project.open(options.map)
    else:
        place = town(True)
        options.bags = [options.out / ("bag_%d" % number) for number in range(3)]
        for number, bag in enumerate(options.bags):
            make(bag, place, drives(), number)
        folder = options.out / "project"
        folder.mkdir()
        road_map = town(False)
        road_map.asset_root = str(folder)
        project = Project(str(folder), SceneManager(road_map, tile_size=50.0))
        project.commit("as it was")
    topics = {
        "light": options.lights, "stop_line": options.stop_lines, "crosswalk": options.crosswalks,
    }  # fmt: skip
    surface = Surface(project.map.meshes(classes=("road",)))
    store = messages_in(options.messages)
    logs = [read(bag, project.map, surface, topics, store) for bag in options.bags]
    for bag, seen in zip(options.bags, logs):
        counts = ", ".join("%d %s" % (len(seen.of(kind)), kind) for kind in ("pose", *topics))
        print("%s: %s" % (bag.name, counts))
    for step in improve(project, together(logs[:-1], project.map), logs[-1]):
        print(
            "%-14s %s   %s m -> %s m" % (
                step["kind"], "kept" if step["kept"] else "taken back: " + step["why"],
                *("?" if it is None else "%.2f" % it for it in (step["before"], step["after"])),
            )
        )  # fmt: skip
        for held in step["changes"]:
            where = "(%.1f, %.1f, %.1f)" % held["position"]
            print(
                "  %-7s %-34s %s %s" % (held["action"], held["element"], where, held["why"] or "")
            )
    if place is not None:
        check(place, project.map)
    project.export()
    print("in", project.directory)


def check(place, road_map):
    """That everything is where it is in the town that the bags are of."""
    middle = lambda held: numpy.concatenate(held["lines"]).mean(axis=0)  # noqa: E731
    for kind in ("traffic_light", "stop_line", "crosswalk"):
        there, here = (
            [middle(held) for held in m.objects() if held["kind"] == kind]
            for m in (place, road_map)
        )
        far = [min((math.dist(a, b) for b in here), default=math.inf) for a in there]
        print("%-14s %d of %d are there, at most %.2f m off" % (
            kind, sum(off < 0.6 for off in far), len(there), max(far)
        ))  # fmt: skip


if __name__ == "__main__":
    main()
