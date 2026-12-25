"""Brings a map to what a drive saw of the place, and says by how much it did.

    python examples/from_log.py out/ [--blender]

The drive is made up here, from a street that the map does not know: poses of the vehicle,
LiDAR in the sensor's own frame, the lane's edges and where a kiosk was. With a log of your
own, `drive` is what is yours to write; what comes after it only knows `Observations`.

Then the loop: a checkpoint, an edit by what was seen, only the part that changed drawn
again, an evaluation, and either a commit or the checkpoint again. In the end the HD maps,
the CARLA package and Autoware's point cloud. With `--blender` there is a camera in the log
too, whose photographs are renders of that street, and the pictures count as well.

Needs numpy; `--blender` needs `bpy` and Pillow.
"""

import argparse
import math
import os

import numpy

import roadgen
from roadgen import evaluate, fitting
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.observations import Observations
from roadgen.project import Project
from roadgen.scene import SceneManager

LANE = "lane/main/0"
KIOSK = "asset/kiosk"
LIDAR = Transform((0.0, 0.0, 2.0))
#: The camera on the vehicle: it looks ahead and down a little.
FRONT = Transform.looking_at((1.0, 0.0, 1.6), (11.0, 0.0, 0.6))
HEIGHT = [(0, 0.0), (40, 0.4), (80, 0.6), (120, 0.0)]


def street(folder, width=3.5, height=None, kiosk=(60.0, -7.0)):
    m = roadgen.Map(name="street")
    m.asset_root = folder
    lanes = [roadgen.Lane(width, "forward"), roadgen.Lane(3.5, "backward")]
    m.add_road(start=(0, 0, 0), end=(120, 0, 0), lanes=lanes, name="main")
    if height is not None:
        m.update_road("road/main", elevation=height)
    box = Model("kiosk")
    box.box((-1, -1, 0), (1, 1, 2.5), box.material("Paint", "#a03020"))
    attach(m, KIOSK, box, position=(*kiosk, 0.0), attachment=roadgen.Attachment("snap_to_surface"))
    return m


def drive(place, road_map, session=None):
    """What a vehicle that drove down `place` would have in its log, given to `road_map`'s
    `Observations` in the frames that a log has it in."""
    seen, random = Observations(road_map), numpy.random.default_rng(0)
    surface = evaluate.Surface(place.meshes(assets=True))
    for k in range(12):
        time, x = 100.0 + k, 5.0 + 10.0 * k
        z = surface.measure([(x, -1.8, 0.0)])["height"][0]
        ego = Transform((x, -1.8, z))
        seen.pose(time, ego, source="localisation", origin="estimated")
        # What is around it, as the LiDAR has it: from where the LiDAR is.
        around = surface.samples(0.25, [x - 8, -8, z - 3], [x + 8, 6, z + 4])
        local = (around - (ego * LIDAR).position) + random.normal(0.0, 0.01, around.shape)
        seen.cloud(local, frame="vehicle", time=time, mount=LIDAR, source="top lidar")
    for side, edge in zip(("left", "right"), place.lane_boundaries(LANE)):
        seen.boundary(edge, LANE, side, source="lane detector", origin="estimated", confidence=0.8)
    [kiosk] = [held for held in place.asset_states() if held["id"] == KIOSK]
    seen.object(kiosk["position"], element=KIOSK, source="object detector", origin="estimated")
    if session is not None:
        camera = Camera("front", 160, 96, 110)
        poses = [(held.time, seen.ego(held.time)) for held in seen.of("pose")[2:8:2]]
        session.set_cameras(camera.along(poses, mount=FRONT))
        taken = session.render("photographs/", passes=("rgb",), samples=16)
        for held in taken["renders"]:
            file = os.path.join(taken["directory"], held["files"]["rgb"])
            seen.image(held["camera"], file, source="front camera")
    return seen


def by_what_was_seen(project, seen):
    """One edit of everything that was seen to be otherwise."""
    m = project.map
    points = numpy.concatenate([held.values["points"] for held in seen.of("cloud")])
    height, _ = fitting.road_heights(m, "road/main", points, spacing=20.0)
    left, right = (held.values["points"] for held in seen.of("boundary"))
    width = fitting.lane_width(m, LANE, left, right, spacing=40.0)
    [kiosk] = seen.of("object")
    with project.transaction():
        m.update_road("road/main", elevation=height)
        m.update_lane(LANE, width=width)
        m.update_asset(KIOSK, position=tuple(kiosk.values["position"]))


def too_far(project, seen):
    """And one that is no good, to be taken back."""
    with project.transaction():
        project.map.update_asset(KIOSK, position=(64.0, -7.0, 0.6))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out")
    parser.add_argument("--blender", action="store_true", help="photographs and renders too")
    options = parser.parse_args()
    root = os.path.abspath(options.out)
    os.makedirs(root, exist_ok=True)
    os.chdir(root)

    place = street(os.path.join(root, "place"), 3.8, HEIGHT, (61.5, -7.5))
    camera = None
    if options.blender:
        from roadgen import blender

        camera = blender.Worker(SceneManager(place))
    road_map = street(os.path.join(root, "twin"))
    project = Project(os.path.join(root, "twin"), SceneManager(road_map, tile_size=40.0))
    seen = drive(place, project.map, camera)
    seen.save(project.path("observations"))
    session = None
    if camera is not None:
        camera.close()
        for held in seen.of("image"):
            project.set_camera(Camera.from_dict(held.values["camera"]))
        session = project.open_blender_session()

    def look():
        renders = None if session is None else session.render(passes=("rgb", "element"), samples=16)
        return project.evaluate(observations=seen, renders=renders)

    first = look()
    print("as drawn, what is worst:")
    for held in first.worst(by=("element", "asset"), count=1):
        print("  %-20s %8.3f %-6s %s" % (held["metric"], held["value"], held["unit"], held["of"]))
    project.commit("as drawn")
    kept = []
    for edit in (by_what_was_seen, too_far):
        baseline = project.checkpoint()
        edit(project, seen)
        patch = project.update()
        if session is not None:
            session.apply(patch)
        found = look()
        kept.append(found.is_improved())
        print("%s: %s" % (edit.__name__, "kept" if kept[-1] else "taken back"))
        for metric, held in found.compare(found.baseline).items():
            if held["verdict"] != "same":
                print("  %-20s %8.3f -> %8.3f  %s" % (metric, *held.values()))
        if kept[-1]:
            project.commit(edit.__name__)
        else:
            project.restore(baseline)
            if session is not None:
                session.apply(project.update())
    if session is not None:
        session.close()
    assert kept == [True, False]
    [kiosk] = [held for held in project.map.asset_states() if held["id"] == KIOSK]
    assert math.dist(kiosk["position"][:2], (61.5, -7.5)) < 0.01
    project.export(carla=True, pointcloud=True)
    print("in", project.directory)


if __name__ == "__main__":
    main()
