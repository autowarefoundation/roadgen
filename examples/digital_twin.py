"""A made-up street brought to a "real" one it has never seen, start to end.

    pip install roadgen numpy bpy pillow
    python examples/digital_twin.py out/

There is no log to download, so the place is made up too: a map nobody but `observe` looks
at, whose scan, painted lines and photograph are all the rest is told. What it does:

     1 draws a road and land, roughly;              8 swaps one model for a better one;
     2 puts them in Blender;                        9 checks nothing else was touched;
     3 places models from outside;                 10 changes the sky;
     4 joins them to the ground;                   11 checks no road was made again;
     5 renders;                                    12 writes Lanelet2, OpenDRIVE and CARLA;
     6 fits the road to the scan;                  13 checks they are of one place;
     7 brings what changed, and only that,         14 `benchmark_scene.py`, beside this
       into Blender;                                  file, times it at a larger scale.

Every step is the public API; an agent's own script is this with a log in place of
`observe` and as many rounds as it takes. Fails if any check does.
"""

import argparse
import json
import math
import os

import numpy

import roadgen
from roadgen import blender, evaluate, fitting
from roadgen.environment import Environment
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.project import Project
from roadgen.scene import SceneManager

LANE = "lane/main/0"


def lanes():
    return [
        roadgen.Lane(3.5, "forward", left_marking="broken"),
        roadgen.Lane(2.0, "forward", type_="sidewalk"),
        roadgen.Lane(3.5, "backward"),
        roadgen.Lane(2.0, "backward", type_="sidewalk"),
    ]


def street(root):
    """Two streets a block apart, flat and straight: what a coarse map might say."""
    m = roadgen.Map(name="street", origin=(35.6, 139.7, 10.0), projection="mgrs")
    m.asset_root = root
    main = m.add_road(start=(0, 0, 5), end=(160, 0, 5), lanes=lanes(), name="main")
    m.add_road(start=(0, 220, 5), end=(160, 220, 5), lanes=lanes(), name="next")
    line = m.add_stop_line(main.lane(0))
    light = m.add_traffic_light(main.lane(0))
    m.add_traffic_light_rule([light], [main.lane(0)], line)
    m.add_traffic_sign(main.lane(0), "stop")
    m.generate_land(relief=0.0)
    m.fix_ground()  # so that an edit moves no land it is not at
    return m


def observe(root, camera):
    """The real place: its road dips and leans, and widens to let a bus stop. Returns what
    a survey car would bring home, and the truth to be judged by."""
    m = street(root)
    m.update_road(
        "road/main",
        elevation=[(0, 5), (50, 5.7), (110, 4.6), (160, 5)],
        superelevation=[(0, 0), (80, 0.03), (160, 0)],
    )
    m.update_lane(LANE, width=[(0, 3.5), (60, 3.5), (80, 5.0), (110, 5.0), (130, 3.5), (160, 3.5)])
    surface = evaluate.Surface(m.meshes(classes=("road", "gutter")))
    rng = numpy.random.default_rng(7)
    points = numpy.column_stack(
        [rng.uniform(0, 160, 60000), rng.uniform(-6, 4, 60000), numpy.full(60000, 5.0)]
    )
    points[:, 2] = surface.measure(points)["height"]
    points = points[numpy.isfinite(points[:, 2])]
    points += rng.normal(0, 0.01, points.shape)
    lines = {}
    for side, line in zip(("left", "right"), m.lane_boundaries(LANE)):
        lines[side] = [tuple(p + n for p, n in zip(at, rng.normal(0, 0.02, 3))) for at in line]
    picture = [evaluate.project_line(camera, m.lane_boundaries(LANE)[1])]
    return {"points": points, "lines": lines, "picture": picture[0]}


def sign(brief, color):
    """The stop sign as somebody modelled it, to the size the map says it is."""
    model = Model("stop")
    steel = model.material("Steel", "#9a9ea1", roughness=0.4)
    face = model.material("Face", color)
    top, radius = brief["high"][2], 0.38
    model.cylinder((0, 0, 0), 0.04, top, steel)
    corners = [math.pi / 8 + k * math.pi / 4 for k in range(8)]
    octagon = [(radius * math.cos(a), top - radius + radius * math.sin(a)) for a in corners]
    model.prism(octagon, 0.03, face, base=(0.05, 0, 0), axis="x")
    return model


def shop():
    model = Model("shop")
    wall = model.material("Wall", "#c8b090")
    glass = model.material("Glass", "#30404a", roughness=0.1)
    model.box((-5, -4, 0), (5, 4, 4), wall)
    model.box((-4, -4.05, 0.6), (4, -4, 3), glass)
    return model


def fingerprint(scene):
    """What is in Blender, object by object: where it is and every number of its mesh."""
    out = {}
    for name in scene.state.objects:
        whole = scene.object(name)
        out[name] = []
        for thing in [whole, *whole.children_recursive]:
            out[name] += [thing.name, tuple(tuple(row) for row in thing.matrix_world)]
            if thing.data is not None:
                points = numpy.empty(len(thing.data.vertices) * 3, "f4")
                thing.data.vertices.foreach_get("co", points)
                out[name] += [thing.data.name, points.tobytes()]
    return out


def changed(before, after):
    return {name for name in {*before, *after} if before.get(name) != after.get(name)}


def check(what, true):
    print(("ok    " if true else "WRONG ") + what)
    if not true:
        raise SystemExit("the demonstration failed: %s" % what)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out")
    out = os.path.abspath(parser.parse_args().out)
    root = os.path.join(out, "place")
    os.makedirs(root, exist_ok=True)

    front = Camera(
        "front", 640, 400, 420, pose=Transform.looking_at((40, -1.7, 7.2), (90, -3, 5.0))
    )
    bev = blender.bev_camera("bev", (80, 0, 5), (160, 60), 0.25)
    seen = observe(root, front)

    # 1, 3 and 4: the road and the land, and what was modelled to stand on them.
    m = street(root)
    stop = "object/trafficsign/main_0/end/stop"
    attach(m, "stop", sign(m.brief(stop), "#b01c24"), elements=[stop])
    attach(
        m,
        "shop",
        shop(),
        position=(60, 16, 5.4),
        semantic_class="building",
        attachment=roadgen.Attachment("foundation"),
    )
    # 2: into Blender.
    project = Project(root, SceneManager(m, tile_size=40.0), [front, bev])
    scene = blender.import_map(project.manager, clear=True)
    contact = m.contacts()["asset/shop"]
    check("the shop stands over the ground, on a foundation", contact["joined"])
    # 5: the first picture.
    scene.render(os.path.join(root, "renders", "first"), [front, bev], passes=("rgb", "semantic"))
    first = {
        "cloud": evaluate.cloud(m, seen["points"], farthest=2.0),
        "boundaries": evaluate.boundaries(m, {LANE: seen["lines"]}),
        "markings": evaluate.markings(m, front, {LANE: {"right": seen["picture"]}}),
    }

    # 6: the road, by what was measured. Twice: a height is read beside the line it is of.
    before = fingerprint(scene)
    for _ in range(2):
        heights, banks = fitting.road_heights(m, "road/main", seen["points"])
        heights[0], heights[-1] = (heights[0][0], 5.0), (heights[-1][0], 5.0)
        m.update_road("road/main", elevation=heights, superelevation=banks)
        width = fitting.lane_width(m, LANE, seen["lines"]["left"], seen["lines"]["right"])
        m.update_lane(LANE, width=width)
    # The sign stands at that road's edge, so it is stood there again.
    attach(m, "stop", sign(m.brief(stop), "#b01c24"), elements=[stop])
    # 7: and what that changed, into Blender.
    patch = scene.update()
    after = fingerprint(scene)
    print("      the road's patch:", patch)
    check(
        "only what is in the patch is different in Blender",
        changed(before, after) <= set(patch.ids()),
    )
    check("the next street was not touched", not any("next" in name for name in patch.ids()))
    fitted = {
        "cloud": evaluate.cloud(m, seen["points"], farthest=2.0),
        "boundaries": evaluate.boundaries(m, {LANE: seen["lines"]}),
        "markings": evaluate.markings(m, front, {LANE: {"right": seen["picture"]}}),
    }
    for name, unit in (("cloud", "m"), ("boundaries", "m"), ("markings", "px")):
        print(
            "      %s: %.3f %s before, %.3f after"
            % (
                name,
                first[name]["rmse"],
                unit,
                fitted[name]["rmse"],
            )
        )
    check("the road is within 5 cm of the scan", fitted["cloud"]["rmse"] < 0.05)

    # 8 and 9: one model for another.
    before = fingerprint(scene)
    attach(m, "stop", sign(m.brief(stop), "#c8102e"), elements=[stop])
    patch = scene.update()
    print("      the swap:", patch)
    check("a swapped model is one operation", patch.counts() == {"REPLACE_ASSET": 1})
    check("nothing else was touched", changed(before, fingerprint(scene)) <= {"asset/stop"})

    # 10 and 11: another sky.
    before, made = fingerprint(scene), m.surface_revision
    patch = scene.set_environment(Environment.preset("sunset"))
    check("a sky is one operation", patch.counts() == {"UPDATE_ENVIRONMENT": 1})
    check("no mesh was made again", m.surface_revision == made)
    check("no object was touched", not changed(before, fingerprint(scene)))
    scene.render(os.path.join(root, "renders", "fitted"), [front, bev], passes=blender.PASSES)

    # 12 and 13: the maps, from the same roads.
    project.export(carla=True, pointcloud=True)
    done = project.evaluate(first=first, fitted=fitted)
    for problem in done["hd_map"]["problems"]:
        print("      ", problem)
    check("Lanelet2, OpenDRIVE and the scene are of one place", done["hd_map"]["ok"])

    # And all of it as a folder that it can be made from again.
    entry = project.save(scripts=[__file__], note="fitted to the scan")
    scene.save(project.path("scene.blend"))
    again = Project.open(root).manager.update().after
    check("the folder makes the same scene", again == entry["revision"] == scene.revision)
    print("in", root)
    print(json.dumps(entry))


if __name__ == "__main__":
    main()
