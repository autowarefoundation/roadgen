"""How long a scene takes to make, and how long an edit of it takes, by how large it is.

    python examples/benchmark_scene.py --blocks 2 4 --assets 200 1000 --out benchmark.json

A square town of `blocks` by `blocks` crossroads 250 m apart, with a light, a stop line and
a sign at every approach, land, and `assets` models of five kinds joined to the ground. Each
line is one edit, brought into Blender: `map` is the edit itself; `look` is what it takes
to make again what depends on it and find what is different; `blender` is the changing of
that in Blender; and the last is how many times longer it would be to build the scene
anew. The file `--out` names has more of each: how long every stage of the generation took,
how many blocks of the land and how many meshes were made again and how many there are,
and how many bytes of mesh went to Blender.

Times are of the machine it is run on, which is written with them.
"""

import argparse
import json
import math
import os
import platform
import resource
import tempfile
import time

import roadgen
from roadgen import blender
from roadgen.environment import Environment
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model
from roadgen.renders import RenderCache
from roadgen.scene import SceneManager

BLOCK = 250.0
KINDS = 5


def lanes():
    return [
        roadgen.Lane(3.5, "forward", left_marking="broken"),
        roadgen.Lane(2.0, "forward", type_="sidewalk"),
        roadgen.Lane(3.5, "backward"),
        roadgen.Lane(2.0, "backward", type_="sidewalk"),
    ]


def model(kind, height=6.0):
    out = Model("kind%d" % kind)
    wall = out.material("Wall", (0.3 + 0.1 * kind, 0.5, 0.4))
    out.box((-4, -3, 0), (4, 3, height), wall)
    for row in range(kind + 2):
        out.box((-3, -3.05, 1 + row * 0.7), (3, -3, 1.4 + row * 0.7), wall)
    return out


def town(blocks, assets, root):
    m = roadgen.Map(name="town")
    m.asset_root = root
    crossings = {
        (i, j): m.add_junction("x%d_%d" % (i, j)) for i in range(blocks) for j in range(blocks)
    }
    height = lambda x, y: 5 + 2 * math.sin(x / 300) + 2 * math.cos(y / 400)  # noqa: E731
    roads = {}
    for i in range(blocks + 1):
        for j in range(blocks):
            for name, flip in (("e", False), ("n", True)):
                ends = [((i - 1) * BLOCK + 20, j * BLOCK), (i * BLOCK - 20, j * BLOCK)]
                if flip:
                    ends = [(y, x) for x, y in ends]
                ends = [(x, y, height(x, y)) for x, y in ends]
                key = "%s%d_%d" % (name, i, j)
                roads[key] = m.add_road(start=ends[0], end=ends[1], lanes=lanes(), name=key)
    for (i, j), crossing in crossings.items():
        west, east = roads["e%d_%d" % (i, j)], roads["e%d_%d" % (i + 1, j)]
        south, north = roads["n%d_%d" % (j, i)], roads["n%d_%d" % (j + 1, i)]
        for a in (west, south):
            for b in (east, north):
                m.connect(a, b, crossing)
        for road in (west, south):
            line = m.add_stop_line(road.lane(0))
            light = m.add_traffic_light(road.lane(0))
            m.add_traffic_light_rule([light], [road.lane(0)], line)
            m.add_traffic_sign(road.lane(0), "stop", setback=0.5)
    m.generate_land(relief=0.0)
    m.fix_ground()
    for kind in range(KINDS):
        model(kind).save(os.path.join(root, "kind%d.glb" % kind))
    side = math.ceil(math.sqrt(assets))
    span = blocks * BLOCK / side
    for n in range(assets):
        x, y = ((n % side) + 0.5) * span - 60, ((n // side) + 0.5) * span - 60
        # Off the streets, wherever they are.
        x, y = (v + (30 if abs((v + BLOCK / 2) % BLOCK - BLOCK / 2) < 20 else 0) for v in (x, y))
        m.add_asset(
            "a%d" % n,
            "kind%d.glb" % (n % KINDS),
            position=(x, y, height(x, y)),
            heading=n % 4 * math.pi / 2,
            semantic_class="building",
            attachment=roadgen.Attachment("foundation") if n % 4 == 0 else None,
        )
    return m


class Unseen:
    """In place of Blender's scene: it is looked at and nobody draws it."""

    def __init__(self, road_map, tile_size):
        self.manager = SceneManager(road_map, tile_size=tile_size)
        self.manager.update()

    @property
    def state(self):
        return self.manager.state

    def apply(self, patch):
        return patch

    def close(self):
        pass


def measure(blocks, assets, tile, render, drawn):
    """`drawn` is what draws the scene of a map in tiles of a size."""
    out = {"blocks": blocks, "assets": assets, "tile_size": tile}
    root = tempfile.mkdtemp(prefix="roadgen-benchmark-")
    clock = time.perf_counter
    start = clock()
    m = town(blocks, assets, root)
    m.validate()
    out["map_s"] = clock() - start
    start = clock()
    meshes = m.meshes(tile_size=tile)
    out["first_meshes_s"] = clock() - start
    out["meshes"] = len(meshes)
    out["triangles"] = sum(mesh.triangle_count for mesh in meshes)
    out["first_stages_ms"] = stages(m)
    out["road_km"] = (
        sum(m.reference_line(r)[-1][0] for r in m.road_ids() if not r.startswith("road/x")) / 1000
    )
    start = clock()
    scene = drawn(m, tile_size=tile)
    out["first_scene_s"] = clock() - start
    out["objects"] = len(scene.state.objects)
    whole = out["first_meshes_s"] + out["first_scene_s"]
    out["edits"] = {}

    def edit(name, change):
        made = m.surface_revision
        start = clock()
        change()
        changed = clock()
        seen = scene.manager.update()
        looked = clock()
        patch = scene.apply(seen)
        done = clock()
        held = out["edits"][name] = {
            "map_ms": 1e3 * (changed - start),
            "look_ms": 1e3 * (looked - changed),
            "blender_ms": 1e3 * (done - looked),
            "whole": whole / (done - start),
            "surface_built": m.surface_revision != made,
            "operations": patch.counts(),
            "mesh_bytes": sent(patch),
        }
        if held["surface_built"]:
            held["stages_ms"] = stages(m)
            held["made"] = m.timings()["kept"]

    middle = "a%d" % (assets // 2 + 1 - (assets // 2 + 1) % 4 + 1)
    at = m.asset("asset/" + middle)["position"]
    road = "e%d_%d" % (blocks // 2, blocks // 2)
    line = m.reference_line("road/" + road)
    length, low, high = line[-1][0], line[0][1][2], line[-1][1][2]
    edit("nothing", lambda: None)
    edit("one asset moved", lambda: m.update_asset(middle, position=(at[0] + 1, at[1], at[2])))
    model(1, 9.0).save(os.path.join(root, "other.glb"))
    edit("one asset swapped", lambda: m.update_asset(middle, file="other.glb"))
    edit("the sky", lambda: setattr(scene.manager, "environment", Environment.preset("sunset")))
    edit("one look", lambda: scene.manager.set_look("asset/" + middle, color=(1, 0, 0)))
    edit(
        "one lane wider",
        lambda: m.update_lane(
            "lane/%s/0" % road, width=[(0, 3.5), (length / 2, 4.5), (length, 3.5)]
        ),
    )
    edit(
        "one road higher",
        lambda: m.update_road(
            "road/" + road,
            elevation=[(0, low), (length / 2, (low + high) / 2 + 0.5), (length, high)],
        ),
    )
    before = m.snapshot()
    edit(
        "another road", lambda: m.add_road(lanes(), start=(40, 60, 6), end=(90, 95, 6), name="new")
    )
    edit("back again", lambda: m.restore(before))
    edit("a hill", lambda: m.add_hill([(100, 125, 0), (150, 125, 0)], 60.0, 4.0))
    out["peak_memory_mb"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    if render:
        camera = Camera("c", 640, 400, 420, pose=Transform.looking_at((40, -2, 9), (120, 0, 6)))
        for name, passes in (("rgb", ("rgb",)), ("masks", ("depth", "semantic", "instance"))):
            start = clock()
            scene.render(os.path.join(root, "out"), [camera], passes=passes)
            out["render_%s_s" % name] = clock() - start
        # A camera at every crossroads, each looking down another street, and one asset
        # moved: what of it is not made again.
        eyes = []
        for number in range(blocks * blocks):
            x, y = (BLOCK * at for at in divmod(number, blocks))
            along, up = ((40, 0), (0, 40), (-40, 0), (0, -40))[number % 4]
            pose = Transform.looking_at((x, y, 11), (x + along, y + up, 9))
            eyes.append(Camera("c%d" % number, 320, 200, 210, pose=pose))
        scene.set_environment(Environment.preset("clear"))
        scene.cache = RenderCache(os.path.join(root, "renders"))
        scene.render(os.path.join(root, "out"), eyes)
        m.update_asset(middle, position=(at[0], at[1] + 0.5, at[2]))
        scene.update()
        out["again"] = {}
        for mode in ("fast", "conservative", "full", "full"):
            scene.cache.hits = scene.cache.misses = 0
            start = clock()
            scene.render(os.path.join(root, "out"), eyes, mode=mode)
            seconds, name = clock() - start, mode if mode not in out["again"] else "the same"
            share = scene.cache.hits / (scene.cache.hits + scene.cache.misses)
            out["again"][name] = {"seconds": seconds, "hit_rate": share}
    scene.close()
    return out


def stages(m):
    return {name: 1e3 * seconds for name, seconds in m.timings()["seconds"].items()}


def sent(patch):
    """The bytes of the meshes that a patch has Blender read, each once."""
    meshes = {}
    for held in patch.operations:
        entry = patch.state.objects.get(held["id"])
        if held["op"] in ("CREATE_OBJECT", "UPDATE_MESH") and entry and entry["mesh"]:
            meshes[entry["mesh"]] = held["id"]
    arrays = (patch.state.arrays(name) for name in meshes.values())
    return sum(array.nbytes for held in arrays for array in held.values())


def machine():
    name = platform.processor()
    try:
        with open("/proc/cpuinfo", encoding="utf-8") as file:
            name = next(line.split(":")[1].strip() for line in file if "model name" in line)
    except (OSError, StopIteration):
        pass
    try:
        from bpy import app

        version = app.version_string
    except ImportError:
        version = None
    return {
        "cpu": name,
        "cores": os.cpu_count(),
        "gpu": None,  # rendered with the processor
        "python": platform.python_version(),
        "blender": version,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--blocks", type=int, nargs="+", default=[2, 4])
    parser.add_argument("--assets", type=int, nargs="+", default=[200])
    parser.add_argument("--tile", type=float, default=100.0)
    parser.add_argument("--render", action="store_true")
    where = parser.add_mutually_exclusive_group()
    where.add_argument("--worker", action="store_true", help="Blender in a process of its own")
    where.add_argument("--no-blender", action="store_true", help="the map's side alone")
    parser.add_argument("--out")
    args = parser.parse_args()
    drawn = lambda *of, **settings: blender.import_map(*of, clear=True, **settings)  # noqa: E731
    if args.worker or args.no_blender:
        drawn = blender.Worker if args.worker else Unseen
    runs = []
    for blocks in args.blocks:
        for assets in args.assets:
            run = measure(blocks, assets, args.tile, args.render and not args.no_blender, drawn)
            runs.append(run)
            print(
                "%.1f km of road, %d objects (%d assets), %d triangles: meshes %.2f s, scene %.2f s"
                % (
                    run["road_km"],
                    run["objects"],
                    assets,
                    run["triangles"],
                    run["first_meshes_s"],
                    run["first_scene_s"],
                )
            )
            for name, held in run["edits"].items():
                print(
                    "  %-18s map %6.1f ms, look %6.1f ms, blender %6.1f ms, %5.0fx  %5d kB  %s"
                    % (
                        name,
                        held["map_ms"],
                        held["look_ms"],
                        held["blender_ms"],
                        held["whole"],
                        held["mesh_bytes"] // 1000,
                        held["operations"],
                    )
                )
    if args.out:
        with open(args.out, "w", encoding="utf-8") as file:
            json.dump({"machine": machine(), "runs": runs}, file, indent=1)
            file.write("\n")


if __name__ == "__main__":
    main()
