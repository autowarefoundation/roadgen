"""How long a scene takes to make, and how long an edit of it takes, by how large it is.

    python examples/benchmark_scene.py --blocks 2 4 --assets 200 1000 --out benchmark.json

A square town of `blocks` by `blocks` crossroads 250 m apart, with a light, a stop line and
a sign at every approach, land, and `assets` models of five kinds joined to the ground. Each
line is one edit, brought into Blender: `map` is the edit itself; `look` is what it takes
to make again what depends on it and find what is different; `blender` is the changing of
that in Blender; and the last is how many times longer it would be to build the scene
anew. The file `--out` names has more of each, in `parts_ms`:

    map          the edit of the map
    difference   which elements are not as they were, asked of the map by itself
    generate     making again in Rust what depends on it, with every stage in `stages_ms`
    joins        what joins the models to the ground
    state        the scene's state from that
    patch        what is different between two states
    graph        what depends on what, asked for by itself
    tiles        which tiles the patch is in
    arrays       the new meshes as arrays in Python
    blender      the changing of that in Blender
    evaluated    Blender's working out where everything then is

and how many tiles, meshes and objects that was and how many there are. After the edits come
a hundred one after another, what a camera's moving loads and leaves out, and a checkpoint
kept and gone back to. `--against` compares with a file that `--out` wrote before.

Memory is the process's. That of a graphics card is not measured: nothing here uses one, and
`gpu_memory_mb` says `null`.

Times are of the machine it is run on, which is written with them: what does not depend on it
is how much was made again, and how that grows with the map.
"""

import argparse
import contextlib
import json
import math
import os
import platform
import resource
import tempfile
import time

import roadgen
from roadgen import blender
from roadgen.detail import Detail
from roadgen.environment import Environment
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model
from roadgen.renders import RenderCache
from roadgen.project import Project
from roadgen.scene import DependencyGraph, SceneManager, ScenePatch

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

    def update(self):
        return self.manager.update()

    def close(self):
        pass


@contextlib.contextmanager
def timed(**functions):
    """How many milliseconds are spent in some functions meanwhile: each a class and the
    name of one of its own, by what it is to be called."""
    spent = {}

    def within(called, function):
        def run(*of, **settings):
            start = time.perf_counter()
            try:
                return function(*of, **settings)
            finally:
                spent[called] = spent.get(called, 0.0) + 1e3 * (time.perf_counter() - start)

        return run

    kept = {}
    for called, (cls, name) in functions.items():
        kept[called] = cls, name, cls.__dict__[name]
        made = within(called, getattr(cls, name))
        setattr(cls, name, staticmethod(made) if cls is ScenePatch else made)
    try:
        yield spent
    finally:
        for cls, name, was in kept.values():
            setattr(cls, name, was)


def there():
    """How many objects and meshes the Blender that is here has."""
    try:
        import bpy
    except ImportError:
        return {}
    return {"objects": len(bpy.data.objects), "meshes": len(bpy.data.meshes)}


def evaluated(drawn_here):
    """How long Blender takes to work out where everything is, if it is here."""
    if not drawn_here:
        return None
    import bpy

    start = time.perf_counter()
    bpy.context.view_layer.update()
    return 1e3 * (time.perf_counter() - start)


def memory():
    """The megabytes this process has now, or `None` where nobody says."""
    try:
        with open("/proc/self/statm", encoding="ascii") as file:
            return int(file.read().split()[1]) * resource.getpagesize() / 2**20
    except OSError:
        return None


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
    here = isinstance(scene, blender.Scene)
    out["in_blender"] = there() if here else None
    # The first time, everything is new to Blender.
    evaluated(here)
    whole = out["first_meshes_s"] + out["first_scene_s"]
    out["edits"], built = {}, {m.surface_revision}

    def edit(name, change):
        made, digests, before = m.surface_revision, m.element_digests(), scene.state
        start = clock()
        change()
        changed = clock()
        with timed(joins=(SceneManager, "_assets"), patch=(ScenePatch, "between")) as spent:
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
        # The land is one of the places.
        whole_stages = ("roads", "places", "validation", "surfaces", "scene")
        generate = 0.0
        if held["surface_built"]:
            held["stages_ms"] = stages(m)
            held["made"] = m.timings()["kept"]
            if m.surface_revision not in built:
                generate = sum(held["stages_ms"].get(name, 0.0) for name in whole_stages)
                built.add(m.surface_revision)
        parts = held["parts_ms"] = {"map": held["map_ms"], "generate": generate, **spent}
        parts["state"] = held["look_ms"] - generate - sum(spent.values())
        parts["blender"], parts["evaluated"] = held["blender_ms"], evaluated(here)

        def alone(name, function):
            start = clock()
            got = function()
            parts[name] = 1e3 * (clock() - start)
            return got

        after = alone("difference", m.element_digests)
        held["elements"] = sum(after.get(k) != digests.get(k) for k in after.keys() | digests)
        alone("graph", lambda: DependencyGraph(scene.state))
        tiles = alone("tiles", lambda: dirty(patch, before))
        alone("arrays", lambda: sent(patch))
        held["tiles"], held["objects"] = len(tiles), len({one["id"] for one in patch.operations})
        held["meshes"] = patch.counts().get("CREATE_OBJECT", 0) + patch.counts().get(
            "UPDATE_MESH", 0
        )
        return held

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
    joined = "a%d" % (assets // 2 - assets // 2 % 4)
    stands = m.asset("asset/" + joined)["position"]
    edit("one joint", lambda: m.update_asset(joined, position=(*stands[:2], stands[2] + 0.4)))
    many(m, scene, middle, road, out)
    seen(scene, edit)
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
        out["cache_mb"] = folder_mb(scene.cache.folder)
    # A project takes the models in, which are then other files: after all that is drawn.
    kept(m, root, tile, out)
    scene.close()
    return out


def dirty(patch, before):
    """The tiles that anything a patch changes is or was in."""
    out = set()
    for held in patch.operations:
        for state in (before, patch.state):
            entry = state.objects.get(held["id"])
            if entry is not None and entry["tile"] is not None:
                out.add(tuple(entry["tile"]))
    return out


def many(m, scene, asset, road, out, times=100):
    """Edits one after another, every tenth of a road: whether they come to take longer, and
    whether anything is left of them."""
    held, before = {"moved": [], "raised": []}, memory()
    x, y, z = m.asset("asset/" + asset)["position"]
    line = m.reference_line("road/" + road)
    length, low, high = line[-1][0], line[0][1][2], line[-1][1][2]
    objects = len(scene.state.objects)
    for n in range(times):
        start = time.perf_counter()
        if n % 10 == 9:
            middle = (low + high) / 2 + 0.05 * (n // 10)
            m.update_road(
                "road/" + road, elevation=[(0, low), (length / 2, middle), (length, high)]
            )
        else:
            m.update_asset(asset, position=(x + 0.1 * (n % 7), y, z))
        scene.update()
        spent = held["raised" if n % 10 == 9 else "moved"]
        spent.append(1e3 * (time.perf_counter() - start))
    out["many"] = {
        name: {"first_ms": sorted(times[:5])[2], "last_ms": sorted(times[-5:])[2]}
        for name, times in held.items()
    }
    out["many"]["memory_mb"] = [before, memory()]
    out["many"]["objects"] = [objects, len(scene.state.objects)]
    if isinstance(scene, blender.Scene):
        out["many"]["in_blender"] = there()


def seen(scene, edit):
    """What one camera sees within 200 m, what it does from the next street, and all."""
    manager, whole = scene.manager, scene.manager.detail

    def look(x, y):
        pose = Transform.looking_at((x, y, 9), (x + 40, y, 7))
        camera = Camera("near", 640, 400, 420, pose=pose)
        manager.detail = Detail(cameras=[camera], reach=200.0, level="original")

    edit("tiles left out", lambda: look(0.0, 0.0))
    edit("a camera moved", lambda: look(BLOCK / 2, 0.0))
    edit("tiles all there", lambda: setattr(manager, "detail", whole))


def kept(m, root, tile, out):
    """A checkpoint of the map as a project, a road moved, and back again."""
    clock, folder = time.perf_counter, os.path.join(root, "project")
    project = Project(folder, SceneManager(m, tile_size=tile))
    project.save()
    held = out["checkpoint"] = {}
    for name in ("first_ms", "next_ms"):
        start = clock()
        made = project.checkpoint()
        held[name] = 1e3 * (clock() - start)
        project.map.update_asset("a1", heading=0.3)
    start = clock()
    project.restore(made)
    held["restore_ms"] = 1e3 * (clock() - start)
    start = clock()
    project.manager.update()
    held["then_update_ms"] = 1e3 * (clock() - start)
    held["mb"] = folder_mb(os.path.join(folder, "checkpoints"))


def folder_mb(folder):
    sizes = (
        os.path.getsize(os.path.join(at, n)) for at, _, names in os.walk(folder) for n in names
    )
    return sum(sizes) / 2**20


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
        # Everything is rendered with the processor, so there is no memory of a graphics card
        # to be told: `peak_memory_mb` is the process's own.
        "gpu": None,
        "gpu_memory_mb": None,
        "python": platform.python_version(),
        "blender": version,
    }


def against(path, runs):
    """Says of each edit that an earlier run had too how it was then and is now."""
    with open(path, encoding="utf-8") as file:
        before = {(run["blocks"], run["assets"]): run for run in json.load(file)["runs"]}
    for run in runs:
        was = before.get((run["blocks"], run["assets"]))
        for name, held in run["edits"].items() if was else ():
            old = was["edits"].get(name)
            if old is not None:
                times = [
                    sum(e[k] for k in ("map_ms", "look_ms", "blender_ms")) for e in (old, held)
                ]
                print(
                    "  %-18s %7.1f -> %7.1f ms, %5d -> %5d kB"
                    % (name, *times, old["mesh_bytes"] // 1000, held["mesh_bytes"] // 1000)
                )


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
    parser.add_argument("--against", help="a file of an earlier run, to compare with")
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
            for name, held in run["many"].items():
                if "first_ms" in held:
                    print(
                        "  %-18s %.1f ms at first, %.1f ms at last"
                        % (name + " many", *held.values())
                    )
            print(
                "  checkpoint %.0f ms, the next %.0f ms, back %.0f ms, %.1f MB"
                % tuple(run["checkpoint"][k] for k in ("first_ms", "next_ms", "restore_ms", "mb"))
            )
    if args.against:
        against(args.against, runs)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as file:
            json.dump({"machine": machine(), "runs": runs}, file, indent=1)
            file.write("\n")


if __name__ == "__main__":
    main()
