"""The map's scene in Blender: kept there, changed only where the map did, and rendered.

Nothing here generates a road. `roadgen.scene` says what the scene is and what is
different in it; this has a Blender object for each of its objects and does to them what
a patch says, so that moving one sign moves one object and leaves ten thousand as they
were.

It is the only part of RoadGen that needs Blender, and only when it is used. In a Python
with the `bpy` package, or inside Blender, the scene stays open between one edit and the
next:

    scene = roadgen.blender.import_map(road_map, tile_size=100.0)
    scene.set_environment("overcast")
    scene.set_camera("front", intrinsics=K, extrinsics=camera_to_map, size=(1920, 1080))
    scene.render("renders/")
    road_map.update_asset("house", position=(12.0, 30.0, 0.0))
    scene.update()                     # one object moved
    scene.render("renders/")
    scene.save("scene.blend")

Without it, `render` starts a Blender in the background for a scene written to a folder,
and waits for it:

    roadgen.scene.SceneManager(road_map).update().state.write("scene/")
    roadgen.blender.render("scene/", cameras, "renders/")

This file is also the script that Blender is started with. It takes from RoadGen only the
Python files beside it, so the Blender that runs it needs nothing installed:

    blender -b -P roadgen/blender.py -- render scene/ cameras.json renders/

What is in the scene and was not put there from here is somebody's, and is left alone.
Blender's data is not to be touched from two threads, so everything here runs in the
main one. On a machine with no screen and no GPU, Cycles renders on the CPU, which is the
default.
"""

import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import zlib

try:
    from . import environment as _environment
    from . import frames as _frames
    from . import scene as _scene
except ImportError:
    # Started as a script, by a Blender that has no RoadGen: the files beside this one.
    import importlib.util

    def _beside(name):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".py")
        spec = importlib.util.spec_from_file_location("roadgen_" + name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    _environment, _frames, _scene = _beside("environment"), _beside("frames"), _beside("scene")

__all__ = [
    "BlenderError",
    "PASSES",
    "Scene",
    "bev_camera",
    "convert",
    "import_map",
    "load",
    "model_asset",
    "open_scene",
    "render",
    "run",
]

ROOT = "RoadGen"
STATE = "roadgen_scene.json"
PASSES = ("rgb", "depth", "normal", "semantic", "instance", "element")

_ELEMENT = "roadgen_element"

# The collection each class of thing is in.
_KINDS = {
    "road": "Roads",
    "road_marking": "Markings",
    "sidewalk": "Roads",
    "curb": "Roads",
    "gutter": "Roads",
    "terrain": "Terrain",
    "water": "Terrain",
    "building": "Buildings",
    "structure": "Structures",
}


class BlenderError(RuntimeError):
    """Blender could not be found, or did not do what it was started for."""


# ---------------------------------------------------------------------------
# From outside Blender


def _command(blender=None):
    """What starts a Blender with no window, up to this script's own arguments."""
    found = blender or os.environ.get("ROADGEN_BLENDER") or shutil.which("blender")
    if found:
        return [found, "-b", "--factory-startup", "--python-exit-code", "1", "-P", __file__, "--"]
    try:
        import importlib.util

        if importlib.util.find_spec("bpy") is not None:
            return [sys.executable, __file__]
    except (ImportError, ValueError):
        pass
    raise BlenderError(
        "no Blender: put `blender` on the PATH, name it in ROADGEN_BLENDER or as "
        "`blender=`, or `pip install bpy` for this Python's version"
    )


def run(arguments, blender=None, log=None):
    """Runs this script in a Blender of its own with `arguments`. `log`, if given,
    receives its output line by line."""
    command = _command(blender) + [os.fspath(argument) for argument in arguments]
    process = subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace"
    )
    lines = []
    for line in process.stdout:
        lines.append(line.rstrip())
        if log is not None:
            log(lines[-1])
    if process.wait() != 0:
        raise BlenderError(
            "Blender stopped with exit code %s:\n%s" % (process.returncode, "\n".join(lines[-25:]))
        )
    return lines


def render(scene, cameras, out, blender=None, log=None, blend=None, **settings):
    """Renders the scene in the folder `scene` from every one of `cameras` into `out`,
    in a Blender started for it, and returns the `out/renders.json` that it wrote.

    `cameras` are `roadgen.frames.Camera`s, or what their `to_dict` gives, or
    `bev_camera`s. `blend` is a `.blend` to keep the scene in as well. The settings are
    `Scene.render`'s, which also says what files there are.
    """
    entries = [_plain(camera) for camera in cameras]
    os.makedirs(os.fspath(out), exist_ok=True)
    with tempfile.TemporaryDirectory() as scratch:
        path = os.path.join(scratch, "cameras.json")
        with open(path, "w", encoding="utf-8") as file:
            json.dump({"cameras": entries, "settings": settings}, file)
        arguments = ["render", os.fspath(scene), path, os.fspath(out)]
        if blend is not None:
            arguments += ["--blend", os.fspath(blend)]
        run(arguments, blender=blender, log=log)
    with open(os.path.join(os.fspath(out), "renders.json"), encoding="utf-8") as file:
        return json.load(file)


def bev_camera(name, centre, extent, metres_per_pixel=0.1, height=200.0):
    """A camera looking straight down on `extent`, `(east, north)` metres about
    `centre`, with no perspective: a map of what is there, north at the top. `height`
    is how far above `centre`'s own it hangs, and hides nothing below it."""
    x, y, z = (float(value) for value in centre)
    width = max(1, int(round(extent[0] / metres_per_pixel)))
    rows = max(1, int(round(extent[1] / metres_per_pixel)))
    return {
        "name": name,
        "width": width,
        "height": rows,
        "metres_per_pixel": float(metres_per_pixel),
        "position": [x, y, z + height],
        # x right, y down and z forward are east, south and down.
        "orientation": [0.0, 1.0, 0.0, 0.0],
        "near": 0.01,
        "far": 10.0 * height + 1000.0,
    }


def _plain(camera):
    return dict(camera) if isinstance(camera, dict) else camera.to_dict()


# ---------------------------------------------------------------------------
# Inside Blender


def _bpy():
    try:
        import bpy
    except ImportError:
        raise BlenderError(
            "this runs inside Blender, or in a Python with the `bpy` package; "
            "`roadgen.blender.render` starts a Blender from outside"
        ) from None
    if threading.current_thread() is not threading.main_thread():
        raise BlenderError("Blender's data is for the main thread alone")
    return bpy


def _clear(bpy):
    bpy.ops.wm.read_factory_settings(use_empty=True)


def _untouched(bpy):
    """Whether Blender has only what it starts with: the cube, the lamp and the camera."""
    names = {thing.name for thing in bpy.data.objects}
    return not bpy.data.filepath and names <= {"Cube", "Light", "Camera"}


def import_map(road_map, clear=None, **settings):
    """Builds the map's scene in the running Blender and returns it as a `Scene`, which
    `update` keeps like the map from then on. The settings are
    `roadgen.scene.SceneManager`'s: `tile_size`, `environment`, `textures` and the rest.

    In place of the map a `SceneManager` of it will do, which is then the scene's.

    What was in Blender stays there, unless it is what a Blender nobody has used starts
    with; `clear` says one or the other."""
    bpy = _bpy()
    if clear or (clear is None and _untouched(bpy)):
        _clear(bpy)
    if isinstance(road_map, _scene.SceneManager):
        if settings:
            raise ValueError("a manager has its own settings: %s" % ", ".join(settings))
        manager = road_map
        manager.state = None
    else:
        manager = _scene.SceneManager(road_map, **settings)
    scene = Scene(bpy, manager)
    scene.update()
    return scene


def load(directory, clear=True):
    """Builds the scene `SceneState.write` put in a folder, in place of what is in the
    running Blender unless `clear` is false. `Scene.sync` with the folder brings it to
    what is written there later."""
    bpy = _bpy()
    if clear:
        _clear(bpy)
    scene = Scene(bpy)
    scene.sync(directory)
    return scene


def open_scene(path=None, road_map=None):
    """Takes up a scene where `Scene.save` left it: opens the `.blend`, or takes the one
    that is open, and finds what is RoadGen's in it. With the map, `update` goes on from
    there, touching only what is different by now."""
    bpy = _bpy()
    if path is not None:
        bpy.ops.wm.open_mainfile(filepath=os.path.abspath(os.fspath(path)))
    text = bpy.data.texts.get(STATE)
    if text is None:
        raise BlenderError("no scene of RoadGen's was kept in this file")
    held = json.loads(text.as_string())
    manager = None
    if road_map is not None:
        manager = _scene.SceneManager.from_settings(road_map, held["settings"] or {})
    scene = Scene(bpy, manager)
    scene._take_up(held)
    return scene


class Scene:
    """The map's scene in the running Blender.

    `state` is the `roadgen.scene.SceneState` that is drawn, `manager` the
    `SceneManager` it comes from, `cameras` the cameras by name. `object(id)` is the
    Blender object of one of the scene's by its ID: a mesh, or for an asset the empty
    its own objects are under. Everything has the custom properties `roadgen_id`,
    `roadgen_elements`, `roadgen_asset`, `roadgen_class`, `roadgen_class_id`,
    `roadgen_instance`, `roadgen_generation`, `roadgen_tile` and `roadgen_evidence`, and
    is in a collection for what it is, within one for its tile.
    """

    def __init__(self, bpy, manager=None):
        self.bpy, self.manager = bpy, manager
        self.state = None
        self.cameras = {}
        # By the object's ID: the names of its Blender object and of those under it, and
        # the number it has in the masks. A number is never another object's later.
        self._registry = {}
        self._next = 1
        # Material names by key, and the models already read, by file and digest.
        self._materials = {}
        self._models = {}
        self._masks = {}
        self._root = None

    @property
    def revision(self):
        return None if self.state is None else self.state.revision

    # Keeping up with the map

    def update(self, road_map=None):
        """Looks at the map again — another one, if given — and does to the scene what
        the difference takes. Returns the `ScenePatch` that was applied, which is empty
        when nothing had changed. An object of the scene that somebody deleted from
        Blender is put back."""
        if self.manager is None:
            raise BlenderError("this scene was read from a folder: sync() it with that")
        _bpy()
        patch = self.manager.update(road_map)
        return self.apply(patch)

    def sync(self, directory):
        """Brings the scene to what is written in a folder, by the difference."""
        _bpy()
        state = _scene.SceneState.read(directory)
        return self.apply(_scene.ScenePatch.between(self.state, state))

    def apply(self, patch):
        """Applies a patch, and returns what was: the patch itself, or if the scene is
        not at the revision the patch is from, one from what the scene does have, so
        that nothing is done twice and nothing left out."""
        if patch.before != self.revision or patch.after == self.revision:
            patch = _scene.ScenePatch.between(self.state, patch.state)
        lost = self._lost()
        if lost:
            named = set(patch.ids())
            again = [
                {"op": "CREATE_OBJECT", "id": name, "mesh": patch.state.objects[name]["mesh"]}
                for name in lost
                if name in patch.state.objects and name not in named
            ]
            patch = _scene.ScenePatch(
                patch.before, patch.after, patch.operations + again, patch.state
            )
        if not patch.operations:
            self.state = patch.state
            return patch
        state = patch.state
        doing = {
            "CREATE_OBJECT": self._create,
            "UPDATE_MESH": self._remesh,
            "REPLACE_ASSET": self._create,
            "UPDATE_TRANSFORM": self._move,
            "UPDATE_SEMANTICS": self._relabel,
        }
        self._delete(*patch.ids("DELETE_OBJECT"))
        for operation in patch.operations:
            kind, name = operation["op"], operation["id"]
            if kind == "DELETE_OBJECT":
                continue
            if kind == "UPDATE_ENVIRONMENT":
                self._surround(_environment.Environment.from_dict(state.environment))
            elif operation.get("on") == "material":
                self._material(state, name, again=True)
            elif kind in ("UPDATE_TEXTURE", "UPDATE_MATERIAL"):
                self._wear(name, state)
            elif self._object(name) is None:
                self._create(name, state)
            else:
                doing[kind](name, state)
        self._sweep(state)
        self.state = state
        return patch

    def resync(self):
        """Makes every object of the scene anew, whatever became of it in Blender."""
        state = self.state
        for name in list(self._registry):
            self._delete(name)
        self._sweep(None)
        self.state = None
        return self.apply(_scene.ScenePatch.between(None, state))

    def _lost(self):
        """The IDs of the objects that are no longer in Blender."""
        there = {thing.name for thing in self.bpy.data.objects}
        out = []
        for name, held in self._registry.items():
            if held["object"] in there and all(child in there for child in held["children"]):
                continue
            if not self._found(name, held):
                out.append(name)
        return out

    def _found(self, name, held):
        """Looks for objects that were given another name, by the ID they carry."""
        mine = [t for t in self.bpy.data.objects if t.get("roadgen_id") == name]
        tops = [thing for thing in mine if not thing.get("roadgen_part")]
        if len(tops) != 1 or len(mine) != 1 + len(held["children"]):
            return False
        held["object"] = tops[0].name
        held["children"] = [thing.name for thing in mine if thing is not tops[0]]
        return True

    def _object(self, name):
        held = self._registry.get(name)
        return None if held is None else self.bpy.data.objects.get(held["object"])

    def object(self, name):
        """The Blender object of the scene's object `name`; an asset's ID, and its own,
        name the same."""
        thing = self._object(name)
        if thing is None:
            raise KeyError(name)
        return thing

    def _parts(self, name):
        held = self._registry[name]
        things = [self.bpy.data.objects.get(child) for child in held["children"]]
        return [thing for thing in things if thing is not None]

    # Its objects

    def _create(self, name, state):
        number = self._registry[name]["instance"] if name in self._registry else None
        self._delete(name)
        if number is None:
            number = self._next
            self._next += 1
        bpy = self.bpy
        entry = state.objects[name]
        held = {"object": None, "children": [], "instance": number, "materials": []}
        self._registry[name] = held
        if entry["mesh"] is None:
            thing = bpy.data.objects.new(name, None)
            thing.empty_display_size = 0.5
            held["object"] = thing.name
            copies = {}
            # Those a model has within one another stay so; the rest are under ours.
            for part, parent in self._model(entry["asset"]):
                copy = part.copy()
                copies[part.name] = copy
                copy.parent = copies.get(parent, thing)
                if parent is not None:
                    copy.matrix_parent_inverse = part.matrix_parent_inverse
                held["children"].append(copy.name)
            self._place(thing, entry["asset"])
        else:
            thing = bpy.data.objects.new(name, bpy.data.meshes.new(name))
            held["object"] = thing.name
            self._fill(thing, name, state)
        self._relabel(name, state)
        self._dress_asset(name, entry)

    def _delete(self, *names):
        """Takes objects out, all at once: Blender looks at all it has for each time."""
        bpy = self.bpy
        things, dropped = [], []
        for name in names:
            held = self._registry.pop(name, None)
            if held is None:
                continue
            dropped.append(held)
            for key in held["children"] + [held["object"]]:
                thing = bpy.data.objects.get(key)
                if thing is not None and thing.get("roadgen_id") == name:
                    things.append(thing)
        if things:
            meshes = {t.data for t in things if isinstance(t.data, bpy.types.Mesh)}
            bpy.data.batch_remove(things)
            bpy.data.batch_remove([mesh for mesh in meshes if mesh.users == 0])
        for held in dropped:
            self._drop_materials(held)

    def _drop_materials(self, held):
        for key in held["materials"]:
            material = self.bpy.data.materials.get(key)
            if material is not None and material.users == 0:
                self.bpy.data.materials.remove(material)
        held["materials"] = []

    def _place(self, thing, asset):
        """The empty is the only place the placement is, so it is applied once."""
        thing.location = asset["position"]
        thing.rotation_mode = "QUATERNION"
        thing.rotation_quaternion = asset["orientation"]
        thing.scale = asset["scale"]

    def _move(self, name, state):
        entry = state.objects[name]
        if entry["mesh"] is None:
            self._place(self._object(name), entry["asset"])

    def _remesh(self, name, state):
        self._fill(self._object(name), name, state)

    def _fill(self, thing, name, state):
        """Gives an object the mesh its entry has, in the mesh data it has already."""
        import numpy

        entry = state.objects[name]
        arrays = state.arrays(name)
        triangles, mesh = arrays["triangles"], thing.data
        if mesh.users > 1:
            mesh = thing.data = self.bpy.data.meshes.new(name)
        mesh.clear_geometry()
        # About a corner of its own, in whole metres: a float holds a millimetre near its
        # origin and not kilometres from it.
        origin = [float(math.floor(value)) for value in entry["bounds"][0]]
        thing.matrix_world = _translation(origin)
        mesh.vertices.add(len(arrays["vertices"]))
        mesh.vertices.foreach_set("co", (arrays["vertices"] - origin).astype("f4").ravel())
        mesh.loops.add(triangles.size)
        mesh.loops.foreach_set("vertex_index", triangles.astype("i4").ravel())
        mesh.polygons.add(len(triangles))
        mesh.polygons.foreach_set("loop_start", numpy.arange(0, triangles.size, 3, dtype="i4"))
        layer = mesh.uv_layers.new(name="UVMap")
        layer.data.foreach_set("uv", arrays["uvs"][triangles.ravel()].astype("f4").ravel())
        attribute = mesh.attributes.new(_ELEMENT, "FLOAT", "FACE")
        # Which of the entry's own elements, from one: 0 is none of them.
        attribute.data.foreach_set("value", (arrays["elements"] + 1).astype("f4"))
        self._slots(mesh, entry, arrays, state)
        mesh.update()
        mesh.validate()
        if len(mesh.vertices) == len(arrays["normals"]):
            normals = arrays["normals"].astype("f4")
            mesh.normals_split_custom_set_from_vertices(normals)

    def _slots(self, mesh, entry, arrays, state):
        """The mesh's materials, and after them those of the elements that have their
        own, with every triangle's index."""
        import numpy

        mesh.materials.clear()
        for key in entry["materials"]:
            mesh.materials.append(self._material(state, key))
        slots = arrays["materials"].astype("i4")
        count = len(entry["materials"])
        for element, keys in entry.get("own", {}).items():
            owner = entry["elements"].index(element)
            for slot, key in enumerate(keys):
                own = (arrays["elements"] == owner) & (arrays["materials"] == slot)
                if own.any():
                    slots[own] = count
                    count += 1
                    mesh.materials.append(self._material(state, key))
        mesh.polygons.foreach_set("material_index", numpy.ascontiguousarray(slots))

    def _wear(self, name, state):
        entry = state.objects[name]
        if entry["mesh"] is None:
            self._dress_asset(name, entry)
            return
        mesh = self._object(name).data
        arrays = state.arrays(name)
        if len(mesh.polygons) != len(arrays["triangles"]):
            self._fill(self._object(name), name, state)
            return
        self._slots(mesh, entry, arrays, state)
        mesh.update()

    def _relabel(self, name, state):
        entry, held = state.objects[name], self._registry[name]
        thing = self._object(name)
        collection = self._collection(entry)
        for part in [thing, *self._parts(name)]:
            part["roadgen_id"] = name
            part["roadgen_part"] = part is not thing
            part["roadgen_elements"] = json.dumps(entry["elements"])
            part["roadgen_class"] = entry["class"]
            part["roadgen_class_id"] = entry["class_id"]
            part["roadgen_instance"] = held["instance"]
            part["roadgen_generation"] = entry["generation"]
            part["roadgen_asset"] = entry.get("asset", {}).get("id", entry.get("join_of", ""))
            part["roadgen_evidence"] = entry.get("evidence", {}).get("kind", "")
            part["roadgen_tile"] = "" if entry["tile"] is None else "%d_%d" % tuple(entry["tile"])
            part.pass_index = held["instance"] % 32768
            # What the shader of the masks reads.
            part.color = (float(held["instance"]), 0.0, 0.0, 1.0)
            for other in list(part.users_collection):
                if other is not collection and other.get("roadgen_collection"):
                    other.objects.unlink(part)
            if part.name not in collection.objects:
                collection.objects.link(part)

    def _collection(self, entry):
        kind = _KINDS.get(entry["class"], "Furniture")
        if entry["generation"] == "external":
            kind = "Assets"
        elif entry["generation"] == "join":
            kind = "Joins"
        parent, name = self._folder(ROOT, None), "%s %s" % (ROOT, kind)
        if entry["tile"] is not None:
            tile = "%s Tile %d_%d" % (ROOT, *entry["tile"])
            parent, name = self._folder(tile, parent), "%s %s" % (tile, kind)
        return self._folder(name, parent)

    def _folder(self, name, parent):
        bpy = self.bpy
        found = bpy.data.collections.get(name)
        if found is None or not found.get("roadgen_collection"):
            found = bpy.data.collections.new(name)
            found["roadgen_collection"] = True
            (parent or bpy.context.scene.collection).children.link(found)
        return found

    def _model(self, asset):
        """The objects of a model's file, each with the name of the one it is under:
        read once, and in no collection, to be copied for every asset of the file. A
        copy has an object's own place and shares everything else."""
        key = (asset["file"], asset["sha256"])
        held = self._models.get(key)
        if held is not None:
            try:
                return [(self.bpy.data.objects[name], parent) for name, parent in held["parts"]]
            except KeyError:  # purged
                pass
        bpy = self.bpy
        made = {kind: set(getattr(bpy.data, kind)) for kind in ("meshes", "materials", "images")}
        parts = []
        # In a scene with nothing in it: an importer goes over all that is in the one
        # it is run in, and has Blender work it out again.
        aside = bpy.data.scenes.new("RoadGen Import")
        try:
            with bpy.context.temp_override(
                scene=aside, view_layer=aside.view_layers[0], collection=aside.collection
            ):
                found = _import(bpy, asset["file"])
            for thing in found:
                for collection in list(thing.users_collection):
                    collection.objects.unlink(thing)
                parts.append(thing)
        finally:
            bpy.data.scenes.remove(aside)
        # Parents before what is under them.
        depth = {thing.name: 0 for thing in parts}
        for thing in parts:
            up = thing.parent
            while up is not None:
                depth[thing.name] += 1
                up = up.parent
        parts.sort(key=lambda thing: depth[thing.name])
        held = {"parts": [], "data": []}
        for thing in parts:
            thing["roadgen_model"] = asset["file"]
            parent = thing.parent.name if thing.parent is not None else None
            held["parts"].append((thing.name, parent))
        for kind, before in made.items():
            fresh = [item.name for item in getattr(bpy.data, kind) if item not in before]
            held["data"].append((kind, fresh))
        self._models[key] = held
        return [(bpy.data.objects[name], parent) for name, parent in held["parts"]]

    # What they are made of

    def _material(self, state, key, again=False):
        """The Blender material of one of the state's, by its key."""
        bpy = self.bpy
        material = bpy.data.materials.get(self._materials.get(key, ""))
        if material is None:
            if again:  # nothing wears it yet
                return None
            material = bpy.data.materials.new(key)
            material["roadgen_material"] = key
            self._materials[key] = material.name
        elif not again:
            return material
        self._shade(material, state.materials[key])
        return material

    def _shade(self, material, look):
        """Makes a material what `look` says, from nothing."""
        material.use_nodes = True
        tree = material.node_tree
        tree.nodes.clear()
        surface = tree.nodes.new("ShaderNodeBsdfPrincipled")
        output = tree.nodes.new("ShaderNodeOutputMaterial")
        tree.links.new(surface.outputs[0], output.inputs["Surface"])
        surface.inputs["Base Color"].default_value = (*look["color"], 1.0)
        surface.inputs["Roughness"].default_value = look["roughness"]
        surface.inputs["Metallic"].default_value = look["metallic"]
        material.diffuse_color = (*look["color"], 1.0)
        self._pictures(tree, surface, look["images"], look["uv_scale"])
        for overlay in look["overlays"]:
            self._lay(tree, surface, overlay)

    def _picture(self, tree, picture, data=False):
        node = tree.nodes.new("ShaderNodeTexImage")
        images = self.bpy.data.images
        kind = "%s %s" % (picture["sha256"], "data" if data else "color")
        held = next((image for image in images if image.get("roadgen_image") == kind), None)
        if held is None:
            held = images.load(picture["file"], check_existing=False)
            held["roadgen_image"] = kind
            if data:
                held.colorspace_settings.name = "Non-Color"
        node.image = held
        return node

    def _pictures(self, tree, surface, images, scale):
        link = tree.links.new
        vector = None
        if images and scale != 1.0:
            uv = tree.nodes.new("ShaderNodeUVMap")
            mapping = tree.nodes.new("ShaderNodeMapping")
            mapping.inputs["Scale"].default_value = (1.0 / scale, 1.0 / scale, 1.0)
            link(uv.outputs[0], mapping.inputs["Vector"])
            vector = mapping.outputs[0]
        for kind, picture in images.items():
            node = self._picture(tree, picture, data=kind != "color")
            if vector is not None:
                link(vector, node.inputs["Vector"])
            if kind == "color":
                link(node.outputs["Color"], surface.inputs["Base Color"])
            elif kind == "roughness":
                link(node.outputs["Color"], surface.inputs["Roughness"])
            else:
                bump = tree.nodes.new("ShaderNodeNormalMap")
                link(node.outputs["Color"], bump.inputs["Color"])
                link(bump.outputs["Normal"], surface.inputs["Normal"])

    def _lay(self, tree, surface, overlay):
        """Mixes a picture laid on the map from above into a material."""
        link = tree.links.new
        place = tree.nodes.new("ShaderNodeNewGeometry")
        mapping = tree.nodes.new("ShaderNodeMapping")
        # As a texture is mapped: moved back, turned back and divided by the size.
        mapping.vector_type = "TEXTURE"
        x, y = overlay["position"][:2]
        mapping.inputs["Location"].default_value = (x, y, 0.0)
        mapping.inputs["Rotation"].default_value = (0.0, 0.0, overlay["heading"] - math.pi / 2)
        mapping.inputs["Scale"].default_value = (*overlay["size"], 1.0)
        middle = tree.nodes.new("ShaderNodeVectorMath")
        middle.inputs[1].default_value = (0.5, 0.5, 0.0)
        node = self._picture(tree, overlay["image"])
        node.extension = "CLIP"
        share = tree.nodes.new("ShaderNodeMath")
        share.operation = "MULTIPLY"
        share.inputs[1].default_value = overlay["opacity"]
        link(place.outputs["Position"], mapping.inputs["Vector"])
        link(mapping.outputs[0], middle.inputs[0])
        link(middle.outputs[0], node.inputs["Vector"])
        link(node.outputs["Alpha"], share.inputs[0])
        self._mix(tree, surface.inputs["Base Color"], node.outputs["Color"], share.outputs[0])
        if overlay["roughness"] is not None:
            self._mix(
                tree,
                surface.inputs["Roughness"],
                [overlay["roughness"]] * 3 + [1.0],
                share.outputs[0],
            )

    def _mix(self, tree, socket, other, share):
        """What goes into `socket` mixed with `other`, a socket or a value."""
        mix = tree.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        # Of the node's sockets, those for colours.
        first, second = (s for s in mix.inputs if s.type == "RGBA")
        result = next(s for s in mix.outputs if s.type == "RGBA")
        if socket.is_linked:
            tree.links.new(socket.links[0].from_socket, first)
        elif socket.type == "RGBA":
            first.default_value = socket.default_value
        else:
            first.default_value = [socket.default_value] * 3 + [1.0]
        if isinstance(other, (list, tuple)):
            second.default_value = other
        else:
            tree.links.new(other, second)
        tree.links.new(share, mix.inputs[0])
        tree.links.new(result, socket)

    def _dress_asset(self, name, entry):
        """Another look for an asset, on its own objects: the mesh, and what it is made
        of anywhere else, are every asset's of the file."""
        held, look = self._registry[name], entry.get("look")
        if entry["mesh"] is not None:
            return
        for part in self._parts(name):
            for slot in part.material_slots:
                if slot.link == "OBJECT":
                    slot.material = None
                    slot.link = "DATA"
        self._drop_materials(held)
        if look is None:
            return
        copies = {}
        for part in self._parts(name):
            for slot in part.material_slots:
                worn = slot.material
                if worn is None:
                    continue
                if worn.name not in copies:
                    copy = copies[worn.name] = worn.copy()
                    held["materials"].append(copy.name)
                    self._change(copy, look)
                slot.link = "OBJECT"
                slot.material = copies[worn.name]

    def _change(self, material, look):
        tree = material.node_tree
        surface = next((n for n in tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if surface is None:
            return
        for name, socket in (
            ("color", "Base Color"),
            ("roughness", "Roughness"),
            ("metallic", "Metallic"),
        ):
            if name in look:
                for link in list(surface.inputs[socket].links):
                    tree.links.remove(link)
                value = (*look[name], 1.0) if name == "color" else look[name]
                surface.inputs[socket].default_value = value
        self._pictures(tree, surface, look["images"], look.get("uv_scale", 1.0))

    def _sweep(self, state):
        """Lets go of what nothing of the scene uses any more."""
        bpy = self.bpy
        worn, files = set(), set()
        for entry in state.objects.values() if state is not None else ():
            worn.update(entry["materials"])
            for keys in entry.get("own", {}).values():
                worn.update(keys)
            if "asset" in entry and entry["mesh"] is None:
                files.add((entry["asset"]["file"], entry["asset"]["sha256"]))
        for key in set(self._materials) - worn:
            material = bpy.data.materials.get(self._materials.pop(key))
            if material is not None and material.users == 0:
                bpy.data.materials.remove(material)
        for key in set(self._models) - files:
            held = self._models.pop(key)
            for name, _ in reversed(held["parts"]):
                thing = bpy.data.objects.get(name)
                if thing is not None:
                    bpy.data.objects.remove(thing)
            for kind, names in held["data"]:
                items = getattr(bpy.data, kind)
                for name in names:
                    item = items.get(name)
                    if item is not None and item.users == 0:
                        items.remove(item)
        for image in [i for i in bpy.data.images if i.get("roadgen_image") and i.users == 0]:
            bpy.data.images.remove(image)
        # A tile's folders before the tile's own.
        folders = [c for c in bpy.data.collections if c.get("roadgen_collection")]
        for folder in sorted(folders, key=lambda c: -len(c.name)):
            if not folder.objects and not folder.children and folder.name != ROOT:
                bpy.data.collections.remove(folder)

    # What is round it

    def set_environment(self, environment=None, **settings):
        """Changes the sky, the sun and the air, and nothing else: an `Environment`, or
        the name of a preset, or else what there is with these `settings` instead."""
        if environment is None:
            held = self.manager.environment if self.manager else self._environment()
            environment = held.replace(**settings)
        elif isinstance(environment, str):
            environment = _environment.Environment.preset(environment, **settings)
        elif settings:
            environment = environment.replace(**settings)
        _bpy()
        if self.manager is not None:
            self.manager.environment = environment
        document = {**self.state.document, "environment": environment.to_dict()}
        state = _scene.SceneState(document, self.state._meshes)
        patch = _scene.ScenePatch.between(self.state, state)
        if self.manager is not None:
            self.manager.state = state
        return self.apply(patch)

    def _environment(self):
        return _environment.Environment.from_dict(self.state.environment)

    def _surround(self, environment):
        from mathutils import Vector

        bpy = self.bpy
        sun = bpy.data.objects.get("RoadGen Sun")
        if environment.sun and sun is None:
            sun = bpy.data.objects.new("RoadGen Sun", bpy.data.lights.new("RoadGen Sun", "SUN"))
            self._folder("RoadGen Environment", self._folder(ROOT, None)).objects.link(sun)
        elif not environment.sun and sun is not None:
            lamp = sun.data
            bpy.data.objects.remove(sun)
            bpy.data.lights.remove(lamp)
        if environment.sun:
            sun.data.energy = environment.sun_strength
            sun.data.color = environment.sun_color
            sun.data.angle = math.radians(environment.sun_angle_deg)
            # A lamp shines along its -z.
            towards = Vector(environment.sun_direction())
            sun.rotation_mode = "QUATERNION"
            sun.rotation_quaternion = towards.to_track_quat("Z", "Y")
        bpy.context.scene.view_settings.exposure = environment.exposure

        old = bpy.context.scene.world
        if isinstance(environment.skybox, str) and environment.skybox.lower().endswith(".blend"):
            with bpy.data.libraries.load(environment.skybox) as (source, target):
                target.worlds = source.worlds[:1]
            if not target.worlds:
                raise BlenderError("there is no world in %s" % environment.skybox)
            world = target.worlds[0]
        else:
            world = bpy.data.worlds.new("RoadGen Sky")
            self._draw_sky(world, environment)
        world["roadgen_world"] = True
        bpy.context.scene.world = world
        if old is not None and old.get("roadgen_world") and old.users == 0:
            bpy.data.worlds.remove(old)
        world.name = "RoadGen Sky"

    def _draw_sky(self, world, environment):
        world.use_nodes = True
        tree = world.node_tree
        nodes, link = tree.nodes, tree.links.new
        nodes.clear()
        place = nodes.new("ShaderNodeTexCoord")
        turn = nodes.new("ShaderNodeMapping")
        # Turning the sky clockwise is looking it up anticlockwise.
        turn.inputs["Rotation"].default_value = (0, 0, math.radians(environment.rotation_deg))
        link(place.outputs["Generated"], turn.inputs["Vector"])
        if environment.skybox is not None:
            picture = nodes.new("ShaderNodeTexEnvironment")
            if isinstance(environment.skybox, str):
                images = self.bpy.data.images
                picture.image = images.load(environment.skybox, check_existing=False)
            else:
                picture.image = self._panorama(environment.skybox)
            picture.image["roadgen_image"] = "sky"
            link(turn.outputs[0], picture.inputs["Vector"])
            color = picture.outputs["Color"]
        else:
            color = self._gradient(tree, turn.outputs[0], environment)
        # One strength for what a camera sees and one for what lights the scene.
        seen, lit = nodes.new("ShaderNodeBackground"), nodes.new("ShaderNodeBackground")
        seen.inputs["Strength"].default_value = environment.background_strength
        lit.inputs["Strength"].default_value = environment.ambient_strength
        path = nodes.new("ShaderNodeLightPath")
        mix = nodes.new("ShaderNodeMixShader")
        output = nodes.new("ShaderNodeOutputWorld")
        link(color, seen.inputs["Color"])
        link(color, lit.inputs["Color"])
        link(path.outputs["Is Camera Ray"], mix.inputs[0])
        link(lit.outputs[0], mix.inputs[1])
        link(seen.outputs[0], mix.inputs[2])
        link(mix.outputs[0], output.inputs["Surface"])

    def _gradient(self, tree, direction, environment):
        """The sky drawn here: from the horizon's colour to the zenith's, the ground's
        under it, and clouds as if on a sheet overhead."""
        nodes, link = tree.nodes, tree.links.new

        def math_node(operation, first, second=None, clamp=False):
            node = nodes.new("ShaderNodeMath")
            node.operation, node.use_clamp = operation, clamp
            for socket, value in zip(node.inputs, (first, second)):
                if value is None:
                    continue
                if isinstance(value, (int, float)):
                    socket.default_value = value
                else:
                    link(value, socket)
            return node.outputs[0]

        def mixed(share, first, second):
            node = nodes.new("ShaderNodeMix")
            node.data_type = "RGBA"
            sockets = [s for s in node.inputs if s.type == "RGBA"]
            link(share, node.inputs[0])
            for socket, value in zip(sockets, (first, second)):
                if isinstance(value, tuple):
                    socket.default_value = (*value, 1.0)
                else:
                    link(value, socket)
            return next(s for s in node.outputs if s.type == "RGBA")

        split = nodes.new("ShaderNodeSeparateXYZ")
        link(direction, split.inputs[0])
        up = split.outputs["Z"]
        height = math_node("POWER", math_node("MAXIMUM", up, 0.0), 0.5)
        color = mixed(height, environment.horizon, environment.zenith)
        if environment.cloudiness > 0.0:
            above = math_node("MAXIMUM", up, 0.02)
            sheet = nodes.new("ShaderNodeCombineXYZ")
            link(math_node("DIVIDE", split.outputs["X"], above), sheet.inputs["X"])
            link(math_node("DIVIDE", split.outputs["Y"], above), sheet.inputs["Y"])
            noise = nodes.new("ShaderNodeTexNoise")
            noise.inputs["Scale"].default_value = 0.8
            noise.inputs["Detail"].default_value = 6.0
            link(sheet.outputs[0], noise.inputs["Vector"])
            # Noise is nearly all from 0.3 to 0.7: what is over the threshold is cloud.
            threshold = 0.75 - 0.6 * environment.cloudiness
            value = math_node("SUBTRACT", noise.outputs[0], threshold)
            share = math_node("MULTIPLY", value, 6.0, clamp=True)
            bright = max(environment.horizon)
            grey = tuple(0.35 * part + 0.65 * bright for part in environment.horizon)
            color = mixed(share, color, grey)
        below = math_node("MULTIPLY", up, -40.0, clamp=True)
        return mixed(below, color, environment.ground)

    def _panorama(self, faces):
        """The six faces of a cube as one picture in the equirectangular projection."""
        import numpy

        images = self.bpy.data.images
        sides = []
        for face in faces:
            image = images.load(face, check_existing=False)
            width, height = image.size
            pixels = numpy.empty(width * height * image.channels, "f4")
            image.pixels.foreach_get(pixels)
            sides.append(pixels.reshape(height, width, -1)[::-1, :, :3])
            encoded = not image.is_float
            images.remove(image)
        # Blender runs the first row and the last together, so they are kept thin.
        rows = max(512, 2 * sides[0].shape[0])
        columns = 2 * rows
        # As Blender looks a direction up: the middle of the picture is +x of the world
        # turned to -y, and the picture runs clockwise seen from above.
        across = (numpy.arange(columns) + 0.5) / columns * 2 * math.pi - math.pi
        down = (numpy.arange(rows) + 0.5) / rows * math.pi
        x = numpy.sin(down)[:, None] * numpy.cos(across)[None, :]
        y = -numpy.sin(down)[:, None] * numpy.sin(across)[None, :]
        z = numpy.repeat(numpy.cos(down)[:, None], columns, axis=1)
        out = numpy.ones((rows, columns, 4), "f4")
        size = numpy.maximum(numpy.maximum(abs(x), abs(y)), abs(z))
        # Each face seen from inside, with up at the top; the top and bottom have north
        # at the top and at the bottom.
        for side, (on, right, high) in zip(
            sides, ((x, -y, z), (-x, y, z), (y, x, z), (-y, -x, z), (z, x, -y), (-z, x, y))
        ):
            mine = (on >= size - 1e-12) & (on > 0)
            u = (right[mine] / on[mine] + 1) / 2 * side.shape[1]
            v = (1 - high[mine] / on[mine]) / 2 * side.shape[0]
            columns_at = numpy.clip(u.astype(int), 0, side.shape[1] - 1)
            rows_at = numpy.clip(v.astype(int), 0, side.shape[0] - 1)
            out[mine, :3] = side[rows_at, columns_at]
        image = images.new("RoadGen Cube", columns, rows, float_buffer=True)
        if encoded:
            low = out[..., :3] / 12.92
            high = ((out[..., :3] + 0.055) / 1.055) ** 2.4
            out[..., :3] = numpy.where(out[..., :3] <= 0.04045, low, high)
        image.pixels.foreach_set(out[::-1].ravel())
        image.pack()
        return image

    # Looking at it

    def set_camera(self, name="camera", intrinsics=None, extrinsics=None, size=None, camera=None):
        """A camera to render from, by name, in place of one of the same name.
        `intrinsics` is the matrix `[[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`; `extrinsics`
        the pose of the camera on the map, a `roadgen.frames.Transform` or a 4x4 matrix
        that takes the camera's frame — x right, y down, z forward — to the map's;
        `size` the picture's width and height. Or `camera`, a `roadgen.frames.Camera` or
        a `bev_camera`. Returns the Blender object."""
        if camera is None:
            if intrinsics is None or extrinsics is None or size is None:
                raise ValueError("a camera has intrinsics, extrinsics and a size")
            if not isinstance(extrinsics, _frames.Transform) and not hasattr(extrinsics, "apply"):
                extrinsics = _frames.Transform.from_matrix(extrinsics)
            camera = _frames.Camera(
                name,
                size[0],
                size[1],
                fx=intrinsics[0][0],
                fy=intrinsics[1][1],
                cx=intrinsics[0][2],
                cy=intrinsics[1][2],
                pose=extrinsics,
            )
        camera = {**_plain(camera), "name": name}
        self.remove_camera(name)
        self.cameras[name] = camera
        thing = self._add_camera(camera)
        thing["roadgen_camera"] = json.dumps(camera)
        if self.bpy.context.scene.camera is None:
            self.bpy.context.scene.camera = thing
        return thing

    def remove_camera(self, name):
        if self.cameras.pop(name, None) is not None:
            for thing in list(self.bpy.data.objects):
                if thing.type == "CAMERA" and thing.get("roadgen_camera"):
                    if json.loads(thing["roadgen_camera"])["name"] == name:
                        self.bpy.data.cameras.remove(thing.data)

    def _add_camera(self, camera):
        from mathutils import Matrix, Quaternion

        bpy = self.bpy
        data = bpy.data.cameras.new(camera["name"])
        thing = bpy.data.objects.new(camera["name"], data)
        self._folder("RoadGen Cameras", self._folder(ROOT, None)).objects.link(thing)
        # From x right, y down, z forward to Blender's x right, y up, z backward.
        turn = Matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))
        rotation = Quaternion(camera["orientation"]).to_matrix() @ turn
        thing.matrix_world = Matrix.Translation(camera["position"]) @ rotation.to_4x4()
        data.clip_start = camera.get("near", 0.05)
        data.clip_end = camera.get("far", 5000.0)
        data.sensor_fit = "HORIZONTAL"
        width, height = camera["width"], camera["height"]
        if "metres_per_pixel" in camera:
            data.type = "ORTHO"
            data.ortho_scale = camera["metres_per_pixel"] * width
        else:
            data.sensor_width = 36.0
            data.lens = camera["fx"] * data.sensor_width / width
            # The picture's middle is half a pixel past the middle pixel's number.
            data.shift_x = ((width - 1) / 2.0 - camera["cx"]) / width
            data.shift_y = (camera["cy"] - (height - 1) / 2.0) / width
            data.shift_y *= camera["fx"] / camera["fy"]
        return thing

    def _aim(self, camera):
        thing = self._add_camera(camera)
        settings = self.bpy.context.scene.render
        self.bpy.context.scene.camera = thing
        settings.resolution_x, settings.resolution_y = camera["width"], camera["height"]
        settings.resolution_percentage = 100
        # Pixels that are not square: Blender has it as their shape, and takes no
        # number below one.
        aspect = camera["fx"] / camera["fy"] if "fx" in camera else 1.0
        settings.pixel_aspect_x = 1.0 if aspect >= 1.0 else 1.0 / aspect
        settings.pixel_aspect_y = aspect if aspect >= 1.0 else 1.0
        return thing

    def render(
        self,
        out,
        cameras=None,
        passes=("rgb", "depth", "semantic", "instance", "element"),
        quality="preview",
        samples=None,
        scale=1.0,
        engine="cycles",
        region=None,
        gpu=False,
        seed=0,
        denoise=None,
    ):
        """Renders into the folder `out` from `cameras` — names of `set_camera`'s, or
        cameras themselves — or from every one that was set. Each has there, of the
        `passes`:

            <name>_rgb.png           what it sees
            <name>_depth.npy         metres along its axis, inf where it sees nothing
            <name>_normal.npy        the surface's unit normal in the map, 0 for none
            <name>_semantic.png      `state.document["classes"]` numbers, the sky's for sky
            <name>_instance.npy      the objects' numbers in `renders.json`, 0 for none
            <name>_element.npy       1 + the place in its `elements`, 0 for none

        and `renders.json`, which is also returned, says what they are of.

        `quality` is `preview`, few samples and few bounces of light, to compare many
        times over; or `final`. `samples` says how many instead. `scale` renders smaller
        pictures of the same view. `engine` is `cycles`, or `eevee` for the colours,
        which needs a GPU or a display driver that draws without one. `region`,
        `(west, south, east, north)`, leaves out what is not in it. The same scene,
        camera and `seed` are the same picture."""
        unknown = set(passes) - set(PASSES)
        if unknown:
            raise ValueError("passes are of %s, not %s" % (", ".join(PASSES), sorted(unknown)))
        if quality not in ("preview", "final"):
            raise ValueError("quality is preview or final, not %r" % quality)
        if engine not in ("cycles", "eevee"):
            raise ValueError("engine is cycles or eevee, not %r" % engine)
        bpy = _bpy()
        if cameras is None:
            cameras = list(self.cameras.values())
        elif isinstance(cameras, (str, dict)) or hasattr(cameras, "to_dict"):
            cameras = [cameras]
        cameras = [self.cameras[c] if isinstance(c, str) else _plain(c) for c in cameras]
        if not cameras:
            raise ValueError("there is no camera to render from: set_camera() or cameras=")
        names = [camera["name"] for camera in cameras]
        if len(set(names)) != len(names):
            raise ValueError("two cameras have one name: %s" % names)
        out = os.path.abspath(os.fspath(out))
        os.makedirs(out, exist_ok=True)
        environment = self._environment()
        final = quality == "final"
        scene = bpy.context.scene
        scene.render.engine = "CYCLES"
        scene.cycles.device = _device(bpy, gpu)
        scene.cycles.seed = seed
        scene.cycles.max_bounces = 12 if final else 3
        # What is built once for one camera is there for the next.
        scene.render.use_persistent_data = len(cameras) > 1
        color = {
            "samples": samples or (256 if final else 16),
            "denoise": final if denoise is None else denoise,
            "engine": engine,
            "exposure": environment.exposure,
        }
        elements = sorted({e for held in self.state.objects.values() for e in held["elements"]})
        before = scene.camera
        hidden = self._hide_outside(region)
        renders = []
        try:
            for camera in cameras:
                camera = _scaled(camera, scale)
                thing = self._aim(camera)
                try:
                    files = self._render(camera["name"], out, passes, environment, color, elements)
                finally:
                    bpy.data.cameras.remove(thing.data)
                renders.append({"camera": camera, "files": files})
        finally:
            scene.camera = before
            for thing in hidden:
                thing.hide_render = False
        document = {
            "format": "roadgen-renders",
            "version": 1,
            "revision": self.revision,
            "classes": self.state.document["classes"],
            "elements": elements,
            "objects": [
                {
                    "instance": held["instance"],
                    "id": name,
                    **{
                        key: self.state.objects[name][key]
                        for key in ("class", "generation", "elements")
                    },
                }
                for name, held in self._registry.items()
            ],
            "renders": renders,
        }
        with open(os.path.join(out, "renders.json"), "w", encoding="utf-8") as file:
            json.dump(document, file, indent=1, ensure_ascii=False)
            file.write("\n")
        return document

    def _hide_outside(self, region):
        if region is None:
            return []
        hidden = []
        for name in self._registry:
            if _scene._touches(self.state.objects[name]["bounds"], region):
                continue
            for thing in [self._object(name), *self._parts(name)]:
                if thing is not None and not thing.hide_render:
                    thing.hide_render = True
                    hidden.append(thing)
        return hidden

    def _render(self, name, out, passes, environment, color, elements):
        import numpy

        files, numbers = {}, None
        foggy = "rgb" in passes and environment.fog_density > 0.0
        if foggy or set(passes) - {"rgb", "normal"}:
            numbers = self._exact("numbers")
        if "rgb" in passes:
            files["rgb"] = "%s_rgb.png" % name
            path = os.path.join(out, files["rgb"])
            self._render_color(path, **color)
            if foggy:
                self._fog(path, numbers, environment)
        if "normal" in passes:
            normal = self._exact("normal")[..., :3] * 2.0 - 1.0
            length = numpy.linalg.norm(normal, axis=2, keepdims=True)
            # Nothing there is black: not half way between one direction and another.
            there = (length < 1.5) & (length > 0.5)
            normal = numpy.where(there, normal / numpy.maximum(length, 1e-9), 0.0)
            files["normal"] = "%s_normal.npy" % name
            numpy.save(os.path.join(out, files["normal"]), normal.astype("f4"))
        if not set(passes) - {"rgb", "normal"}:
            return files

        instance = numpy.rint(numbers[..., 0]).astype("i4")
        depth = numbers[..., 2].astype("f4").copy()
        depth[instance == 0] = numpy.inf
        arrays = {"depth": depth, "instance": instance}
        if "semantic" in passes:
            classes = numpy.zeros(self._next, "u1")
            classes[0] = _scene.SKY_CLASS[1]
            for key, held in self._registry.items():
                classes[held["instance"]] = self.state.objects[key]["class_id"]
            arrays["semantic"] = classes[instance]
        if "element" in passes:
            # An object's own numbers, one after another's, to the scene's.
            place = {element: at for at, element in enumerate(elements, 1)}
            starts, table = numpy.zeros(self._next, "i8"), [0]
            for key, held in self._registry.items():
                entry = self.state.objects[key]
                own = [place[element] for element in entry["elements"]]
                starts[held["instance"]] = len(table)
                # An asset's triangles do not say whose they are; of one thing, its.
                table.append(own[0] if entry["mesh"] is None and len(own) == 1 else 0)
                table.extend(own)
            local = numpy.rint(numbers[..., 1]).astype("i8")
            arrays["element"] = numpy.array(table, "i4")[starts[instance] + local]
        for kind, array in arrays.items():
            if kind not in passes:
                continue
            if kind == "semantic":
                files[kind] = "%s_semantic.png" % name
                _write_png(os.path.join(out, files[kind]), array)
            else:
                files[kind] = "%s_%s.npy" % (name, kind)
                numpy.save(os.path.join(out, files[kind]), numpy.ascontiguousarray(array))
        return files

    def _render_color(self, path, samples, denoise, engine, exposure):
        scene = self.bpy.context.scene
        scene.view_layers[0].material_override = None
        scene.cycles.samples = samples
        scene.cycles.use_denoising = denoise
        scene.cycles.use_adaptive_sampling = False
        scene.cycles.pixel_filter_type = "BLACKMAN_HARRIS"
        scene.cycles.filter_width = 1.5
        scene.view_settings.view_transform = "Standard"
        scene.view_settings.exposure = exposure
        scene.render.film_transparent = False
        settings = scene.render.image_settings
        settings.file_format = "PNG"
        settings.color_mode = "RGB"
        settings.color_depth = "8"
        scene.render.filepath = path
        if engine == "eevee":
            kinds = scene.render.bl_rna.properties["engine"].enum_items.keys()
            scene.render.engine = next((k for k in kinds if "EEVEE" in k), "BLENDER_EEVEE")
            scene.eevee.taa_render_samples = samples
        try:
            self.bpy.ops.render.render(write_still=True)
        finally:
            scene.render.engine = "CYCLES"

    def _fog(self, path, numbers, environment):
        """What the air between the camera and each thing takes of its light, and gives:
        by the depth, on the finished picture."""
        import numpy

        pixels = self._pixels(path)[..., :3]
        depth = numpy.where(numpy.rint(numbers[..., 0]) == 0, numpy.inf, numbers[..., 2])
        left = numpy.exp(-environment.fog_density * depth)[..., None]
        color = numpy.array(environment.fog_color)
        shown = numpy.where(color <= 0.0031308, color * 12.92, 1.055 * color ** (1 / 2.4) - 0.055)
        mixed = pixels * left + numpy.clip(shown, 0.0, 1.0) * (1.0 - left)
        _write_png(path, numpy.rint(numpy.clip(mixed, 0.0, 1.0) * 255.0))

    def _pixels(self, path):
        """A picture's values as they are in the file, its first row the top one."""
        import numpy

        image = self.bpy.data.images.load(path, check_existing=False)
        image.colorspace_settings.name = "Non-Color"
        width, height = image.size
        pixels = numpy.empty(width * height * image.channels, "f4")
        image.pixels.foreach_get(pixels)
        pixels = pixels.reshape(height, width, -1)[::-1].copy()
        self.bpy.data.images.remove(image)
        return pixels

    def _exact(self, kind):
        """One picture whose red, green and blue are numbers of what is at the very
        middle of each pixel: with one sample, so that no pixel is a mixture of two
        things, and no light, so that it is exact."""
        scene = self.bpy.context.scene
        layer, world = scene.view_layers[0], scene.world
        layer.material_override = self._mask(kind)
        scene.world = None
        scene.cycles.samples = 1
        scene.cycles.use_denoising = False
        scene.cycles.use_adaptive_sampling = False
        scene.cycles.pixel_filter_type = "BOX"
        scene.cycles.filter_width = 0.01
        scene.render.film_transparent = False
        settings = scene.render.image_settings
        settings.file_format = "OPEN_EXR"
        settings.color_mode = "RGB"
        settings.color_depth = "32"
        try:
            with tempfile.TemporaryDirectory() as scratch:
                scene.render.filepath = os.path.join(scratch, "ids.exr")
                self.bpy.ops.render.render(write_still=True)
                return self._pixels(scene.render.filepath)
        finally:
            layer.material_override = None
            scene.world = world

    def _mask(self, kind):
        """The material that shows, instead of what a thing looks like, its number, the
        number of the element within it and its depth; or its normal."""
        held = self.bpy.data.materials.get(self._masks.get(kind, ""))
        if held is not None:
            return held
        material = self.bpy.data.materials.new("RoadGen Mask " + kind)
        self._masks[kind] = material.name
        material.use_nodes = True
        tree = material.node_tree
        nodes, link = tree.nodes, tree.links.new
        nodes.clear()
        emission = nodes.new("ShaderNodeEmission")
        output = nodes.new("ShaderNodeOutputMaterial")
        link(emission.outputs[0], output.inputs["Surface"])
        if kind == "normal":
            place = nodes.new("ShaderNodeNewGeometry")
            half = nodes.new("ShaderNodeVectorMath")
            half.operation = "MULTIPLY_ADD"
            half.inputs[1].default_value = half.inputs[2].default_value = (0.5, 0.5, 0.5)
            link(place.outputs["Normal"], half.inputs[0])
            link(half.outputs[0], emission.inputs["Color"])
            return material
        thing = nodes.new("ShaderNodeObjectInfo")
        split = nodes.new("ShaderNodeSeparateXYZ")
        element = nodes.new("ShaderNodeAttribute")
        element.attribute_name = _ELEMENT
        view = nodes.new("ShaderNodeCameraData")
        join = nodes.new("ShaderNodeCombineXYZ")
        link(thing.outputs["Color"], split.inputs[0])
        link(split.outputs["X"], join.inputs["X"])
        link(element.outputs["Fac"], join.inputs["Y"])
        link(view.outputs["View Z Depth"], join.inputs["Z"])
        link(join.outputs[0], emission.inputs["Color"])
        return material

    # Keeping it

    def save(self, path):
        """Writes the scene as a `.blend`, its pictures inside it and `open_scene` able to
        take it up again, or as a `.glb`, which has no overlays."""
        bpy = _bpy()
        path = os.path.abspath(os.fspath(path))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if path.lower().endswith(".glb"):
            bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", export_extras=True)
            return path
        text = bpy.data.texts.get(STATE) or bpy.data.texts.new(STATE)
        text.clear()
        text.write(
            json.dumps(
                {
                    "document": self.state.document,
                    "settings": self.manager.settings() if self.manager is not None else None,
                    "registry": self._registry,
                    "next": self._next,
                    "cameras": self.cameras,
                    "materials": self._materials,
                },
                ensure_ascii=False,
            )
        )
        bpy.ops.file.pack_all()
        bpy.ops.wm.save_as_mainfile(filepath=path)
        return path

    def _take_up(self, held):
        self.state = _scene.SceneState(held["document"], {})
        self._registry, self._next = held["registry"], held["next"]
        self.cameras, self._materials = held["cameras"], held["materials"]
        if self.manager is not None:
            self.manager.state = self.state


def _translation(at):
    from mathutils import Matrix

    return Matrix.Translation(at)


def _scaled(camera, scale):
    """A camera with the same view and a smaller, or larger, picture."""
    if scale == 1.0:
        return camera
    out = dict(camera)
    for name in ("width", "height"):
        out[name] = max(1, int(round(camera[name] * scale)))
    if "metres_per_pixel" in camera:
        out["metres_per_pixel"] = camera["metres_per_pixel"] * camera["width"] / out["width"]
        return out
    for side, focal, middle in (("width", "fx", "cx"), ("height", "fy", "cy")):
        by = out[side] / camera[side]
        out[focal] = camera[focal] * by
        # A pixel's middle is at a whole number, and its edge half of one before.
        out[middle] = (camera[middle] + 0.5) * by - 0.5
    return out


def _device(bpy, gpu):
    """`GPU` once one is switched on, when it is asked for; an error if there is none,
    rather than a render that takes all night."""
    if not gpu:
        return "CPU"
    preferences = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "HIP", "METAL", "ONEAPI"):
        try:
            preferences.compute_device_type = kind
        except TypeError:
            continue
        preferences.get_devices()
        devices = [device for device in preferences.devices if device.type == kind]
        for device in preferences.devices:
            device.use = device.type == kind
        if devices:
            return "GPU"
    raise BlenderError("no GPU Cycles can render on")


def _write_png(path, array):
    """An 8-bit PNG of numbers, grey or RGB, which no colour management has been near."""
    height, width = array.shape[:2]
    rows = b"".join(b"\0" + row.tobytes() for row in array.astype("u1"))
    kind = 2 if array.ndim == 3 else 0

    def chunk(name, data):
        check = zlib.crc32(name + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", check)

    with open(path, "wb") as file:
        file.write(
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, kind, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 6))
            + chunk(b"IEND", b"")
        )


def _import(bpy, path):
    """Adds a model's objects to the scene, `z` up, and returns them."""
    if not os.path.exists(path):
        raise BlenderError("no model at %s" % path)
    before = set(bpy.data.objects)
    kind = os.path.splitext(path)[1].lower()
    if kind in (".glb", ".gltf"):
        # Its importer tells every step of its work otherwise.
        told, bpy.app.debug_value = bpy.app.debug_value, bpy.app.debug_value or 1
        try:
            bpy.ops.import_scene.gltf(filepath=path)
        finally:
            bpy.app.debug_value = told
    elif kind == ".obj":
        # As RoadGen reads one: z up already.
        bpy.ops.wm.obj_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    elif kind in (".usd", ".usda", ".usdc", ".usdz"):
        bpy.ops.wm.usd_import(filepath=path)
    elif kind == ".ply":
        bpy.ops.wm.ply_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".stl":
        bpy.ops.wm.stl_import(filepath=path, forward_axis="Y", up_axis="Z")
    elif kind == ".blend":
        with bpy.data.libraries.load(path) as (source, target):
            target.objects = list(source.objects)
        for thing in target.objects:
            if thing is not None and thing.type not in ("CAMERA", "LIGHT"):
                bpy.context.scene.collection.objects.link(thing)
    else:
        raise BlenderError("no reader for %s" % path)
    return [thing for thing in bpy.data.objects if thing not in before and thing.users_collection]


def _export(bpy, path):
    path = os.path.abspath(os.fspath(path))
    if not path.lower().endswith(".glb"):
        raise ValueError("a model is written as .glb, not %s" % path)
    if not any(thing.type == "MESH" for thing in bpy.context.scene.objects):
        raise BlenderError("there is no mesh to write in %s" % path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=path,
        export_format="GLB",
        export_apply=True,
        export_cameras=False,
        export_lights=False,
        export_animations=False,
    )
    return path


def model_asset(function, path, *arguments, **settings):
    """Runs `function(bpy, *arguments, **settings)` in an empty Blender scene and writes
    what it made as the `.glb` at `path`, for `Map.add_asset`: modelling by a program,
    with the whole of Blender — modifiers, booleans, bevels, text — to do it with.

    The function models in the asset's frame: metres, `z` up, foot at the origin, facing
    `+x`. `Map.brief(element)` is what to give it. The scene that was open is gone
    afterwards. Outside Blender, put the function in a file and use

        roadgen.blender.run(["model", "signs.py", "stop_sign", "stop.glb", brief_json])
    """
    bpy = _bpy()
    _clear(bpy)
    function(bpy, *arguments, **settings)
    return _export(bpy, path)


def convert(source, target, blender=None):
    """Turns a model Blender can open — `.blend`, `.fbx`, `.usd`, `.ply`, `.stl`,
    `.obj` — into the `.glb` that `Map.add_asset` takes, in a Blender started for it. The
    pictures go inside it. Returns `target`."""
    run(["convert", os.fspath(source), os.fspath(target)], blender=blender)
    return os.fspath(target)


# ---------------------------------------------------------------------------
# As the script a Blender is started with


def _main(arguments):
    import argparse

    parser = argparse.ArgumentParser(prog="blender.py")
    commands = parser.add_subparsers(dest="command", required=True)
    command = commands.add_parser("render", help="render a scene's folder")
    command.add_argument("scene")
    command.add_argument("cameras", help='JSON: {"cameras": […], "settings": {…}}, or the list')
    command.add_argument("out")
    command.add_argument("--blend", help="keep the scene as this .blend or .glb too")
    command = commands.add_parser("build", help="write a scene's folder as a .blend or .glb")
    command.add_argument("scene")
    command.add_argument("out")
    command = commands.add_parser("convert", help="turn a model into a .glb")
    command.add_argument("source")
    command.add_argument("target")
    command = commands.add_parser("model", help="run a modelling function of a Python file")
    command.add_argument("file")
    command.add_argument("function")
    command.add_argument("target")
    command.add_argument("arguments", nargs="*", help="each JSON, given to it after bpy")
    options = parser.parse_args(arguments)

    if options.command == "render":
        with open(options.cameras, encoding="utf-8") as file:
            asked = json.load(file)
        if isinstance(asked, list):
            asked = {"cameras": asked}
        scene = load(options.scene)
        for camera in asked["cameras"]:
            scene.set_camera(camera["name"], camera=camera)
        scene.render(options.out, **asked.get("settings", {}))
        if options.blend:
            scene.save(options.blend)
    elif options.command == "build":
        load(options.scene).save(options.out)
    elif options.command == "convert":
        bpy = _bpy()
        _clear(bpy)
        _import(bpy, os.path.abspath(options.source))
        _export(bpy, options.target)
    else:
        import runpy

        names = runpy.run_path(options.file)
        if not callable(names.get(options.function)):
            raise SystemExit("%s has no function %s" % (options.file, options.function))
        given = [json.loads(argument) for argument in options.arguments]
        model_asset(names[options.function], options.target, *given)


if __name__ == "__main__":
    _main(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:])
