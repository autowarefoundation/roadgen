"""One model of several things: which part of it is which, in the meshes and in the masks."""

import json
import os
import struct

import pytest

import roadgen
from roadgen.modeling import Model
from roadgen.project import Project
from roadgen.scene import SceneManager

numpy = pytest.importorskip("numpy")


@pytest.fixture
def town(tmp_path):
    """Two signs on one frame, by what they are painted with and by what they are called."""
    town = roadgen.Map(name="town")
    town.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    road = town.add_road(start=(0, 0, 0), end=(100, 0, 0), lanes=lanes, name="main")
    town.add_traffic_sign(road.lane(0), "stop")
    town.add_traffic_sign(road.lane(1), "yield", end="start")
    gantry = Model("gantry")
    boxes = {"First": (-3, -1), "Second": (1, 3), "Frame": (-1, 1)}
    for name, (west, east) in boxes.items():
        gantry.box((west, -1, 0), (east, 1, 2), gantry.material(name))
    gantry.save(tmp_path / "gantry.glb")
    lines, count = [], 0
    for name, (west, east) in boxes.items():
        lines.append("o %s" % name)
        corners = [(x, y, z) for x in (west, east) for y in (-1, 1) for z in (0, 2)]
        lines += ["v %g %g %g" % corner for corner in corners]
        for face in (
            (1, 2, 4, 3),
            (5, 7, 8, 6),
            (1, 5, 6, 2),
            (3, 4, 8, 7),
            (1, 3, 7, 5),
            (2, 6, 8, 4),
        ):
            lines.append("f " + " ".join(str(corner + count) for corner in face))
        count += 8
    (tmp_path / "gantry.obj").write_text("\n".join(lines) + "\n")
    return town


def signs(town):
    return [name for name in town.element_digests() if name.startswith("object/")]


def put(town, kind, file, **more):
    one, two = signs(town)
    parts = {"%s:First" % kind: one, "%s:Second" % kind: two}
    more = {"elements": [one, two], "parts": parts, **more}
    town.add_asset(
        "gantry", file, position=(50, 0, 6), heading=0.0, semantic_class="traffic_sign", **more
    )
    return one, two


@pytest.mark.parametrize("kind, file", [("material", "gantry.glb"), ("node", "gantry.obj")])
def test_a_part_of_a_model_is_of_an_element(town, tmp_path, kind, file):
    one, two = put(town, kind, file)
    [mesh] = town.asset_meshes(["asset/gantry"])
    held = mesh.arrays()
    middles = held["vertices"][held["triangles"]].mean(axis=1)[:, 0] - 50.0
    of = [mesh.elements[at] if at >= 0 else None for at in held["elements"]]
    expected = [one if x < -1 else two if x > 1 else None for x in middles.round(6)]
    on_line = numpy.isclose(abs(middles), 1.0)
    assert [a for a, b in zip(of, on_line) if not b] == [
        a for a, b in zip(expected, on_line) if not b
    ]
    # It is kept, by a file of the map and by a project.
    town.export_proto(str(tmp_path / "town.pb"))
    parts = town.asset("gantry")["parts"]
    assert roadgen.read_proto(str(tmp_path / "town.pb")).asset("gantry")["parts"] == parts
    project = Project(tmp_path / "place", SceneManager(town))
    project.save()
    assert Project.open(tmp_path / "place").map.asset("gantry")["parts"] == parts


def test_what_cannot_be_told_apart_is_not_guessed(town, tmp_path):
    one, two = signs(town)
    with pytest.raises(ValueError, match="material:Third, but"):
        put(town, "material", "gantry.glb", parts={"material:Third": one})
    with pytest.raises(ValueError, match="not a model of"):
        put(town, "material", "gantry.glb", parts={"material:First": "road/main"})
    twins = Model("twins")
    for name in ("Paint", "Paint.001"):
        twins.box((0, 0, 0), (1, 1, 1), twins.material(name))
    twins.save(tmp_path / "twins.glb")
    with pytest.raises(ValueError, match="told apart"):
        put(town, "material", "twins.glb", parts={"material:Paint": one})
    put(town, "material", "gantry.glb")
    with pytest.raises(ValueError, match="material:First"):
        town.update_asset("gantry", file="twins.glb")
    town.update_asset("gantry", file="twins.glb", parts={})
    assert town.asset("gantry")["parts"] == {}


def nested(path):
    """A post with two arms under it, each with a plate that says nothing of itself."""
    triangle = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
    (path.parent / "triangle.bin").write_bytes(triangle)
    nodes = [
        {"name": "Post", "children": [1, 2], "mesh": 0},
        {"name": "Left", "children": [3], "translation": [-4, 0, 0]},
        {"name": "Right", "children": [4], "translation": [4, 0, 0]},
        {"name": "Plate", "mesh": 0},
        {"name": "Plate.001", "mesh": 0},
    ]
    document = {
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": nodes,
        "meshes": [{"name": "m", "primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": 3,
                "type": "VEC3",
                "min": [0, 0, 0],
                "max": [1, 1, 0],
            }
        ],
        "bufferViews": [{"buffer": 0, "byteLength": 36}],
        "buffers": [{"byteLength": 36, "uri": "triangle.bin"}],
    }
    path.write_text(json.dumps(document))


def test_what_is_under_a_node_is_the_nodes(town, tmp_path):
    nested(tmp_path / "post.gltf")
    one, two = signs(town)
    put(town, "node", "post.gltf", parts={"node:Left": one, "node:Right": two})
    [mesh] = town.asset_meshes(["asset/gantry"])
    of = [mesh.elements[at] if at >= 0 else None for at in mesh.arrays()["elements"]]
    assert of == [None, one, two]
    # So it is in what is made of it for far away.
    for data in roadgen._roadgen._model_levels(str(tmp_path / "post.gltf"), True).values():
        (tmp_path / "level.glb").write_bytes(data)
        town.update_asset("gantry", file="level.glb")
        [mesh] = town.asset_meshes(["asset/gantry"])
        assert [mesh.elements[a] if a >= 0 else None for a in mesh.arrays()["elements"]] == of


@pytest.mark.parametrize(
    "kind, file", [("material", "gantry.glb"), ("node", "gantry.obj"), ("node", "post.gltf")]
)
def test_the_mask_has_the_element_of_each_part_in_blender(town, tmp_path, kind, file):
    bpy = pytest.importorskip("bpy")
    from roadgen import blender

    nested(tmp_path / "post.gltf")
    names = {"parts": dict(zip(("node:Left", "node:Right"), signs(town)))}
    one, two = put(town, kind, file, **(names if file == "post.gltf" else {}))
    blender._clear(bpy)
    # Names that are there already are given a number.
    for name in ("First", "Second", "Left", "Right"):
        bpy.data.materials.new(name).use_fake_user = True
        bpy.data.objects.new(name, None).use_fake_user = True
    scene = blender.import_map(SceneManager(town), clear=False)
    camera = blender.bev_camera("down", (50, 0, 8), (12, 4), 0.1, height=2.0)
    if file == "post.gltf":  # which stands upright
        camera = roadgen.frames.Camera(
            "down", 120, 40, 100, pose=roadgen.frames.Transform.looking_at((50, -10, 7), (50, 0, 7))
        )
    passes = ("element", "instance", "semantic")

    def seen(name):
        done = scene.render(tmp_path / name, [camera], passes=passes)
        element = numpy.load(tmp_path / name / "down_element.npy")
        instance = numpy.load(tmp_path / name / "down_instance.npy")
        number = scene.numbers.objects["asset/gantry"]["number"]
        columns = numpy.nonzero(instance == number)
        found = {}
        for value in numpy.unique(element[columns]):
            places = columns[1][element[columns] == value]
            found[done["elements"][value - 1] if value else None] = places.mean()
        return found

    found = seen("a")
    assert set(found) == {one, two, None}
    assert found[one] < found[None] < found[two]
    # The other way round is another scene, and so is none of it.
    parts = town.asset("gantry")["parts"]
    town.update_asset("gantry", parts=dict(zip(parts, (two, one))))
    assert scene.update().counts() == {"REPLACE_ASSET": 1}
    found = seen("b")
    assert found[two] < found[None] < found[one]
    town.update_asset("gantry", parts={})
    scene.update()
    assert set(seen("c")) == {None}
    assert os.path.exists(tmp_path / "c" / "renders.json")
