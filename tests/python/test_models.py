"""Models in several files, and what is said of where one came from."""

import json
import os
import shutil
import struct

import pytest

import roadgen
from roadgen.project import Project
from roadgen.scene import SceneManager

# Two PNGs of one pixel, of other colours.
RED, BLUE = (
    bytes.fromhex(
        "89504e470d0a1a0a0000000d4948445200000001000000010802000000907753de0000000c4944415478da63"
        + data
    )
    for data in (
        "f8cfc0000003010100c9fe92ef0000000049454e44ae426082",
        "6060f80f0001040100 5fe5c34b0000000049454e44ae426082".replace(" ", ""),
    )
)


def write_obj(folder, picture="textures/wall one.png"):
    """`model/wall.obj`, its colours in a folder of theirs, and their picture beside."""
    model = folder / "model"
    (model / "colours" / "textures").mkdir(parents=True)
    (model / "wall.obj").write_text(
        "mtllib colours/wall.mtl\nusemtl Wall\n"
        "v 0 0 0\nv 1 0 0\nv 1 0 1\nvt 0 0\nvt 1 0\nvt 1 1\nf 1/1 2/2 3/3\n"
    )
    (model / "colours" / "wall.mtl").write_text(
        "newmtl Wall\nKd 1 1 1\nmap_Kd -s 1 1 1 %s\nmap_Bump missing.png\n" % picture
    )
    (model / "colours" / "textures" / "wall one.png").write_bytes(RED)
    return model / "wall.obj"


def write_gltf(folder):
    """`model/gltf/wall.gltf`, with its vertices beside it and its picture one up."""
    model = folder / "model"
    (model / "gltf").mkdir(parents=True)
    corners = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 1, 1, 0)
    (model / "gltf" / "wall.bin").write_bytes(corners)
    (model / "wall one.png").write_bytes(RED)
    accessor = {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}
    document = {
        "asset": {"version": "2.0"},
        "buffers": [{"uri": "wall.bin", "byteLength": 36}],
        "bufferViews": [{"buffer": 0, "byteLength": 36}],
        "accessors": [{**accessor, "min": [0, 0, 0], "max": [1, 1, 0]}],
        "images": [{"uri": "../wall%20one.png"}],
        "textures": [{"source": 0}],
        "materials": [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "material": 0}]}],
        "nodes": [{"mesh": 0}],
        "scenes": [{"nodes": [0]}],
        "scene": 0,
    }
    (model / "gltf" / "wall.gltf").write_text(json.dumps(document))
    return model / "gltf" / "wall.gltf"


WRITERS = [write_obj, write_gltf]
PICTURE = {write_obj: "colours/textures/wall one.png", write_gltf: "wall one.png"}


@pytest.fixture
def town():
    m = roadgen.Map(name="town")
    m.add_road(start=(0, 0, 0), end=(50, 0, 0), lanes=[roadgen.Lane(3.5, "forward")], name="r")
    return m


def test_a_model_is_all_the_files_it_names(tmp_path):
    files = roadgen.model_files(str(write_obj(tmp_path)))
    assert [(held["name"], held["there"]) for held in files] == [
        ("wall.obj", True),
        ("colours/missing.png", False),
        ("colours/textures/wall one.png", True),
        ("colours/wall.mtl", True),
    ]
    files = roadgen.model_files(str(write_gltf(tmp_path / "other")))
    assert [held["name"] for held in files] == ["wall.gltf", "../wall one.png", "wall.bin"]
    assert all(held["there"] for held in files)


@pytest.mark.parametrize("write", WRITERS)
def test_a_picture_written_again_is_another_model(town, tmp_path, write):
    file = write(tmp_path)
    town.add_asset("wall", str(file), position=(5, 5, 0))
    manager = SceneManager(town)
    manager.update()
    before = town.asset("wall")["sha256"]
    assert manager.state.objects["asset/wall"]["asset"]["sha256"] == before
    picture = tmp_path / "model" / PICTURE[write]
    picture.write_bytes(BLUE)
    os.utime(picture, ns=(1, 1))  # however fast it was
    with pytest.raises(ValueError, match="a file it names"):
        town.asset_states()
    town.update_asset("wall", file=str(file))
    assert town.asset("wall")["sha256"] != before
    assert manager.update().counts() == {"REPLACE_ASSET": 1}
    assert town.asset_meshes()[0].material_images() == [BLUE]


@pytest.mark.parametrize("write", WRITERS)
def test_a_map_that_knew_the_file_alone_is_read(town, tmp_path, write):
    """What was stated before a model was all of its files."""
    import hashlib

    file = write(tmp_path)
    town.add_asset("wall", str(file), position=(5, 5, 0))
    alone = hashlib.sha256(file.read_bytes()).hexdigest()
    old = town.construction().replace(town.asset("wall")["sha256"], alone)
    again = roadgen.read_construction(old)
    assert again.asset("wall")["sha256"] == alone
    assert again.asset_states()[0]["sha256"] == town.asset("wall")["sha256"]


@pytest.mark.parametrize("write", WRITERS)
def test_a_project_has_every_file_of_a_model_and_can_be_moved(town, tmp_path, write):
    file = write(tmp_path / "there")
    town.add_asset("wall", str(file), position=(5, 5, 0), collision=str(file))
    project = Project(tmp_path / "place", SceneManager(town))
    first = project.commit().id
    # Again, it is the one that is there.
    project.save()
    assert len(os.listdir(tmp_path / "place" / "assets")) == 1
    shutil.rmtree(tmp_path / "there")
    shutil.move(tmp_path / "place", tmp_path / "elsewhere")
    project = Project.open(tmp_path / "elsewhere")
    assert project.map.asset_meshes()[0].material_images() == [RED]
    uri = project.map.asset("wall")["uri"]
    assert not os.path.isabs(uri) and project.map.asset("wall")["collision"] == uri

    # One picture changed, and had back.
    picture = next((tmp_path / "elsewhere" / "assets").rglob("wall one.png"))
    picture.write_bytes(BLUE)
    os.utime(picture, ns=(1, 1))
    project.map.update_asset("wall", file=uri)
    second = project.checkpoint()
    assert set(project.diff(first, second)["scene"].counts()) == {"REPLACE_ASSET"}
    project.restore(first)
    assert picture.read_bytes() == RED
    assert project.map.asset_meshes()[0].material_images() == [RED]


def test_a_picture_named_by_its_place_on_this_machine_is_brought_too(town, tmp_path):
    away = tmp_path / "library" / "paint.png"
    away.parent.mkdir()
    away.write_bytes(BLUE)
    file = write_obj(tmp_path / "there", picture=str(away))
    town.add_asset("wall", str(file), position=(5, 5, 0))
    project = Project(tmp_path / "place", SceneManager(town))
    project.save()
    shutil.rmtree(away.parent)
    shutil.rmtree(tmp_path / "there")
    project = Project.open(tmp_path / "place")
    assert project.map.asset_meshes()[0].material_images() == [BLUE]
    files = roadgen.model_files(project.path(project.map.asset("wall")["uri"]))
    assert str(tmp_path / "library") not in json.dumps([held["name"] for held in files])


def test_a_library_from_elsewhere_is_brought_with_its_pictures(town, tmp_path):
    file = write_obj(tmp_path / "there")
    library = tmp_path / "library"
    shutil.move(tmp_path / "there" / "model" / "colours", library)
    text = file.read_text().replace("colours/wall.mtl", str(library / "wall.mtl"))
    file.write_text(text)
    town.add_asset("wall", str(file), position=(5, 5, 0))
    Project(tmp_path / "place", SceneManager(town)).save()
    shutil.rmtree(library)
    project = Project.open(tmp_path / "place")
    assert project.map.asset_meshes()[0].material_images() == [RED]


def test_where_a_model_came_from_is_kept(town, tmp_path):
    file = write_obj(tmp_path)
    said = dict(
        version="3", method="photogrammetry", source="survey 7", observations=["front@12.5"]
    )
    town.add_asset("wall", str(file), position=(5, 5, 0), **said)
    town.export_proto(str(tmp_path / "map.pb"))
    maps = [
        town,
        roadgen.read_construction(town.construction()),
        roadgen.read_proto(str(tmp_path / "map.pb")),
    ]
    for each in maps:
        assert {key: each.asset("wall")[key] for key in said} == said
    town.update_asset("wall", version="4", source="")
    now = town.asset("wall")
    assert (now["version"], now["method"], now["source"]) == ("4", "photogrammetry", None)


def test_what_is_in_a_model_can_be_asked(town, tmp_path):
    town.add_asset("wall", str(write_obj(tmp_path)), position=(5, 5, 0))
    model = town.asset_model("wall")
    assert model["triangles"] == 1 and model["bounds"] == ((0, 0, 0), (1, 0, 1))
    assert model["materials"] == [
        {"name": "Wall", "color": (1, 1, 1), "roughness": 0.8, "picture": True}
    ]
    assert [held["name"] for held in model["files"]][0] == "wall.obj"
