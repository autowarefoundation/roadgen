"""What CARLA is given of the models on a map besides the mesh that is drawn, and what
the script that places them asks of Unreal: run here against a stand-in for it."""

import json
import math
import pathlib
import re
import runpy
import sys

import pytest
from fake_unreal import Mesh, editor

import roadgen
from roadgen import furniture
from roadgen.environment import Environment
from roadgen.modeling import Model, attach
from roadgen.scene import SceneManager

SCRIPT = pathlib.Path(furniture.__file__).with_name("_unreal_furniture.py")
PARENT = "/Game/Carla/Static/TrafficLight/00_GenericComponents/M_TrafficLights"


def solids(count=1):
    model = Model("solids")
    for k in range(count):
        model.box((3 * k, 0, 0), (3 * k + 2, 2, 3), model.material("Any"))
    return model


@pytest.fixture
def town(tmp_path):
    town = roadgen.Map(name="town")
    town.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    road = town.add_road(start=(0, 0, 0), end=(100, 0, 0), lanes=lanes, name="main")
    town.add_traffic_light(road.lane(0))
    return town


def light_of(town):
    [light] = [name for name in town.element_digests() if name.startswith("object/")]
    return light


def export(town, tmp_path, **settings):
    report = town.export_carla(str(tmp_path / "Import"), name="T", **settings)
    return report, json.loads(pathlib.Path(report["furniture"]).read_text())


def meshes_of(report):
    """Every mesh of the package's props, by the path it is imported to, with its slots."""
    descriptor = json.loads(pathlib.Path(report["descriptor"]).read_text())
    found = {}
    for prop in descriptor["props"]:
        text = (pathlib.Path(report["descriptor"]).parent / prop["source"]).read_text()
        models = dict(re.findall(r'\tModel: (\d+), "Model::([^"]+)"', text))
        paints = dict(re.findall(r'\tMaterial: (\d+), "Material::([^"]+)"', text))
        for number, name in models.items():
            its = re.findall(r'C: "OO",(\d+),%s\n' % number, text)
            slots = [paints[held] for held in its if held in paints]
            found["%s/%s/%s_%s" % (prop["tag"], prop["name"], prop["name"], name)] = slots
    return found


def place(report, manifest, monkeypatch, level=()):
    """Runs the script as the editor does, with the package imported, the map's meshes of
    the `level` standing in it, by their names with their slots."""
    slots = meshes_of(report)
    entries = manifest["lights"] + manifest["signs"] + manifest.get("assets", [])
    paths = [entry["asset"] for entry in entries]
    paths += [entry["lamps_asset"] for entry in entries if "lamps_asset" in entry]
    paths += [level for entry in entries for level in entry.get("levels", [])]
    held = {PARENT: [], **{path: slots[path.split("/Static/")[1]] for path in paths}}
    unreal = editor(held)
    for name, own in dict(level).items():
        actor = unreal.EditorActorSubsystem.spawn_actor_from_class(unreal.StaticMeshActor, None)
        mesh = Mesh("T_" + name, own)
        actor.get_component_by_class(unreal.StaticMeshComponent).set_static_mesh(mesh)
    monkeypatch.setitem(sys.modules, "unreal", unreal)
    monkeypatch.setenv("ROADGEN_LEVEL", "/Game/P/Maps/T/T")
    monkeypatch.setenv("ROADGEN_PACKAGE", "P")
    monkeypatch.setenv("ROADGEN_MAP", "T")
    monkeypatch.setenv("ROADGEN_FURNITURE", str(report["furniture"]))
    runpy.run_path(str(SCRIPT))
    return unreal


def test_a_collision_model_is_solids_beside_the_mesh_that_is_drawn(town, tmp_path, monkeypatch):
    solids(2).save(tmp_path / "solids.glb")
    kiosk = attach(town, "kiosk", solids(), position=(50, -9, 0), collision="solids.glb")
    assert kiosk
    report, manifest = export(town, tmp_path)
    [entry] = manifest["assets"]
    assert entry["solids"]
    names = [name for name in meshes_of(report) if "_UCX_" in name]
    assert [name.rsplit("_UCX_")[1] for name in names] == [
        entry["name"] + "_%02d" % k for k in (0, 1)
    ]
    unreal = place(report, manifest, monkeypatch)
    body = unreal.held[entry["asset"]].settings["body_setup"]
    assert body.settings["collision_trace_flag"] == "CTF_USE_SIMPLE_AND_COMPLEX"
    # What is no solid is not made one.
    ring = Model("ring")
    ring.cylinder((0, 0, 0), 1.0, 1.0, ring.material("Any"), segments=300)
    ring.save(tmp_path / "ring.glb")
    town.update_asset("kiosk", collision="ring.glb")
    [notice] = [held for held in town.carla_notices() if held["code"] == "collision-as-drawn"]
    assert (notice["about"], notice["severity"]) == ("asset/kiosk", "warning")
    assert "solids" not in export(town, tmp_path)[1]["assets"][0]
    assert {held["message"] for held in town.carla_notices()} == set(town.carla_warnings())


def test_the_levels_of_a_model_are_the_meshes_it_is_drawn_as_farther_off(
    town, tmp_path, monkeypatch
):
    ball = Model("ball")
    paint = ball.material("Paint")
    for k in range(20):
        ball.cylinder((k, 0, 0), 0.4, 1.0, paint, segments=24)
    attach(town, "ball", ball, position=(50, -9, 0))
    _, manifest = export(town, tmp_path)
    assert "levels" not in manifest["assets"][0]
    report, manifest = export(town, tmp_path, levels=True)
    [entry] = manifest["assets"]
    assert len(entry["levels"]) == 3
    # They are drawn in the model's own materials, of which there are no more.
    assert len(manifest["materials"]) == 1
    unreal = place(report, manifest, monkeypatch)
    mesh = unreal.held[entry["asset"]]
    assert [mesh.levels[k].name for k in (1, 2, 3)] == [
        p.rsplit("/", 1)[1] for p in entry["levels"]
    ]
    # Its own, when it has them.
    solids().save(tmp_path / "far.glb")
    town.update_asset("ball", levels={"low": "far.glb"})
    report, manifest = export(town, tmp_path, levels=True)
    assert len(manifest["assets"][0]["levels"]) == 1


def test_a_material_is_all_that_the_model_says_of_it(town, tmp_path, monkeypatch):
    pictures = {name: b"\x89PNG\r\n\x1a\n" + name.encode() for name in "abcd"}
    glass(tmp_path / "glass.gltf", pictures)
    town.add_asset("glass", "glass.gltf", position=(50, -9, 0), elements=[], heading=0.0)
    report, manifest = export(town, tmp_path)
    [entry] = manifest["materials"]
    assert entry["metallic"] == pytest.approx(0.25) and entry["roughness"] == pytest.approx(0.5)
    assert entry["emission"] == pytest.approx([3.0, 0.0, 0.0])
    unreal = place(report, manifest, monkeypatch)
    [asset] = manifest["assets"]
    material = unreal.held[asset["asset"]].materials[entry["name"]]
    assert material.settings["blend_mode"] == "BLEND_MASKED" and material.settings["two_sided"]
    wired = material.wired
    assert set(wired) == {
        "MP_BASE_COLOR", "MP_ROUGHNESS", "MP_METALLIC", "MP_EMISSIVE_COLOR", "MP_OPACITY_MASK",
        "MP_NORMAL",
    }  # fmt: skip
    rough, metal = (wired[name][0].wired["A"] for name in ("MP_ROUGHNESS", "MP_METALLIC"))
    assert (rough[1], metal[1]) == ("G", "B") and rough[0] is metal[0]
    assert rough[0].settings["texture"].settings["data"] == pictures["c"]
    assert not rough[0].settings["texture"].settings["srgb"]
    normal = wired["MP_NORMAL"][0].settings["texture"]
    assert normal.settings["flip_green_channel"] and normal.settings["data"] == pictures["b"]


def glass(path, pictures):
    """A triangle of a surface that has everything to it."""
    import base64
    import struct

    def uri(data, kind):
        return "data:%s;base64,%s" % (kind, base64.b64encode(data).decode())

    corners = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
    surface = {
        "baseColorFactor": [0.5, 0.6, 0.7, 0.8],
        "metallicFactor": 0.25,
        "roughnessFactor": 0.5,
        "baseColorTexture": {"index": 0},
        "metallicRoughnessTexture": {"index": 2},
    }
    document = {
        "asset": {"version": "2.0"},
        "extensionsUsed": ["KHR_materials_emissive_strength"],
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "material": 0}]}],
        "materials": [
            {
                "name": "Glass",
                "pbrMetallicRoughness": surface,
                "normalTexture": {"index": 1},
                "emissiveTexture": {"index": 3},
                "emissiveFactor": [1.0, 0.0, 0.0],
                "extensions": {"KHR_materials_emissive_strength": {"emissiveStrength": 3.0}},
                "alphaMode": "MASK",
                "doubleSided": True,
            }
        ],
        "textures": [{"source": k} for k in range(4)],
        "images": [
            {"uri": uri(data, "image/png"), "mimeType": "image/png"} for data in pictures.values()
        ],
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
        "buffers": [{"byteLength": 36, "uri": uri(corners, "application/octet-stream")}],
    }
    path.write_text(json.dumps(document))


def test_a_light_that_is_modelled_is_still_switched(town, tmp_path, monkeypatch):
    light = light_of(town)
    lit = Model("light")
    lit.cylinder((0, 0, 0), 0.05, 5.0, lit.material("Steel"), segments=100)
    for k, name in enumerate(("lamp_red", "lamp_amber", "lamp_green")):
        lit.box((0.1, k, 4), (0.2, k + 0.3, 4.3), lit.material(name))
    attach(town, "light", lit, elements=[light], position=(90, -6, 0))
    report, manifest = export(town, tmp_path, levels=True)
    [entry] = manifest["lights"]
    unreal = place(report, manifest, monkeypatch)
    # Its lamps are in CARLA's own material, by the parameters CARLA drives, and at the
    # signal: that is the actor it takes for the light.
    lamps = unreal.held[entry["lamps_asset"]].materials
    assert set(lamps) == set(manifest["lamps"].values())
    for word, slot in manifest["lamps"].items():
        assert lamps[slot].parent is unreal.held[PARENT]
        assert "Emissive Color" in lamps[slot].settings, word
    # And their slots are called as the Traffic Light Tool calls its lamps, which is how a
    # CARLA that drives only those finds them; the names they came in under are kept.
    slots = unreal.held[entry["lamps_asset"]].settings["static_materials"]
    worn = [slot for slot in slots if slot.settings["material_interface"] is not None]
    names = [str(slot.settings["material_slot_name"]) for slot in worn]
    assert names == ["led_0", "led_1", "led_2"]
    assert {slot.settings["imported_material_slot_name"] for slot in worn} == set(
        manifest["lamps"].values()
    )
    actors = {actor.label: actor for actor in unreal.actors}
    lamp = actors[entry["name"] + "_Lamps"]
    assert (lamp.location.x, lamp.location.y) == (9000.0, 600.0)
    # CARLA finds the light by a tag of the name its map logic gives it, before the label,
    # which is the post's: the lamps carry it, and the post does not.
    logic = json.loads((tmp_path / "Import" / "T" / "map_logic.carla").read_text())
    [named] = logic["TrafficLights"]
    assert named["ActorName"] == entry["name"]
    assert entry["name"] in lamp.tags
    assert entry["name"] not in actors[entry["name"]].tags
    # The post from farther off has no lamps on it: they are there from anywhere.
    assert entry["levels"]
    text = next((tmp_path / "Import" / "T").glob("*TrafficLights.fbx")).read_text()
    for path in entry["levels"]:
        name = path.split("T_TrafficLights_")[-1]
        shape = text.split('"Geometry::%s"' % name)[1].split("LayerElementMaterial: 0")[1]
        slots = re.search(r"Materials: \*\d+ \{\s*a: ([\d,\s]+)", shape).group(1)
        assert {int(slot) for slot in slots.split(",")} == {0}
    tags = actors[entry["name"]].tags
    assert {"roadgen.element=%s" % light, "roadgen.asset=asset/light"} <= set(tags)
    logic = json.loads(pathlib.Path(report["map_logic"]).read_text())
    assert [held["ActorName"] for held in logic["TrafficLights"]] == [entry["name"]]


def test_an_actor_says_what_it_is_of(town, tmp_path, monkeypatch):
    attach(town, "kiosk", solids(), elements=["road/main"], position=(50, -9, 0), mode="add")
    report, manifest = export(town, tmp_path)
    unreal = place(report, manifest, monkeypatch)
    [tags] = [actor.tags for actor in unreal.actors if "roadgen.asset=asset/kiosk" in actor.tags]
    assert "roadgen.element=road/main" in tags
    # Run again, it takes down what it placed and no more is there than before.
    count = len(unreal.actors)
    runpy.run_path(str(SCRIPT))
    assert len(unreal.actors) == count


# What the scene wears and stands under


def png(path):
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + path.name.encode())
    return path


def shape_of(report, name):
    """The corners and the UVs of a mesh of the package, from its file."""
    numpy = pytest.importorskip("numpy")
    for file in pathlib.Path(report["fbx"]).parent.glob("*.fbx"):
        _, found, rest = file.read_text().partition('"Geometry::%s"' % name)
        if found:
            break
    out = {}
    for word, width in (("Vertices", 3), ("PolygonVertexIndex", 3), ("UV", 2)):
        numbers = re.search(r"%s: \*\d+ \{\s*a: ([^}]+)\}" % word, rest).group(1)
        out[word] = numpy.array(numbers.replace("\n", " ").split(","), float).reshape(-1, width)
    corners = out["PolygonVertexIndex"].astype(int)
    corners[:, 2] = ~corners[:, 2]
    return out["Vertices"], out["UV"], corners


def test_an_overlay_is_a_thin_mesh_on_what_it_is_laid_on(town, tmp_path, monkeypatch):
    numpy = pytest.importorskip("numpy")
    held = SceneManager(town)
    held.set_overlay(
        "stain", png(tmp_path / "stain.png"), position=(50, 0), size=(4, 2), classes=["road"],
        roughness=0.2, opacity=0.5,
    )  # fmt: skip
    report = held.export_carla(tmp_path / "Import", name="T")
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    [entry] = manifest["assets"]
    assert entry["picture"] and entry["id"] == "overlay/stain"
    vertices, uvs, triangles = shape_of(report, entry["name"])
    # It covers its outline and no more, a little over the road.
    a, b, c = (vertices[triangles[:, k]] for k in range(3))
    area = numpy.linalg.norm(numpy.cross(b - a, c - a), axis=1).sum() / 2
    # The heading is east, so the four metres across are north to south.
    assert area == pytest.approx(8.0, rel=0.01)
    assert abs(vertices[:, 0]).max() == pytest.approx(1.0)
    assert abs(vertices[:, 1]).max() == pytest.approx(2.0)
    # The top of the picture is to the east, and its right to the south.
    assert uvs[:, 1] == pytest.approx(vertices[:, 0] / 2 + 0.5, abs=1e-6)
    assert uvs[:, 0] == pytest.approx(-vertices[:, 1] / 4 + 0.5, abs=1e-6)
    ground = {mesh.semantic_class: mesh for mesh in town.meshes()}["road"].arrays()["vertices"]
    assert vertices[:, 2] == pytest.approx(ground[:, 2].max() + 0.004, abs=1e-6)
    unreal = place(report, manifest, monkeypatch)
    [actor] = [actor for actor in unreal.actors if actor.label == entry["name"]]
    [component] = [part for part in actor.parts if "static_mesh" in part.settings]
    assert component.settings["collision_enabled"] == "NO_COLLISION"
    [material] = unreal.held[entry["asset"]].materials.values()
    assert material.settings["blend_mode"] == "BLEND_TRANSLUCENT"
    share, output = material.wired["MP_OPACITY"][0].wired["A"]
    assert output == "A" and share.settings["texture"].settings["data"].endswith(b"stain.png")
    assert material.wired["MP_ROUGHNESS"][0].settings["r"] == 0.2


def test_a_look_is_on_the_surface_in_the_level(town, tmp_path, monkeypatch):
    attach(town, "kiosk", solids(), position=(50, -9, 0))
    held = SceneManager(town)
    held.set_look("road", image=png(tmp_path / "gravel.png"), uv_scale=2.0, roughness=0.9)
    held.set_look("asset/kiosk", color=(1.0, 0.0, 0.0))
    held.set_look("road/main", color=(0.0, 0.0, 1.0))
    held.set_look("road/none", color=(0.0, 0.0, 1.0))
    report = held.export_carla(tmp_path / "Import", name="T")
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    level = {mesh.name: mesh.materials for mesh in town.meshes(name="T")}
    unreal = place(report, manifest, monkeypatch, level)
    worn = {}
    for actor in unreal.actors:
        for part in actor.get_components_by_class(unreal.StaticMeshComponent):
            worn[part.settings["static_mesh"].name[2:]] = part.settings.get("materials", {})
    roads = [name for name in level if "Road_Road" in name or name in manifest["looks"]]
    [gravel] = {worn[name][0] for name in level if worn[name]}
    assert roads and gravel.wired["MP_ROUGHNESS"][0].settings["r"] == 0.9
    sample = gravel.wired["MP_BASE_COLOR"][0].wired["A"][0]
    assert sample.wired["UVs"][0].settings["u_tiling"] == 0.5
    [entry] = manifest["assets"]
    [red] = unreal.held[entry["asset"]].materials.values()
    assert red.wired["MP_BASE_COLOR"][0].settings["constant"][:3] == (1.0, 0.0, 0.0)
    codes = {(notice["code"], notice["about"]) for notice in report["notices"]}
    assert ("look-of-a-part", "road/none") in codes


def test_the_environment_is_the_daylight_of_the_level(town, tmp_path, monkeypatch):
    held = SceneManager(town)
    sky = tmp_path / "field.hdr"
    sky.write_bytes(b"#?RADIANCE\n")
    held.environment = Environment(
        skybox=sky, sun_azimuth_deg=90.0, sun_elevation_deg=30.0, fog_density=0.01, exposure=1.0
    )
    report = held.export_carla(tmp_path / "Import", name="T")
    unreal = editor({"/Engine/BasicShapes/Sphere": []})
    monkeypatch.setitem(sys.modules, "unreal", unreal)
    monkeypatch.setenv("ROADGEN_LEVEL", "/Game/P/Maps/T/T")
    monkeypatch.setenv("ROADGEN_PACKAGE", "P")
    monkeypatch.setenv("ROADGEN_ENVIRONMENT", report["sky"])
    for _ in range(2):
        runpy.run_path(str(SCRIPT.with_name("_unreal_sky.py")))
    kinds = [actor.kind.__name__ for actor in unreal.actors]
    assert sorted(set(kinds)) == sorted(kinds)
    actors = {actor.kind.__name__: actor for actor in unreal.actors}
    # A sun in the east shines to the west, which is a yaw of 180, and down.
    assert actors["DirectionalLight"].settings["actor_rotation"] == (0.0, -30.0, 180.0)
    light = actors["SkyLight"].get_component_by_class(unreal.SkyLightComponent).settings
    assert light["source_type"] == "SLS_SPECIFIED_CUBEMAP"
    assert light["cubemap"].settings["data"] == sky.read_bytes()
    assert actors["PostProcessVolume"].settings["settings"].settings["auto_exposure_bias"] == 1.0
    haze = actors["ExponentialHeightFog"]
    haze = haze.get_component_by_class(unreal.ExponentialHeightFogComponent).settings
    assert 2 ** (-haze["fog_density"] / 10) == pytest.approx(math.exp(-0.01))
    # The light may be of another picture than what is seen.
    other = tmp_path / "noon.hdr"
    other.write_bytes(b"#?RADIANCE noon\n")
    held.environment = held.environment.replace(hdri=other, hdri_rotation_deg=20.0, fog="volume")
    monkeypatch.setenv(
        "ROADGEN_ENVIRONMENT", held.export_carla(tmp_path / "Import", name="T")["sky"]
    )
    runpy.run_path(str(SCRIPT.with_name("_unreal_sky.py")))
    actors = {actor.kind.__name__: actor for actor in unreal.actors}
    light = actors["SkyLight"].get_component_by_class(unreal.SkyLightComponent).settings
    assert light["cubemap"].settings["data"] == other.read_bytes()
    assert light["source_cubemap_angle"] == 20.0 and "StaticMeshActor" in actors
    haze = actors["ExponentialHeightFog"]
    haze = haze.get_component_by_class(unreal.ExponentialHeightFogComponent).settings
    assert haze["enable_volumetric_fog"]
    # And with it gone, what was its own is gone from the level.
    monkeypatch.setenv("ROADGEN_ENVIRONMENT", "")
    runpy.run_path(str(SCRIPT.with_name("_unreal_sky.py")))
    left = {actor.kind.__name__: actor for actor in unreal.actors}
    assert "StaticMeshActor" not in left and len(left) == len(unreal.actors) == 5
    assert left["ExponentialHeightFog"] is not actors["ExponentialHeightFog"]
    # A sky that Unreal cannot make is said, and none is left from before.
    held.environment = Environment.preset("sunset")
    report = held.export_carla(tmp_path / "Import", name="T")
    assert json.loads(pathlib.Path(report["sky"]).read_text())["skybox"] is None
    assert "sky-drawn-by-unreal" in {notice["code"] for notice in report["notices"]}
    held.environment = Environment.preset("clear")
    assert "sky" not in held.export_carla(tmp_path / "Import", name="T")
    assert not (tmp_path / "Import" / "T" / "sky.manifest").exists()


def test_overlays_are_over_those_they_are_on_and_share_what_they_are_made_of(town, tmp_path):
    held = SceneManager(town, environment="night")
    crack = {"size": (2, 2), "classes": ["road"], "image": png(tmp_path / "crack.png")}
    for k in range(30):
        held.set_overlay("apart-%02d" % k, position=(10 + 2.5 * k, 0), **crack)
    held.set_overlay("upon", position=(10.5, 0), **crack)
    held.set_overlay(
        "glow", position=(90, 0), size=(2, 2), classes=["road"],
        emission_image=png(tmp_path / "glow.png"),
    )  # fmt: skip
    report = held.export_carla(tmp_path / "Import", name="T", sky=False)
    assert "sky" not in report
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    height = {}
    for entry in manifest["assets"]:
        vertices, _, _ = shape_of(report, entry["name"])
        height[entry["id"][len("overlay/") :]] = vertices[:, 2].max()
    assert height["apart-29"] == pytest.approx(height["apart-00"], abs=1e-6)
    assert height["upon"] == pytest.approx(height["apart-00"] + 0.001, abs=1e-6)
    crack, glow = manifest["materials"]
    assert crack["blend"] == "blend" and glow["blend"] == "add"
    assert glow["cover"] == glow["light"] + "#a" and glow["color"] == [0.0, 0.0, 0.0]
