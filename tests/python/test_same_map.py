"""That a map is one thing wherever it is drawn: the files CARLA is given are read back here
and held against the scene that Blender is given, corner by corner."""

import json
import pathlib
import re
import struct
import zlib

import numpy
import pytest

import roadgen
from roadgen.environment import Environment
from roadgen.modeling import Model, attach
from roadgen.scene import SceneManager

LIGHT = "object/trafficlight/west_0/end"
SIGN = "object/trafficsign/west_0/end/stop"
# An FBX has six decimals of a metre, and a prop two such numbers added up.
NEAR = 2e-6


def box(size=1.0, height=2.0):
    model = Model("box")
    model.box((-size, -size, 0), (size, size, height), model.material("Paint", "#a04020"))
    return model


@pytest.fixture
def town(tmp_path):
    """Some of everything that a map is drawn with."""
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    lanes = [
        roadgen.Lane(3.5, "forward"),
        roadgen.Lane(2.0, "forward", type_="sidewalk"),
        roadgen.Lane(3.5, "backward", left_marking="broken", marking_color="yellow"),
        roadgen.Lane(2.0, "backward", type_="sidewalk"),
    ]
    ends = {
        "west": ((-200, 0, 0), (-14, 0, 0)),
        "east": ((14, 0, 0), (200, 0, 3)),
        "north": ((0, 14, 0), (0, 150, 2)),
    }
    streets = {
        name: m.add_road(start=start, end=end, lanes=lanes, name=name)
        for name, (start, end) in ends.items()
    }
    crossing = m.add_junction("crossing")
    m.connect(streets["west"], streets["east"], junction=crossing)
    m.connect(streets["west"], streets["north"], junction=crossing)
    light = m.add_traffic_light(streets["west"].lane(0))
    line = m.add_stop_line(streets["west"].lane(0))
    m.add_traffic_light_rule([light], [streets["west"].lane(0)], line)
    m.add_traffic_sign(streets["west"].lane(0), "stop")
    m.add_traffic_sign(streets["east"].lane(0), "yield")
    m.add_crosswalk(streets["east"], 0.3)
    m.add_surface_feature(streets["west"], "pothole", 60, 1.0, offset=-1.5, width=1.0)
    m.generate_buildings()
    return m


def with_models(m):
    """The town with a model on the ground, which is cut for it, one bent to it, and those that
    are there instead of something, of all of it or of a part."""
    hole = roadgen.Attachment("foundation", width=0.5, cut=True)
    attach(m, "kiosk", box(), position=(-60, -20, 0), attachment=hole, semantic_class="building")
    bent = roadgen.Attachment("project_to_surface")
    attach(m, "deck", box(3.0, 0.2), position=(100, -30, 0), attachment=bent)
    house = next(name for name in m.element_digests() if name.startswith("building/"))
    for name, element in (("post", SIGN), ("house", house)):
        attach(m, name, box(0.3), elements=[element])
    attach(m, "pole", box(0.1), elements=[LIGHT], component="pole")


def meshes_in(path):
    """The corners of every triangle of each mesh in an FBX, their texture coordinates and
    their normals, by the mesh's name."""
    text = pathlib.Path(path).read_text()
    found = {}
    for part in re.split(r'\tGeometry: \d+, "Geometry::', text)[1:]:
        name, body = part.split('"', 1)

        def numbers(what):
            held = re.search(r"\t%s: \*\d+ \{\s*a: ([^}]*)\}" % what, body).group(1)
            return numpy.array(held.replace("\n", "").split(","), dtype=float)

        corners = numbers("PolygonVertexIndex").astype(int)
        corners = numpy.where(corners < 0, ~corners, corners)
        found[name] = (
            numbers("Vertices").reshape(-1, 3)[corners],
            numbers("UV").reshape(-1, 2)[numbers("UVIndex").astype(int)],
            numbers("Normals").reshape(-1, 3),
        )
    return found


def in_the_level(report):
    """Every mesh that the package has in the level, where it stands, by its actor's name."""
    level = meshes_in(report["fbx"])
    if report["furniture"] is None:
        return level
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    folder = pathlib.Path(report["fbx"]).parent
    props = {}
    for path in folder.glob("*.fbx"):
        if path != pathlib.Path(report["fbx"]):
            stem = path.stem
            props.update({"%s_%s" % (stem, name): mesh for name, mesh in meshes_in(path).items()})
    held = lambda asset: props[asset.rsplit("/", 1)[1].split(".")[0]]  # noqa: E731
    for entry in manifest["buildings"]:
        level[entry["name"]] = held(entry["asset"])
    for entry in manifest["lights"] + manifest["signs"] + manifest.get("assets", []):
        turn = entry.get("heading", 0.0)
        across = numpy.array(
            [
                [numpy.cos(turn), numpy.sin(turn), 0],
                [-numpy.sin(turn), numpy.cos(turn), 0],
                [0, 0, 1],
            ]
        )
        for key in ("asset", "lamps_asset"):
            if entry.get(key):
                corners, uvs, normals = held(entry[key])
                stood = corners @ across + entry["position"]
                name = entry[key].rsplit(".", 1)[-1]
                level[name] = stood, uvs, normals @ across
    return level


def triangles(corners):
    """The triangles in an order of their own, whatever order they were in."""
    rows = numpy.round(corners.reshape(-1, 9), 4)
    return corners.reshape(-1, 9)[numpy.lexsort(rows.T[::-1])]


def assert_same(report, meshes):
    """Everything that is in the level is in the scene, and the other way round."""
    level = in_the_level(report)
    of = lambda held: numpy.concatenate([corners for corners in held])  # noqa: E731
    ours = of(mesh.arrays()["vertices"][mesh.arrays()["triangles"].ravel()] for mesh in meshes)
    theirs = of(corners for corners, _, _ in level.values())
    assert ours.shape == theirs.shape
    # Mesh by mesh where the names are the same, which is all that is no prop's.
    named = {mesh.name: mesh.arrays() for mesh in meshes}
    alike = named.keys() & meshes_in(report["fbx"]).keys()
    assert alike == meshes_in(report["fbx"]).keys()
    for name in alike:
        mesh, (corners, uvs, normals) = named[name], level[name]
        at = mesh["triangles"].ravel()
        assert numpy.abs(mesh["vertices"][at] - corners).max() < NEAR, name
        assert numpy.abs(mesh["uvs"][at] - uvs).max() < NEAR, name
        assert numpy.abs(mesh["normals"][at] - normals).max() < NEAR, name
    # And the props by where their triangles are.
    rest = [mesh.arrays() for mesh in meshes if mesh.name not in alike]
    if rest:
        ours = triangles(of(mesh["vertices"][mesh["triangles"].ravel()] for mesh in rest))
        theirs = triangles(of(level[name][0] for name in level.keys() - alike))
        assert ours.shape == theirs.shape
        assert numpy.abs(ours - theirs).max() < 2e-4


@pytest.mark.parametrize("buildings", ["in_map", "props"])
@pytest.mark.parametrize("models", [False, True])
def test_what_carla_is_given_is_what_blender_is(town, tmp_path, buildings, models):
    if models:
        with_models(town)
    report = town.export_carla(str(tmp_path / "Import"), buildings=buildings)
    meshes = town.meshes(assets=True)
    assert {mesh.semantic_class for mesh in meshes} >= {
        *("road", "road_marking", "sidewalk", "curb", "gutter", "terrain"),
        *("building", "traffic_light", "traffic_sign"),
    }
    assert_same(report, meshes)


SETTINGS = {
    "surface": {"kerb_height": 0.3, "dash_on": 1.5, "ground_extent": 40.0, "marking_width": 0.2},
    "scene": {"buildings": False, "furniture": False},
}


def test_how_a_map_is_drawn_is_in_the_map_and_goes_wherever_it_does(town, tmp_path):
    manager = SceneManager(town, tile_size=100.0)
    manager.update()
    town.set_surface(**SETTINGS["surface"])
    town.set_scene(**SETTINGS["scene"])
    patch = manager.update()
    assert patch and not {"building", "traffic_light"} & {
        entry["class"] for entry in patch.state.objects.values()
    }
    report = town.export_carla(str(tmp_path / "Import"))
    assert_same(report, town.meshes())
    assert report["lights"] == report["signs"] == 0

    town.export_proto(str(tmp_path / "town.pb"))
    read = roadgen.read_proto(str(tmp_path / "town.pb"))
    made = roadgen.read_construction(town.construction())
    digests = [mesh.digest for mesh in town.meshes()]
    for other in (read, made):
        assert other.scene() == town.scene()
        assert [mesh.digest for mesh in other.meshes()] == digests


def test_a_file_from_before_a_map_said_it_is_still_read(town):
    town.set_surface(kerb_height=0.3)
    held = json.loads(town.construction())
    held["version"] = 1
    held["construction"]["surface"] = held["construction"].pop("scene")["surface"]
    old = roadgen.read_construction(json.dumps(held))
    assert old.scene() == town.scene()


def test_an_export_cannot_be_of_another_shape_than_the_map_is_drawn_in(town, tmp_path):
    for asked in (
        {"kerb_height": 0.3},
        {"verge_width": 1.0},
        {"ground_extent": 5.0},
        {"furniture": False},
        {"buildings": "omitted"},
    ):
        [name] = asked
        with pytest.raises(ValueError, match="the map is drawn with %s=.*set_" % name):
            town.export_carla(str(tmp_path / "Import"), **asked)
    assert not (tmp_path / "Import").exists()
    # A scene of it can be without something, and not with what is not there.
    town.set_scene(furniture=False)
    with pytest.raises(ValueError, match="set_scene"):
        town.meshes(furniture=True)
    assert town.meshes(buildings="omitted")
    # What it is drawn with may be said again.
    town.set_surface(kerb_height=0.3)
    town.set_scene(buildings=False)
    town.export_carla(str(tmp_path / "Import"), kerb_height=0.3, buildings="omitted")


def test_a_package_of_a_map_that_the_scene_is_behind_says_so(town, tmp_path):
    manager = SceneManager(town)

    def told():
        report = manager.export_carla(str(tmp_path / "Import"))
        return "scene-is-older" in [notice["code"] for notice in report["notices"]]

    manager.update()
    assert not told()
    town.set_surface(kerb_height=0.3)
    assert told()
    manager.update()
    assert not told()


def test_traces_of_a_map_are_joined_however_it_is_drawn(town, tmp_path):
    town.export_opendrive(str(tmp_path / "town.xodr"))
    town.set_scene(furniture=False)
    town.export_lanelet2(str(tmp_path / "town.osm"))
    traces = [json.loads(path.read_text()) for path in tmp_path.glob("*.trace.json")]
    assert len({trace["ir_fingerprint"] for trace in traces}) == 1 and len(traces) == 2


def test_what_a_scene_is_told_of_its_map_is_told_the_map(town):
    manager = SceneManager(town, buildings="omitted", furniture=False)
    assert town.scene()["buildings"] is town.scene()["furniture"] is False
    assert not manager.settings().keys() & {"buildings", "furniture"}
    manager.furniture = True
    assert town.scene()["furniture"] is True and manager.buildings is False
    with pytest.raises(ValueError):
        manager.buildings = "ommitted"
    # As one that was written down before has them.
    SceneManager.from_settings(town, {"buildings": "in_map", "furniture": None})
    assert town.scene()["buildings"] is town.scene()["furniture"] is True


def picture(path, shade=9):
    """A picture four texels wide, which is all that is asked of it."""
    raw = b"".join(b"\0" + bytes((shade, shade, shade)) * 4 for _ in range(4))

    def chunk(kind, data):
        length, check = struct.pack(">I", len(data)), struct.pack(">I", zlib.crc32(kind + data))
        return length + kind + data + check

    head = struct.pack(">IIBBBBB", 4, 4, 8, 2, 0, 0, 0)
    parts = chunk(b"IHDR", head) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b"")
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + parts)
    return path


def dressed(m, folder):
    """The town with a look of every kind, both kinds of overlay and a sky of its own."""
    attach(m, "kiosk", box(), position=(-60, -20, 0))
    m.set_look("road", image=picture(folder / "road.png"), roughness=0.9, uv_scale=2.0)
    m.set_look("asset/kiosk", color=(1, 0, 0))
    m.set_look(SIGN, metallic=0.4)
    m.set_overlay("stain", picture(folder / "stain.png", 3), (-50, 0), (4, 2), heading=0.4)
    m.set_overlay(
        "poster", picture(folder / "stain.png", 3), (-60, -21, 1), (1, 1), normal=(0, -1, 0),
        classes=["other"], elements=["asset/kiosk"], roughness=0.1,
    )  # fmt: skip
    (folder / "sky.hdr").write_bytes(b"#?RADIANCE\n")
    sky = {"skybox": folder / "sky.hdr", "sun": True, "sun_temperature_k": 3100.0}
    m.set_environment(Environment(**sky, fog="volume", fog_density=0.013, hdri_rotation_deg=7))


def files_of(folder):
    held = (path for path in pathlib.Path(folder).rglob("*") if path.is_file())
    return {str(path.relative_to(folder)): path.read_bytes() for path in held}


def test_what_a_map_looks_like_is_in_it_too(town, tmp_path):
    dressed(town, tmp_path)
    manager = SceneManager(town)
    scene = manager.whole().revision
    package = manager.export_carla(str(tmp_path / "a"))
    # The map by itself is all that an export needs.
    alone = town.export_carla(str(tmp_path / "b"))
    assert files_of(tmp_path / "a") == files_of(tmp_path / "b")
    assert town.carla_notices() == package["notices"] == alone["notices"]
    codes = [notice["code"] for notice in alone["notices"]]
    assert "sky-not-the-weathers" in codes and alone["sky"]
    told = json.loads(pathlib.Path(alone["sky"]).read_text())
    assert told["skybox"] == "Textures/sky.hdr"
    assert told["sun_color"] == pytest.approx(town.environment().sun_light(), abs=1e-12)

    town.export_proto(str(tmp_path / "town.pb"))
    for other in (
        roadgen.read_proto(str(tmp_path / "town.pb")),
        roadgen.read_construction(town.construction()),
    ):
        other.asset_root = tmp_path
        assert other.scene() == town.scene()
        assert list(other.overlays()) == ["stain", "poster"]
        assert SceneManager(other).whole().revision == scene
    # A folder that is somewhere else is the same: nothing in it is named by where it was.
    assert str(tmp_path) not in town.construction()


def test_a_look_makes_no_mesh_again_and_a_wrong_one_changes_nothing(town, tmp_path):
    town.meshes()
    surface, revision = town.surface_revision, town.revision
    town.set_look("road", roughness=0.5)
    assert town.surface_revision == surface and town.revision != revision
    was = town.scene()
    for wrong in (
        lambda: town.set_look("tarmac", roughness=0.5),
        lambda: town.set_look("road", roughness=float("nan")),
        lambda: town.set_look("road", image=tmp_path / "none.png"),
        lambda: town.set_overlay("o", None, (0, 0), (1, 1)),
        lambda: town.set_overlay("o", picture(tmp_path / "o.png"), (0, 0), (1, 0)),
        lambda: town.set_overlay("o", tmp_path / "o.png", (0, 0), (1, 1), normal=(0, 1, 0)),
        lambda: town.set_overlay("o", tmp_path / "o.png", (0, 0), (1, 1), classes=["tarmac"]),
        lambda: town.set_environment("noon"),
        lambda: town.remove_overlay("o"),
    ):
        with pytest.raises((ValueError, KeyError, FileNotFoundError)):
            wrong()
    assert town.scene() == was


def test_a_picture_that_is_gone_takes_no_look_with_it(town, tmp_path):
    from roadgen.project import Project

    dressed(town, tmp_path)
    manager = SceneManager(town)
    held = town.scene()
    (tmp_path / "road.png").unlink()
    with pytest.raises(FileNotFoundError):
        Project(tmp_path / "place", manager, []).save()
    assert town.scene() == held
    # Said when it is looked at, and not when it is only told again.
    settings = {"looks": held["looks"], "overlays": held["overlays"]}
    town.set_scene(like=roadgen.Map())
    manager = SceneManager.from_settings(town, settings)
    assert town.looks() == held["looks"] and town.overlays() == held["overlays"]
    with pytest.raises(FileNotFoundError):
        manager.whole()
    manager.looks = {"road": {"roughness": 0.5}}
    with pytest.raises(ValueError):
        manager.looks = {"road": {"roughness": 0.1}, "tarmac": {"roughness": 0.5}}
    assert town.looks()["road"]["roughness"] == 0.5 and len(town.looks()) == 1


def test_an_overlay_is_in_the_package_on_a_sign_too(town, tmp_path):
    (sign,) = [mesh for mesh in town.meshes() if SIGN in mesh.elements]
    low, high = numpy.array(sign.bounds)
    middle = tuple((low + high) / 2)
    town.set_overlay(
        "sticker", picture(tmp_path / "s.png"), middle, (9, 9), normal=(1, 0, 0),
        classes=[sign.semantic_class], reach=9,
    )  # fmt: skip
    town.set_overlay("odd", picture(tmp_path / "s.webp"), (-50, 0), (2, 2), classes=[])
    before = town.export_carla(str(tmp_path / "a"))
    said = [notice for notice in before["notices"] if notice["code"] == "picture-format"]
    assert len(said) == 1 and "overlay odd" in said[0]["message"]
    # No classes are the ground, as if none had been said.
    assert town.overlays()["odd"]["classes"] is None
    laid = pathlib.Path(before["furniture"]).read_text()
    assert f"town_Overlay_0_{sign.semantic_class}" in laid and "town_Overlay_1_road" in laid


def test_a_map_made_anew_is_drawn_as_the_one_before(town, tmp_path):
    dressed(town, tmp_path)
    town.set_scene(furniture=False)
    town.set_surface(kerb_height=0.3)
    other = roadgen.Map(name="town")
    other.asset_root = tmp_path / "elsewhere"
    other.set_scene(like=town)
    assert other.scene() == town.scene()


def test_looks_that_a_manager_was_told_before_they_were_the_maps_are_the_maps(town, tmp_path):
    dressed(town, tmp_path)
    held = town.scene()
    old = {
        "tile_size": 50.0,
        "looks": held["looks"],
        "overlays": held["overlays"],
        "environment": held["environment"].to_dict(),
    }
    town.set_scene(like=roadgen.Map())
    assert not town.looks() and not town.overlays() and town.environment() == Environment()
    manager = SceneManager.from_settings(town, old)
    assert town.scene() == held
    # They can be changed as the dictionaries they were.
    manager.looks.pop("road")
    manager.overlays.clear()
    assert set(town.looks()) == {"asset/kiosk", SIGN} and not town.overlays()
    with pytest.raises(KeyError):
        del manager.looks["road"]


def test_what_blender_has_open_is_what_carla_is_given(town, tmp_path):
    bpy = pytest.importorskip("bpy")
    from mathutils.kdtree import KDTree

    from roadgen import blender

    with_models(town)
    scene = blender.import_map(town, clear=True, tile_size=100.0)
    bpy.context.view_layer.update()
    drawn = []
    for thing in bpy.data.objects:
        if thing.type != "MESH" or not thing.visible_get():
            continue
        mesh = thing.data
        mesh.calc_loop_triangles()
        points = numpy.empty(len(mesh.vertices) * 3)
        mesh.vertices.foreach_get("co", points)
        at = numpy.empty(len(mesh.loop_triangles) * 3, dtype=numpy.int32)
        mesh.loop_triangles.foreach_get("vertices", at)
        turn = numpy.array(thing.matrix_world)
        drawn.append((points.reshape(-1, 3) @ turn[:3, :3].T + turn[:3, 3])[at])
    level = in_the_level(scene.manager.export_carla(str(tmp_path / "Import")))
    ours = numpy.concatenate(drawn).reshape(-1, 3, 3)
    theirs = numpy.concatenate([held[0] for held in level.values()]).reshape(-1, 3, 3)
    assert len(ours) == len(theirs)
    # Blender has seven digits of a number, a tenth of a millimetre at this distance. Every
    # triangle of one is among the other's, by its middle and the lengths of its sides.
    for some, others in ((ours, theirs), (theirs, ours)):
        tree = KDTree(len(others))
        for index, middle in enumerate(others.mean(1)):
            tree.insert(middle, index)
        tree.balance()
        lengths = numpy.sort(numpy.linalg.norm(some - numpy.roll(some, 1, 1), axis=2))
        found = numpy.sort(numpy.linalg.norm(others - numpy.roll(others, 1, 1), axis=2))
        for middle, sides in zip(some.mean(1), lengths):
            near = [index for _, index, _ in tree.find_range(middle, 1e-3)]
            assert near and numpy.abs(found[near] - sides).max(1).min() < 1e-3
