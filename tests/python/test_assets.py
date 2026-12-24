"""Models from outside, joined to the generated map.

The road is generated and the sign beside it is modelled. What these hold is that the
two meet: a model stands where the map says, once, in place of what it is the model of,
in every format that draws it — and that the HD maps, which draw nothing, do not change.
"""

import json
import math
import pathlib

import pytest

import roadgen
from roadgen.modeling import Model, attach, triangulate


@pytest.fixture
def town(tmp_path):
    m = roadgen.Map(name="assets")
    m.asset_root = str(tmp_path)
    road = m.add_road(
        start=(0.0, 0.0, 5.0),
        end=(80.0, 0.0, 5.0),
        lanes=[
            roadgen.Lane(3.5, "forward", left_marking="broken", right_marking="broken"),
            roadgen.Lane(2.0, "forward", type_="sidewalk"),
            roadgen.Lane(3.5, "backward"),
        ],
        name="main",
    )
    sign = m.add_traffic_sign(road.lane(0), "stop")
    light = m.add_traffic_light(road.lane(2))
    house = m.add_building(
        "house",
        [(20, 12, 5), (32, 12, 5), (32, 20, 5), (20, 20, 5)],
        6.0,
        road=road.id,
        station=26.0,
        side="left",
    )
    return m, road, sign, light, house


def block(size=(0.4, 0.8, 2.0)):
    x, y, z = size
    model = Model("block")
    return model.box((-x / 2, -y / 2, 0.0), (x / 2, y / 2, z), model.material("Paint", "#ff0000"))


def box_of(meshes):
    points = [p for mesh in meshes for p in mesh.vertices]
    return [min(axis) for axis in zip(*points)], [max(axis) for axis in zip(*points)]


def drawn(meshes, element):
    return [mesh for mesh in meshes if element in mesh.elements]


def test_a_model_replaces_the_shape_of_what_it_is_the_model_of(town):
    m, _, sign, light, house = town
    for element in (sign, light, house):
        assert drawn(m.meshes(), element), element
        assert m.generation(element) == "procedural"
    before = {mesh.name for mesh in m.meshes()}
    attach(m, "sign", block(), elements=[sign])
    assert m.generation(sign) == "explicit"
    assert not drawn(m.meshes(), sign)
    # Nothing else changed, its name included.
    assert {mesh.name for mesh in m.meshes()} < before
    (model,) = m.asset_meshes()
    assert (model.asset, model.elements) == ("asset/sign", [sign])
    assert model.generation == "external" and model.semantic_class == "traffic_sign"
    assert model.materials == ["Paint"]
    assert model.material_colors[0][:3] == pytest.approx((1.0, 0.0, 0.0))
    m.remove_asset("asset/sign")
    assert {mesh.name for mesh in m.meshes()} == before


def test_a_model_made_to_the_brief_stands_where_the_generated_shape_did(town):
    m, _, sign, light, house = town
    for element in (sign, light, house):
        brief = m.brief(element)
        generated = box_of(drawn(m.meshes(), element))
        model = Model()
        model.box(brief["low"], brief["high"], model.material("Any"))
        attach(m, "it", model, elements=[element])
        modelled = box_of(m.asset_meshes())
        for a, b in zip(generated, modelled):
            assert a == pytest.approx(b, abs=1e-4), element
        m.remove_asset("it")


def test_the_brief_faces_a_house_to_its_street(town):
    m, _, _, _, house = town
    brief = m.brief(house)
    # The road is south of it.
    assert brief["heading"] == pytest.approx(-math.pi / 2)
    assert brief["position"] == pytest.approx((26.0, 16.0, 5.0))
    assert sorted(brief["outline"])[0] == pytest.approx((-4.0, -6.0))
    assert m.brief("road/main") is None


def test_a_model_is_scaled_turned_and_moved_once_in_that_order(town):
    m, *_ = town
    model = Model()
    model.box((0, 0, 0), (1, 2, 3), model.material("Any"))
    attach(
        m, "bench", model, position=(10, 20, 30), heading=math.pi / 2, scale=(2, 1, 1),
        semantic_class="static",
    )
    # Two metres long along x, turned to lie along y.
    low, high = box_of(m.asset_meshes())
    assert low == pytest.approx([8, 20, 30], abs=1e-6)
    assert high == pytest.approx([10, 22, 33], abs=1e-6)
    m.update_asset("bench", orientation=(1, 0, 0, 0), scale=1)
    low, high = box_of(m.asset_meshes())
    assert low == pytest.approx([10, 20, 30]) and high == pytest.approx([11, 22, 33])
    assert m.asset("bench")["elements"] == [] and m.asset("bench")["mode"] == "add"


def test_added_beside_is_hybrid_and_what_is_always_generated_stays(town):
    m, road, sign, *_ = town
    attach(m, "sticker", block(), elements=[sign], mode="add")
    assert m.generation(sign) == "hybrid"
    assert drawn(m.meshes(), sign)
    attach(m, "road", block(), elements=[road.id], position=(0, 0, 0))
    assert any("asset/road" in issue for issue in m.issues())
    m.update_asset("road", mode="add")
    assert m.issues() == []


def test_a_model_the_map_was_not_given_is_an_error(town, tmp_path):
    m, _, sign, *_ = town
    with pytest.raises(FileNotFoundError):
        m.add_asset("gone", "gone.glb", elements=[sign])
    attach(m, "sign", block(), elements=[sign])
    block((1, 1, 1)).save(tmp_path / "assets" / "sign.glb")
    with pytest.raises(ValueError, match="SHA-256"):
        m.asset_meshes()
    # Named again, it is taken as it is.
    m.update_asset("sign", file="assets/sign.glb")
    assert m.asset_meshes()
    (tmp_path / "model.blend").write_bytes(b"BLENDER")
    m.add_asset("raw", str(tmp_path / "model.blend"), position=(0, 0, 0))
    with pytest.raises(ValueError, match="convert"):
        m.asset_meshes()


def test_a_wavefront_file_is_read_as_it_is_written(town, tmp_path):
    m, *_ = town
    (tmp_path / "a.mtl").write_text("newmtl Red\nKd 1 0 0\nPr 0.25\n")
    (tmp_path / "a.obj").write_text(
        "mtllib a.mtl\nv 0 0 0\nv 1 0 0\nv 1 0 2\nv 0 0 2\nusemtl Red\nf 1 2 3 4\nf -4 -3 -2\n"
    )
    m.add_asset("board", "a.obj", position=(5, 5, 5), semantic_class="other")
    (mesh,) = m.asset_meshes()
    assert mesh.triangle_count == 3
    assert box_of([mesh]) == ([5, 5, 5], [6, 5, 7])
    assert mesh.material_colors == [(1.0, 0.0, 0.0, 0.25)]


def test_the_hd_maps_are_the_same_whatever_is_modelled(town, tmp_path):
    m, _, sign, light, house = town

    def written(name):
        m.export_lanelet2(str(tmp_path / name / "map.osm"))
        m.export_opendrive(str(tmp_path / name / "map.xodr"))
        return [(tmp_path / name / file).read_bytes() for file in ("map.osm", "map.xodr")]

    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    before = written("a")
    for element in (sign, light, house):
        attach(m, element.replace("/", "_"), block(), elements=[element])
    m.set_evidence(sign, "observed", 0.9, "camera 12")
    assert written("b") == before


def test_carla_gets_the_models_as_props_and_not_the_shapes_they_replace(town, tmp_path):
    m, _, sign, light, house = town
    lit = Model("light")
    lit.cylinder((0, 0, 0), 0.05, 5.0, lit.material("Steel"))
    for k, name in enumerate(("lamp_red", "lamp_amber", "lamp_green")):
        lit.box((0.1, k, 4), (0.2, k + 0.3, 4.3), lit.material(name))
    attach(m, "sign", block(), elements=[sign])
    attach(m, "light", lit, elements=[light])
    attach(m, "house", block((8, 12, 6)), elements=[house])
    attach(m, "tree", block(), position=(50, -10, 5), semantic_class="vegetation")
    report = m.export_carla(str(tmp_path / "Import"), name="T")
    assert report["assets"] == 4
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    assert (len(manifest["lights"]), len(manifest["signs"])) == (1, 1)
    # A model's lamps are what CARLA switches.
    assert manifest["lights"][0]["lamps_asset"]
    assert manifest["signs"][0]["asset"]
    assert {entry["id"] for entry in manifest["assets"]} == {"asset/house", "asset/tree"}
    files = {pathlib.Path(path).name for path in report["assets_fbx"]}
    assert files == {"T_Assets_Building.fbx", "T_Assets_Vegetation.fbx"}
    descriptor = json.loads(pathlib.Path(report["descriptor"]).read_text())
    tags = {prop["tag"] for prop in descriptor["props"]}
    assert {"Building", "Vegetation", "TrafficSign", "TrafficLight"} <= tags
    town_fbx = (tmp_path / "Import" / "T" / "T.fbx").read_text()
    assert "Building" not in town_fbx


def test_the_point_cloud_sees_a_model_where_it_stands(town, tmp_path):
    m, *_ = town

    def points(name):
        m.export_pointcloud_map(str(tmp_path / name))
        return sum(len(file.read_bytes()) for file in (tmp_path / name).rglob("*.pcd"))

    bare = points("a")
    attach(m, "kiosk", block((3, 3, 3)), position=(40, -12, 5), semantic_class="building")
    assert points("b") > bare


def test_assets_survive_the_ir_document_and_a_map_read_back_takes_more(town, tmp_path):
    m, _, sign, *_ = town
    attach(m, "sign", block(), elements=[sign], scale=1.5)
    m.set_evidence(sign, "inferred", 0.4, "behind a lorry")
    m.set_marking_style(str(m.lane_ids()[0]), "left", width=0.2, dash=(3.0, 5.0), offset=0.1)
    m.export_proto(str(tmp_path / "map.pb"))
    back = roadgen.read_proto(str(tmp_path / "map.pb"))
    assert back.assets() == m.assets()
    assert back.evidence() == m.evidence()
    assert back.evidence()[sign]["source"] == "behind a lorry"
    # Its files are looked for beside the document.
    assert back.asset_meshes()[0].vertices == m.asset_meshes()[0].vertices
    attach(back, "bench", block(), position=(1, -8, 5))
    assert len(back.asset_meshes()) == 2
    back.export_proto(str(tmp_path / "again.pb"))
    assert len(roadgen.read_proto(str(tmp_path / "again.pb")).assets()) == 2


def test_a_lines_style_moves_the_paint_and_not_the_boundary(town, tmp_path):
    m, *_ = town
    lane = str(m.lane_ids()[0])

    def paint():
        """The area of the lane's lines on the ground."""
        total = 0.0
        for mesh in m.meshes():
            if mesh.semantic_class != "road_marking":
                continue
            for triangle, owner in zip(mesh.triangles, mesh.element_indices):
                if mesh.elements[owner] == lane:
                    a, b, c = (mesh.vertices[index] for index in triangle)
                    total += abs(
                        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
                    ) / 2
        return total

    m.export_lanelet2(str(tmp_path / "before.osm"))
    before = paint()
    for side in ("left", "right"):
        m.set_marking_style(lane, side, width=0.4)
    wide = paint()
    assert wide > 1.5 * before
    for side in ("left", "right"):
        m.set_marking_style(lane, side, width=0.4, dash=(2.0, 6.0))
    # A quarter of the line is painted, whatever share the map's own dash was.
    assert paint() == pytest.approx(0.4 * 80.0 * 2.0 / 8.0, rel=0.05)
    assert paint() < wide
    m.export_lanelet2(str(tmp_path / "after.osm"))
    assert (tmp_path / "before.osm").read_bytes() == (tmp_path / "after.osm").read_bytes()


def test_a_concave_outline_is_cut_into_its_own_area():
    outline = [(0, 0, 0), (4, 0, 0), (4, 1, 0), (1, 1, 0), (1, 3, 0), (0, 3, 0)]
    area = 0.0
    for a, b, c in triangulate(outline):
        (ax, ay, _), (bx, by, _), (cx, cy, _) = outline[a], outline[b], outline[c]
        part = ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / 2
        assert part > 0
        area += part
    assert area == pytest.approx(6.0)


def test_a_model_is_closed_and_the_same_bytes_every_time():
    def build():
        model = Model()
        paint = model.material("Paint", (0.5, 0.5, 0.5))
        model.prism([(0, 0), (0, 3), (1, 3), (1, 1), (4, 1), (4, 0)], 2.0, paint)
        return model

    model = build()
    assert model.to_glb() == build().to_glb()
    volume = 0.0
    for corners, _, _ in model._faces[0]:
        (a, b, c), (d, e, f), (g, h, i) = corners
        volume += (a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)) / 6
    # Every face outwards, whichever way the outline was given.
    assert volume == pytest.approx(12.0)


def test_a_lamp_is_one_by_its_material_and_not_by_the_asset_s_name(town, tmp_path):
    m, _, _, light, _ = town
    attach(m, "lamp_red_post", block(), elements=[light])
    report = m.export_carla(str(tmp_path / "Import"), name="T")
    manifest = json.loads(pathlib.Path(report["furniture"]).read_text())
    assert not manifest["lights"][0].get("lamps_asset")
