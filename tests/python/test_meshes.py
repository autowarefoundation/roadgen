"""The map's 3D scene as Python reads it.

What matters here is that it is the package's own surface and not another: every
triangle comes from the generator that writes CARLA's FBX, and says which element of the
IR it draws.
"""

import array
import math

import pytest

import roadgen


def street(name="a", **lane):
    m = roadgen.Map(name="meshes")
    road = m.add_road(
        start=(0.0, 0.0, 5.0),
        end=(60.0, 0.0, 6.0),
        lanes=[
            roadgen.Lane(3.5, "forward", left_marking="broken", **lane),
            roadgen.Lane(2.0, "forward", type_="sidewalk"),
            roadgen.Lane(3.5, "backward", left_marking="broken"),
        ],
        name=name,
    )
    return m, road


def of(meshes, kind):
    return [mesh for mesh in meshes if mesh.semantic_class == kind]


def test_every_mesh_names_the_elements_it_draws():
    m, road = street()
    known = set(m.lane_ids()) | set(m.road_ids())
    for mesh in m.meshes():
        if mesh.semantic_class == "terrain":
            assert mesh.elements == []
            continue
        assert mesh.elements and set(mesh.elements) <= known
        assert mesh.generation == "procedural"
        # A kerb's face is the pavement's it belongs to; paint is some lane's line.
        for owner in set(mesh.element_indices):
            assert mesh.elements[owner].startswith("lane/")


def test_the_arrays_agree_with_the_lists():
    m, _ = street()
    for mesh in m.meshes():
        positions = array.array("d", mesh.vertex_bytes())
        assert list(positions) == [value for vertex in mesh.vertices for value in vertex]
        assert len(array.array("d", mesh.uv_bytes())) == 2 * mesh.vertex_count
        assert len(array.array("I", mesh.triangle_bytes())) == 3 * mesh.triangle_count
        assert list(array.array("i", mesh.material_bytes())) == mesh.material_indices
        assert list(array.array("i", mesh.element_bytes())) == mesh.element_indices
        assert max(mesh.material_indices) < len(mesh.materials)
        assert max(max(t) for t in mesh.triangles) < mesh.vertex_count
        normals = array.array("d", mesh.normal_bytes())
        for x, y, z in zip(*[iter(normals)] * 3):
            assert math.isclose(math.hypot(x, y, z), 1.0, abs_tol=1e-9)


def test_the_scene_is_the_surface_carla_is_given(tmp_path):
    m, road = street()
    m.add_traffic_sign(road.lane(0), "stop")
    report = m.export_carla(str(tmp_path), name="meshes", furniture=True)
    meshes = m.meshes(name="meshes")
    in_the_map = [mesh for mesh in meshes if mesh.semantic_class != "traffic_sign"]
    assert len(in_the_map) == report["meshes"]
    assert sum(mesh.triangle_count for mesh in in_the_map) == report["triangles"]
    text = (tmp_path / "meshes" / "meshes.fbx").read_text()
    assert all(f'"Geometry::{mesh.name}"' in text for mesh in in_the_map)
    assert len(of(meshes, "traffic_sign")) == report["signs"] == 1


def test_a_surface_setting_is_every_exports(tmp_path):
    m, _ = street()
    m.set_surface(kerb_height=0.25, marking_width=0.3, dash_on=1.0, dash_off=1.0)
    assert m.surface()["kerb_height"] == 0.25
    curb = of(m.meshes(), "curb")[0]
    # Down one side of the same rung: the kerb's height, on a road climbing gently.
    (_, _, low), (_, _, high) = curb.vertices[:2]
    assert abs(high - low) == pytest.approx(0.25, abs=1e-3)
    paint = of(m.meshes(), "road_marking")[0]
    a, b = paint.vertices[:2]
    assert math.dist(a, b) == pytest.approx(0.3, abs=1e-6)
    # The package builds the same surface, without being told again.
    m.export_carla(str(tmp_path / "set"), name="meshes")
    fresh, _ = street()
    fresh.export_carla(str(tmp_path / "plain"), name="meshes")
    text = [(tmp_path / which / "meshes" / "meshes.fbx").read_text() for which in ("set", "plain")]
    assert text[0] != text[1]


def test_a_surface_setting_that_is_none_is_refused():
    m, _ = street()
    with pytest.raises(ValueError, match="no setting 'kerb'|no setting \"kerb\""):
        m.set_surface(kerb=0.2)
    with pytest.raises(ValueError, match="at least"):
        m.set_surface(kerb_height=-0.1)
    with pytest.raises(ValueError, match="at least"):
        m.set_surface(ground_cell=0.0)


def test_the_materials_and_classes_are_listed():
    m, _ = street()
    materials = roadgen.mesh_materials()
    classes = roadgen.semantic_classes()
    for mesh in m.meshes():
        assert set(mesh.materials) <= set(materials)
        assert classes[mesh.semantic_class] == mesh.semantic_id
    assert (classes["road"], classes["traffic_sign"], classes["building"]) == (1, 8, 3)
