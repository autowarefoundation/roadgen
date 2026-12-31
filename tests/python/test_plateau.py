"""Reading Project PLATEAU CityGML from Python; what is read is tested in Rust."""

import math

import pytest

import roadgen
from roadgen.project import Project
from roadgen.scene import SceneManager

LATITUDE, LONGITUDE = 35.6274, 139.7787


def positions(points):
    metre = 111_412.0 * math.cos(math.radians(LATITUDE))
    return " ".join(
        f"{LATITUDE + y / 110_948.0:.10f} {LONGITUDE + x / metre:.10f} {z}"
        for x, y, z in points + points[:1]
    )


def surface(points):
    return (
        "<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>"
        f"{positions(points)}</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon>"
        "</gml:surfaceMember>"
    )


def box(x0, x1, y0, y1, z):
    return [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]


def write(path, body):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        '<core:CityModel xmlns:core="http://www.opengis.net/citygml/2.0" '
        'xmlns:gml="http://www.opengis.net/gml" '
        'xmlns:bldg="http://www.opengis.net/citygml/building/2.0" '
        'xmlns:tran="http://www.opengis.net/citygml/transportation/2.0">'
        f"<core:cityObjectMember>{body}</core:cityObjectMember></core:CityModel>"
    )


@pytest.fixture
def udx(tmp_path):
    write(
        tmp_path / "udx/tran/533936_tran_6697_op.gml",
        '<tran:Road gml:id="street"><tran:lod1MultiSurface><gml:MultiSurface>'
        f"{surface(box(-80, 80, -4, 4, 0))}"
        "</gml:MultiSurface></tran:lod1MultiSurface></tran:Road>",
    )
    faces = "".join(
        f"<bldg:boundedBy><bldg:RoofSurface><bldg:lod2MultiSurface><gml:MultiSurface>"
        f"{surface(points)}</gml:MultiSurface></bldg:lod2MultiSurface></bldg:RoofSurface>"
        "</bldg:boundedBy>"
        for points in (
            [(10, 10, 6), (20, 10, 6), (20, 14, 9), (10, 14, 9)],
            [(20, 18, 6), (10, 18, 6), (10, 14, 9), (20, 14, 9)],
        )
    )
    write(
        tmp_path / "udx/bldg/53393652_bldg_6697_op.gml",
        '<bldg:Building gml:id="house"><bldg:lod1Solid><gml:Solid><gml:exterior>'
        f"<gml:CompositeSurface>{surface(box(10, 20, 10, 18, 0))}"
        f"{surface(box(10, 20, 10, 18, 9))}</gml:CompositeSurface></gml:exterior>"
        f"</gml:Solid></bldg:lod1Solid>{faces}</bldg:Building>",
    )
    return tmp_path / "udx"


def test_a_city_model_is_read_as_a_map(udx, tmp_path):
    m = roadgen.read_plateau(
        udx, area=(LATITUDE, LONGITUDE, 200.0), models=tmp_path / "out"
    )
    assert len(m.road_ids()) == 1
    assert any("LOD1" in note for note in m.read_warnings())
    assert str(m.asset_root) == str(tmp_path / "out")
    (asset,) = m.assets()
    assert (tmp_path / "out" / asset["uri"]).is_file()
    m.export_opendrive(tmp_path / "map.xodr")
    m.export_lanelet2(tmp_path / "map.osm")
    m.export_proto(tmp_path / "out" / "map.pb")
    # The roof and the model are the IR's own, and come back out of its document.
    back = roadgen.read_proto(str(tmp_path / "out" / "map.pb"))
    assert len(back.assets()) == 1
    assert "gabled" in m.to_osm_xml()


@pytest.fixture
def udx_with_land(udx):
    corners = [box(x, x + 40, y, y + 40, 5) for x in range(-160, 160, 40) for y in range(-160, 160, 40)]
    triangles = "".join(
        "<gml:Triangle><gml:exterior><gml:LinearRing><gml:posList>"
        f"{positions(points)}</gml:posList></gml:LinearRing></gml:exterior></gml:Triangle>"
        for a, b, c, d in corners
        for points in ([a, b, c], [a, c, d])
    )
    write(
        udx / "dem/533936_dem_6697_op.gml",
        '<dem:ReliefFeature xmlns:dem="http://www.opengis.net/citygml/relief/2.0" gml:id="land">'
        "<dem:reliefComponent><dem:TINRelief><dem:tin><gml:TriangulatedSurface>"
        f"<gml:trianglePatches>{triangles}</gml:trianglePatches></gml:TriangulatedSurface>"
        "</dem:tin></dem:TINRelief></dem:reliefComponent></dem:ReliefFeature>",
    )
    return udx


def test_the_roads_of_a_city_model_are_edited_and_kept(udx_with_land, tmp_path):
    root = tmp_path / "place"
    m = roadgen.read_plateau(udx_with_land, area=(LATITUDE, LONGITUDE, 200.0), models=root)
    assert m.editable and len(m.tin_surface_ids()) == 1
    (road,) = m.roads()
    length = m.reference_line(road.id)[-1][0]
    project = Project(root, SceneManager(m, tile_size=50.0))
    project.commit("as read")
    first, digests = project.checkpoint(), m.element_digests()

    high = [(0, 5.0), (length / 2, 14.0), (length, 5.0)]
    with project.transaction():
        m.update_road(road.id, elevation=high)
        m.add_crosswalk(road, 0.1)
    m.validate()
    # It is over the land there, which it was not, and so on a bridge.
    assert len(m.structure_ids()) == 1
    # What the reading decided is still to be asked.
    assert any("LOD1" in note for note in m.read_warnings())
    m.write_read_trace(str(tmp_path / "read.trace.json"))
    project.commit("higher")

    again = Project.open(root)
    assert again.map.editable
    assert again.map.element_digests() == m.element_digests()
    again.map.remove_road(road.id)
    assert again.map.road_ids() == [] and len(again.map.tin_surface_ids()) == 1
    project.restore(first)
    assert m.element_digests() == digests


def test_street_furniture_is_put_on_the_lanes_and_can_be_moved(udx, tmp_path):
    faces = lambda *points: "".join(surface(face) for face in points)
    wall = lambda x, y0, y1: [(x, y0, 5), (x, y1, 5), (x, y1, 5.4), (x, y0, 5.4)]
    lamps = [wall(55, 3.2 - i / 5, 3 - i / 5) for i in range(6)]
    # Eastbound, on the left, stops at x = 40; the light is ahead and looks back at it.
    things = {
        "line": (1120, faces(box(39.6, 40, 0.2, 3.8, 0))),
        "light": (4900, faces(wall(55.3, 2.0, 3.2), *lamps)),
    }
    write(
        udx / "frn/53393652_frn_6697_op.gml",
        "</core:cityObjectMember><core:cityObjectMember>".join(
            f'<frn:CityFurniture xmlns:frn="http://www.opengis.net/citygml/cityfurniture/2.0" '
            f'gml:id="{name}"><frn:function>{code}</frn:function><frn:lod3Geometry>'
            f"<gml:MultiSurface>{shape}</gml:MultiSurface></frn:lod3Geometry></frn:CityFurniture>"
            for name, (code, shape) in things.items()
        ),
    )
    area = (LATITUDE, LONGITUDE, 200.0)
    m = roadgen.read_plateau(udx, area=area, models=tmp_path / "out")
    m.validate()
    kinds = {thing["kind"]: thing for thing in m.objects()}
    assert set(kinds) == {"stop_line", "traffic_light"}, m.read_warnings()
    light = kinds["traffic_light"]
    assert light["lanes"] == kinds["stop_line"]["lanes"]
    (model,) = [it for it in m.assets() if it["semantic_class"] == "traffic_light"]
    assert model["mode"] == "replace" and model["elements"] == [light["id"]]

    m.update_object(light["id"], position=(60.0, 3.0, 5.5))
    m.add_crosswalk_seen("mine", [(44, 4, 0), (44, -4, 0)], [(47, 4, 0), (47, -4, 0)])
    lane = m.roads()[0].lane(0)
    m.add_traffic_light_seen("mine", (60, 1, 5), (60, -1, 5), 0.4, [lane])
    again = roadgen.read_construction(m.construction())
    kept = {thing["id"]: thing for thing in again.objects()}
    assert len(kept) == 4 and kept == {thing["id"]: thing for thing in m.objects()}
    (left, right), = kept[light["id"]]["lines"]
    assert [(a + b) / 2 for a, b in zip(left, right)] == pytest.approx([60.0, 3.0, 5.5])
    with pytest.raises(ValueError, match="only a position"):
        m.update_object(light["id"], height=6.0)

    bare = roadgen.read_plateau(udx, area=area, furniture=False, vegetation=False)
    assert bare.objects() == []


def test_land_that_was_surveyed_is_not_generated_too(udx_with_land):
    area = (LATITUDE, LONGITUDE, 200.0)
    m = roadgen.read_plateau(udx_with_land, area=area)
    for shape in (
        lambda: m.set_ground_points([(0, 0, 4.0)]),
        lambda: m.generate_land(),
        lambda: m.add_hill([(-50, 60, 0), (50, 60, 0)], width=30, height=10),
    ):
        with pytest.raises(ValueError, match="terrain=False"):
            shape()
    m.validate()
    m = roadgen.read_plateau(udx_with_land, area=area, terrain=False)
    m.set_ground_points([(0, 60, 4.0)])
    m.validate()


def test_what_is_asked_for_is_what_is_read(udx):
    only = roadgen.read_plateau([str(udx / "bldg")], roads=False)
    assert only.road_ids() == [] and only.assets() == []
    with pytest.raises(ValueError, match="covers the area"):
        roadgen.read_plateau(udx, area=(43.0, 141.3, 200.0))
    with pytest.raises(ValueError, match="projection"):
        roadgen.read_plateau(udx, projection="polar")
