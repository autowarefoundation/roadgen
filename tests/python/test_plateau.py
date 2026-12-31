"""Reading Project PLATEAU CityGML from Python; what is read is tested in Rust."""

import math

import pytest

import roadgen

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


def test_what_is_asked_for_is_what_is_read(udx):
    only = roadgen.read_plateau([str(udx / "bldg")], roads=False)
    assert only.road_ids() == [] and only.assets() == []
    with pytest.raises(ValueError, match="covers the area"):
        roadgen.read_plateau(udx, area=(43.0, 141.3, 200.0))
    with pytest.raises(ValueError, match="projection"):
        roadgen.read_plateau(udx, projection="polar")
