"""What is modelled joined to what is generated: where it stands, what is made between
the two, and what of the map is not touched by either."""

import json

import pytest

import roadgen
from roadgen.modeling import Model, attach

LIGHT = "object/trafficlight/main_0/end"
SIGN = "object/trafficsign/main_0/end/stop"


def box(size=1.0, height=2.0):
    model = Model("box")
    model.box((-size, -size, 0), (size, size, height), model.material("Paint", "#a04020"))
    return model


@pytest.fixture
def town(tmp_path):
    """A road at one height, and land that falls a metre in ten away from it."""
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    main = m.add_road(
        start=(0, 0, 5),
        end=(100, 0, 5),
        lanes=[roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")],
        name="main",
    )
    m.add_traffic_sign(main.lane(0), "stop")
    light = m.add_traffic_light(main.lane(0))
    m.add_traffic_light_rule([light], [main.lane(0)])
    slope = [(x, y, 5 - 0.1 * (y - 5)) for x in range(-20, 121, 5) for y in range(10, 81, 5)]
    m.set_ground_points(slope)
    return m


def ground(y):
    return 5 - 0.1 * (y - 5)


def put(m, mode, z, **settings):
    attach(
        m,
        "it",
        box(),
        position=(50, 40, z),
        semantic_class="building",
        attachment=roadgen.Attachment(mode, **settings),
    )
    [contact] = m.contacts().values()
    return contact, m.asset_meshes(["it"])


def test_an_asset_with_no_attachment_stays_and_its_gap_is_told(town):
    attach(town, "it", box(), position=(50, 40, 3.0), semantic_class="building")
    contact = town.contacts()["asset/it"]
    assert contact["gap"] == pytest.approx(3.0 - ground(40), abs=1e-6)
    assert contact["position"] == (50, 40, 3.0) and not contact["joined"]
    assert contact["grounds"] == ["terrain/tin/land"]


@pytest.mark.parametrize("z", [0.0, 3.0])
def test_snapped_it_stands_on_the_ground_from_above_or_below(town, z):
    contact, [mesh] = put(town, "snap_to_surface", z)
    assert contact["position"][2] == pytest.approx(ground(40), abs=1e-6)
    assert mesh.bounds[0][2] == pytest.approx(ground(40), abs=1e-6)
    # The placement that was stated is still the one the map has.
    assert town.asset("it")["position"] == (50, 40, z)


@pytest.mark.parametrize("mode", ["extend_to_surface", "foundation"])
def test_what_stands_on_a_slope_reaches_it_all_round(town, mode):
    contact, [own, join] = put(town, mode, 3.0)
    assert contact["position"] == (50, 40, 3.0)
    assert join.generation == "join" and join.asset == "asset/it"
    low, high = join.bounds
    # From the foot of the model to below the lowest of the ground under it.
    assert high[2] == pytest.approx(3.0, abs=1e-6)
    assert low[2] <= ground(41) + 1e-6
    assert own.bounds[0][2] == pytest.approx(3.0)


def test_a_gap_that_is_allowed_is_left(town):
    contact, meshes = put(town, "extend_to_surface", ground(40) + 0.02, tolerance=0.2)
    assert len(meshes) == 1 and not contact["joined"]


def test_blended_ground_has_the_ground_s_own_edge(town):
    numpy = pytest.importorskip("numpy")
    _, [_, join] = put(town, "blend_surface", 2.2, width=6.0)
    points = numpy.array(join.vertices)
    [land] = [m for m in town.meshes() if m.semantic_class == "terrain"]
    held = numpy.array(land.vertices)
    far = numpy.hypot(points[:, 0] - 50, points[:, 1] - 40) > 6.5
    assert far.any()
    # Every vertex of its rim is one of the ground's: there is no crack.
    for point in points[far]:
        assert numpy.abs(held - point).max(axis=1).min() < 1e-9
    # And the ground is not under it as well.
    centre = numpy.array(land.vertices)[numpy.array(land.triangles)].mean(axis=1)
    assert not (numpy.hypot(centre[:, 0] - 50, centre[:, 1] - 40) < 3.0).any()


def test_projected_it_lies_on_the_ground(town):
    mat = Model("mat")
    paint = mat.material("Paint", "#ffffff")
    for x in range(-3, 3):
        for y in range(-3, 3):
            mat.box((x, y, 0), (x + 1, y + 1, 0.01), paint)
    attach(
        town,
        "mat",
        mat,
        position=(50, 40, 9.0),
        semantic_class="road_marking",
        attachment=roadgen.Attachment("project_to_surface"),
    )
    [mesh] = town.asset_meshes()
    for _, y, z in mesh.vertices:
        assert -1e-6 <= z - ground(y) <= 0.05


def test_an_attachment_that_is_none_is_refused(town):
    with pytest.raises(ValueError, match="glue"):
        roadgen.Attachment("glue")
    with pytest.raises(ValueError):
        roadgen.Attachment("foundation", target="moon")
    held = roadgen.Attachment("foundation", target="terrain", width=0.5, cut=True)
    assert roadgen.Attachment(**held.to_dict()) == held


def test_attachments_and_components_survive_the_protobuf(town, tmp_path):
    put(town, "foundation", 3.0, width=0.4)
    attach(town, "pole", box(0.1, 5.0), elements=[LIGHT], component="pole")
    town.export_proto(tmp_path / "town.pb")
    read = roadgen.read_proto(tmp_path / "town.pb")
    read.asset_root = town.asset_root
    assert read.assets() == town.assets()
    assert [m.digest for m in read.asset_meshes()] == [m.digest for m in town.asset_meshes()]


def test_one_part_of_a_light_is_replaced_and_the_rest_is_generated(town):
    whole = town.meshes(elements=[LIGHT])
    brief = town.brief(LIGHT, component="pole")
    assert brief["high"][2] > 3 and brief["high"][0] - brief["low"][0] < 1
    attach(town, "pole", box(0.1, brief["high"][2]), elements=[LIGHT], component="pole")
    rest = town.meshes(elements=[LIGHT])
    count = lambda meshes: sum(mesh.triangle_count for mesh in meshes)  # noqa: E731
    assert 0 < count(rest) < count(whole)
    assert town.generation(LIGHT) == "hybrid"
    attach(town, "w", box(), elements=[LIGHT], component="wheel", position=(0, 0, 0))
    with pytest.raises(ValueError, match="wheel"):
        town.meshes()


def test_no_model_changes_what_the_roads_and_the_rules_are(town, tmp_path):
    def written(name):
        folder = tmp_path / name
        folder.mkdir()
        town.export_opendrive(folder / "map.xodr", trace=False)
        town.export_lanelet2(folder / "map.osm", trace=False)
        return [(folder / file).read_bytes() for file in ("map.xodr", "map.osm")]

    before = written("before")
    put(town, "blend_surface", 2.2)
    attach(town, "head", box(0.2, 1.0), elements=[LIGHT], component="head")
    attach(town, "stop", box(0.3), elements=[SIGN])
    assert written("after") == before


def test_carla_has_the_parts_the_joins_and_the_signal(town, tmp_path):
    put(town, "foundation", 3.0)
    town.export_carla(tmp_path, name="Town")
    read = lambda: json.loads(next(tmp_path.rglob("furniture.manifest")).read_text())  # noqa: E731
    before = read()
    assert {held["id"] for held in before["assets"]} == {"asset/it", "join/asset/it"}
    attach(town, "pole", box(0.1, 5.0), elements=[LIGHT], component="pole")
    town.export_carla(tmp_path, name="Town")
    # The pole is the light's own, so it is the same light at the same place.
    [light], [same] = before["lights"], read()["lights"]
    assert light == same and light["object"] == LIGHT
