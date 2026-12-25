"""What is modelled joined to what is generated: where it stands, what is made between
the two, and what of the map is not touched by either."""

import json

import pytest

import roadgen
from roadgen.modeling import Model, attach
from roadgen.scene import SceneManager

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
    assert same.pop("model") == "asset/pole"
    assert light == same and light["object"] == LIGHT


# Several anchors, each to its own


GANTRY = {"left": (0, -6, 0), "right": (0, 6, 0)}


def gantry(clearance=6.0):
    """Two legs twelve metres apart and a beam across the top of them."""
    model = Model("gantry")
    steel = model.material("Steel", "#808488")
    for y in (-6, 6):
        model.box((-0.2, y - 0.2, 0), (0.2, y + 0.2, clearance), steel)
    model.box((-0.2, -6.2, clearance), (0.2, 6.2, clearance + 0.5), steel)
    return model


def sheet(corners):
    """One face of two triangles, open all round."""
    model = Model("sheet")
    model.add(corners, [(0, 1, 2, 3)], model.material("Paint", "#a0a0a0"))
    return model


def of_kind(found, kind):
    return [held for held in found if held["kind"] == kind]


def test_each_leg_goes_down_to_the_ground_that_is_under_it(town):
    legs = [
        roadgen.Attachment("extend_to_surface", name=name, anchor=anchor)
        for name, anchor in GANTRY.items()
    ]
    # A name half way up a leg takes nothing of the leg.
    legs.append(roadgen.Attachment("mark", name="lamp", anchor=(0.1, -6, 3)))
    attach(
        town,
        "gantry",
        gantry(),
        position=(50, 30, 5.0),
        heading=0.0,
        semantic_class="structure",
        attachment=legs,
    )
    assert town.asset("gantry")["attachment"] == legs
    contact = town.contacts()["asset/gantry"]
    # What was measured stays where it was measured.
    assert contact["position"] == (50, 30, 5.0)
    left, right, _ = contact["anchors"]
    assert (left["name"], right["name"]) == ("left", "right")
    assert left["gap"] == pytest.approx(5 - ground(24), abs=1e-6)
    assert right["gap"] == pytest.approx(5 - ground(36), abs=1e-6)
    assert {left["outcome"], right["outcome"]} == {"met"}
    _, join = town.asset_meshes(["gantry"])
    for y in (24, 36):
        own = [at for at in join.vertices if abs(at[1] - y) < 1]
        assert max(at[0] for at in own) - min(at[0] for at in own) == pytest.approx(0.4)
        assert min(at[2] for at in own) < ground(y)
        assert min(at[2] for at in own) > ground(y) - 0.5
    # Nothing is made between the legs.
    assert not [at for at in join.vertices if 25 < at[1] < 35]
    assert not town.inspect_joins()


def test_a_sign_goes_where_the_gantry_it_hangs_on_does(town):
    hung = roadgen.Attachment("mark", name="hung", anchor=(0.2, 0, 6.0))
    snap = roadgen.Attachment("snap_to_surface", anchor=(0, -6, 0))
    attach(
        town,
        "a_sign",
        box(0.5, 1.0),
        position=(0, 0, 0),
        semantic_class="traffic_sign",
        attachment=roadgen.Attachment(
            "snap_to_surface", target="asset/gantry#hung", anchor=(-0.5, 0, 0.5)
        ),
    )
    # It is on the map before what it hangs on is, and says so.
    [anchor] = town.contacts()["asset/a_sign"]["anchors"]
    assert anchor["outcome"] == "no_target"
    [missing] = town.inspect_joins(["a_sign"])
    assert missing["kind"] == "missing_target" and missing["with"] == "asset/gantry#hung"
    attach(
        town,
        "gantry",
        gantry(),
        position=(50, 40, 9.0),
        semantic_class="structure",
        attachment=[hung, snap],
    )

    def hangs():
        contacts = town.contacts()
        x, y, z = contacts["asset/gantry"]["position"]
        assert z == pytest.approx(ground(y - 6))
        assert contacts["asset/a_sign"]["position"] == pytest.approx((x + 0.7, y, z + 5.5))
        assert contacts["asset/a_sign"]["grounds"] == ["asset/gantry"]

    hangs()
    town.update_asset("gantry", position=(60, 50, 0.0))
    hangs()
    manager = SceneManager(town)
    manager.update()
    assert "asset/a_sign" in manager.dependencies().dependents("asset/gantry")


def test_an_element_that_an_asset_is_drawn_in_place_of_is_the_asset(town):
    town.add_building("hall", [(40, 50, 0), (60, 50, 0), (60, 60, 0), (40, 60, 0)], height=9.0)
    attach(
        town,
        "new_hall",
        box(5.0, 4.0),
        elements=["building/hall"],
        position=(50, 55, 1.0),
        semantic_class="building",
    )
    for mode, z in (("snap_to_surface", 5.0), ("blend_surface", 5.5)):
        attach(
            town,
            "it",
            box(0.5),
            position=(50, 55, 5.5),
            attachment=roadgen.Attachment(mode, target="building/hall", cut=False),
        )
        contact = town.contacts()["asset/it"]
        assert contact["position"] == pytest.approx((50, 55, z))
        assert contact["grounds"] == ["asset/new_hall"]


def test_two_that_hang_on_each_other_are_refused(town):
    for name, other in (("a", "b"), ("b", "a")):
        attach(
            town,
            name,
            box(),
            position=(50, 40, 3),
            attachment=roadgen.Attachment("snap_to_surface", target="asset/" + other),
        )
    with pytest.raises(ValueError, match="joined to it"):
        town.contacts()


def test_of_two_roads_over_one_another_the_one_that_is_meant(tmp_path):
    m = roadgen.Map(name="levels")
    m.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    for name, z in (("low", 0.0), ("high", 8.0)):
        m.add_road(start=(0, 0, z), end=(60, 0, z), lanes=lanes, name=name)

    def snapped(z, target, y=-1.5):
        attach(
            m,
            "it",
            box(0.5),
            position=(30, y, z),
            attachment=roadgen.Attachment("snap_to_surface", target=target),
        )
        contact = m.contacts()["asset/it"]
        return contact["anchors"][0]["outcome"], contact["position"][2]

    # The nearest, unless one is named.
    assert snapped(1.0, "road") == ("met", 0.0)
    assert snapped(7.0, "road") == ("met", 8.0)
    assert snapped(1.0, "road/high") == ("met", 8.0)
    assert snapped(7.0, "road/low") == ("met", 0.0)
    # A lane is on its own side of the road only.
    sides = {snapped(7.0, "lane/low/0", y) for y in (-1.5, 1.5)}
    assert sides == {("met", 0.0), ("no_surface", 7.0)}


def test_what_is_put_on_a_wall_lies_against_it(town):
    town.add_building("hall", [(40, 50, 0), (60, 50, 0), (60, 60, 0), (40, 60, 0)], height=9.0)
    # The sign's back is its -x, and it looks south from in front of the wall.
    attach(
        town,
        "sign",
        box(0.4, 0.8),
        position=(50, 48.7, 4.0),
        heading=-1.5707963267948966,
        semantic_class="traffic_sign",
        attachment=roadgen.Attachment(
            "snap_to_surface", target="building", toward=(-1, 0, 0)
        ),
    )
    contact = town.contacts()["asset/sign"]
    assert contact["position"] == pytest.approx((50, 49.6, 4.0), abs=1e-6)
    assert contact["gap"] == pytest.approx(0.9, abs=1e-6)
    # Carried to it instead, with an arm as large as its back.
    arm = roadgen.Attachment(
        "extend_to_surface", target="building/hall", toward=(-1, 0, 0), depth=0.1
    )
    town.update_asset("sign", attachment=arm)
    _, join = town.asset_meshes(["sign"])
    assert join.bounds[0] == pytest.approx((49.6, 49.1, 4.0), abs=1e-6)
    assert join.bounds[1] == pytest.approx((50.4, 50.1, 4.8), abs=1e-6)
    assert not of_kind(town.inspect_joins(), "boundary_discontinuity")


def test_a_post_that_is_too_long_is_cut_off_at_the_ground(town):
    z = ground(40) - 1.0
    contact, [own] = put(town, "trim_to_surface", z)
    assert contact["position"][2] == z and not contact["joined"]
    assert contact["gap"] == pytest.approx(-1.0) and contact["anchors"][0]["left"] == 0
    for _, y, height in own.vertices:
        assert height > ground(y) - 1e-6
    # The top of it is still there, and what is cut is cut along the slope.
    assert own.bounds[1][2] == pytest.approx(z + 2)
    assert {round(v - ground(y), 6) for _, y, v in own.vertices if v < z + 2} == {0.0}


def test_the_foot_of_a_wall_is_carried_down_along_the_ground(town):
    # Five metres of wall down the slope, open below, up to 0.7 m over the land.
    top, foot = 4.0, 1.7
    wall = sheet([(0, 0, foot), (0, 5, foot), (0, 5, top), (0, 0, top)])
    attach(
        town,
        "wall",
        wall,
        position=(50, 40, 0),
        heading=0.0,
        semantic_class="wall",
        attachment=roadgen.Attachment("fill_gap", width=1.0),
    )
    contact = town.contacts()["asset/wall"]
    assert contact["anchors"][0]["outcome"] == "met"
    _, join = town.asset_meshes()
    for _, y, z in join.vertices:
        assert z == pytest.approx(foot) or z == pytest.approx(ground(y), abs=1e-6)
    assert not of_kind(town.inspect_joins(), "boundary_discontinuity")
    # Out of reach it is not done, and that is said.
    town.update_asset("wall", attachment=roadgen.Attachment("fill_gap", width=0.1))
    assert [held["kind"] for held in town.inspect_joins()].count("unmet") == 1


def test_one_length_of_wall_is_stitched_to_the_next(town):
    wall = sheet([(0, 0, 0), (4, 0, 0), (4, 0, 2), (0, 0, 2)])
    place = {"heading": 0.0, "semantic_class": "wall"}
    attach(town, "one", wall, position=(40, 30, 6), **place)
    attach(
        town,
        "two",
        wall,
        position=(44.3, 30.1, 6),
        attachment=roadgen.Attachment("stitch_boundary", target="asset/one", width=0.5),
        **place,
    )
    [anchor] = town.contacts()["asset/two"]["anchors"]
    assert anchor["outcome"] == "met"
    assert anchor["gap"] == pytest.approx((0.3**2 + 0.1**2) ** 0.5)
    [join] = [mesh for mesh in town.asset_meshes(["two"]) if mesh.generation == "join"]
    assert join.triangle_count == 2
    assert join.bounds[0] == pytest.approx((44, 30, 6))
    assert join.bounds[1] == pytest.approx((44.3, 30.1, 8))


def test_a_rail_goes_on_into_one_of_another_section(town):
    def rail(asset, size, x, **attachment):
        model = Model(asset)
        model.box((0, -size, 0), (4, size, 2 * size), model.material("Steel", "#909090"))
        attach(
            town,
            asset,
            model,
            position=(x, 30, 6),
            heading=0.0,
            semantic_class="guard_rail",
            attachment=roadgen.Attachment(**attachment),
        )

    rail("one", 0.1, 40, mode="mark", name="end", toward=(1, 0, 0))
    rail("two", 0.2, 45, mode="transition", target="asset/one#end", toward=(-1, 0, 0))
    [join] = [mesh for mesh in town.asset_meshes(["two"]) if mesh.generation == "join"]
    assert join.bounds[0] == pytest.approx((44, 29.8, 6))
    assert join.bounds[1] == pytest.approx((45, 30.2, 6.4))
    faults = town.inspect_joins(["two"])
    assert {held["kind"] for held in faults} <= {"floating"}
    with pytest.raises(ValueError, match="named"):
        town.update_asset("two", attachment=roadgen.Attachment("transition", target="asset/one"))
        town.contacts()


def test_what_is_wrong_with_how_a_thing_stands_is_told_in_numbers(town):
    def faults(z, y=40, attachment=(), size=1.0, **limits):
        attach(
            town,
            "it",
            box(size),
            position=(50, y, z),
            semantic_class="static",
            attachment=list(attachment),
        )
        return {held["kind"]: held for held in town.inspect_joins(**limits)}

    high = faults(ground(40) + 1.0)
    assert set(high) == {"floating"}
    # Its corner uphill is the lowest over the ground.
    assert high["floating"]["value"] == pytest.approx(0.9)
    assert high["floating"]["with"].startswith("terrain")
    assert faults(ground(40))["gap"]["value"] == pytest.approx(0.1)
    assert faults(ground(40) - 1)["penetration"]["value"] == pytest.approx(1.1)
    assert faults(ground(40) - 1, sunk=2.0) == {}
    # On the carriageway, whose other surfaces are level with it.
    road = faults(5.0, y=1)
    assert set(road) == {"road_intrusion"}
    assert road["road_intrusion"]["with"].startswith("road/lane/main/")
    assert faults(5.0 + 4.6, y=1, floating=9.0) == {}
    snapped = roadgen.Attachment("snap_to_surface")
    assert faults(9.0, attachment=[snapped], size=0.2) == {}


def test_paint_that_lies_in_the_ground_flickers_and_over_it_does_not(town):
    mat = sheet([(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)])
    kinds = []
    for anchor in ((0, 0, 0), (0, 0, -0.01)):
        attach(
            town,
            "mat",
            mat,
            position=(50, 40, 9.0),
            semantic_class="road_marking",
            attachment=roadgen.Attachment("project_to_surface", anchor=anchor),
        )
        kinds.append({held["kind"]: held["value"] for held in town.inspect_joins()})
    assert kinds[0] == {"z_fighting": pytest.approx(4.0, abs=0.05)}
    assert kinds[1] == {}


def test_a_steep_apron_is_a_fold_in_the_ground(town):
    put(town, "blend_surface", 3.5, width=0.5)
    [fold] = town.inspect_joins()
    assert fold["kind"] == "normal_discontinuity" and fold["value"] > 60
    assert fold["attachment"] == 0
    put(town, "blend_surface", 1.7, width=4.0)
    assert not town.inspect_joins()


def test_several_joins_survive_the_protobuf_and_the_construction(town, tmp_path):
    held = [
        roadgen.Attachment("extend_to_surface", name="a", anchor=(0, -6, 0), color=(1, 0, 0)),
        roadgen.Attachment("extend_to_surface", name="b", anchor=(0, 6, 0)),
        roadgen.Attachment("mark", name="c", toward=(1, 0, 0), target="road/main"),
    ]
    attach(town, "gantry", gantry(), position=(50, 40, 3.5), attachment=held)
    [_, join] = town.asset_meshes()
    assert len(join.materials) == 2
    town.export_proto(tmp_path / "town.pb")
    reads = [
        roadgen.read_proto(tmp_path / "town.pb"),
        roadgen.read_construction(town.construction()),
    ]
    for read in reads:
        read.asset_root = town.asset_root
        assert read.asset("gantry")["attachment"] == held
        assert [m.digest for m in read.asset_meshes()] == [m.digest for m in town.asset_meshes()]
    # As it was written when an asset had one or none.
    text = json.loads(town.construction())
    asset = find(text, "attachments")
    whole = asset.pop("attachments")
    for held in ("name", "toward"):
        del whole[0][held]
    asset["attachment"] = whole[0]
    old = roadgen.read_construction(json.dumps(text))
    assert old.asset("gantry")["attachment"].to_dict()["mode"] == "extend_to_surface"
    asset["attachment"] = None
    assert roadgen.read_construction(json.dumps(text)).asset("gantry")["attachment"] is None


def find(held, key):
    """The object in some JSON that has a key."""
    if isinstance(held, dict):
        if key in held:
            return held
        held = held.values()
    if isinstance(held, (list, dict)) or hasattr(held, "__iter__") and not isinstance(held, str):
        for part in held:
            found = find(part, key)
            if found is not None:
                return found
    return None


def test_an_asset_on_a_bridge_stands_on_its_deck_and_not_on_what_is_under_it(tmp_path):
    m = roadgen.Map(name="bridge")
    m.asset_root = tmp_path
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    m.add_road(start=(100, -80, 0), end=(100, 80, 0), lanes=lanes, name="under")
    over = m.add_road(start=(0, 0, 9), end=(200, 0, 9), lanes=lanes, name="over")
    m.add_bridge([(over.id, 60, 140)], pier_spacing=80.0)
    for name, z, modes in (
        ("post", 9.6, "snap_to_surface"),
        ("block", 9.5, "foundation"),
        ("below", 0.4, "snap_to_surface"),
    ):
        attach(
            m,
            name,
            box(0.4),
            position=({"post": 80, "block": 90, "below": 100}[name], 1.5, z),
            attachment=roadgen.Attachment(modes, target="road"),
        )
    contacts = m.contacts()
    assert {held["anchors"][0]["outcome"] for held in contacts.values()} == {"met"}
    assert contacts["asset/post"]["position"][2] == pytest.approx(9.0, abs=1e-6)
    assert contacts["asset/below"]["position"][2] == pytest.approx(0.0, abs=1e-6)
    [_, join] = m.asset_meshes(["block"])
    # From the foot down into the deck, and not to the road nine metres under it.
    assert join.bounds[1][2] == pytest.approx(9.5) and 8.0 < join.bounds[0][2] < 9.0
    kinds = {(held["asset"], held["kind"]) for held in m.inspect_joins()}
    assert not {kind for _, kind in kinds} & {"floating", "gap", "penetration", "unmet"}, kinds


def test_two_assets_that_stand_in_one_another_are_told(town):
    def put(name, x, model=None, z=ground(40), **settings):
        attach(
            town, name, model or box(), position=(x, 40, z), semantic_class="building", **settings
        )

    def faults():
        found = town.inspect_joins(sunk=9.0, floating=9.0)
        return {h["asset"]: h for h in found if h["kind"] == "overlap"}

    put("a", 50)
    put("b", 52.01)
    assert not faults()
    # 30 cm of the one in the other, which each of them is told of.
    town.update_asset("b", position=(51.7, 40, ground(40)))
    found = faults()
    assert found.keys() == {"asset/a", "asset/b"}
    assert found["asset/a"]["with"] == "asset/b" and found["asset/b"]["with"] == "asset/a"
    for held in found.values():
        assert held["value"] == pytest.approx(0.3, abs=0.01) and held["limit"] == 0.05
        assert 50.7 < held["position"][0] < 51.0
    assert not [h for h in town.inspect_joins(overlap=0.5) if h["kind"] == "overlap"]
    # One where the other is: no face of either is inside the other.
    town.update_asset("b", position=(50, 40, ground(40)))
    assert faults()["asset/a"]["value"] == pytest.approx(2.0, abs=0.1)
    # One that is let into what it is joined to is meant to be.
    town.update_asset(
        "b",
        position=(51.7, 40, ground(40)),
        attachment=roadgen.Attachment("snap_to_surface", target="asset/a", toward=(-1, 0, 0)),
    )
    assert not faults()


def test_a_sheet_has_nothing_inside_it(town):
    sheet = Model("sheet")
    roof = sheet.material("Roof", "#909090")
    sheet.add([(-3, -3, 1), (3, -3, 1), (3, 3, 1), (-3, 3, 1)], [(0, 1, 2), (0, 2, 3)], roof)
    for name, model in (("roof", sheet), ("under", box())):
        attach(town, name, model, position=(50, 40, ground(40)), semantic_class="building")
    assert "overlap" not in {held["kind"] for held in town.inspect_joins()}
