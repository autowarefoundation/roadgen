"""The scene in a Blender that is there: kept up with the map, and rendered.

Skipped without the `bpy` package. Everything is in one process, as it is when used."""

import math

import pytest

import roadgen
from roadgen.detail import Detail
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach

bpy = pytest.importorskip("bpy")
numpy = pytest.importorskip("numpy")

from roadgen import blender  # noqa: E402

SIGN = "object/trafficsign/main_0/end/stop"


def box(size=1.0, height=2.0, color="#a04020"):
    model = Model("box")
    model.box((-size, -size, 0), (size, size, height), model.material("Paint", color))
    return model


@pytest.fixture
def town(tmp_path):
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    main = m.add_road(
        start=(0, 0, 0),
        end=(100, 0, 0),
        lanes=[
            roadgen.Lane(3.5, "forward", left_marking="broken"),
            roadgen.Lane(2.0, "forward", type_="sidewalk", height=(0.15, 0.15)),
            roadgen.Lane(3.5, "backward"),
        ],
        name="main",
    )
    m.add_traffic_sign(main.lane(0), "stop")
    m.fix_ground()
    for name, x in (("a", 30), ("b", 40)):
        attach(m, name, box(), position=(x, 10, 0), semantic_class="building")
    return m


@pytest.fixture
def scene(town):
    return blender.import_map(town, clear=True, tile_size=50.0)


def down(name="down", centre=(35, 5, 0), extent=(40, 20)):
    return blender.bev_camera(name, centre, extent, 0.25)


def fingerprint():
    """Everything of Blender's that is somebody's to look at, by name."""
    out = {}
    for thing in bpy.data.objects:
        held = [
            thing.name,
            tuple(tuple(row) for row in thing.matrix_world),
            thing.data and thing.data.name,
        ]
        if thing.type == "MESH":
            co = numpy.empty(len(thing.data.vertices) * 3, "f4")
            thing.data.vertices.foreach_get("co", co)
            held += [
                co.tobytes(),
                tuple(slot.material and slot.material.name for slot in thing.material_slots),
            ]
        out[thing.get("roadgen_id", thing.name)] = out.get(
            thing.get("roadgen_id", thing.name), ()
        ) + tuple(held)
    return out


def test_everything_is_there_and_says_what_it_is(scene):
    assert {t.get("roadgen_id") for t in bpy.data.objects} >= set(scene.state.objects)
    road = scene.object("road/lane/main/0@0_-1")
    assert road["roadgen_class"] == "road" and road["roadgen_tile"] == "0_-1"
    assert road.users_collection[0].name == "RoadGen Tile 0_-1 Roads"
    assert scene.object("asset/a").users_collection[0].name == "RoadGen Tile 0_0 Assets"
    # Where the map has it, to a millimetre, whatever its own origin is.
    corners = [road.matrix_world @ v.co for v in road.data.vertices]
    low, high = scene.state.objects["road/lane/main/0@0_-1"]["bounds"]
    assert min(c.x for c in corners) == pytest.approx(low[0], abs=1e-3)
    assert max(c.y for c in corners) == pytest.approx(high[1], abs=1e-3)


def test_the_ways_through_a_level_junction_are_not_drawn_black(tmp_path):
    from PIL import Image

    town = roadgen.Map("crossing")
    junction = town.add_junction("x")
    lanes = [roadgen.Lane(3.5, "backward"), roadgen.Lane(3.5, "forward")]
    ends = {"w": ((-60, 0), (-12, 0)), "e": ((12, 0), (60, 0)), "n": ((0, 12), (0, 60))}
    w, e, n = (
        town.add_road(name=name, start=(*a, 0), end=(*b, 0), lanes=lanes)
        for name, (a, b) in ends.items()
    )
    for a, b in ((w, e), (w, n), (e, n)):
        town.connect(a, b, junction=junction)
    scene = blender.import_map(town, clear=True)
    bpy.context.view_layer.update()
    before = fingerprint()
    camera = down("above", (0, 1, 0), (16, 12))
    scene.render(tmp_path, [camera], passes=("rgb",), samples=4)
    image = Image.open(tmp_path / "above_rgb.png").convert("L")
    assert (numpy.asarray(image) < 40).mean() < 0.01
    # And everything is where it was.
    assert fingerprint() == before
    scene.close()


def test_assets_of_one_file_are_one_mesh(town, tmp_path):
    shared = tmp_path / "assets" / "a.glb"
    for number in range(5):
        town.add_asset("tree%d" % number, shared, position=(number * 5, 30, 0))
    scene = blender.import_map(town, clear=True)
    meshes = {scene._parts("asset/tree%d" % n)[0].data.name for n in range(5)}
    assert len(meshes) == 1


def test_a_scene_has_the_picture_of_a_model_as_it_is_now(town, tmp_path):
    folder = tmp_path / "wall"
    folder.mkdir()
    (folder / "wall.obj").write_text(
        "mtllib wall.mtl\nusemtl Wall\nv 0 0 0\nv 1 0 0\nv 1 0 1\n"
        "vt 0 0\nvt 1 0\nvt 1 1\nf 1/1 2/2 3/3\n"
    )
    (folder / "wall.mtl").write_text("newmtl Wall\nKd 1 1 1\nmap_Kd wall.png\n")

    def paint(color):
        blender._write_png(folder / "wall.png", numpy.full((2, 2, 3), color) * 255)

    def shown():
        material = scene._parts("asset/wall")[0].material_slots[0].material
        (image,) = [n.image for n in material.node_tree.nodes if n.type == "TEX_IMAGE"]
        return tuple(round(value) for value in image.pixels[:3])

    paint((1, 0, 0))
    town.add_asset("wall", "wall/wall.obj", position=(5, 20, 0))
    scene = blender.import_map(town, clear=True)
    assert shown() == (1, 0, 0)
    paint((0, 0, 1))
    town.update_asset("wall", file="wall/wall.obj")
    assert set(scene.update().ids()) == {"asset/wall"}
    assert shown() == (0, 0, 1)


def test_a_scene_has_what_its_cameras_need_and_all_of_it_when_asked(town, tmp_path):
    blender._write_png(tmp_path / "wall.png", numpy.full((64, 32, 3), 200))
    model = Model("wall")
    paint = model.material("Paint", image=tmp_path / "wall.png")
    model.box((-1, -1, 0), (1, 1, 3), paint)
    for number in range(4):
        model.cylinder((0, 0, 3 + number), 1.0, 1.0, paint, segments=96)
    attach(town, "far", model, directory=tmp_path, position=(90, 20, 0), heading=0.0)
    near = Transform((0, 1.75, 1.5), (0.5, -0.5, 0.5, -0.5))
    view = Camera("front", 200, 100, 200.0, 200.0, 99.5, 49.5, near)
    detail = Detail(reach=200.0, distances=(100, 200, 1e6), texture_size=16)
    scene = blender.import_map(town, clear=True, tile_size=50.0, detail=detail)
    whole = set(scene.state.objects)
    numbers = dict(scene.numbers.objects)

    def drawn():
        part = scene._parts("asset/far")[0]
        nodes = part.material_slots[0].material.node_tree.nodes
        (image,) = [n.image for n in nodes if n.type == "TEX_IMAGE"]
        return len(part.data.polygons), tuple(image.size)

    faces, size = drawn()
    assert size == (8, 16)
    scene.set_camera("front", camera=view)
    scene.update()
    assert scene.state.objects["asset/far"]["level"] == "low"
    assert drawn()[0] < faces / 3
    with scene.whole():
        assert drawn() == (faces, (32, 64))
        assert set(scene.state.objects) == whole
        assert scene.manager.detail is detail and not scene.update()
    assert drawn()[0] < faces / 3 and drawn()[1] == (8, 16)
    # The levels of a model have one picture between them.
    assert len([i for i in bpy.data.images if i.get("roadgen_picture")]) == 1
    # The other way, there is nothing of it; and then it has its number again.
    away = Transform((-150, 1.75, 1.5), (0.5, -0.5, -0.5, 0.5))
    scene.set_camera("front", camera=Camera("front", 200, 100, 200, 200, 99.5, 49.5, away))
    scene.update()
    assert "asset/far" not in scene.state.objects
    assert not [t for t in bpy.data.objects if t.get("roadgen_id") == "asset/far"]
    scene.set_camera("front", camera=view)
    scene.update()
    assert scene.numbers.objects["asset/far"] == numbers["asset/far"]
    # In a file it is what it was.
    scene.save(tmp_path / "town.blend")
    again = blender.open_scene(tmp_path / "town.blend", town)
    assert again.manager.detail == detail
    assert not again.update()


def test_an_update_touches_what_changed_and_nothing_else(town, scene):
    mine = bpy.data.objects.new("mine", bpy.data.meshes.new("mine"))
    bpy.context.scene.collection.objects.link(mine)
    bpy.context.view_layer.update()
    before = fingerprint()
    town.update_asset("a", position=(31, 11, 0))
    patch = scene.update()
    bpy.context.view_layer.update()
    after = fingerprint()
    assert set(patch.ids()) == {"asset/a"}
    assert {name for name in after if after[name] != before.get(name)} == {"asset/a"}
    assert before.keys() == after.keys()
    assert scene.object("asset/a").location.x == 31
    assert not scene.update()


def test_what_is_swapped_out_is_let_go(town, scene):
    count = lambda: (len(bpy.data.meshes), len(bpy.data.materials), len(bpy.data.objects))  # noqa: E731
    before = count()
    for height in (3.0, 4.0, 5.0):
        attach(town, "a", box(height=height), position=(30, 10, 0), semantic_class="building")
        assert scene.update().ids("REPLACE_ASSET") == ["asset/a"]
        assert count() == before
    town.remove_asset("a")
    scene.update()
    assert "asset/a" not in {t.get("roadgen_id") for t in bpy.data.objects}


def test_the_scene_kept_up_is_the_scene_made_anew(town, scene, tmp_path):
    town.update_lane("lane/main/0", width=[(0, 3.5), (50, 4.5), (100, 3.5)])
    attach(town, "stop", box(0.3), elements=[SIGN])
    town.update_asset("b", position=(45, 12, 0))
    scene.update()
    kept = scene.render(tmp_path / "kept", [down()], passes=("depth", "semantic", "element"))
    scene = blender.import_map(town, clear=True, tile_size=50.0)
    new = scene.render(tmp_path / "new", [down()], passes=("depth", "semantic", "element"))
    assert kept["revision"] == new["revision"]
    for name in ("down_depth.npy", "down_element.npy"):
        numpy.testing.assert_array_equal(
            numpy.load(tmp_path / "kept" / name), numpy.load(tmp_path / "new" / name)
        )
    semantic = [(tmp_path / f / "down_semantic.png").read_bytes() for f in ("kept", "new")]
    assert semantic[0] == semantic[1]


def test_what_somebody_deleted_or_renamed_is_found(scene):
    scene.object("asset/a").name = "a house"
    assert not scene.update()
    assert scene.object("asset/a").name == "a house"
    bpy.data.objects.remove(scene.object("asset/a"))
    assert scene.update().ids() == ["asset/a"]
    assert scene.object("asset/a") is not None


def test_a_patch_for_another_state_is_made_one_for_this(town, scene):
    town.update_asset("a", position=(31, 10, 0))
    missed = scene.manager.update()
    town.update_asset("b", position=(41, 10, 0))
    patch = scene.manager.update()
    done = scene.apply(patch)
    assert set(done.ids()) == {"asset/a", "asset/b"} and patch.ids() == ["asset/b"]
    assert not scene.apply(patch)
    assert not scene.apply(done)
    assert missed.after == patch.before


def test_the_sky_changes_and_no_mesh_does(town, scene, tmp_path):
    revision, before = town.surface_revision, fingerprint()
    patch = scene.set_environment("sunset", sun_elevation_deg=10)
    assert patch.counts() == {"UPDATE_ENVIRONMENT": 1}
    after = fingerprint()
    del before["RoadGen Sun"], after["RoadGen Sun"]
    assert before == after and town.surface_revision == revision
    assert not scene.set_environment(sun_elevation_deg=10)
    scene.set_environment("night")
    assert "RoadGen Sun" not in bpy.data.objects
    assert len([w for w in bpy.data.worlds if w.get("roadgen_world")]) == 1


def test_the_masks_are_of_what_is_there(scene, tmp_path):
    done = scene.render(tmp_path, [down()], passes=blender.PASSES)
    load = lambda name: numpy.load(tmp_path / ("down_%s.npy" % name))  # noqa: E731
    # The middle of asset a, two metres up, 200 over the ground the camera hangs.
    row, column = int((15 - 10) / 0.25), int((30 - 15) / 0.25)
    assert load("depth")[row, column] == pytest.approx(198.0, abs=1e-3)
    assert load("normal")[row, column] == pytest.approx((0, 0, 1), abs=1e-3)
    names = {held["instance"]: held["id"] for held in done["objects"]}
    assert names[load("instance")[row, column]] == "asset/a"
    # And the lane under y = -1.
    element = load("element")[int((15 + 1) / 0.25), column]
    assert done["elements"][element - 1] == "lane/main/0"


def test_a_camera_sees_a_point_where_the_frames_have_it(town, scene, tmp_path):
    camera = Camera(
        "odd", 320, 200, 300, 360, 100, 120, pose=Transform.looking_at((20, 0, 5), (30, 9, 1))
    )
    scene.render(tmp_path, [camera], passes=("depth", "instance"))
    u, v, _ = camera.project((29, 9, 2))
    depth = numpy.load(tmp_path / "odd_depth.npy")
    eye, ray = camera.ray(int(u) + 3, int(v) + 3)
    forward = camera.pose.rotation()
    along = sum(r * row[2] for r, row in zip(ray, forward))
    far = depth[int(v) + 3, int(u) + 3] / along
    # On one of the two faces of the box that are towards the camera.
    point = [e + far * r for e, r in zip(eye, ray)]
    assert min(abs(point[0] - 29), abs(point[1] - 9)) < 2e-3


def test_an_overlay_is_seen_where_it_was_laid(town, scene, tmp_path):
    from roadgen.blender import _write_png

    # Green at the top, blue at the bottom.
    pixels = numpy.zeros((8, 8, 3))
    pixels[:4, :, 1] = pixels[4:, :, 2] = 255
    _write_png(tmp_path / "paint.png", pixels)
    scene.set_environment(sun=False, zenith=(1, 1, 1), horizon=(1, 1, 1))
    scene.manager.set_overlay("paint", tmp_path / "paint.png", (30, -1.5), (4, 2), heading=0.0)
    patch = scene.update()
    assert set(patch.counts()) == {"UPDATE_TEXTURE"}
    scene.render(tmp_path, [down()], passes=("rgb",), samples=4)
    seen = scene._pixels(str(tmp_path / "down_rgb.png"))
    at = lambda x, y: seen[int((15 - y) / 0.25), int((x - 15) / 0.25), :3]  # noqa: E731
    # Its top is towards the east.
    assert at(30.6, -1.5).argmax() == 1 and at(29.4, -1.5).argmax() == 2
    assert numpy.ptp(at(32.0, -1.5)) < 0.1


def test_fog_is_thicker_farther_away(scene, tmp_path):
    camera = Camera("far", 64, 48, 60, pose=Transform.looking_at((0, 0, 3), (100, 0, 0)))
    scene.set_environment("clear", fog_density=0.03, fog_color=(1, 0, 0))
    scene.render(tmp_path, [camera], passes=("rgb",), samples=2)
    seen = scene._pixels(str(tmp_path / "far_rgb.png"))
    assert seen[10, 32, 0] > 0.95 and seen[10, 32, 1] < 0.05  # the sky
    assert seen[47, 32, 1] > 0.1  # the road beneath


def test_a_scene_is_taken_up_where_it_was_left(town, scene, tmp_path):
    scene.set_camera("front", camera=Camera("front", 64, 48, 60))
    scene.manager.set_look("asset/b", color=(0, 1, 0))
    scene.update()
    scene.save(tmp_path / "scene.blend")
    blender._clear(bpy)
    again = blender.open_scene(tmp_path / "scene.blend", town)
    assert not again.update() and list(again.cameras) == ["front"]
    town.update_asset("a", position=(33, 10, 0))
    assert again.update().ids() == ["asset/a"]


def test_a_folder_is_followed(town, tmp_path):
    from roadgen.scene import SceneManager

    manager = SceneManager(town, tile_size=50.0)
    manager.update().state.write(tmp_path / "scene")
    scene = blender.load(tmp_path / "scene")
    town.update_asset("a", position=(33, 10, 0))
    manager.update().state.write(tmp_path / "scene")
    assert scene.sync(tmp_path / "scene").ids() == ["asset/a"]
    with pytest.raises(blender.BlenderError):
        scene.update()


def test_a_blender_is_started_for_a_folder(town, tmp_path):
    from roadgen.scene import SceneManager

    SceneManager(town).update().state.write(tmp_path / "scene")
    done = blender.render(tmp_path / "scene", [down()], tmp_path / "out", passes=("semantic",))
    assert done["renders"][0]["files"] == {"semantic": "down_semantic.png"}
    with pytest.raises(blender.BlenderError):
        blender.render(tmp_path / "nothing", [down()], tmp_path / "out")


def test_a_cube_is_the_sky_all_round(scene, tmp_path):
    from roadgen.blender import _write_png

    colors = {
        "px": (255, 0, 0),
        "nx": (0, 255, 255),
        "py": (0, 255, 0),
        "ny": (255, 0, 255),
        "pz": (0, 0, 255),
        "nz": (255, 255, 0),
    }
    (tmp_path / "cube").mkdir()
    for name, color in colors.items():
        _write_png(tmp_path / "cube" / (name + ".png"), numpy.full((8, 8, 3), color))
    scene.set_environment(skybox=str(tmp_path / "cube"), sun=False, ambient_strength=0.0)
    towards = {
        "px": (1, 0, 0.3),
        "nx": (-1, 0, 0.3),
        "py": (0, 1, 0.3),
        "ny": (0, -1, 0.3),
        "pz": (0.05, 0, 1),
    }
    cameras = [
        Camera(name, 16, 16, 60, pose=Transform.looking_at((50, 0, 50), [50 + x, y, 50 + z]))
        for name, (x, y, z) in towards.items()
    ]
    scene.render(tmp_path, cameras, passes=("rgb",), samples=1)
    for name in towards:
        seen = scene._pixels(str(tmp_path / ("%s_rgb.png" % name)))[8, 8, :3] * 255
        assert seen == pytest.approx(colors[name], abs=3), name
    # Turned a quarter clockwise, the north is in the east.
    scene.set_environment(rotation_deg=90)
    scene.render(tmp_path, cameras[:1], passes=("rgb",), samples=1)
    seen = scene._pixels(str(tmp_path / "px_rgb.png"))[8, 8, :3] * 255
    assert seen == pytest.approx(colors["py"], abs=3)


def test_a_model_made_in_blender_is_an_asset(town, scene, tmp_path):
    def post(bpy, height):
        bpy.ops.mesh.primitive_cylinder_add(radius=0.1, depth=height, location=(0, 0, height / 2))

    blender.model_asset(post, tmp_path / "post.glb", 3.0)
    town.add_asset("post", tmp_path / "post.glb", position=(10, 10, 0))
    [mesh] = town.asset_meshes(["post"])
    assert mesh.bounds[1][2] == pytest.approx(3.0) and math.isclose(
        mesh.bounds[0][2], 0, abs_tol=1e-6
    )


@pytest.mark.parametrize("kind", ["fbx", "usda", "obj"])
def test_what_blender_reads_is_made_a_glb(town, tmp_path, kind):
    from roadgen.blender import _clear, _export, _import  # noqa: F401

    _clear(bpy)
    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(0, 0, 1))
    source = str(tmp_path / ("cube." + kind))
    if kind == "fbx":
        bpy.ops.export_scene.fbx(filepath=source)
    elif kind == "obj":
        bpy.ops.wm.obj_export(filepath=source, forward_axis="Y", up_axis="Z")
    else:
        bpy.ops.wm.usd_export(filepath=source)
    blender.convert(source, tmp_path / "cube.glb")
    town.add_asset("cube", tmp_path / "cube.glb", position=(10, 10, 0))
    [mesh] = town.asset_meshes(["asset/cube"])
    low, high = mesh.bounds
    assert low == pytest.approx((9, 9, 0), abs=1e-5) and high == pytest.approx(
        (11, 11, 2), abs=1e-5
    )


def test_photographs_are_seen_again_where_they_were_taken(town, tmp_path):
    """Blender's own picture of a painted scene, laid on the plain one, is Blender's
    picture of that: the camera, the meshes and the overlays are all of one frame."""
    pytest.importorskip("PIL")
    from roadgen.appearance import Appearance, Observation

    town.add_building("hall", [(20, 10, 0), (28, 10, 0), (28, 18, 0), (20, 18, 0)], height=6.0)
    light = dict(sun=False, zenith=(1, 1, 1), horizon=(1, 1, 1))
    scene = blender.import_map(town, clear=True, tile_size=50.0)
    scene.set_environment(**light)
    pixels = numpy.zeros((6, 8, 3))
    pixels[:3, :4] = (200, 40, 40)
    pixels[:3, 4:] = (40, 200, 40)
    pixels[3:, :4] = (40, 40, 200)
    pixels[3:, 4:] = (190, 190, 30)
    blender._write_png(tmp_path / "paint.png", pixels)
    paint = tmp_path / "paint.png"
    scene.manager.set_overlay("road", paint, (24, 0), (6, 3))
    scene.manager.set_overlay(
        "wall", paint, (24, 10, 3), (6, 4), normal=(0, -1, 0), classes=["building"], reach=0.5
    )
    scene.update()
    eye = Camera("eye", 240, 180, 150, pose=Transform.looking_at((23, -7, 4), (24, 6, 1)))
    scene.render(tmp_path / "painted", [eye], passes=("rgb",), samples=16)
    painted = scene._pixels(str(tmp_path / "painted" / "eye_rgb.png"))[..., :3]

    scene.manager.overlays.clear()
    look = Appearance(scene.manager, tmp_path / "look")
    look.add_ground("ground", (24, 0), (5, 2.5), pixel=0.05)
    look.add_wall("front", (24, 10, 3), (5, 3.5), normal=(0, -1, 0), pixel=0.05)
    seen = look.observe(Observation(eye, tmp_path / "painted" / "eye_rgb.png"))
    assert set(seen) == {"ground", "front"}
    look.apply()
    assert set(scene.update().counts()) == {"UPDATE_TEXTURE"}
    scene.render(tmp_path / "again", [eye], passes=("rgb",), samples=16)
    again = scene._pixels(str(tmp_path / "again" / "eye_rgb.png"))[..., :3]
    # The colours are lit a second time, so it is which is which that is compared.
    # On the wall, between its windows.
    places = [(x, y, 0) for x in (22.5, 25.5) for y in (0.7, -0.7)]
    places += [(x, 10, z) for x in (22, 26) for z in (3.5, 2.5)]
    for x, y, z in places:
        u, v, _ = eye.project((x, y, z))
        one, two = painted[round(v), round(u)], again[round(v), round(u)]
        assert numpy.ptp(one) > 0.15
        assert (one > one.mean()).tolist() == (two > two.mean()).tolist(), (x, y, z)


def test_every_kind_of_picture_is_laid_on(town, tmp_path):
    light = dict(sun=False, zenith=(1, 1, 1), horizon=(1, 1, 1))
    scene = blender.import_map(town, clear=True, tile_size=50.0)
    scene.set_environment(**light)
    white, east = tmp_path / "white.png", tmp_path / "east.png"
    blender._write_png(white, numpy.full((4, 4, 3), 255))
    # Towards the top of the picture, which is laid with its top to the east.
    blender._write_png(east, numpy.broadcast_to((128, 218, 218), (4, 4, 3)))
    place = dict(position=(30, -1.5), size=(4, 2), heading=0.0)
    scene.manager.set_overlay(
        "all", image=white, normal_image=east, metallic_image=white, roughness_image=white, **place
    )
    scene.update()
    scene.render(tmp_path, [down()], passes=("normal",))
    scene.manager.set_overlay("all", emission_image=white, **place)
    scene.set_environment(zenith=(0, 0, 0), horizon=(0, 0, 0))
    scene.update()
    scene.render(tmp_path, [down()], passes=("rgb",), samples=4)
    seen = scene._pixels(str(tmp_path / "down_rgb.png"))
    at = lambda x, y: seen[int((15 - y) / 0.25), int((x - 15) / 0.25), 0]  # noqa: E731
    assert at(30, -1.5) > 0.6 and at(34, -1.5) < 0.05
    scene.manager.set_look("road", metallic_image=white, opacity_image=white, emission_image=white)
    scene.update()
    scene.render(tmp_path, [down()], passes=("rgb",), samples=4)
    seen = scene._pixels(str(tmp_path / "down_rgb.png"))
    assert at(36, -1.5) > 0.6


def test_the_light_the_fog_and_the_picture_are_each_changed_alone(town, scene, tmp_path):
    def seen(name, **settings):
        scene.set_environment("clear", **{"sun": False, **settings})
        scene.render(tmp_path / name, [camera], passes=("rgb", "instance"), samples=32)
        rgb = scene._pixels(str(tmp_path / name / "eye_rgb.png"))[..., :3]
        numbers = numpy.load(tmp_path / name / "eye_instance.npy")
        return rgb[:40][numbers[:40] == 0].mean(axis=0), rgb[140:].mean(axis=(0, 1))

    camera = Camera("eye", 160, 160, 100, pose=Transform.looking_at((0, 0, 3), (30, 0, 1)))
    # Blender works out where things are when it is asked to.
    bpy.context.view_layer.update()
    before, revision = fingerprint(), town.surface_revision
    blue = tmp_path / "blue.png"
    blender._write_png(blue, numpy.full((8, 16, 3), (0, 0, 255)))
    sky, ground = seen("plain")
    lit_sky, lit = seen("lit", hdri=blue)
    assert numpy.abs(lit_sky - sky).max() < 0.02
    assert lit[2] > 5 * lit[0] and ground[2] < 2 * ground[0]
    back, ground_too = seen("back", skybox=blue, hdri=blue, ambient_strength=0.5)
    assert back[2] > 0.9 and ground_too[2] < lit[2]
    # A colder white makes all of it bluer.
    cold = seen("cold", white_balance_k=3500)[1]
    assert cold[2] / cold[0] > 1.3 * ground[2] / ground[0]
    soft = seen("soft", view_transform="AgX")[1]
    assert numpy.abs(soft - ground).max() > 0.02
    assert town.surface_revision == revision
    after = fingerprint()
    for held in (before, after):
        held.pop("RoadGen Sun", None)
    assert after == before


def test_a_volume_of_fog_takes_as_much_as_the_quick_one_says(town, scene, tmp_path):
    def road(name, **settings):
        # In no light but the box's own colour, to see what is left of it.
        dark = dict(sun=False, zenith=(0, 0, 0), horizon=(0, 0, 0), ground=(0, 0, 0))
        scene.set_environment("clear", **{**dark, **settings})
        scene.render(tmp_path / name, [camera], passes=("rgb", "instance"), samples=16)
        rgb = scene._pixels(str(tmp_path / name / "eye_rgb.png"))[..., :3]
        return blender._scene._linear(rgb)[80, 80]

    glow = tmp_path / "glow.png"
    blender._write_png(glow, numpy.full((2, 2, 3), 255))
    scene.manager.set_overlay("glow", None, (30, 1.75), (60, 30), emission_image=glow)
    scene.update()
    camera = Camera("eye", 160, 160, 100, pose=Transform.looking_at((10, 1.75, 30), (30, 1.75, 0)))
    clear = road("none")
    assert clear[0] > 0.9
    far = math.hypot(20, 30)
    thick = dict(fog_density=0.03, fog_height=60, fog_color=(0, 0, 0))
    for kind in ("depth", "volume"):
        left = road(kind, fog=kind, **thick)
        assert left[0] / clear[0] == pytest.approx(math.exp(-0.03 * far), abs=0.02)
    assert not [held for held in bpy.data.objects if "Fog" in held.name]
    assert not [held for held in bpy.data.materials if "Fog" in held.name]
