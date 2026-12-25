"""What a real lens does to a picture, there and back, and the passes through one."""

import math

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach

numpy = pytest.importorskip("numpy")

from roadgen import lens  # noqa: E402

BROWN = (-0.30, 0.12, 0.001, -0.0008, -0.02)
FISH = (-0.02, 0.003, -0.001, 0.0002)
KINDS = ("rgb", "semantic")


def brown(**settings):
    data = dict(fx=300, fy=310, cx=165, cy=95, model="brown_conrady", distortion=BROWN)
    return Camera("brown", 320, 200, **{**data, **settings})


def fish(**settings):
    data = dict(fx=80, cx=165, cy=95, model="fisheye", distortion=FISH)
    return Camera("fish", 320, 200, **{**data, **settings})


@pytest.mark.parametrize("camera", [brown(), fish(), brown(model="pinhole", distortion=())])
def test_a_pixel_s_ray_is_seen_at_the_pixel(camera):
    towards = lens.rays(camera)
    at = lens.pixels(camera, towards * 7.0)
    grid = numpy.stack(numpy.meshgrid(numpy.arange(320), numpy.arange(200)), axis=-1)
    seen = numpy.isfinite(towards[..., 0])
    assert seen.mean() > 0.95
    assert numpy.abs(at - grid)[seen].max() < 1e-6
    centre, ray = camera.ray(20, 30)
    assert camera.project([7 * value for value in ray])[:2] == pytest.approx((20, 30))


def test_the_numbers_are_opencv_s():
    # By hand, as its documentation has the formulae.
    x, y = 0.4, -0.3
    k1, k2, p1, p2, k3 = BROWN
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2**2 + k3 * r2**3
    u = 300 * (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)) + 165
    v = 310 * (y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y) + 95
    assert brown().project((2 * x, 2 * y, 2)) == pytest.approx((u, v, 2))
    angle = math.atan(0.5)
    out = angle * (1 + sum(k * angle ** (2 * n + 2) for n, k in enumerate(FISH)))
    assert fish().project((0.8, -0.6, 2)) == pytest.approx(
        (165 + 80 * out * 0.8, 95 - 80 * out * 0.6, 2)
    )


def test_a_lens_that_folds_back_shows_nothing_twice():
    camera = brown(distortion=(-0.5,))
    # The farthest out that it bends anything is where r - 0.5 r^3 stops growing.
    assert camera.project((0.81, 0, 1)) is not None
    assert camera.project((0.83, 0, 1)) is None
    wide = Camera("w", 640, 200, 300, model="brown_conrady", distortion=(-0.5,))
    assert numpy.isnan(lens.rays(wide)[100, 0]).all()
    with pytest.raises(ValueError, match="nothing is seen"):
        wide.ray(0, 100)


def test_a_camera_with_a_lens_goes_through_a_file_and_one_without_is_as_it_was():
    again = Camera.from_dict(brown().to_dict())
    assert again.model == "brown_conrady" and again.distortion == BROWN
    assert "model" not in Camera("plain", 10, 10, 5).to_dict()
    with pytest.raises(ValueError, match="no lens"):
        Camera("a", 10, 10, 5, model="telescope")
    with pytest.raises(ValueError, match="no more than 4"):
        Camera("a", 10, 10, 5, model="fisheye", distortion=(0,) * 5)


def test_labels_are_never_mixed_and_colours_are():
    camera = brown()
    straight = lens.undistorted(camera)
    labels = numpy.where(numpy.arange(320) % 7 < 3, 1, 9)[None].repeat(200, axis=0).astype("u1")
    out = lens.remap(labels, camera, straight, "semantic")
    assert set(numpy.unique(out)) <= {0, 1, 9}
    assert ((out > 0) == lens.covers(camera, straight)).all()
    assert len(numpy.unique(lens.remap(labels, camera, straight, "rgb"))) > 5
    with pytest.raises(ValueError, match="a picture"):
        lens.remap(labels[:10], camera, straight, "semantic")


def test_there_and_back_is_the_same_picture():
    camera, straight = brown(), lens.undistorted(brown())
    row, column = numpy.indices((200, 320))
    smooth = numpy.sin(row / 30.0) + numpy.cos(column / 40.0)
    out = lens.remap(smooth, camera, straight, "rgb", outside=numpy.nan)
    back = lens.remap(out, straight, camera, "rgb", outside=numpy.nan)
    known = numpy.isfinite(back)
    assert known.mean() > 0.6
    off = numpy.abs(back - smooth)[known]
    # At the very edge, past the middle of the last pixel, it is that pixel's.
    assert numpy.percentile(off, 98) < 1e-3 and off.max() < 0.02


@pytest.mark.parametrize("camera", [brown(), fish()])
def test_the_pinholes_see_between_them_every_pixel_once(camera):
    times = numpy.zeros((200, 320), int)
    for face in lens.faces(camera):
        times[face.where] += 1
        sides = [face.camera["width"], face.camera["height"]]
        assert (face.at >= 1).all() and (face.at <= numpy.array(sides) - 2).all()
        ends = Camera.from_dict(face.camera)
        for number in (0, len(face.at) // 2, len(face.at) - 1):
            row, column = (held[number] for held in face.where)
            assert ends.ray(*face.at[number])[1] == pytest.approx(camera.ray(column, row)[1])
    assert (times == numpy.isfinite(lens.rays(camera)[..., 2])).all()


# In Blender


@pytest.fixture
def scene(tmp_path):
    pytest.importorskip("bpy")
    from roadgen import blender

    m = roadgen.Map(name="lens")
    m.asset_root = tmp_path
    m.add_road(start=(0, 0, 0), end=(60, 0, 0), lanes=[roadgen.Lane(3.5, "forward")], name="main")
    m.fix_ground()
    box = Model("box")
    box.box((-1, -1, 0), (1, 1, 2), box.material("Paint", "#a04020", roughness=0.3))
    attach(m, "a", box, position=(12, 4, 0), orientation=(math.cos(0.3), 0, 0, math.sin(0.3)))
    m.add_asset("b", tmp_path / "assets" / "a.glb", position=(12, -5, 0), scale=2.0)
    return blender.import_map(m, clear=True)


def eye(camera, position=(0, 0, 2), towards=(12, 0, 1)):
    camera.pose = Transform.looking_at(position, towards)
    return camera


@pytest.mark.parametrize("make", [brown, fish])
def test_every_pass_is_through_the_lens(scene, tmp_path, make):
    camera = eye(make())
    from roadgen import blender

    done = scene.render(tmp_path, [camera], passes=blender.PASSES, samples=1)
    load = lambda kind: numpy.load(tmp_path / ("%s_%s.npy" % (camera.name, kind)))  # noqa: E731
    instance, place, depth = load("instance"), load("position"), load("depth")
    # What a pixel shows is seen at that pixel, to the half of one it was taken from.
    names = {held["id"]: held["instance"] for held in done["objects"]}
    rows, columns = numpy.nonzero(instance == names["asset/a"])
    assert len(rows) > 100
    for row, column in list(zip(rows, columns))[::37]:
        u, v, z = camera.project(place[row, column])
        assert (u, v) == pytest.approx((column, row), abs=0.01)
        assert z == pytest.approx(depth[row, column], rel=1e-5)
    # And it is where the box is.
    mine = place[instance == names["asset/a"]]
    assert numpy.linalg.norm(mine[:, :2] - [12, 4], axis=1).max() < 1.5
    assert -0.02 < mine[:, 2].min() and mine[:, 2].max() < 2.02
    pixels = {k: scene._pixels(str(tmp_path / ("%s_%s.png" % (camera.name, k)))) for k in KINDS}
    assert pixels["rgb"].shape[:2] == instance.shape
    classes = set(numpy.unique(numpy.rint(pixels["semantic"][..., 0] * 255)))
    assert classes <= {0.0, *map(float, done["classes"].values())}


def test_what_a_surface_is_is_there_without_the_light(scene, tmp_path):
    camera = eye(brown(model="pinhole", distortion=()))
    before = {m.name: len(m.node_tree.nodes) for m in scene.bpy.data.materials if m.node_tree}
    passes = ("instance", "albedo", "roughness", "material", "asset", "position", "object_position")
    scene.set_environment("night")
    done = scene.render(tmp_path, [camera], passes=passes)
    load = lambda kind: numpy.load(tmp_path / ("brown_%s.npy" % kind))  # noqa: E731
    names = {held["id"]: held["instance"] for held in done["objects"]}
    a, b = (load("instance") == names["asset/" + name] for name in "ab")
    color = [((int(part, 16) / 255 + 0.055) / 1.055) ** 2.4 for part in ("a0", "40", "20")]
    assert numpy.abs(load("albedo")[a | b] - color).max() < 0.01
    assert load("roughness")[a] == pytest.approx(0.3, abs=0.01)
    [number] = numpy.unique(load("material")[a | b])
    assert done["materials"][number - 1].endswith("/Paint")
    road = load("instance") == names["road/lane/main/0"]
    [asphalt] = numpy.unique(load("material")[road])
    assert asphalt not in (0, number) and "Asphalt" in done["materials"][asphalt - 1]
    # Both are of one file.
    assert numpy.unique(load("asset")[a | b]).tolist() == [1] and len(done["assets"]) == 1
    assert (load("asset")[road] == 0).all()
    # One is turned and the other twice as large, and each is the same box to itself.
    for mine in (a, b):
        own = load("object_position")[mine]
        assert numpy.abs(own[:, :2]).max() == pytest.approx(1.0, abs=1e-3)
        assert -0.01 < own[:, 2].min() and own[:, 2].max() < 2.001
    assert load("position")[b][:, 2].max() > 3.5
    # And the materials are what they were.
    after = {m.name: len(m.node_tree.nodes) for m in scene.bpy.data.materials if m.node_tree}
    assert {name: after[name] for name in before} == before


def test_the_flow_is_to_where_the_next_camera_has_it(scene, tmp_path):
    first = eye(brown())
    second = eye(brown(), (1, 0.2, 2), (13, 1, 1))
    second.name = "second"
    scene.render(tmp_path, [first, second], passes=("flow", "position", "instance"))
    flow = numpy.load(tmp_path / "brown_flow.npy")
    place = numpy.load(tmp_path / "brown_position.npy")
    seen = numpy.load(tmp_path / "brown_instance.npy") > 0
    for row, column in ((150, 160), (190, 40), (120, 250)):
        assert seen[row, column]
        u, v, _ = second.project(place[row, column])
        assert flow[row, column] == pytest.approx((u - column, v - row), abs=1e-3)
    # The sky goes with the turning alone, and after the last there is none.
    row, column = numpy.argwhere(~seen)[len(numpy.argwhere(~seen)) // 2]
    ray = first.ray(column, row)[1]
    u, v, _ = second.project([p + 1e6 * r for p, r in zip(second.pose.position, ray)])
    assert flow[row, column] == pytest.approx((u - column, v - row), abs=1e-3)
    assert numpy.isnan(numpy.load(tmp_path / "second_flow.npy")).all()


def test_the_other_passes_are_cached_by_the_other_blender_too(scene, tmp_path):
    from roadgen import blender
    from roadgen.renders import RenderCache

    cameras = [eye(fish()), eye(brown(), (1, 0, 2))]
    cache = RenderCache(tmp_path / "cache")
    passes = ("material", "asset", "flow", "semantic")
    with blender.Worker(scene.manager.map) as worker:
        first = worker.render(tmp_path / "a", cameras, passes=passes, cache=cache)
        again = worker.render(tmp_path / "b", cameras, passes=passes, cache=cache)
        # What the next camera sees is of no other pass.
        alone = worker.render(tmp_path / "c", cameras[:1], passes=passes, cache=cache)
    assert first["materials"] and first["materials"] == again["materials"]
    assert {h["how"] for held in again["renders"] for h in held["made"].values()} == {"cached"}
    hows = {kind: held["how"] for kind, held in alone["renders"][0]["made"].items()}
    assert hows == {"material": "cached", "asset": "cached", "semantic": "cached", "flow": "drawn"}
    for kind in ("material", "asset"):
        pictures = [numpy.load(tmp_path / at / ("fish_%s.npy" % kind)) for at in "ab"]
        assert (pictures[0] == pictures[1]).all() and pictures[0].max() > 0


def test_a_photograph_through_a_lens_is_held_against_a_render_with_or_without_it(scene, tmp_path):
    from roadgen.evaluation import against
    from roadgen.observations import Observations

    camera = eye(brown())
    done = scene.render(tmp_path / "taken", [camera], samples=8)
    seen = Observations(scene.manager.map)
    at = lambda kind: tmp_path / "taken" / ("brown_" + kind)  # noqa: E731
    classes = done["classes"]
    seen.image(camera, at("rgb.png"), at("semantic.png"), classes, depth=at("depth.npy"))
    wrong = eye(brown(cy=99))
    for name, other, least in (("as", camera, 99), ("straight", lens.undistorted(camera), 28)):
        renders = scene.render(tmp_path / name, [other], samples=8)
        found = against(scene.manager.map, seen, renders)
        assert not found["errors"]
        assert found.value("psnr", camera="brown") > least
        assert found.value("semantic_iou", **{"class": "road"}) > 0.95
        assert found.value("depth") < 2.0  # at what is far, and at edges
    renders = scene.render(tmp_path / "wrong", [wrong], samples=1)
    [error] = against(scene.manager.map, seen, renders)["errors"]
    assert error["code"] == "another-view"


def test_a_surface_is_painted_with_what_a_lens_saw():
    from roadgen.appearance import Observation

    camera = brown()
    picture = numpy.zeros((200, 320, 3))
    picture[..., 0] = numpy.arange(320) / 320
    seen = Observation(camera, picture, labels=numpy.full((200, 320), 7), exclude=[9])
    straight = lens.undistorted(camera)
    assert seen.camera.model == "pinhole" and seen.name == "brown"
    usable = seen.usable() > 0
    assert (usable == lens.covers(camera, straight)).all()
    column = lens.pixels(camera, lens.rays(straight, (250, 40)))[0]
    assert seen.picture("color")[40, 250, 0] == pytest.approx(column / 320, abs=1e-3)


def test_another_light_is_another_picture_and_the_same_masks(scene, tmp_path):
    from roadgen.renders import RenderCache

    camera = eye(brown(model="pinhole", distortion=()))
    passes = ("rgb", "depth", "material")
    settings = dict(passes=passes, cache=RenderCache(tmp_path / "cache"), samples=1)
    scene.render(tmp_path / "a", [camera], **settings)
    scene.set_environment("sunset")
    done = scene.render(tmp_path / "b", [camera], **settings)
    made = done["renders"][0]["made"]
    assert {kind: held["how"] for kind, held in made.items()} == {
        "rgb": "drawn", "depth": "cached", "material": "cached",
    }  # fmt: skip
    assert {held["revision"] for held in made.values()} == {scene.revision}
    # Who has drawn nothing has them too.
    scene.numbers.materials.clear()
    again = scene.render(tmp_path / "c", [camera], **settings)
    assert again["renders"][0]["made"]["material"]["how"] == "cached" and again["materials"]
