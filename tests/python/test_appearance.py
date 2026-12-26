"""What photographs show, laid on the meshes they are of.

The photographs are made here, from a scene painted with a pattern that is known at every
point of the map, so that what comes back can be compared with it."""

import math

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach

numpy = pytest.importorskip("numpy")
Image = pytest.importorskip("PIL.Image")

from roadgen import appearance  # noqa: E402
from roadgen.appearance import Appearance, Observation  # noqa: E402
from roadgen.evaluate import Surface  # noqa: E402
from roadgen.scene import SceneManager  # noqa: E402


def pattern(points):
    """Softly changing colours over the map, by place, from 0.2 to 0.8."""
    waves = [
        numpy.sin(points[..., 0] * 0.9),
        numpy.sin(points[..., 1] * 1.1 + 1.0),
        numpy.sin((points[..., 0] + points[..., 1] + points[..., 2]) * 0.7),
    ]
    return 0.5 + 0.3 * numpy.stack(waves, axis=-1)


def photograph(of, camera, paint=pattern):
    """What `camera` sees of a map whose every point is as `paint` says, black sky."""
    surface = Surface(of.meshes(assets=True))
    rotation = numpy.array(camera.pose.rotation())
    points = (surface.vertices - numpy.array(camera.pose.position)) @ rotation
    lens = camera.fx, camera.fy, camera.cx, camera.cy, camera.near
    triangle, depth = appearance._seen(points, surface.triangles, camera.width, camera.height, lens)
    u, v = numpy.meshgrid(numpy.arange(camera.width), numpy.arange(camera.height))
    depth = numpy.where(triangle >= 0, depth, 0.0)
    rays = numpy.stack(
        [(u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy, numpy.ones(u.shape)], axis=-1
    )
    places = rays * depth[..., None] @ rotation.T + numpy.array(camera.pose.position)
    return numpy.where((triangle >= 0)[..., None], paint(places), 0.0), depth


def camera(name, eye, target, size=(640, 480), focal=500):
    return Camera(name, *size, focal, pose=Transform.looking_at(eye, target))


@pytest.fixture
def town(tmp_path):
    m = roadgen.Map(name="town")
    m.asset_root = tmp_path
    m.add_road(
        start=(0, 0, 0),
        end=(60, 0, 0),
        lanes=[roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")],
        name="main",
    )
    m.add_building("hall", [(20, 10, 0), (40, 10, 0), (40, 20, 0), (20, 20, 0)], height=8.0)
    m.fix_ground()
    return m


@pytest.fixture
def look(town, tmp_path):
    return Appearance(SceneManager(town), tmp_path / "look")


def off(canvas, picture, where):
    """How far a picture is from the pattern at the points it is of."""
    return numpy.abs(picture - pattern(canvas.points))[where]


FRONT = ("front", (22, 0, 1.6), (32, 0, 0))


def test_the_ground_comes_back_as_it_was_photographed(town, look):
    ground = look.add_ground("ground", (30, 0), (8, 4), pixel=0.04)
    eye = camera(*FRONT)
    seen = look.observe(Observation(eye, photograph(town, eye)[0]))
    assert seen["ground"] > 0.5 * ground.there.sum()
    maps, states = look.maps("ground")
    observed = states["color"] == appearance.OBSERVED
    assert observed.sum() == seen["ground"]
    assert numpy.percentile(off(ground, maps["color"], observed), 99) < 0.02
    assert (maps["color"][~observed] == 0).all()


def test_the_top_of_the_picture_is_towards_the_heading(look):
    ground = look.add_ground("ground", (30, 0, 0), (4, 2), heading=0.0, pixel=0.5)
    assert ground.shape == (4, 8)
    # East is up, so the right is south.
    assert ground.points[0, 0, :2] == pytest.approx((30.75, 1.75))
    assert ground.points[-1, -1, :2] == pytest.approx((29.25, -1.75))


def test_what_stands_before_the_ground_is_not_painted_on_it(town, look, tmp_path):
    model = Model("wall")
    model.box((-0.1, -3, 0), (0.1, 3, 2), model.material("Paint", "#ffffff"))
    attach(town, "wall", model, position=(28, 0, 0), semantic_class="other")
    ground = look.add_ground("ground", (30, 0), (12, 4), pixel=0.05)
    eye = camera("front", (22, 0, 1.6), (32, 0, 0.5))
    look.observe(Observation(eye, photograph(town, eye)[0]))
    x, seen = ground.points[..., 0], ground.seen()
    assert seen[(x > 25) & (x < 27.7)].mean() > 0.9
    assert not seen[(x > 28.05) & (abs(ground.points[..., 1]) < 2.5)].any()
    assert numpy.percentile(off(ground, look.maps("ground")[0]["color"], seen), 99) < 0.02


def test_what_a_measured_depth_has_before_the_ground_is_not_painted_on_it(town, look):
    """A car that the map does not have, and a depth sensor saw."""
    ground = look.add_ground("ground", (30, 0), (8, 4), pixel=0.05)
    eye = camera(*FRONT)
    picture, depth = photograph(town, eye)
    car = numpy.zeros(depth.shape, bool)
    car[200:300, 300:400] = True
    picture[car], depth[car] = 1.0, 4.0
    look.observe(Observation(eye, picture, depth=depth))
    seen = ground.seen()
    assert seen.any() and off(ground, look.maps("ground")[0]["color"], seen).max() < 0.1


@pytest.mark.parametrize("how", ["mask", "labels"])
def test_masked_pixels_are_not_used(town, look, how):
    ground = look.add_ground("ground", (30, 0), (8, 4), pixel=0.05)
    eye = camera(*FRONT)
    picture, _ = photograph(town, eye)
    labels = numpy.ones(picture.shape[:2], int)
    labels[200:300, 300:400] = 14
    picture[labels == 14] = 1.0
    if how == "mask":
        said = {"mask": labels != 14}
    else:
        said = {"labels": labels, "exclude": [14]}
    look.observe(Observation(eye, picture, **said))
    seen = ground.seen()
    assert seen.any() and off(ground, look.maps("ground")[0]["color"], seen).max() < 0.1


def test_a_wall_is_seen_from_in_front_and_not_through_it(town, look):
    wall = look.add_wall("front", (30, 10, 3), (8, 4), normal=(0, -1, 0), pixel=0.05)
    assert wall.points[0, 0] == pytest.approx((26.025, 10, 4.975))
    assert wall.points[0, -1] == pytest.approx((33.975, 10, 4.975))
    behind = camera("behind", (30, 30, 3), (30, 10, 3))
    assert look.observe(Observation(behind, photograph(town, behind)[0])) == {}
    before = camera("before", (28, -2, 2), (30, 10, 3))
    look.observe(Observation(before, photograph(town, before)[0]))
    assert wall.seen().mean() > 0.9
    assert numpy.percentile(off(wall, look.maps("front")[0]["color"], wall.seen()), 99) < 0.02
    look.apply()
    assert look.manager.overlays["front"]["normal"] == [0.0, -1.0, 0.0]


def drive(town, look, count=5, change=lambda index, picture: picture):
    for index in range(count):
        eye = camera("front%d" % index, (18 + 2 * index, 0, 1.6), (30 + index, 0, 0))
        picture = change(index, photograph(town, eye)[0])
        look.observe(Observation(eye, picture))


def test_what_was_there_once_is_outvoted(town, look):
    """A car in one of five photographs, that nobody masked."""

    def pass_by(index, picture):
        if index == 2:
            picture[200:480, 100:540] = (1.0, 0.0, 0.0)
        return picture

    ground = look.add_ground("ground", (32, 0), (4, 3), pixel=0.05)
    drive(town, look, change=pass_by)
    shown = {how: look.maps("ground", how)[0]["color"] for how in ("median", "mean")}
    many = (ground.held["color"]["weights"] > 0).sum(axis=0) >= 4
    assert many.mean() > 0.5
    error = {how: off(ground, picture, many).mean() for how, picture in shown.items()}
    assert error["median"] < 0.03 < error["mean"]


def test_exposure_and_white_balance_are_made_one(town, look):
    gains = [(1, 1, 1), (0.6, 0.6, 0.6), (1.2, 1.0, 0.8), (0.8, 0.9, 1.0), (1.1, 0.7, 0.9)]

    def lit(index, picture):
        light = appearance._linear(picture) * numpy.array(gains[index])
        return appearance._encoded(light)

    ground = look.add_ground("ground", (32, 0), (6, 4), pixel=0.05)
    drive(town, look, change=lit)
    before = off(ground, look.maps("ground")[0]["color"], ground.seen()).mean()
    found = look.balance(reference="front0")
    for index, gain in enumerate(gains):
        assert found["front%d" % index] == pytest.approx(1 / numpy.array(gain), rel=0.03)
    after = off(ground, look.maps("ground")[0]["color"], ground.seen()).mean()
    assert after < 0.005 and after < before / 3


def test_a_blend_is_as_sharp_as_one_view_and_has_no_line_between_two(town, look):
    ground = look.add_ground("ground", (22, 0), (10, 5), pixel=0.05)
    for number, (x, light, off) in enumerate(((18, 1.0, 0.0), (26, 0.9, 0.04), (22, 0.95, -0.04))):
        # Each is a little off, and as light as it was that minute.
        def paint(at, light=light, off=off):
            return light * (0.5 + 0.06 * numpy.sin((at[..., 1:2] + off) * 25.0)).repeat(3, axis=-1)

        eye = camera("above%d" % number, (x, 0, 9), (x + 1e-3, 0, 0))
        look.observe(Observation(eye, photograph(town, eye, paint)[0]))
    middle = slice(20, -20)
    assert ground.seen()[middle, middle].all()
    pictures = {how: ground.merged("color", how) for how in ("best", "mean", "blend")}
    pictures = {how: held[middle, middle, 0] for how, held in pictures.items()}
    # The grain goes along the road, where only a line between two views is a step.
    line = {how: numpy.abs(numpy.diff(held.mean(axis=0))).max() for how, held in pictures.items()}
    fine = {how: held.std(axis=0).mean() for how, held in pictures.items()}
    assert line["blend"] < 0.2 * line["best"], (line, fine)
    assert fine["blend"] > 0.9 * fine["best"] and fine["blend"] > 1.05 * fine["mean"], fine


def test_an_observation_is_taken_out_or_made_again_by_itself(town, look):
    ground = look.add_ground("ground", (32, 0), (4, 3), pixel=0.05)
    drive(town, look, count=1)
    look.apply()
    first = look.maps("ground")[0]["color"]
    assert look.apply() == []
    eye = camera("later", (26, 0, 1.6), (36, 0, 0))
    for _ in range(2):  # the same again is in place of itself
        look.observe(Observation(eye, numpy.ones((480, 640, 3))))
        assert (ground.held["color"]["sources"] == 1).sum(axis=0).max() == 1
    assert look.apply() == ["ground"]
    assert look.forget("later") == ["ground"]
    assert (look.maps("ground")[0]["color"] == first).all()
    assert set(look.observations) == {"front0"}


def test_only_what_an_edit_moved_is_let_go_of(town, look):
    m = roadgen.Map(name="hill")
    road = m.add_road(
        points=[(x, 0, 0) for x in range(0, 101, 10)], lanes=[roadgen.Lane(4, "forward")]
    )
    m.fix_ground()
    look = Appearance(SceneManager(m), look.folder)
    here = look.add_ground("here", (20, 0, 0), (4, 3), pixel=0.05)
    there = look.add_ground("there", (80, 0, 0), (4, 3), pixel=0.05)
    for name, x in (("a", 14), ("b", 74)):
        eye = camera(name, (x, 0, 1.6), (x + 8, 0, 0))
        look.observe(Observation(eye, photograph(m, eye)[0]))
    look.apply()
    assert look.follow() == {}
    kept = here.seen().sum()
    m.update_road(road, elevation=[(0, 0), (50, 0), (70, 0.5), (100, 0.5)])
    moved = look.follow()
    assert set(moved) == {"there"} and moved["there"]["observations"] == ["b"]
    assert here.seen().sum() == kept and not there.seen().any()
    assert there.points[..., 2].max() == pytest.approx(0.5, abs=0.02)
    assert look.apply() == ["there"]
    assert set(look.manager.overlays) == {"here"}


def test_what_was_not_seen_is_unobserved_until_something_completes_it(town, look):
    # From before the camera to behind it.
    ground = look.add_ground("ground", (22, 0), (12, 4), pixel=0.05)
    drive(town, look, count=1)
    look.apply()
    file = look.manager.overlays["ground"]["image"]
    alpha = numpy.asarray(Image.open(file))[..., 3]
    assert ((alpha == 255) == ground.seen()).all()
    before = look.maps("ground")[0]["color"]

    def inpaint(canvas, maps, states):
        filled = numpy.full_like(maps["color"], 0.25)
        return {"color": filled, "roughness": maps["color"].mean(axis=2)}

    look.complete.append(inpaint)
    ground.changed = True
    look.apply()
    maps, states = look.maps("ground")
    seen = ground.seen()
    assert (maps["color"][seen] == before[seen]).all()
    assert (maps["color"][~seen & ground.there] == 0.25).all()
    assert (states["color"][~seen & ground.there] == appearance.COMPLETED).all()
    # A roughness that is worked out from a colour was not observed anywhere.
    told = look.report()["ground"]
    assert told["channels"]["roughness"] == {"observed": 0.0, "completed": 1.0}
    assert told["channels"]["color"]["observed"] == pytest.approx(seen.mean())
    assert told["observations"] == {"front0": int(seen.sum())}
    assert 0 < min(told["elements"].values()) < 1
    assert look.manager.overlays["ground"]["roughness_image"]


def test_a_photograph_can_be_changed_before_it_is_used(town, look):
    ground = look.add_ground("ground", (30, 0), (8, 4), pixel=0.05)

    def without_the_left(observation):
        observation.mask = numpy.zeros((480, 640))
        observation.mask[:, 320:] = 1
        return observation

    look.prepare.append(without_the_left)
    drive(town, look, count=1)
    seen = ground.seen()
    assert seen.any() and not seen[ground.points[..., 1] > 0.1].any()


def test_normals_are_turned_from_the_camera_to_the_ground(town, look):
    look.add_ground("ground", (30, 0), (4, 3), heading=0.3, pixel=0.1)
    eye = camera(*FRONT)
    up = numpy.array(eye.pose.rotation()).T @ (0, 0, 1)
    picture = numpy.broadcast_to(up * 0.5 + 0.5, (480, 640, 3))
    look.observe(Observation(eye, images={"normal": picture}))
    maps, states = look.maps("ground")
    seen = states["normal"] == appearance.OBSERVED
    assert seen.any()
    assert numpy.abs(maps["normal"][seen] - (0.5, 0.5, 1.0)).max() < 0.01


def test_it_is_gone_on_from_where_it_was_saved(town, look):
    look.add_ground("ground", (32, 0), (4, 3), pixel=0.05)
    drive(town, look, count=2)
    look.balance()
    look.apply()
    look.save()
    again = Appearance(look.manager, look.folder)
    assert again.apply() == [] and again.follow() == {}
    assert again.gains == look.gains and again.report() == look.report()
    for one, two in zip(look.maps("ground")[0].values(), again.maps("ground")[0].values()):
        assert (one == two).all()
    # The next is a third, and not one of the two there were.
    eye = camera("later", (26, 0, 1.6), (36, 0, 0))
    again.observe(Observation(eye, photograph(town, eye)[0]))
    assert len(again.report()["ground"]["observations"]) == 3


def panel(shared=False):
    """An upright board whose front is all of its picture but a rim."""
    model = Model("panel")
    paint = model.material("Paint", "#808080")
    corners = [(-1, 0, 0), (1, 0, 0), (1, 0, 1), (-1, 0, 1)]
    uvs = [(0.1, 0.1), (0.9, 0.1), (0.9, 0.9), (0.1, 0.9)]
    model.add(corners, [(0, 1, 2), (0, 2, 3)], paint, uvs=uvs)
    if shared:
        far = [(x, 1, z) for x, _, z in corners]
        model.add(far, [(0, 1, 2), (0, 2, 3)], paint, uvs=uvs)
    return model


def test_an_asset_is_painted_in_its_own_uvs(town, look):
    attach(town, "board", panel(), position=(30, 6, 1), semantic_class="other")
    canvas = look.add_asset("asset/board", pixels=100)
    # What it was given before stays until there is something to give it.
    look.manager.set_look("asset/board", color=(1, 0, 0))
    look.apply()
    assert look.manager.looks["asset/board"] == {"color": [1.0, 0.0, 0.0]}
    # Row 10 is the top of the board: 0.9 of the way up the picture.
    assert canvas.there[10:90, 10:90].all() and canvas.there.sum() == 80 * 80
    assert canvas.points[10, 10] == pytest.approx((29.0125, 6, 1.99375), abs=1e-6)
    eye = camera("front", (29, 1, 1.5), (30, 6, 1.5))
    look.observe(Observation(eye, photograph(town, eye)[0]))
    look.observe(
        Observation(eye, images={"roughness": numpy.full((480, 640), 0.3)}, name="roughness")
    )
    assert canvas.seen()[10:90, 10:90].mean() > 0.9
    assert off(canvas, look.maps("asset/board")[0]["color"], canvas.seen()).max() < 0.05
    look.apply()
    said = look.manager.looks["asset/board"]
    picture = numpy.asarray(Image.open(said["image"]))
    # No alpha: what was not seen is as the model has it, and the rim is carried outwards.
    assert picture.shape == (100, 100, 3)
    assert picture[50, 5] == pytest.approx(picture[50, 10], abs=12)
    assert picture[0, 0] == pytest.approx((128, 128, 128), abs=80)


def test_the_canvas_of_an_asset_goes_with_it(town, look):
    attach(town, "board", panel(), position=(30, 6, 1), semantic_class="other")
    look.add_asset("asset/board", pixels=100)
    eye = camera("front", (29, 1, 1.5), (30, 6, 1.5))
    look.observe(Observation(eye, photograph(town, eye)[0]))
    look.apply()
    town.remove_asset("board")
    assert look.follow() == {}
    assert not look.canvases and not look.manager.looks


def test_a_picture_that_two_parts_share_is_refused(town, look):
    attach(town, "board", panel(shared=True), position=(30, 6, 1), semantic_class="other")
    with pytest.raises(ValueError, match="more than one part"):
        look.add_asset("asset/board", pixels=100)


def test_what_cannot_be_is_refused(town, look):
    with pytest.raises(ValueError, match="nothing of the scene"):
        look.add_ground("away", (3000, 0, 500), (4, 4))
    look.add_ground("ground", (30, 0), (4, 3), pixel=0.1)
    with pytest.raises(ValueError, match="there is a canvas"):
        look.add_ground("ground", (30, 0), (4, 3), pixel=0.1)
    with pytest.raises(ValueError, match="up to"):
        look.add_ground("fine", (30, 0), (40, 3), pixel=0.001)
    eye = camera(*FRONT)
    with pytest.raises(ValueError, match="640 by 480"):
        look.observe(Observation(eye, numpy.zeros((10, 10, 3))))
    with pytest.raises(ValueError, match="some of"):
        Observation(eye, images={"shine": numpy.zeros((480, 640))})
    with pytest.raises(ValueError, match="numbers"):
        look.complete.append(lambda canvas, maps, states: {"color": maps["color"][..., 0]})
        drive(town, look, count=1)
        look.apply()


def test_the_map_is_not_touched(town, look):
    before = town.element_digests(), [mesh.digest for mesh in town.meshes()]
    look.add_ground("ground", (32, 0), (4, 3), pixel=0.05)
    drive(town, look, count=1)
    look.apply()
    assert (town.element_digests(), [mesh.digest for mesh in town.meshes()]) == before


def test_a_lens_is_looked_along_its_axis():
    """What `photograph` and `Appearance` stand on, against `Camera.project`."""
    eye = camera("one", (3, -4, 2), (10, 5, 0))
    points = numpy.array([(9, 4, 0), (12, 5, 0), (10, 8, 1)], float)
    flat = (points - eye.pose.position) @ numpy.array(eye.pose.rotation())
    triangle, depth = appearance._seen(
        flat, numpy.array([[0, 1, 2]]), 640, 480, (500, 500, eye.cx, eye.cy, 0.05)
    )
    u, v, z = eye.project(points.mean(axis=0))
    assert triangle[round(v), round(u)] == 0
    assert depth[round(v), round(u)] == pytest.approx(z, abs=0.05)
    assert math.isinf(depth[0, 0])


def test_a_project_keeps_it_and_goes_back_to_it(town, tmp_path):
    from roadgen.project import Project

    project = Project(tmp_path / "place", SceneManager(town))
    first = project.checkpoint()
    look = project.appearance
    look.add_ground("ground", (32, 0), (4, 3), pixel=0.05)
    drive(town, look, count=1)
    look.apply()
    second = project.commit()
    worn = project.manager.overlays["ground"]["image"]
    drive(town, look, count=3)
    look.apply()
    assert project.manager.overlays["ground"]["image"] != worn

    project.restore(second)
    assert set(look.observations) == {"front0"}
    assert project.manager.overlays["ground"]["image"] == worn
    assert look.apply() == []
    again = Project.open(project.directory)
    assert again.appearance.report() == look.report()
    project.restore(first)
    assert not look.canvases and not project.manager.overlays

    with pytest.raises(RuntimeError), project.transaction():
        look.add_ground("other", (32, 0), (4, 3), pixel=0.05)
        drive(town, look, count=1)
        look.apply()
        raise RuntimeError
    assert not project.manager.overlays and look.canvases
    look.apply()
    assert set(project.manager.overlays) == {"other"}
