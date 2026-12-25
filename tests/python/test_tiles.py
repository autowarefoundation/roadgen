"""A scene in tiles is the scene: nothing breaks where one tile ends and the next begins, and
what is loaded of a region is what the whole of it has there."""

import math
import random

import pytest

import roadgen
from roadgen.modeling import Model, attach
from roadgen.scene import SceneManager

TILE = 40.0


def lanes():
    return [
        roadgen.Lane(3.5, "forward", left_marking="broken"),
        roadgen.Lane(2.0, "forward", type_="sidewalk"),
        roadgen.Lane(3.5, "backward"),
    ]


def hills(fixed=True):
    """Two roads and a junction on land that rises and falls."""
    m = roadgen.Map(name="hills")
    west = m.add_road(start=(-203, -117, 0), end=(-14, 0, 3), lanes=lanes(), name="west")
    east = m.add_road(start=(14, 0, 3), end=(231, 43, 6), lanes=lanes(), name="east")
    m.connect(west, east, junction=m.add_junction("j"))
    m.generate_land(relief=6.0)
    if fixed:
        m.fix_ground()
    return m


def corners(meshes):
    """Of each class, its triangles as they are drawn, by where their corners are."""
    out = {}
    for mesh in meshes:
        held = mesh.arrays()
        columns = [held[name] for name in ("vertices", "normals", "uvs")]
        for triangle in held["triangles"]:
            told = [[tuple(column[corner].tolist()) for column in columns] for corner in triangle]
            start = min(range(3), key=lambda k: told[k][0])
            told = told[start:] + told[:start]
            place = tuple(corner[0] for corner in told)
            out.setdefault(mesh.semantic_class, {}).setdefault(place, []).append(told)
    return out


@pytest.mark.parametrize("fixed", [True, False])
def test_a_surface_in_tiles_is_lit_and_textured_as_it_is_whole(fixed):
    pytest.importorskip("numpy")
    m = hills(fixed)
    whole, tiled = corners(m.meshes()), corners(m.meshes(tile_size=TILE))
    assert whole.keys() == tiled.keys() >= {"road", "road_marking", "terrain", "sidewalk"}
    for kind, held in whole.items():
        assert held.keys() == tiled[kind].keys(), kind
        for place, triangles in held.items():
            for one, other in zip(sorted(triangles), sorted(tiled[kind][place])):
                for (_, normal, uv), (_, its_normal, its_uv) in zip(one, other):
                    assert uv == its_uv, (kind, place)
                    assert math.dist(normal, its_normal) < 1e-9, (kind, place)


def test_the_dashes_of_a_line_run_on_from_one_tile_into_the_next():
    m = roadgen.Map(name="line")
    m.add_road(start=(3, 0, 0), end=(303, 0, 0), lanes=lanes()[::2], name="r")
    m.set_marking_style("lane/r/0", "left", dash=(3.0, 6.0), phase=1.0)
    ends = []
    tiles = set()
    for mesh in m.meshes(classes=["road_marking"], tile_size=TILE):
        # The line in the middle: the other two are along the edges and have no gaps.
        for triangle in mesh.triangles:
            points = [mesh.vertices[corner] for corner in triangle]
            if all(abs(y) < 1.0 for _, y, _ in points):
                xs = [x for x, _, _ in points]
                ends.append((min(xs), max(xs)))
                tiles.add(tuple(mesh.tile))
    assert len(tiles) > 5
    painted = []
    for low, high in sorted(ends):
        if painted and low <= painted[-1][1] + 1e-6:
            painted[-1][1] = max(painted[-1][1], high)
        else:
            painted.append([low, high])
    starts = [low for low, _ in painted]
    # Whole dashes, all as far from one another, over every border of a tile.
    assert len(painted) > 30
    for low, high in painted[1:-1]:
        assert high - low == pytest.approx(3.0, abs=1e-6)
    for one, other in zip(starts[1:], starts[2:]):
        assert other - one == pytest.approx(9.0, abs=1e-6)


def town(tmp_path, fixed=True):
    m = roadgen.Map(name="town")
    m.asset_root = str(tmp_path)
    for index in range(6):
        y = index * 90.0
        m.add_road(start=(0, y, 0), end=(500, y, 4), lanes=lanes(), name="r%d" % index)
    if fixed:
        m.fix_ground()
    model = Model("box")
    model.box((-2, -2, 0), (2, 2, 3), model.material("Paint", "#a04020"))
    chance = random.Random(4)
    modes = ("blend_surface", "foundation", "snap_to_surface", None)
    for index in range(40):
        mode = modes[index % 4]
        settings = {"width": 4.0} if mode == "blend_surface" else {}
        held = {"attachment": roadgen.Attachment(mode, **settings)} if mode else {}
        attach(
            m,
            "a%d" % index,
            model,
            position=(chance.uniform(0, 500), chance.uniform(20, 70) + 90 * (index % 5), 3),
            semantic_class="building",
            **held,
        )
    # One on a wall ten metres off, and one that hangs on that.
    side = roadgen.Attachment("snap_to_surface", target="asset/a0", toward=(1, 0, 0))
    x, y, z = m.asset("a0")["position"]
    attach(m, "hung", model, position=(x - 12, y, z), semantic_class="building", attachment=side)
    return m


def told(meshes):
    return {(mesh.id, mesh.generation): (mesh.digest, mesh.bounds) for mesh in meshes}


def touching(meshes, region):
    west, south, east, north = region
    return {
        key: held
        for key, held in meshes.items()
        if held[1][0][0] <= east
        and held[1][1][0] >= west
        and held[1][0][1] <= north
        and held[1][1][1] >= south
    }


REGIONS = [(100, 80, 180, 130), (0, 0, 500, 40), (-900, -900, -800, -800), (240, 200, 240, 200)]


@pytest.mark.parametrize("fixed", [True, False])
def test_a_region_has_what_the_whole_has_there(tmp_path, fixed):
    everything = town(tmp_path, fixed)
    whole = told(everything.meshes(tile_size=TILE, assets=True))
    states = {held["id"]: held for held in everything.asset_states()}
    for region in REGIONS + [(120, 90, 160, 120)]:
        m = town(tmp_path, fixed)
        assert told(m.meshes(tile_size=TILE, assets=True, region=region)) == touching(whole, region)
        west, south, east, north = region
        there = {held["id"]: held for held in m.asset_states(region)}
        assert there == {
            name: held
            for name, held in states.items()
            if held["bounds"][0][0] <= east
            and held["bounds"][1][0] >= west
            and held["bounds"][0][1] <= north
            and held["bounds"][1][1] >= south
        }
        # And all of it when that is asked for.
        assert m.contacts() == everything.contacts()
        assert {held["id"]: held for held in m.asset_states()} == states


def test_no_land_is_generated_that_is_not_in_the_region():
    m = roadgen.Map(name="grid")
    for index in range(20):
        m.add_road(
            start=(0, index * 100, 0), end=(1500, index * 100, 0), lanes=lanes(), name=str(index)
        )
    m.fix_ground()
    m.meshes(tile_size=TILE, region=(300, 300, 360, 360))
    few = m.timings()["kept"]
    # A little farther is only what is new there.
    m.meshes(tile_size=TILE, region=(300, 300, 420, 360))
    again = m.timings()["kept"]
    m.meshes(tile_size=TILE)
    every = m.timings()["kept"]
    for stage in ("land mesh", "land tiles"):
        assert 0 < few[stage]["parts"] < every[stage]["parts"] / 5, stage
        assert again[stage]["made"] < again[stage]["parts"], stage


def test_an_asset_put_in_a_region_that_is_loaded_stands_on_the_ground_there(tmp_path):
    m = town(tmp_path)
    region = (100, 80, 180, 130)
    scene = SceneManager(m, tile_size=TILE, region=region)
    scene.update()
    m.update_asset("a1", position=(140, 110, 9))
    scene.update()
    fresh = SceneManager(m, tile_size=TILE, region=region)
    fresh.update()
    assert "asset/a1" in scene.state.objects
    assert scene.state.objects == fresh.state.objects


def test_what_is_joined_to_a_lane_by_its_id_finds_it_from_a_region(tmp_path):
    region = (100, 80, 180, 130)
    states = []
    for part in (None, region):
        m = town(tmp_path)
        lane = roadgen.Attachment("snap_to_surface", target="lane/r1/0")
        m.update_asset("a2", position=(140, 88.25, 9), attachment=lane)
        m.meshes(tile_size=TILE, region=part)
        states.append({held["id"]: held for held in m.asset_states(region)})
    whole, near = states
    assert near == whole and near["asset/a2"]["position"][2] < 5


def test_models_that_were_moved_are_looked_for_where_they_are_now(tmp_path):
    region = (100, 80, 180, 130)
    m = town(tmp_path / "before")
    m.meshes(tile_size=TILE, region=region)
    states, kept = m.asset_states(region), m.timings()["kept"]
    (tmp_path / "before").rename(tmp_path / "after")
    m.asset_root = str(tmp_path / "after")
    again = m.asset_states(region)
    assert [held["bounds"] for held in again] == [held["bounds"] for held in states]
    # Nor was the ground that is not in the region made for want of them.
    assert m.timings()["kept"] == kept
