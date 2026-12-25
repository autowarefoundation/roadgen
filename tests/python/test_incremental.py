"""An edit makes again what it changed and nothing else, and what comes of it is what a
map told the same from the start is."""

import math
import random

import pytest

import roadgen
from roadgen.scene import SceneManager


def street(road_map, name, start, end):
    lanes = [
        roadgen.Lane(3.5, "forward"),
        roadgen.Lane(2.0, "forward", type_="sidewalk"),
        roadgen.Lane(3.5, "backward"),
    ]
    return road_map.add_road(start=start, end=end, lanes=lanes, name=name)


@pytest.fixture
def town(tmp_path):
    """Four streets and a crossing, on ground that stays where it is."""
    out = roadgen.Map(name="town")
    out.asset_root = str(tmp_path)
    west = street(out, "west", (-300, 0, 0), (-18, 0, 1))
    east = street(out, "east", (18, 0, 1), (300, 40, 3))
    south = street(out, "south", (0, -300, 2), (0, -18, 1))
    north = street(out, "north", (0, 18, 1), (-60, 300, 0))
    street(out, "far", (-280, 180, 4), (-120, 260, 2))
    crossing = out.add_junction("x")
    for a in (west, south):
        for b in (east, north):
            out.connect(a, b, crossing)
    out.generate_land(relief=5.0)
    out.fix_ground()
    return out


def digests(road_map):
    return {mesh.id: mesh.digest for mesh in road_map.meshes(tile_size=100.0)}


def raise_road(road_map, name, by):
    line = road_map.reference_line("road/" + name)
    length, low, high = line[-1][0], line[0][1][2], line[-1][1][2]
    middle = (low + high) / 2 + by
    road_map.update_road("road/" + name, elevation=[(0, low), (length / 2, middle), (length, high)])


EDITS = {
    "a road higher": lambda m: raise_road(m, "far", 0.6),
    "a lane wider": lambda m: m.update_lane("lane/far/0", width=4.0),
    "a road more": lambda m: street(m, "more", (100, 150, 3), (260, 220, 4)) and None,
    "a road less": lambda m: m.remove_road("road/far"),
    "the crossing's road": lambda m: raise_road(m, "west", 0.4),
    "measured": lambda m: m.set_ground_points(
        [(150 + 2 * i, -160 + 2 * j, math.sin(i / 5)) for i in range(30) for j in range(30)]
    ),
}


def test_edits_one_after_another_come_to_what_the_map_is_from_the_start(town):
    digests(town)
    for name, edit in EDITS.items():
        edit(town)
        fresh = roadgen.read_construction(town.construction())
        assert town.element_digests() == fresh.element_digests(), name
        assert digests(town) == digests(fresh), name


@pytest.mark.parametrize("name", ["a road higher", "a lane wider"])
def test_an_edit_of_a_road_makes_the_land_beside_it_and_no_other(town, name):
    before = digests(town)
    EDITS[name](town)
    after = digests(town)
    kept = town.timings()["kept"]
    for stage in ("land", "land mesh"):
        assert 0 < kept[stage]["made"] <= kept[stage]["parts"] // 3, (stage, kept)
    changed = {key for key in before.keys() | after.keys() if before.get(key) != after.get(key)}
    tiles = {
        tuple(map(int, key.split("@")[1].split("_"))) for key in changed if "terrain" in key
    }
    # The road is from (-280, 180) to (-120, 260), and a block of the land is 120 m.
    assert tiles and all(-5 <= x <= 0 and 0 <= y <= 4 for x, y in tiles), tiles


def test_going_back_makes_nothing(town):
    before, held = digests(town), town.snapshot()
    raise_road(town, "far", 0.5)
    assert digests(town) != before
    town.restore(held)
    assert digests(town) == before


def test_the_land_of_blocks_has_no_crack_and_no_fold(town):
    (land,) = [mesh for mesh in town.meshes() if mesh.semantic_class == "terrain"]
    points, edges = land.vertices, {}
    area = 0.0
    for a, b, c in land.triangles:
        (ax, ay, _), (bx, by, _), (cx, cy, _) = points[a], points[b], points[c]
        doubled = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        assert doubled > 0.0
        area += doubled / 2
        for pair in ((a, b), (b, c), (c, a)):
            key = tuple(sorted(pair))
            edges[key] = edges.get(key, 0) + 1
    assert max(edges.values()) == 2
    # What is open is the edge of the land or a road's: nothing far from both.
    low = [min(p[i] for p in points) for i in (0, 1)]
    high = [max(p[i] for p in points) for i in (0, 1)]
    lines = [
        point
        for road in town.road_ids()
        for _, point in town.reference_line(road)
    ]
    ends = [(points[a], points[b]) for (a, b), count in edges.items() if count == 1]

    def beside_a_road(p):
        for (ax, ay, _), (bx, by, _) in zip(lines, lines[1:]):
            dx, dy = bx - ax, by - ay
            t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / max(dx * dx + dy * dy, 1e-9)
            t = min(1.0, max(0.0, t))
            if math.hypot(ax + t * dx - p[0], ay + t * dy - p[1]) < 8.0:
                return True
        return False

    for ends_of in ends:
        for p in ends_of:
            on_edge = any(p[i] in (low[i], high[i]) for i in (0, 1))
            assert on_edge or beside_a_road(p), p


def test_a_bank_of_earth_is_not_the_land(town):
    def land(road_map, tile_size=None):
        return [m for m in road_map.meshes(tile_size=tile_size) if m.semantic_class == "terrain"]

    before = {mesh.id for mesh in land(town, 100.0)}
    (whole,) = land(town)
    bank = town.add_barrier(town.road("road/far").lane(1), "berm", height=1.5)
    (one, other) = land(town)
    berm, rest = (one, other) if bank in one.elements else (other, one)
    assert rest.triangle_count == whole.triangle_count
    assert berm.triangle_count < 1000 and len(berm.materials) == 1
    after = {mesh.id: mesh for mesh in land(town, 100.0)}
    assert before < after.keys()
    assert sum(after[key].triangle_count for key in before) == whole.triangle_count
    raise_road(town, "far", 0.3)
    digests(town)
    kept = town.timings()["kept"]["land tiles"]
    assert kept["made"] < kept["parts"] // 2


def test_a_map_read_from_a_file_is_drawn_as_the_one_it_was_written_from(town, tmp_path):
    town.export_proto(str(tmp_path / "map.pb"))
    read = roadgen.read_proto(str(tmp_path / "map.pb"))
    assert digests(read) == digests(town)


def test_nothing_changed_is_not_looked_at_again(town):
    manager = SceneManager(town, tile_size=100.0)
    manager.update()
    state, revision = manager.state, town.revision
    assert not manager.update() and manager.state is state
    manager.set_look("road", color=(1, 0, 0))
    patch = manager.update()
    assert patch and "UPDATE_MESH" not in patch.counts()
    assert town.revision == revision
    town.update_lane("lane/far/0", width=3.9)
    assert town.revision != revision and manager.update()


def test_a_picture_that_is_gone_is_said_to_be_every_time(town, tmp_path):
    picture = tmp_path / "stain.png"
    picture.write_bytes(b"one")
    manager = SceneManager(town, tile_size=100.0)
    manager.set_overlay("stain", str(picture), position=(-100, 0), size=(4, 2))
    manager.update()
    picture.write_bytes(b"another")
    assert manager.update()
    assert not manager.update()
    picture.unlink()
    for _ in range(2):
        with pytest.raises(FileNotFoundError):
            manager.update()


def test_looking_again_sees_every_kind_of_change(town, tmp_path):
    from roadgen.modeling import Model

    def save(size):
        model = Model("box")
        model.box((-size, -1, 0), (size, 1, 3), model.material("Wall", (0.5, 0.5, 0.5)))
        model.save(str(tmp_path / "box.glb"))

    save(1)
    town.add_asset("box", "box.glb", position=(100, 100, 3), semantic_class="building")
    manager = SceneManager(town, tile_size=100.0)
    manager.update()
    surface = town.surface_revision
    town.update_asset("box", position=(101, 100, 3))
    assert manager.update().ids() == ["asset/box"]
    town.set_evidence("asset/box", "inferred", confidence=0.5)
    assert manager.update().counts() == {"UPDATE_SEMANTICS": 1}
    save(2)
    town.update_asset("box", file="box.glb")
    assert manager.update().counts() == {"REPLACE_ASSET": 1}
    # None of which made any ground or road again.
    assert town.surface_revision == surface


def test_random_edits(town):
    rng = random.Random(7)
    digests(town)
    for _ in range(6):
        rng.choice(
            [
                lambda: raise_road(town, rng.choice(["far", "east"]), rng.uniform(-0.8, 0.8)),
                lambda: town.update_lane("lane/far/0", width=rng.uniform(3.0, 4.5)),
            ]
        )()
        digests(town)
    fresh = roadgen.read_construction(town.construction())
    assert digests(town) == digests(fresh)
