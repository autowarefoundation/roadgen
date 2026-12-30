"""Changing a map in place: the edit, what keeps its ID, and what refuses."""

import pytest

import roadgen

LIGHT = "object/trafficlight/a_0/end"
SIGN = "object/trafficsign/b_0/end/stop"
CROSSING = "object/crosswalk/b/0.5"


def lanes(width=3.5):
    return [
        roadgen.Lane(width, "forward", left_marking="broken"),
        roadgen.Lane(width, "backward"),
        roadgen.Lane(2.0, "backward", type_="sidewalk", height=(0.15, 0.15)),
    ]


@pytest.fixture
def town():
    """Two roads end to end and one far away, with a light, a sign and a crossing."""
    m = roadgen.Map(name="town")
    a = m.add_road(start=(0, 0, 0), end=(100, 0, 0), lanes=lanes(), name="a")
    b = m.add_road(start=(100, 0, 0), end=(200, 0, 0), lanes=lanes(), name="b")
    m.add_road(start=(0, 400, 0), end=(100, 400, 0), lanes=lanes(), name="far")
    m.connect(a, b)
    light = m.add_traffic_light(a.lane(0))
    m.add_traffic_sign(b.lane(0), "stop")
    m.add_crosswalk(b, fraction=0.5)
    m.add_traffic_light_rule([light], [a.lane(0)])
    m.fix_ground()
    return m


def changed(m, edit):
    before = m.element_digests()
    edit()
    after = m.element_digests()
    return {name for name in {**before, **after} if before.get(name) != after.get(name)}


def test_a_lane_is_widened_where_it_is(town):
    ids = town.lane_ids()
    touched = changed(
        town, lambda: town.update_lane("lane/b/0", width=[(0, 3.5), (50, 4.5), (100, 3.5)])
    )
    assert town.lane_ids() == ids
    assert "lane/b/0" in touched
    assert not any("/far" in name or name == "lane/a/0" for name in touched)


def test_a_kerb_is_raised_with_its_lane(town):
    town.update_lane("lane/far/2", height=(0.3, 0.3))
    top = max(z for _, _, z in town.lane_centerline("lane/far/2"))
    assert top == pytest.approx(0.3)


def test_a_road_is_given_another_line_and_other_heights(town):
    town.update_road("road/far", points=[(0, 400, 0), (60, 420, 0), (120, 400, 0)])
    town.update_road("road/far", elevation=[(0, 1.0), (60, 3.0), (120, 1.0)], speed_limit_kph=30)
    line = town.lane_centerline("lane/far/0")
    assert max(y for _, y, _ in line) > 410
    assert max(z for *_, z in line) == pytest.approx(3.0, abs=0.3)
    assert town.validate() is None


def test_a_road_that_no_longer_meets_the_next_is_found_out(town):
    town.update_road("road/a", start=(0, 0, 0), end=(90, 0, 0))
    with pytest.raises(ValueError, match="connection"):
        town.validate()
    town.update_road("road/a", start=(0, 0, 0), end=(100, 0, 0))
    town.validate()


def test_a_road_takes_what_is_nothing_without_it_along(town):
    assert town.remove_road("road/a") == [LIGHT]
    assert town.road_ids() == ["road/b", "road/far"]
    town.validate()
    with pytest.raises(ValueError):
        town.remove_road("road/a")


def test_two_roads_are_taken_apart(town):
    assert town.disconnect("road/a", "road/b") == 3  # both ways and the pavement
    town.validate()


def test_objects_change_and_keep_their_ids(town):
    assert changed(town, lambda: town.update_object(LIGHT, height=6.5)) == {LIGHT}
    town.update_object(CROSSING, station=20.0, width=3.0)
    with pytest.raises(ValueError):
        town.update_object(CROSSING, height=2.0)
    town.remove_object(SIGN)
    with pytest.raises(ValueError):
        town.remove_object(SIGN)
    town.validate()


def test_the_land_goes_through_what_was_measured(town):
    height = lambda x, y: 0.02 * x + 0.05 * (y - 100)  # noqa: E731
    points = [(x, y, height(x, y)) for x in range(0, 101, 5) for y in range(150, 251, 5)]
    town.set_ground_points(points)
    assert town.terrain_height(52.0, 203.0) == pytest.approx(height(52.0, 203.0), abs=0.02)
    # And still meets the roads.
    assert town.terrain_height(50.0, -3.6) == pytest.approx(0.0, abs=0.2)
    with pytest.raises(ValueError):
        town.set_ground_points([(0, 0, float("nan"))])


def test_an_edit_at_the_edge_leaves_the_rest_of_the_land_alone(town):
    meshes = lambda: {m.id: m.digest for m in town.meshes(tile_size=50.0)}  # noqa: E731
    before = meshes()
    town.update_lane("lane/a/1", width=[(0, 3.5), (50, 5.0), (100, 3.5)])
    after = meshes()
    assert before.keys() == after.keys()
    touched = {name for name in after if before[name] != after[name]}
    assert 0 < len(touched) < len(after) / 4
    assert all(int(name.rpartition("_")[2]) < 4 for name in touched)


def test_dashes_start_where_they_are_seen(town):
    lane = "lane/far/0"
    paint = lambda: next(  # noqa: E731
        m for m in town.meshes(elements=[lane], classes=["road_marking"])
    )
    starts = []
    for phase in (1.0, 4.0):
        town.set_marking_style(lane, "left", dash=(3.0, 6.0), phase=phase)
        starts.append(sorted({round(x, 3) for x, y, _ in paint().vertices if abs(y - 400) < 0.2}))
    assert starts[0][:2] == [1.0, 4.0]
    assert starts[1][:2] == [4.0, 7.0]


def test_a_map_from_a_file_says_that_it_is_one(town, tmp_path):
    assert town.editable
    town.export_proto(tmp_path / "town.pb")
    read = roadgen.read_proto(tmp_path / "town.pb")
    assert not read.editable
    with pytest.raises(ValueError):
        read.update_lane("lane/a/0", width=3.0)
    assert read.element_digests() == town.element_digests()


def test_what_was_said_of_a_road_goes_with_it(town):
    m, a = town, "road/a"
    m.set_evidence(a, "observed")
    m.set_evidence("lane/a/0", "observed")
    m.set_marking_style("lane/a/0", "left", width=0.2)
    m.set_marking_style("lane/b/0", "left", width=0.3)
    m.remove_road(a)
    assert m.issues() == []
    assert m.evidence() == {}


def test_a_ground_held_still_is_one_of_the_surface_settings(town):
    m = town
    m.fix_ground(False)
    assert m.surface()["ground_fixed"] is False
    m.fix_ground()
    held = m.surface()
    assert held["ground_fixed"] is True
    m.fix_ground(False)
    m.set_surface(**held)
    assert m.surface() == held


def test_paint_and_evidence_leave_the_roads_as_they_were(town):
    m, a = town, "road/a"
    revision = m.surface_revision
    m.set_evidence(a, "observed")
    assert m.surface_revision == revision and a in m.evidence()
    before = {mesh.id: mesh.digest for mesh in m.meshes(classes=["road_marking"])}
    m.set_marking_style("lane/a/0", "left", width=0.4)
    assert before != {mesh.id: mesh.digest for mesh in m.meshes(classes=["road_marking"])}
    assert m.lane_road("lane/a/0") == a


def test_a_road_is_put_on_private_land_and_taken_off_it(town):
    assert 'v="private"' not in town.to_lanelet2_osm()
    touched = changed(town, lambda: town.update_road("road/far", private=True))
    assert touched == {"road/far"}
    # Its two driving lanes and its pavement, and nothing of the other roads'.
    assert town.to_lanelet2_osm().count('k="location" v="private"') == 3
    town.update_road("road/far", speed_limit_kph=20)
    kept = roadgen.read_construction(town.construction())
    assert kept.to_lanelet2_osm().count('k="location" v="private"') == 3
    town.update_road("road/far", private=False)
    assert 'v="private"' not in town.to_lanelet2_osm()


def test_a_road_is_added_on_private_land():
    m = roadgen.Map(name="t")
    m.add_road(start=(0, 0, 0), end=(100, 0, 0), lanes=[roadgen.Lane(width=3.5)], private=True)
    assert 'k="location" v="private"' in m.to_lanelet2_osm()
