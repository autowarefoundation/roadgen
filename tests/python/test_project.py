"""A place as a folder: that what is in it is enough to have it again."""

import json
import os
import shutil
from pathlib import Path

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.project import Project
from roadgen.scene import SceneManager, _with_files


def box(size=1.0):
    model = Model("box")
    model.box((-size, -size, 0), (size, size, 2), model.material("Paint", "#a04020"))
    return model


@pytest.fixture
def project(tmp_path):
    m = roadgen.Map(name="town", origin=(35.6, 139.7, 10.0), projection="mgrs")
    m.asset_root = tmp_path / "work"
    main = m.add_road(
        start=(0, 0, 0),
        end=(100, 0, 0),
        lanes=[roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")],
        name="main",
    )
    light = m.add_traffic_light(main.lane(0))
    m.add_traffic_light_rule([light], [main.lane(0)])
    m.set_surface(marking_width=0.2)
    m.generate_land(relief=2.0)
    m.fix_ground()
    attach(
        m,
        "shed",
        box(),
        position=(30, 12, 1),
        semantic_class="building",
        attachment=roadgen.Attachment("foundation"),
    )
    dirt, sky = tmp_path / "dirt.png", tmp_path / "sky.hdr"
    dirt.write_bytes(b"dirt")
    sky.write_bytes(b"sky")
    manager = SceneManager(m, tile_size=50.0)
    manager.set_look("road", image=dirt)
    manager.set_overlay("dirt", dirt, (20, 0), (2, 2))
    manager.environment = manager.environment.replace(skybox=str(sky))
    camera = Camera("front", 64, 48, 60, pose=Transform.looking_at((0, 0, 3), (50, 0, 0)))
    return Project(tmp_path / "place", manager, [camera])


def test_it_is_the_same_from_its_folder_wherever_that_is(project, tmp_path):
    script = tmp_path / "build.py"
    script.write_text("import roadgen\n")
    entry = project.save(scripts=[script], note="first")
    moved = tmp_path / "moved"
    shutil.move(project.directory, moved)
    # Nothing that is made from the rest is needed.
    shutil.rmtree(moved / "cache")
    (moved / "scene_manifest.json").unlink()
    shutil.rmtree(tmp_path / "work")
    again = Project.open(moved)
    assert again.manager.update().after == entry["revision"]
    assert list(again.cameras) == ["front"]
    assert again.cameras["front"].to_dict() == project.cameras["front"].to_dict()
    assert again.history()[0]["note"] == "first"
    assert (moved / "scripts" / "build.py").exists()
    names = {path.name for path in (moved / "assets").iterdir()}
    assert {"shed.glb", "dirt.png", "sky.hdr"} <= names
    assert str(tmp_path) not in (moved / "project.json").read_text()


def test_saving_again_says_what_was_different(project):
    project.save()
    assert project.save()["changed"] == {}
    project.map.update_asset("shed", position=(31, 12, 1))
    changed = project.save()["changed"]
    assert changed["UPDATE_TRANSFORM"] == 1 and "CREATE_OBJECT" not in changed
    assert len(project.history()) == 3


def test_the_maps_and_the_evaluation_are_written(project):
    project.save()
    project.export()
    maps = set(os.listdir(project.path("maps")))
    assert {"map.xodr", "lanelet2_map.osm", "map.ir.json", "map.xodr.trace.json"} <= maps
    pytest.importorskip("numpy")
    done = project.evaluate()
    assert done["hd_map"]["ok"], done["hd_map"]["problems"]
    with open(project.path("evaluation", "evaluation.json"), encoding="utf-8") as file:
        assert json.load(file)["revision"] == project.manager.look().revision


# What it was asked to be


def read(project, *name):
    with open(project.path(*name), encoding="utf-8") as file:
        return file.read()


def rebuilt(project):
    """The same project from its folder alone."""
    return Project.open(project.directory)


def test_an_opened_project_is_edited_as_the_one_that_was_saved(project):
    project.map.update_road("road/main", elevation=[(0, 0.0), (60, 1.0), (100, 0.5)])
    project.save()
    again = rebuilt(project)
    assert again.map.editable
    assert again.map.element_digests() == project.map.element_digests()
    for held in (project, again):
        held.map.update_lane("lane/main/0", width=[(0, 3.5), (100, 4.0)])
        held.map.update_road("road/main", superelevation=[(0, 0.02)])
        held.map.add_road(
            start=(0, 200, 0), end=(100, 200, 0), lanes=[roadgen.Lane(3.0)], name="new"
        )
        held.map.update_asset("shed", position=(35, 12, 1))
    assert again.map.element_digests() == project.map.element_digests()
    assert again.manager.update().after == project.manager.update().after
    # And saved, it is taken up again.
    again.save()
    assert rebuilt(again).manager.update().after == project.manager.state.revision


def test_what_was_put_on_a_map_is_had_from_it_again(project):
    m = project.map
    m.add_junction("cross")
    project.save()
    again = rebuilt(project).map
    assert [road.id for road in again.roads()] == ["road/main"]
    assert [junction.id for junction in again.junctions()] == ["junction/cross"]
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    side = again.add_road(start=(150, 0, 0), end=(250, 0, 0), lanes=lanes, name="side")
    again.connect(again.road("road/main"), side, again.junction("junction/cross"))
    again.add_stop_line(again.road("road/main").lane(0))
    again.validate()
    for ask in (again.road, again.junction):
        with pytest.raises(KeyError):
            ask("road/none")


def test_a_map_that_is_not_its_constructions_is_read_and_says_so(project):
    project.save()
    text = read(project, "construction.json")
    for damage in (
        lambda file: file.write(text + " "),
        lambda file: file.write(""),
    ):
        with open(project.path("construction.json"), "w", encoding="utf-8") as file:
            damage(file)
        with pytest.warns(UserWarning, match="construction.json was changed"):
            again = rebuilt(project)
        assert not again.map.editable
        assert again.map.element_digests() == project.map.element_digests()
    os.remove(project.path("construction.json"))
    with pytest.warns(UserWarning, match="construction.json is gone"):
        assert not rebuilt(project).map.editable
    project.save()
    other = roadgen.Map(name="other")
    other.add_road(start=(0, 0, 0), end=(9, 0, 0), lanes=[roadgen.Lane(3.0)], name="other")
    other.export_proto(project.path("map.roadgen.pb"))
    with pytest.warns(UserWarning, match="map.roadgen.pb was changed"):
        again = rebuilt(project)
    # What the map is read from is the map.
    assert "road/other" in again.map.element_digests()


def test_a_project_from_before_there_were_constructions_is_opened(project, recwarn):
    project.save()
    os.remove(project.path("construction.json"))
    settings = json.loads(read(project, "project.json"))
    del settings["construction"]
    with open(project.path("project.json"), "w", encoding="utf-8") as file:
        json.dump(settings, file)
    again = rebuilt(project)
    assert not recwarn.list and not again.map.editable
    assert again.manager.update().after == project.manager.look().revision
    # It is saved as what it is.
    again.save()
    assert not os.path.exists(again.path("construction.json"))
    assert not rebuilt(again).map.editable


def test_another_versions_construction_is_compared_with_its_map(project, recwarn):
    project.save()
    settings = json.loads(read(project, "project.json"))
    settings["construction"]["roadgen"] = "0.0.1"
    with open(project.path("project.json"), "w", encoding="utf-8") as file:
        json.dump(settings, file)
    assert rebuilt(project).map.editable
    assert not recwarn.list
    project.map.update_lane("lane/main/0", width=3.6)
    with open(project.path("construction.json"), "w", encoding="utf-8") as file:
        file.write(project.map.construction())
    settings["construction"]["sha256"] = project._digest("construction.json")
    with open(project.path("project.json"), "w", encoding="utf-8") as file:
        json.dump(settings, file)
    with pytest.warns(UserWarning, match="0.0.1 made .* elements otherwise"):
        assert rebuilt(project).map.editable


def test_a_construction_is_refused_when_it_is_none():
    for text in ("", "{}", '{"format": "roadgen-construction", "version": 99}'):
        with pytest.raises(ValueError, match="no construction"):
            roadgen.read_construction(text)


# All or nothing


def test_edits_that_are_only_valid_together_are_made_together(project):
    m = project.map
    lanes = [roadgen.Lane(3.5, "forward")]
    first = m.add_road(start=(0, 200, 0), end=(100, 200, 0), lanes=lanes, name="first")
    second = m.add_road(start=(100, 200, 0), end=(200, 200, 0), lanes=lanes, name="second")
    m.connect(first, second)
    m.validate()
    with pytest.raises(ValueError):
        with project.transaction():
            m.update_lane("lane/first/0", width=4.0)
    digests = m.element_digests()
    with project.transaction():
        m.update_lane("lane/first/0", width=4.0)
        m.update_lane("lane/second/0", width=4.0)
    assert m.element_digests() != digests


def everything(project):
    return (
        project.map.element_digests(),
        project.manager.look().revision,
        project.map.scene(),
        {name: camera.to_dict() for name, camera in project.cameras.items()},
    )


def test_an_error_leaves_nothing_of_a_transaction(project):
    before = everything(project)
    with pytest.raises(RuntimeError, match="enough"):
        with project.transaction():
            project.map.remove_road("road/main")
            project.map.remove_asset("shed")
            project.manager.set_look("road", color=(1, 0, 0))
            project.manager.remove_overlay("dirt")
            project.manager.environment = project.manager.environment.replace(fog_density=0.1)
            project.set_camera(Camera("back", 64, 48, 60))
            project.cameras["front"].width = 10
            raise RuntimeError("enough")
    assert everything(project) == before
    held = project.transaction().begin()
    project.map.remove_road("road/main")
    held.rollback()
    assert everything(project) == before
    with pytest.raises(RuntimeError):
        held.rollback()


def test_a_transaction_in_another_goes_back_to_its_own_start(project):
    with project.transaction():
        project.map.update_lane("lane/main/0", width=3.7)
        inner = everything(project)
        with pytest.raises(KeyError):
            with project.transaction():
                project.map.update_lane("lane/main/1", width=3.9)
                raise KeyError
        assert everything(project) == inner


def test_a_project_whose_looks_were_the_scenes_is_opened_with_them(project):
    project.save()
    held = project.map.scene()
    settings = json.loads(read(project, "project.json"))
    construction = json.loads(read(project, "construction.json"))
    # As the version before had them: beside the map, from the folder.
    was = construction["construction"]["scene"]
    said = {name: was.pop(name) for name in ("looks", "overlays", "environment")}
    assert said["looks"] and said["overlays"] and said["environment"]["skybox"]
    construction["version"] = 2
    text = json.dumps(construction)
    Path(project.path("construction.json")).write_text(text, encoding="utf-8")
    settings["version"] = 2
    settings["construction"]["sha256"] = project._digest("construction.json")
    relative = _with_files(
        {"looks": held["looks"], "overlays": held["overlays"]},
        lambda file: str(Path(file).relative_to(project.directory)),
    )
    settings["scene"].update(relative)
    Path(project.path("project.json")).write_text(json.dumps(settings), encoding="utf-8")
    again = Project.open(project.directory)
    assert again.map.scene() == held
    again.save()
    assert Project.open(project.directory).map.scene() == held


# The past


def test_a_checkpoint_is_gone_back_to_with_its_files_in_this_process_or_another(project):
    baseline = project.checkpoint("as surveyed")
    before = everything(project)
    model = Path(project.path("assets", "shed.glb"))
    was = model.read_bytes()
    project.map.update_road("road/main", elevation=[(0, 0.0), (100, 2.0)])
    project.manager.set_look("lane/main/0", color=(1, 0, 0))
    box(2.0).save(model)
    project.map.update_asset("shed", file=str(model))
    later = project.checkpoint()
    after = everything(project)
    assert later.parent == baseline.id and [c.id for c in project.checkpoints] == [
        baseline.id,
        later.id,
    ]
    project.manager.update()
    project.restore(baseline)
    assert everything(project) == before and model.read_bytes() == was
    # What was drawn goes back too.
    assert "UPDATE_MESH" in project.manager.update().counts()
    project.save()
    again = rebuilt(project)
    assert again.head == baseline.id
    again.restore(later.id[:10])
    assert everything(again) == after
    again.map.update_lane("lane/main/0", width=3.6)
    assert again.checkpoint().parent == later.id


def test_the_same_state_is_kept_once(project):
    first = project.checkpoint()
    held = dict(project.checkpoints.store.digests())
    assert project.checkpoint("again").id == first.id
    project.map.update_asset("shed", position=(31, 12, 1))
    project.checkpoint()
    new = set(dict(project.checkpoints.store.digests())) - set(held)
    # The construction, the elements and the scene: no model and no picture.
    assert len(new) <= 3 and len(list(project.checkpoints)) == 2


def operations(found):
    return [json.dumps(held, sort_keys=True) for held in found["scene"].operations]


def test_a_diff_names_what_is_different(project):
    first = project.checkpoint()
    assert not project.diff(first)["scene"]
    project.map.update_asset("shed", position=(31, 12, 1))
    project.map.update_lane("lane/main/0", width=3.6)
    found = project.diff(first)
    assert "lane/main/0" in found["elements"]["changed"]
    assert "asset/shed" in found["scene"].ids("UPDATE_TRANSFORM")
    second = project.checkpoint()
    kept = project.diff(first.id, second.id)
    assert kept["elements"] == found["elements"]
    assert sorted(operations(kept)) == sorted(operations(found))
    back = project.diff(second, first)
    assert back["scene"].before == kept["scene"].after


def test_a_damaged_checkpoint_changes_nothing(project):
    first = project.checkpoint()
    box(2.0).save(project.path("assets", "shed.glb"))
    project.map.update_asset("shed", file=project.path("assets", "shed.glb"))
    before = everything(project)
    store = project.checkpoints.store
    path = dict(store.digests())[first.files["assets/shed.glb"]]
    with open(path, "wb") as file:
        file.write(b"other")
    with pytest.raises(ValueError, match="damaged"):
        project.restore(first)
    assert everything(project) == before
    with pytest.raises(KeyError):
        project.restore("no such")


def test_a_commit_is_saved_and_kept_with_its_scripts_and_evaluations(project, tmp_path):
    script = tmp_path / "build.py"
    script.write_text("one\n")
    os.makedirs(project.path("evaluation"))
    with open(project.path("evaluation", "evaluation.json"), "w") as file:
        file.write('{"score": 1}')
    made = project.commit("first", scripts=[script])
    script.write_text("two\n")
    project.map.update_lane("lane/main/0", width=3.6)
    project.commit("second", scripts=[script])
    assert made.read("scripts/build.py") == b"one\n" and made.evaluation() == {"score": 1}
    again = rebuilt(project)
    assert again.head == project.head != made.id
    assert [entry["note"] for entry in again.history()] == ["first", "second"]
    gone = again.prune()
    assert gone["checkpoints"] == 1 and gone["files"] >= 2
    again.restore(again.head)


def test_a_map_read_from_a_file_has_checkpoints_too(project, tmp_path):
    project.map.export_opendrive(tmp_path / "map.xodr")
    read = roadgen.read_opendrive(tmp_path / "map.xodr")
    held = Project(tmp_path / "read", SceneManager(read))
    model = box().save(tmp_path / "shed.glb")
    first = held.checkpoint()
    with pytest.raises(RuntimeError):
        with held.transaction():
            read.add_asset("a", str(model), position=(1, 20, 0), semantic_class="building")
            raise RuntimeError
    assert not read.assets()
    read.add_asset("a", str(model), position=(1, 20, 0), semantic_class="building")
    second = held.checkpoint()
    held._kept.clear()
    held.restore(first)
    assert not held.map.assets() and not held.map.editable
    with pytest.raises(ValueError, match="read from a file"):
        held.map.roads()
    held.restore(second)
    assert [asset["id"] for asset in held.map.assets()] == ["asset/a"]


def test_where_the_project_is_outlives_it_and_is_never_pruned(project):
    project.save()
    first = project.checkpoint()
    project.map.update_lane("lane/main/0", width=3.6)
    second = project.checkpoint()
    # It was not saved since, and is known all the same.
    again = rebuilt(project)
    assert again.head == second.id
    again.prune()
    assert [held.id for held in again.checkpoints] == [second.id]
    again.restore(second)
    with pytest.raises(KeyError):
        again.restore(first.id)


def test_a_checkpoint_in_a_transaction_that_fails_is_not_where_the_project_is(project):
    first = project.checkpoint()
    with pytest.raises(RuntimeError):
        with project.transaction():
            project.map.update_lane("lane/main/0", width=3.6)
            project.checkpoint()
            raise RuntimeError
    assert project.head == first.id


def test_every_file_of_the_scene_is_kept_whenever_it_came(project, tmp_path):
    textures = tmp_path / "textures"
    textures.mkdir()
    name = roadgen.mesh_materials()["M_Terrain_Grass"]["textures"]["Diffuse"]
    (textures / name).write_bytes(b"grass")
    project.save()
    project.manager.textures = str(textures)
    # Its folder is the root by now, and this is a file outside it.
    late = box().save(tmp_path / "late.glb")
    project.map.add_asset("late", str(late), position=(60, 20, 1), semantic_class="building")
    held = project.checkpoint()
    before = everything(project)
    assert "assets/late.glb" in held.files
    [kept] = [file for file in held.files if file.endswith("/" + name)]
    shutil.rmtree(project.path("assets"))
    shutil.rmtree(textures)
    os.remove(late)
    project.restore(held)
    assert Path(project.path(kept)).read_bytes() == b"grass"
    assert everything(project) == before
