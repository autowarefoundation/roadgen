"""A place as a folder: that what is in it is enough to have it again."""

import json
import os
import shutil

import pytest

import roadgen
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.project import Project
from roadgen.scene import SceneManager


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
        assert json.load(file)["revision"] == project.manager.state.revision
