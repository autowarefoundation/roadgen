"""Goes round with a Blender that stays open: edit, change what is different, render what
could have changed, compare, and keep it or take it back.

    python examples/blender_session.py out/ [--worker]

A street is drawn, and a photograph of what it is really like: a second model of it, with
the sign elsewhere and the house another colour, rendered here since there is no camera. So
these numbers say that the loop works, and nothing about a real place. What to try is a
list; a person, a search or an AI agent can be in its place.

Needs `bpy`, or with `--worker` a Blender on the PATH.
"""

import argparse
import os
import time

import roadgen
from roadgen import evaluate
from roadgen.frames import Camera, Transform
from roadgen.modeling import Model, attach
from roadgen.project import Project
from roadgen.scene import SceneManager


def street(root):
    m = roadgen.Map(name="session")
    m.asset_root = root
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    m.add_road(start=(0, 0, 0), end=(80, 0, 0), lanes=lanes, name="a")
    m.fix_ground()
    house = Model("house")
    house.box((-5, -4, 0), (5, 4, 6), house.material("Wall", "#908880"))
    attach(m, "house", house, position=(45, 12, 0), semantic_class="building")
    sign = Model("sign")
    sign.box((-0.1, -1.2, 0), (0.1, 1.2, 3), sign.material("Board", "#1040a0"))
    attach(m, "sign", sign, position=(30, 6, 0))
    return m


def cameras():
    look = Transform.looking_at
    return [
        Camera("ahead", 320, 200, 260, pose=look((5, -2, 2), (60, 4, 1))),
        Camera("behind", 320, 200, 260, pose=look((5, -2, 2), (-60, 4, 1))),
    ]


TRUTH = {"position": (34, 6, 0)}
TRIES = [
    ("the sign 4 m back", lambda p: p.map.update_asset("sign", position=(26, 6, 0))),
    ("the sign 4 m on", lambda p: p.map.update_asset("sign", **TRUTH)),
    ("the house blue", lambda p: p.manager.set_look("asset/house", color=(0.1, 0.2, 0.8))),
    ("the house red", lambda p: p.manager.set_look("asset/house", color=(0.6, 0.1, 0.1))),
]


def photograph(root, worker):
    """What the cameras would have seen: here, a render."""
    there = Project(root, SceneManager(street(root)), cameras())
    TRIES[1][1](there), TRIES[3][1](there)
    with there.open_blender_session(worker=worker) as session:
        session.render(there.path("log"), passes=("rgb",))
    return {c.name: there.path("log", c.name + "_rgb.png") for c in cameras()}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out")
    parser.add_argument("--worker", action="store_true", help="Blender in a process of its own")
    args = parser.parse_args()
    out, worker = os.path.abspath(args.out), args.worker or None
    seen = photograph(os.path.join(out, "really"), worker)

    root = os.path.join(out, "place")
    project = Project(root, SceneManager(street(root)), cameras())
    project.commit("as drawn")
    session = project.open_blender_session(worker=worker)

    def score(views):
        """How far each of the views is from its photograph."""
        if not views:
            return {}
        done = session.render(cameras=views, passes=("rgb",), quality="preview")
        files = {r["camera"]["name"]: r["files"]["rgb"] for r in done["renders"]}
        return {
            name: 1.0 - evaluate.images(seen[name], os.path.join(session.folder, file))["ssim"]
            for name, file in files.items()
        }

    errors = score(cameras())
    print("as drawn: %.4f from the photographs" % sum(errors.values()))
    for what, edit in TRIES:
        baseline = project.checkpoint()
        start = time.perf_counter()
        with project.transaction():
            edit(project)
        patch = project.update()
        session.apply(patch)
        applied = 1e3 * (time.perf_counter() - start)
        views = project.affected_cameras(patch)
        found = {**errors, **score(views)}
        better = sum(found.values()) < sum(errors.values())
        if better:
            errors = found
            project.commit(what, blend=True)
        else:
            project.restore(baseline)
            session.apply(project.update())
        print(
            "%s: %.4f, %s; %r in %.0f ms, %d of %d cameras rendered"
            % (
                what,
                sum(found.values()),
                "kept" if better else "taken back",
                patch,
                applied,
                len(views),
                len(project.cameras),
            )
        )
    revision = session.revision
    session.close()

    # As another process would, from the folder alone.
    with Project.open(root).open_blender_session(worker=worker) as again:
        assert again.revision == revision, "the folder has what was kept"
    print("in", root)


if __name__ == "__main__":
    main()
