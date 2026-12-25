"""Improves a place a small change at a time, and takes back what does not help.

    python examples/edit_loop.py out/

It makes a street and a scan of what the street is really like, saves the street as a
project, and opens that again as another program would. Then it goes round: a checkpoint, an
edit, a number that says whether it is better, and either a commit or the checkpoint again.
What to try is a list here. A person, a search or an AI agent can be in its place: nothing
in the loop knows which.

Needs numpy, and no Blender. The scan is made up, and says so in the project.
"""

import argparse
import os

import numpy

import roadgen
from roadgen import evaluate
from roadgen.project import Project
from roadgen.scene import SceneManager

TRUE_WIDTH = 3.8


def street(root):
    m = roadgen.Map(name="loop")
    m.asset_root = root
    lanes = [roadgen.Lane(3.5, "forward"), roadgen.Lane(3.5, "backward")]
    a = m.add_road(start=(0, 0, 0), end=(80, 0, 0), lanes=lanes, name="a")
    b = m.add_road(start=(80, 0, 0), end=(160, 0, 0), lanes=lanes, name="b")
    m.connect(a, b)
    m.fix_ground()
    return m


def height(x):
    """What the street really does: up by 60 cm in the middle."""
    return 0.6 * numpy.sin(numpy.pi * x / 160.0)


def scan():
    x, y = numpy.meshgrid(numpy.linspace(1, 159, 317), numpy.linspace(-3, 3, 13))
    points = numpy.stack([x.ravel(), y.ravel(), height(x.ravel())], axis=1)
    noise = numpy.random.default_rng(0).normal(0.0, 0.01, len(points))
    return points + numpy.stack([0 * noise, 0 * noise, noise], axis=1)


def raise_middle(top):
    """Both roads higher where they meet, which is one edit: either alone tears them."""

    def edit(m):
        m.update_road("road/a", elevation=[(0, 0.0), (40, 0.7 * top), (80, top)])
        m.update_road("road/b", elevation=[(0, top), (40, 0.7 * top), (80, 0.0)])

    return edit


def widen(*roads):
    def edit(m):
        for road in roads:
            m.update_lane("lane/%s/0" % road, width=TRUE_WIDTH)

    return edit


TRIES = [
    ("the middle 30 cm up", raise_middle(0.3)),
    ("the middle 2 m up", raise_middle(2.0)),
    ("one lane wider, and not the next", widen("a")),
    ("the middle 60 cm up", raise_middle(0.6)),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out")
    root = os.path.join(os.path.abspath(parser.parse_args().out), "place")
    seen = scan()
    made = Project(root, SceneManager(street(root), tile_size=40.0))
    made.commit("as drawn", scripts=[__file__])

    project = Project.open(root)
    error = evaluate.cloud(project.map, seen, farthest=5.0)["rmse"]
    print("as drawn: %.3f m from the scan" % error)
    first = project.head
    for what, edit in TRIES:
        baseline = project.checkpoint()
        try:
            with project.transaction():
                edit(project.map)
        except ValueError as wrong:
            print("%s: no map, so nothing was changed (%s)" % (what, str(wrong).splitlines()[-1].strip()))
            continue
        found = evaluate.cloud(project.map, seen, farthest=5.0)["rmse"]
        if found < error:
            changed = project.diff(baseline)["scene"].counts()
            project.commit("%s: %.3f m" % (what, found))
            print("%s: %.3f m, kept; %s" % (what, found, changed))
            error = found
        else:
            project.restore(baseline)
            print("%s: %.3f m, taken back" % (what, found))

    best = project.manager.look().revision
    assert Project.open(root).manager.look().revision == best, "the folder has the best"
    project.restore(first)
    assert project.manager.look().revision == made.manager.look().revision, "and the first"
    for held in project.checkpoints:
        print(held.id, held.parent or "-" * 16, held.note)
    assert error < 0.05
    print("in", root)


if __name__ == "__main__":
    main()
