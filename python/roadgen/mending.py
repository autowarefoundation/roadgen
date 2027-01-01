"""What stands at the road and is painted on it, put where a log saw it.

    report = mend(project.map, seen)            # what was added, moved, left and not seen
    for change in report["changes"]:
        print(change["action"], change["kind"], change["element"], change["why"])

`seen` is the `Observations` of a log: `light`, `stop_line` and `crosswalk`, each as often as
it was detected. One detection is no evidence, for a detector sees what is not there; so
those of one thing are brought together first, and a thing is one that was seen at several
moments, and from a fair share of the places it would have been in view from. Then

- what the map has not is added, a light for the lanes it looks at and a stop line for those
  it is across, by the same rules as a survey's are (`Map.lanes_facing`, `Map.lanes_across`);
- what the map has elsewhere is moved, if it is further off than `tolerance`;
- what the vehicle should have seen and did not is told, and is left: that something was in
  the way is as likely as that it is gone.

It changes the map, and says nothing of whether that was right. `improve` does: it mends a
project one kind of thing at a time by what some drives saw, evaluates it against what others
did, and keeps what brought it nearer to that:

    for step in improve(project, seen, held_out):
        print(step["kind"], "kept" if step["kept"] else step["why"], step["before"], step["after"])

Needs numpy.
"""

import math
from collections import Counter
from functools import partial

from .evaluate import _along, _numpy
from .frames import Transform

__all__ = ["improve", "mend"]

#: How big a light's housing is that nobody measured, across and up, in metres: three lamps
#: side by side, as they are in Japan.
_HOUSING = (1.2, 0.4)
#: How far detections of one thing are from its middle, in metres. Of a stop line it is along
#: the lane.
_SPREAD = {"light": 1.5, "stop_line": 1.5, "crosswalk": 3.0}
#: A light that is for no vehicle is not taken for one that is, unless it is this near.
_SURELY = 1.0
#: A stop line further from the one a lane has than this is another, which is not a lane's.
_ANOTHER = 15.0
#: From how far what is on the road and what hangs over it is seen for certain, in metres;
#: how far to the side, as a cosine; and from how many places, two metres apart, it is to
#: have been in view for it to be told that it was not seen.
_IN_VIEW = {"light": (8.0, 40.0), "stop_line": (4.0, 15.0), "crosswalk": (4.0, 15.0)}
_AHEAD, _PLACES = 0.94, 5
_KINDS = {"light": "traffic_light", "stop_line": "stop_line", "crosswalk": "crosswalk"}


def mend(
    road_map, seen, sightings=3, share=0.25, reach=5.0, tolerance=0.3, confidence=0.0,
    origins=("measured", "estimated"), kinds=tuple(_KINDS),
):  # fmt: skip
    """Puts the lights, stop lines and crossings of a map where they were seen.

    A thing is what was seen at `sightings` moments or more, and from `share` of the places
    it was in view from, if there are poses that say so: what a detector makes up is not
    there again from the next. Give 1 and 0 where each observation is already of one thing.
    It is the one of the map that is nearest, within `reach` metres.

    Which way a light looks is its observation's orientation, whose `x` is that way. Without
    one it is taken to look at whoever saw it, which is so if only lights whose lamps are
    seen are detected. Its size is the observation's, if that says one.

    Returns `changes`, a dictionary each: `action`, which is `added`, `moved`, `kept`, `left`
    for what was seen and is not on the map, or `unseen`; `kind`, `element`, `position`, `by`
    how much it was moved, `sightings`, `spread` of them in metres, `lanes`, and `why`. And
    `shift`, how far all that was matched is off in one direction, or `None`: if there is
    one, it is as likely the log that is off as the map, and that is to be put right first."""
    wrong = set(kinds) - set(_KINDS)
    if wrong:
        raise ValueError("this mends %s, not %s" % (", ".join(_KINDS), ", ".join(sorted(wrong))))
    if sightings < 1:
        raise ValueError("a thing is seen once at least")
    mending = _Mending(road_map, seen, sightings, share, reach, tolerance)
    held = {kind: seen.of(kind, origins=origins, confidence=confidence) for kind in kinds}
    # Where one stops comes first: which lanes a light is for goes by it.
    if held.get("stop_line"):
        mending.stop_lines(held["stop_line"])
    if held.get("light"):
        mending.lights(held["light"])
    mending.rules()
    if held.get("crosswalk"):
        mending.crosswalks(held["crosswalk"])
    mending.not_seen([kind for kind in kinds if held[kind]])
    return {"changes": mending.changes, "shift": mending.shift()}


def improve(project, seen, held_out, kinds=("stop_line", "light", "crosswalk"), reach=5.0, **how):
    """Mends a project by `seen`, and keeps of it what `held_out` bears out: the observations
    of other drives, for a log that is held against itself is always right.

    Each kind is an edit by itself, with a checkpoint before it, and is taken back unless it
    has the held out observations nearer to the map than they were, with nothing else that can
    be said of the map by itself any worse. How near is `before` and `after`: the root of the
    mean square of how far each observation of the kind is from what the map has, in metres,
    `reach` for one that it has nothing for. `how` is what else `mend` takes.

    Returns a dictionary for each kind that was seen: `kind`, `kept`, `why` not, `before`,
    `after`, `changes` and `shift`; and `worse`, by the name of what is, the problems that
    there were not before. What is kept is committed."""
    if seen is held_out:
        raise ValueError("the observations that judge an edit are not those it was made by")
    out = []
    for kind in kinds:
        if not seen.of(kind):
            continue
        settings = {"reach": reach}
        first = project.evaluate("before", observations=held_out, settings=settings)
        checkpoint = project.checkpoint("before %s" % _KINDS[kind])
        with project.transaction():
            report = mend(project.map, seen, kinds=(kind,), reach=reach, **how)
        project.update()
        step = {"kind": _KINDS[kind], "kept": False, "why": None, "worse": {}, **report}
        step["before"] = step["after"] = _off(first, held_out, kind, reach)
        out.append(step)
        if not any(it["action"] in ("added", "moved") for it in report["changes"]):
            step["why"] = "there was nothing to do"
            continue
        found = project.evaluate("after", observations=held_out, settings=settings)
        step["after"] = _off(found, held_out, kind, reach)
        step["worse"] = _worse(found, first)
        if report["shift"] is not None:
            step["why"] = "everything is off the same way, and the poses may be what is wrong"
        elif step["before"] is None:
            step["why"] = "the drives that are held out saw none"
        elif step["worse"]:
            step["why"] = "it made worse: " + ", ".join(step["worse"])
        elif step["after"] > 0.99 * step["before"]:
            step["why"] = "what was held out is no nearer to the map for it"
        if step["why"] is None:
            step["kept"] = True
            project.commit("mended %s" % _KINDS[kind])
        else:
            project.restore(checkpoint)
            project.update()
    return out


#: What an evaluation says of a map whatever was seen.
_ITSELF = ("hd_map_problems", "map_issues", "cracks", "ground_gap")


def _worse(found, first):
    """What of the map by itself is worse than it was, and the problems that are new."""
    of = lambda evaluation: {  # noqa: E731
        held["metric"]: held.get("problems", ())
        for held in evaluation["findings"]
        if not held["of"]
    }
    before, after = of(first), of(found)
    return {
        metric: [str(it) for it in after.get(metric, ()) if it not in before[metric]]
        for metric, held in found.compare(first).items()
        if metric in _ITSELF and held["verdict"] in ("worse", "gone")
    }


def _off(evaluation, seen, kind, reach):
    """How far observations of a kind are from the map, those with nothing there as well."""
    its = {held.id for held in seen.of(kind, origins=("measured", "estimated"))}
    if not its:
        return None
    square, matched = 0.0, 0
    for held in evaluation["findings"]:
        mine = its.intersection(held["observations"])
        # A thing's own finding is of the observations of it alone.
        if held["of"] and held["metric"] in ("object_position", "stop_line", "crosswalk") and mine:
            square += len(mine) * min(held["value"], reach) ** 2
            matched += len(mine)
    return math.sqrt((square + (len(its) - matched) * reach**2) / len(its))


class _Thing:
    """What several detections are of. `looks` and `size` are None where nobody knows."""

    __slots__ = "position looks size spread sightings members lanes".split()


class _Mending:
    def __init__(self, road_map, seen, sightings, share, reach, tolerance):
        self.map, self.seen = road_map, seen
        self.sightings, self.share = sightings, share
        self.reach, self.tolerance = reach, tolerance
        self.places = self.along()
        self.changes, self.offsets = [], []
        self.matched, self.touched = set(), {}
        # Changes that are made together, when nothing more is asked of the map as it was.
        self.edits = []

    def edit(self):
        for change in self.edits:
            change()
        self.edits = []

    def objects(self, kind):
        return {it["id"]: it for it in self.map.objects() if it["kind"] == _KINDS[kind]}

    def tell(self, action, kind, element, position, thing=None, by=None, lanes=(), why=None):
        self.changes.append({
            "action": action, "kind": _KINDS[kind], "element": element,
            "position": tuple(round(float(value), 3) for value in position),
            "by": None if by is None else tuple(round(float(value), 3) for value in by),
            "sightings": None if thing is None else thing.sightings,
            "spread": None if thing is None else round(thing.spread, 3),
            "lanes": list(lanes), "why": why,
        })  # fmt: skip

    def name(self, kind):
        """A name nothing of the kind has yet."""
        taken = {name.split("/", 1)[1] for name in self.objects(kind)}
        prefix = {"light": "trafficlight", "crosswalk": "crosswalk"}[kind]
        number = 1
        while True:
            if "%s/seen/%d" % (prefix, number) not in taken:
                yield "seen/%d" % number
            number += 1

    def along(self):
        """Where the vehicle was, two metres apart: when, where, and which way it went."""
        numpy = _numpy()
        times, places, ahead = [], [], []
        for held in sorted(self.seen.of("pose"), key=lambda held: held.time):
            pose = Transform(held.values["position"], held.values["orientation"])
            if places and math.dist(places[-1], pose.position) < 2.0:
                continue
            times.append(held.time)
            places.append(pose.position)
            ahead.append(numpy.subtract(pose.apply((1.0, 0.0, 0.0)), pose.position)[:2])
        if not places:
            return None
        return numpy.array(times), numpy.array(places), numpy.array([_unit(way) for way in ahead])

    def in_view(self, kind, position, looks=None, most=None, aside=_AHEAD):
        """From which of those places a thing was to be seen, if nothing was in the way."""
        _, eyes, ahead = self.places
        least, most = _IN_VIEW[kind][0], most or _IN_VIEW[kind][1]
        away = position - eyes
        far = _numpy().linalg.norm(away[:, :2], axis=1)
        view = (away[:, :2] * ahead).sum(axis=1) >= aside * far
        view &= (far >= least) & (far <= most) & (abs(away[:, 2]) < 10.0)
        if looks is not None:
            view &= away[:, :2] @ -looks > 0.7 * far
        return view

    def seldom(self, kind, position, looks, all_):
        """Whether what is there was seen from too few of the places it was in view from: and
        if so, it is told that it was."""
        if self.places is None or any(held.time is None for held in all_):
            return False
        view = self.in_view(kind, position, looks)
        # From further than where it is sure to be seen it may be seen too.
        those = self.seen_from([held.time for held in all_])
        if those.sum() >= self.share * view.sum():
            return False
        why = "it was seen from %d places, and was in view from %d" % (those.sum(), view.sum())
        self.tell("left", kind, None, position, why=why)
        return True

    def seen_from(self, times):
        """Which of those places something was seen from, by when it was."""
        numpy = _numpy()
        near = numpy.searchsorted(self.places[0], times, side="right") - 1
        out = numpy.zeros(len(self.places[0]), bool)
        out[numpy.clip(near, 0, None)] = True
        return out

    def coming(self):
        """Where each lane of a road ends, and the way one goes there."""
        numpy = _numpy()
        ends, ways = [], []
        for lane in self.map.lane_ids():
            if self.map.lane_type(lane) != "driving":
                continue
            if self.map.road_junction(self.map.lane_road(lane)) is None:
                line = numpy.array(self.map.lane_centerline(lane))
                ends.append(line[-1])
                ways.append(_unit((line[-1] - line[-2])[:2]))
        return numpy.array(ends).reshape(-1, 3), numpy.array(ways).reshape(-1, 2)

    def facing(self, position, times, guess):
        """Which way a light looks that was seen at some times: straight at one of the lanes
        that come to it, the one that has the vehicle before the light where it was seen from,
        and not where it was in view and was not seen."""
        numpy = _numpy()
        ends, ways = self.lanes
        away = (position - ends)[:, :2]
        ahead = (away * ways).sum(axis=1)
        aside = numpy.abs(away[:, 0] * ways[:, 1] - away[:, 1] * ways[:, 0])
        looks = -ways[(ahead > -6.0) & (ahead < 60.0) & (aside < 15.0 + 0.35 * abs(ahead))]
        if not len(looks):
            return guess
        view = self.in_view("light", position, most=60.0, aside=0.8)
        away = (self.places[1][view] - position)[:, :2]
        away = away / numpy.linalg.norm(away, axis=1)[:, None]
        was = self.seen_from(times)[view]
        before = looks @ away.T
        # It is there by itself, or back to back with another, which is less likely.
        alone = _likely(before, was)
        likely = numpy.maximum(alone, _likely(numpy.abs(before), was) - 2.0)
        return looks[(likely + 3.0 * looks @ guess).argmax()]

    # What was seen

    def ego(self, held):
        try:
            return None if held.time is None else self.seen.ego(held.time)
        except ValueError:
            return None

    def weight(self, held, position):
        """What is seen from far is seen less well."""
        ego = self.ego(held)
        far = 0.0 if ego is None else math.dist(ego.position, position)
        return max(held.confidence, 1e-3) / (1.0 + (far / 10.0) ** 2)

    def things(self, kind, all_, positions, looks=None, known=()):
        """Detections brought together, those of the most first."""
        numpy = _numpy()
        positions = numpy.array(positions, dtype=float).reshape(-1, 3)
        weights = numpy.array([self.weight(*each) for each in zip(all_, positions)])
        stamps = [_stamp(held) for held in all_]
        radius = _SPREAD[kind]
        left, out = numpy.ones(len(all_), bool), []
        while left.any():
            its = numpy.flatnonzero(left)
            cells = numpy.floor(positions[its] / radius).astype(int)
            _, of, count = numpy.unique(cells, axis=0, return_inverse=True, return_counts=True)
            seed = its[of.reshape(-1) == count.argmax()]
            reach = radius
            while True:
                own, middle, way, twice = self.gather(
                    all_, positions, weights, looks, known, its, seed, reach
                )
                # Two at one moment are two things, now and then that of a detector that tells
                # one twice.
                if twice <= 0.3 or reach < 0.3:
                    break
                reach /= 2.0
            left[own] = False
            thing = _Thing()
            thing.position, thing.looks, thing.members = middle, way, own
            thing.sightings = len({stamps[k] for k in own})
            off = ((positions[own] - middle) ** 2).sum(axis=1)
            thing.spread = float(math.sqrt(numpy.average(off, weights=weights[own])))
            thing.size, thing.lanes = None, []
            # What is left over of a thing, or told of it twice at one moment, is not another.
            twin = any(
                math.dist(other.position, middle) < 2.0 * radius
                and (way is None or other.looks @ way > 0.0)
                and thing.sightings * 2 < other.sightings
                for other in out
            )
            if twin or thing.sightings < self.sightings:
                continue
            if not self.seldom(kind, middle, way, [all_[k] for k in own]):
                out.append(thing)
        return sorted(out, key=lambda thing: -thing.sightings), weights

    def gather(self, all_, positions, weights, looks, known, its, seed, radius):
        """Those of `its` that are of one thing round about `seed`, its middle, the way it
        looks, and the share of the moments it was seen at that have more than one there."""
        numpy = _numpy()
        stamps = [_stamp(held) for held in all_]
        middle = numpy.average(positions[seed], axis=0, weights=weights[seed])
        way = None if looks is None else _unit(looks[seed].sum(axis=0))
        for _ in range(8):
            far = numpy.linalg.norm(positions[its] - middle, axis=1)
            near = far <= radius
            if way is not None:
                # Two lights back to back are nearer to each other than what is seen of one is.
                near &= looks[its] @ way >= 0.0
            if not near.any():
                near = its == seed[0]
            every = its[near]
            own = _one_each(every, far[near], stamps)
            moved = numpy.average(positions[own], axis=0, weights=weights[own])
            if looks is not None:
                way = _unit(looks[own].sum(axis=0))
                if not any(known[k] for k in own):
                    way = self.facing(moved, [all_[k].time for k in own], way)
            done = numpy.allclose(moved, middle, atol=1e-6)
            middle = moved
            if done:
                break
        moments = [stamps[k] for k in every]
        twice = sum(count > 1 for count in Counter(moments).values()) / len(own)
        return own, middle, way, twice

    def match(self, things, places, fits):
        """Which of the map's each thing is: the nearest pairs first."""
        pairs = sorted(
            (math.dist(thing.position, place), number, name)
            for number, thing in enumerate(things)
            for name, place in places.items()
            if math.dist(thing.position, place) <= self.reach and fits(thing, name)
        )
        of, taken = {}, set()
        for _, number, name in pairs:
            if number not in of and name not in taken:
                of[number] = name
                taken.add(name)
        return [of.get(number) for number in range(len(things))]

    def off(self, kind, name, thing, place, lanes, move):
        """Moves what is off by more than it may be, and tells it."""
        by = thing.position - _numpy().asarray(place)
        self.matched.add(name)
        self.offsets.append(by)
        if math.hypot(*by) <= self.tolerance:
            self.tell("kept", kind, name, place, thing, by, lanes)
            return
        self.edits.append(move)
        self.tell("moved", kind, name, thing.position, thing, by, lanes)

    # Of each kind

    def stop_lines(self, all_):
        """A line is of the lanes it is across, and of each it is how far back it is: which
        is all that a map has of it, and is not blurred by how much of the line was seen."""
        numpy = _numpy()
        lanes, astray = {}, []
        for held in all_:
            points = held.values["points"]
            ends = _ends(points)
            across = self.map.lanes_across(*ends)
            if not across:
                astray.append(held)
            weight = self.weight(held, points.mean(axis=0))
            for lane, end, setback in across:
                its = lanes.setdefault(lane.id, (lane, end, []))[2]
                its.append((setback, weight, held, points.mean(axis=0)))
        objects = self.objects("stop_line")
        has = {lane: name for name, it in objects.items() for lane in it["lanes"]}
        radius, new = _SPREAD["stop_line"], []
        for name, (lane, end, its) in lanes.items():
            setbacks, weights = (numpy.array([it[k] for it in its]) for k in (0, 1))
            near = numpy.abs(setbacks[:, None] - setbacks) <= radius
            own = near[(near @ weights).argmax()]
            thing = _Thing()
            thing.sightings = len({_stamp(its[k][2]) for k in numpy.flatnonzero(own)})
            if thing.sightings < self.sightings:
                continue
            setback = float(numpy.average(setbacks[own], weights=weights[own]))
            thing.spread = float(
                math.sqrt(numpy.average((setbacks[own] - setback) ** 2, weights=weights[own]))
            )
            thing.position = numpy.average(
                [its[k][3] for k in numpy.flatnonzero(own)], axis=0, weights=weights[own]
            )
            its = [its[k][2] for k in numpy.flatnonzero(own)]
            if self.seldom("stop_line", thing.position, None, its):
                continue
            line = has.get(name)
            if line is None:
                new.append((lane, end, setback, thing))
                continue
            place = numpy.array(objects[line]["lines"][0])
            now = [it[2] for it in self.map.lanes_across(*_ends(place)) if it[0].id == name]
            self.matched.add(line)
            place = place.mean(axis=0)
            if not now or abs(now[0] - setback) > _ANOTHER:
                why = "the lane has a stop line that is further than %g m from it" % _ANOTHER
                self.tell("left", "stop_line", line, thing.position, thing, lanes=[name], why=why)
                continue
            ahead = _heading(self.map.lane_centerline(name), place)
            by = numpy.append(ahead * (now[0] - setback), 0.0)
            if abs(now[0] - setback) <= self.tolerance:
                self.tell("kept", "stop_line", line, place, thing, by, [name])
            else:
                self.edits.append(partial(self.map.update_object, line, setback=setback))
                self.tell("moved", "stop_line", line, place + by, thing, by, [name])
        if astray:
            places = [held.values["points"].mean(axis=0) for held in astray]
            for thing in self.things("stop_line", astray, places)[0]:
                why = "it is across no lane of a road"
                self.tell("left", "stop_line", None, thing.position, thing, why=why)
        self.edit()
        for lane, end, setback, thing in new:
            line = self.map.add_stop_line(lane, end=end, setback=setback)
            self.touched[lane.id] = lane
            self.matched.add(line)
            self.tell("added", "stop_line", line, thing.position, thing, lanes=[lane.id])

    def lights(self, all_):
        numpy = _numpy()
        self.lanes = self.coming()
        positions = [held.values["position"] for held in all_]
        looks, known = [], []
        for held in all_:
            way, sure = self.looks(held)
            looks.append(way)
            known.append(sure)
        looks = numpy.array(looks).reshape(-1, 2)
        blind = [held for held, way in zip(all_, looks) if not way.any()]
        if blind:
            raise ValueError(
                "%s and %d others do not say which way they look, and it is not known where "
                "the vehicle was: give poses, or a Transform whose x is that way"
                % (blind[0].id, len(blind) - 1)
            )
        things, weights = self.things("light", all_, positions, looks, known)
        objects, places = self.objects("light"), {}
        for name, it in objects.items():
            left, right = numpy.array(it["lines"][0])[[0, -1]]
            places[name] = (left + right) / 2.0 + [0.0, 0.0, (it["height"] or _HOUSING[1]) / 2.0]
        for thing in things:
            sizes = [all_[k].values.get("size") for k in thing.members]
            sizes = [size for size in sizes if size is not None]
            thing.size = numpy.median(sizes, axis=0) if sizes else numpy.array(_HOUSING)
            thing.lanes = self.map.lanes_facing(self.foot(thing), tuple(thing.looks.tolist()))

        def fits(thing, name):
            near = math.dist(thing.position, places[name]) <= _SURELY
            looks = _looks(numpy.array(objects[name]["lines"][0])[[0, -1]])
            return (thing.lanes or near) and looks @ thing.looks > 0.5

        models, new = {}, []
        for it in self.map.asset_states():
            for element in it["elements"]:
                models.setdefault(element, []).append(it)
        names = self.name("light")
        for thing, name in zip(things, self.match(things, places, fits)):
            if name is not None:
                lanes = objects[name]["lanes"]
                move = partial(self.move_light, name, objects[name], thing, models.get(name, ()))
                self.off("light", name, thing, places[name], lanes, move)
                continue
            if not thing.lanes:
                why = "it looks at no lane that stops before it, or hangs as low as one for people"
                self.tell("left", "light", None, thing.position, thing, why=why)
                continue
            new.append(thing)
        self.edit()
        for thing in new:
            name = self.hang(next(names), thing, thing.lanes)
            self.matched.add(name)
            lanes = [lane.id for lane in thing.lanes]
            self.tell("added", "light", name, thing.position, thing, lanes=lanes)

    def looks(self, held):
        """Which way a light looks in plan, and whether that was told."""
        numpy = _numpy()
        position, turn = held.values["position"], held.values.get("orientation")
        if turn is not None:
            ahead = Transform((0.0, 0.0, 0.0), turn).apply((1.0, 0.0, 0.0))
            return _unit(numpy.array(ahead[:2])), True
        ego = self.ego(held)
        if ego is None:
            return numpy.zeros(2), False
        # Those it is for come to it from afar, and those far from it are before it.
        away = numpy.subtract(ego.position, position)[:2]
        return away * float(numpy.linalg.norm(away)), False

    @staticmethod
    def foot(thing):
        x, y, z = thing.position.tolist()
        return x, y, z - float(thing.size[1]) / 2.0

    def hang(self, name, thing, lanes):
        x, y, z = self.foot(thing)
        # The left of whoever looks at it.
        aside = [value * float(thing.size[0]) / 2.0 for value in (thing.looks[1], -thing.looks[0])]
        left, right = ((x + s * aside[0], y + s * aside[1], z) for s in (1.0, -1.0))
        for lane in lanes:
            self.touched[lane.id] = lane
        return self.map.add_traffic_light_seen(name, left, right, float(thing.size[1]), lanes)

    def move_light(self, name, held, thing, models):
        numpy = _numpy()
        x, y, z = thing.position.tolist()
        foot = x, y, z - (held["height"] or _HOUSING[1]) / 2.0
        was = numpy.array(held["lines"][0])[[0, -1]].mean(axis=0)
        self.map.update_object(name, position=foot)
        for model in models:
            place = numpy.array(model["position"]) + foot - was
            self.map.update_asset(model["id"], position=tuple(place.tolist()))

    def rules(self):
        """The lanes with something new are under all the lights there are for them."""
        if not self.touched:
            return
        lights, lines = self.objects("light"), self.objects("stop_line")
        for name, lane in self.touched.items():
            its = [light for light, it in lights.items() if name in it["lanes"]]
            line = next((line for line, it in lines.items() if name in it["lanes"]), None)
            if its:
                self.map.set_traffic_lights(lane, its, line)

    def crosswalks(self, all_):
        numpy = _numpy()
        boxes = [_box(held.values["points"]) for held in all_]
        all_ = [held for held, box in zip(all_, boxes) if box is not None]
        boxes = [box for box in boxes if box is not None]
        if not boxes:
            return
        things, weights = self.things("crosswalk", all_, [box[0] for box in boxes])
        objects, places, ways = self.objects("crosswalk"), {}, {}
        for name, it in objects.items():
            left, right = (numpy.array(line)[[0, -1]] for line in it["lines"])
            places[name] = (left.mean(axis=0) + right.mean(axis=0)) / 2.0
            ways[name] = _unit((left[1] - left[0] + right[1] - right[0])[:2])
        corners = {}
        for thing in things:
            corners[id(thing)] = self.rectangle(
                [boxes[k] for k in thing.members], weights[thing.members], thing.position[2]
            )
            thing.position = numpy.mean(corners[id(thing)], axis=(0, 1))

        def fits(thing, name):
            (from_, to), (beside, _) = corners[id(thing)]
            # Which side of one that is about square is the kerb's is a guess.
            square = 0.7 < math.dist(from_, to) / math.dist(from_, beside) < 1.4
            return square or abs(numpy.dot(_unit((to - from_)[:2]), ways[name])) > 0.7

        names, new = self.name("crosswalk"), []
        for thing, name in zip(things, self.match(things, places, fits)):
            if name is not None:
                station = self.station(objects[name], thing)
                move = partial(self.move_crosswalk, name, thing, station)
                self.off("crosswalk", name, thing, places[name], objects[name]["lanes"], move)
                continue
            left, right = (list(map(tuple, edge.tolist())) for edge in corners[id(thing)])
            new.append((left, right, thing))
        self.edit()
        new = [(self.map.add_crosswalk_seen(next(names), *edges), thing) for *edges, thing in new]
        # Which lanes it is across is known once it is there.
        objects = self.objects("crosswalk")
        for name, thing in new:
            lanes = objects[name]["lanes"]
            if lanes:
                self.matched.add(name)
                self.tell("added", "crosswalk", name, thing.position, thing, lanes=lanes)
            else:
                self.map.remove_object(name)
                why = "it is across no lane"
                self.tell("left", "crosswalk", None, thing.position, thing, why=why)

    def rectangle(self, boxes, weights, height):
        """The two edges, kerb to kerb, of what several rectangles are of."""
        numpy = _numpy()
        # Angles of lines, which are the same half a turn on; and of rectangles as good as
        # square, a quarter.
        middle, along, (long, wide) = max(zip(weights, boxes), key=lambda pair: pair[0])[1]
        if long < 1.2 * wide:
            across = numpy.array([-along[1], along[0]])
            if self.over(middle, across, wide) > self.over(middle, along, long):
                along = across
        angle = math.atan2(along[1], along[0])
        turns, spans = [], []
        for _, other, _ in boxes:
            off = math.atan2(other[1], other[0]) - angle
            turns.append((off + math.pi / 4) % (math.pi / 2) - math.pi / 4)
        angle += float(numpy.average(turns, weights=weights))
        along = numpy.array([math.cos(angle), math.sin(angle)])
        across = numpy.array([-along[1], along[0]])
        for centre, other, size in boxes:
            sides = [other * size[0] / 2.0, numpy.array([-other[1], other[0]]) * size[1] / 2.0]
            spans.append([
                numpy.dot(centre[:2], way) + sign * max(abs(side @ way) for side in sides)
                for way in (along, across) for sign in (-1.0, 1.0)
            ])  # fmt: skip
        low, high, near, far = (_median(values, weights) for values in zip(*spans))
        corner = lambda a, b: numpy.append(along * a + across * b, height)  # noqa: E731
        return [numpy.array([corner(low, side), corner(high, side)]) for side in (far, near)]

    def over(self, middle, way, long):
        ends = ([*(middle[:2] + way * s * long / 2.0).tolist(), float(middle[2])] for s in (-1, 1))
        return len(self.map.lanes_across(*map(tuple, ends)))

    def station(self, held, thing):
        """Where along the road of a crossing's first lane it is."""
        numpy = _numpy()
        if not held["lanes"]:
            return None
        line = self.map.reference_line(self.map.lane_road(held["lanes"][0]))
        track = numpy.array([point for _, point in line])
        _, along = _along(track, thing.position[None])
        chain = numpy.r_[0.0, numpy.linalg.norm(numpy.diff(track, axis=0), axis=1).cumsum()]
        return float(numpy.interp(along[0], chain, [station for station, _ in line]))

    def move_crosswalk(self, name, thing, station):
        try:
            self.map.update_object(name, position=tuple(thing.position.tolist()))
        except ValueError:
            # One that is of a road has a place along that, and no other.
            self.map.update_object(name, station=station)

    # What was not

    def not_seen(self, kinds):
        """Things that were ahead of the vehicle and that nothing was seen of."""
        numpy = _numpy()
        if self.places is None:
            return
        for kind in kinds:
            for name, it in self.objects(kind).items():
                if name in self.matched:
                    continue
                line = numpy.concatenate([numpy.array(line)[[0, -1]] for line in it["lines"]])
                middle = line.mean(axis=0)
                looks = _looks(line) if kind == "light" else None
                count = self.in_view(kind, middle, looks).sum()
                if count >= _PLACES:
                    why = "it was ahead at %d places, and nothing was seen there" % count
                    self.tell("unseen", kind, name, middle, lanes=it["lanes"], why=why)

    def shift(self):
        """How far all that was matched is off together, if it is."""
        numpy = _numpy()
        if len(self.offsets) < 5:
            return None
        offsets = numpy.array(self.offsets)
        middle = numpy.median(offsets, axis=0)
        rest = numpy.median(numpy.linalg.norm(offsets - middle, axis=1))
        off = float(numpy.linalg.norm(middle))
        if off <= self.tolerance or off < 2.0 * rest:
            return None
        return tuple(round(float(value), 3) for value in middle)


def _likely(before, was):
    """How likely it is, as a logarithm, that a light was seen from some places and not from
    the others, by the cosine of how far each is from straight before it. How often it is
    seen from where it can be is not known, for something may be in the way: it is taken to
    be as often as fits best."""
    numpy = _numpy()
    # As good as from straight before it up to some way aside, and then ever less.
    share = 0.05 + 0.95 * numpy.clip(before, 0.0, 0.7) / 0.7
    best = None
    for often in (0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 0.95):
        chance = often * share
        whole = (numpy.log(chance) * was + numpy.log(1.0 - chance) * ~was).sum(axis=1)
        best = whole if best is None else numpy.maximum(best, whole)
    return best


def _stamp(held):
    """What tells one moment of one detector from another."""
    return held.id if held.time is None else (held.source, held.time)


def _one_each(own, far, stamps):
    """Of what was seen at one moment only the nearest: two detections are two things."""
    numpy = _numpy()
    best = {}
    for _, k in sorted(zip(far.tolist(), own.tolist())):
        best.setdefault(stamps[k], k)
    return numpy.array(sorted(best.values()))


def _unit(vector):
    long = float(_numpy().linalg.norm(vector))
    return vector / long if long > 1e-9 else vector * 0.0


def _looks(line):
    """Which way a light looks whose lower edge goes from the left of who looks at it."""
    along = _unit((line[1] - line[0])[:2])
    return _numpy().array([along[1], -along[0]])


def _ends(points):
    """The two points of a line that are furthest from each other in plan."""
    numpy = _numpy()
    middle = points.mean(axis=0)
    _, _, ways = numpy.linalg.svd(points[:, :2] - middle[:2], full_matrices=False)
    along = (points[:, :2] - middle[:2]) @ ways[0]
    return tuple(tuple(points[k].tolist()) for k in (along.argmin(), along.argmax()))


def _heading(line, place):
    """The way a line goes where it is nearest to a place."""
    numpy = _numpy()
    line = numpy.array(line)[:, :2]
    middles = (line[1:] + line[:-1]) / 2.0
    nearest = numpy.linalg.norm(middles - place[:2], axis=1).argmin()
    return _unit(line[nearest + 1] - line[nearest])


def _box(points):
    """The smallest rectangle round some points in plan: its middle, the way its longer side
    goes, and the lengths of the two. None of points that are on one line."""
    numpy = _numpy()
    flat = points[:, :2]
    best = None
    for angle in numpy.radians(numpy.arange(0.0, 90.0, 1.0)):
        along = numpy.array([math.cos(angle), math.sin(angle)])
        across = numpy.array([-along[1], along[0]])
        a, b = flat @ along, flat @ across
        long, wide = numpy.ptp(a), numpy.ptp(b)
        if best is None or long * wide < best[0]:
            middle = along * (a.min() + a.max()) / 2.0 + across * (b.min() + b.max()) / 2.0
            best = long * wide, middle, *((along, (long, wide)) if long >= wide
                                          else (across, (wide, long)))  # fmt: skip
    _, middle, along, size = best
    if size[1] < 0.5:
        return None
    return numpy.append(middle, points[:, 2].mean()), along, size


def _median(values, weights):
    numpy = _numpy()
    values, weights = numpy.asarray(values), numpy.asarray(weights)
    order = numpy.argsort(values)
    share = weights[order].cumsum() / weights.sum()
    return float(values[order][numpy.searchsorted(share, 0.5)])
