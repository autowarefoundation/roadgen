"""How a map stands against everything that was seen of its place, and where to look next.

    evaluation = project.evaluate(observations=seen, renders=session.render())
    evaluation.is_improved()                             # than the checkpoint it is at
    evaluation.worst("point_to_plane", by="element")     # what to do next
    evaluation.compare(baseline)                         # number by number

`roadgen.evaluate` has a function for each question. This asks all that the `Observations`
have something to say on, and has each answer as a finding of one shape:

    {"metric": "point_to_plane", "unit": "m", "value": 0.034, "better": "lower",
     "of": {"element": "lane/main/0"}, "statistics": {...},
     "observations": ["cloud/3"], "origins": ["measured"]}

`of` is empty for all of it together, or says the one `element`, `asset`, `tile`, `class` or
`camera` it is of. `value` is the root of the mean square of errors, and otherwise what
`METRICS` says. An `Evaluation` is a dict, and goes into JSON as it is.

Needs numpy, and Pillow for pictures that are files.
"""

import math
import os

from . import evaluate as measures
from . import lens as _lens
from ._roadgen import semantic_classes
from .driven import driven
from .evaluate import _numpy, statistics
from .frames import Camera, Transform
from .scene import _read_json

__all__ = ["METRICS", "Evaluation", "against"]

#: What each number is in, and which way it is better. A number of no unit is a share or a
#: likeness, from 0 to 1, or a count.
METRICS = {
    # Geometry
    "point_to_surface": ("m", "lower"),
    "point_to_plane": ("m", "lower"),
    "point_to_point": ("m", "lower"),
    "chamfer": ("m", "lower"),
    "surface_normal": ("deg", "lower"),
    "unexplained_points": ("share", "lower"),
    "elevation": ("m", "lower"),
    "lane_boundary": ("m", "lower"),
    "stop_line": ("m", "lower"),
    "crosswalk": ("m", "lower"),
    "object_position": ("m", "lower"),
    "object_angle": ("deg", "lower"),
    "unmatched_observations": ("count", "lower"),
    "depth": ("m", "lower"),
    "ground_gap": ("m", "lower"),
    "cracks": ("count", "lower"),
    # Where was driven
    "wrong_way": ("share", "lower"),
    "off_lane": ("share", "lower"),
    "missing_connections": ("count", "lower"),
    # Appearance
    "psnr": ("dB", "higher"),
    "ssim": ("likeness", "higher"),
    "lpips": ("distance", "lower"),
    "color_difference": ("dE76", "lower"),
    "semantic_iou": ("share", "higher"),
    "instance_iou": ("share", "higher"),
    "marking_alignment": ("px", "lower"),
    "texture_coverage": ("share", "higher"),
    # HD map
    "hd_map_problems": ("count", "lower"),
    "map_issues": ("count", "lower"),
}

#: How much of a change is one at all, by unit: less is noise.
_LEAST = {"m": 5e-4, "deg": 0.01, "px": 0.02, "dB": 0.02, "dE76": 0.02, "count": 0.5}


class Evaluation(dict):
    """`findings`, `warnings` and `errors`, with the `revision` of the scene it is of. The
    warnings and errors are `code`, `about` and `message` each."""

    #: What `is_improved` compares with if it is told nothing: an evaluation, or what
    #: makes one.
    baseline = None

    def value(self, metric, **of):
        """One number, or `None` if there is none: `value("depth", camera="front")`."""
        for held in self["findings"]:
            if held["metric"] == metric and held["of"] == of:
                return held["value"]
        return None

    def worst(self, metric=None, by=None, count=10):
        """The findings of a metric that are farthest from good, the worst first: of each
        `element`, `asset`, `tile`, `class` or `camera`. With no metric, of each metric."""
        by = (by,) if isinstance(by, str) else by
        kept = [
            held
            for held in self["findings"]
            if held["value"] is not None
            and len(held["of"]) == 1
            and (metric is None or held["metric"] == metric)
            and (by is None or next(iter(held["of"])) in by)
        ]
        groups = {}
        for held in kept:
            groups.setdefault(held["metric"], []).append(held)
        out = []
        for held in groups.values():
            sign = -1.0 if held[0]["better"] == "lower" else 1.0
            out += sorted(held, key=lambda held: sign * held["value"])[:count]
        return out

    def compare(self, baseline, by=0.01):
        """What became of each number of everything together: `before`, `after`, and
        whether it is `better`, `worse` or the `same`, which is within the share `by` of
        what it was or too little to tell; or `gone`, where the baseline had one and this
        has nothing to work it out from."""
        before = {held["metric"]: held for held in baseline["findings"] if not held["of"]}
        out = {}
        for held in self["findings"]:
            metric, was = held["metric"], before.get(held["metric"])
            if held["of"] or was is None or None in (held["value"], was["value"]):
                continue
            change = held["value"] - was["value"]
            least = max(_LEAST.get(held["unit"], 1e-3), by * abs(was["value"]))
            if held["unit"] == "count":
                least = _LEAST["count"]
            verdict = "same"
            if abs(change) >= least:
                verdict = "better" if (change < 0) == (held["better"] == "lower") else "worse"
            out[metric] = {"before": was["value"], "after": held["value"], "verdict": verdict}
        for metric, was in before.items():
            if was["value"] is not None and metric not in out:
                out[metric] = {"before": was["value"], "after": None, "verdict": "gone"}
        return out

    def is_improved(self, baseline=None, metrics=None, by=0.01):
        """Whether something is better than in `baseline` and nothing is worse or gone: a
        map is no better for not having what was seen. `metrics`
        are those that count, if not all do: a road that is moved to where it was measured
        may cost a picture some of its likeness, and whether that is worth it is not
        known here."""
        if baseline is None:
            baseline = self.baseline() if callable(self.baseline) else self.baseline
        if baseline is None:
            raise ValueError("there is nothing to compare with: is_improved(baseline)")
        self.baseline = baseline
        compared = self.compare(baseline, by=by)
        verdicts = {
            held["verdict"] for name, held in compared.items() if metrics is None or name in metrics
        }
        return "better" in verdicts and not verdicts & {"worse", "gone"}


class _Findings:
    """What is being found out, as it is."""

    def __init__(self):
        self.findings, self.warnings, self.errors = [], [], []
        # The observations that say where something is, and those of them that are of
        # nothing the map has there.
        self.placed, self.unmatched = [], []

    def warn(self, code, about, message):
        self.warnings.append({"code": code, "about": about, "message": message})

    def fail(self, code, about, message):
        self.errors.append({"code": code, "about": about, "message": message})

    def unmatch(self, held, code, message, wrong=False):
        """That an observation could be held against nothing."""
        self.unmatched.append(held)
        (self.fail if wrong else self.warn)(code, held.id, message)

    def add(self, metric, value, seen=(), statistics=None, of=None, **more):
        unit, better = METRICS[metric]
        value = None if value is None else float(value)
        if value is not None and not math.isfinite(value):
            value = None
        self.findings.append(
            {
                "metric": metric,
                "value": value,
                "unit": unit,
                "better": better,
                "of": dict(of or {}),
                **({} if statistics is None else {"statistics": statistics}),
                "observations": [held.id for held in seen],
                "origins": sorted({held.origin for held in seen}),
                **more,
            }
        )

    def errors_of(self, metric, errors, seen, groups=(), limits=(0.02, 0.05, 0.1, 0.2)):
        """A finding of errors all together, and one of each part of them: `groups` is what
        a part is by, for each error the number of its own, or -1, and the numbers' names."""
        numpy = _numpy()
        errors = numpy.asarray(errors, float)
        whole = statistics(errors, limits)
        self.add(metric, whole.get("rmse"), seen, whole)
        for by, numbers, names in groups:
            for name, where in _parts(numbers, names):
                part = statistics(errors[where], limits)
                self.add(metric, part["rmse"], seen, part, {by: name})


def _parts(numbers, names):
    """The places in a list of numbers of each there is in it, by its name."""
    numpy = _numpy()
    order = numpy.argsort(numbers, kind="stable")
    there, starts = numpy.unique(numpy.asarray(numbers)[order], return_index=True)
    for number, where in zip(there.tolist(), numpy.split(order, starts[1:])):
        if number >= 0:
            yield names[number], where


def _named(names):
    """A list of names as numbers and what they are of, for `_parts`; `None` is of none."""
    held = {}
    numbers = [-1 if name is None else held.setdefault(name, len(held)) for name in names]
    return _numpy().array(numbers, int), list(held)


def _tiles(points, tile_size):
    """The tile of each point, as numbers and names."""
    numpy = _numpy()
    tiles = numpy.floor(points[:, :2] / tile_size).astype("i8")
    low = tiles.min(axis=0)
    wide = int(tiles[:, 1].max() - low[1]) + 1
    places, numbers = numpy.unique((tiles - low) @ [wide, 1], return_inverse=True)
    names = [[place // wide + int(low[0]), place % wide + int(low[1])] for place in places.tolist()]
    return numbers.reshape(-1), names


def _repeated(names, parts):
    """The group of errors that come in parts, each of which is of one name."""
    numbers, held = _named(names)
    return _numpy().repeat(numbers, [len(part) for part in parts]), held


def against(
    road_map,
    observations=None,
    renders=None,
    appearance=None,
    revision=None,
    tile_size=50.0,
    origins=("measured", "estimated"),
    confidence=0.0,
    farthest=2.0,
    reach=5.0,
    spacing=0.1,
    lpips=False,
):
    """Everything that `observations` can say of a map, and what it says of itself.

    `renders` are what a session rendered, or a `renders.json`: each photograph is held
    against the render of the camera of its name, which may be a whole number of times
    smaller. `appearance` is an `Appearance`, for how much of its textures was seen.

    `origins` and `confidence` say which observations count. Points farther than `farthest`
    from everything are of nothing the map has, and counted apart. A sign, a light or a line
    that says not what it is of is of the nearest of its kind within `reach`."""
    out = _Findings()
    surface = measures.Surface(road_map.meshes(assets=True))
    _itself(out, road_map, surface)
    if observations is not None:
        left = [held for held in observations if held.origin not in origins]
        if left:
            what = "%d observations are %s, and not counted"
            kinds = ", ".join(sorted({held.origin for held in left}))
            out.warn("origin-left-out", None, what % (len(left), kinds))

        def of(*kinds):
            return observations.of(*kinds, origins=origins, confidence=confidence)

        _clouds(out, surface, of("cloud"), tile_size, farthest, spacing)
        _elevations(out, surface, of("elevation"), tile_size, reach)
        _boundaries(out, road_map, of("boundary"), reach)
        _things(
            out, road_map, surface, of("sign", "light", "stop_line", "crosswalk", "object"), reach
        )
        _markings(out, road_map, of("marking"))
        _driven(out, road_map, of("pose"), observations.gap, tile_size)
        out.placed = of("elevation", "boundary", "sign", "light", "stop_line", "crosswalk")
        out.placed += [held for held in of("object", "marking") if held.element is not None]
        if out.placed:
            lost = {held.id for held in out.unmatched}
            ids = sorted(lost)
            out.add("unmatched_observations", len(lost), out.placed, unmatched=ids)
        pictures = of("image")
        if renders is not None:
            _pictures(out, pictures, _Renders(renders), revision, lpips)
        elif pictures:
            what = "%d photographs are compared with nothing: no renders were given"
            out.warn("no-renders", None, what % len(pictures))
    if appearance is not None:
        _coverage(out, appearance)
    return Evaluation(
        revision=revision,
        findings=out.findings,
        warnings=out.warnings,
        errors=out.errors,
    )


# Of the map by itself


def _itself(out, road_map, surface):
    said = measures.hd_map(road_map, surface=surface)
    out.add("hd_map_problems", len(said["problems"]), problems=said["problems"])
    for problem in said["problems"]:
        out.fail("hd-map", None, problem)
    issues = road_map.issues()
    out.add("map_issues", len(issues), problems=issues)
    for issue in issues:
        out.warn("map-issue", None, issue)
    scene = measures.scene(surface, contacts=road_map.contacts())
    out.add("cracks", scene["seams"]["cracks"], where=scene["seams"]["where"])
    bad = scene["triangles"]["not_finite"]
    if bad:
        out.fail("not-finite", None, "%d triangles have a corner that is no number" % bad)
    # What is left once it is joined, which is what is drawn.
    contacts = {
        name: 0.0 if held["joined"] else measures._off(held)
        for name, held in scene["assets"]["contacts"].items()
        if held["gap"] is not None
    }
    if contacts:
        groups = [("asset", *_named(contacts))]
        out.errors_of("ground_gap", list(contacts.values()), (), groups)
    for name in scene["assets"]["off_the_ground"]:
        out.warn("off-the-ground", name, "%s floats, or is sunk" % name)


def _coverage(out, appearance):
    numpy = _numpy()
    texels = seen = 0
    elements = {}
    for held in appearance.report().values():
        share = held["channels"].get("color", {}).get("observed", 0.0)
        texels, seen = texels + held["texels"], seen + share * held["texels"]
        for element, part in held["elements"].items():
            elements.setdefault(element, []).append(part)
    if texels:
        out.add("texture_coverage", seen / texels)
    for element, parts in elements.items():
        out.add("texture_coverage", numpy.mean(parts), of={"element": element})


# Against a scan and a survey


def _owner(surface, triangle):
    """What to change for a triangle to be elsewhere: an element, or an asset."""
    name = surface.meshes[surface.mesh[triangle]].id
    return (
        ("asset", name) if name.startswith("asset/") else ("element", surface.element_of(triangle))
    )


def _where(surface, points, triangles, tile_size):
    """The element, the asset, the class and the tile of each of some points."""
    numpy = _numpy()
    there, back = numpy.unique(triangles, return_inverse=True)
    back = back.reshape(-1)
    owners = [_owner(surface, number) for number in there.tolist()]
    classes = [str(name) for name in surface.classes[surface.mesh[there]]] if len(there) else []
    groups = []
    for by, names in (
        ("element", [name if of == "element" else None for of, name in owners]),
        ("asset", [name if of == "asset" else None for of, name in owners]),
        ("class", classes),
    ):
        numbers, names = _named(names)
        groups.append((by, numbers[back], names))
    return [*groups, ("tile", *_tiles(points, tile_size))]


def _clouds(out, surface, clouds, tile_size, farthest, spacing):
    numpy = _numpy()
    clouds = [held for held in clouds if len(held.values["points"])]
    if not clouds:
        return
    points = numpy.concatenate([held.values["points"] for held in clouds])
    found = surface.measure(points)
    kept = found["distance"] <= farthest
    out.add("unexplained_points", 1.0 - kept.mean(), clouds, points=len(points))
    for tile, where in _parts(*_tiles(points, tile_size)):
        share = 1.0 - kept[where].mean()
        if share > 0.0:
            out.add("unexplained_points", share, clouds, of={"tile": tile}, points=len(where))
    if not kept.any():
        out.warn("nothing-near", None, "none of the scan is within %g m of the map" % farthest)
        return
    near, triangles = points[kept], found["triangle"][kept]
    groups = _where(surface, near, triangles, tile_size)
    out.errors_of("point_to_surface", found["distance"][kept], clouds, groups)
    out.errors_of("point_to_plane", surface.beyond(near, triangles), clouds, groups)
    both = measures.chamfer(surface, points, spacing=spacing, farthest=farthest)
    if both["chamfer"] is not None:
        out.add("point_to_point", both["to_surface"]["rmse"], clouds, both["to_surface"])
        out.add("chamfer", both["chamfer"], clouds, spacing=both["spacing"])
    normals = [held for held in clouds if "normals" in held.values]
    if normals:
        none = lambda held: numpy.full((len(held.values["points"]), 3), numpy.nan)  # noqa: E731
        theirs = [held.values["normals"] if held in normals else none(held) for held in clouds]
        theirs = numpy.concatenate(theirs)[kept]
        known = numpy.isfinite(theirs[:, 0])
        theirs = theirs[known]
        # Which side a scan's normal is on is not known, so neither is it asked.
        dot = numpy.abs((theirs * surface.normals(triangles[known])).sum(axis=1))
        size = numpy.maximum(numpy.linalg.norm(theirs, axis=1), 1e-12)
        angle = numpy.degrees(numpy.arccos(numpy.clip(dot / size, 0.0, 1.0)))
        groups = [(by, numbers[known], names) for by, numbers, names in groups]
        out.errors_of("surface_normal", angle, normals, groups, limits=(1, 2, 5, 10))


def _elevations(out, surface, seen, tile_size, reach):
    numpy = _numpy()
    if not seen:
        return
    points = numpy.concatenate([held.values["points"] for held in seen])
    ground = numpy.isin(surface.classes, measures.GROUND)
    only = measures.Surface(numpy.array(surface.meshes, object)[ground])
    found = only.measure(points)
    off = found["height"] - points[:, 2]
    kept = numpy.abs(off) <= reach
    ends = numpy.cumsum([len(held.values["points"]) for held in seen])[:-1]
    for held, there in zip(seen, numpy.split(kept, ends)):
        if not there.all():
            what = "%d of its points have no ground within %g m of height"
            out.unmatch(held, "no-ground", what % ((~there).sum(), reach))
    if not kept.any():
        return
    groups = _where(only, points[kept], found["under"][kept], tile_size)
    out.errors_of("elevation", off[kept], seen, groups)


# Against what was found in a log


def _boundaries(out, road_map, seen, reach):
    numpy = _numpy()
    if not seen:
        return
    lanes = set(road_map.lane_ids())
    edges = {}

    def edge(lane, side):
        if lane not in edges:
            edges[lane] = [numpy.asarray(line) for line in road_map.lane_boundaries(lane)]
        return edges[lane][side == "right"]

    sides, boxes = [], None
    if any(held.element is None for held in seen):
        sides = [(lane, side) for lane in sorted(lanes) for side in ("left", "right")]
        lines = [edge(*of) for of in sides]
        boxes = numpy.array([[line.min(axis=0), line.max(axis=0)] for line in lines])
    errors, names, used = [], [], []
    for held in seen:
        points, lane, side = held.values["points"], held.element, held.values["side"]
        if lane is None:
            low, high = points.min(axis=0) - reach, points.max(axis=0) + reach
            best = None
            near = ((boxes[:, 1] >= low) & (boxes[:, 0] <= high)).all(axis=1)
            for name, its in (sides[k] for k in numpy.flatnonzero(near)):
                if side not in (None, its):
                    continue
                # With its height: another road may go over this one.
                far = float(measures._nearest(points, [edge(name, its)], joined=True).mean())
                if far <= reach and (best is None or far < best[0]):
                    best = far, name, its
            if best is None:
                out.unmatch(held, "no-such-line", "no lane's edge is within %g m of it" % reach)
                continue
            lane, side = best[1:]
        elif lane not in lanes:
            out.unmatch(held, "no-such-element", "the map has no %s" % lane, wrong=True)
            continue
        error = measures._along(edge(lane, side), points)[0]
        errors.append(error)
        names.append(lane)
        used.append(held)
    if errors:
        groups = [("element", *_repeated(names, errors))]
        out.errors_of("lane_boundary", numpy.concatenate(errors), used, groups)


def _driven(out, road_map, seen, gap, tile_size):
    """Whether the map has lanes where the vehicle drove, that go its way and are joined."""
    numpy = _numpy()
    # Of two poses at one time, the one that is surer.
    at = {held.time: held for held in sorted(seen, key=lambda held: held.confidence)}
    poses = [
        (time, Transform(at[time].values["position"], at[time].values["orientation"]))
        for time in sorted(at)
    ]
    found = driven(road_map, poses, gap)
    if found["backward"] > 0.0:
        what = "%.0f m were not driven the way the vehicle faced, and say nothing of the lanes"
        out.warn("not-forward", None, what % found["backward"])
    metres = found["metres"]
    if not metres:
        return
    against = found["wrong_way"]
    out.add("wrong_way", sum(against.values()) / metres, seen, metres=metres)
    for lane, much in against.items():
        both = much + found["lanes"].get(lane, 0.0)
        out.add("wrong_way", much / both, seen, of={"element": lane}, metres=both)
    outside = numpy.array([much for _, much in found["outside"]])
    out.add("off_lane", outside.sum() / metres, seen, metres=metres)
    if len(outside):
        places = numpy.array([place for place, _ in found["outside"]])
        for tile, where in _parts(*_tiles(places, tile_size)):
            out.add("off_lane", outside[where].sum() / metres, seen, of={"tile": tile})
    missing = {}
    for held in found["missing"]:
        missing.setdefault(held["from"], []).append(held)
        what = "the vehicle went on to %s, and the map has no way there" % held["to"]
        out.warn("no-connection", held["from"], what)
    out.add("missing_connections", len(found["missing"]), seen, missing=found["missing"])
    for lane, held in missing.items():
        out.add("missing_connections", len(held), seen, of={"element": lane}, missing=held)


#: What of the map each kind of thing that is seen is.
_IS = {
    "sign": "traffic_sign",
    "light": "traffic_light",
    "stop_line": "stop_line",
    "crosswalk": "crosswalk",
}


def _things(out, road_map, surface, seen, reach):
    """Signs, lights and what is painted across the road, and whatever stands there."""
    numpy = _numpy()
    if not seen:
        return
    objects = {held["id"]: held for held in road_map.objects()}
    assets = {held["id"]: held for held in road_map.asset_states()}
    # A thing is where it is drawn, by itself or by the model that is in its place.
    drawn = {}
    ends = numpy.searchsorted(surface.mesh, numpy.arange(len(surface.meshes) + 1))
    for number, mesh in enumerate(surface.meshes):
        its = slice(ends[number], ends[number + 1])
        if mesh.id in assets:
            drawn.setdefault(mesh.id, []).append(numpy.arange(len(surface.triangles))[its])
        for index, name in enumerate(mesh.elements):
            if name in objects:
                own = ends[number] + numpy.flatnonzero(surface.element[its] == index)
                if len(own):
                    drawn.setdefault(name, []).append(own)
    shapes = {}

    def shape(name):
        """A thing's own triangles as a `Surface`, and the middle of it. Of a sign or a
        light that is generated the pole is no part: it is the plate that is seen."""
        if name not in shapes:
            if name not in drawn:
                lines = objects[name]["lines"]
                shapes[name] = lines, numpy.concatenate(lines).mean(axis=0)
                return shapes[name]
            its = numpy.concatenate(drawn[name])
            if name in objects:
                own = numpy.array([not _is_pole(surface, triangle) for triangle in its.tolist()])
                its = its[own] if own.any() else its
            used, corners = numpy.unique(surface.triangles[its], return_inverse=True)
            only = measures.Surface(())
            only.vertices = surface.vertices[used]
            only.triangles = corners.reshape(-1, 3).astype("<u4")
            middle = (only.vertices.min(axis=0) + only.vertices.max(axis=0)) / 2.0
            shapes[name] = only, middle
        return shapes[name]

    def off(name, points):
        """How far points are from a thing, and which way its middle is from theirs."""
        its, middle = shape(name)
        if isinstance(its, measures.Surface):
            distance = its.measure(points)["distance"]
        else:
            distance = measures._nearest(points, its, joined=True)
        return distance, middle - (points.min(axis=0) + points.max(axis=0)) / 2.0

    middles = {
        name: numpy.concatenate([numpy.asarray(line) for line in held["lines"]]).mean(axis=0)
        for name, held in objects.items()
    }
    found, turned = {}, []
    for held in seen:
        name, kind = held.element, _IS.get(held.kind)
        single = "position" in held.values
        points = numpy.array([held.values["position"]]) if single else held.values["points"]
        if name is None and kind is None:
            # Something that somebody saw, such as another car: of nothing in the map.
            continue
        if name is None:
            code = held.values.get("code")
            middle = points.mean(axis=0)
            near = [
                (math.dist(middles[other], middle), other)
                for other, its in objects.items()
                if its["kind"] == kind
            ]
            # Where a thing is drawn may be a lane or two from where the map says it is.
            others = [other for far, other in sorted(near)[:8] if far <= reach + 20.0]
            near = []
            for other in others:
                its = objects[other]
                far = float(off(other, points)[0].mean())
                # Of two that are as near, the one that says the same.
                near.append((far + (0.0 if code in (None, its["code"]) else 1.0), far, other))
            if not near or min(near)[1] > reach:
                what = "the map has no %s within %g m of it" % (kind.replace("_", " "), reach)
                out.unmatch(held, "not-in-the-map", what)
                continue
            name = min(near)[2]
        elif name not in drawn and name not in objects:
            out.unmatch(held, "no-such-element", "the map has no %s" % name, wrong=True)
            continue
        if name in assets and held.kind == "object":
            # That has a place of its own, which is what an edit of it says.
            offset = numpy.array(assets[name]["position"]) - points[0]
            distance = numpy.array([numpy.linalg.norm(offset)])
        else:
            distance, offset = off(name, points)
        metric = held.kind if held.kind in ("stop_line", "crosswalk") else "object_position"
        found.setdefault(metric, []).append((name, distance, offset, held))
        said, code = held.values.get("code"), objects.get(name, {}).get("code")
        if said is not None and code is not None and said != code:
            out.warn("another-sign", name, "%s says %s, and %s was seen" % (name, code, said))
        if "orientation" in held.values and name in assets:
            pose = Transform(held.values["position"], held.values["orientation"])
            state = measures.poses(road_map, {name: pose})["assets"][name]
            turned.append((name, state["angle_deg"], held))
    for metric, all_ in found.items():
        errors = [distance for _, distance, _, _ in all_]
        groups = _repeated([name for name, _, _, _ in all_], errors)
        errors = numpy.concatenate(errors)
        used = [held for _, _, _, held in all_]
        whole = statistics(errors)
        out.add(metric, whole["rmse"], used, whole)
        for name, where in _parts(*groups):
            its = [held for held in all_ if held[0] == name]
            part = statistics(errors[where])
            offset = numpy.mean([held[2] for held in its], axis=0)
            of = {"asset" if name in assets else "element": name}
            # What the thing is to be moved by is the other way.
            move = [round(-float(side), 4) for side in offset]
            out.add(metric, part["rmse"], [held[3] for held in its], part, of, move=move)
    if turned:
        names, angles, used = zip(*turned)
        groups = [("asset", *_named(names))]
        out.errors_of("object_angle", angles, used, groups, limits=(0.5, 1, 5))


def _is_pole(surface, triangle):
    mesh = surface.meshes[surface.mesh[triangle]]
    first = _numpy().searchsorted(surface.mesh, surface.mesh[triangle])
    return mesh.materials[mesh.arrays()["materials"][triangle - first]] == "M_Furniture_Steel"


def _markings(out, road_map, seen):
    numpy = _numpy()
    errors, names, cameras, used = [], [], [], []
    lanes = set(road_map.lane_ids())
    for held in seen:
        if held.element not in lanes:
            out.unmatch(held, "no-such-element", "the map has no %s" % held.element, wrong=True)
            continue
        camera = Camera.from_dict(held.values["camera"])
        edge = road_map.lane_boundaries(held.element)[held.values["side"] == "right"]
        line = measures.project_line(camera, edge)
        if len(line) < 2:
            what = "%s does not see that line in the map" % camera.name
            out.unmatch(held, "not-in-view", what)
            continue
        error = measures._along(line, held.values["pixels"])[0]
        errors.append(error)
        names.append(held.element)
        cameras.append(camera.name)
        used.append(held)
    if errors:
        groups = [
            ("element", *_repeated(names, errors)),
            ("camera", *_repeated(cameras, errors)),
        ]
        errors = numpy.concatenate(errors)
        out.errors_of("marking_alignment", errors, used, groups, limits=(1, 2, 5, 10))


# Against photographs


class _Renders:
    """What a session rendered, by camera."""

    def __init__(self, renders):
        if isinstance(renders, (str, os.PathLike)):
            path = os.fspath(renders)
            path = os.path.join(path, "renders.json") if os.path.isdir(path) else path
            renders = {**_read_json(path), "directory": os.path.dirname(os.path.abspath(path))}
        if "directory" not in renders:
            raise ValueError("renders are what `render` returned, or the path of a renders.json")
        self.document = renders
        self.held = {held["camera"]["name"]: held for held in renders["renders"]}
        self.elements = [None, *renders["elements"]]
        self.objects = {held["instance"]: held for held in renders["objects"]}

    def picture(self, camera, kind):
        """One of the pictures of a camera, or `None`."""
        name = self.held[camera]["files"].get(kind)
        if name is None:
            return None
        path = os.path.join(self.document["directory"], name)
        return measures._picture(path) if kind == "rgb" else measures._numbers(path)


def _smaller(picture, shape, mix):
    """A picture a whole number of times smaller: the mean of each square of it, or the one
    in the middle of it where numbers are names and no amounts."""
    if picture.shape[:2] == shape:
        return picture
    times = picture.shape[0] // max(shape[0], 1)
    if times < 1 or (shape[0] * times, shape[1] * times) != picture.shape[:2]:
        size = picture.shape[1], picture.shape[0], shape[1], shape[0]
        raise ValueError("%d by %d is no whole number of times %d by %d" % size)
    if not mix:
        return picture[times // 2 :: times, times // 2 :: times]
    squares = picture.reshape(shape[0], times, shape[1], times, -1).mean(axis=(1, 3))
    return squares.reshape(*shape, *picture.shape[2:])


def _pictures(out, seen, renders, revision, lpips):
    numpy = _numpy()
    all_, colors, depths = {}, ([], [], []), ([], [], [])
    wanted = {kind: set() for kind in ("rgb", "semantic", "element", "depth")}
    for held in seen:
        camera = Camera.from_dict(held.values["camera"])
        name = camera.name
        if name not in renders.held:
            out.warn("not-rendered", name, "%s took %s, and rendered nothing" % (name, held.id))
            continue
        its = renders.held[name]
        other = Camera.from_dict(its["camera"])
        moved = math.dist(camera.pose.position, other.pose.position)
        dot = abs(sum(a * b for a, b in zip(camera.pose.orientation, other.pose.orientation)))
        times = camera.width / other.width
        lens = (
            (camera.fx / times, other.fx),
            (camera.fy / times, other.fy),
            # The middle of the first pixel is half of one in, however large it is.
            ((camera.cx + 0.5) / times - 0.5, other.cx),
            ((camera.cy + 0.5) / times - 0.5, other.cy),
        )
        through = (camera.model, camera.distortion) != (other.model, other.distortion)
        same = through or all(abs(a - b) <= 1e-3 * other.width for a, b in lens)
        if moved > 1e-3 or dot < 1.0 - 1e-8 or not same:
            out.fail(
                "another-view",
                name,
                "%s was not rendered from where %s was taken" % (name, held.id),
            )
            continue
        stale = {made["revision"] for made in its["made"].values()} - {revision}
        if revision is not None and stale:
            out.warn("another-revision", name, "%s was rendered from another scene" % name)
        shape = other.height, other.width
        of, found = {"camera": name}, {}
        if through:
            # One is through a lens and the other is not: the photograph is made to be as
            # the render is. This is the camera with as many pixels as the render has.
            (fx, _), (fy, _), (cx, _), (cy, _) = lens
            size = {"width": other.width, "height": other.height}
            small = {**camera.to_dict(), **size, "fx": fx, "fy": fy, "cx": cx, "cy": cy}

        def given(what, mix=False):
            picture = held.values.get(what)
            if picture is None:
                return None
            if isinstance(picture, str):
                picture = measures._picture(picture) if mix else measures._numbers(picture)
            elif mix:
                picture = measures._picture(picture)
            picture = _smaller(picture, shape, mix)
            if through:
                kind = "rgb" if mix else "semantic"
                picture = _lens.remap(picture, small, other, kind)
            return picture

        def rendered(kind):
            picture = renders.picture(name, kind)
            if picture is None:
                wanted[kind].add(name)
            return picture

        try:
            mask = given("mask")
            if mask is not None:
                mask = (mask if mask.ndim == 2 else mask[..., 0]) > 0
            photo, labels = given("image", mix=True), given("labels")
            instances, depth = given("instances"), given("depth")
        except ValueError as wrong:
            out.fail("another-size", held.id, str(wrong))
            continue
        kept = numpy.ones(shape, bool) if mask is None else mask
        if through:
            kept = kept & _lens.covers(small, other)
        elements = renders.picture(name, "element")

        def group(where, groups, errors):
            groups[0].append(errors)
            if elements is not None:
                groups[1].append(elements[where])
            groups[2].append(name)

        render = rendered("rgb") if photo is not None else None
        if render is not None and kept.any():
            like = measures.images(photo, render, mask=kept, lpips=lpips)
            found.update({key: like[key] for key in ("psnr", "ssim", "lpips") if key in like})
            # Two pictures that are the same have none, and a hundred is as good as that.
            found["psnr"] = 100.0 if like["psnr"] is None else min(like["psnr"], 100.0)
            group(kept, colors, measures.color_difference(photo, render)[kept])
        render = rendered("semantic") if labels is not None else None
        if render is not None:
            iou = _semantic(out, held, labels, render, renders, kept)
            found["semantic_iou"] = iou
        if instances is not None and elements is None:
            wanted["element"].add(name)
        elif instances is not None:
            found["instance_iou"] = _instances(out, renders, held, instances, name, kept, elements)
        render = rendered("depth") if depth is not None else None
        if render is not None:
            there = kept & numpy.isfinite(depth) & (depth > 0.0)
            both = there & numpy.isfinite(render)
            group(both, depths, (render - depth)[both])
            if there.sum() > both.sum():
                share = 1.0 - both.sum() / there.sum()
                what = "of what %s measured, %.1f %% is where the render sees nothing"
                out.warn("sees-nothing", name, what % (name, 100.0 * share))
        all_[held] = of, found
    for kind, cameras in wanted.items():
        if cameras:
            names = ", ".join(sorted(cameras))
            out.warn("no-pass", None, "there is no %s pass of %s to compare" % (kind, names))
    _of_cameras(out, all_)
    for metric, (errors, elements, cameras), limits in (
        ("color_difference", colors, (2, 5, 10)),
        ("depth", depths, (0.05, 0.1, 0.5)),
    ):
        if not errors:
            continue
        groups = [("camera", *_repeated(cameras, errors))]
        errors = numpy.concatenate(errors)
        if sum(map(len, elements)) == len(errors):
            # Number 0 is of no element.
            numbers = numpy.concatenate(elements).astype(int)
            groups.append(("element", numbers - 1, renders.elements[1:]))
        out.errors_of(metric, errors, list(all_), groups, limits=limits)


def _of_cameras(out, all_):
    """What there is one of for each picture, and the mean of all of them."""
    numpy = _numpy()
    for metric in ("psnr", "ssim", "lpips", "semantic_iou", "instance_iou"):
        found = [(held, of, its[metric]) for held, (of, its) in all_.items() if metric in its]
        found = [entry for entry in found if entry[2] is not None]
        if found:
            values = [value for _, _, value in found]
            out.add(metric, numpy.mean(values), [held for held, _, _ in found])
            for held, of, value in found:
                out.add(metric, value, [held], of=of)
    shares = {}
    for held in [held for held in out.findings if "class" in held["of"]]:
        if held["metric"] == "semantic_iou":
            shares.setdefault(held["of"]["class"], []).append(held)
    for name, held in shares.items():
        value = numpy.mean([one["value"] for one in held])
        ids = {number for one in held for number in one["observations"]}
        out.add("semantic_iou", value, [one for one in all_ if one.id in ids], of={"class": name})


def _semantic(out, held, labels, render, renders, kept):
    """The mean IoU of the classes that the observation knows of."""
    numpy = _numpy()
    known, ours = renders.document["classes"], held.values["classes"]
    strange = sorted(set(ours) - set(known))
    if strange:
        names = ", ".join(sorted(semantic_classes()))
        what = "%s: the map has no class %s, but %s" % (held.id, ", ".join(strange), names)
        out.warn("no-such-class", held.id, what)
    truth = numpy.full(labels.shape, -1)
    for name, number in ours.items():
        if name in known:
            truth[labels == number] = known[name]
    kept = kept & (truth >= 0)
    if not kept.any():
        return None
    found = measures.masks(truth[kept], render[kept], classes=known)
    # A class that was not asked for is in the way of others, and has no share of its own.
    iou = {name: share for name, share in found["iou"].items() if name in ours}
    camera = held.values["camera"]["name"]
    for name, share in iou.items():
        out.add("semantic_iou", share, [held], of={"camera": camera, "class": name})
    return float(numpy.mean(list(iou.values()))) if iou else None


def _instances(out, renders, held, instances, camera, kept, elements):
    """The mean IoU of the things that were named, each an element or an asset."""
    numpy = _numpy()
    numbers = {name: number for number, name in enumerate(renders.elements)}
    objects = renders.picture(camera, "instance")
    shares = []
    for number, name in held.values["names"].items():
        truth = (instances == int(number)) & kept
        if name in numbers:
            ours = elements == numbers[name]
        else:
            its = [n for n, entry in renders.objects.items() if entry["id"] == name]
            if not its:
                out.fail("no-such-element", held.id, "the scene has no %s" % name)
                continue
            if objects is None:
                out.warn("no-pass", name, "there is no instance pass of %s to compare" % camera)
                continue
            ours = objects == its[0]
        either = (truth | (ours & kept)).sum()
        if not either:
            continue
        share = float((truth & ours).sum() / either)
        shares.append(share)
        kind = "asset" if name.startswith("asset/") else "element"
        out.add("instance_iou", share, [held], of={kind: name}, camera=camera)
    return float(numpy.mean(shares)) if shares else None
