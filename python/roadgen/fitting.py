"""What was measured, as what a map is told.

Each function reads a map and some observations and returns numbers for one of its setters;
none changes the map. How to use them, in what order, how often and until when is the
caller's, as is any other optimiser: a parameter is read, changed and looked at again with
`Map.lane_boundaries`, `Map.update_road`, `roadgen.evaluate` and so on, and nothing here is
needed for that.

    height, bank = fitting.road_heights(m, road.id, points)
    m.update_road(road.id, elevation=height, superelevation=bank)
    m.update_lane(lane, width=fitting.lane_width(m, lane, left, right))
    m.set_ground_points(fitting.ground_points(points, m))

Observations are in the map's frame, metres: `Map.from_autoware`, `Map.from_wgs84` and
`roadgen.frames.Transform` bring them there. Needs numpy.
"""

import math

from .evaluate import _along, _numpy, _points


class FitError(ValueError):
    """What was observed cannot be what the map is told, and why."""


def _hats(station, knots):
    """How much of each knot is in the straight pieces between them, at each station."""
    numpy = _numpy()
    place = numpy.clip(numpy.searchsorted(knots, station, side="right") - 1, 0, len(knots) - 2)
    share = numpy.clip((station - knots[place]) / (knots[place + 1] - knots[place]), 0.0, 1.0)
    out = numpy.zeros((len(station), len(knots)))
    rows = numpy.arange(len(station))
    out[rows, place] = 1.0 - share
    out[rows, place + 1] = share
    return out


def _knots(length, spacing):
    return _numpy().linspace(0.0, length, max(1, round(length / spacing)) + 1)


def road_heights(road_map, road, points, spacing=10.0, reach=3.0, stiffness=1.0, limit=0.1):
    """A road's `elevation` and `superelevation` from a scan of it, for `update_road`: at
    a knot about every `spacing` metres, `(station, height)` and `(station, bank)`, the bank
    in radians.

    Points within `reach` metres of the reference line and a metre of the road as it is are
    of its surface: draw it roughly right first, or fit twice. `stiffness` holds the line
    straight where there are few; points more than `limit` off the fit — a car, a kerb —
    pull no harder for being farther. The two ends are fitted as the rest is, and what they
    are joined to has to be moved to match: `m.issues()` says so if it was not."""
    numpy = _numpy()
    line = road_map.reference_line(road)
    station = numpy.array([held[0] for held in line])
    track = numpy.array([held[1] for held in line])
    points = _points(points)
    low, high = track.min(axis=0) - reach, track.max(axis=0) + reach
    points = points[(points[:, :2] >= low[:2]).all(1) & (points[:, :2] <= high[:2]).all(1)]
    if len(points) < 3:
        raise FitError("there is no scan of %s" % road)
    off, along = _along(track, points)
    # The line's own stations: a sampled arc is a little shorter than the arc.
    steps = numpy.hypot(*numpy.diff(track[:, :2], axis=0).T)
    along = numpy.interp(along, numpy.concatenate([[0.0], numpy.cumsum(steps)]), station)
    now = numpy.interp(along, station, track[:, 2])
    ends = (along > 0.0) & (along < station[-1])
    kept = ends & (numpy.abs(off) <= reach) & (numpy.abs(points[:, 2] - now) <= 1.0)
    if kept.sum() < 3:
        raise FitError("there is no scan of %s within a metre of it" % road)
    off, along, height = off[kept], along[kept], points[kept, 2]
    knots = _knots(station[-1], spacing)
    hats = _hats(along, knots)
    basis = numpy.hstack([hats, hats * off[:, None]])
    size = len(knots)
    # As straight as the points let it be: the second differences of both.
    bend = numpy.zeros((2 * max(size - 2, 0), 2 * size))
    for k in range(size - 2):
        for part, weight in ((0, 1.0), (size, reach)):
            row = k if part == 0 else size - 2 + k
            bend[row, part + k : part + k + 3] = numpy.array([1.0, -2.0, 1.0]) * weight
    bend *= stiffness
    # And no bank where nothing says there is one.
    level = numpy.hstack([numpy.zeros((size, size)), numpy.eye(size)]) * 1e-3
    middle = numpy.median(height)
    known = numpy.zeros(len(bend) + size)
    weight = numpy.ones(len(height))
    for _ in range(10):
        root = numpy.sqrt(weight)
        solved = numpy.linalg.lstsq(
            numpy.vstack([basis * root[:, None], bend, level]),
            numpy.concatenate([(height - middle) * root, known]),
            rcond=None,
        )[0]
        error = numpy.abs(basis @ solved - (height - middle))
        weight = numpy.minimum(1.0, limit / numpy.maximum(error, 1e-12)) ** 2
    heights = [(float(s), float(z + middle)) for s, z in zip(knots, solved[:size])]
    banks = [(float(s), float(math.atan(t))) for s, t in zip(knots, solved[size:])]
    return heights, banks


def lane_width(road_map, lane, left, right, spacing=10.0, tolerance=0.1, least=0.5):
    """A lane's `width` from its two edges as they were seen, for `update_lane`:
    `(station, metres)` about every `spacing` metres along the road.

    A width moves a lane's outer edge, and cannot move the inner: that is where the
    reference line and the lanes between have it. So the inner line that was seen has to be
    the map's to within `tolerance`, or this is refused with how far it is off, and the
    line or those lanes are to be put right first. So are lines that cross, or that leave a
    lane narrower than `least`. A station neither line was seen at takes the nearest's."""
    numpy = _numpy()
    road = _road_of(road_map, lane)
    held = road_map.reference_line(road)
    track = numpy.array([point for _, point in held])
    stations = numpy.array([station for station, _ in held])
    steps = numpy.hypot(*numpy.diff(track[:, :2], axis=0).T)
    chain = numpy.concatenate([[0.0], numpy.cumsum(steps)])

    def seen(points):
        """Offsets from the reference line, by station."""
        points = numpy.asarray(points, dtype=float)
        if points.ndim != 2 or len(points) < 2:
            raise FitError("an edge of %s is a line of two points or more" % lane)
        off, along = _along(track, points)
        order = numpy.argsort(along)
        return numpy.interp(along[order], chain, stations), off[order]

    knots = _knots(stations[-1], spacing)
    now = [seen(edge) for edge in road_map.lane_boundaries(lane)]
    then = [seen(left), seen(right)]
    first, last = max(line[0][0] for line in then), min(line[0][-1] for line in then)
    if first >= last:
        raise FitError("the two edges of %s were not seen beside each other" % lane)
    looked = numpy.unique(numpy.clip(knots, first, last))
    now = [numpy.interp(looked, *line) for line in now]
    then = [numpy.interp(looked, *line) for line in then]
    inner = 0 if numpy.abs(now[0]).sum() <= numpy.abs(now[1]).sum() else 1
    error = then[inner] - now[inner]
    worst = int(numpy.abs(error).argmax())
    if abs(error[worst]) > tolerance:
        raise FitError(
            "the inner edge of %s was seen %.2f m from where the reference line and the lanes "
            "inside it have it, at station %.1f: move those first"
            % (lane, abs(error[worst]), looked[worst])
        )
    # Left is left both before and after: lines that cross have a width under nothing.
    width = (then[0] - then[1]) * numpy.sign((now[0] - now[1]).sum())
    if width.min() < least:
        raise FitError(
            "%s was seen %.2f m wide at station %.1f" % (lane, width.min(), looked[width.argmin()])
        )
    return [(float(s), float(w)) for s, w in zip(knots, numpy.interp(knots, looked, width))]


def _road_of(road_map, lane):
    # `lane/<road>/<n>`: the longest road's name it begins with.
    name = lane.partition("/")[2]
    fitting = [
        road for road in road_map.road_ids() if name.startswith(road.partition("/")[2] + "/")
    ]
    if lane not in road_map.lane_ids() or not fitting:
        raise ValueError("no such lane: %s" % lane)
    return max(fitting, key=len)


def reference_points(road_map, road, observed, spacing=10.0):
    """A road's `points` from its reference line as it was seen, for `update_road`: along
    the observed line, at the heights the road has now. The two ends stay where they are,
    since that is where other roads meet it."""
    numpy = _numpy()
    held = road_map.reference_line(road)
    track = numpy.array([point for _, point in held])
    observed = numpy.asarray(observed, dtype=float)
    _, along = _along(track, observed)
    length = held[-1][0]
    order = numpy.argsort(along)
    along, observed = along[order], observed[order]
    knots = _knots(length, spacing)[1:-1]
    inside = (knots >= along[0]) & (knots <= along[-1])
    if not inside.any():
        raise FitError("%s was not seen anywhere between its ends" % road)
    rows = [
        numpy.interp(knots[inside], along, observed[:, 0]),
        numpy.interp(knots[inside], along, observed[:, 1]),
        numpy.interp(knots[inside], [station for station, _ in held], track[:, 2]),
    ]
    middle = [tuple(map(float, row)) for row in zip(*rows)]
    return [tuple(map(float, track[0])), *middle, tuple(map(float, track[-1]))]


def ground_points(points, road_map=None, cell=5.0, clear=1.0, share=0.2):
    """A scan of the land thinned to one point for each `cell` metres square, for
    `set_ground_points`: low among those in it, `share` of the way up, since what is in the
    way of the ground is over it. None within `clear` metres of a lane of `road_map`: the
    land meets the roads where they are."""
    numpy = _numpy()
    points = _points(points)
    if road_map is not None and len(points):
        kept = numpy.ones(len(points), bool)
        for lane in road_map.lane_ids():
            left, right = road_map.lane_boundaries(lane)
            line = numpy.asarray(left + right)
            low, high = line.min(axis=0)[:2] - clear, line.max(axis=0)[:2] + clear
            near = kept & (points[:, :2] >= low).all(1) & (points[:, :2] <= high).all(1)
            some = numpy.flatnonzero(near)
            if not len(some):
                continue
            a, b = (_along(edge, points[some])[0] for edge in (left, right))
            inside = (a <= clear) & (b >= -clear)
            kept[some[inside]] = False
        points = points[kept]
    if not len(points):
        return []
    square = numpy.floor(points[:, :2] / cell).astype(int)
    order = numpy.lexsort((points[:, 2], square[:, 1], square[:, 0]))
    points, square = points[order], square[order]
    starts = numpy.flatnonzero(numpy.r_[True, (numpy.diff(square, axis=0) != 0).any(axis=1)])
    ends = numpy.r_[starts[1:], len(points)]
    chosen = starts + ((ends - starts - 1) * share).astype(int)
    return [tuple(map(float, point)) for point in points[chosen]]
