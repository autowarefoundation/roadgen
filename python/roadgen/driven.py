"""Which lanes a vehicle drove in, and what of that the map does not allow.

    found = driven(road_map, poses)
    found["wrong_way"]          # metres against each lane
    found["missing"]            # from one lane to another that the map does not join

A trajectory is not of a lane by being near it: at a junction it is over several at once, and
two lanes that meet head on are both near. So it is explained as a whole. Each metre of it is
in a lane, along it or against it, or in none, and from one lane to the next the map has a
way or has not; each has a price, and the cheapest account of all of it is what is told. What
the map is said not to allow is what no account of the drive could do without.

It is where the vehicle went, not where it may go: a drive is evidence for a lane's direction
and for a way through a junction, and none against a way it did not take.

Needs numpy.
"""

import heapq
import math

from .evaluate import _along, _numpy

__all__ = ["driven"]

#: How far apart the places are that are asked about, in metres; and how far a vehicle is to
#: have gone before it is said to have moved at all, which is more than a pose shakes.
_STEP = 1.0
#: How far outside a lane's edges the middle of a vehicle in it may be.
_BESIDE = 1.5
#: How far a lane's height may be from the vehicle's.
_ABOVE = 5.0
#: What a metre costs: against a lane, and in none. To be outside its edges, and higher or
#: lower than it, cost the square, by the metre and by `_LEVEL` metres.
_AGAINST, _NOWHERE, _LEVEL = 2.0, 3.0, 4.0
#: What it costs once: to change lanes, or to go against one; and to go where the map has
#: no way.
_CHANGE, _NO_WAY = 2.0, 10.0
#: After so many metres in no lane it is not asked how the vehicle came to the next.
_LOST = 100.0


def driven(road_map, poses, gap=1.0):
    """What a drive says of the lanes. `poses` are `(time, Transform)` of the vehicle's
    `base_link` in the map's frame, in order of time; between two more than `gap` seconds
    apart it is not known where it went.

    Returns `metres`, all that was driven forward; `lanes`, the metres along each;
    `wrong_way`, the metres against each, which is of a road and no way through a junction;
    `outside`, where it was in no lane, as `(position, metres)`; `missing`, each `from` and
    `to` that the map does not join, with the `position` and the `times` it was driven; and
    `backward`, the metres that are left out because the vehicle did not move the way it
    faced."""
    tracks, backward = _tracks(poses, gap)
    out = {
        "metres": 0.0, "lanes": {}, "wrong_way": {}, "outside": [], "missing": [],
        "backward": backward,
    }  # fmt: skip
    if not tracks:
        return out
    network = _Network(road_map)
    missing = {}
    for places, ways, metres, states in zip(*_candidates(network, tracks)):
        account = _explain(network, metres, states)
        out["metres"] += float(metres.sum())
        for place, much, here in zip(places.tolist(), metres.tolist(), account):
            if here is None:
                out["outside"].append((tuple(place), much))
                continue
            lane, along = here
            held = out["lanes" if along else "wrong_way"]
            held[lane] = held.get(lane, 0.0) + much
        for pair, where in _unjoined(network, metres, account):
            its = missing.setdefault(pair, {"position": tuple(places[where].tolist()), "times": 0})
            its["times"] += 1
    out["missing"] = [{"from": a, "to": b, **held} for (a, b), held in sorted(missing.items())]
    return out


def _tracks(poses, gap):
    """The stretches that were driven forward, each as places a step apart, the way at each,
    and the metres each is for; and the metres that were not."""
    numpy = _numpy()
    tracks, backward, legs, last, before = [], 0.0, [], None, None

    def close():
        if not legs:
            return
        places, ways, metres = [], [], []
        for a, b in legs:
            step = b - a
            far = float(numpy.hypot(*step[:2]))
            count = math.ceil(far / _STEP)
            share = (numpy.arange(count) + 0.5) / count
            places.append(a + share[:, None] * step)
            ways.append(numpy.tile(step[:2] / far, (count, 1)))
            metres.append(numpy.full(count, far / count))
        tracks.append(tuple(numpy.concatenate(held) for held in (places, ways, metres)))
        legs.clear()

    for time, pose in poses:
        position = numpy.asarray(pose.position, float)
        if before is None or time - before > gap:
            close()
            last = position
        before = time
        step = position - last
        far = math.hypot(step[0], step[1])
        if far < _STEP:
            continue
        w, x, y, z = pose.orientation
        faces = 1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z)
        if (step[0] * faces[0] + step[1] * faces[1]) > 0.5 * far * math.hypot(*faces):
            legs.append((last, position))
        else:
            backward += far
            close()
        last = position
    close()
    return tracks, backward


class _Network:
    """The lanes that are driven in, and what the map says of the ways between them."""

    def __init__(self, road_map):
        numpy = _numpy()
        self.lines, self.junction, self._beside = {}, {}, {}
        roads = {}
        for lane in road_map.lane_ids():
            if road_map.lane_type(lane) != "driving":
                continue
            line = numpy.asarray(road_map.lane_centerline(lane), float)
            step = numpy.hypot(*numpy.diff(line[:, :2], axis=0).T)
            line = line[numpy.concatenate([[True], step > 1e-6])]
            if len(line) < 2:
                continue
            # Half as wide as it is at each point of the middle of it.
            left, right = road_map.lane_boundaries(lane)
            half = (abs(_along(left, line)[0]) + abs(_along(right, line)[0])) / 2.0
            self.lines[lane] = line, half
            roads.setdefault(road_map.lane_road(lane), []).append(lane)
        self.length = {
            lane: float(numpy.hypot(*numpy.diff(line[:, :2], axis=0).T).sum())
            for lane, (line, _) in self.lines.items()
        }
        for road, lanes in roads.items():
            junction = road_map.road_junction(road)
            for lane in lanes:
                self.junction[lane] = junction
                # Two of a road go one way if they begin at one end of it.
                start = self.lines[lane][0][0, :2]
                self._beside[lane] = [
                    other
                    for other in lanes
                    if math.dist(start, self.lines[other][0][0, :2])
                    <= math.dist(start, self.lines[other][0][-1, :2])
                ]
        self._next = {lane: [] for lane in self.lines}
        for a, b in road_map.connections():
            if a in self.lines and b in self.lines:
                self._next[a].append(b)
        self._ways = {}

    def way(self, a, b):
        """The metres of other lanes between the end of one and the start of another by the
        map, and whether lanes are changed on the way; or `None` if it has no such way."""
        if a not in self._ways:
            self._ways[a] = self._from(a)
        return self._ways[a].get(b)

    def _from(self, lane):
        found, seen = {lane: (0.0, False)}, set()
        heap = [(0.0, False, other) for other in self._next[lane]]
        for other in self._beside[lane]:
            if other != lane:
                found[other] = 0.0, True
                heap += [(0.0, True, after) for after in self._next[other]]
        heapq.heapify(heap)
        while heap:
            far, changed, at = heapq.heappop(heap)
            if at in seen:
                continue
            seen.add(at)
            found.setdefault(at, (far, changed))
            for other in self._beside[at]:
                if other not in seen:
                    heapq.heappush(heap, (far, True, other))
            then = far + self.length[at]
            if then <= 2.0 * _LOST:
                for other in self._next[at]:
                    heapq.heappush(heap, (then, changed, other))
        return found

    def joined(self, a, b, metres):
        """What it costs to be in one lane and then, so many metres of no lane later, in
        another, and whether the map has a way."""
        way = self.way(a, b)
        # Around a corner a lane is longer than the way that was driven.
        if way is None or way[0] > 2.0 * metres + 2.0 * _STEP:
            return _NO_WAY, False
        return (_CHANGE if way[1] else 0.0), True


def _candidates(network, tracks):
    """The places, the ways and the metres of each track, and for each place the lanes it
    may be in: `{(lane, along): cost of a metre}`."""
    numpy = _numpy()
    places, ways, metres = (numpy.concatenate(held) for held in zip(*tracks))
    states = [{} for _ in places]
    order = numpy.argsort(places[:, 0])
    sorted_x = places[order, 0]
    for lane, (line, half) in network.lines.items():
        reach = float(half.max()) + _BESIDE
        low, high = line[:, :2].min(axis=0) - reach, line[:, :2].max(axis=0) + reach
        near = order[slice(*numpy.searchsorted(sorted_x, [low[0], high[0]]))]
        near = near[(places[near, 1] >= low[1]) & (places[near, 1] <= high[1])]
        if not len(near):
            continue
        start, step = line[:-1], numpy.diff(line, axis=0)
        length = numpy.hypot(step[:, 0], step[:, 1])
        some = places[near, None, :2] - start[None, :, :2]
        share = (some * step[:, :2]).sum(axis=2) / length**2
        held = numpy.clip(share, 0.0, 1.0)
        rest = some - held[..., None] * step[:, :2]
        best = numpy.hypot(rest[..., 0], rest[..., 1]).argmin(axis=1)
        rows = numpy.arange(len(near))
        share, held = share[rows, best], held[rows, best]
        off = numpy.hypot(*rest[rows, best].T)
        # Beyond an end of it is not beside it.
        ends = ((best == 0) & (share < 0.0)) | ((best == len(step) - 1) & (share > 1.0))
        past = numpy.where(ends, abs(share - held) * length[best], 0.0)
        beside = numpy.maximum(off - (half[best] + held * (half[best + 1] - half[best])), 0.0)
        above = places[near, 2] - (start[best, 2] + held * step[best, 2])
        turn = (ways[near] * step[best, :2]).sum(axis=1) / length[best]
        kept = (past <= _STEP / 2.0) & (beside <= _BESIDE) & (abs(above) <= _ABOVE)
        # Against a way through a junction is no news, for there is mostly one each way.
        kept &= (turn if network.junction[lane] else abs(turn)) > math.sqrt(0.5)
        cost = beside**2 + (above / _LEVEL) ** 2 + numpy.where(turn > 0.0, 0.0, _AGAINST)
        for row in numpy.flatnonzero(kept).tolist():
            states[near[row]][lane, bool(turn[row] > 0.0)] = float(cost[row])
    cuts = numpy.cumsum([len(track[0]) for track in tracks])
    begins = [0, *cuts[:-1].tolist()]
    return (*zip(*tracks), [states[a:b] for a, b in zip(begins, cuts.tolist())])


def _explain(network, metres, states):
    """The cheapest account of a track: for each place its lane and whether it is along it,
    or `None`."""
    # A state is where it is, the lane it was along last, and the metres since. That lane is
    # forgotten when it is long ago, or once it went against another: that such a lane goes
    # the other way is said of the lane, and that nothing leads into it from its end would
    # be the same thing again.
    held = {(None, None, 0.0): (0.0, None)}
    history = []
    for much, near in zip(metres.tolist(), states):
        after = {}

        def reach(state, cost, before):
            if state not in after or cost < after[state][0]:
                after[state] = cost, before

        for before, (cost, _) in held.items():
            here, last, since = before
            lost = since + much
            left = (None, 0.0) if last is None or lost > _LOST else (last, lost)
            reach((None, *left), cost + _NOWHERE * much, before)
            for its, price in near.items():
                lane, along = its
                step = 0.0 if here in (None, its) else _CHANGE
                if along and last is not None:
                    step = network.joined(last, lane, since)[0]
                elif step and not along and not here[1]:
                    # Against one lane after another, the last of them first.
                    step = min(step, network.joined(lane, here[0], 0.0)[0])
                then = (lane, 0.0) if along else (None, 0.0)
                reach((its, *then), cost + step + price * much, before)
        # The best could be wherever another gets to, and at most for the price of no way.
        most = min(cost for cost, _ in after.values()) + _NO_WAY
        held = {state: its for state, its in after.items() if its[0] <= most}
        history.append(held)
    state = min(held, key=lambda state: held[state][0])
    account = []
    for held in reversed(history):
        account.append(state[0])
        state = held[state][1]
    return account[::-1]


def _unjoined(network, metres, account):
    """Each two lanes that were driven one after the other and that the map does not join,
    and at which place: lanes of roads, and not the ways through the junction between."""
    # The lanes it was along, and whether the map has the way to each from the one before;
    # `None` if that is not asked.
    runs, last, since = [], None, 0.0
    for where, (much, here) in enumerate(zip(metres.tolist(), account)):
        lane, along = here or (None, False)
        if along:
            if lane != last or since:
                joined = None if last is None else network.joined(last, lane, since)[1]
                runs.append((lane, joined, where))
            last, since = lane, 0.0
            continue
        since += much
        if since > _LOST or here:
            last = None
    for b, (_, joined, where) in enumerate(runs):
        if joined is not False:
            continue
        a = b - 1
        while network.junction[runs[a][0]] and runs[a][1]:
            a -= 1
        while network.junction[runs[b][0]] and b + 1 < len(runs) and runs[b + 1][1]:
            b += 1
        first, last = runs[a][0], runs[b][0]
        if network.junction[first] or network.junction[last]:
            # It came from or went on to a road that says nothing.
            continue
        way = network.way(first, last)
        if way is None or way[0] > _LOST:
            yield (first, last), where
