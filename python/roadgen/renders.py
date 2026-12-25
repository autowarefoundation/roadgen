"""Pictures that need not be made again.

A `RenderCache` keeps, in a folder, each pass of each view that was rendered, under a key
that is of everything the picture depends on: the revision of the scene, its environment,
what a `Detail` was asked for, the camera with its pose and its size, the engine and the
versions of Blender and roadgen, every setting of the render, and the pass. A key that has
a picture has the very one that rendering would make.

A session's `render` uses it, and can also keep, of a scene that was changed, the pictures
that the change does not reach. Those say which revision they were rendered from.
"""

import os
import shutil
import time

from . import scene

# Of how many states a session knows which pictures it made, to compare with the next.
_STATES = 8
# Pictures are kept as soon as so many cameras are done.
_BATCH = 16
# The passes that have in them the numbers of things.
_NUMBERED = ("instance", "element", "material", "asset")


class RenderCache:
    """Pictures in the folder `folder`, up to `size` bytes of them: those that were not
    wanted for longest go first. Sessions may share one, in this process and in others.

    `hits` and `misses` count the passes that were asked for."""

    def __init__(self, folder, size=4e9):
        self.folder, self.size = os.path.abspath(os.fspath(folder)), size
        self.hits = self.misses = 0
        # How many bytes there are, once that was looked at.
        self._held = None

    def __repr__(self):
        return "RenderCache(%r, hits=%d, misses=%d)" % (self.folder, self.hits, self.misses)

    def _told(self, key):
        return os.path.join(self.folder, key + ".json")

    def has(self, key):
        return os.path.exists(self._told(key))

    def put(self, key, kind, path, revision, names):
        """Keeps the file of a pass. `names` has what its numbers are of."""
        os.makedirs(self.folder, exist_ok=True)
        told = {"file": key + os.path.splitext(path)[1], "revision": revision}
        if kind in _NUMBERED:
            import numpy

            told["numbers"] = {names[n]: n for n in numpy.unique(numpy.load(path)).tolist() if n}
        # What it is comes after the picture: with the one there, the other is whole.
        kept = os.path.join(self.folder, told["file"])
        scene._copy(path, kept)
        scene._write_json(self._told(key), told)
        if self._held is not None:
            self._held += os.path.getsize(kept) + os.path.getsize(self._told(key))

    def take(self, key, kind, path, numbers):
        """Puts the kept file of a pass at `path`, with the `numbers` that things have now,
        and returns the revision it was rendered from; or `None` if it is not there, or has
        in it something that has no number."""
        try:
            told = scene._read_json(self._told(key))
            kept = os.path.join(self.folder, told["file"])
            was = told.get("numbers", {}) if kind in _NUMBERED else {}
            if kind == "material":
                # Whoever draws gives those their numbers, and here nobody drew.
                for name in was:
                    numbers.setdefault(name, len(numbers) + 1)
            if all(numbers.get(name) == number for name, number in was.items()):
                shutil.copyfile(kept, path)
            elif all(name in numbers for name in was):
                self._renumber(kept, path, was, numbers)
            else:
                return None
            for name in (kept, self._told(key)):
                os.utime(name)
        except FileNotFoundError:
            return None
        return told["revision"]

    @staticmethod
    def _renumber(kept, path, was, numbers):
        import numpy

        array = numpy.load(kept)
        table = numpy.zeros(max(was.values()) + 1, array.dtype)
        for name, number in was.items():
            table[number] = numbers[name]
        numpy.save(path, table[array])

    def trim(self):
        """Lets go of what was not wanted for longest, if there is more than `size`."""
        if self._held is not None and self._held <= self.size:
            return
        held = {}
        for name in os.listdir(self.folder) if os.path.isdir(self.folder) else ():
            try:
                about = os.stat(os.path.join(self.folder, name))
            except FileNotFoundError:
                continue  # another session was here
            key = name.split(".")[0]
            files, size, at = held.get(key, ([], 0, 0.0))
            held[key] = [*files, name], size + about.st_size, max(at, about.st_mtime)
        self._held = sum(size for _, size, _ in held.values())
        recent = time.time() - 60.0
        for files, size, at in sorted(held.values(), key=lambda one: one[2]):
            if self._held <= self.size:
                break
            # One without the other is being written by somebody, or was left so.
            if len(files) != 2 and at > recent:
                continue
            for name in sorted(files, key=lambda name: not name.endswith(".json")):
                try:
                    os.remove(os.path.join(self.folder, name))
                except FileNotFoundError:
                    pass
            self._held -= size

    def clear(self):
        """Has nothing any more."""
        shutil.rmtree(self.folder, ignore_errors=True)
        self._held = None


def render(session, cache, stamp, mode, cameras, passes, out, settings):
    """What a session's `render` does when it has a cache: takes what is in it, keeps what
    a change since does not reach, and has the session draw the rest. `stamp` is what the
    pictures are of besides their cameras and the settings. Returns how each pass of each
    camera was had."""
    state, last = session.state, session._rendered
    numbers = {
        "instance": {name: session.numbers.objects[name]["number"] for name in state.objects},
        "element": session.numbers.elements,
        "material": session.numbers.materials,
        "asset": session.numbers.assets,
    }
    # What a pixel is of is so in any light: only the colours are of the environment.
    dark = {**stamp, "revision": state.things, "environment": None}
    out_of, patches, jobs, keys = [], {}, {}, {}
    for camera in cameras:
        view = {key: value for key, value in camera.items() if key not in ("name", "flow_to")}
        following = {**view, "flow_to": camera.get("flow_to")}
        made, reached, windows = {}, {}, {}
        for kind in passes:
            path, of = os.path.join(out, scene.picture_file(camera, kind)), (view, settings, kind)
            if kind == "flow":
                of = following, settings, kind
            lit = kind == "rgb"
            under = stamp if lit else dark
            key, seen = scene._digest([under, *of]), scene._digest(of)
            here = kind, path, numbers.get(kind)
            how, revision = "cached", cache.take(key, *here)
            if revision is None and mode != "full" and seen in last:
                was, stamped = last[seen]
                since = id(was), lit
                if since not in patches:
                    patches[since] = patch = scene.ScenePatch.between(was, state)
                    if not lit:
                        patch.operations = [
                            held for held in patch.operations if held["op"] != "UPDATE_ENVIRONMENT"
                        ]
                if since not in reached:
                    reached[since] = scene.reached(patches[since], camera, mode)
                window = reached[since]
                if window is None or (mode == "fast" and window != scene.EVERYWHERE):
                    how = "kept" if window is None else "patched"
                    revision = cache.take(scene._digest([stamped, *of]), *here)
            if revision is None:
                how, window = "drawn", None
                keys[camera["name"], kind] = key, path
            if how in ("drawn", "patched"):
                windows.setdefault(window, []).append(kind)
            if how in ("drawn", "cached"):
                # What it was drawn from may have had another light, and this pass none.
                revision = state.revision
                last.pop(seen, None)
                last[seen] = state, under
            made[kind] = {"how": how, "revision": revision}
        out_of.append(made)
        for window, kinds in windows.items():
            jobs.setdefault(tuple(kinds), []).append((camera, window))
    for kinds, asked in jobs.items():
        for start in range(0, len(asked), _BATCH):
            batch = asked[start : start + _BATCH]
            windows = {camera["name"]: window for camera, window in batch if window is not None}
            session._draw(out, [camera for camera, _ in batch], kinds, settings, windows)
            # Of the materials, only now is every one's known.
            names = {kind: {n: name for name, n in numbers[kind].items()} for kind in _NUMBERED}
            for name, kind in ((camera["name"], kind) for camera, _ in batch for kind in kinds):
                if (name, kind) in keys:
                    key, path = keys[name, kind]
                    cache.put(key, kind, path, state.revision, names.get(kind))
    _let_go(last)
    if keys:
        cache.trim()
    had = [held["how"] for made in out_of for held in made.values()]
    taken = had.count("cached") + had.count("kept")
    cache.hits, cache.misses = cache.hits + taken, cache.misses + len(had) - taken
    return out_of


def _let_go(last):
    """Forgets the pictures of all but the last few states, which hold their meshes."""
    states = []
    for state, _ in reversed(last.values()):
        if not any(state is held for held in states):
            states.append(state)
    for seen, (state, _) in list(last.items()):
        if not any(state is held for held in states[:_STATES]):
            del last[seen]
