"""A project's past: each state it was kept at, to compare with and to go back to.

    checkpoints/<id>.json     what was kept: digests, settings, cameras, the note
    checkpoints/HEAD          the ID of the one the project is at
    checkpoints/objects/      every file and document any of them has, by its digest

A checkpoint is of what a scene is made *from*. Its map is kept as what it was asked to be,
which is a few kilobytes for kilometres of road and comes out the same to the byte, and not
as its meshes. What two checkpoints share — a model, a sky, a map nobody edited — is in the
folder once. A checkpoint's ID is a digest of what it holds, so the same state has the same
one, and keeping it twice is keeping it once.

`Project.checkpoint`, `Project.restore` and `Project.diff` are the way in.
"""

import hashlib
import json
import os
import zlib

from .scene import _copy, _digest, _read_json, _write, _write_json

FORMAT = "roadgen-checkpoint"
VERSION = 1


class Store:
    """A folder of files by their digests: what is put in twice is there once."""

    def __init__(self, directory):
        self.directory = directory

    def _path(self, digest):
        return os.path.join(self.directory, digest[:2], digest)

    def __contains__(self, digest):
        path = self._path(digest)
        return os.path.exists(path) or os.path.exists(path + ".z")

    def put(self, value):
        """Keeps a document, as JSON or the bytes it is, and returns its digest."""
        data = value
        if not isinstance(data, bytes):
            data = json.dumps(value, sort_keys=True, ensure_ascii=False).encode("utf-8")
        digest = hashlib.sha256(data).hexdigest()
        if digest not in self:
            os.makedirs(os.path.dirname(self._path(digest)), exist_ok=True)
            _write(self._path(digest) + ".z", zlib.compress(data, 1))
        return digest

    def put_file(self, file, digest):
        """Keeps a copy of a file that had `digest` when it was last looked at, and returns
        the digest of what is kept, which is another if it was written since."""
        if digest in self:
            return digest
        os.makedirs(self.directory, exist_ok=True)
        waiting = os.path.join(self.directory, "%d.part" % os.getpid())
        digest = _copy(file, waiting)
        os.makedirs(os.path.dirname(self._path(digest)), exist_ok=True)
        os.replace(waiting, self._path(digest))
        return digest

    def take(self, digest, target):
        """Writes a file that was kept to `target`. Refused, with nothing at `target`, if
        it is no longer what was kept."""
        path = self._path(digest)
        if not os.path.exists(path):
            _write(target, self.get(digest))
        elif _copy(path, target) != digest:
            os.remove(target)
            raise ValueError("%s is damaged: it is not what was kept" % path)

    def get(self, digest):
        """The bytes of that digest. Refused if they are no longer those."""
        path = self._path(digest)
        if os.path.exists(path):
            with open(path, "rb") as file:
                data = file.read()
        else:
            with open(path + ".z", "rb") as file:
                data = file.read()
            try:
                data = zlib.decompress(data)
            except zlib.error:
                data = b""
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError("%s is damaged: it is not what was kept" % path)
        return data

    def document(self, digest):
        return json.loads(self.get(digest))

    def put_scene(self, document):
        """Keeps a `SceneState`'s document, the objects of each tile by themselves: what an
        edit did not reach is what is there already. Returns the digest of the rest of it,
        and of each tile's."""
        tiles = {}
        for name, entry in document["objects"].items():
            square = "%d_%d" % tuple(entry["tile"]) if entry["tile"] is not None else "none"
            tiles.setdefault(square, {})[name] = entry
        rest = {name: held for name, held in document.items() if name != "objects"}
        return self.put(rest), {square: self.put(held) for square, held in tiles.items()}

    def digests(self):
        """The digest of everything in it, with the file it is in."""
        for folder, _, names in os.walk(self.directory):
            for name in names:
                if not name.endswith(".part"):
                    yield name.removesuffix(".z"), os.path.join(folder, name)


class Checkpoint:
    """One state that was kept. `id` names it, `parent` is the ID of the one the project
    was at when it was taken, `revision` is its scene's, and `note` and `time` are what was
    said of it and when. `files` has the digest of each file that was kept with it, by its
    path in the project: the models and pictures, the scripts and the evaluations."""

    def __init__(self, store, document):
        self._store = store
        self.document = document
        self.holds = document["holds"]
        self.id, self.parent = document["id"], document["parent"]
        self.time, self.note = document["time"], document["note"]

    @property
    def revision(self):
        return self.holds["revision"]

    @property
    def files(self):
        return {**self.holds["files"], **self.holds["beside"]}

    def read(self, path):
        """The bytes of one of `files` as it was."""
        return self._store.get(self.files[path])

    def scene(self):
        """The document of its `SceneState`, its files named from the project's folder."""
        scene, objects = self.document_of("scene"), {}
        for digest in self.holds["tiles"].values():
            objects.update(self._store.document(digest))
        return {**scene, "objects": objects}

    def document_of(self, name):
        return self._store.document(self.holds["documents"][name])

    def evaluation(self, name="evaluation"):
        """What `Project.evaluate` had written by then under that name."""
        return json.loads(self.read("evaluation/%s.json" % name))

    def __repr__(self):
        return "Checkpoint(%r%s)" % (self.id, "" if self.note is None else ", %r" % self.note)


class Checkpoints:
    """All of a project's, in its folder `checkpoints/`."""

    def __init__(self, directory):
        self.directory = directory
        self.store = Store(os.path.join(directory, "objects"))

    @property
    def head(self):
        """The ID of the checkpoint the project is at: the one made or restored last."""
        try:
            with open(os.path.join(self.directory, "HEAD"), encoding="utf-8") as file:
                return file.read().strip()
        except FileNotFoundError:
            return None

    @head.setter
    def head(self, name):
        path = os.path.join(self.directory, "HEAD")
        if name is not None:
            _write(path, (name + "\n").encode("utf-8"))
        elif os.path.exists(path):
            os.remove(path)

    def add(self, holds, time, note):
        """Keeps one, and is at it. One that holds the same is it, and is as it was."""
        name = _digest(holds)[:16]
        if not os.path.exists(self._path(name)):
            document = {
                "format": FORMAT,
                "version": VERSION,
                "id": name,
                "parent": self.head,
                "time": time,
                "note": note,
                "holds": holds,
            }
            _write_json(self._path(name), document)
        self.head = name
        return self._load(name)

    def _path(self, name):
        return os.path.join(self.directory, name + ".json")

    def _load(self, name):
        document = _read_json(self._path(name))
        if document.get("format") != FORMAT or document.get("version") != VERSION:
            raise ValueError("%s is no checkpoint this version of roadgen reads" % name)
        return Checkpoint(self.store, document)

    def __getitem__(self, name):
        """By its ID, or as much of the start of it as no other has."""
        found = [held for held in self._names() if name and held.startswith(name)]
        if len(found) != 1:
            many = "%d checkpoints begin with" % len(found) if found else "no checkpoint is"
            raise KeyError("%s %r" % (many, name))
        return self._load(found[0])

    def _names(self):
        if not os.path.isdir(self.directory):
            return []
        return [name[:-5] for name in os.listdir(self.directory) if name.endswith(".json")]

    def __iter__(self):
        """Every one, the oldest first."""
        return iter(sorted(map(self._load, self._names()), key=lambda held: held.time))

    def prune(self, keep):
        """Forgets every one whose ID is not in `keep`, and then every file none of the
        others has. Returns how many of each went."""
        gone, wanted = 0, set()
        for held in list(self):
            if held.id in keep:
                wanted.update(held.files.values())
                wanted.update(held.holds["documents"].values())
                wanted.update(held.holds["tiles"].values())
            else:
                os.remove(self._path(held.id))
                gone += 1
        files = 0
        for digest, path in list(self.store.digests()):
            if digest not in wanted:
                os.remove(path)
                files += 1
        return {"checkpoints": gone, "files": files}
