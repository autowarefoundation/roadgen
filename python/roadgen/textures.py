"""Fetching the textures a CARLA package asks for, or growing them.

`Map.export_carla()` writes a package that *references* its textures and does not
hold them: the FBX points at `Textures/asphalt_02_diff_2k.jpg`, and beside it is
`Textures/polyhaven.manifest` saying exactly which Poly Haven asset that file is and at
what resolution. This module is the other half — it reads that manifest and downloads
what it lists.

The split is deliberate. An exporter that reached for the network could not run
offline, could not run in CI and could not run in the browser, and the demo page runs
roadgen compiled to WebAssembly. So the Rust side never opens a socket, and this does.

    import roadgen

    m.export_carla("Import/")
    roadgen.fetch_textures("Import/Town01")     # downloads what the manifest lists

`grow_textures` fills the same files without the network: Matsynth, compiled into this
package, simulates how each surface forms and bakes the maps a scan would have had.

    roadgen.grow_textures("Import/Town01", seed=7)

They are stand-ins for the scans, not copies of them, and plainer up close.

Nothing here is required. A package with no textures in it is a complete, importable
CARLA package: every material carries a flat colour that stands in for its texture,
and CARLA replaces them all anyway when `use_carla_materials` is on.

Poly Haven publishes under CC0 — public domain, no attribution required — which is
why these are the textures a package that may be redistributed can use. The package
names its sources in `Textures/CREDITS.md` as a courtesy rather than a condition.

The slugs in a manifest are the ones roadgen was written against, and Poly Haven's
catalogue is theirs to change. A slug that has gone is reported by name rather than
guessed at, and the manifest is JSON in the package: swapping one is editing a file.
"""

from __future__ import annotations

import json
import os
import urllib.error
import urllib.request

__all__ = ["fetch_textures", "grow_textures", "texture_manifest", "TextureError"]

#: Where the manifest sits inside a map's folder.
MANIFEST = os.path.join("Textures", "polyhaven.manifest")

#: How long to wait on one request, seconds. A texture is a few megabytes and a
#: fetcher that hangs on a dead connection is worse than one that fails.
TIMEOUT = 60

#: Sent with every request. Poly Haven's API and CDN answer `Python-urllib/3.x`, the
#: agent urllib sends when none is given, with 403 for every asset — so a fetcher
#: that does not say who it is fetches nothing.
USER_AGENT = "roadgen/0.1 (+https://github.com/hakuturu583/hdmap_generator)"


class TextureError(RuntimeError):
    """A texture could not be fetched or grown, with what was wrong and for which asset."""


def texture_manifest(package):
    """Reads the manifest out of a map's folder.

    `package` is the folder holding the `.fbx` — the one `export_carla` reports as
    the map's directory, not the folder above it holding the descriptor.
    """
    path = os.path.join(package, MANIFEST)
    try:
        with open(path, encoding="utf-8") as file:
            return json.load(file)
    except FileNotFoundError:
        raise TextureError(
            "%s is not there: it is written by export_carla, so either this is not a "
            "package folder or the map's own folder is one level down" % path
        ) from None


def fetch_textures(package, *, overwrite=False, resolution=None, on_progress=None):
    """Downloads the textures a package's manifest lists, into that package.

    Returns the list of paths written, relative to `package`. Files already there are
    left alone unless `overwrite` is set, so running this twice costs one API call per
    asset and no downloads.

    `resolution` overrides what the manifest asks for — `"1k"` for a package to be
    moved around, `"4k"` for one to be looked at closely. The file keeps the name the
    FBX references either way, because the FBX references a path and not a resolution.

    `on_progress` is called with `(path, index, total)` before each download, for a
    caller that wants to say something while several hundred megabytes arrive.

    Raises `TextureError` naming every asset that could not be fetched, rather than
    stopping at the first: a catalogue that has moved on has usually moved on for more
    than one of them, and one run should say so once.
    """
    manifest = texture_manifest(package)
    api = manifest.get("api", "https://api.polyhaven.com").rstrip("/")
    files = manifest.get("files", [])

    written = []
    problems = []
    # One API call per asset rather than per file: an asset's diffuse, normal and
    # roughness maps are three entries of one listing.
    listings = {}

    for index, entry in enumerate(files):
        path = entry["path"]
        target = os.path.join(package, *path.split("/"))
        if os.path.exists(target) and not overwrite:
            continue

        slug = entry["slug"]
        if slug not in listings:
            try:
                listings[slug] = _listing(api, slug)
            except TextureError as error:
                listings[slug] = error
        listing = listings[slug]
        if isinstance(listing, TextureError):
            problems.append(str(listing))
            continue

        try:
            url = _url(listing, entry, resolution)
        except TextureError as error:
            problems.append("%s: %s" % (path, error))
            continue

        if on_progress is not None:
            on_progress(path, index, len(files))
        try:
            _download(url, target)
        except (urllib.error.URLError, OSError) as error:
            problems.append("%s: %s" % (path, error))
            continue
        written.append(path)

    if problems:
        raise TextureError(
            "%d of %d textures could not be fetched:\n  %s\n"
            "The manifest at %s is editable: a slug Poly Haven no longer has can be "
            "replaced with one from https://polyhaven.com/textures."
            % (
                len(problems),
                len(files),
                "\n  ".join(problems),
                os.path.join(package, MANIFEST),
            )
        )
    return written


def grow_textures(package, *, seed=0, overwrite=False, resolution=None, on_progress=None):
    """Grows the textures a package's manifest lists, into that package, offline.

    Returns the list of paths written, relative to `package`, as `fetch_textures` does.
    The files take the names the scans would have had, so either function can fill a
    package. The same `seed` grows the same surfaces; another grows others like them.

    An asset whose files are all there is left alone unless `overwrite` is set. One that
    has only some of them is reported and not touched: the maps of an asset belong
    together, and a scan's colour over grown normals would be neither.

    `resolution` overrides what the manifest asks for: `"1k"`, `"2k"`, `"4k"` or `"8k"`,
    or a number of texels. Growing takes some seconds an asset at 2k, and four times
    that at each doubling.

    What is grown goes by the material that wants it and not by the asset, so a manifest
    whose slugs were changed grows the same.

    `on_progress` is called with `(path, index, total)` before each asset is grown: the
    first of its files, and which asset of how many.

    Raises `TextureError` naming every asset that could not be grown, having grown the
    others.
    """
    try:
        from ._roadgen import _grow_texture
    except ImportError:
        raise TextureError("this build of roadgen cannot grow textures: the browser's has no threads") from None

    assets = {}
    for entry in texture_manifest(package).get("files", []):
        assets.setdefault((entry["slug"], entry["resolution"], entry["format"]), []).append(entry)

    written = []
    problems = []
    for index, ((slug, asked, form), entries) in enumerate(assets.items()):
        paths = [entry["path"] for entry in entries]
        there = [] if overwrite else [path for path in paths if os.path.exists(os.path.join(package, path))]
        if there:
            if len(there) < len(paths):
                problems.append(
                    "%s: %s is there and the rest is not; overwrite=True grows them all" % (slug, ", ".join(there))
                )
            continue

        if on_progress is not None:
            on_progress(paths[0], index, len(assets))
        material, metres = entries[0]["material"], entries[0].get("metres")
        try:
            if metres is None:
                raise ValueError("the manifest does not say how large it is: export the package again")
            maps = _grow_texture(material, metres, _texels(resolution or asked), seed, form)
            missing = [entry["map"] for entry in entries if entry["map"] not in maps]
            if missing:
                raise ValueError("there is no `%s` map to grow" % "`, `".join(missing))
            for entry in entries:
                _write([maps[entry["map"]]], os.path.join(package, entry["path"]))
                written.append(entry["path"])
        except (ValueError, OSError) as error:
            problems.append("%s: %s" % (slug, error))

    if problems:
        raise TextureError(
            "%d of %d assets could not be grown:\n  %s" % (len(problems), len(assets), "\n  ".join(problems))
        )
    return written


def _texels(resolution):
    """`"2k"` as 2048; a number as itself."""
    text = str(resolution).lower()
    try:
        return int(text[:-1]) * 1024 if text.endswith("k") else int(text)
    except ValueError:
        raise ValueError("%r is not a resolution: 1k, 2k, 4k, 8k or a number of texels" % (resolution,)) from None


def _write(chunks, target):
    """Writes one file through a temporary name, so that an interrupted run does not
    leave half a picture that the next one takes for a file it already has."""
    os.makedirs(os.path.dirname(target) or ".", exist_ok=True)
    partial = target + ".part"
    with open(partial, "wb") as file:
        file.writelines(chunks)
    os.replace(partial, target)


def _request(url):
    """A request that identifies itself; see `USER_AGENT`."""
    return urllib.request.Request(url, headers={"User-Agent": USER_AGENT})


def _listing(api, slug):
    """What Poly Haven has for one asset: maps, resolutions and formats."""
    url = "%s/files/%s" % (api, slug)
    try:
        with urllib.request.urlopen(_request(url), timeout=TIMEOUT) as response:
            return json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        if error.code == 404:
            raise TextureError(
                "%s: Poly Haven has no asset by that name (%s)" % (slug, url)
            ) from None
        raise TextureError("%s: %s returned %s" % (slug, url, error.code)) from None
    except urllib.error.URLError as error:
        raise TextureError("%s: %s could not be reached (%s)" % (slug, url, error.reason)) from None
    except ValueError:
        raise TextureError("%s: %s did not answer with JSON" % (slug, url)) from None


def _url(listing, entry, resolution):
    """The download URL for one map of one asset.

    Poly Haven nests its listing map, then resolution, then format. Each level is
    looked up rather than assumed, and a level that is not there says what *is*, so a
    resolution a texture was never published at is a message rather than a KeyError.
    """
    maps = listing.get(entry["map"])
    if not maps:
        raise TextureError(
            "%s has no `%s` map (it has %s)"
            % (entry["slug"], entry["map"], ", ".join(sorted(listing)) or "none")
        )
    wanted = resolution or entry["resolution"]
    sizes = maps.get(wanted)
    if not sizes:
        raise TextureError(
            "%s has no `%s` at %s (it has %s)"
            % (entry["slug"], entry["map"], wanted, ", ".join(sorted(maps)) or "none")
        )
    file = sizes.get(entry["format"])
    if not file or "url" not in file:
        raise TextureError(
            "%s has no `%s` at %s as %s (it has %s)"
            % (
                entry["slug"],
                entry["map"],
                wanted,
                entry["format"],
                ", ".join(sorted(sizes)) or "none",
            )
        )
    return file["url"]


def _download(url, target):
    """Fetches one file."""
    with urllib.request.urlopen(_request(url), timeout=TIMEOUT) as response:
        _write(iter(lambda: response.read(1 << 16), b""), target)
