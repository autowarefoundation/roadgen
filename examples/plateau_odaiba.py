"""Reconstruct a place from Project PLATEAU's own files, Odaiba unless told otherwise.

    python examples/plateau_odaiba.py --out odaiba
    python examples/plateau_odaiba.py --out ginza --at 35.6717 139.7650 --radius 300

Asks PLATEAU's catalogue which files cover the place, downloads those of roads,
buildings, street furniture and plants with the pictures on what is near it, and writes
`map.xodr`, `map.osm` and `map.pb` with the models beside them. The land is one file of several
hundred megabytes, and only fetched with `--terrain`.

The data is Project PLATEAU's (Ministry of Land, Infrastructure, Transport and
Tourism); what is made from it is to say so.
"""

import argparse
import json
import math
import re
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import roadgen

CATALOGUE = "https://api.plateauview.mlit.go.jp/datacatalog/citygml/m:"
THING = re.compile(r"<core:cityObjectMember>.*?</core:cityObjectMember>", re.S)
TEXTURE = re.compile(r"<app:ParameterizedTexture[^>]*>.*?</app:ParameterizedTexture>", re.S)


def mesh(latitude, longitude):
    """The third-order mesh code, a square of about a kilometre, a place is in."""
    rows, columns = latitude * 1.5, longitude - 100
    code = f"{int(rows):02}{int(columns):02}"
    for parts in (8, 10):
        rows, columns = rows % 1 * parts, columns % 1 * parts
        code += f"{int(rows)}{int(columns)}"
    return code


def metres(place, other):
    north = (other[0] - place[0]) * 110_950
    east = (other[1] - place[1]) * 111_320 * math.cos(math.radians(place[0]))
    return math.hypot(north, east)


def fetch(job):
    url, path = job
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_name(path.name + ".part")
        urllib.request.urlretrieve(url, partial)
        partial.rename(path)
    return path


def pictures(url, path, place, radius):
    """What the things of a file that are near the place show, still to fetch."""
    text = path.read_text(encoding="utf-8")
    near = set()
    for thing in THING.finditer(text):
        first = re.search(r"posList>\s*([\d.]+) ([\d.]+)", thing[0])
        if first and metres(place, tuple(map(float, first.groups()))) < radius + 100:
            near.update(re.findall(r'LinearRing gml:id="([^"]+)"', thing[0]))
    for texture in TEXTURE.finditer(text):
        if not near.isdisjoint(re.findall(r'ring="#([^"]+)"', texture[0])):
            name = re.search(r"imageURI>([^<]+)", texture[0])[1]
            target = (path.parent / name).resolve()
            if target.is_relative_to(path.parent.resolve()):
                yield f"{url.rsplit('/', 1)[0]}/{name}", target


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--at", type=float, nargs=2, default=(35.6274, 139.7787))
    parser.add_argument("--radius", type=float, default=400.0)
    parser.add_argument("--terrain", action="store_true")
    options = parser.parse_args()
    place, radius = tuple(options.at), options.radius

    # Every square the circle reaches, looked for at steps shorter than one is.
    steps = [min(offset, radius) for offset in range(0, int(radius) + 500, 500)]
    offsets = sorted({sign * step for step in steps for sign in (-1, 1)})
    squares = {
        mesh(
            place[0] + north / 110_950,
            place[1] + east / (111_320 * math.cos(math.radians(place[0]))),
        )
        for north in offsets
        for east in offsets
    }
    with urllib.request.urlopen(CATALOGUE + ",".join(sorted(squares))) as reply:
        cities = json.load(reply)["cities"]

    # Neighbouring wards each deliver the roads and the land of the squares they share,
    # the same in both, so those are taken once; the buildings differ, and the reader
    # drops the ones it has already.
    jobs, had = [], set()
    source = options.out / "citygml"
    for city in cities:
        for theme in ("tran", "bldg", "frn", "veg") + (("dem",) if options.terrain else ()):
            for file in city["files"].get(theme, []):
                key = (theme, file["code"]) if theme != "bldg" else file["url"]
                if key not in had:
                    had.add(key)
                    name = file["url"].rsplit("/", 1)[1]
                    folder = source / city["cityCode"] / "udx" / theme
                    jobs.append((file["url"], folder / name))
    with ThreadPoolExecutor(8) as pool:
        print(f"{len(jobs)} files of {', '.join(city['cityName'] for city in cities)}")
        list(pool.map(fetch, jobs))
        shown = {
            target: url
            for source_url, path in jobs
            if path.parent.name in ("bldg", "frn", "veg")
            for url, target in pictures(source_url, path, place, radius)
        }
        print(f"{len(shown)} pictures")
        list(pool.map(fetch, [(url, target) for target, url in shown.items()]))

    m = roadgen.read_plateau(source, area=(*place, radius), models=options.out)
    for note in m.read_warnings():
        print("-", note)
    m.export_opendrive(options.out / "map.xodr")
    m.export_lanelet2(options.out / "map.osm")
    m.export_proto(options.out / "map.pb")
    print(f"{len(m.road_ids())} roads and {len(m.assets())} models in {options.out}")


if __name__ == "__main__":
    main()
