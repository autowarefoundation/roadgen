"""What smoke.mjs runs in Pyodide: a map written as Lanelet2, read back, written as
OpenDRIVE and read again. `WHEEL` is the wheel's file name, set by smoke.mjs."""

import tempfile
from pathlib import Path

import roadgen

lanes = [
    roadgen.Lane(width=3.5, direction="forward"),
    roadgen.Lane(width=3.5, direction="backward"),
]
here = Path(tempfile.mkdtemp())

m = roadgen.Map(origin=(35.6, 139.7, 0.0))
north = m.add_road(start=(0.0, 70.0, 0.0), end=(0.0, 14.0, 0.0), lanes=lanes)
south = m.add_road(start=(0.0, -14.0, 0.0), end=(0.0, -70.0, 0.0), lanes=lanes)
m.connect(north, south, junction=m.add_junction())
lane = north.lane(0)
light = m.add_traffic_light(lane)
m.add_traffic_light_rule([light], [lane], stop_line=m.add_stop_line(lane))
m.export_lanelet2(here / "map.osm")

read = roadgen.read_lanelet2(str(here / "map.osm"), handedness="right")
read.export_opendrive(here / "map.xodr")
xodr = (here / "map.xodr").read_text()
assert "<junction " in xodr and "<signal " in xodr, xodr[:2000]
again = roadgen.read_opendrive(str(here / "map.xodr"))
assert len(again.road_ids()) == len(read.road_ids()) > 2

print(f"{WHEEL}: roadgen {roadgen.__version__}, {len(again.road_ids())} roads")  # noqa: F821
