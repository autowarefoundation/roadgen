"""Giving an imported CARLA map a sky.

CARLA's importer builds every imported map on its `BaseMap`, and in the UE5 branch
that level has a sun and a sky light and nothing for either to light up: no sky
atmosphere, no fog, no exposure. A map imported through `Import.py` renders its
surfaces and, above them, black.

From CARLA 1.0 the weather lights a level on its own: it drives one `BP_Carla_Sky`
rig — sun, moon, sky light, atmosphere, clouds, fog and exposure — and spawns one in
a level that has none. So on 1.0 and later this places that rig in the level and
takes out every other sun, sky light, atmosphere, fog and post-process volume
(`BaseMap`'s included): those the weather does not move, and a sun left in the level
keeps the road in daylight when `set_weather()` puts the rig's sun below the horizon.

Before 1.0 the towns got their daylight from per-map weather sublevels with baked
lighting (`Town10HD_Opt/Weathers/T10HD_Day`), which an imported map has not got, and
a rig dropped into it stays dark. There this adds a plain Unreal daylight instead: a
sky atmosphere and height fog, a physical sun (75 000 lux, which is what the
atmosphere is calibrated for) in place of `BaseMap`'s dim one, a sky light that
captures the sky it now has, and an unbound post-process volume that turns auto
exposure on — the project leaves it off, and without it a physical sun is a white
frame. `set_weather()` moves none of that; the sun's position is an argument here.

Either is one more run of the editor after `Import.py`'s four, on the same level, and
running it twice changes nothing.

    roadgen.carla_sky("/opt/carla", "Town01Package", "Town01")
    python -m roadgen sky /opt/carla Town01Package Town01     # the same, from a shell
"""

from __future__ import annotations

import json
import os
import re

from ._editor import editor_paths, run_editor_script

__all__ = ["carla_sky", "carla_weather_drives_sky", "CarlaSkyError"]

#: The editor-side script, run inside Unreal's Python.
EDITOR_SCRIPT = os.path.join(os.path.dirname(__file__), "_unreal_sky.py")


class CarlaSkyError(RuntimeError):
    """The editor could not be run, or it ran and the level was not changed."""


def carla_weather_drives_sky(carla_root):
    """Whether this CARLA checkout's weather lights a level by itself through its
    `BP_Carla_Sky` rig: CARLA 1.0 and later, read from the Carla plugin's version.
    False when the version cannot be read."""
    plugin = os.path.join(carla_root, "Unreal", "CarlaUnreal", "Plugins", "Carla", "Carla.uplugin")
    try:
        with open(plugin, encoding="utf-8-sig") as file:
            version = json.load(file).get("VersionName", "")
    except (OSError, ValueError):
        return False
    match = re.match(r"(\d+)\.(\d+)", str(version))
    return match is not None and (int(match.group(1)), int(match.group(2))) >= (1, 0)


def carla_sky(
    carla_root,
    package,
    map_name,
    *,
    engine=None,
    sun_altitude=45.0,
    sun_azimuth=-50.0,
    weather=None,
    environment=None,
    log=None,
):
    """Gives the level `Import.py` built for `map_name` in `package` a sky.

    `carla_root` is the CARLA checkout, the one with `Unreal/CarlaUnreal` in it.
    `engine` is the Unreal Engine directory; when it is not given,
    `CARLA_UNREAL_ENGINE_PATH` is read, which is what CARLA's own scripts read.

    `weather` picks the sky: True places CARLA's weather-driven `BP_Carla_Sky` (and
    removes the lights it does not drive), False the plain daylight, and None (the
    default) the first on CARLA 1.0 and later, the second before.

    `sun_altitude` and `sun_azimuth` are degrees, the way `carla.WeatherParameters`
    spells them: the daylight's sun, or the rig's in the editor until the weather
    moves it. `environment` is the `sky.manifest` of a package that `SceneManager.export_carla`
    wrote, whose sun, light, fog, exposure and picture of a sky the daylight then has;
    with one, `weather` is False unless it is said to be True. `log`, if given, receives the editor's output line by line.
    """
    editor, uproject = editor_paths(carla_root, engine, CarlaSkyError)
    if weather is None and environment is not None:
        weather = False
    if weather is None:
        weather = carla_weather_drives_sky(carla_root)
    level = "/Game/%s/Maps/%s/%s" % (package, map_name, map_name)
    lines, returncode, succeeded = run_editor_script(
        editor,
        uproject,
        EDITOR_SCRIPT,
        {
            "ROADGEN_LEVEL": level,
            "ROADGEN_SKY": "weather" if weather else "daylight",
            "ROADGEN_SUN_ALTITUDE": repr(float(sun_altitude)),
            "ROADGEN_SUN_AZIMUTH": repr(float(sun_azimuth)),
            "ROADGEN_PACKAGE": package,
            "ROADGEN_ENVIRONMENT": os.path.abspath(environment) if environment else "",
        },
        log=log,
    )
    changed = None
    for line in lines:
        if "roadgen-sky: saved" in line:
            changed = "True" in line
    if not succeeded:
        raise CarlaSkyError(
            "the editor did not run the sky script to completion (exit %s); "
            "run it with log=print to see why" % returncode
        )
    if changed is False:
        raise CarlaSkyError("the editor ran but could not save %s" % level)


def main(argv=None):
    """The command: `python -m roadgen sky <carla_root> <package> <map>`."""
    import argparse

    parser = argparse.ArgumentParser(
        prog="python -m roadgen sky",
        description="Give an imported CARLA map a sky: CARLA's weather-driven one on 1.0 and later, a plain daylight before.",
    )
    parser.add_argument("carla_root", help="the CARLA checkout")
    parser.add_argument("package", help="the package name, as given to Import.py")
    parser.add_argument("map_name", help="the map inside it")
    parser.add_argument("--engine", help="Unreal Engine directory (default: $CARLA_UNREAL_ENGINE_PATH)")
    parser.add_argument("--sun-altitude", type=float, default=45.0, help="degrees above the horizon")
    parser.add_argument("--sun-azimuth", type=float, default=-50.0, help="degrees, as CARLA's weather spells it")
    sky = parser.add_mutually_exclusive_group()
    sky.add_argument("--weather", dest="weather", action="store_true", default=None, help="CARLA's weather-driven BP_Carla_Sky, whatever the version")
    sky.add_argument("--daylight", dest="weather", action="store_false", help="the plain daylight the weather does not move, whatever the version")
    parser.add_argument("--environment", help="the package's sky.manifest, for the daylight to be as it says")
    parser.add_argument("--verbose", action="store_true", help="show the editor's output")
    args = parser.parse_args(argv)
    carla_sky(
        args.carla_root,
        args.package,
        args.map_name,
        engine=args.engine,
        sun_altitude=args.sun_altitude,
        sun_azimuth=args.sun_azimuth,
        weather=args.weather,
        environment=args.environment,
        log=print if args.verbose else None,
    )
    print("sky added to %s/%s" % (args.package, args.map_name))
    return 0
