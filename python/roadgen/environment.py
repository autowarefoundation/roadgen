"""The sky, the light and the air of a scene: everything a camera sees that is no part
of the map.

An `Environment` is kept beside the map and never in it: a road is where it is by day and
by night. It says what is behind everything (`sky`), what that sky casts on the scene,
the sun, the exposure and the fog, and each is its own number: a background can be made
brighter without lighting the road any more, and a photograph's sky can be behind a scene
the sun of another day lights.

    environment = Environment.preset("clear", sun_elevation_deg=30)
    environment = environment.replace(skybox="sky.hdr", rotation_deg=40)

Angles are degrees. An azimuth is a compass's: clockwise from north, which is the map's
`y`. The sky has no shape and no depth: no LiDAR sees it, and in a depth image it is
infinitely far.
"""

import datetime
import json
import math
import os

__all__ = ["PRESETS", "Environment", "sun_position"]

_CLEAR = {
    "zenith": (0.10, 0.24, 0.62),
    "horizon": (0.55, 0.70, 0.90),
    "ground": (0.22, 0.21, 0.20),
}

# Everything there is to say, and what is said when nothing is.
_DEFAULTS = {
    # A picture all round the scene: `.hdr`, `.exr` or any other in the equirectangular
    # projection; a folder or a list of the six faces of a cube, px nx py ny pz nz with
    # the map's axes; or a `.blend` whose world it is. None for the sky drawn here.
    "skybox": None,
    # Turns the sky, a picture's or the clouds, clockwise seen from above.
    "rotation_deg": 0.0,
    # The drawn sky's colours, linear RGB.
    "zenith": _CLEAR["zenith"],
    "horizon": _CLEAR["horizon"],
    "ground": _CLEAR["ground"],
    # 0 to 1: how much of the drawn sky is cloud.
    "cloudiness": 0.0,
    # How bright the sky is to a camera, and how strongly it lights the scene.
    "background_strength": 1.0,
    "ambient_strength": 1.0,
    # The sun: none, or its place in the sky, its strength in W/m2, its colour and how
    # wide it is seen to be, which is how soft its shadows are.
    "sun": True,
    "sun_azimuth_deg": 180.0,
    "sun_elevation_deg": 45.0,
    "sun_strength": 3.0,
    "sun_color": (1.0, 0.96, 0.90),
    "sun_angle_deg": 0.53,
    # Stops.
    "exposure": 0.0,
    # The share of the light lost in a metre, and what is seen instead of it.
    "fog_density": 0.0,
    "fog_color": (0.70, 0.74, 0.78),
}

#: What each preset says that is not what an `Environment` says anyway.
PRESETS = {
    "clear": {},
    "overcast": {
        "zenith": (0.42, 0.45, 0.50),
        "horizon": (0.62, 0.64, 0.67),
        "cloudiness": 0.9,
        "sun_strength": 0.4,
        "sun_angle_deg": 20.0,
        "sun_color": (1.0, 1.0, 1.0),
        "ambient_strength": 1.2,
    },
    "sunset": {
        "zenith": (0.10, 0.16, 0.38),
        "horizon": (0.95, 0.48, 0.22),
        "sun_azimuth_deg": 270.0,
        "sun_elevation_deg": 6.0,
        "sun_strength": 2.0,
        "sun_color": (1.0, 0.55, 0.28),
        "ambient_strength": 0.7,
    },
    "sunrise": {
        "zenith": (0.12, 0.20, 0.45),
        "horizon": (0.95, 0.62, 0.40),
        "sun_azimuth_deg": 90.0,
        "sun_elevation_deg": 6.0,
        "sun_strength": 2.0,
        "sun_color": (1.0, 0.66, 0.42),
        "ambient_strength": 0.7,
    },
    "night": {
        "zenith": (0.004, 0.006, 0.016),
        "horizon": (0.016, 0.018, 0.030),
        "ground": (0.004, 0.004, 0.004),
        "sun": False,
        "ambient_strength": 1.0,
        "exposure": 2.0,
    },
}

_FACES = ("px", "nx", "py", "ny", "pz", "nz")
_COLORS = ("zenith", "horizon", "ground", "sun_color", "fog_color")
_POSITIVE = (
    "background_strength",
    "ambient_strength",
    "sun_strength",
    "sun_angle_deg",
    "fog_density",
)


class Environment:
    """What is round a scene; see the module. Every setting is an attribute, and none is
    changed in place: `replace` gives another."""

    __slots__ = ("_settings",)

    def __init__(self, **settings):
        unknown = set(settings) - set(_DEFAULTS)
        if unknown:
            raise ValueError(
                "an environment has no %s: %s" % (sorted(unknown), ", ".join(_DEFAULTS))
            )
        held = {**_DEFAULTS, **settings}
        for name in _COLORS:
            held[name] = tuple(float(value) for value in held[name])
            if len(held[name]) != 3 or not all(0.0 <= value < math.inf for value in held[name]):
                raise ValueError("%s is three numbers, linear RGB" % name)
        held["sun"] = bool(held["sun"])
        for name, value in held.items():
            if name in _COLORS or name in ("sun", "skybox"):
                continue
            held[name] = float(value)
            if not math.isfinite(held[name]) or (name in _POSITIVE and held[name] < 0.0):
                raise ValueError("%s is %r" % (name, value))
        if not 0.0 <= held["cloudiness"] <= 1.0:
            raise ValueError("cloudiness is from 0 to 1")
        if not -90.0 <= held["sun_elevation_deg"] <= 90.0:
            raise ValueError("the sun's elevation is from -90 to 90 degrees")
        held["skybox"] = _skybox(held["skybox"])
        object.__setattr__(self, "_settings", held)

    @classmethod
    def preset(cls, name="clear", **settings):
        """One of `PRESETS`, with whatever `settings` say of it. A `skybox` that is a
        photograph has its own sun in it, so it is given none unless one is asked for:
        two suns cast two shadows."""
        if name not in PRESETS:
            raise ValueError("no preset %r: %s" % (name, ", ".join(PRESETS)))
        return cls(**{**PRESETS[name], **_one_sun(settings)})

    @classmethod
    def at(cls, when, latitude, longitude, preset="clear", **settings):
        """The preset with the sun where it is at `when`, a `datetime` with a time zone,
        seen from there; below the horizon it is not there."""
        azimuth, elevation = sun_position(when, latitude, longitude)
        place = {"sun_azimuth_deg": azimuth, "sun_elevation_deg": elevation}
        if elevation < -0.8:
            place["sun"] = False
        return cls.preset(preset, **{**place, **settings})

    def replace(self, **settings):
        """This environment with those settings instead of its own."""
        return Environment(**{**self._settings, **_one_sun(settings)})

    def __getattr__(self, name):
        try:
            return object.__getattribute__(self, "_settings")[name]
        except KeyError:
            raise AttributeError("an environment has no %s" % name) from None

    def __setattr__(self, name, value):
        raise AttributeError("an environment is not changed in place: use replace()")

    def __eq__(self, other):
        return isinstance(other, Environment) and self._settings == other._settings

    def __hash__(self):
        return hash(json.dumps(self.to_dict(), sort_keys=True))

    def __repr__(self):
        said = {k: v for k, v in self._settings.items() if v != _DEFAULTS[k]}
        return "Environment(%s)" % ", ".join("%s=%r" % item for item in said.items())

    def __reduce__(self):
        return (Environment.from_dict, (self.to_dict(),))

    def sun_direction(self):
        """The unit vector towards the sun, in the map."""
        azimuth = math.radians(self.sun_azimuth_deg)
        elevation = math.radians(self.sun_elevation_deg)
        return (
            math.cos(elevation) * math.sin(azimuth),
            math.cos(elevation) * math.cos(azimuth),
            math.sin(elevation),
        )

    def to_dict(self):
        """Every setting, as JSON has it."""
        return {
            name: list(value) if isinstance(value, tuple) else value
            for name, value in self._settings.items()
        }

    @classmethod
    def from_dict(cls, data):
        return cls(**data)

    def save(self, path):
        """Writes `environment.json`; the pictures' paths in it are from its folder."""
        path = os.path.abspath(os.fspath(path))
        data = self.to_dict()
        data["skybox"] = _each(data["skybox"], lambda file: _relative(file, path))
        with open(path, "w", encoding="utf-8") as file:
            json.dump(data, file, indent=1)
            file.write("\n")

    @classmethod
    def load(cls, path):
        folder = os.path.dirname(os.path.abspath(os.fspath(path)))
        with open(path, encoding="utf-8") as file:
            data = json.load(file)
        data["skybox"] = _each(
            data["skybox"], lambda file: os.path.normpath(os.path.join(folder, file))
        )
        return cls.from_dict(data)


def _one_sun(settings):
    if settings.get("skybox") is not None and "sun" not in settings:
        return {**settings, "sun": any(name.startswith("sun_") for name in settings)}
    return settings


def _each(value, change):
    if value is None:
        return None
    if isinstance(value, (list, tuple)):
        return [change(item) for item in value]
    return change(value)


def _relative(file, path):
    try:
        return os.path.relpath(file, os.path.dirname(path)).replace(os.sep, "/")
    except ValueError:  # another drive
        return file


def _skybox(value):
    if value is None:
        return None
    if not isinstance(value, (list, tuple)):
        path = os.path.abspath(os.fspath(value))
        if not os.path.isdir(path):
            if not os.path.isfile(path):
                raise FileNotFoundError(path)
            return path
        found = {os.path.splitext(name)[0].lower(): name for name in sorted(os.listdir(path))}
        missing = [face for face in _FACES if face not in found]
        if missing:
            raise FileNotFoundError("%s has no picture of the faces %s" % (path, missing))
        value = [os.path.join(path, found[face]) for face in _FACES]
    faces = tuple(os.path.abspath(os.fspath(face)) for face in value)
    if len(faces) != 6:
        raise ValueError("a cube has six faces: %s" % ", ".join(_FACES))
    for face in faces:
        if not os.path.isfile(face):
            raise FileNotFoundError(face)
    return faces


def sun_position(when, latitude, longitude):
    """`(azimuth, elevation)` of the sun in degrees, to a few hundredths of one: the
    astronomical almanac's low-precision formulae, without the bending of light by the
    air. `when` has to say its time zone."""
    if when.tzinfo is None:
        raise ValueError("the time has no time zone, and could be any of twenty-four")
    epoch = datetime.datetime(2000, 1, 1, 12, tzinfo=datetime.timezone.utc)
    days = (when - epoch).total_seconds() / 86400.0
    mean = math.radians((357.528 + 0.9856003 * days) % 360.0)
    lon = math.radians(
        (280.460 + 0.9856474 * days + 1.915 * math.sin(mean) + 0.020 * math.sin(2 * mean)) % 360.0
    )
    tilt = math.radians(23.439 - 0.0000004 * days)
    right_ascension = math.atan2(math.cos(tilt) * math.sin(lon), math.cos(lon))
    declination = math.asin(math.sin(tilt) * math.sin(lon))
    sidereal = math.radians((280.46061837 + 360.98564736629 * days + longitude) % 360.0)
    hour = sidereal - right_ascension
    lat = math.radians(latitude)
    east = -math.cos(declination) * math.sin(hour)
    north = math.sin(declination) * math.cos(lat) - math.cos(declination) * math.cos(
        hour
    ) * math.sin(lat)
    up = math.sin(declination) * math.sin(lat) + math.cos(declination) * math.cos(hour) * math.cos(
        lat
    )
    azimuth = math.degrees(math.atan2(east, north)) % 360.0
    return azimuth, math.degrees(math.asin(max(-1.0, min(1.0, up))))
