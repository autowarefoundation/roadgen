"""The sky, the light and the air of a scene: everything a camera sees that is no part
of the map.

An `Environment` is one of the things a map says of how it is drawn (`Map.set_environment`),
and nothing of its roads: a road is where it is by day and by night. It says what is behind everything (`sky`), what that sky casts on the scene,
the sun, the exposure and the fog, and each is its own number: a background can be made
brighter without lighting the road any more, and a photograph's sky can be behind a scene
the sun of another day lights.

    environment = Environment.preset("clear", sun_elevation_deg=30)
    environment = environment.replace(skybox="sky.hdr", rotation_deg=40)
    environment = environment.with_weather("overcast")

Angles are degrees. An azimuth is a compass's: clockwise from north, which is the map's
`y`. The sky has no shape and no depth: no LiDAR sees it, and in a depth image it is
infinitely far.
"""

import datetime
import json
import math
import os

__all__ = ["PRESETS", "VIEWS", "WEATHERS", "Environment", "sun_position"]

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
    # Another picture that lights the scene, and is not seen: a photograph of the light of
    # one hour behind a sky of another. None for the sky that is seen. It is turned as that
    # is, unless it has a number of its own.
    "hdri": None,
    "hdri_rotation_deg": None,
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
    # The kelvins of a glowing body whose colour it has besides: 5800 is the sun overhead,
    # and 2500 at the horizon.
    "sun_temperature_k": None,
    # Stops.
    "exposure": 0.0,
    # How light becomes the numbers of a picture: one of `VIEWS`, the gamma after it, and
    # the kelvins of the light that is to look white.
    "view_transform": "Standard",
    "gamma": 1.0,
    "white_balance_k": 6500.0,
    # The share of the light lost in a metre, and what is seen instead of it.
    "fog_density": 0.0,
    "fog_color": (0.70, 0.74, 0.78),
    # `depth` puts that over the finished picture, which is quick and has no light in it.
    # `volume` fills the air up to `fog_height` metres over the lowest ground with what
    # takes light and throws it on, mostly ahead (`fog_anisotropy`, from -1 to 1): beams,
    # glows and a sun that does not come through, for many more samples.
    "fog": "depth",
    "fog_height": 120.0,
    "fog_anisotropy": 0.5,
}

# What was not always there is written only where it says something, so that what was
# written before says the same as it did.
_LATER = (
    *("hdri", "hdri_rotation_deg", "sun_temperature_k", "view_transform", "gamma"),
    *("white_balance_k", "fog", "fog_height", "fog_anisotropy"),
)

#: The ways there are for light to become a picture, as Blender calls them. A photograph is
#: compared with `Standard`; `AgX` and `Filmic` keep what is very bright from being white.
VIEWS = ("Standard", "AgX", "Filmic", "Khronos PBR Neutral", "ACES 1.3", "ACES 2.0", "Raw")

#: What each weather does to a sky: how much of it is cloud, the shares of the sun's strength
#: and of the sky's light that are left, how grey the sky's colours are, how wide the sun
#: seems, and the fog.
WEATHERS = {
    "clear": {},
    "cloudy": {"clouds": 0.5, "sun": 0.75, "grey": 0.2},
    "overcast": {"clouds": 0.95, "sun": 0.12, "sky": 1.1, "grey": 0.8, "angle": 20.0},
    "rain": {"clouds": 1.0, "sun": 0.04, "sky": 0.7, "grey": 0.9, "angle": 30.0, "fog": 0.002},
    "fog": {"clouds": 1.0, "sun": 0.08, "sky": 0.9, "grey": 0.95, "angle": 30.0, "fog": 0.03},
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
    "fog_height",
    "gamma",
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
            if name in _COLORS or name in ("sun", "skybox", "hdri", "fog", "view_transform"):
                continue
            if value is None and _DEFAULTS[name] is None:
                continue
            held[name] = float(value)
            if not math.isfinite(held[name]) or (name in _POSITIVE and held[name] < 0.0):
                raise ValueError("%s is %r" % (name, value))
        if not 0.0 <= held["cloudiness"] <= 1.0:
            raise ValueError("cloudiness is from 0 to 1")
        if not -90.0 <= held["sun_elevation_deg"] <= 90.0:
            raise ValueError("the sun's elevation is from -90 to 90 degrees")
        if held["fog"] not in ("depth", "volume"):
            raise ValueError("fog is depth or volume, not %r" % (held["fog"],))
        if held["view_transform"] not in VIEWS:
            raise ValueError("view_transform is one of %s" % ", ".join(VIEWS))
        if not -1.0 < held["fog_anisotropy"] < 1.0:
            raise ValueError("fog_anisotropy is between -1 and 1")
        for name in ("sun_temperature_k", "white_balance_k"):
            if held[name] is not None and not 1000.0 <= held[name] <= 40000.0:
                raise ValueError("%s is from 1000 to 40000" % name)
        held["skybox"], held["hdri"] = _skybox(held["skybox"]), _skybox(held["hdri"])
        if str(held["hdri"]).lower().endswith(".blend"):
            raise ValueError("hdri is a picture: a world of Blender's is a `skybox`")
        if held["hdri"] is not None and str(held["skybox"]).lower().endswith(".blend"):
            raise ValueError("a world of Blender's has a light of its own: give no hdri")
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
        if elevation < _SET:
            place["sun"] = False
        return cls.preset(preset, **{**place, **settings})

    def replace(self, **settings):
        """This environment with those settings instead of its own."""
        return Environment(**{**self._settings, **_one_sun(settings)})

    def with_sun_at(self, when, latitude, longitude):
        """This environment with the sun where it is at `when`, a `datetime` with a time
        zone, seen from there, and nothing else changed: below the horizon it is not there,
        and how dark the sky is then is still the sky's own."""
        azimuth, elevation = sun_position(when, latitude, longitude)
        return self.replace(
            sun=elevation >= _SET, sun_azimuth_deg=azimuth, sun_elevation_deg=elevation
        )

    def with_weather(self, name):
        """This environment, which is a clear one of some hour, in one of `WEATHERS`: the
        clouds, the fog, and what comes through of the sun's light and the sky's, with the
        sun where it is. The light of a picture of a sky is only made less. Nothing falls,
        and the road does not get wet: that is a look of its materials."""
        if name not in WEATHERS:
            raise ValueError("no weather %r: %s" % (name, ", ".join(WEATHERS)))
        said = WEATHERS[name]
        grey, sky = said.get("grey", 0.0), said.get("sky", 1.0)
        # As grey as the whole sky is bright.
        bright = sum(sum(color) for color in (self.zenith, self.horizon)) / 6.0
        return self.replace(
            sun=self.sun,
            cloudiness=max(self.cloudiness, said.get("clouds", 0.0)),
            sun_strength=self.sun_strength * said.get("sun", 1.0),
            sun_angle_deg=max(self.sun_angle_deg, said.get("angle", 0.0)),
            zenith=tuple(part + (bright - part) * grey for part in self.zenith),
            horizon=tuple(part + (bright - part) * grey for part in self.horizon),
            ambient_strength=self.ambient_strength * sky,
            background_strength=self.background_strength * sky,
            fog_density=max(self.fog_density, said.get("fog", 0.0)),
        )

    def sun_light(self):
        """The sun's colour with its temperature, linear RGB."""
        if self.sun_temperature_k is None:
            return self.sun_color
        return tuple(a * b for a, b in zip(self.sun_color, _glow(self.sun_temperature_k)))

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
        """The settings, as JSON has them."""
        return {
            name: list(value) if isinstance(value, tuple) else value
            for name, value in self._settings.items()
            if name not in _LATER or value != _DEFAULTS[name]
        }

    @classmethod
    def from_dict(cls, data):
        return cls(**data)

    @classmethod
    def _known(cls, data):
        """One that was an environment before, whose pictures need not be there now."""
        held = {name: tuple(v) if isinstance(v, list) else v for name, v in data.items()}
        made = cls.__new__(cls)
        object.__setattr__(made, "_settings", {**_DEFAULTS, **held})
        return made

    def save(self, path):
        """Writes `environment.json`; the pictures' paths in it are from its folder."""
        from .scene import _relative, _with_files

        path = os.path.abspath(os.fspath(path))
        data = self.to_dict()
        data = _with_files(data, lambda file: _relative(file, os.path.dirname(path)))
        with open(path, "w", encoding="utf-8") as file:
            json.dump(data, file, indent=1)
            file.write("\n")

    @classmethod
    def load(cls, path):
        from .scene import _with_files

        folder = os.path.dirname(os.path.abspath(os.fspath(path)))
        with open(path, encoding="utf-8") as file:
            data = json.load(file)
        return cls.from_dict(
            _with_files(data, lambda file: os.path.normpath(os.path.join(folder, file)))
        )


# The middle of the sun is this much under the horizon when the last of it goes.
_SET = -0.8


def _glow(kelvins):
    """The colour of a body that hot, linear RGB, its largest part 1: Planck's law as Kim and
    others fitted it in the CIE's coordinates, good from 1667 K, and Rec. 709's primaries."""
    t = max(1667.0, min(25000.0, kelvins))
    if t < 4000.0:
        x = -0.2661239e9 / t**3 - 0.2343589e6 / t**2 + 0.8776956e3 / t + 0.179910
    else:
        x = -3.0258469e9 / t**3 + 2.1070379e6 / t**2 + 0.2226347e3 / t + 0.240390
    if t < 2222.0:
        y = -1.1063814 * x**3 - 1.34811020 * x**2 + 2.18555832 * x - 0.20219683
    elif t < 4000.0:
        y = -0.9549476 * x**3 - 1.37418593 * x**2 + 2.09137015 * x - 0.16748867
    else:
        y = 3.0817580 * x**3 - 5.87338670 * x**2 + 3.75112997 * x - 0.37001483
    big, small = x / y, (1.0 - x - y) / y
    color = (
        3.2404542 * big - 1.5371385 - 0.4985314 * small,
        -0.9692660 * big + 1.8760108 + 0.0415560 * small,
        0.0556434 * big - 0.2040259 + 1.0572252 * small,
    )
    return tuple(max(0.0, part) / max(color) for part in color)


def _one_sun(settings):
    pictures = settings.get("skybox"), settings.get("hdri")
    if pictures != (None, None) and "sun" not in settings:
        return {**settings, "sun": any(name.startswith("sun_") for name in settings)}
    return settings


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
