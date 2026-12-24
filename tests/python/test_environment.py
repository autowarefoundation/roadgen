"""The sky, the sun and the air: what is said, what is refused and where the sun is."""

import datetime
import math

import pytest

from roadgen.environment import PRESETS, Environment, sun_position


def test_every_preset_is_one_and_survives_a_file(tmp_path):
    for name in PRESETS:
        environment = Environment.preset(name, exposure=0.5)
        environment.save(tmp_path / "environment.json")
        assert Environment.load(tmp_path / "environment.json") == environment
        assert environment.exposure == 0.5


def test_a_picture_of_a_sky_has_its_own_sun(tmp_path):
    sky = tmp_path / "sky.hdr"
    sky.write_bytes(b"")
    assert not Environment.preset("clear", skybox=sky).sun
    # Unless another is asked for.
    assert Environment().replace(skybox=sky, sun_elevation_deg=20).sun
    assert Environment(skybox=sky).skybox == str(sky)
    Environment(skybox=sky).save(tmp_path / "e.json")
    assert '"skybox": "sky.hdr"' in (tmp_path / "e.json").read_text()


def test_a_cube_is_six_faces(tmp_path):
    for face in ("px", "nx", "py", "ny", "pz"):
        (tmp_path / (face + ".png")).write_bytes(b"")
    with pytest.raises(FileNotFoundError, match="nz"):
        Environment(skybox=tmp_path)
    (tmp_path / "nz.png").write_bytes(b"")
    assert len(Environment(skybox=tmp_path).skybox) == 6


@pytest.mark.parametrize(
    "wrong",
    [
        {"cloudiness": 2.0},
        {"sun_elevation_deg": 100},
        {"fog_density": -1},
        {"zenith": (1, 2)},
        {"exposure": math.nan},
        {"weather": "rain"},
    ],
)
def test_what_is_no_environment_is_refused(wrong):
    with pytest.raises(ValueError):
        Environment(**wrong)


def test_none_is_changed_in_place():
    with pytest.raises(AttributeError):
        Environment().exposure = 1.0
    with pytest.raises(AttributeError, match="weather"):
        Environment().weather


def test_the_sun_is_where_the_almanac_has_it():
    utc = datetime.timezone.utc
    # Noon at Greenwich at the summer solstice: due south, 23.44 degrees over the equator.
    azimuth, elevation = sun_position(
        datetime.datetime(2024, 6, 20, 12, 1, 45, tzinfo=utc), 51.4779, 0.0
    )
    assert azimuth == pytest.approx(180.0, abs=0.3)
    assert elevation == pytest.approx(90 - 51.4779 + 23.44, abs=0.05)
    # Tokyo in the morning and in the evening, by its own clock.
    tokyo = datetime.timezone(datetime.timedelta(hours=9))
    morning = Environment.at(datetime.datetime(2024, 3, 20, 7, tzinfo=tokyo), 35.68, 139.77)
    assert 90 < morning.sun_azimuth_deg < 110 and 10 < morning.sun_elevation_deg < 25
    assert not Environment.at(datetime.datetime(2024, 3, 20, 22, tzinfo=tokyo), 35.68, 139.77).sun
    with pytest.raises(ValueError):
        sun_position(datetime.datetime(2024, 3, 20, 7), 35.68, 139.77)


def test_an_azimuth_is_a_compass_s():
    east = Environment(sun_azimuth_deg=90, sun_elevation_deg=0).sun_direction()
    assert east == pytest.approx((1, 0, 0), abs=1e-12)
