"""The frames, and the way from each to the others and back."""

import math

import pytest

import roadgen
from roadgen.frames import Camera, Transform, from_unreal, to_unreal


def test_a_transform_does_the_right_one_first_and_undoes():
    a = Transform.from_rpy((1, 2, 3), 0.1, -0.2, 0.7)
    b = Transform.from_rpy((-4, 0, 1), 0.3, 0.1, -2.0)
    point = (0.5, -1.5, 2.5)
    assert (a * b).apply(point) == pytest.approx(a.apply(b.apply(point)))
    assert (a * a.inverse()).apply(point) == pytest.approx(point)
    assert Transform.from_matrix(a.matrix()).apply(point) == pytest.approx(a.apply(point))


@pytest.mark.parametrize("rpy", [(3.1, 0, 0), (0, 3.1, 0), (0, 0, 3.1), (0.2, 0.1, 0.3)])
def test_a_matrix_comes_back_whichever_part_is_largest(rpy):
    pose = Transform.from_rpy((0, 0, 0), *rpy)
    back = Transform.from_matrix(pose.matrix())
    assert back.apply((1, 2, 3)) == pytest.approx(pose.apply((1, 2, 3)))


def test_yaw_is_anticlockwise_from_above():
    assert Transform.from_rpy(yaw=math.pi / 2).apply((1, 0, 0)) == pytest.approx((0, 1, 0))
    assert Transform.from_rpy(yaw=0.4).heading == pytest.approx(0.4)


def test_a_camera_sees_what_it_looks_at_in_the_middle():
    camera = Camera("c", 640, 480, 500, pose=Transform.looking_at((0, 0, 2), (10, 5, 1)))
    u, v, depth = camera.project((10, 5, 1))
    assert (u, v) == pytest.approx((319.5, 239.5))
    # What is higher is up, and up is a smaller v; what is to the right is a larger u.
    assert camera.project((10, 5, 2))[1] < v
    assert camera.project((10, 4, 1))[0] > u
    assert camera.project((-10, -5, 3)) is None
    eye, direction = camera.ray(u, v)
    far = [e + d * math.dist(eye, (10, 5, 1)) for e, d in zip(eye, direction)]
    assert far == pytest.approx((10, 5, 1))
    assert Camera.from_dict(camera.to_dict()).to_dict() == camera.to_dict()


def test_a_camera_on_a_car_goes_with_it():
    mount = Transform.from_rpy((1.5, 0, 1.6), -math.pi / 2, 0, -math.pi / 2)
    camera = Camera("front", 640, 480, 500)
    poses = [(10.0, Transform((0, 0, 0))), (10.5, Transform((5, 0, 0)))]
    first, second = camera.along(poses, mount)
    assert first.name == "front_0000" and second.time == 10.5
    # The mount has the optical axis along the car's x.
    assert first.project((11.5, 0, 1.6)) == pytest.approx((319.5, 239.5, 10.0))
    assert second.project((11.5, 0, 1.6))[2] == pytest.approx(5.0)


def test_unreal_is_left_handed():
    assert to_unreal((1, 2, 3)) == (1, -2, 3)
    assert to_unreal((1, 2, 3), centimetres=True) == (100, -200, 300)
    assert from_unreal(to_unreal((1, 2, 3), True), True) == pytest.approx((1, 2, 3))


def test_the_map_goes_to_wgs84_and_autoware_and_back():
    m = roadgen.Map(name="m", origin=(35.6, 139.7, 10.0), projection="mgrs")
    point = (120.0, -40.0, 2.0)
    [(latitude, longitude, height)] = m.to_wgs84([point])
    assert latitude < 35.6 and longitude > 139.7
    assert m.from_wgs84([(latitude, longitude, height)])[0] == pytest.approx(point, abs=1e-3)
    [there] = m.to_autoware([point])
    assert 0 <= there[0] < 100000 and 0 <= there[1] < 100000
    assert m.from_autoware([there])[0] == pytest.approx(point, abs=1e-6)
