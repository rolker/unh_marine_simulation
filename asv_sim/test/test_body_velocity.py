"""asv_sim publishes velocity in body axes, as the real boats' sources do (2026-10-22)."""

import math

from asv_sim.sim_platform import enu_to_body
import pytest


@pytest.mark.parametrize('heading_deg, forward, left', [
    (90.0, 10.0, 0.0),      # heading east, moving east
    (270.0, -10.0, 0.0),    # heading west, moving east: going astern
    (0.0, 0.0, -10.0),      # heading north, moving east: sliding to starboard
    (180.0, 0.0, 10.0),     # heading south, moving east: sliding to port
])
def test_level_east_velocity_in_body_axes(heading_deg, forward, left):
    yaw = math.radians(90.0 - heading_deg)
    x, y, z = enu_to_body(10.0, 0.0, 0.0, yaw, 0.0, 0.0)
    assert (x, y, z) == pytest.approx((forward, left, 0.0), abs=1e-9)


@pytest.mark.parametrize('heading_deg', [0.0, 37.0, 90.0, 200.0, 315.0])
def test_moving_along_the_heading_is_all_surge(heading_deg):
    course = math.radians(90.0 - heading_deg)
    east, north = 7.0 * math.cos(course), 7.0 * math.sin(course)
    x, y, _ = enu_to_body(east, north, 0.0, course, 0.0, 0.0)
    assert x == pytest.approx(7.0) and y == pytest.approx(0.0, abs=1e-9)


def test_heel_keeps_the_speed_and_the_forward_part():
    # heading east, where the IMU's static-axis roll (transforms3d.taitbryan: rotations
    # about the fixed z, y, then x axes) is a roll about the hull's own fore-aft axis
    x, y, z = enu_to_body(5.0, 0.0, 0.0, 0.0, 0.0, math.radians(20.0))
    assert math.hypot(x, math.hypot(y, z)) == pytest.approx(5.0)
    assert x == pytest.approx(5.0)


def test_the_velocity_uses_the_orientation_the_imu_reports():
    # whatever the Euler convention, body = R^T world with R the IMU's own rotation, so
    # odom (from the velocity) and TF (from the orientation) agree
    import transforms3d
    yaw, pitch, roll = math.radians(30.0), math.radians(5.0), math.radians(-12.0)
    rotation = transforms3d.taitbryan.euler2mat(yaw, pitch, roll)
    body = enu_to_body(3.0, -4.0, 0.5, yaw, pitch, roll)
    world = [sum(rotation[r][c] * body[c] for c in range(3)) for r in range(3)]
    assert world == pytest.approx([3.0, -4.0, 0.5])
