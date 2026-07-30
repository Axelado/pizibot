"""Test cases - KIN subsystem (kinematic command limits).

Every velocity command source is checked against the physical envelope derived
from the mechanical model:

    v_max     = w_wheel_max * r
    omega_max = 2 * w_wheel_max * r / L

A setpoint beyond that envelope is saturated by the firmware: the robot no
longer follows the requested command, which degrades path tracking and skews
open-loop odometry.
"""

import pytest


def _linear_velocity_sources(nav2_params, joystick_params):
    """Maximum requested linear velocity, per command source (m/s)."""
    teleop = joystick_params["teleop_node"]["ros__parameters"]
    return {
        "nav2/velocity_smoother": nav2_params["velocity_smoother"]["ros__parameters"][
            "max_velocity"
        ][0],
        "nav2/MPPI(vx_max)": nav2_params["controller_server"]["ros__parameters"][
            "FollowPath"
        ]["vx_max"],
        "teleop_joy/normal": teleop["scale_linear"]["x"],
        "teleop_joy/turbo": teleop["scale_linear_turbo"]["x"],
    }


def _angular_velocity_sources(nav2_params, joystick_params):
    """Maximum requested angular velocity, per command source (rad/s)."""
    teleop = joystick_params["teleop_node"]["ros__parameters"]
    return {
        "nav2/velocity_smoother": nav2_params["velocity_smoother"]["ros__parameters"][
            "max_velocity"
        ][2],
        "nav2/MPPI(wz_max)": nav2_params["controller_server"]["ros__parameters"][
            "FollowPath"
        ]["wz_max"],
        "teleop_joy/normal": teleop["scale_angular"]["yaw"],
        "teleop_joy/turbo": teleop["scale_angular_turbo"]["yaw"],
    }


@pytest.mark.req("REQ-KIN-001")
@pytest.mark.parametrize(
    "source",
    [
        "nav2/velocity_smoother",
        "nav2/MPPI(vx_max)",
        "teleop_joy/normal",
        "teleop_joy/turbo",
    ],
)
def test_linear_velocity_within_hardware_envelope(
    nav2_params, joystick_params, kinematic_limits, source
):
    """TC-KIN-001: requested v <= v_max reachable by the wheels."""
    v_max = kinematic_limits["v_max"]
    requested = _linear_velocity_sources(nav2_params, joystick_params)[source]

    assert requested <= v_max + 1e-9, (
        f"{source} requests {requested:.2f} m/s while the drivetrain tops out at "
        f"{v_max:.2f} m/s ({requested / v_max:.1f}x the capability): "
        f"the setpoint will be saturated"
    )


@pytest.mark.req("REQ-KIN-002")
@pytest.mark.parametrize(
    "source",
    [
        "nav2/velocity_smoother",
        "nav2/MPPI(wz_max)",
        "teleop_joy/normal",
        "teleop_joy/turbo",
    ],
)
def test_angular_velocity_within_hardware_envelope(
    nav2_params, joystick_params, kinematic_limits, source
):
    """TC-KIN-002: requested omega <= omega_max reachable by the wheels."""
    omega_max = kinematic_limits["omega_max"]
    requested = _angular_velocity_sources(nav2_params, joystick_params)[source]

    assert requested <= omega_max + 1e-9, (
        f"{source} requests {requested:.2f} rad/s while the drivetrain tops out "
        f"at {omega_max:.2f} rad/s: the setpoint will be saturated"
    )


@pytest.mark.req("REQ-KIN-001", "REQ-KIN-002")
def test_velocity_bounds_are_symmetric(nav2_params):
    """TC-KIN-003: min and max bounds are symmetric in the velocity smoother.

    An unintended asymmetry would produce a different behaviour going forward
    and going backward.
    """
    params = nav2_params["velocity_smoother"]["ros__parameters"]
    for axis, index in (("linear x", 0), ("angular z", 2)):
        assert params["min_velocity"][index] == pytest.approx(
            -params["max_velocity"][index]
        ), f"asymmetric bounds on the {axis} axis"
