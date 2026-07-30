"""Test cases - MEC subsystem (mechanical geometry and parameters).

Checks that the URDF model stays the single source of geometric truth and that
downstream components (controller, costmaps) derive from it without drifting.
"""

import pytest

RADIUS_TOLERANCE_M = 0.005
MIN_INFLATION_MARGIN_M = 0.010


@pytest.mark.req("REQ-MEC-001")
@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_costmap_robot_radius_matches_urdf(nav2_params, xacro_properties, costmap):
    """TC-MEC-001: costmap radius == geometric radius of the model."""
    urdf_radius = xacro_properties["robot_diameter"] / 2.0
    costmap_radius = nav2_params[costmap][costmap]["ros__parameters"]["robot_radius"]

    delta = abs(costmap_radius - urdf_radius)
    assert delta <= RADIUS_TOLERANCE_M, (
        f"{costmap}: robot_radius={costmap_radius} m while the URDF model gives "
        f"{urdf_radius} m (delta {delta * 1000:.1f} mm)"
    )


@pytest.mark.req("REQ-MEC-002")
def test_controller_wheel_radius_matches_urdf(controllers_params, kinematic_limits):
    """TC-MEC-002a: diff_drive_controller wheel_radius == URDF."""
    controller_radius = controllers_params["diff_drive_controller"]["ros__parameters"][
        "wheel_radius"
    ]
    assert controller_radius == pytest.approx(kinematic_limits["wheel_radius"], abs=1e-6), (
        f"controller wheel_radius={controller_radius} m, URDF="
        f"{kinematic_limits['wheel_radius']} m: odometry would be biased"
    )


@pytest.mark.req("REQ-MEC-002")
def test_controller_wheel_separation_matches_urdf(controllers_params, kinematic_limits):
    """TC-MEC-002b: diff_drive_controller wheel_separation == URDF."""
    controller_separation = controllers_params["diff_drive_controller"]["ros__parameters"][
        "wheel_separation"
    ]
    assert controller_separation == pytest.approx(
        kinematic_limits["wheel_separation"], abs=1e-6
    ), (
        f"controller wheel_separation={controller_separation} m, URDF="
        f"{kinematic_limits['wheel_separation']} m: odometric heading would drift"
    )


@pytest.mark.req("REQ-MEC-002")
def test_hardware_interface_parameters_derived_from_urdf(kinematic_limits):
    """TC-MEC-002c: ros2_control parameters are derived from the URDF.

    control.xacro must reference the xacro properties rather than literals, so
    that a change in the model propagates automatically.
    """
    from conftest import REPO_ROOT

    text = (REPO_ROOT / "pizibot_description/urdf/control.xacro").read_text(
        encoding="utf-8"
    )
    assert '<param name="wheel_separation">${wheel_separation}</param>' in text, (
        "control.xacro must derive wheel_separation from the xacro property"
    )
    assert '<param name="wheel_radius">${wheel_diameter/2}</param>' in text, (
        "control.xacro must derive wheel_radius from the xacro property"
    )


@pytest.mark.req("REQ-MEC-003")
@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_inflation_margin_exceeds_robot_radius(nav2_params, costmap):
    """TC-MEC-003: inflation_radius > robot_radius + safety margin."""
    params = nav2_params[costmap][costmap]["ros__parameters"]
    robot_radius = params["robot_radius"]
    inflation_radius = params["inflation_layer"]["inflation_radius"]

    margin = inflation_radius - robot_radius
    assert margin >= MIN_INFLATION_MARGIN_M, (
        f"{costmap}: inflation margin of {margin * 1000:.1f} mm, "
        f"minimum required {MIN_INFLATION_MARGIN_M * 1000:.0f} mm"
    )
