"""Test cases - PER (perception), LOC (localization), NAV and SAF subsystems.

These cases check the consistency between the physical sensor capabilities, the
costmap layer configuration, the fusion chain and the safety guards.
"""

import pytest

COSTMAPS = ["local_costmap", "global_costmap"]
MIN_EKF_RATE_HZ = 20.0


def _obstacle_layer(nav2_params, costmap):
    return nav2_params[costmap][costmap]["ros__parameters"]["obstacle_layer"]["scan"]


# ------------------------------------------------------------------ PER
@pytest.mark.req("REQ-PER-001")
@pytest.mark.parametrize("costmap", COSTMAPS)
@pytest.mark.parametrize("parameter", ["raytrace_max_range", "obstacle_max_range"])
def test_costmap_range_within_lidar_range(
    nav2_params, xacro_properties, costmap, parameter
):
    """TC-PER-001: configured ranges stay within the RPLIDAR range."""
    configured_range = _obstacle_layer(nav2_params, costmap)[parameter]
    lidar_max_range = xacro_properties["lidar_max_range"]

    assert configured_range <= lidar_max_range, (
        f"{costmap}.{parameter}={configured_range} m exceeds the physical LiDAR "
        f"range ({lidar_max_range} m): the area beyond would never be cleared"
    )


@pytest.mark.req("REQ-PER-002")
@pytest.mark.parametrize("costmap", COSTMAPS)
def test_lidar_blind_zone_not_marked(nav2_params, xacro_properties, costmap):
    """TC-PER-002: raytrace_min_range >= minimum LiDAR range."""
    min_range = _obstacle_layer(nav2_params, costmap)["raytrace_min_range"]
    lidar_min_range = xacro_properties["lidar_min_range"]

    assert min_range >= lidar_min_range, (
        f"{costmap}: raytrace_min_range={min_range} m < LiDAR blind zone "
        f"({lidar_min_range} m): risk of ghost obstacles"
    )


@pytest.mark.req("REQ-PER-001")
def test_amcl_range_within_lidar_range(nav2_params, xacro_properties):
    """TC-PER-003: the ranges used by AMCL stay physical."""
    params = nav2_params["amcl"]["ros__parameters"]
    assert params["laser_max_range"] <= xacro_properties["lidar_max_range"]
    assert params["laser_min_range"] >= xacro_properties["lidar_min_range"]


# ------------------------------------------------------------------ LOC
@pytest.mark.req("REQ-LOC-001")
def test_single_odometry_tf_publisher(controllers_params, ekf_params):
    """TC-LOC-001: exactly one source publishes odom -> base_link.

    Two competing publishers cause pose jumps and inconsistent localization, a
    failure that is hard to diagnose in operation.
    """
    controller_tf = controllers_params["diff_drive_controller"]["ros__parameters"][
        "enable_odom_tf"
    ]
    ekf_tf = ekf_params["ekf_filter_node"]["ros__parameters"]["publish_tf"]

    assert [controller_tf, ekf_tf].count(True) == 1, (
        f"odom->base_link TF publishers: diff_drive={controller_tf}, ekf={ekf_tf}: "
        f"there must be exactly one"
    )


@pytest.mark.req("REQ-LOC-002")
def test_fusion_filter_in_planar_mode(ekf_params):
    """TC-LOC-002: EKF in 2D mode, anchored on the odom frame."""
    params = ekf_params["ekf_filter_node"]["ros__parameters"]
    assert params["two_d_mode"] is True, "robot runs on flat ground: two_d_mode expected"
    assert params["world_frame"] == params["odom_frame"] == "odom"


@pytest.mark.req("REQ-LOC-003")
def test_fusion_filter_rate(ekf_params, controllers_params):
    """TC-LOC-003: 20 Hz <= EKF rate <= odometry publication rate."""
    ekf_rate = ekf_params["ekf_filter_node"]["ros__parameters"]["frequency"]
    odom_rate = controllers_params["diff_drive_controller"]["ros__parameters"][
        "publish_rate"
    ]

    assert ekf_rate >= MIN_EKF_RATE_HZ, (
        f"EKF rate {ekf_rate} Hz is too low for the navigation loop"
    )
    assert ekf_rate <= odom_rate, (
        f"EKF rate ({ekf_rate} Hz) exceeds the odometry rate ({odom_rate} Hz): "
        f"the filter would run with no new data"
    )


# ------------------------------------------------------------------ NAV
@pytest.mark.req("REQ-NAV-001")
def test_base_frame_consistency(nav2_params):
    """TC-NAV-001: a single robot base frame across the whole chain."""
    frames = {
        "amcl": nav2_params["amcl"]["ros__parameters"]["base_frame_id"],
        "collision_monitor": nav2_params["collision_monitor"]["ros__parameters"][
            "base_frame_id"
        ],
    }
    for costmap in COSTMAPS:
        frames[costmap] = nav2_params[costmap][costmap]["ros__parameters"][
            "robot_base_frame"
        ]

    distinct = set(frames.values())
    assert len(distinct) == 1, f"diverging base frames: {frames}"


# ------------------------------------------------------------------ SAF
@pytest.mark.req("REQ-SAF-001")
def test_stop_on_command_loss(controllers_params):
    """TC-SAF-001: cmd_vel_timeout <= 0.5 s on the differential controller."""
    timeout = controllers_params["diff_drive_controller"]["ros__parameters"][
        "cmd_vel_timeout"
    ]
    assert 0 < timeout <= 0.5, (
        f"cmd_vel_timeout={timeout} s: the robot would keep moving too long after "
        f"a command loss"
    )


@pytest.mark.req("REQ-SAF-002")
def test_dead_man_button_enabled_in_teleoperation(joystick_params):
    """TC-SAF-002: gamepad teleoperation requires an enable button."""
    params = joystick_params["teleop_node"]["ros__parameters"]
    assert params["require_enable_button"] is True, (
        "without an enable button, a drifting axis would drive the robot"
    )
    assert isinstance(params["enable_button"], int)
