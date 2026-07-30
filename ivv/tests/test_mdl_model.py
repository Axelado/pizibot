"""Test cases - MDL subsystem (robot model integrity).

These cases require the ROS 2 tooling (`xacro`, `check_urdf`). They are skipped
on an environment without ROS and executed by the CI job based on the
`ros:jazzy` image.
"""

from __future__ import annotations

import re
import subprocess
import xml.etree.ElementTree as ET

import pytest

from conftest import REPO_ROOT

XACRO_MODEL = REPO_ROOT / "pizibot_description/urdf/pizibot.urdf.xacro"
MODES = ["false", "true"]  # real robot / Gazebo simulation

pytestmark = pytest.mark.ros


@pytest.fixture(scope="module")
def urdf_per_mode() -> dict[str, str]:
    """Expand the xacro model for each deployment target."""
    results = {}
    for mode in MODES:
        process = subprocess.run(
            ["xacro", str(XACRO_MODEL), f"sim_mode:={mode}"],
            capture_output=True,
            text=True,
        )
        assert process.returncode == 0, (
            f"model generation failed for sim_mode:={mode}\n{process.stderr}"
        )
        results[mode] = process.stdout
    return results


@pytest.mark.req("REQ-MDL-001")
@pytest.mark.parametrize("mode", MODES)
def test_model_expands_and_is_well_formed(urdf_per_mode, mode):
    """TC-MDL-001: the model expands and produces well-formed XML."""
    root = ET.fromstring(urdf_per_mode[mode])
    assert root.tag == "robot"
    assert root.get("name") == "pizibot"


@pytest.mark.req("REQ-MDL-002")
@pytest.mark.parametrize("mode", MODES)
def test_kinematic_tree_is_valid(urdf_per_mode, mode, tmp_path):
    """TC-MDL-002: the URDF forms a single connected kinematic tree."""
    urdf_file = tmp_path / f"pizibot_{mode}.urdf"
    urdf_file.write_text(urdf_per_mode[mode], encoding="utf-8")

    process = subprocess.run(
        ["check_urdf", str(urdf_file)], capture_output=True, text=True
    )
    assert process.returncode == 0, (
        f"invalid kinematic tree for sim_mode:={mode}\n{process.stderr}"
    )
    assert "Successfully Parsed XML" in process.stdout


@pytest.mark.req("REQ-MDL-002")
@pytest.mark.parametrize("mode", MODES)
def test_wheel_joints_are_present(urdf_per_mode, mode):
    """TC-MDL-003: the joints driven by the controller exist."""
    root = ET.fromstring(urdf_per_mode[mode])
    joints = {joint.get("name") for joint in root.iter("joint")}

    for expected in ("left_wheel_joint", "right_wheel_joint"):
        assert expected in joints, (
            f"joint '{expected}' missing from the model (sim_mode:={mode}): "
            f"the diff_drive_controller would fail to load"
        )


@pytest.mark.req("REQ-MDL-003")
def test_real_hardware_interface_absent_in_simulation(urdf_per_mode):
    """TC-MDL-004: the hardware plugin is only instantiated on the real robot.

    A serial plugin instantiated in simulation would prevent the controller
    manager from starting on a machine with no ESP32 attached.
    """
    assert "pizibot_hw_interface/PizibotHardware" in urdf_per_mode["false"], (
        "the hardware plugin must be present in real robot mode"
    )
    assert "pizibot_hw_interface/PizibotHardware" not in urdf_per_mode["true"], (
        "the serial hardware plugin must not be instantiated in simulation"
    )


@pytest.mark.req("REQ-MDL-004")
@pytest.mark.parametrize("mode", MODES)
def test_command_limits_derived_from_model(urdf_per_mode, xacro_properties, mode):
    """TC-MDL-005: wheel command bounds reflect max_wheel_velocity.

    Checks the actually expanded value, not just the source expression: the file
    consumed by ros2_control is what matters.
    """
    if mode == "true":
        pytest.skip("ros2_control hardware bounds only apply to the real robot")

    expected = xacro_properties["max_wheel_velocity"]
    bounds = [
        float(value)
        for value in re.findall(
            r'<param name="ma?[xi][n]?">(-?[\d.]+)</param>', urdf_per_mode[mode]
        )
    ]
    assert bounds, "no command bound found in the ros2_control block"
    for bound in bounds:
        assert abs(bound) == pytest.approx(expected, abs=1e-6), (
            f"command bound {bound} rad/s inconsistent with "
            f"max_wheel_velocity={expected} rad/s"
        )
