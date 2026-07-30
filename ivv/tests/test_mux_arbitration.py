"""Test cases - MUX subsystem (velocity source arbitration).

Arbitration governs operator take-over: it is a safety function. These cases
check the priority table and the sim / real configuration parity.
"""

import pytest

# Specified priority order, from highest to lowest
SPECIFIED_ORDER = ["keyboard", "joystick", "web", "navigation", "visual_tracking"]
MAX_TIMEOUT_S = 0.5


def _topics(config):
    return config["twist_mux"]["ros__parameters"]["topics"]


@pytest.mark.req("REQ-MUX-001")
def test_priorities_are_unique(twist_mux_real):
    """TC-MUX-001a: two sources cannot share the same priority."""
    priorities = {name: cfg["priority"] for name, cfg in _topics(twist_mux_real).items()}
    duplicates = {
        value for value in priorities.values() if list(priorities.values()).count(value) > 1
    }
    assert not duplicates, f"duplicated priorities: {duplicates} in {priorities}"


@pytest.mark.req("REQ-MUX-001")
def test_priority_order_matches_specification(twist_mux_real):
    """TC-MUX-001b: the effective order is the specified one."""
    topics = _topics(twist_mux_real)
    missing = [name for name in SPECIFIED_ORDER if name not in topics]
    assert not missing, f"sources missing from the configuration: {missing}"

    effective_order = sorted(
        SPECIFIED_ORDER, key=lambda name: topics[name]["priority"], reverse=True
    )
    assert effective_order == SPECIFIED_ORDER, (
        f"effective order {effective_order} differs from the specified order "
        f"{SPECIFIED_ORDER}"
    )


@pytest.mark.req("REQ-MUX-001")
@pytest.mark.parametrize("manual_source", ["keyboard", "joystick", "web"])
def test_manual_take_over_outranks_navigation(twist_mux_real, manual_source):
    """TC-MUX-002: any manual command outranks autonomous navigation."""
    topics = _topics(twist_mux_real)
    assert topics[manual_source]["priority"] > topics["navigation"]["priority"], (
        f"manual source '{manual_source}' cannot take over from autonomous navigation"
    )


@pytest.mark.req("REQ-MUX-002")
def test_simulation_and_real_configurations_are_identical(twist_mux_real, twist_mux_sim):
    """TC-MUX-003: the simulated arbitration table matches the real one."""
    real = twist_mux_real["twist_mux"]["ros__parameters"]
    simulated = twist_mux_sim["twist_mux"]["ros__parameters"]
    assert simulated == real, (
        "simulated and real arbitration configurations diverge: simulation "
        "validation results would no longer be representative"
    )


@pytest.mark.req("REQ-MUX-003")
@pytest.mark.parametrize("source", SPECIFIED_ORDER)
def test_watchdog_timeout_per_source(twist_mux_real, source):
    """TC-MUX-004: every source has a timeout <= 0.5 s."""
    timeout = _topics(twist_mux_real)[source]["timeout"]
    assert 0 < timeout <= MAX_TIMEOUT_S, (
        f"timeout of '{source}' = {timeout} s, outside the range ]0 ; {MAX_TIMEOUT_S}]"
    )


@pytest.mark.req("REQ-MUX-004")
def test_stamped_format_across_the_whole_chain(
    twist_mux_real, twist_mux_sim, nav2_params, joystick_params
):
    """TC-MUX-005: TwistStamped enabled end to end.

    A non-stamped link breaks the command chain silently: the message is
    published but never consumed.
    """
    links = {
        "twist_mux (real)": twist_mux_real["twist_mux"]["ros__parameters"]["use_stamped"],
        "twist_mux (sim)": twist_mux_sim["twist_mux"]["ros__parameters"]["use_stamped"],
        "controller_server": nav2_params["controller_server"]["ros__parameters"][
            "enable_stamped_cmd_vel"
        ],
        "velocity_smoother": nav2_params["velocity_smoother"]["ros__parameters"][
            "enable_stamped_cmd_vel"
        ],
        "collision_monitor": nav2_params["collision_monitor"]["ros__parameters"][
            "enable_stamped_cmd_vel"
        ],
        "teleop_joy": joystick_params["teleop_node"]["ros__parameters"][
            "publish_stamped_twist"
        ],
    }
    non_compliant = [name for name, enabled in links.items() if not enabled]
    assert not non_compliant, f"non-stamped links: {non_compliant}"
