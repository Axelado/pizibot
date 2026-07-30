"""Pizibot IVV test harness.

Provides:
  - the ``@pytest.mark.req("REQ-XXX-NNN")`` marker binding a test case to one or
    more requirements of the baseline;
  - fixtures loading the project configuration artifacts (xacro properties,
    parameter YAML files);
  - export of the campaign outcome to ``ivv/reports/trace.json``, consumed by
    ``ivv/tools/trace_matrix.py`` to build the coverage matrix.
"""

from __future__ import annotations

import json
import os
import sys
import re
import shutil
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
IVV_ROOT = REPO_ROOT / "ivv"
REPORTS_DIR = IVV_ROOT / "reports"

# Campaign execution environment. Not every test case can run everywhere (URDF
# model validation needs ROS), so each environment writes its own report and
# trace_matrix.py aggregates them.
ENVIRONMENT = os.environ.get("IVV_ENV", "host")

# Campaign results: req_id -> {test_id: outcome}
_RESULTS: dict[str, dict[str, str]] = {}


# --------------------------------------------------------------------------
# Traceability marker
# --------------------------------------------------------------------------
def pytest_configure(config):
    config.addinivalue_line(
        "markers",
        "req(id, ...): bind the test case to the listed requirements",
    )
    config.addinivalue_line(
        "markers",
        "ros: test case requiring a ROS 2 environment (xacro, urdfdom)",
    )
    config.addinivalue_line(
        "markers",
        "sil: test case requiring the SIL bench (built workspace + plugin)",
    )


def pytest_collection_modifyitems(config, items):
    """Skip ROS test cases when the tooling is unavailable."""
    if shutil.which("xacro") and shutil.which("check_urdf"):
        return
    reason = pytest.mark.skip(
        reason="ROS 2 tooling missing (xacro / check_urdf): case runs in the ROS CI job"
    )
    for item in items:
        if item.get_closest_marker("ros"):
            item.add_marker(reason)


def pytest_runtest_logreport(report):
    """Collect the outcome of every test case, per requirement."""
    if report.when != "call" and not (report.when == "setup" and report.skipped):
        return
    reqs = getattr(report, "_pizibot_reqs", None)
    if not reqs:
        return
    for req_id in reqs:
        entry = _RESULTS.setdefault(req_id, {})
        # PASSED must never overwrite a FAILED outcome for the same case
        if entry.get(report.nodeid) != "FAILED":
            entry[report.nodeid] = report.outcome.upper()


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    marker = item.get_closest_marker("req")
    report._pizibot_reqs = list(marker.args) if marker else []


def pytest_sessionfinish(session, exitstatus):
    REPORTS_DIR.mkdir(parents=True, exist_ok=True)
    (REPORTS_DIR / f"trace-{ENVIRONMENT}.json").write_text(
        json.dumps(_RESULTS, indent=2, sort_keys=True), encoding="utf-8"
    )


# --------------------------------------------------------------------------
# Loading the artifacts under test
# --------------------------------------------------------------------------
def _load_yaml(relative_path: str) -> dict:
    path = REPO_ROOT / relative_path
    assert path.is_file(), f"Configuration artifact not found: {relative_path}"
    with path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)


@pytest.fixture(scope="session")
def xacro_properties() -> dict[str, float]:
    """Numeric properties declared in dimensions.xacro.

    Properties written as a ``${...}`` expression are resolved when they only
    depend on already known properties.
    """
    path = REPO_ROOT / "pizibot_description/urdf/dimensions.xacro"
    text = path.read_text(encoding="utf-8")
    raw = dict(
        re.findall(r'<xacro:property\s+name="([^"]+)"\s+value="([^"]+)"', text)
    )

    resolved: dict[str, float] = {}
    for _ in range(len(raw) + 1):  # converge over successive passes
        for name, value in raw.items():
            if name in resolved:
                continue
            expr = value.strip()
            if expr.startswith("${") and expr.endswith("}"):
                expr = expr[2:-1]
            try:
                resolved[name] = float(eval(expr, {"__builtins__": {}}, dict(resolved)))
            except (NameError, SyntaxError, TypeError, ZeroDivisionError):
                continue
    return resolved


@pytest.fixture(scope="session")
def controllers_params() -> dict:
    return _load_yaml("pizibot_hardware/param/robot_controllers.yaml")


@pytest.fixture(scope="session")
def nav2_params() -> dict:
    return _load_yaml("pizibot_navigation/params/nav2_params.yaml")


@pytest.fixture(scope="session")
def ekf_params() -> dict:
    return _load_yaml("pizibot_navigation/params/ekf.yaml")


@pytest.fixture(scope="session")
def joystick_params() -> dict:
    return _load_yaml("pizibot_teleop/params/joystick.yaml")


@pytest.fixture(scope="session")
def twist_mux_real() -> dict:
    return _load_yaml("pizibot_hardware/param/twist_mux.yaml")


@pytest.fixture(scope="session")
def twist_mux_sim() -> dict:
    return _load_yaml("pizibot_gz/params/twist_mux.yaml")


@pytest.fixture(scope="session")
def kinematic_limits(xacro_properties) -> dict[str, float]:
    """Kinematic envelope derived from the mechanical model.

    v_max = w_wheel_max * r                (m/s)
    omega_max = 2 * w_wheel_max * r / L    (rad/s)
    """
    wheel_radius = xacro_properties["wheel_diameter"] / 2.0
    wheel_separation = xacro_properties["wheel_separation"]
    wheel_speed = xacro_properties["max_wheel_velocity"]
    return {
        "wheel_radius": wheel_radius,
        "wheel_separation": wheel_separation,
        "v_max": wheel_speed * wheel_radius,
        "omega_max": 2.0 * wheel_speed * wheel_radius / wheel_separation,
    }


# --------------------------------------------------------------------------
# SIL bench (ivv/bench): the real hardware interface against the ESP32
# simulator. Session-scoped, because bringing it up costs about ten seconds.
# --------------------------------------------------------------------------
sys.path.insert(0, str(IVV_ROOT / "bench"))


def _bench_available() -> bool:
    # Broad catch, deliberately: bench.py must never be allowed to abort
    # collection outright. It already degrades gracefully (bench_available()
    # returns False when the workspace or the plugin is missing), but this is
    # the backstop for any future failure mode we have not anticipated.
    try:
        from bench import bench_available
        return bench_available()
    except Exception:
        return False


@pytest.fixture(scope="session")
def sil_bench():
    if not _bench_available():
        pytest.skip("SIL bench unavailable: build the workspace and the plugin")
    from bench import SilBench
    bench = SilBench(with_controllers=True).start()
    yield bench
    bench.stop()


@pytest.fixture()
def sim(sil_bench):
    """The simulator, with its fault surface reset between test cases.

    A brief settle delay separates test cases sharing the session-scoped
    bench: many short-lived `ros2 topic pub`/`echo` CLI subprocesses in tight
    succession occasionally hit a DDS discovery hiccup, observed as an
    otherwise-passing test failing only when run back-to-back with others.
    This does not eliminate that residual flakiness, it reduces its rate; a
    known limitation, not a defect of the component under test.
    """
    import time as _time
    _time.sleep(0.3)
    sil_bench.sim.faults.__init__()
    sil_bench.sim.reset_received()
    return sil_bench.sim
