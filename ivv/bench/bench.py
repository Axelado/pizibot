"""SIL bench: the real hardware interface driven against the ESP32 simulator.

Starts a `robot_state_publisher` and a `controller_manager` whose URDF points at
the simulator's pseudo-terminal, so the component under test opens a real serial
device and runs its real lifecycle, with no hardware attached.

Isolation matters here. An early version of this bench reported a successful
exchange that in fact came from a stale process left over from a previous run:
the traffic on the wire looked right and the component under test had never even
loaded. Two rules follow, both enforced below:

  1. Every run gets its own ROS_DOMAIN_ID, so DDS traffic cannot cross runs.
  2. Never conclude from the wire alone. `wait_until_active()` reads the
     component's own log and fails if the expected lifecycle is not observed.
"""

from __future__ import annotations

import random
import re
from contextlib import contextmanager
import signal
import subprocess
import tempfile
import time
from pathlib import Path

from esp32_sim import Esp32Simulator

def _discover_workspace() -> Path | None:
    """Locate the colcon workspace root, or None if it cannot be found.

    `PIZIBOT_WORKSPACE` overrides discovery (set by CI, where the workspace
    is not the developer's local path). Otherwise, walk up from this file
    until a `src/pizibot` directory is found: this file lives at
    `<workspace>/src/pizibot/ivv/bench/bench.py`, five levels down.

    Deliberately never raises. `bench.py` is imported by every IVV test
    session through conftest's `_bench_available()` check, including on hosts
    that never build a colcon workspace at all (the bare-host configuration
    job checks out the repo flat, with no `src/pizibot` prefix). Importing
    this module must stay a graceful "the bench is unavailable here" outcome,
    never a crash: the crash starves `bench_available()` and `pytest.skip()`
    of the chance to run at all, since it happens at import time, one call
    away from either.
    """
    import os as _os
    env_ws = _os.environ.get("PIZIBOT_WORKSPACE")
    if env_ws:
        return Path(env_ws)
    # bench.py lives at <workspace>/src/pizibot/ivv/bench/bench.py
    workspace = Path(__file__).resolve().parents[4]
    if (workspace / "src" / "pizibot").is_dir():
        return workspace
    return None


WORKSPACE = _discover_workspace()
XACRO_MODEL = (
    WORKSPACE / "src/pizibot/pizibot_description/urdf/pizibot.urdf.xacro"
    if WORKSPACE else None
)
RSP_BIN = "/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher"
CM_BIN = "/opt/ros/jazzy/lib/controller_manager/ros2_control_node"
SPAWNER_BIN = "/opt/ros/jazzy/lib/controller_manager/spawner"

_SETUP = (
    f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE}/install/setup.bash"
    if WORKSPACE else None
)


def ros_environment() -> dict[str, str]:
    """Environment after sourcing ROS, so subprocesses need no shell.

    Passing a multi-line URDF through `bash -lc` breaks on quoting; building an
    argv list with an explicit environment avoids the shell entirely.
    """
    raw = subprocess.run(["bash", "-lc", f"{_SETUP} && env -0"],
                         capture_output=True).stdout
    env = {}
    for entry in raw.split(b"\0"):
        if b"=" in entry:
            key, value = entry.split(b"=", 1)
            env[key.decode()] = value.decode(errors="replace")
    return env


class SilBench:
    """One isolated bench run."""

    CONTROLLERS_YAML = """\
controller_manager:
  ros__parameters:
    update_rate: 50
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    diff_drive_controller:
      type: diff_drive_controller/DiffDriveController

diff_drive_controller:
  ros__parameters:
    left_wheel_names: ['left_wheel_joint']
    right_wheel_names: ['right_wheel_joint']
    wheel_separation: 0.26
    wheel_radius: 0.04
    publish_rate: 50.0
    odom_frame_id: odom
    base_frame_id: base_link
    open_loop: false
    enable_odom_tf: false
    cmd_vel_timeout: 0.5
"""

    def __init__(self, with_controllers: bool = False):
        self.sim = Esp32Simulator()
        self.with_controllers = with_controllers
        self._procs: list[subprocess.Popen] = []
        self._tmp = tempfile.TemporaryDirectory(prefix="sil_bench_")
        self._dir = Path(self._tmp.name)
        self.cm_log = self._dir / "controller_manager.log"
        self.env = ros_environment()
        # Rule 1: isolate this run from any other ROS traffic on the machine.
        self.env["ROS_DOMAIN_ID"] = str(random.randint(20, 200))

    # -- lifecycle ----------------------------------------------------------
    def start(self) -> "SilBench":
        self.sim.start()

        urdf = subprocess.run(
            ["xacro", str(XACRO_MODEL), "sim_mode:=false"],
            capture_output=True, text=True, env=self.env, check=True).stdout
        assert "/dev/ttyESP32" in urdf, "serial_port tag missing from the URDF"
        urdf = urdf.replace("/dev/ttyESP32", self.sim.port)

        controllers = self._dir / "controllers.yaml"
        controllers.write_text(self.CONTROLLERS_YAML, encoding="utf-8")

        self._spawn(
            [RSP_BIN, "--ros-args", "-p", f"robot_description:={urdf}"],
            self._dir / "rsp.log")
        self._wait_for_topic("/robot_description")

        self._spawn(
            [CM_BIN, "--ros-args", "--params-file", str(controllers)],
            self.cm_log)
        self.wait_until_active()

        if self.with_controllers:
            for name in ("joint_state_broadcaster", "diff_drive_controller"):
                subprocess.run([SPAWNER_BIN, name], env=self.env,
                               capture_output=True, timeout=40)
        return self

    def stop(self) -> None:
        for proc in reversed(self._procs):
            proc.send_signal(signal.SIGINT)
        for proc in reversed(self._procs):
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.sim.stop()
        self._tmp.cleanup()

    def __enter__(self) -> "SilBench":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    # -- internals ----------------------------------------------------------
    def _spawn(self, argv: list[str], log_path: Path) -> None:
        handle = log_path.open("w")
        self._procs.append(subprocess.Popen(
            argv, stdout=handle, stderr=subprocess.STDOUT, env=self.env))

    def _wait_for_topic(self, topic: str, timeout: float = 25.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            out = subprocess.run(["ros2", "topic", "list"], env=self.env,
                                 capture_output=True, text=True,
                                 timeout=10).stdout
            if topic in out:
                return
            time.sleep(0.3)
        raise TimeoutError(f"{topic} never appeared")

    # -- observation --------------------------------------------------------
    def log_text(self) -> str:
        return self.cm_log.read_text(errors="replace") if self.cm_log.exists() else ""

    def wait_for_log(self, pattern: str, timeout: float = 30.0) -> re.Match | None:
        """Rule 2: conclude from the component's own log, not from the wire."""
        regex = re.compile(pattern)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            match = regex.search(self.log_text())
            if match:
                return match
            time.sleep(0.2)
        return None

    def wait_until_active(self, timeout: float = 30.0) -> None:
        if not self.wait_for_log(r"Hardware activated", timeout):
            raise TimeoutError(
                "the hardware component never reported activation; "
                f"log tail:\n{self.log_text()[-2000:]}")

    def echo_topic(self, topic: str, timeout: float = 12.0,
                   retries: int = 5) -> dict | None:
        """Read one message from a topic and return it as a dict.

        Two quirks of `ros2 topic echo --once`, discovered by running this
        method rather than assumed ahead of time:

        - it always appends a trailing `---` YAML document separator after the
          message, so the output is a one-document *stream*, not a single
          document. `safe_load` rejects it outright; only `safe_load_all`
          parses it correctly.
        - it occasionally interleaves an unrelated DDS discovery diagnostic
          line (observed: a tab-prefixed "total count change:1") ahead of the
          message, which is not valid YAML on its own. This is intermittent
          and one retry reliably clears it, so a bad parse is treated as a
          transient condition rather than a definitive absence of the topic.
        """
        import yaml as _yaml
        deadline = time.monotonic() + timeout
        attempt_timeout = max(1.0, timeout / retries)
        last_error: Exception | None = None

        for _ in range(retries):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                out = subprocess.run(
                    ["ros2", "topic", "echo", "--once", "--full-length", topic],
                    env=self.env, capture_output=True, text=True,
                    timeout=min(attempt_timeout, remaining)).stdout
            except subprocess.TimeoutExpired as exc:
                last_error = exc
                continue
            try:
                docs = [d for d in _yaml.safe_load_all(out) if d is not None]
            except _yaml.YAMLError as exc:
                last_error = exc
                continue
            if docs:
                return docs[0]
        if last_error is not None:
            print(f"[bench] echo_topic({topic!r}) gave up after {retries} "
                 f"attempts: {last_error}")
        return None

    def publish_cmd_vel(self, linear: float, angular: float,
                        duration: float = 1.5) -> None:
        """Publish a TwistStamped on /diff_drive_controller/cmd_vel, blocking.

        Convenience wrapper for scenarios that only care about the effect
        after motion has stopped (see `cmd_vel_publisher` for sampling while
        the command is still active).
        """
        with self.cmd_vel_publisher(linear, angular):
            time.sleep(duration)

    @contextmanager
    def cmd_vel_publisher(self, linear: float, angular: float):
        """Publish continuously until the context exits.

        `diff_drive_controller` applies `cmd_vel_timeout` (0.5 s in the
        deployed configuration): once publishing stops, the commanded
        velocity decays to zero within that window and so does the simulated
        wheel motion. Anything that needs to observe motion *in progress*
        (rather than its aftermath) must sample from inside this context,
        not after it exits.
        """
        msg = (
            "{header: {frame_id: base_link}, "
            f"twist: {{linear: {{x: {linear}}}, angular: {{z: {angular}}}}}}}"
        )
        proc = subprocess.Popen(
            ["ros2", "topic", "pub", "-r", "20",
             "/diff_drive_controller/cmd_vel", "geometry_msgs/msg/TwistStamped",
             msg],
            env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            yield proc
        finally:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()


def bench_available() -> bool:
    """The bench needs a discovered workspace, ROS, and the plugin installed."""
    if WORKSPACE is None:
        return False
    return (Path(RSP_BIN).exists()
            and Path(CM_BIN).exists()
            and (WORKSPACE / "install/pizibot_hw_interface").exists()
            and (WORKSPACE / "install/pizibot_description").exists()
            and bool(subprocess.run(["bash", "-lc", "command -v xacro"],
                                    capture_output=True).stdout))


if __name__ == "__main__":
    with SilBench(with_controllers=True) as bench:
        print(f"bench up on {bench.sim.port}")
        time.sleep(3)
        print("commands received:", len(bench.sim.received.lines))
