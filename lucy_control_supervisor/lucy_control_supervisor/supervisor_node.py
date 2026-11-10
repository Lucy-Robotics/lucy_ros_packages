# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""Manage RSP + ros2_control_node + spawners; restart on /lucy_control/restart."""

from __future__ import annotations

from collections import deque
import ctypes
from dataclasses import dataclass
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import List

from lucy_control_supervisor.bridges import board_entries
from lucy_control_supervisor.bridges import board_unreachable
from lucy_control_supervisor.bridges import bridge_executable
from lucy_control_supervisor.bridges import BRIDGE_EXECUTABLES
from lucy_control_supervisor.bridges import bridge_processes
from lucy_control_supervisor.bridges import pca_warning
from lucy_control_supervisor.bridges import ros2_control_nodes
from lucy_control_supervisor.controllers_spawn import controllers_to_spawn
from lucy_control_supervisor.controllers_spawn import torque_command_values
from lucy_control_supervisor.controllers_spawn import torque_enable_controllers
from lucy_control_supervisor.controllers_spawn import wait_for_torque_match
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from lucy_control_supervisor.controllers_spawn import controllers_to_spawn
from lucy_control_supervisor.controllers_spawn import torque_command_values
from lucy_control_supervisor.controllers_spawn import torque_enable_controllers
from lucy_control_supervisor.controllers_spawn import wait_for_torque_match
from lucy_control_supervisor.mcu_bridges import board_unreachable
from lucy_control_supervisor.mcu_bridges import mega_bridges
from lucy_control_supervisor.mcu_bridges import pca_warning
from lucy_control_supervisor.mcu_bridges import resolve_bridge_binary
from lucy_control_supervisor.mcu_bridges import ros2_control_nodes

_WINDOWS_EXEC_SUFFIXES = (".exe", ".bat", ".cmd")
_PR_SET_PDEATHSIG = 1


def _die_with_parent() -> None:
    ctypes.CDLL(None).prctl(_PR_SET_PDEATHSIG, signal.SIGTERM)


def _control_ready_file() -> Path:
    """Return where the supervisor records that the control stack is up.

    Lets the launcher's readiness probe be a file read rather than a graph query
    charged a Pixi activation and an rclpy node.
    """
    override = os.environ.get("LUCY_CONTROL_READY_FILE")
    if override:
        return Path(override)
    uid = getattr(os, "getuid", lambda: 0)()
    return Path(tempfile.gettempdir()) / f"lucy_control_ready.{uid}"


def node_argv(package: str, executable: str) -> list[str]:
    """Absolute argv for a node, bypassing the ``ros2 run`` wrapper.

    Signalling that wrapper leaves the node running, so a restart would stack a
    second controller_manager on the orphaned first and both drive the joints.
    """
    from ament_index_python.packages import get_package_prefix

    lib_dir = Path(get_package_prefix(package)) / "lib" / package
    matches = sorted(
        (p for p in lib_dir.glob("*") if p.is_file() and p.stem == executable),
        # Prefer something the OS can exec over a script needing an interpreter.
        key=lambda p: (
            0 if not p.suffix or p.suffix.lower() in _WINDOWS_EXEC_SUFFIXES else 1
        ),
    )
    if not matches:
        raise RuntimeError(f"{package}/{executable} not found in {lib_dir}")
    best = matches[0]
    if os.name == "nt" and best.suffix.lower() not in _WINDOWS_EXEC_SUFFIXES:
        return [sys.executable, str(best)]
    return [str(best)]


@dataclass
class _ManagedProc:
    name: str
    popen: subprocess.Popen
    kind: str
    stopping: bool = False  # set when we ask it to stop, so the exit is expected
    # Temp files the child reads while starting. Removed when it is reaped rather
    # than on a graph condition, which another node can satisfy first.
    cleanup_paths: tuple = ()


@dataclass
class _StackConfig:
    urdf_path: Path
    base_path: Path
    controllers_yaml: Path
    use_gazebo_sim: bool
    use_mock_hardware: bool
    gazebo_only: bool
    ros2_control_file: str


class ControlSupervisorNode(Node):
    RESTART_SERVICE = "/lucy_control/restart"
    GAZEBO_RUNNING_TOPIC = "/lucy/gazebo_running"
    # Latched JSON list of hardware problems the bridges report (e.g. a PCA9685 not answering).
    HARDWARE_WARNINGS_TOPIC = "/lucy/hardware_warnings"
    # Latched JSON {board_id: reason} of the Mega boards their bridge cannot reach.
    UNREACHABLE_BOARDS_TOPIC = "/lucy/unreachable_boards"
    # Latched by lucy_client_registry. Non-empty means Control Robot is ON.
    ACTIVE_CLIENT_TOPIC = "/lucy/active_client"
    # Latched JSON list of joint names the LCP keeps limp while Control Robot is ON.
    DISABLED_JOINTS_TOPIC = "/lucy/disabled_joints"
    TERMINATE_TIMEOUT_S = 10.0
    BRIDGE_DRAIN_S = 0.2
    READY_TIMEOUT_S = 60.0
    CONTROL_READY_FILE = _control_ready_file()
    CHILD_LOG_TAIL = 50
    DISCOVERY_SETTLE_S = 2.0
    CONTROLLER_MANAGER_NODE = "controller_manager"
    SPAWNER_TIMEOUT_S = 60.0
    SPAWNER_PER_CONTROLLER_S = 30.0
    # ForwardCommandController ~/commands is volatile; wait for DDS match after spawn.
    TORQUE_MATCH_TIMEOUT_S = 2.0

    def __init__(self) -> None:
        super().__init__("lucy_control_supervisor")
        self.declare_parameter("urdf_path", "")
        self.declare_parameter("base_path", "")
        self.declare_parameter("controllers_yaml", "")
        self.declare_parameter("use_gazebo_sim", False)
        self.declare_parameter("use_mock_hardware", False)
        self.declare_parameter("gazebo_only", False)
        self.declare_parameter("autostart", True)
        self.declare_parameter("ros2_control_file", "inmoov_ros2_control.xacro")

        self._children: List[_ManagedProc] = []
        self._restart_lock = False
        self._srv = self.create_service(Trigger, self.RESTART_SERVICE, self._on_restart)
        # Latched publisher so any late subscriber (e.g. the LCP after rosbridge reconnects)
        # immediately sees whether Gazebo is part of the current launch.
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._gazebo_running_pub = self.create_publisher(
            Bool, self.GAZEBO_RUNNING_TOPIC, latched_qos
        )
        self._publish_gazebo_running()
        # bridge name -> its current warnings; pump threads write, hence the lock.
        self._hardware_warnings: dict[str, set[str]] = {}
        self._warnings_lock = threading.Lock()
        self._hardware_warnings_pub = self.create_publisher(
            String, self.HARDWARE_WARNINGS_TOPIC, latched_qos
        )
        # bridge name -> board_id, and board_id -> why it is unreachable; same lock.
        self._bridge_boards: dict[str, str] = {}
        self._unreachable: dict[str, str] = {}
        self._unreachable_pub = self.create_publisher(
            String, self.UNREACHABLE_BOARDS_TOPIC, latched_qos
        )
        self._publish_hardware_warnings()
        # name -> (publisher, joint names). Filled after the torque controllers spawn.
        self._torque_pubs: dict[str, tuple] = {}
        self._torque_enabled = False
        self._disabled_joints: frozenset[str] = frozenset()
        self.create_subscription(
            String, self.ACTIVE_CLIENT_TOPIC, self._on_active_client, latched_qos
        )
        self.create_subscription(
            String, self.DISABLED_JOINTS_TOPIC, self._on_disabled_joints, latched_qos
        )
        if self.get_parameter("autostart").value:
            ok, msg = self._restart_stack()
            if not ok:
                self.get_logger().error(msg)

    def _publish_gazebo_running(self) -> None:
        msg = Bool()
        msg.data = bool(self.get_parameter("use_gazebo_sim").value)
        self._gazebo_running_pub.publish(msg)

    def destroy_node(self) -> bool:
        self._terminate_children()
        return super().destroy_node()

    def _cfg(self) -> _StackConfig:
        return _StackConfig(
            urdf_path=Path(self.get_parameter("urdf_path").value).resolve(),
            base_path=Path(self.get_parameter("base_path").value).resolve(),
            controllers_yaml=Path(
                self.get_parameter("controllers_yaml").value
            ).resolve(),
            use_gazebo_sim=bool(self.get_parameter("use_gazebo_sim").value),
            use_mock_hardware=bool(self.get_parameter("use_mock_hardware").value),
            gazebo_only=bool(self.get_parameter("gazebo_only").value),
            ros2_control_file=str(
                self.get_parameter("ros2_control_file").value
                or "inmoov_ros2_control.xacro"
            ).strip(),
        )

    def _xacro_cmd(self, cfg: _StackConfig) -> list[str]:
        tail = [
            str(cfg.urdf_path),
            f"base_path:={cfg.base_path}",
            f"controller_config:={cfg.controllers_yaml}",
            f"use_gazebo_sim:={'true' if cfg.use_gazebo_sim else 'false'}",
            f"use_mock_hardware:={'true' if cfg.use_mock_hardware else 'false'}",
            f"ros2_control_file:={cfg.ros2_control_file}",
        ]
        try:
            return [*node_argv("xacro", "xacro"), *tail]
        except (RuntimeError, KeyError):  # KeyError: package not in the index
            pass
        if shutil.which("xacro"):
            return ["xacro", *tail]
        raise RuntimeError("xacro not found")

    def _expand_robot_description(self, cfg: _StackConfig) -> str:
        cmd = self._xacro_cmd(cfg)
        r = subprocess.run(
            cmd, capture_output=True, text=True, timeout=120, check=False
        )
        if r.returncode != 0:
            raise RuntimeError(f"xacro failed: {r.stderr or r.stdout}")
        return r.stdout

    def _write_ready_marker(self, active: int) -> None:
        cm = next((c for c in self._children if c.kind == "cm"), None)
        if cm is None:
            return
        try:
            self.CONTROL_READY_FILE.write_text(f"{cm.popen.pid} {active}\n")
        except OSError:
            pass

    def _clear_ready_marker(self) -> None:
        try:
            self.CONTROL_READY_FILE.unlink()
        except OSError:
            pass

    def _terminate_children(self) -> None:
        self._clear_ready_marker()
        stack = [c for c in self._children if c.kind != "bridge"]
        bridges = [c for c in self._children if c.kind == "bridge"]
        self._stop_children(stack)
        if bridges:
            time.sleep(self.BRIDGE_DRAIN_S)
            self._stop_children(bridges)
        self._children.clear()

    def _stop_children(self, children: List[_ManagedProc]) -> None:
        for child in reversed(children):
            child.stopping = True
            if child.popen.poll() is None:
                try:
                    child.popen.terminate()
                except OSError:
                    pass
        deadline = time.monotonic() + self.TERMINATE_TIMEOUT_S
        for child in children:
            while child.popen.poll() is None and time.monotonic() < deadline:
                time.sleep(0.1)
        for child in children:
            if child.popen.poll() is None:
                self.get_logger().warning(f"{child.name} ignored terminate; killing")
                try:
                    child.popen.kill()
                except OSError:
                    pass
        for child in children:
            for path in child.cleanup_paths:
                try:
                    os.unlink(path)
                except OSError:
                    pass

    def _foreign_controller_managers(self) -> List[str]:
        """controller_manager nodes running that this supervisor did not start.

        Two of them command the same joints, so the robot follows whichever
        wrote last. Usually a stack left over from an earlier run.
        """
        if any(c.kind == "cm" and c.popen.poll() is None for c in self._children):
            return []
        # Nothing of ours is running, so give discovery a moment to report
        # anyone else's before concluding the graph is clear.
        time.sleep(self.DISCOVERY_SETTLE_S)
        return [
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in self.get_node_names_and_namespaces()
            if name == self.CONTROLLER_MANAGER_NODE
        ]

    def _wait_for(self, predicate, timeout_s: float, poll_s: float = 0.1) -> bool:
        """Poll until `predicate` holds.

        Graph queries go straight to rcl, so this is safe from a service callback.
        """
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if predicate():
                return True
            time.sleep(poll_s)
        return predicate()

    def _service_available(self, service: str) -> bool:
        return any(name == service for name, _ in self.get_service_names_and_types())

    def _start_rsp(self, cfg: _StackConfig, urdf_xml: str) -> None:
        payload = {
            "robot_state_publisher": {
                "ros__parameters": {
                    "robot_description": urdf_xml,
                    "use_sim_time": bool(cfg.use_gazebo_sim),
                }
            }
        }
        with tempfile.NamedTemporaryFile(
            mode="w", suffix=".yaml", delete=False, encoding="utf-8"
        ) as f:
            yaml.safe_dump(payload, f, sort_keys=False)
            params_file = f.name
        cmd = [
            *node_argv("robot_state_publisher", "robot_state_publisher"),
            "--ros-args",
            "--params-file",
            params_file,
        ]
        popen = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=os.environ.copy(),
        )
        self._track("robot_state_publisher", popen, "rsp", cleanup_paths=(params_file,))
        ready = self._wait_for(
            lambda: self.count_publishers("/robot_description") > 0,
            self.READY_TIMEOUT_S,
        )
        if not ready:
            self.get_logger().warning(
                "robot_state_publisher did not publish /robot_description within "
                f"{self.READY_TIMEOUT_S:.0f}s"
            )

    def _track(
        self,
        name: str,
        popen: subprocess.Popen,
        kind: str,
        cleanup_paths: tuple = (),
    ) -> None:
        """Register a child and keep draining its output.

        Unread pipes stall a chatty child once the buffer fills. Lines go to
        debug; the tail is replayed at error level only if the child dies badly.
        """
        child = _ManagedProc(name, popen, kind, cleanup_paths=cleanup_paths)
        self._children.append(child)
        tail: deque = deque(maxlen=self.CHILD_LOG_TAIL)

        def pump() -> None:
            try:
                for line in iter(popen.stdout.readline, b""):
                    text = line.decode("utf-8", "replace").rstrip()
                    if not text:
                        continue
                    tail.append(text)
                    if kind == "bridge":
                        self.get_logger().info(f"[{name}] {text}")
                        self._note_bridge_line(name, text)
                    else:
                        self.get_logger().debug(f"[{name}] {text}")
            except (OSError, ValueError):
                pass
            # poll rather than wait: _terminate_children polls these same handles.
            deadline = time.monotonic() + self.TERMINATE_TIMEOUT_S
            code = popen.poll()
            while code is None and time.monotonic() < deadline:
                time.sleep(0.1)
                code = popen.poll()
            if code and not child.stopping:
                self.get_logger().error(f"{name} exited with code {code}")
                if kind == "bridge":
                    self._set_unreachable(name, f"its mcu_bridge exited (code {code})")
                for text in tail:
                    self.get_logger().error(f"[{name}] {text}")

        threading.Thread(target=pump, name=f"pump-{name}", daemon=True).start()

    def _note_bridge_line(self, bridge: str, text: str) -> None:
        """Keep what a bridge reports (PCA9685 or whole board not answering) on the topics."""
        reason = board_unreachable(text)
        if reason is not None:
            self._set_unreachable(bridge, reason)
            return
        warning = pca_warning(bridge.removeprefix("mcu_bridge_"), text)
        if warning is None:
            return
        message, active = warning
        with self._warnings_lock:
            board = self._hardware_warnings.setdefault(bridge, set())
            (board.add if active else board.discard)(message)
        self._publish_hardware_warnings()

    def _set_unreachable(self, bridge: str, reason: str) -> None:
        with self._warnings_lock:
            board = self._bridge_boards.get(bridge)
            if board is None:
                return
            if reason:
                self._unreachable[board] = reason
            else:
                self._unreachable.pop(board, None)
        self._publish_hardware_warnings()

    def _publish_hardware_warnings(self) -> None:
        with self._warnings_lock:
            warnings = sorted(
                w for board in self._hardware_warnings.values() for w in board
            )
            self._hardware_warnings_pub.publish(String(data=json.dumps(warnings)))
            self._unreachable_pub.publish(String(data=json.dumps(self._unreachable)))

    def _start_cm(self, cfg: _StackConfig) -> None:
        cmd = [
            *node_argv("controller_manager", "ros2_control_node"),
            "--ros-args",
            "--params-file",
            str(cfg.controllers_yaml),
            "-r",
            "~/robot_description:=/robot_description",
        ]
        popen = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=os.environ.copy(),
        )
        self._track("ros2_control_node", popen, "cm")
        # Spawners hold a global lock while waiting for this service, so starting
        # them before it answers costs each one a full 20s lock attempt.
        if self._wait_for(
            lambda: self._service_available("/controller_manager/list_controllers"),
            self.READY_TIMEOUT_S,
        ):
            self._write_ready_marker(0)
        else:
            self.get_logger().warning(
                "controller_manager did not offer list_controllers within "
                f"{self.READY_TIMEOUT_S:.0f}s; spawners may block on the lock"
            )

    def _start_bridges(self, cfg: _StackConfig, urdf_xml: str) -> None:
        """Start the host bridge firmwares picked by ``LUCY_BRIDGE`` (restarted with the stack).

        lucy.launch.py sets ``LUCY_BRIDGE`` in ``mode:=real`` from the ``bridge:`` the robot
        package names in ``config/control.launch.yaml``. ``linux``
        runs one ``lucy_embedded_firmware_linux`` per ros2_control node; ``mcu_bridge`` one
        ``lucy_embedded_firmware_mcu_bridge`` per board (RP2040 or Mega) of the active YAML.

        Being children of this node, they follow every RELOAD: a new serial_id or board
        layout applies on Activate, not only on a full relaunch. Each bridge waits for its
        shared memory and board, and lets go of the port while that board is flashed.
        """
        bridge = os.environ.get("LUCY_BRIDGE", "").strip()
        if not bridge:
            self.get_logger().warning(
                "real hardware without a bridge: LUCY_BRIDGE is unset, so no host firmware "
                "drives the robot. Set bridge: <"
                + "|".join(BRIDGE_EXECUTABLES)
                + "> in the robot package's config/control.launch.yaml"
            )
            return
        config_dir = (
            os.environ.get("LUCY_CONFIG_DIR")
            or cfg.controllers_yaml.parent / "hardware"
        )
        hardware_yaml = Path(config_dir) / "active.yaml"
        try:
            processes = bridge_processes(bridge, hardware_yaml, urdf_xml)
        except ValueError as exc:
            self.get_logger().error(f"LUCY_BRIDGE: {exc}")
            return
        # New bridges report every PCA again; boards gone from the YAML take their warnings along.
        nodes = ros2_control_nodes(urdf_xml)
        boards = {
            f"{bridge}_{node}": board
            for board, node, _, _ in board_entries(hardware_yaml)
            if bridge == "mcu_bridge" and node in nodes
        }
        with self._warnings_lock:
            self._hardware_warnings.clear()
            self._unreachable.clear()
            self._bridge_boards = {
                f"mcu_bridge_{node}": board for board, node, _, _ in bridges
            }
        self._publish_hardware_warnings()
        if not bridges:
            return
        binary = resolve_bridge_binary(cfg.controllers_yaml.parent)
        for _, node_name, serial, pcas in bridges:
            name = f"mcu_bridge_{node_name}"
            if binary is None:
                self._set_unreachable(
                    name,
                    "its mcu_bridge is not built: run `pixi run firmware-build-linux`",
                )
                continue
            if not serial:
                self._set_unreachable(name, "no serial_id set for it")
                continue
            self.get_logger().info(f"starting mcu_bridge {node_name} {serial} {pcas}")
            try:
                popen = subprocess.Popen(
                    [executable, *args],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    env=os.environ.copy(),
                    start_new_session=True,
                    preexec_fn=_die_with_parent if sys.platform == "linux" else None,
                )
            except OSError as e:
                self._set_unreachable(name, f"its mcu_bridge failed to start ({e})")
                continue
            self._track(name, popen, "bridge")

    def _spawn_controllers(self, cfg: _StackConfig) -> None:
        """Load and activate controllers after controller_manager is up.

        Must run on every restart (including pipeline RELOAD): launch-file
        spawners are one-shot and do not re-run when only this node restarts CM.
        """
        names = controllers_to_spawn(
            cfg.controllers_yaml,
            include_torque_enable=not cfg.use_gazebo_sim,
        )
        if not names:
            self.get_logger().warning(
                f"no controllers to spawn in {cfg.controllers_yaml}"
            )
            return
        cmd = [
            *node_argv("controller_manager", "spawner"),
            *names,
            "--switch-timeout",
            "10",
        ]
        self.get_logger().info(f"spawning controllers {' '.join(names)}")
        r = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=self.SPAWNER_TIMEOUT_S
            + self.SPAWNER_PER_CONTROLLER_S * (len(names) - 1),
            check=False,
            env=os.environ.copy(),
        )
        if r.returncode != 0:
            detail = (r.stderr or r.stdout or "").strip()
            raise RuntimeError(
                f"spawner for {' '.join(names)} failed (exit {r.returncode})"
                + (f": {detail}" if detail else "")
            )
        self._write_ready_marker(len(names))
        self._bind_torque_controllers(cfg)
        self._publish_torque_after_match()

    def _on_active_client(self, msg: String) -> None:
        """Control Robot ON when the latched client id is non-empty."""
        self._torque_enabled = bool(msg.data)
        self._publish_torque_commands()

    def _on_disabled_joints(self, msg: String) -> None:
        """Keep the listed joints limp (torque 0) even with Control Robot ON."""
        try:
            names = json.loads(msg.data or "[]")
        except ValueError:
            self.get_logger().warning(
                f"ignoring malformed {self.DISABLED_JOINTS_TOPIC}: {msg.data!r}"
            )
            return
        if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
            self.get_logger().warning(
                f"{self.DISABLED_JOINTS_TOPIC} must be a JSON list of joint names"
            )
            return
        self._disabled_joints = frozenset(names)
        self._publish_torque_commands()

    def _bind_torque_controllers(self, cfg: _StackConfig) -> None:
        """Create a commands publisher for each torque_enable forward controller."""
        if cfg.use_gazebo_sim:
            return
        for name, joints in torque_enable_controllers(cfg.controllers_yaml):
            pub, _old = self._torque_pubs.get(name, (None, None))
            if pub is None:
                pub = self.create_publisher(Float64MultiArray, f"/{name}/commands", 10)
            self._torque_pubs[name] = (pub, joints)

    def _publish_torque_after_match(self) -> None:
        """Publish stored Control Robot flag once torque command topics are matched."""
        if not self._torque_pubs:
            return
        matched = wait_for_torque_match(
            self._torque_pubs,
            self._wait_for,
            self.TORQUE_MATCH_TIMEOUT_S,
        )
        if not matched:
            self.get_logger().warning(
                "torque_enable command publishers unmatched after "
                f"{self.TORQUE_MATCH_TIMEOUT_S:.0f}s; publishing anyway"
            )
        self._publish_torque_commands()

    def _publish_torque_commands(self) -> None:
        """Write 1.0 or 0.0 on every joint of each torque_enable controller."""
        for pub, joints in self._torque_pubs.values():
            msg = Float64MultiArray()
            msg.data = torque_command_values(
                self._torque_enabled, joints, self._disabled_joints
            )
            pub.publish(msg)

    def _restart_stack(self) -> tuple[bool, str]:
        if self._restart_lock:
            return False, "restart already in progress"
        self._restart_lock = True
        try:
            cfg = self._cfg()
            # config_pipeline_node generates the ros2_control xacro, so these can
            # legitimately not exist yet; waiting replaces a guessed launch delay.
            inputs = (cfg.urdf_path, cfg.base_path, cfg.controllers_yaml)
            self._wait_for(
                lambda: all(p.exists() for p in inputs), self.READY_TIMEOUT_S
            )
            for p in inputs:
                if not p.exists():
                    return False, f"missing path: {p}"

            if not cfg.use_gazebo_sim and not cfg.gazebo_only:
                foreign = self._foreign_controller_managers()
                if foreign:
                    return False, (
                        f"controller_manager already running ({', '.join(foreign)}) "
                        "and not owned by this supervisor. Two of them drive the "
                        "same joints, so refusing to start a second. Stop the "
                        "other Lucy stack, then retry."
                    )

            self._terminate_children()
            urdf_xml = self._expand_robot_description(cfg)

            if not cfg.gazebo_only:
                self._start_rsp(cfg, urdf_xml)
                if not cfg.use_gazebo_sim:
                    self._start_cm(cfg)
                    if not cfg.use_mock_hardware:
                        self._start_bridges(cfg, urdf_xml)
                    self._spawn_controllers(cfg)

            note = ""
            if cfg.use_gazebo_sim:
                note = (
                    " Gazebo: if URDF hardware topology changed, restart Gazebo "
                    "(gz_ros2_control loads URDF at spawn)."
                )
            return True, f"control stack restarted.{note}"
        except Exception as e:
            return False, str(e)
        finally:
            self._restart_lock = False

    def _on_restart(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        ok, msg = self._restart_stack()
        response.success = ok
        response.message = msg
        if not ok:
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)
        return response


def main() -> None:
    rclpy.init()
    node = ControlSupervisorNode()
    try:
        rclpy.spin(node)
    finally:
        # The children go with this process, so the marker must not outlive it.
        node._terminate_children()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
