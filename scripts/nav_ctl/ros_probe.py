"""Bounded-timeout ROS 2 graph, lifecycle, freshness, and safe-stop probe."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from math import isfinite
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence

from .models import CORE_LIFECYCLE_NODES, EXPECTED_CMD_VEL_PUBLISHER, StopSafetyOutcome


@dataclass
class PublisherEndpoint:
    node_full_name: str
    local_pids: List[int] = field(default_factory=list)


@dataclass
class TopicFreshness:
    topic: str
    discovered: bool
    messages_observed: int
    has_header_stamp: Optional[bool] = None
    latest_age_s: Optional[float] = None
    fresh: bool = False
    freshness_basis: str = "none"  # "header_stamp" | "receipt_only_no_header" | "no_messages"


@dataclass
class RosGraphSnapshot:
    probe_ok: bool
    ros_domain_id: str
    rmw_implementation: str
    lifecycle_states: Dict[str, str] = field(default_factory=dict)
    cmd_vel_publishers: List[PublisherEndpoint] = field(default_factory=list)
    discovered_topics: List[str] = field(default_factory=list)
    topic_freshness: Dict[str, TopicFreshness] = field(default_factory=dict)
    error: Optional[str] = None

    @property
    def all_core_lifecycle_active(self) -> bool:
        return all(self.lifecycle_states.get(n) == "active" for n in CORE_LIFECYCLE_NODES)

    @property
    def cmd_vel_publisher_names(self) -> List[str]:
        return sorted({p.node_full_name for p in self.cmd_vel_publishers})

    @property
    def has_sole_expected_cmd_vel_publisher(self) -> bool:
        return self.cmd_vel_publisher_names == [EXPECTED_CMD_VEL_PUBLISHER]

    @property
    def unknown_cmd_vel_publishers(self) -> List[PublisherEndpoint]:
        return [
            p for p in self.cmd_vel_publishers if p.node_full_name != EXPECTED_CMD_VEL_PUBLISHER
        ]


class RosProbe:
    """Executes bounded ROS 2 graph probes in an isolated helper subprocess so rclpy never hangs CLI."""

    def __init__(
        self,
        project_root: Path,
        ros_domain_id: Optional[str] = None,
        rmw_implementation: Optional[str] = None,
    ) -> None:
        self.project_root = project_root
        self.ros_domain_id = ros_domain_id or os.environ.get("ROS_DOMAIN_ID", "42")
        self.rmw_implementation = rmw_implementation or os.environ.get(
            "RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"
        )

    def _build_ros_env(self) -> Dict[str, str]:
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = str(self.ros_domain_id)
        env["RMW_IMPLEMENTATION"] = str(self.rmw_implementation)
        return env

    def _run_helper(self, payload: Dict[str, Any], timeout_s: float) -> Dict[str, Any]:
        install_setup = self.project_root / "install" / "setup.bash"
        setup_cmd = "source /opt/ros/humble/setup.bash"
        if install_setup.is_file():
            setup_cmd += f" && source {json.dumps(str(install_setup))}"
        py_cmd = (
            f"{setup_cmd} && exec {json.dumps(sys.executable)} -m nav_ctl.ros_probe --worker"
        )
        env = self._build_ros_env()
        scripts_dir = str(self.project_root / "scripts")
        existing_pp = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = f"{scripts_dir}:{existing_pp}" if existing_pp else scripts_dir

        try:
            completed = subprocess.run(
                ["/bin/bash", "-c", py_cmd],
                input=json.dumps(payload),
                capture_output=True,
                text=True,
                timeout=timeout_s,
                env=env,
                check=False,
                close_fds=True,
            )
        except subprocess.TimeoutExpired:
            return {"ok": False, "error": f"ROS 探针超时（>{timeout_s:.1f}s）"}

        if completed.returncode != 0:
            err = (completed.stderr or completed.stdout).strip()
            return {"ok": False, "error": f"ROS 探针异常退出({completed.returncode}): {err[-300:]}"}

        lines = [ln.strip() for ln in completed.stdout.splitlines() if ln.strip()]
        if not lines:
            return {"ok": False, "error": "ROS 探针无输出"}
        try:
            return json.loads(lines[-1])
        except json.JSONDecodeError as exc:
            return {"ok": False, "error": f"ROS 探针 JSON 解析失败: {exc}"}

    def snapshot(
        self,
        sample_topics: Sequence[str] = (),
        sample_window_s: float = 1.2,
        max_fresh_age_s: float = 1.5,
        check_lifecycle: bool = True,
    ) -> RosGraphSnapshot:
        raw = self._run_helper(
            {
                "op": "snapshot",
                "sample_topics": list(sample_topics),
                "sample_window_s": sample_window_s,
                "max_fresh_age_s": max_fresh_age_s,
                "check_lifecycle": check_lifecycle,
            },
            timeout_s=max(6.0, sample_window_s + 5.0),
        )
        if not raw.get("ok"):
            return RosGraphSnapshot(
                probe_ok=False,
                ros_domain_id=self.ros_domain_id,
                rmw_implementation=self.rmw_implementation,
                error=raw.get("error", "unknown probe error"),
            )

        pubs = [PublisherEndpoint(**p) for p in raw.get("cmd_vel_publishers", [])]
        fresh_map = {
            k: TopicFreshness(**v) for k, v in (raw.get("topic_freshness") or {}).items()
        }
        return RosGraphSnapshot(
            probe_ok=True,
            ros_domain_id=self.ros_domain_id,
            rmw_implementation=self.rmw_implementation,
            lifecycle_states=raw.get("lifecycle_states", {}),
            cmd_vel_publishers=pubs,
            discovered_topics=raw.get("discovered_topics", []),
            topic_freshness=fresh_map,
        )

    def cancel_and_observe_zero_cmd_vel(
        self,
        cancel_timeout_s: float = 2.0,
        zero_hold_s: float = 0.5,
        observe_timeout_s: float = 3.0,
    ) -> StopSafetyOutcome:
        """Cancel active Nav2 goals and passively observe /cmd_vel sustained zero (never publishes!)."""
        raw = self._run_helper(
            {
                "op": "cancel_and_observe_zero",
                "cancel_timeout_s": cancel_timeout_s,
                "zero_hold_s": zero_hold_s,
                "observe_timeout_s": observe_timeout_s,
            },
            timeout_s=cancel_timeout_s + observe_timeout_s + 4.0,
        )
        if not raw.get("ok"):
            return StopSafetyOutcome(
                cancel_status="error",
                zero_cmd_observed=False,
                zero_cmd_duration_s=0.0,
                notes=[raw.get("error", "ROS 停止探针执行失败")],
            )
        return StopSafetyOutcome(
            cancel_status=raw["cancel_status"],
            zero_cmd_observed=bool(raw["zero_cmd_observed"]),
            zero_cmd_duration_s=float(raw["zero_cmd_duration_s"]),
            chassis_stop_status=raw.get("chassis_stop_status", "unconfirmed_no_wheel_feedback"),
            notes=list(raw.get("notes", [])),
        )


def _worker_main() -> int:
    payload = json.loads(sys.stdin.read() or "{}")
    op = payload.get("op")
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

    from .system_adapters import CommandRunner, find_local_ros_node_pids

    rclpy.init()
    node = Node(f"mppi_nav_ctl_probe_{os.getpid()}")
    runner = CommandRunner()
    try:
        # Allow DDS discovery to settle briefly
        end_disc = time.monotonic() + 0.45
        while time.monotonic() < end_disc:
            rclpy.spin_once(node, timeout_sec=0.05)

        if op == "snapshot":
            result = _worker_snapshot(
                node,
                runner,
                sample_topics=payload.get("sample_topics") or [],
                sample_window_s=float(payload.get("sample_window_s", 1.2)),
                max_fresh_age_s=float(payload.get("max_fresh_age_s", 1.5)),
                check_lifecycle=bool(payload.get("check_lifecycle", True)),
            )
        elif op == "cancel_and_observe_zero":
            result = _worker_cancel_and_observe_zero(
                node,
                cancel_timeout_s=float(payload.get("cancel_timeout_s", 2.0)),
                zero_hold_s=float(payload.get("zero_hold_s", 0.5)),
                observe_timeout_s=float(payload.get("observe_timeout_s", 3.0)),
            )
        else:
            result = {"ok": False, "error": f"未知探针操作: {op}"}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print(json.dumps(result, ensure_ascii=False))
    return 0


def _worker_snapshot(
    node: Any,
    runner: Any,
    *,
    sample_topics: Sequence[str],
    sample_window_s: float,
    max_fresh_age_s: float,
    check_lifecycle: bool,
) -> Dict[str, Any]:
    import rclpy
    from lifecycle_msgs.srv import GetState
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    from .system_adapters import find_local_ros_node_pids

    topic_types = dict(node.get_topic_names_and_types())
    discovered = sorted(topic_types.keys())

    # 1. Inspect /cmd_vel publishers (strictly read-only!)
    seen_pubs: Dict[str, List[int]] = {}
    for info in node.get_publishers_info_by_topic("/cmd_vel"):
        ns = (info.node_namespace or "").rstrip("/")
        full_name = f"{ns}/{info.node_name}" if ns else f"/{info.node_name}"
        if full_name not in seen_pubs:
            seen_pubs[full_name] = find_local_ros_node_pids(info.node_name, runner)
    cmd_vel_pubs = [
        asdict(PublisherEndpoint(node_full_name=k, local_pids=v))
        for k, v in sorted(seen_pubs.items())
    ]

    # 2. Query lifecycle states asynchronously in parallel
    lifecycle_states: Dict[str, str] = {}
    if check_lifecycle:
        clients = {}
        futures = {}
        for target in CORE_LIFECYCLE_NODES:
            cli = node.create_client(GetState, f"/{target}/get_state")
            clients[target] = cli
        wait_end = time.monotonic() + 0.5
        while time.monotonic() < wait_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(c.service_is_ready() for c in clients.values()):
                break
        for target, cli in clients.items():
            if cli.service_is_ready():
                futures[target] = cli.call_async(GetState.Request())
            else:
                lifecycle_states[target] = "unreachable"
        fut_end = time.monotonic() + 0.8
        while futures and time.monotonic() < fut_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            done_keys = [k for k, f in futures.items() if f.done()]
            for k in done_keys:
                fut = futures.pop(k)
                try:
                    lifecycle_states[k] = fut.result().current_state.label
                except Exception:
                    lifecycle_states[k] = "error"
        for k in futures:
            lifecycle_states[k] = "timeout"

    # 3. Sample requested streams and inspect true header.stamp vs receipt age
    stats: Dict[str, Dict[str, Any]] = {}
    subs = []
    for topic in sample_topics:
        t_types = topic_types.get(topic)
        if not t_types:
            stats[topic] = asdict(
                TopicFreshness(topic=topic, discovered=False, messages_observed=0)
            )
            continue
        try:
            msg_cls = get_message(t_types[0])
        except Exception:
            stats[topic] = asdict(
                TopicFreshness(topic=topic, discovered=True, messages_observed=0)
            )
            continue

        rec = {"count": 0, "has_stamp": None, "latest_age_s": None}

        def _make_cb(record: Dict[str, Any]):
            def _cb(msg: Any) -> None:
                record["count"] += 1
                now_s = node.get_clock().now().nanoseconds / 1e9
                stamp_s = _extract_header_stamp_sec(msg)
                if stamp_s is not None and stamp_s > 0.0:
                    record["has_stamp"] = True
                    record["latest_age_s"] = max(0.0, now_s - stamp_s)
                else:
                    if record["has_stamp"] is None:
                        record["has_stamp"] = False

            return _cb

        # Costmaps use transient_local reliable; sensors use sensor_data QoS.
        if "costmap" in topic or topic == "/map":
            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
        else:
            qos = qos_profile_sensor_data
        subs.append((topic, rec, node.create_subscription(msg_cls, topic, _make_cb(rec), qos)))

    if subs:
        sample_end = time.monotonic() + max(0.3, sample_window_s)
        while time.monotonic() < sample_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    for topic, rec, _sub in subs:
        cnt = rec["count"]
        if cnt == 0:
            tf_obj = TopicFreshness(
                topic=topic,
                discovered=True,
                messages_observed=0,
                fresh=False,
                freshness_basis="no_messages",
            )
        elif rec["has_stamp"]:
            age = rec["latest_age_s"]
            is_fresh = age is not None and age <= max_fresh_age_s
            tf_obj = TopicFreshness(
                topic=topic,
                discovered=True,
                messages_observed=cnt,
                has_header_stamp=True,
                latest_age_s=round(age, 3) if age is not None else None,
                fresh=is_fresh,
                freshness_basis="header_stamp",
            )
        else:
            tf_obj = TopicFreshness(
                topic=topic,
                discovered=True,
                messages_observed=cnt,
                has_header_stamp=False,
                latest_age_s=None,
                fresh=False,
                freshness_basis="receipt_only_no_header",
            )
        stats[topic] = asdict(tf_obj)

    return {
        "ok": True,
        "lifecycle_states": lifecycle_states,
        "cmd_vel_publishers": cmd_vel_pubs,
        "discovered_topics": discovered,
        "topic_freshness": stats,
    }


def _extract_header_stamp_sec(msg: Any) -> Optional[float]:
    header = getattr(msg, "header", None)
    if header is None:
        info = getattr(msg, "info", None)
        header = getattr(info, "header", None) if info is not None else None
    if header is None:
        return None
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None
    sec = getattr(stamp, "sec", 0)
    nanosec = getattr(stamp, "nanosec", 0)
    total = float(sec) + float(nanosec) / 1e9
    return total if total > 0.0 else None


def _worker_cancel_and_observe_zero(
    node: Any,
    *,
    cancel_timeout_s: float,
    zero_hold_s: float,
    observe_timeout_s: float,
) -> Dict[str, Any]:
    import rclpy
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import Twist

    notes: List[str] = []
    # 1. Cancel all goals on navigate_to_pose and follow_path if cancel service exists
    cancel_services = [
        "/navigate_to_pose/_action/cancel_goal",
        "/follow_path/_action/cancel_goal",
    ]
    clients = [node.create_client(CancelGoal, srv) for srv in cancel_services]
    ready_end = time.monotonic() + 0.4
    while time.monotonic() < ready_end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if any(c.service_is_ready() for c in clients):
            break

    futures = []
    for srv_name, cli in zip(cancel_services, clients):
        if cli.service_is_ready():
            req = CancelGoal.Request()  # zero UUID + zero stamp = cancel all active goals
            futures.append((srv_name, cli.call_async(req)))

    cancel_status = "no_active_goal"
    if futures:
        c_end = time.monotonic() + max(0.3, cancel_timeout_s)
        any_accepted = False
        all_done = False
        while time.monotonic() < c_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(f.done() for _, f in futures):
                all_done = True
                break
        for srv_name, fut in futures:
            if fut.done():
                try:
                    resp = fut.result()
                    if getattr(resp, "goals_canceling", None):
                        any_accepted = True
                        notes.append(f"{srv_name}: 已接受取消 {len(resp.goals_canceling)} 个活跃目标")
                except Exception as exc:
                    notes.append(f"{srv_name} 取消调用异常: {exc}")
            else:
                cancel_status = "timeout"
                notes.append(f"{srv_name} 取消响应超时")
        if cancel_status != "timeout":
            cancel_status = "accepted" if any_accepted else ("no_active_goal" if all_done else "timeout")

    # 2. Passively observe /cmd_vel for sustained valid zero velocity (NEVER publish!)
    zero_since: Optional[float] = None
    best_zero_hold = 0.0
    zero_observed = False
    nonzero_seen = False

    def _on_cmd(msg: Twist) -> None:
        nonlocal zero_since, best_zero_hold, zero_observed, nonzero_seen
        now_m = time.monotonic()
        vals = (
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
            msg.angular.z,
        )
        if not all(isfinite(v) for v in vals):
            zero_since = None
            nonzero_seen = True
            return
        if all(abs(v) <= 1e-4 for v in vals):
            if zero_since is None:
                zero_since = now_m
            held = now_m - zero_since
            if held > best_zero_hold:
                best_zero_hold = held
            if held >= zero_hold_s:
                zero_observed = True
        else:
            nonzero_seen = True
            zero_since = None

    _sub = node.create_subscription(Twist, "/cmd_vel", _on_cmd, 10)
    obs_end = time.monotonic() + max(zero_hold_s + 0.3, observe_timeout_s)
    while time.monotonic() < obs_end and not zero_observed:
        rclpy.spin_once(node, timeout_sec=0.05)

    if not zero_observed and nonzero_seen:
        notes.append("观察窗口内 /cmd_vel 仍出现非零或非有限速度指令")
    elif not zero_observed:
        notes.append("观察窗口内未收到足够时长的 /cmd_vel 零速帧")

    return {
        "ok": True,
        "cancel_status": cancel_status,
        "zero_cmd_observed": zero_observed,
        "zero_cmd_duration_s": round(best_zero_hold, 3),
        "chassis_stop_status": "unconfirmed_no_wheel_feedback",
        "notes": notes,
    }


if __name__ == "__main__":
    if "--worker" in sys.argv:
        sys.exit(_worker_main())
