"""Bounded-timeout ROS 2 graph, endpoint GID, lifecycle, freshness, and safe-stop probe."""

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
    endpoint_gid: str = ""
    local_pids: List[int] = field(default_factory=list)

    @property
    def is_name_unresolved(self) -> bool:
        """True while DDS graph has discovered the endpoint GID before participant name metadata settles."""
        return (
            "_NODE_NAME_UNKNOWN_" in self.node_full_name
            or "_NODE_NAMESPACE_UNKNOWN_" in self.node_full_name
        )


@dataclass
class TopicFreshness:
    topic: str
    discovered: bool
    messages_observed: int
    has_header_stamp: Optional[bool] = None
    latest_age_s: Optional[float] = None
    future_stamp_detected: bool = False
    fresh: bool = False
    freshness_basis: str = "none"  # "header_stamp" | "future_header_stamp" | "receipt_only_no_header" | "no_messages"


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
    def cmd_vel_endpoint_count(self) -> int:
        return len(self.cmd_vel_publishers)

    @property
    def has_sole_expected_cmd_vel_publisher(self) -> bool:
        """Strictly requires EXACTLY ONE publisher endpoint (by GID/instance), named /keep_alive_zero."""
        return (
            len(self.cmd_vel_publishers) == 1
            and self.cmd_vel_publishers[0].node_full_name == EXPECTED_CMD_VEL_PUBLISHER
        )

    @property
    def duplicate_expected_cmd_vel_publishers(self) -> bool:
        matching = [
            p for p in self.cmd_vel_publishers if p.node_full_name == EXPECTED_CMD_VEL_PUBLISHER
        ]
        return len(matching) > 1

    @property
    def unknown_cmd_vel_publishers(self) -> List[PublisherEndpoint]:
        """Confirmed foreign publishers (excludes transient DDS-unresolved metadata names)."""
        return [
            p
            for p in self.cmd_vel_publishers
            if p.node_full_name != EXPECTED_CMD_VEL_PUBLISHER and not p.is_name_unresolved
        ]

    @property
    def unresolved_cmd_vel_publishers(self) -> List[PublisherEndpoint]:
        """Endpoints whose DDS GID is discovered but node name/namespace is not yet resolved."""
        return [p for p in self.cmd_vel_publishers if p.is_name_unresolved]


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
        topic_age_limits: Optional[Dict[str, float]] = None,
        sample_window_s: float = 1.2,
        default_max_fresh_age_s: float = 1.0,
        check_lifecycle: bool = True,
    ) -> RosGraphSnapshot:
        raw = self._run_helper(
            {
                "op": "snapshot",
                "sample_topics": list(sample_topics),
                "topic_age_limits": dict(topic_age_limits or {}),
                "sample_window_s": sample_window_s,
                "default_max_fresh_age_s": default_max_fresh_age_s,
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

    def cancel_deactivate_and_observe_zero_cmd_vel(
        self,
        *,
        expect_nav_services: bool = True,
        deactivate_lifecycle: bool = True,
        cancel_timeout_s: float = 2.0,
        zero_hold_s: float = 0.5,
        max_frame_gap_s: float = 0.25,
        observe_timeout_s: float = 3.0,
    ) -> StopSafetyOutcome:
        """Cancel goals, deactivate bt_navigator/controller_server to block new RViz goals, and verify continuous zero /cmd_vel."""
        raw = self._run_helper(
            {
                "op": "cancel_and_observe_zero",
                "expect_nav_services": expect_nav_services,
                "deactivate_lifecycle": deactivate_lifecycle,
                "cancel_timeout_s": cancel_timeout_s,
                "zero_hold_s": zero_hold_s,
                "max_frame_gap_s": max_frame_gap_s,
                "observe_timeout_s": observe_timeout_s,
            },
            timeout_s=cancel_timeout_s + observe_timeout_s + 5.0,
        )
        if not raw.get("ok"):
            return StopSafetyOutcome(
                deactivate_status="error",
                cancel_status="error",
                zero_cmd_observed=False,
                zero_cmd_duration_s=0.0,
                sole_publisher_verified=False,
                notes=[raw.get("error", "ROS 停止探针执行失败")],
            )
        return StopSafetyOutcome(
            deactivate_status=raw.get("deactivate_status", "skipped"),
            cancel_status=raw["cancel_status"],
            zero_cmd_observed=bool(raw["zero_cmd_observed"]),
            zero_cmd_duration_s=float(raw["zero_cmd_duration_s"]),
            sole_publisher_verified=bool(raw.get("sole_publisher_verified", False)),
            chassis_stop_status=raw.get("chassis_stop_status", "unconfirmed_no_wheel_feedback"),
            notes=list(raw.get("notes", [])),
        )


def _worker_main() -> int:
    payload = json.loads(sys.stdin.read() or "{}")
    op = payload.get("op")
    import rclpy
    from rclpy.node import Node

    from .system_adapters import CommandRunner

    rclpy.init()
    node = Node(f"mppi_nav_ctl_probe_{os.getpid()}")
    runner = CommandRunner()
    try:
        end_disc = time.monotonic() + 0.45
        while time.monotonic() < end_disc:
            rclpy.spin_once(node, timeout_sec=0.05)

        if op == "snapshot":
            result = _worker_snapshot(
                node,
                runner,
                sample_topics=payload.get("sample_topics") or [],
                topic_age_limits=payload.get("topic_age_limits") or {},
                sample_window_s=float(payload.get("sample_window_s", 1.2)),
                default_max_fresh_age_s=float(payload.get("default_max_fresh_age_s", 1.0)),
                check_lifecycle=bool(payload.get("check_lifecycle", True)),
            )
        elif op == "cancel_and_observe_zero":
            result = _worker_cancel_and_observe_zero(
                node,
                expect_nav_services=bool(payload.get("expect_nav_services", True)),
                deactivate_lifecycle=bool(payload.get("deactivate_lifecycle", True)),
                cancel_timeout_s=float(payload.get("cancel_timeout_s", 2.0)),
                zero_hold_s=float(payload.get("zero_hold_s", 0.5)),
                max_frame_gap_s=float(payload.get("max_frame_gap_s", 0.25)),
                observe_timeout_s=float(payload.get("observe_timeout_s", 3.0)),
            )
        else:
            result = {"ok": False, "error": f"未知探针操作: {op}"}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print(json.dumps(result, ensure_ascii=False))
    return 0


def _collect_cmd_vel_endpoints(node: Any, runner: Any) -> List[Dict[str, Any]]:
    """Preserve EVERY publisher endpoint by its unique DDS GID (never collapse duplicate same-name nodes!)."""
    from .system_adapters import find_local_ros_node_pids

    pid_cache: Dict[str, List[int]] = {}
    endpoints: List[PublisherEndpoint] = []
    for idx, info in enumerate(node.get_publishers_info_by_topic("/cmd_vel")):
        ns = (info.node_namespace or "").rstrip("/")
        full_name = f"{ns}/{info.node_name}" if ns else f"/{info.node_name}"
        raw_gid = getattr(info, "endpoint_gid", None)
        gid_hex = bytes(raw_gid).hex() if raw_gid is not None else f"idx_{idx}"
        if info.node_name not in pid_cache:
            pid_cache[info.node_name] = find_local_ros_node_pids(info.node_name, runner)
        endpoints.append(
            PublisherEndpoint(
                node_full_name=full_name,
                endpoint_gid=gid_hex,
                local_pids=pid_cache[info.node_name],
            )
        )
    endpoints.sort(key=lambda e: (e.node_full_name, e.endpoint_gid))
    return [asdict(e) for e in endpoints]


def _worker_snapshot(
    node: Any,
    runner: Any,
    *,
    sample_topics: Sequence[str],
    topic_age_limits: Dict[str, float],
    sample_window_s: float,
    default_max_fresh_age_s: float,
    check_lifecycle: bool,
) -> Dict[str, Any]:
    import rclpy
    from lifecycle_msgs.srv import GetState
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    topic_types = dict(node.get_topic_names_and_types())
    discovered = sorted(topic_types.keys())

    # 1. Inspect /cmd_vel endpoints preserving GIDs; if DDS participant metadata is still settling
    #    (_NODE_NAME_UNKNOWN_), spin boundedly (up to 1.0s) until names resolve before reporting.
    cmd_vel_pubs = _collect_cmd_vel_endpoints(node, runner)
    if any(
        "_NODE_NAME_UNKNOWN_" in p["node_full_name"]
        or "_NODE_NAMESPACE_UNKNOWN_" in p["node_full_name"]
        for p in cmd_vel_pubs
    ):
        settle_end = time.monotonic() + 1.0
        while time.monotonic() < settle_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            cmd_vel_pubs = _collect_cmd_vel_endpoints(node, runner)
            if not any(
                "_NODE_NAME_UNKNOWN_" in p["node_full_name"]
                or "_NODE_NAMESPACE_UNKNOWN_" in p["node_full_name"]
                for p in cmd_vel_pubs
            ):
                break

    # 2. Query lifecycle states asynchronously in parallel
    lifecycle_states: Dict[str, str] = {}
    if check_lifecycle:
        clients = {
            target: node.create_client(GetState, f"/{target}/get_state")
            for target in CORE_LIFECYCLE_NODES
        }
        wait_end = time.monotonic() + 0.5
        while time.monotonic() < wait_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(c.service_is_ready() for c in clients.values()):
                break
        futures = {}
        for target, cli in clients.items():
            if cli.service_is_ready():
                futures[target] = cli.call_async(GetState.Request())
            else:
                lifecycle_states[target] = "unreachable"
        fut_end = time.monotonic() + 0.8
        while futures and time.monotonic() < fut_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            for k in [k for k, f in futures.items() if f.done()]:
                fut = futures.pop(k)
                try:
                    lifecycle_states[k] = fut.result().current_state.label
                except Exception:
                    lifecycle_states[k] = "error"
        for k in futures:
            lifecycle_states[k] = "timeout"

    # 3. Sample requested streams and inspect true header.stamp (rejecting future timestamps!)
    stats: Dict[str, Dict[str, Any]] = {}
    subs = []
    max_future_skew_s = 0.10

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

        rec = {"count": 0, "has_stamp": None, "latest_age_s": None, "future_stamp": False}

        def _make_cb(record: Dict[str, Any]):
            def _cb(msg: Any) -> None:
                record["count"] += 1
                now_s = node.get_clock().now().nanoseconds / 1e9
                stamp_s = _extract_header_stamp_sec(msg)
                if stamp_s is not None and stamp_s > 0.0:
                    record["has_stamp"] = True
                    raw_age = now_s - stamp_s
                    record["latest_age_s"] = raw_age
                    if raw_age < -max_future_skew_s:
                        record["future_stamp"] = True
                else:
                    if record["has_stamp"] is None:
                        record["has_stamp"] = False

            return _cb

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
        limit_s = float(topic_age_limits.get(topic, default_max_fresh_age_s))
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
            if rec["future_stamp"] or (age is not None and age < -max_future_skew_s):
                tf_obj = TopicFreshness(
                    topic=topic,
                    discovered=True,
                    messages_observed=cnt,
                    has_header_stamp=True,
                    latest_age_s=round(age, 3) if age is not None else None,
                    future_stamp_detected=True,
                    fresh=False,
                    freshness_basis="future_header_stamp",
                )
            else:
                clamped_age = max(0.0, age) if age is not None else None
                is_fresh = clamped_age is not None and clamped_age <= limit_s
                tf_obj = TopicFreshness(
                    topic=topic,
                    discovered=True,
                    messages_observed=cnt,
                    has_header_stamp=True,
                    latest_age_s=round(clamped_age, 3) if clamped_age is not None else None,
                    future_stamp_detected=False,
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
    expect_nav_services: bool,
    deactivate_lifecycle: bool,
    cancel_timeout_s: float,
    zero_hold_s: float,
    max_frame_gap_s: float,
    observe_timeout_s: float,
) -> Dict[str, Any]:
    import rclpy
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState, GetState

    notes: List[str] = []

    # 1. Cancel active goals on navigate_to_pose and follow_path (distinguishing service_missing / rejected / error!)
    cancel_services = [
        "/navigate_to_pose/_action/cancel_goal",
        "/follow_path/_action/cancel_goal",
    ]
    clients = [node.create_client(CancelGoal, srv) for srv in cancel_services]
    # Bounded discovery settle so Fast DDS / CycloneDDS finishes resolving action services AND /cmd_vel endpoint names
    ready_end = time.monotonic() + (1.2 if expect_nav_services else 0.7)
    while time.monotonic() < ready_end:
        rclpy.spin_once(node, timeout_sec=0.05)
        svcs_ok = (not expect_nav_services) or all(c.service_is_ready() for c in clients)
        pub_infos = node.get_publishers_info_by_topic("/cmd_vel")
        names_settled = not any(
            "_NODE_NAME_UNKNOWN_" in (i.node_name or "")
            or "_NODE_NAMESPACE_UNKNOWN_" in (i.node_namespace or "")
            for i in pub_infos
        )
        if svcs_ok and names_settled:
            break

    futures = []
    for srv_name, cli in zip(cancel_services, clients):
        if cli.service_is_ready():
            futures.append((srv_name, cli.call_async(CancelGoal.Request())))

    if not futures:
        if expect_nav_services:
            cancel_status = "service_missing"
            notes.append("未发现 /navigate_to_pose 或 /follow_path 取消服务")
        else:
            cancel_status = "skipped"
    else:
        c_end = time.monotonic() + max(0.3, cancel_timeout_s)
        while time.monotonic() < c_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(f.done() for _, f in futures):
                break

        any_timeout = False
        any_error = False
        any_rejected = False
        any_accepted = False
        for srv_name, fut in futures:
            if not fut.done():
                any_timeout = True
                notes.append(f"{srv_name}: 取消请求超时")
                continue
            try:
                resp = fut.result()
                rc = getattr(resp, "return_code", CancelGoal.Response.ERROR_NONE)
                canceling = getattr(resp, "goals_canceling", []) or []
                if rc == CancelGoal.Response.ERROR_REJECTED:
                    any_rejected = True
                    notes.append(f"{srv_name}: 拒绝取消活跃目标 (ERROR_REJECTED)")
                elif canceling:
                    any_accepted = True
                    notes.append(f"{srv_name}: 已接受取消 {len(canceling)} 个活跃目标")
            except Exception as exc:
                any_error = True
                notes.append(f"{srv_name}: 取消服务调用异常 ({exc})")

        if any_timeout:
            cancel_status = "timeout"
        elif any_error:
            cancel_status = "error"
        elif any_rejected:
            cancel_status = "rejected"
        elif any_accepted:
            cancel_status = "accepted"
        else:
            cancel_status = "no_active_goal"

    # 2. Check GetState per target, deactivate ONLY active nodes, and re-verify against autostart races!
    deactivate_status = "skipped"
    if deactivate_lifecycle:
        deact_targets = ("bt_navigator", "controller_server")
        stable_inactive_labels = {"unconfigured", "inactive", "finalized"}
        transitional_labels = {
            "configuring",
            "activating",
            "deactivating",
            "cleaningup",
            "shuttingdown",
        }
        get_clients = {
            t: node.create_client(GetState, f"/{t}/get_state") for t in deact_targets
        }
        chg_clients = {
            t: node.create_client(ChangeState, f"/{t}/change_state") for t in deact_targets
        }

        def _query_states(wait_s: float = 0.35) -> Dict[str, str]:
            w_end = time.monotonic() + wait_s
            while time.monotonic() < w_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                if all(c.service_is_ready() for c in get_clients.values()):
                    break
            futs = {}
            out: Dict[str, str] = {}
            for t, cli in get_clients.items():
                if cli.service_is_ready():
                    futs[t] = cli.call_async(GetState.Request())
                else:
                    out[t] = "unreachable"
            f_end = time.monotonic() + 0.55
            while futs and time.monotonic() < f_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                for t in [k for k, f in futs.items() if f.done()]:
                    fut = futs.pop(t)
                    try:
                        out[t] = str(fut.result().current_state.label)
                    except Exception:
                        out[t] = "error"
            for t in futs:
                out[t] = "timeout"
            return out

        def _request_deactivate(targets_to_deact: List[str]) -> Dict[str, bool]:
            w_end = time.monotonic() + 0.30
            while time.monotonic() < w_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                if all(chg_clients[t].service_is_ready() for t in targets_to_deact):
                    break
            futs = {}
            res_map: Dict[str, bool] = {}
            for t in targets_to_deact:
                cli = chg_clients[t]
                if cli.service_is_ready():
                    req = ChangeState.Request()
                    req.transition.id = Transition.TRANSITION_DEACTIVATE
                    futs[t] = cli.call_async(req)
                else:
                    res_map[t] = False
            f_end = time.monotonic() + 0.90
            while futs and time.monotonic() < f_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                for t in [k for k, f in futs.items() if f.done()]:
                    fut = futs.pop(t)
                    try:
                        res_map[t] = bool(fut.result().success)
                    except Exception:
                        res_map[t] = False
            for t in futs:
                res_map[t] = False
            return res_map

        # Bounded settle & double-check window (catches autostart transitioning inactive -> active!)
        node_outcome: Dict[str, str] = {t: "pending" for t in deact_targets}
        first_inactive_seen: Dict[str, Optional[float]] = {t: None for t in deact_targets}
        deact_succeeded_once: Dict[str, bool] = {t: False for t in deact_targets}
        last_observed_state: Dict[str, str] = {t: "unknown" for t in deact_targets}

        recheck_hold_s = 0.35
        loop_deadline = time.monotonic() + 2.6
        while time.monotonic() < loop_deadline:
            states = _query_states(wait_s=0.25)
            now_m = time.monotonic()
            to_deactivate: List[str] = []

            for t in deact_targets:
                st = states.get(t, "unreachable")
                last_observed_state[t] = st
                if st == "active":
                    first_inactive_seen[t] = None
                    node_outcome[t] = "active_needs_deactivate"
                    to_deactivate.append(t)
                elif st in transitional_labels:
                    # Node is mid-transition (e.g. configuring/activating via autostart): never declare safe yet!
                    first_inactive_seen[t] = None
                    node_outcome[t] = f"transitional:{st}"
                elif st in stable_inactive_labels:
                    if first_inactive_seen[t] is None:
                        first_inactive_seen[t] = now_m
                    if (now_m - first_inactive_seen[t]) >= recheck_hold_s:
                        node_outcome[t] = (
                            "deactivated" if deact_succeeded_once[t] else "already_inactive"
                        )
                else:
                    first_inactive_seen[t] = None
                    node_outcome[t] = st  # unreachable | timeout | error

            if to_deactivate:
                res_deact = _request_deactivate(to_deactivate)
                for t, ok_d in res_deact.items():
                    if ok_d:
                        deact_succeeded_once[t] = True
                time.sleep(0.15)
                continue

            if all(node_outcome[t] in ("deactivated", "already_inactive") for t in deact_targets):
                break
            time.sleep(0.15)

        safe_targets = [
            t for t in deact_targets if node_outcome[t] in ("deactivated", "already_inactive")
        ]
        state_summary = ", ".join(
            f"{t}={node_outcome[t]}({last_observed_state[t]})" for t in deact_targets
        )
        if len(safe_targets) == len(deact_targets):
            if any(node_outcome[t] == "deactivated" for t in deact_targets):
                deactivate_status = "deactivated"
                notes.append(f"已核实停用生命周期入口（阻断新目标注入）：{state_summary}")
            else:
                deactivate_status = "already_inactive"
                notes.append(f"生命周期节点已复核稳定处于非激活态：{state_summary}")
        elif safe_targets:
            deactivate_status = "partial"
            notes.append(f"生命周期入口仅部分停用：{state_summary}")
        else:
            deactivate_status = "error"
            notes.append(f"生命周期入口未能确认停用：{state_summary}")

    # 3. Passively observe /cmd_vel for continuous zero velocity with bounded inter-frame gap & sole publisher!
    zero_streak_start: Optional[float] = None
    last_zero_frame_t: Optional[float] = None
    zero_frame_count = 0
    best_zero_hold = 0.0
    zero_observed = False
    nonzero_seen = False
    sole_pub_all_ticks = True

    def _check_sole_pub() -> bool:
        infos = node.get_publishers_info_by_topic("/cmd_vel")
        if len(infos) != 1:
            return False
        ns = (infos[0].node_namespace or "").rstrip("/")
        fn = f"{ns}/{infos[0].node_name}" if ns else f"/{infos[0].node_name}"
        return fn == EXPECTED_CMD_VEL_PUBLISHER

    def _on_cmd(msg: Twist) -> None:
        nonlocal zero_streak_start, last_zero_frame_t, zero_frame_count, best_zero_hold, zero_observed, nonzero_seen, sole_pub_all_ticks
        now_m = time.monotonic()
        if not _check_sole_pub():
            sole_pub_all_ticks = False
            zero_streak_start = None
            last_zero_frame_t = None
            zero_frame_count = 0
            return

        vals = (
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
            msg.angular.z,
        )
        if not all(isfinite(v) for v in vals) or not all(abs(v) <= 1e-4 for v in vals):
            nonzero_seen = True
            zero_streak_start = None
            last_zero_frame_t = None
            zero_frame_count = 0
            return

        # Enforce maximum inter-frame gap so sparse/dead stream cannot fake continuous zero!
        if last_zero_frame_t is not None and (now_m - last_zero_frame_t) > max_frame_gap_s:
            zero_streak_start = now_m
            zero_frame_count = 1
        else:
            if zero_streak_start is None:
                zero_streak_start = now_m
                zero_frame_count = 1
            else:
                zero_frame_count += 1
        last_zero_frame_t = now_m
        held = now_m - zero_streak_start
        if held > best_zero_hold:
            best_zero_hold = held
        if held >= zero_hold_s and zero_frame_count >= 3:
            zero_observed = True

    _sub = node.create_subscription(Twist, "/cmd_vel", _on_cmd, 10)
    obs_end = time.monotonic() + max(zero_hold_s + 0.35, observe_timeout_s)
    while time.monotonic() < obs_end and not zero_observed:
        rclpy.spin_once(node, timeout_sec=0.05)
        if last_zero_frame_t is not None and (time.monotonic() - last_zero_frame_t) > max_frame_gap_s:
            zero_streak_start = None
            last_zero_frame_t = None
            zero_frame_count = 0

    sole_verified = sole_pub_all_ticks and _check_sole_pub()
    if not sole_verified:
        zero_observed = False
        notes.append("观察窗口内 /cmd_vel 发布者不唯一或非 /keep_alive_zero")
    elif not zero_observed and nonzero_seen:
        notes.append("观察窗口内 /cmd_vel 仍出现非零或非有限速度指令")
    elif not zero_observed:
        notes.append("观察窗口内未收到连续无断档的 /cmd_vel 零速流")

    return {
        "ok": True,
        "deactivate_status": deactivate_status,
        "cancel_status": cancel_status,
        "zero_cmd_observed": zero_observed,
        "zero_cmd_duration_s": round(best_zero_hold, 3),
        "sole_publisher_verified": sole_verified,
        "chassis_stop_status": "unconfirmed_no_wheel_feedback",
        "notes": notes,
    }


if __name__ == "__main__":
    if "--worker" in sys.argv:
        sys.exit(_worker_main())
