#!/usr/bin/env python3
"""Comprehensive unit and isolated-domain tests for modular nav_ctl (Option B v2)."""

from __future__ import annotations

from dataclasses import asdict
import fcntl
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence
import unittest
from unittest.mock import patch

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "scripts"))

from nav_ctl.bag_recorder import BagRecorderManager  # noqa: E402
from nav_ctl.bag_verifier import BagVerifier, format_report_text  # noqa: E402
from nav_ctl.models import (  # noqa: E402
    CORE_LIFECYCLE_NODES,
    OwnedResources,
    RecorderLease,
    RuntimeState,
    StopSafetyOutcome,
)
from nav_ctl.ros_network import RosNetwork  # noqa: E402
from nav_ctl.ros_probe import (  # noqa: E402
    PublisherEndpoint,
    RosGraphSnapshot,
    RosProbe,
    TopicFreshness,
)
from nav_ctl.stack_manager import StackManager  # noqa: E402
from nav_ctl.state_lock import StateStore  # noqa: E402
from nav_ctl.system_adapters import CmdResult, CommandRunner  # noqa: E402


class FakeSystemRunner(CommandRunner):
    """Thread-safe in-memory simulation of tmux, docker, LIVO scripts, barriers, and faults."""

    def __init__(
        self,
        *,
        fail_docker_start: bool = False,
        fail_docker_stop: bool = False,
        tmux_probe_error: bool = False,
        docker_probe_error: bool = False,
        fail_spawn_detached: bool = False,
    ) -> None:
        self._lock = threading.Lock()
        self.tmux_sessions: Dict[str, str] = {}  # session_name -> token
        self.docker_running: Dict[str, str] = {}  # container_name -> token
        self._tok_seq = 0
        self.fail_docker_start = fail_docker_start
        self.fail_docker_stop = fail_docker_stop
        self.tmux_probe_error = tmux_probe_error
        self.docker_probe_error = docker_probe_error
        self.fail_spawn_detached = fail_spawn_detached
        self.pane_pids: Dict[str, List[int]] = {}
        self.on_nav_start_hook: Optional[Callable[[], None]] = None
        self.on_recorder_new_session_hook: Optional[Callable[[], None]] = None
        self.on_send_keys_hook: Optional[Callable[[str], None]] = None
        self.ignore_recorder_sigint: bool = False
        self.detached_calls: List[List[str]] = []
        self.commands: List[List[str]] = []

    def _next_token(self, prefix: str) -> str:
        with self._lock:
            self._tok_seq += 1
            return f"{prefix}{self._tok_seq}:17000000{self._tok_seq:02d}"

    def add_tmux_session(self, name: str, token: Optional[str] = None, pid: int = 1234) -> str:
        tok = token or self._next_token("$")
        with self._lock:
            self.tmux_sessions[name] = tok
            self.pane_pids[name] = [pid]
        return tok

    def add_docker_container(self, name: str, token: Optional[str] = None) -> str:
        tok = token or self._next_token("cid")
        with self._lock:
            self.docker_running[name] = tok
        return tok

    def _find_tmux_by_target(self, target: str) -> Optional[str]:
        """Resolve either '=name', 'name', or immutable '$id' to session name."""
        clean = target.lstrip("=")
        if clean in self.tmux_sessions:
            return clean
        for sname, tok in self.tmux_sessions.items():
            sid = tok.split(":", 1)[0]
            if sid == clean or tok == clean:
                return sname
        return None

    def _find_docker_by_target(self, target: str) -> Optional[str]:
        """Resolve either container name or immutable container ID ('cid1') to container name."""
        if target in self.docker_running:
            return target
        for cname, tok in self.docker_running.items():
            cid = tok.split(":", 1)[0]
            if cid == target or tok == target:
                return cname
        return None

    def run(
        self,
        cmd: Sequence[str],
        *,
        timeout: Optional[float] = 15.0,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
    ) -> CmdResult:
        argv = [str(c) for c in cmd]
        with self._lock:
            self.commands.append(argv)

        if argv[0] == "git":
            if "rev-parse" in argv:
                return CmdResult(0, "ba0ff52945a405fbb5f9b9120dc965b4675e1ab6\n", "")
            return CmdResult(0, "", "")

        if argv[0] == "ps":
            return CmdResult(0, "1234 1\n", "")

        if argv[0] == "tmux":
            if self.tmux_probe_error:
                return CmdResult(2, "", "tmux socket permission denied")
            sub = argv[1]
            if sub == "has-session":
                target = argv[3]
                with self._lock:
                    ok = self._find_tmux_by_target(target) is not None
                return CmdResult(0 if ok else 1, "", "" if ok else "can't find session")
            if sub == "list-sessions":
                with self._lock:
                    items = sorted(self.tmux_sessions.items())
                if not items:
                    return CmdResult(1, "", "no server running on /tmp/tmux-1000/default")
                fmt = argv[3] if len(argv) > 3 else "#{session_name}"
                if "\t" in fmt:
                    out = "\n".join(f"{k}\t{v}" for k, v in items) + "\n"
                else:
                    out = "\n".join(k for k, _ in items) + "\n"
                return CmdResult(0, out, "")
            if sub == "list-panes":
                target = argv[4]
                fmt = argv[6] if len(argv) > 6 else "#{pane_id}"
                with self._lock:
                    sname = self._find_tmux_by_target(target)
                    pids = list(self.pane_pids.get(sname, [1234])) if sname else []
                if not sname:
                    return CmdResult(1, "", "can't find session")
                if "#{pane_pid}" in fmt:
                    return CmdResult(0, "\n".join(str(p) for p in pids) + "\n", "")
                if "#{pane_dead}" in fmt:
                    return CmdResult(0, f"%{sname}_0 0\n%{sname}_1 0\n", "")
                return CmdResult(0, f"%{sname}_0\n%{sname}_1\n", "")
            if sub == "send-keys":
                pane_target = argv[3] if len(argv) > 3 else ""
                if self.on_send_keys_hook:
                    self.on_send_keys_hook(pane_target)
                if not self.ignore_recorder_sigint and "C-c" in argv:
                    with self._lock:
                        if "mppi_bag_record" in pane_target and "mppi_bag_record" in self.tmux_sessions:
                            self.tmux_sessions.pop("mppi_bag_record", None)
                return CmdResult(0, "", "")
            if sub == "kill-session":
                target = argv[3]
                with self._lock:
                    sname = self._find_tmux_by_target(target)
                    if sname:
                        self.tmux_sessions.pop(sname, None)
                        self.pane_pids.pop(sname, None)
                return CmdResult(0, "", "")
            if sub == "new-session":
                s_idx = argv.index("-s") + 1
                sname = argv[s_idx]
                if sname == "mppi_bag_record" and self.on_recorder_new_session_hook:
                    self.on_recorder_new_session_hook()
                with self._lock:
                    already = sname in self.tmux_sessions
                if already:
                    return CmdResult(1, "", f"duplicate session: {sname}")
                tok = self.add_tmux_session(sname)
                out = f"{tok}\n" if "-P" in argv else ""
                return CmdResult(0, out, "")
            if sub in ("set-environment", "set-option", "select-pane", "split-window", "select-layout"):
                return CmdResult(0, "", "")

        if argv[0] == "docker":
            if self.docker_probe_error:
                return CmdResult(1, "", "Cannot connect to the Docker daemon")
            sub = argv[1]
            if sub == "inspect":
                target = argv[-1]
                with self._lock:
                    cname = self._find_docker_by_target(target)
                    tok = self.docker_running.get(cname) if cname else None
                if tok:
                    return CmdResult(0, f"true\t{tok}\n", "")
                return CmdResult(0, "false\tstopped_id:0\n", "")
            if sub == "start-exclusive":
                if self.fail_docker_start:
                    return CmdResult(1, "", "simulated docker start failure")
                cname = argv[-1]
                with self._lock:
                    already = cname in self.docker_running
                if already:
                    return CmdResult(34, "", f"ALREADY_RUNNING_304: {cname}")
                tok = self.add_docker_container(cname)
                return CmdResult(0, f"{tok}\n", "")
            if sub == "start":
                if self.fail_docker_start:
                    return CmdResult(1, "", "simulated docker start failure")
                self.add_docker_container(argv[-1])
                return CmdResult(0, argv[-1] + "\n", "")
            if sub == "stop":
                if self.fail_docker_stop:
                    return CmdResult(1, "", "simulated docker stop timeout")
                target = argv[-1]
                with self._lock:
                    cname = self._find_docker_by_target(target)
                    if cname:
                        self.docker_running.pop(cname, None)
                return CmdResult(0, target + "\n", "")

        if argv[0] == "gnome-terminal":
            return CmdResult(0, "", "")

        if argv[0] == "/bin/bash":
            joined = " ".join(argv)
            if "elevation_recording_topics.sh" in joined:
                real = super().run(cmd, timeout=timeout, env=env, cwd=cwd)
                return real
            if "start_livo.sh" in joined:
                self.add_tmux_session("livo_system", pid=1100)
                return CmdResult(0, "", "")
            if "stop_livo.sh" in joined:
                with self._lock:
                    self.tmux_sessions.pop("livo_system", None)
                return CmdResult(0, "", "")
            if "start_navigation_session" in joined:
                if self.on_nav_start_hook:
                    self.on_nav_start_hook()
                for prof in ("height_obstacle", "height_jump", "with_tf", "draw_path"):
                    if f"start_navigation_session {prof}" in joined:
                        sname = f"mppi_nav_{prof}"
                        no_replace = (env or {}).get("MPPI_NAV_CTL_NO_REPLACE") == "1"
                        with self._lock:
                            exists = sname in self.tmux_sessions
                        if no_replace and exists:
                            return CmdResult(1, "", f"拒绝启动：同名会话 {sname} 已存在")
                        tok = self.add_tmux_session(sname, pid=1234)
                        return CmdResult(0, f"MPPI_CREATED_SESSION_TOKEN={tok}\n", "")
                return CmdResult(0, "", "")

        return CmdResult(0, "", "")

    def spawn_detached(
        self,
        cmd: Sequence[str],
        *,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
        log_file: Optional[Path] = None,
    ) -> int:
        if self.fail_spawn_detached:
            raise OSError(28, "No space left on device (simulated ENOSPC)")
        with self._lock:
            self.detached_calls.append([str(c) for c in cmd])
        return 99999


class FakeRosProbe:
    def __init__(self, runner: FakeSystemRunner) -> None:
        self.runner = runner
        self.probe_ok: bool = True
        self.probe_error: str = "simulated DDS graph timeout"
        self.extra_publishers: List[PublisherEndpoint] = []
        self.keep_zero_pids: List[int] = [1234]
        self.future_stamp_topics: set[str] = set()
        self.zero_vel_ok: bool = True
        self.cancel_status: str = "no_active_goal"
        self.deactivate_status: str = "deactivated"
        self.cancel_call_count: int = 0
        self.on_snapshot_hook: Optional[Callable[[], None]] = None

    def snapshot(
        self,
        sample_topics: Sequence[str] = (),
        topic_age_limits: Optional[Dict[str, float]] = None,
        sample_window_s: float = 1.0,
        default_max_fresh_age_s: float = 1.0,
        check_lifecycle: bool = True,
        network: Optional[RosNetwork] = None,
    ) -> RosGraphSnapshot:
        if self.on_snapshot_hook:
            self.on_snapshot_hook()
        if not self.probe_ok:
            return RosGraphSnapshot(
                probe_ok=False,
                ros_domain_id="93",
                rmw_implementation="rmw_fastrtps_cpp",
                error=self.probe_error,
            )
        with self.runner._lock:
            nav_up = any(s.startswith("mppi_nav_") for s in self.runner.tmux_sessions)
        pubs = list(self.extra_publishers)
        if nav_up:
            pubs.append(
                PublisherEndpoint(
                    node_full_name="/keep_alive_zero",
                    endpoint_gid="aa00112233445566",
                    local_pids=list(self.keep_zero_pids),
                )
            )
        lc = {n: ("active" if nav_up else "unreachable") for n in CORE_LIFECYCLE_NODES}
        tf_map = {}
        for t in sample_topics:
            if t in self.future_stamp_topics:
                tf_map[t] = TopicFreshness(
                    topic=t,
                    discovered=True,
                    messages_observed=5,
                    has_header_stamp=True,
                    latest_age_s=-0.85,
                    future_stamp_detected=True,
                    fresh=False,
                    freshness_basis="future_header_stamp",
                )
            else:
                tf_map[t] = TopicFreshness(
                    topic=t,
                    discovered=True,
                    messages_observed=5,
                    has_header_stamp=True,
                    latest_age_s=0.05,
                    fresh=True,
                    freshness_basis="header_stamp",
                )
        discovered = list(
            dict.fromkeys(
                list(sample_topics)
                + [
                    "/cloud_registered",
                    "/elevation_mapping_node/elevation_map",
                    "/height_obstacle_layer/height_difference_map",
                    "/tf",
                    "/tf_static",
                    "/aft_mapped_to_init",
                    "/map",
                    "/local_costmap/costmap",
                    "/global_costmap/costmap",
                ]
            )
        )
        return RosGraphSnapshot(
            probe_ok=True,
            ros_domain_id="93",
            rmw_implementation="rmw_fastrtps_cpp",
            lifecycle_states=lc if check_lifecycle else {},
            cmd_vel_publishers=pubs,
            discovered_topics=discovered,
            topic_freshness=tf_map,
        )

    def cancel_deactivate_and_observe_zero_cmd_vel(self, **kwargs) -> StopSafetyOutcome:
        self.cancel_call_count += 1
        sole_ok = len(self.extra_publishers) == 0
        return StopSafetyOutcome(
            deactivate_status=self.deactivate_status,
            cancel_status=self.cancel_status,
            zero_cmd_observed=self.zero_vel_ok and sole_ok,
            zero_cmd_duration_s=0.55 if (self.zero_vel_ok and sole_ok) else 0.0,
            sole_publisher_verified=sole_ok,
        )


def _create_synthetic_bag(
    bag_dir: Path,
    *,
    profile: str = "height_obstacle",
    include_elev_stamp: bool = True,
    verified_source_fusion_age: bool = False,
    add_empty_fusion_diag_topic: bool = False,
    include_height_diff_map: bool = True,
    include_cmd_smoothed: bool = True,
    inject_nan_cmd: bool = False,
    inject_corrupt_cdr: bool = False,
    break_tf_chain: bool = False,
    disjoint_time_tf: bool = False,
    inject_cmd_vel_gap: bool = False,
    static_idle: bool = False,
    clean_stop: bool = True,
) -> None:
    """Build a valid SQLite3 rosbag2 with real CDR-serialized ROS 2 messages and targeted fault injections."""
    from geometry_msgs.msg import TransformStamped, Twist
    from grid_map_msgs.msg import GridMap
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage

    bag_dir.mkdir(parents=True, exist_ok=True)
    db_name = f"{bag_dir.name}_0.db3"
    db_path = bag_dir / db_name

    conn = sqlite3.connect(str(db_path))
    conn.execute(
        "CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, "
        "serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)"
    )
    conn.execute(
        "CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, "
        "timestamp INTEGER NOT NULL, data BLOB NOT NULL)"
    )

    topic_defs = [
        (1, "/aft_mapped_to_init", "nav_msgs/msg/Odometry", Odometry),
        (2, "/tf", "tf2_msgs/msg/TFMessage", TFMessage),
        (3, "/tf_static", "tf2_msgs/msg/TFMessage", TFMessage),
        (4, "/cmd_vel", "geometry_msgs/msg/Twist", Twist),
        (5, "/cloud_registered", "sensor_msgs/msg/PointCloud2", PointCloud2),
        (6, "/elevation_mapping_node/elevation_map", "grid_map_msgs/msg/GridMap", GridMap),
        (7, "/local_costmap/costmap", "nav_msgs/msg/OccupancyGrid", OccupancyGrid),
        (8, "/global_costmap/costmap", "nav_msgs/msg/OccupancyGrid", OccupancyGrid),
        (9, "/map", "nav_msgs/msg/OccupancyGrid", OccupancyGrid),
        (10, "/command/cmd_twist", "geometry_msgs/msg/Twist", Twist),
        (11, "/plan", "nav_msgs/msg/Path", NavPath),
    ]
    if include_height_diff_map:
        topic_defs.append(
            (12, "/height_obstacle_layer/height_difference_map", "nav_msgs/msg/OccupancyGrid", OccupancyGrid)
        )
    if include_cmd_smoothed:
        topic_defs.append(
            (13, "/command/cmd_twist_smoothed", "geometry_msgs/msg/Twist", Twist)
        )
    if add_empty_fusion_diag_topic:
        topic_defs.append(
            (14, "/elevation_mapping_node/fusion_diagnostics", "std_msgs/msg/String", None)
        )

    for tid, tname, ttype, _ in topic_defs:
        conn.execute(
            "INSERT INTO topics VALUES (?, ?, ?, 'cdr', '')",
            (tid, tname, ttype),
        )

    t0_ns = 1_700_000_000_000_000_000
    msg_id = 0
    per_topic_counts: Dict[str, int] = {t[1]: 0 for t in topic_defs}

    def insert_raw(tid: int, tname: str, ts: int, raw_bytes: bytes) -> None:
        nonlocal msg_id
        msg_id += 1
        per_topic_counts[tname] += 1
        conn.execute(
            "INSERT INTO messages VALUES (?, ?, ?, ?)",
            (msg_id, tid, ts, raw_bytes),
        )

    def insert(tid: int, tname: str, ts: int, msg_obj) -> None:
        insert_raw(tid, tname, ts, serialize_message(msg_obj))

    if not disjoint_time_tf:
        st_tf = TFMessage()
        tr_s = TransformStamped()
        tr_s.header.frame_id = "map"
        tr_s.child_frame_id = "camera_init"
        tr_s.transform.rotation.w = 1.0
        st_tf.transforms.append(tr_s)
        insert(3, "/tf_static", t0_ns, st_tf)
    else:
        # Still put an unrelated static edge so /tf_static topic isn't 0 frames
        st_tf = TFMessage()
        tr_s = TransformStamped()
        tr_s.header.frame_id = "base_link"
        tr_s.child_frame_id = "imu_link"
        tr_s.transform.rotation.w = 1.0
        st_tf.transforms.append(tr_s)
        insert(3, "/tf_static", t0_ns, st_tf)

    insert(9, "/map", t0_ns, OccupancyGrid())

    # 4 seconds of 10 Hz / 20 Hz data
    for step in range(41):
        ts = t0_ns + step * 100_000_000  # +0.1s
        sec = ts // 1_000_000_000
        nsec = ts % 1_000_000_000

        odom = Odometry()
        odom.header.frame_id = "camera_init"
        odom.header.stamp.sec = sec
        odom.header.stamp.nanosec = nsec
        insert(1, "/aft_mapped_to_init", ts, odom)

        dyn_tf = TFMessage()
        tr_d = TransformStamped()
        if disjoint_time_tf:
            # First 0.6s ONLY publishes map -> camera_init; after 2.4s ONLY publishes camera_init -> base_link!
            if step <= 6:
                tr_d.header.frame_id = "map"
                tr_d.child_frame_id = "camera_init"
            elif step >= 24:
                tr_d.header.frame_id = "camera_init"
                tr_d.child_frame_id = "base_link"
            else:
                tr_d.header.frame_id = "base_link"
                tr_d.child_frame_id = "laser_link"
        else:
            tr_d.header.frame_id = "disconnected_frame" if break_tf_chain else "camera_init"
            tr_d.child_frame_id = "base_link"
        tr_d.transform.rotation.w = 1.0
        dyn_tf.transforms.append(tr_d)
        insert(2, "/tf", ts, dyn_tf)

        pc = PointCloud2()
        pc.header.frame_id = "map"
        pc.header.stamp.sec = sec
        pc.header.stamp.nanosec = nsec
        insert(5, "/cloud_registered", ts, pc)

        gm = GridMap()
        gm.header.frame_id = "map"
        if include_elev_stamp:
            gm.header.stamp.sec = sec
            gm.header.stamp.nanosec = nsec
        insert(6, "/elevation_mapping_node/elevation_map", ts, gm)

        if include_height_diff_map and step % 2 == 0:
            insert(12, "/height_obstacle_layer/height_difference_map", ts, OccupancyGrid())
        if step % 2 == 0:
            insert(7, "/local_costmap/costmap", ts, OccupancyGrid())
        if step % 10 == 0:
            insert(8, "/global_costmap/costmap", ts, OccupancyGrid())

        # Active motion from step 5 (0.5s) to step 35 (3.5s)
        in_cmd_gap = inject_cmd_vel_gap and (10 <= step <= 24)  # 1.5s dropout during active motion!
        for sub_tick in (0, 50_000_000):
            if in_cmd_gap:
                continue
            if inject_corrupt_cdr and step == 12 and sub_tick == 0:
                insert_raw(4, "/cmd_vel", ts + sub_tick, b"\xff\x00\xde\xad\xbe")
                continue
            tw = Twist()
            if inject_nan_cmd and step == 10:
                tw.linear.x = float("nan")
            elif not static_idle and 5 <= step <= 35:
                tw.linear.x = 0.35
            insert(4, "/cmd_vel", ts + sub_tick, tw)
            if include_cmd_smoothed and not static_idle and 5 <= step <= 35:
                tw_sm = Twist()
                tw_sm.linear.x = 0.35
                insert(13, "/command/cmd_twist_smoothed", ts + sub_tick, tw_sm)

        if not static_idle and 5 <= step <= 35 and step % 2 == 1:
            tw_raw = Twist()
            tw_raw.linear.x = 0.35
            insert(10, "/command/cmd_twist", ts, tw_raw)
        if not static_idle and step in (5, 15, 25):
            insert(11, "/plan", ts, NavPath())

    conn.commit()
    conn.close()

    dur_ns = 4_050_000_000
    metadata = {
        "rosbag2_bagfile_information": {
            "version": 5,
            "storage_identifier": "sqlite3",
            "relative_file_paths": [db_name],
            "duration": {"nanoseconds": dur_ns},
            "starting_time": {"nanoseconds_since_epoch": t0_ns},
            "message_count": msg_id,
            "topics_with_message_count": [
                {
                    "topic_metadata": {
                        "name": tname,
                        "type": ttype,
                        "serialization_format": "cdr",
                        "offered_qos_profiles": "",
                    },
                    "message_count": per_topic_counts[tname],
                }
                for _, tname, ttype, _ in topic_defs
            ],
        }
    }
    (bag_dir / "metadata.yaml").write_text(
        yaml.safe_dump(metadata, sort_keys=False), encoding="utf-8"
    )
    (bag_dir / "run_manifest.json").write_text(
        json.dumps(
            {
                "profile": profile,
                "params_file": str(
                    PROJECT_ROOT / "src/fishbot_navigation2/config/nav2_params_height_obstacle.yaml"
                ),
                "livo_mode": "standard",
                "git_sha": "ba0ff52945a405fbb5f9b9120dc965b4675e1ab6",
                "git_dirty": False,
                "ros_domain_id": "42",
                "rmw_implementation": "rmw_cyclonedds_cpp",
                "clean_stop": clean_stop,
                "verified_source_fusion_age": verified_source_fusion_age,
            },
            indent=2,
        ),
        encoding="utf-8",
    )


class NavCtlUnitTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.tmp_path = Path(self.tmp.name)
        self.store = StateStore(self.tmp_path / "state")
        self.livo_dir = self.tmp_path / "livo"
        self.livo_dir.mkdir()
        (self.livo_dir / "start_livo.sh").write_text("#!/bin/sh\nexit 0\n")
        (self.livo_dir / "stop_livo.sh").write_text("#!/bin/sh\nexit 0\n")

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def _make_mgr(
        self, runner: FakeSystemRunner, probe: Optional[FakeRosProbe] = None
    ) -> StackManager:
        pr = probe or FakeRosProbe(runner)
        rec = BagRecorderManager(
            PROJECT_ROOT, self.store, runner=runner, ros_probe=pr, min_free_gb=0.1
        )
        return StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=pr,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.25,
            livo_stop_grace_s=0.25,
            livo_pane_stagger_s=0.01,
        )

    def test_obstacle_is_local_from_idle_through_recording_and_stop(self) -> None:
        self._assert_local_stack("height_obstacle")

    def test_height_jump_is_local_from_idle_through_recording_and_stop(self) -> None:
        self._assert_local_stack("height_jump")

    @patch.dict(os.environ, ROS_DOMAIN_ID="42", ROS_LOCALHOST_ONLY="0",
                RMW_IMPLEMENTATION="rmw_fastrtps_cpp", CYCLONEDDS_URI="file:///wifi.xml",
                MPPI_NAV_CTL_HEADLESS="0", MPPI_NAV_CTL_LIVO_MOCK_PANES="0")
    def _assert_local_stack(self, profile: str) -> None:
        runner = FakeSystemRunner()
        graph = FakeRosProbe(runner)
        probes = []

        def simulate_worker(cmd, *, input, env, **kwargs):
            request = json.loads(input)
            op = request.pop("op")
            probes.append((op, env, cmd[-1]))
            if op == "snapshot":
                result = graph.snapshot(**request)
            else:
                result = graph.cancel_deactivate_and_observe_zero_cmd_vel(**request)
            return subprocess.CompletedProcess(cmd, 0, json.dumps({"ok": True, **asdict(result)}))

        def manager():
            return StackManager(
                PROJECT_ROOT, self.store, runner=runner, livo_dir=self.livo_dir,
                nav_stop_grace_s=0.01, livo_stop_grace_s=0.01, livo_pane_stagger_s=0.01,
            )

        def assert_local(env):
            self.assertEqual(env["ROS_DOMAIN_ID"], "52")
            self.assertEqual(env["ROS_LOCALHOST_ONLY"], "1")
            self.assertEqual(env["RMW_IMPLEMENTATION"], "rmw_cyclonedds_cpp")
            self.assertIn("MaxAutoParticipantIndex", env.get("CYCLONEDDS_URI", ""))
            self.assertNotIn("wifi.xml", env.get("CYCLONEDDS_URI", ""))

        # Only replace the external probe worker. Exercise the actual CLI/panel environment selection.
        with patch("nav_ctl.ros_probe.subprocess", wraps=subprocess) as worker, \
                patch.object(runner, "run", wraps=runner.run) as calls:
            worker.run.side_effect = simulate_worker
            mgr = manager()
            idle = mgr.status()
            start = mgr.start(profile, livo_wait_s=0, elevation_wait_s=0, readiness_timeout_s=3)
            self.assertTrue(start.ok, start.message)
            state = self.store.load()
            live = manager().status()
            recorder = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, min_free_gb=0)
            recorder.toolkit_root = self.tmp_path / "toolkit"
            recorder.toolkit_root.mkdir()
            (recorder.toolkit_root / "config").symlink_to(PROJECT_ROOT / "nav_experiment_toolkit/config")
            rec = recorder.start_recording()
            self.assertTrue(rec.ok, rec.message)
            manifest = json.loads(Path(rec.bag_dir + ".manifest.json").read_text())
            stop = manager().stop()
            self.assertTrue(stop.ok, stop.message)
            after = mgr.status()
            self.assertEqual([s["ros"]["ros_domain_id"] for s in (idle, live, after)], ["52"] * 3)
            self.assertEqual(state.ros_domain_id, "52")
            self.assertEqual(manifest["ros_domain_id"], "52")
            self.assertEqual(manifest["ros_localhost_only"], "1")
            self.assertIn("cancel_and_observe_zero", [op for op, _, _ in probes])
            self.assertGreaterEqual(len(probes), 8)
            for _, env, command in probes:
                assert_local(env)
                self.assertIn("MaxAutoParticipantIndex", command)
                self.assertNotIn("wifi.xml", command)
            nav_envs = [c.kwargs["env"] for c in calls.call_args_list
                        if f"start_navigation_session {profile}" in " ".join(c.args[0])]
            self.assertEqual(len(nav_envs), 1)
            assert_local(nav_envs[0])

        self.assertFalse(any(cmd[:3] == ["tmux", "set-environment", "-g"] for cmd in runner.commands))
        bodies = [" ".join(cmd) for cmd in runner.commands
                  if "ros2 launch" in " ".join(cmd) or "ros2 bag record" in " ".join(cmd)]
        self.assertEqual(len(bodies), 5)  # Livox, LIO, PCL, elevation and recorder
        for body in bodies:
            self.assertIn("ROS_DOMAIN_ID=52", body)
            self.assertIn("ROS_LOCALHOST_ONLY=1", body)
            self.assertIn("RMW_IMPLEMENTATION=rmw_cyclonedds_cpp", body)
            self.assertIn("MaxAutoParticipantIndex", body)
            self.assertNotIn("wifi.xml", body)
            self.assertNotIn("ROS_DOMAIN_ID=42", body)
        self.assertEqual(os.environ["ROS_DOMAIN_ID"], "42")
        self.assertEqual(os.environ["CYCLONEDDS_URI"], "file:///wifi.xml")

    @patch.dict(os.environ, ROS_DOMAIN_ID="42", ROS_LOCALHOST_ONLY="0",
                CYCLONEDDS_URI="file:///wifi.xml", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    def test_2d_and_draw_use_local_network_even_from_a_legacy_terminal(self) -> None:
        for mode in ("2d", "draw"):
            with self.subTest(mode=mode):
                runner = FakeSystemRunner()
                mgr = self._make_mgr(runner)
                with patch.object(runner, "run", wraps=runner.run) as calls:
                    start = mgr.start_nav_session_only(mode, allow_unvalidated_2d=True, readiness_timeout_s=3)
                    self.assertTrue(start.ok, start.message)
                    self.assertEqual(self.store.load().ros_domain_id, "52")
                    self.assertEqual(self.store.load().ros_localhost_only, "1")
                    nav_env, = [c.kwargs["env"] for c in calls.call_args_list
                                if "start_navigation_session " in " ".join(c.args[0])]
                    self.assertEqual(nav_env["ROS_DOMAIN_ID"], "52")
                    self.assertEqual(nav_env["ROS_LOCALHOST_ONLY"], "1")
                    self.assertIn("MaxAutoParticipantIndex", nav_env.get("CYCLONEDDS_URI", ""))
                    self.assertNotIn("wifi.xml", nav_env.get("CYCLONEDDS_URI", ""))
                    self.assertFalse(any(c[:3] == ["tmux", "set-environment", "-g"] for c in runner.commands))
                    self.assertTrue(mgr.stop().ok)

    def test_short_lock_cloexec_and_corrupt_state_recovery(self) -> None:
        self.store.state_path.write_text("{corrupt-json!!", encoding="utf-8")
        self.store.recorder_state_path.write_text("{bad-rec!!", encoding="utf-8")
        self.assertEqual(self.store.load().phase, "IDLE")
        self.assertFalse(self.store.load_recorder().active)

        with self.store.short_lock():
            fd = os.open(str(self.store.lock_path), os.O_RDONLY | os.O_CLOEXEC)
            flags = fcntl.fcntl(fd, fcntl.F_GETFD)
            os.close(fd)
            self.assertTrue(flags & fcntl.FD_CLOEXEC)

    def test_disabled_2d_and_cross_mode_timing_rejected(self) -> None:
        runner = FakeSystemRunner()
        mgr = self._make_mgr(runner)

        r_2d = mgr.start("2d")
        self.assertFalse(r_2d.ok)
        self.assertEqual(r_2d.code, "PROFILE_DISABLED")

        # Legacy navigation.sh 2D route is also gated by unified StackManager!
        r_nav_sh_2d = mgr.start_nav_session_only("2d")
        self.assertFalse(r_nav_sh_2d.ok)
        self.assertEqual(r_nav_sh_2d.code, "PROFILE_DISABLED")

        r_tim = mgr.start("height_obstacle", livo_mode="timing")
        self.assertFalse(r_tim.ok)
        self.assertEqual(r_tim.code, "TIMING_BOUND_TO_HEIGHT_JUMP")

    def test_start_twice_and_unknown_cmd_vel_publisher_blocked(self) -> None:
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        r1 = mgr.start(
            "height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05, readiness_timeout_s=3.0
        )
        self.assertTrue(r1.ok, r1.message)
        self.assertEqual(self.store.load().phase, "READY")

        r2 = mgr.start("height_jump", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(r2.ok)
        self.assertEqual(r2.code, "CONFLICT_ACTIVE_RESOURCES")

        rs = mgr.stop()
        self.assertTrue(rs.ok, rs.message)
        self.assertEqual(self.store.load().phase, "IDLE")

        probe.extra_publishers = [
            PublisherEndpoint("/rogue_teleop", endpoint_gid="deadbeef01", local_pids=[4321])
        ]
        r3 = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(r3.ok)
        self.assertEqual(r3.code, "CONFLICT_ACTIVE_RESOURCES")

    def test_mid_start_sleep_interruptible_by_stop(self) -> None:
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        start_out = {}

        def _bg_start() -> None:
            start_out["res"] = mgr.start(
                "height_obstacle", livo_wait_s=3.0, elevation_wait_s=3.0, readiness_timeout_s=5.0
            )

        th = threading.Thread(target=_bg_start)
        th.start()
        time.sleep(0.30)

        t_stop0 = time.monotonic()
        stop_res = mgr.stop()
        stop_elapsed = time.monotonic() - t_stop0
        th.join(timeout=3.0)

        self.assertLess(stop_elapsed, 1.5)
        self.assertTrue(stop_res.ok, stop_res.message)
        self.assertFalse(start_out["res"].ok)
        self.assertEqual(start_out["res"].code, "INTERRUPTED_BY_STOP")
        self.assertEqual(len(runner.tmux_sessions), 0)
        self.assertEqual(len(runner.docker_running), 0)

    def test_inflight_external_start_command_barrier_with_stop(self) -> None:
        """P1-1 Regression: stop() invoked WHILE external Nav2 start command is blocked mid-execution."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        entered_nav_spawn = threading.Event()
        release_nav_spawn = threading.Event()

        def _nav_hook() -> None:
            entered_nav_spawn.set()
            release_nav_spawn.wait(timeout=3.0)

        runner.on_nav_start_hook = _nav_hook
        start_out = {}
        stop_out = {}

        def _bg_start() -> None:
            start_out["res"] = mgr.start(
                "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.0
            )

        def _bg_stop() -> None:
            stop_out["res"] = mgr.stop()

        t_start = threading.Thread(target=_bg_start)
        t_start.start()
        self.assertTrue(entered_nav_spawn.wait(timeout=2.0), "Did not reach Nav2 spawn command")

        # Launch stop() while start_navigation_session is hung inside runner.run()!
        t_stop = threading.Thread(target=_bg_stop)
        t_stop.start()
        time.sleep(0.20)
        # stop() MUST still be waiting on in_flight_stage rather than returning fake IDLE early!
        self.assertTrue(t_stop.is_alive(), "stop() returned prematurely while Nav2 spawn was in flight!")

        # Unblock external Nav2 spawn command
        release_nav_spawn.set()
        t_stop.join(timeout=4.0)
        t_start.join(timeout=4.0)

        self.assertTrue(stop_out["res"].ok, stop_out["res"].message)
        self.assertEqual(start_out["res"].code, "INTERRUPTED_BY_STOP")
        # Zero orphaned sessions or containers!
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})
        final_st = self.store.load()
        self.assertEqual(final_st.phase, "IDLE")
        self.assertFalse(final_st.owned.any_claimed())

    def test_concurrent_double_stop_stale_rollback_and_failed_teardown_retry(self) -> None:
        """P1-1 & P1-2 Regression: failed teardown retains ownership; retry stop clears; stale rollback is no-op; double stop serializes."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        r1 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r1.ok)

        # Simulate docker stop failing on first teardown
        runner.fail_docker_stop = True
        stop_results: List[object] = []

        def _call_stop() -> None:
            stop_results.append(mgr.stop())

        s1 = threading.Thread(target=_call_stop)
        s2 = threading.Thread(target=_call_stop)
        s1.start()
        s2.start()
        s1.join(timeout=4.0)
        s2.join(timeout=4.0)
        self.assertEqual(len(stop_results), 2)

        st_fault = self.store.load()
        self.assertEqual(st_fault.phase, "FAULT")
        # Nav & LIVO were cleaned, FAILED elevation_env claim MUST be retained for retry!
        self.assertIsNone(st_fault.owned.nav_tmux_session)
        self.assertIsNone(st_fault.owned.livo_tmux_session)
        self.assertTrue(st_fault.owned.started_elevation_container)
        self.assertIn("elevation_env", runner.docker_running)

        # Starting again while residual owned resource remains MUST be refused even with --clear-fault!
        r_blocked = mgr.start("height_obstacle", clear_fault=True)
        self.assertFalse(r_blocked.ok)
        self.assertEqual(r_blocked.code, "CONFLICT_ACTIVE_RESOURCES")

        # Now docker daemon recovers -> retry stop() cleans up the retained container and transitions to IDLE!
        runner.fail_docker_stop = False
        r_retry = mgr.stop()
        self.assertTrue(r_retry.ok, r_retry.message)
        self.assertEqual(runner.docker_running, {})
        self.assertEqual(self.store.load().phase, "IDLE")
        self.assertFalse(self.store.load().owned.any_claimed())

        # Stale rollback with an outdated run_id MUST NOT clobber a newer active run_id!
        r_new = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_new.ok)
        active_run_id = self.store.load().run_id
        mgr._rollback_failed_start("stale_obsolete_run_id_000", "obsolete failure")
        st_after_stale = self.store.load()
        self.assertEqual(st_after_stale.phase, "READY")
        self.assertEqual(st_after_stale.run_id, active_run_id)
        mgr.stop()

    def test_duplicate_keep_zero_gids_and_tri_state_probe_failures(self) -> None:
        """P1-2 & P2 Regression: duplicate /keep_alive_zero GIDs, foreign PIDs, future stamps, and probe failures."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        # 1. Preflight ROS probe failure blocks start (never treated as '0 publishers')
        probe.probe_ok = False
        r_pfail = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertFalse(r_pfail.ok)
        self.assertEqual(r_pfail.code, "PROBE_UNVERIFIABLE")
        probe.probe_ok = True

        # 2. Tmux TriState.ERROR blocks start
        runner.tmux_probe_error = True
        r_tfail = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertFalse(r_tfail.ok)
        self.assertEqual(r_tfail.code, "PROBE_UNVERIFIABLE")
        runner.tmux_probe_error = False

        # 3. Duplicate same-name /keep_alive_zero endpoint (2nd GID) rejected at readiness & rolled back!
        # Start with extra_publishers empty during preflight, inject 2nd /keep_alive_zero on nav spawn!
        def _inject_dup_keep_zero() -> None:
            probe.extra_publishers = [
                PublisherEndpoint(
                    node_full_name="/keep_alive_zero",
                    endpoint_gid="bb99887766554433",
                    local_pids=[9876],
                )
            ]

        runner.on_nav_start_hook = _inject_dup_keep_zero
        r_dup = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.0
        )
        self.assertFalse(r_dup.ok)
        self.assertEqual(r_dup.code, "START_FAILED")
        self.assertIn("多个同名 /keep_alive_zero", r_dup.message)
        self.assertEqual(runner.tmux_sessions, {})
        runner.on_nav_start_hook = None
        probe.extra_publishers = []
        mgr.stop()

        # 4. Foreign local PID for /keep_alive_zero (not in mppi_nav_* pane tree) rejected!
        probe.keep_zero_pids = [77777]
        r_fpid = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.0
        )
        self.assertFalse(r_fpid.ok)
        self.assertIn("不属于本工具认领会话", r_fpid.message)
        probe.keep_zero_pids = [1234]
        mgr.stop()

        # 5. Future header.stamp rejected (never clamped to 0.0s!)
        probe.future_stamp_topics = {"/elevation_mapping_node/elevation_map"}
        r_fut = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.1
        )
        self.assertFalse(r_fut.ok)
        self.assertIn("未来时间戳", r_fut.message)
        probe.future_stamp_topics.clear()
        mgr.stop()

        # 6. Post-stop probe failure latches FAULT (never falsely reports clean STOPPED)
        r_ok = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_ok.ok)
        probe.probe_ok = False
        r_stop_blind = mgr.stop()
        self.assertFalse(r_stop_blind.ok)
        self.assertEqual(r_stop_blind.code, "STOP_COMPLETED_WITH_FAULT")
        self.assertEqual(self.store.load().phase, "FAULT")

    def test_recorder_enospc_isolation_concurrent_start_stop_and_generation_interleaving(
        self,
    ) -> None:
        """P1-3 Regression: ENOSPC during recorder handoff never aborts stack stop; slow stop keeps lease; old finalizer never clears new lease."""
        runner = FakeSystemRunner(fail_spawn_detached=True)
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)
        rec_mgr = mgr.recorder_mgr

        r_up = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_up.ok)

        # 1. Start managed recording, then trigger ENOSPC in spawn_detached during StackManager.stop()!
        rec_start = rec_mgr.start_recording(tag="enospc_case", skip_live_preflight=True)
        self.assertTrue(rec_start.ok, rec_start.message)
        first_rec_id = rec_start.recorder_id
        self.assertTrue(self.store.load_recorder().active)

        stop_res = mgr.stop()
        # Stack teardown MUST succeed completely despite spawn_detached raising ENOSPC!
        self.assertTrue(stop_res.ok, stop_res.message)
        self.assertEqual(runner.docker_running, {})
        self.assertNotIn("mppi_nav_height_obstacle", runner.tmux_sessions)
        self.assertNotIn("livo_system", runner.tmux_sessions)
        self.assertIn("录包后台收尾触发异常", stop_res.recorder_note or "")

        # Clean up first lease & simulated recorder session manually (since ENOSPC prevented detached stop)
        rec_mgr._clear_lease_if_matches(first_rec_id)
        runner.tmux_sessions.pop("mppi_bag_record", None)
        runner.fail_spawn_detached = False

        # 2. Slow recorder ignoring SIGINT -> timeout retains lease ownership for retry!
        runner.ignore_recorder_sigint = True
        r_up2 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_up2.ok)
        rec2 = rec_mgr.start_recording(tag="slow_flush", skip_live_preflight=True)
        self.assertTrue(rec2.ok)
        bag2_dir = Path(rec2.bag_dir)
        _create_synthetic_bag(bag2_dir)

        stop_rec_slow = rec_mgr.stop_recording(flush_timeout_s=0.6)
        self.assertFalse(stop_rec_slow.ok)
        # Lease MUST still be active so operator can retry `record stop`!
        lease_after_timeout = self.store.load_recorder()
        self.assertTrue(lease_after_timeout.active)
        self.assertEqual(lease_after_timeout.recorder_id, rec2.recorder_id)

        # Now recorder exits on retry!
        runner.ignore_recorder_sigint = False
        stop_rec_retry = rec_mgr.stop_recording(flush_timeout_s=1.0)
        self.assertTrue(stop_rec_retry.ok, stop_rec_retry.message)
        self.assertFalse(self.store.load_recorder().active)

        # 3. Old background finalizer finishing late MUST NOT clear a newer recorder generation!
        rec3 = rec_mgr.start_recording(tag="gen3_new", skip_live_preflight=True)
        self.assertTrue(rec3.ok)
        new_rec_id = rec3.recorder_id
        rec_mgr.finalize_by_recorder_id(
            expected_recorder_id=rec2.recorder_id,
            bag_dir=bag2_dir,
            clean_stop=True,
        )
        cur_lease = self.store.load_recorder()
        self.assertTrue(cur_lease.active)
        self.assertEqual(cur_lease.recorder_id, new_rec_id)

        # 4. Concurrent `record start` racing with `StackManager.stop()` self-aborts cleanly!
        rec_mgr._clear_lease_if_matches(new_rec_id)
        runner.tmux_sessions.pop("mppi_bag_record", None)

        def _trigger_stop_during_rec_spawn() -> None:
            self.store.request_stop("concurrent_stop_all")

        runner.on_recorder_new_session_hook = _trigger_stop_during_rec_spawn
        rec_raced = rec_mgr.start_recording(
            profile_override="height_obstacle", tag="raced", skip_live_preflight=True
        )
        self.assertFalse(rec_raced.ok)
        self.assertEqual(rec_raced.code, "INTERRUPTED_BY_STOP")
        self.assertNotIn("mppi_bag_record", runner.tmux_sessions)
        self.assertFalse(self.store.load_recorder().active)
        runner.on_recorder_new_session_hook = None
        mgr.stop()

    def test_three_column_bag_verifier_honesty_matrix(self) -> None:
        """P1-4 & P2 Regression: honest source-age INDETERMINATE, corrupt CDR, disjoint-time TF, active velocity dropout, and manifest report."""
        verifier = BagVerifier()

        # 1. Standard 2.5D active-navigation bag:
        #    File=PASS, Data=PASS, Anomaly=INDETERMINATE (GridMap header fresh, true scan fusion age ALWAYS INDETERMINATE in v1!), has_failure()=False!
        good_nav = self.tmp_path / "bag_good_25d_nav"
        _create_synthetic_bag(good_nav)
        r_good = verifier.verify(good_nav)
        self.assertEqual(r_good.activity_mode, "active_navigation")
        self.assertEqual(r_good.file_integrity.verdict, "PASS")
        self.assertEqual(r_good.data_analyzability.verdict, "PASS")
        self.assertEqual(r_good.anomaly_scan.verdict, "INDETERMINATE")
        self.assertFalse(r_good.has_failure())
        self.assertFalse(r_good.anomaly_scan.metrics["elevation_source_fusion_age_verifiable"])
        self.assertTrue(r_good.anomaly_scan.metrics["tf_window_edge_coverage_ok"])
        txt = format_report_text(r_good)
        self.assertIn("ba0ff52945a4", txt)
        self.assertIn("nav2_params_height_obstacle.yaml", txt)
        self.assertIn("同时段边覆盖", txt)
        self.assertIn("真实点云源融合年龄【不可判定】", txt)

        # P1-4 Attack: inserting a 0-message fusion_diagnostics topic definition + manifest boolean MUST NOT fake PASS!
        fake_diag_bag = self.tmp_path / "bag_fake_zero_frame_diag"
        _create_synthetic_bag(
            fake_diag_bag,
            add_empty_fusion_diag_topic=True,
            verified_source_fusion_age=True,
        )
        r_fake_diag = verifier.verify(fake_diag_bag)
        self.assertEqual(r_fake_diag.anomaly_scan.verdict, "INDETERMINATE")
        self.assertFalse(
            r_fake_diag.anomaly_scan.metrics["elevation_source_fusion_age_verifiable"]
        )

        # 2. Healthy 2D bag (no 2.5D elevation map) -> PASS / PASS / PASS
        good_2d = self.tmp_path / "bag_good_2d"
        _create_synthetic_bag(good_2d, profile="2d")
        r_2d = verifier.verify(good_2d)
        self.assertEqual(r_2d.file_integrity.verdict, "PASS")
        self.assertEqual(r_2d.data_analyzability.verdict, "PASS")
        self.assertEqual(r_2d.anomaly_scan.verdict, "PASS")

        # 3. Healthy static/idle 2.5D bag -> Data=PASS (no false alarm on 0 /plan, 0 /command/cmd_twist*, or 1 /tf_static)
        good_idle = self.tmp_path / "bag_good_idle"
        _create_synthetic_bag(good_idle, static_idle=True)
        r_idle = verifier.verify(good_idle)
        self.assertEqual(r_idle.activity_mode, "static_idle")
        self.assertEqual(r_idle.file_integrity.verdict, "PASS")
        self.assertEqual(r_idle.data_analyzability.verdict, "PASS")
        self.assertEqual(r_idle.anomaly_scan.verdict, "INDETERMINATE")

        # 4. Corrupt CDR bytes MUST NOT be swallowed -> Anomaly=FAIL!
        corrupt_bag = self.tmp_path / "bag_corrupt_cdr"
        _create_synthetic_bag(corrupt_bag, inject_corrupt_cdr=True)
        r_corrupt = verifier.verify(corrupt_bag)
        self.assertEqual(r_corrupt.anomaly_scan.verdict, "FAIL")
        self.assertGreater(r_corrupt.anomaly_scan.metrics["decode_failures"].get("/cmd_vel", 0), 0)

        # 5. Disjoint-time TF edges (map->camera_init at t=0..0.6s, camera_init->base_link at t=2.4..4.0s) -> FAIL!
        disjoint_tf_bag = self.tmp_path / "bag_disjoint_tf"
        _create_synthetic_bag(disjoint_tf_bag, disjoint_time_tf=True)
        r_disjoint = verifier.verify(disjoint_tf_bag)
        self.assertTrue(r_disjoint.anomaly_scan.metrics["tf_window_check"]["topology_ever_connected"])
        self.assertEqual(r_disjoint.anomaly_scan.verdict, "FAIL")

        # 6. Active-window /cmd_vel dropout (1.5s gap during motion) -> FAIL!
        gap_bag = self.tmp_path / "bag_cmd_gap"
        _create_synthetic_bag(gap_bag, inject_cmd_vel_gap=True)
        r_gap = verifier.verify(gap_bag)
        self.assertEqual(r_gap.anomaly_scan.verdict, "FAIL")

        # 7. Profile contract enforcement: height_obstacle bag missing height_difference_map -> Data=FAIL!
        missing_hdiff = self.tmp_path / "bag_missing_hdiff"
        _create_synthetic_bag(missing_hdiff, include_height_diff_map=False)
        r_nohdiff = verifier.verify(missing_hdiff)
        self.assertEqual(r_nohdiff.data_analyzability.verdict, "FAIL")

        # 8. NaN velocity & incomplete stop -> FAIL
        bad_anom = self.tmp_path / "bag_nan_broken_tf"
        _create_synthetic_bag(bad_anom, inject_nan_cmd=True, break_tf_chain=True, clean_stop=False)
        r_bad = verifier.verify(bad_anom)
        self.assertEqual(r_bad.file_integrity.verdict, "FAIL")
        self.assertEqual(r_bad.anomaly_scan.verdict, "FAIL")

    def test_inflight_timeout_repeated_stop_prevents_cross_gen_kill(self) -> None:
        """P1-1 Round-2 Regression: hung Nav2 spawn exceeds join timeout -> 2nd stop MUST stay FAULT and block new start until old launcher exits!"""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            in_flight_join_timeout_s=0.5,
            livo_pane_stagger_s=0.01,
        )

        entered = threading.Event()
        release = threading.Event()

        def _hung_nav() -> None:
            entered.set()
            release.wait(timeout=5.0)

        runner.on_nav_start_hook = _hung_nav
        start_out = {}

        def _bg_start() -> None:
            start_out["res"] = mgr.start(
                "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.0
            )

        t_old = threading.Thread(target=_bg_start)
        t_old.start()
        self.assertTrue(entered.wait(timeout=2.0))

        # 1st stop times out waiting for hung Nav2 spawn -> FAULT, in_flight_stage PRESERVED!
        s1 = mgr.stop()
        self.assertFalse(s1.ok)
        self.assertEqual(s1.code, "STOP_COMPLETED_WITH_FAULT")
        st1 = self.store.load()
        self.assertEqual(st1.phase, "FAULT")
        self.assertEqual(st1.in_flight_stage, "nav")

        # 2nd stop while old thread is STILL alive MUST NOT clear in_flight_stage or return IDLE!
        s2 = mgr.stop()
        self.assertFalse(s2.ok)
        self.assertEqual(s2.code, "STOP_COMPLETED_WITH_FAULT")
        st2 = self.store.load()
        self.assertEqual(st2.phase, "FAULT")
        self.assertEqual(st2.in_flight_stage, "nav")

        # Attempt to start a new generation even with clear_fault=True MUST be blocked!
        r_block = mgr.start("height_obstacle", clear_fault=True)
        self.assertFalse(r_block.ok)
        self.assertEqual(r_block.code, "IN_FLIGHT_START_UNCONVERGED")

        # Now release old hung thread -> self-cleans its own late Nav2 session and clears in_flight_stage!
        release.set()
        t_old.join(timeout=4.0)
        self.assertEqual(runner.tmux_sessions, {})
        self.assertIsNone(self.store.load().in_flight_stage)

        # 3rd stop converges cleanly to IDLE, and new start reaches READY cleanly!
        runner.on_nav_start_hook = None
        s3 = mgr.stop()
        self.assertTrue(s3.ok, s3.message)
        self.assertEqual(self.store.load().phase, "IDLE")

        r_new = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_new.ok, r_new.message)
        self.assertEqual(self.store.load().phase, "READY")
        self.assertIn("mppi_nav_height_obstacle", runner.tmux_sessions)
        mgr.stop()

    def test_same_name_session_swap_missing_token_and_partial_deactivate_blocked(self) -> None:
        """P1-2 Round-2 Regression: mid-stop same-name replacement B is NEVER killed; missing token blocked; partial deactivate faults stop!"""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        # 1. Start cleanly, then during SIGINT on session A, swap A out and replace with foreign session B (same name, new token)!
        r1 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r1.ok)
        orig_nav_tok = self.store.load().owned.nav_session_token
        swapped = {"done": False, "b_tok": None}

        def _swap_on_sigint(pane_target: str) -> None:
            if not swapped["done"] and "mppi_nav_height_obstacle" in pane_target:
                swapped["done"] = True
                # Session A exits, foreign session B with SAME NAME immediately starts with new token!
                swapped["b_tok"] = runner.add_tmux_session(
                    "mppi_nav_height_obstacle", token="$999:1800000000", pid=8888
                )

        runner.on_send_keys_hook = _swap_on_sigint
        res_swap = mgr.stop()
        runner.on_send_keys_hook = None
        # Foreign session B MUST STILL BE ALIVE (never killed by name!)
        self.assertEqual(runner.tmux_sessions.get("mppi_nav_height_obstacle"), "$999:1800000000")
        # Because foreign B is still publishing /keep_alive_zero on /cmd_vel, post-stop verification faults safely!
        self.assertFalse(res_swap.ok)
        runner.tmux_sessions.clear()
        mgr.stop()

        # 2. Missing nav_session_token in persisted state MUST refuse ROS cancel/deactivate & refuse name-based kill!
        foreign_tok = runner.add_tmux_session("mppi_nav_height_obstacle", token="$777:1800000001")
        with self.store.short_lock():
            st = RuntimeState(
                phase="READY",
                owned=OwnedResources(
                    nav_tmux_session="mppi_nav_height_obstacle",
                    nav_session_token=None,  # Missing token!
                ),
            )
            self.store.save(st)
        probe.cancel_call_count = 0
        res_notok = mgr.stop()
        self.assertFalse(res_notok.ok)
        self.assertEqual(probe.cancel_call_count, 0, "Must NOT run global cancel on unverified session!")
        self.assertEqual(runner.tmux_sessions.get("mppi_nav_height_obstacle"), foreign_tok)
        runner.tmux_sessions.clear()
        with self.store.short_lock():
            self.store.save(RuntimeState(phase="IDLE"))

        # 3. Partial lifecycle deactivation (deactivate_status='partial' + accepted + zero_vel) MUST NOT return STOPPED!
        r2 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r2.ok)
        probe.deactivate_status = "partial"
        probe.cancel_status = "accepted"
        res_partial = mgr.stop()
        self.assertFalse(res_partial.ok)
        self.assertEqual(res_partial.code, "STOP_COMPLETED_WITH_FAULT")
        self.assertEqual(self.store.load().phase, "FAULT")
        probe.deactivate_status = "deactivated"
        mgr.stop()

    def test_enospc_during_stopping_write_and_recorder_out_of_critical_path(self) -> None:
        """P1-3 & P2 Round-2 Regression: ENOSPC during initial STOPPING write still tears down Nav2/Docker/LIVO and latches fault; stop does ZERO synchronous recorder tmux calls."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)
        rec_mgr = mgr.recorder_mgr

        r1 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r1.ok)
        rec1 = rec_mgr.start_recording(tag="enospc_stop_write", skip_live_preflight=True)
        self.assertTrue(rec1.ok)

        # Clear recorded command history before stop()
        runner.commands.clear()

        # Simulate ENOSPC on EVERY StateStore.save() during stop()!
        orig_save = self.store.save

        def _enospc_save(_state: RuntimeState) -> None:
            raise OSError(28, "No space left on device")

        self.store.save = _enospc_save  # type: ignore[method-assign]
        try:
            res_stop = mgr.stop()
        finally:
            self.store.save = orig_save  # type: ignore[method-assign]

        # 1. stop() MUST NOT raise, MUST tear down Nav2 + Docker + LIVO completely, and MUST latch fault!
        self.assertFalse(res_stop.ok)
        self.assertEqual(res_stop.code, "STOP_COMPLETED_WITH_FAULT")
        self.assertNotIn("mppi_nav_height_obstacle", runner.tmux_sessions)
        self.assertNotIn("livo_system", runner.tmux_sessions)
        self.assertEqual(runner.docker_running, {})
        self.assertTrue(self.store.has_fault_latch())

        # 2. ZERO synchronous tmux calls targeted at mppi_bag_record during StackManager.stop()!
        rec_tmux_cmds = [
            c for c in runner.commands if c[0] == "tmux" and any("mppi_bag_record" in a for a in c)
        ]
        self.assertEqual(rec_tmux_cmds, [], f"Recorder tmux touched synchronously during stop: {rec_tmux_cmds}")
        # Detached background worker WAS spawned with --session-token & --send-sigint!
        self.assertEqual(len(runner.detached_calls), 1)
        self.assertIn("--session-token", runner.detached_calls[0])
        self.assertIn("--send-sigint", runner.detached_calls[0])

        # 3. Detached worker refuses to SIGINT if mppi_bag_record was swapped to a foreign token!
        runner.add_tmux_session("mppi_bag_record", token="$888:1900000000")
        bg_res = rec_mgr.run_detached_finalize(
            expected_recorder_id=rec1.recorder_id,
            session="mppi_bag_record",
            session_token="$wrong_tok:1",
            bag_dir=Path(rec1.bag_dir),
            send_sigint=True,
        )
        # Foreign recorder session $888 MUST survive untouched!
        self.assertEqual(runner.tmux_sessions.get("mppi_bag_record"), "$888:1900000000")
        self.assertTrue(bg_res.code in ("BAG_DIR_MISSING", "BAG_VERIFIED", "BAG_ISSUES_FOUND", "RECORDER_IDENTITY_MISMATCH"))

        # 4. Subsequent start() while fault_latched.flag exists MUST be blocked!
        runner.tmux_sessions.clear()
        with self.store.short_lock():
            self.store.save(RuntimeState(phase="IDLE"))
        r_blocked = mgr.start("height_obstacle")
        self.assertFalse(r_blocked.ok)
        self.assertEqual(r_blocked.code, "FAULT_LATCHED")

    def test_post_join_handoff_during_stopping_probe_never_drops_token(self) -> None:
        """P1-1 Round-3 Regression: hung Nav2 spawn unblocks AFTER stop closed handoff gate while stop is still paused in post-stop ROS probe!"""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            in_flight_join_timeout_s=0.5,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=0.01,
        )

        nav_entered = threading.Event()
        nav_release = threading.Event()
        stop_in_post_probe = threading.Event()
        stop_probe_release = threading.Event()
        arm_post_probe_barrier = {"armed": False}

        def _nav_hook() -> None:
            nav_entered.set()
            nav_release.wait(timeout=5.0)

        def _snap_hook() -> None:
            if arm_post_probe_barrier["armed"]:
                arm_post_probe_barrier["armed"] = False
                stop_in_post_probe.set()
                stop_probe_release.wait(timeout=5.0)

        runner.on_nav_start_hook = _nav_hook
        probe.on_snapshot_hook = _snap_hook
        start_out = {}
        stop_out = {}

        t_start = threading.Thread(
            target=lambda: start_out.setdefault(
                "res",
                mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02),
            )
        )
        t_start.start()
        self.assertTrue(nav_entered.wait(timeout=2.0))

        # Arm barrier for stop()'s post-stop ROS probe, then invoke stop()
        arm_post_probe_barrier["armed"] = True
        t_stop = threading.Thread(target=lambda: stop_out.setdefault("res", mgr.stop()))
        t_stop.start()

        # Wait until stop() timed out joining, closed handoff gate, tore down LIVO/Docker, and entered post-stop ROS probe (STILL in STOPPING!)
        self.assertTrue(stop_in_post_probe.wait(timeout=4.0))
        self.assertEqual(self.store.load().phase, "STOPPING")
        self.assertFalse(self.store.load().in_flight_handoff_open)

        # NOW release hung Nav2 spawn WHILE stop() is paused in STOPPING!
        nav_release.set()
        t_start.join(timeout=3.0)

        # Late Nav2 spawn MUST have seen handoff closed and self-cleaned its own newly created session!
        self.assertEqual(runner.tmux_sessions, {})

        # Release stop() from post-stop probe -> finishes cleanly, zero orphan Nav2 session, retry stop -> IDLE!
        stop_probe_release.set()
        t_stop.join(timeout=3.0)
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})

        runner.on_nav_start_hook = None
        probe.on_snapshot_hook = None
        s_clean = mgr.stop()
        self.assertTrue(s_clean.ok, s_clean.message)
        self.assertEqual(self.store.load().phase, "IDLE")

    def test_spawn_failure_with_external_same_name_session_never_kills_external(self) -> None:
        """P1-2 Round-3 Regression: external same-name LIVO or Nav2 appearing during spawn failure MUST NEVER be claimed or killed by rollback!"""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)

        # Case A: External livo_system races in right after preflight, before atomic create_session_atomic("livo_system")!
        orig_run = runner.run
        injected_livo = {"done": False, "tok": None}

        def _race_livo(cmd, **kwargs):
            argv = [str(c) for c in cmd]
            if (
                not injected_livo["done"]
                and len(argv) >= 4
                and argv[0] == "tmux"
                and argv[1] == "new-session"
                and "livo_system" in argv
            ):
                injected_livo["done"] = True
                injected_livo["tok"] = runner.add_tmux_session("livo_system", token="$ext1:1999000001")
            return orig_run(cmd, **kwargs)

        runner.run = _race_livo  # type: ignore[method-assign]
        try:
            r_livo_fail = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        finally:
            runner.run = orig_run  # type: ignore[method-assign]

        self.assertFalse(r_livo_fail.ok)
        self.assertEqual(r_livo_fail.code, "START_FAILED")
        # External livo_system MUST survive untouched!
        self.assertEqual(runner.tmux_sessions.get("livo_system"), "$ext1:1999000001")
        runner.tmux_sessions.clear()
        mgr.stop()

        # Case B: External mppi_nav_height_obstacle races in right before Stage 3 start_navigation_session!
        def _race_nav() -> None:
            runner.add_tmux_session("mppi_nav_height_obstacle", token="$ext2:1999000002")

        runner.on_nav_start_hook = _race_nav
        r_nav_fail = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        runner.on_nav_start_hook = None

        self.assertFalse(r_nav_fail.ok)
        self.assertEqual(r_nav_fail.code, "START_FAILED")
        # Our own LIVO & Docker WERE rolled back, while external mppi_nav_height_obstacle ($ext2) stayed UNTOUCHED!
        self.assertNotIn("livo_system", runner.tmux_sessions)
        self.assertEqual(runner.docker_running, {})
        self.assertEqual(runner.tmux_sessions.get("mppi_nav_height_obstacle"), "$ext2:1999000002")

    def test_docker_exclusive_start_204_vs_304_over_real_unix_socket(self) -> None:
        """P1 Round-4 Regression: real AF_UNIX Docker Engine API stub distinguishing 204 (claimed) vs 304 (external, refused & never stopped)."""
        import http.server
        import socketserver
        from nav_ctl.cli import main as cli_main
        from nav_ctl.system_adapters import DockerAdapter

        sock_path = self.tmp_path / "fake_docker.sock"
        state = {
            "id": "deadbeef12345678",
            "running": False,
            "started_at": "0001-01-01T00:00:00Z",
            "race_304_on_start": True,
            "stop_calls": 0,
        }

        class _Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def do_GET(self):
                if self.path in (
                    "/containers/elevation_env/json",
                    f"/containers/{state['id']}/json",
                ):
                    payload = json.dumps(
                        {
                            "Id": state["id"],
                            "State": {
                                "Running": state["running"],
                                "StartedAt": state["started_at"],
                            },
                        }
                    ).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                    return
                self.send_response(404)
                self.end_headers()

            def do_POST(self):
                if self.path == f"/containers/{state['id']}/start":
                    if state["race_304_on_start"] or state["running"]:
                        # Simulate external start racing in between GET and POST -> Docker Engine returns 304!
                        state["running"] = True
                        state["started_at"] = "2026-12-10T22:00:00Z"
                        self.send_response(304)
                        self.end_headers()
                        return
                    state["running"] = True
                    state["started_at"] = "2026-12-10T23:40:00Z"
                    self.send_response(204)
                    self.end_headers()
                    return
                if self.path.startswith(f"/containers/{state['id']}/stop"):
                    state["stop_calls"] += 1
                    state["running"] = False
                    self.send_response(204)
                    self.end_headers()
                    return
                self.send_response(404)
                self.end_headers()

        class _UnixServer(socketserver.UnixStreamServer):
            allow_reuse_address = True

        srv = _UnixServer(str(sock_path), _Handler)
        srv_thread = threading.Thread(target=srv.serve_forever, daemon=True)
        srv_thread.start()

        old_sock_env = os.environ.get("MPPI_DOCKER_SOCKET")
        try:
            os.environ["MPPI_DOCKER_SOCKET"] = str(sock_path)

            # 1. StackManager.start() hits 304 race -> refuses claim, rolls back LIVO, NEVER stops external container!
            runner = FakeSystemRunner()
            probe = FakeRosProbe(runner)
            mgr = self._make_mgr(runner, probe)
            r_304 = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
            self.assertFalse(r_304.ok)
            self.assertEqual(r_304.code, "START_FAILED")
            self.assertIn("ALREADY_RUNNING_304", r_304.message)
            self.assertEqual(state["stop_calls"], 0, "External container was stopped after 304!")
            self.assertTrue(state["running"])
            self.assertNotIn("livo_system", runner.tmux_sessions)

            # 2. Timing helper CLI `_docker-start-exclusive` also rejects 304 (rc=1)!
            rc_304 = cli_main(
                [
                    "--project-root",
                    str(PROJECT_ROOT),
                    "--state-dir",
                    str(self.store.runtime_dir),
                    "_docker-start-exclusive",
                    "elevation_env",
                    "--socket",
                    str(sock_path),
                ]
            )
            self.assertEqual(rc_304, 1)
            self.assertEqual(state["stop_calls"], 0)

            # 3. Reset container to stopped + 204 normal start -> claims exact `<id>:<StartedAt>` token & stops by `<id>`!
            state["running"] = False
            state["race_304_on_start"] = False
            state["started_at"] = "0001-01-01T00:00:00Z"
            adapter = DockerAdapter(CommandRunner(), socket_path=str(sock_path))
            ok_204, tok_204, code_204 = adapter.start_container_exclusive("elevation_env")
            self.assertTrue(ok_204, code_204)
            self.assertEqual(code_204, "STARTED_204")
            self.assertEqual(tok_204, "deadbeef12345678:2026-12-10T23:40:00Z")

            ok_stop, msg_stop = adapter.stop_container(
                "elevation_env", expected_token=tok_204, require_token=True
            )
            self.assertTrue(ok_stop, msg_stop)
            self.assertEqual(state["stop_calls"], 1)
            self.assertFalse(state["running"])

            # 4. Timing helper CLI `_docker-start-exclusive` succeeds (rc=0) on 204!
            rc_204 = cli_main(
                [
                    "--project-root",
                    str(PROJECT_ROOT),
                    "--state-dir",
                    str(self.store.runtime_dir),
                    "_docker-start-exclusive",
                    "elevation_env",
                    "--socket",
                    str(sock_path),
                ]
            )
            self.assertEqual(rc_204, 0)
            self.assertTrue(state["running"])
        finally:
            if old_sock_env is None:
                os.environ.pop("MPPI_DOCKER_SOCKET", None)
            else:
                os.environ["MPPI_DOCKER_SOCKET"] = old_sock_env
            srv.shutdown()
            srv.server_close()

    def test_docker_204_followed_by_get_503_retains_pending_claim_and_recovers(self) -> None:
        """Round-5 Final Regression: POST 204 -> immediate GET 503 retains PENDING_VERIFY ID across rollback & stop, never stops blindly or reports STOPPED until verified (standard + timing)."""
        import http.server
        import io
        from contextlib import redirect_stdout
        import socketserver
        from nav_ctl.cli import main as cli_main

        sock_path = self.tmp_path / "fake_docker_503.sock"
        state = {
            "id": "cafe1234567890ab",
            "running": False,
            "started_at": "0001-01-01T00:00:00Z",
            "fail_get_after_start": True,
            "post_started": False,
            "stop_calls": 0,
        }

        class _Handler503(http.server.BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def do_GET(self):
                if self.path in (
                    "/containers/elevation_env/json",
                    f"/containers/{state['id']}/json",
                ):
                    if state["post_started"] and state["fail_get_after_start"]:
                        self.send_response(503)
                        self.end_headers()
                        return
                    payload = json.dumps(
                        {
                            "Id": state["id"],
                            "State": {
                                "Running": state["running"],
                                "StartedAt": state["started_at"],
                            },
                        }
                    ).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                    return
                self.send_response(404)
                self.end_headers()

            def do_POST(self):
                if self.path == f"/containers/{state['id']}/start":
                    if state["running"]:
                        self.send_response(304)
                        self.end_headers()
                        return
                    state["running"] = True
                    state["post_started"] = True
                    state["started_at"] = "2026-12-10T23:56:00Z"
                    self.send_response(204)
                    self.end_headers()
                    return
                if self.path.startswith(f"/containers/{state['id']}/stop"):
                    state["stop_calls"] += 1
                    state["running"] = False
                    self.send_response(204)
                    self.end_headers()
                    return
                self.send_response(404)
                self.end_headers()

        class _UnixServer(socketserver.UnixStreamServer):
            allow_reuse_address = True

        srv = _UnixServer(str(sock_path), _Handler503)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

        old_sock = os.environ.get("MPPI_DOCKER_SOCKET")
        try:
            os.environ["MPPI_DOCKER_SOCKET"] = str(sock_path)

            # 1. Standard 2.5D path: POST 204 succeeds, immediate GET returns 503!
            runner = FakeSystemRunner()
            probe = FakeRosProbe(runner)
            mgr = self._make_mgr(runner, probe)
            r_fail = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
            self.assertFalse(r_fail.ok)
            self.assertEqual(r_fail.code, "START_FAILED")
            # LIVO was rolled back, container was NOT blindly stopped, and PENDING_VERIFY token IS retained!
            self.assertNotIn("livo_system", runner.tmux_sessions)
            self.assertEqual(state["stop_calls"], 0)
            st1 = self.store.load()
            self.assertEqual(st1.phase, "FAULT")
            self.assertTrue(st1.owned.started_elevation_container)
            self.assertEqual(
                st1.owned.elevation_container_token,
                "PENDING_VERIFY:cafe1234567890ab:0001-01-01T00:00:00Z",
            )

            # 2. Ordinary stop() while GET is STILL 503 MUST NOT blindly stop or report STOPPED/IDLE!
            s_503 = mgr.stop()
            self.assertFalse(s_503.ok)
            self.assertEqual(s_503.code, "STOP_COMPLETED_WITH_FAULT")
            self.assertEqual(state["stop_calls"], 0)
            self.assertEqual(self.store.load().phase, "FAULT")
            self.assertTrue(self.store.load().owned.started_elevation_container)

            # 3. Identity mismatch on recovery (StartedAt unchanged == pre_started_at) MUST stay FAULT and NOT stop!
            state["fail_get_after_start"] = False
            state["started_at"] = "0001-01-01T00:00:00Z"
            s_mismatch = mgr.stop()
            self.assertFalse(s_mismatch.ok)
            self.assertEqual(state["stop_calls"], 0)
            self.assertEqual(self.store.load().phase, "FAULT")

            # 4. Docker recovers with genuine new StartedAt -> stop() verifies ID & stops by immutable ID -> STOPPED/IDLE!
            state["started_at"] = "2026-12-10T23:56:00Z"
            s_ok = mgr.stop()
            self.assertTrue(s_ok.ok, s_ok.message)
            self.assertEqual(state["stop_calls"], 1)
            self.assertFalse(state["running"])
            self.assertEqual(self.store.load().phase, "IDLE")
            self.assertFalse(self.store.load().owned.any_claimed())

            # 5. Timing shared helper `_docker-start-exclusive` on 204 -> GET 503 emits PENDING_VERIFY token + exits 1,
            #    and StackManager timing branch retains that PENDING_VERIFY claim in FAULT until recovery!
            state["running"] = False
            state["post_started"] = False
            state["started_at"] = "0001-01-01T00:00:00Z"
            state["fail_get_after_start"] = True
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc_t = cli_main(
                    [
                        "--project-root",
                        str(PROJECT_ROOT),
                        "--state-dir",
                        str(self.store.runtime_dir),
                        "_docker-start-exclusive",
                        "elevation_env",
                        "--socket",
                        str(sock_path),
                    ]
                )
            self.assertEqual(rc_t, 1)
            emitted = buf.getvalue()
            self.assertIn(
                "MPPI_CREATED_ELEV_TOKEN=PENDING_VERIFY:cafe1234567890ab:0001-01-01T00:00:00Z",
                emitted,
            )
            self.assertEqual(state["stop_calls"], 1)

            # Verify StackManager timing branch retains PENDING_VERIFY token when timing script emits it and exits 1!
            state["running"] = False
            state["post_started"] = False
            state["started_at"] = "0001-01-01T00:00:00Z"
            state["fail_get_after_start"] = True
            timing_prefix = self.tmp_path / "timing_prefix"
            (timing_prefix / "share/fast_livo").mkdir(parents=True)
            (timing_prefix / "share/fast_livo/FASTLIVO_BUILD_ID").write_text("build_test_01\n")

            class _Timing503Runner(FakeSystemRunner):
                def run(self, cmd, *, timeout=15.0, env=None, cwd=None) -> CmdResult:
                    argv = [str(c) for c in cmd]
                    if argv[0] == "/bin/bash" and "start_all_height_jump_timing.sh" in " ".join(argv):
                        ltok = self.add_tmux_session("livo_system_timing")
                        state["running"] = True
                        state["post_started"] = True
                        state["started_at"] = "2026-12-10T23:57:00Z"
                        return CmdResult(
                            1,
                            f"MPPI_CREATED_LIVO_TOKEN={ltok}\n"
                            "MPPI_CREATED_ELEV_TOKEN=PENDING_VERIFY:cafe1234567890ab:0001-01-01T00:00:00Z\n",
                            "[ERROR] STARTED_204_VERIFY_PENDING",
                        )
                    return super().run(cmd, timeout=timeout, env=env, cwd=cwd)

            t_runner = _Timing503Runner()
            t_probe = FakeRosProbe(t_runner)
            t_rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=t_runner, ros_probe=t_probe, min_free_gb=0.1)
            t_mgr = StackManager(
                PROJECT_ROOT,
                self.store,
                runner=t_runner,
                ros_probe=t_probe,
                recorder_mgr=t_rec,
                livo_dir=self.livo_dir,
                timing_prefix=timing_prefix,
                nav_stop_grace_s=0.15,
                livo_stop_grace_s=0.15,
            )
            r_tfail = t_mgr.start("height_jump", livo_mode="timing", livo_wait_s=0.02, elevation_wait_s=0.02)
            self.assertFalse(r_tfail.ok)
            self.assertNotIn("livo_system_timing", t_runner.tmux_sessions)
            self.assertTrue(self.store.load().owned.started_elevation_container)
            self.assertEqual(
                self.store.load().owned.elevation_container_token,
                "PENDING_VERIFY:cafe1234567890ab:0001-01-01T00:00:00Z",
            )
            # Docker recovers -> stop() verifies and stops container -> IDLE!
            state["fail_get_after_start"] = False
            s_t_ok = t_mgr.stop()
            self.assertTrue(s_t_ok.ok, s_t_ok.message)
            self.assertEqual(state["stop_calls"], 2)
            self.assertEqual(self.store.load().phase, "IDLE")
        finally:
            if old_sock is None:
                os.environ.pop("MPPI_DOCKER_SOCKET", None)
            else:
                os.environ["MPPI_DOCKER_SOCKET"] = old_sock
            srv.shutdown()
            srv.server_close()

    def test_unresolved_cmd_vel_endpoint_retries_without_relaxing_multi_pub_gate(self) -> None:
        """Round-4 DDS Discovery Regression: transient single _NODE_NAME_UNKNOWN_ retries cleanly; never passes while unresolved; multi-pub still aborts immediately."""
        runner = FakeSystemRunner()

        class _TransientUnresolvedProbe(FakeRosProbe):
            def __init__(self, r: FakeSystemRunner) -> None:
                super().__init__(r)
                self.readiness_polls = 0
                self.mode = "resolve_on_2nd"

            def snapshot(self, sample_topics=(), check_lifecycle=True, **kwargs):
                snap = super().snapshot(
                    sample_topics=sample_topics, check_lifecycle=check_lifecycle, **kwargs
                )
                if not check_lifecycle:
                    return snap
                self.readiness_polls += 1
                if self.mode == "resolve_on_2nd" and self.readiness_polls == 1:
                    snap.cmd_vel_publishers = [
                        PublisherEndpoint(
                            node_full_name="/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_",
                            endpoint_gid="aa00112233445566",
                            local_pids=[],
                        )
                    ]
                elif self.mode == "never_resolves":
                    snap.cmd_vel_publishers = [
                        PublisherEndpoint(
                            node_full_name="/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_",
                            endpoint_gid="aa00112233445566",
                            local_pids=[],
                        )
                    ]
                elif self.mode == "multi_with_unresolved":
                    snap.cmd_vel_publishers = [
                        PublisherEndpoint(
                            node_full_name="/keep_alive_zero",
                            endpoint_gid="aa00112233445566",
                            local_pids=[1234],
                        ),
                        PublisherEndpoint(
                            node_full_name="/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_",
                            endpoint_gid="ff99887766554433",
                            local_pids=[],
                        ),
                    ]
                return snap

        probe = _TransientUnresolvedProbe(runner)
        mgr = self._make_mgr(runner, probe)

        # 1. Transient _NODE_NAME_UNKNOWN_ on poll #1 resolves on poll #2 -> READY!
        r1 = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=4.0
        )
        self.assertTrue(r1.ok, r1.message)
        self.assertEqual(probe.readiness_polls, 2)
        mgr.stop()

        # 2. Unresolved endpoint that NEVER resolves MUST time out and roll back (NEVER READY)!
        probe.mode = "never_resolves"
        probe.readiness_polls = 0
        r2 = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=3.0
        )
        self.assertFalse(r2.ok)
        self.assertIn("身份暂未解析", r2.message)
        mgr.stop()

        # 3. 1 /keep_alive_zero + 1 _NODE_NAME_UNKNOWN_ MUST abort IMMEDIATELY on poll #1 (multi-pub gate never relaxed)!
        probe.mode = "multi_with_unresolved"
        probe.readiness_polls = 0
        r3 = mgr.start(
            "height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02, readiness_timeout_s=10.0
        )
        self.assertFalse(r3.ok)
        self.assertEqual(probe.readiness_polls, 1)
        self.assertIn("多个 /cmd_vel 发布端点", r3.message)
        mgr.stop()

    @patch("nav_ctl.ros_network.NAVIGATION_NETWORK", RosNetwork("94", "rmw_cyclonedds_cpp", "1"))
    def test_isolated_domain_no_chassis_real_tmux_cold_start_stop_and_bag_finalize(self) -> None:
        """End-to-end no-chassis cold start -> record -> stop-all -> detached bag verify on isolated TMUX_TMPDIR + ROS_DOMAIN_ID=94."""
        dds_xml = PROJECT_ROOT / "src/fishbot_navigation2/config/nav_sim_fastdds.xml"
        tmux_tmp = self.tmp_path / "tmux_sock"
        tmux_tmp.mkdir(mode=0o700)
        bags_override_root = self.tmp_path / "bags_root"
        bags_override_root.mkdir()

        # Write a small real ROS 2 no-chassis harness providing all 5 real Nav2 LifecycleNodes + Action CancelGoal + stamped topics
        harness_py = self.tmp_path / "mock_nav2_lifecycle_harness.py"
        harness_py.write_text(
            "import sys, time\n"
            "import rclpy\n"
            "from rclpy.executors import MultiThreadedExecutor\n"
            "from rclpy.lifecycle import LifecycleNode\n"
            "from rclpy.node import Node\n"
            "from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\n"
            "from action_msgs.srv import CancelGoal\n"
            "from geometry_msgs.msg import TransformStamped\n"
            "from grid_map_msgs.msg import GridMap\n"
            "from lifecycle_msgs.msg import Transition\n"
            "from nav_msgs.msg import OccupancyGrid, Odometry\n"
            "from sensor_msgs.msg import PointCloud2\n"
            "from tf2_msgs.msg import TFMessage\n"
            "\n"
            "rclpy.init()\n"
            "names = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']\n"
            "exec_ = MultiThreadedExecutor()\n"
            "nodes = []\n"
            "for n in names:\n"
            "    ln = LifecycleNode(n)\n"
            "    ln.trigger_configure()\n"
            "    ln.trigger_activate()\n"
            "    nodes.append(ln)\n"
            "    exec_.add_node(ln)\n"
            "pub_node = Node('sim_sensors_harness')\n"
            "pub_node.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', lambda req, resp: resp)\n"
            "pub_node.create_service(CancelGoal, '/follow_path/_action/cancel_goal', lambda req, resp: resp)\n"
            "latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)\n"
            "p_odom = pub_node.create_publisher(Odometry, '/aft_mapped_to_init', 10)\n"
            "p_elev = pub_node.create_publisher(GridMap, '/elevation_mapping_node/elevation_map', 10)\n"
            "p_hdiff = pub_node.create_publisher(OccupancyGrid, '/height_obstacle_layer/height_difference_map', 10)\n"
            "p_pc = pub_node.create_publisher(PointCloud2, '/cloud_registered', 10)\n"
            "p_lc = pub_node.create_publisher(OccupancyGrid, '/local_costmap/costmap', latched)\n"
            "p_gc = pub_node.create_publisher(OccupancyGrid, '/global_costmap/costmap', latched)\n"
            "p_map = pub_node.create_publisher(OccupancyGrid, '/map', latched)\n"
            "p_tf = pub_node.create_publisher(TFMessage, '/tf', 10)\n"
            "p_tfs = pub_node.create_publisher(TFMessage, '/tf_static', latched)\n"
            "st = TFMessage()\n"
            "ts_m = TransformStamped(); ts_m.header.frame_id='map'; ts_m.child_frame_id='camera_init'; ts_m.transform.rotation.w=1.0\n"
            "st.transforms.append(ts_m); p_tfs.publish(st); p_map.publish(OccupancyGrid())\n"
            "def tick():\n"
            "    now = pub_node.get_clock().now().to_msg()\n"
            "    od = Odometry(); od.header.stamp = now; od.header.frame_id='camera_init'; p_odom.publish(od)\n"
            "    gm = GridMap(); gm.header.stamp = now; gm.header.frame_id='map'; p_elev.publish(gm)\n"
            "    pc = PointCloud2(); pc.header.stamp = now; pc.header.frame_id='map'; p_pc.publish(pc)\n"
            "    hd = OccupancyGrid(); hd.header.stamp = now; p_hdiff.publish(hd)\n"
            "    lc = OccupancyGrid(); lc.header.stamp = now; p_lc.publish(lc)\n"
            "    gc = OccupancyGrid(); gc.header.stamp = now; p_gc.publish(gc)\n"
            "    tf = TFMessage(); td = TransformStamped(); td.header.stamp=now; td.header.frame_id='camera_init'; td.child_frame_id='base_link'; td.transform.rotation.w=1.0\n"
            "    tf.transforms.append(td); p_tf.publish(tf)\n"
            "pub_node.create_timer(0.1, tick)\n"
            "exec_.add_node(pub_node)\n"
            "try:\n"
            "    exec_.spin()\n"
            "except KeyboardInterrupt:\n"
            "    pass\n"
            "finally:\n"
            "    for nd in nodes + [pub_node]:\n"
            "        nd.destroy_node()\n"
            "    rclpy.try_shutdown()\n",
            encoding="utf-8",
        )

        class RealTmuxMockDockerRunner(CommandRunner):
            """Uses REAL tmux server in isolated TMUX_TMPDIR + REAL detached spawns; mocks ONLY docker and nav2 launch body."""

            def __init__(self, harness_path: Path, keep_zero_path: Path) -> None:
                self.docker_running: Dict[str, str] = {}
                self.harness_path = harness_path
                self.keep_zero_path = keep_zero_path

            def run(self, cmd, *, timeout=15.0, env=None, cwd=None) -> CmdResult:
                argv = [str(c) for c in cmd]
                if argv[0] == "docker":
                    sub = argv[1]
                    if sub == "inspect":
                        tok = self.docker_running.get("elevation_env")
                        if tok:
                            return CmdResult(0, f"true\t{tok}\n", "")
                        return CmdResult(0, "false\tstopped_elev:0\n", "")
                    if sub == "start-exclusive":
                        if "elevation_env" in self.docker_running:
                            return CmdResult(34, "", "ALREADY_RUNNING_304: elevation_env")
                        tok = "iso_cid_1:2026-12-10T23:00:00Z"
                        self.docker_running["elevation_env"] = tok
                        return CmdResult(0, f"{tok}\n", "")
                    if sub == "start":
                        self.docker_running["elevation_env"] = "iso_cid_1:2026-12-10T23:00:00Z"
                        return CmdResult(0, "elevation_env\n", "")
                    if sub == "stop":
                        self.docker_running.pop("elevation_env", None)
                        return CmdResult(0, "iso_cid_1\n", "")
                if argv[0] == "/bin/bash" and "start_navigation_session" in " ".join(argv):
                    # Create REAL tmux session atomically in isolated TMUX_TMPDIR hosting real lifecycle nodes + real keep_zero.py!
                    res = super().run(
                        [
                            "tmux",
                            "new-session",
                            "-d",
                            "-s",
                            "mppi_nav_height_obstacle",
                            "-n",
                            "main",
                            "-P",
                            "-F",
                            "#{session_id}:#{session_created}",
                            f"python3 {self.harness_path}",
                        ],
                        timeout=5.0,
                        env=env,
                        cwd=cwd,
                    )
                    if res.returncode != 0:
                        return res
                    tok = res.stdout.strip().splitlines()[0].strip()
                    sid = tok.split(":", 1)[0]
                    super().run(
                        [
                            "tmux",
                            "split-window",
                            "-h",
                            "-t",
                            f"{sid}:0.0",
                            f"python3 {self.keep_zero_path}",
                        ],
                        timeout=5.0,
                        env=env,
                        cwd=cwd,
                    )
                    return CmdResult(0, f"MPPI_CREATED_SESSION_TOKEN={tok}\n", "")
                return super().run(cmd, timeout=timeout, env=env, cwd=cwd)

        iso_env_keys = (
            "TMUX_TMPDIR",
            "TMUX",
            "ROS_DOMAIN_ID",
            "ROS_LOCALHOST_ONLY",
            "RMW_IMPLEMENTATION",
            "SKIP_DEFAULT_XML",
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            "MPPI_NAV_CTL_HEADLESS",
            "MPPI_NAV_CTL_LIVO_MOCK_PANES",
        )
        old_env = {k: os.environ.get(k) for k in iso_env_keys}
        try:
            os.environ["TMUX_TMPDIR"] = str(tmux_tmp)
            os.environ.pop("TMUX", None)
            os.environ["ROS_DOMAIN_ID"] = "94"
            os.environ["ROS_LOCALHOST_ONLY"] = "1"
            os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
            os.environ["MPPI_NAV_CTL_HEADLESS"] = "1"
            os.environ["MPPI_NAV_CTL_LIVO_MOCK_PANES"] = "1"

            runner = RealTmuxMockDockerRunner(
                harness_py, PROJECT_ROOT / "src/fishbot_navigation2/nodes/keep_zero.py"
            )
            real_probe = RosProbe(
                PROJECT_ROOT, ros_domain_id="94", rmw_implementation="rmw_cyclonedds_cpp"
            )
            rec_mgr = BagRecorderManager(
                PROJECT_ROOT, self.store, runner=runner, ros_probe=real_probe, min_free_gb=0.1
            )
            # Redirect bag output into temporary directory so repo stays clean!
            rec_mgr.toolkit_root = bags_override_root
            (bags_override_root / "config").mkdir(parents=True, exist_ok=True)
            (bags_override_root / "config" / "elevation_recording_topics.sh").write_text(
                (PROJECT_ROOT / "nav_experiment_toolkit/config/elevation_recording_topics.sh").read_text(
                    encoding="utf-8"
                ),
                encoding="utf-8",
            )

            mgr = StackManager(
                PROJECT_ROOT,
                self.store,
                runner=runner,
                ros_probe=real_probe,
                recorder_mgr=rec_mgr,
                livo_dir=self.livo_dir,
            )

            # 1. Cold start -> REAL tmux sessions + REAL 5 lifecycle nodes + REAL keep_zero.py PID & GID verified -> READY!
            res_start = mgr.start(
                "height_obstacle",
                livo_wait_s=0.1,
                elevation_wait_s=0.1,
                readiness_timeout_s=15.0,
            )
            self.assertTrue(res_start.ok, f"Cold start failed: {res_start.message} | {res_start.details}")
            st_ready = self.store.load()
            self.assertEqual(st_ready.phase, "READY")
            self.assertIsNotNone(st_ready.owned.nav_session_token)
            self.assertIsNotNone(st_ready.owned.livo_session_token)

            # 2. Start REAL managed rosbag recording in REAL mppi_bag_record tmux session!
            res_rec = rec_mgr.start_recording(tag="cold_iso")
            self.assertTrue(res_rec.ok, f"Record start failed: {res_rec.message}")
            bag_dir = Path(res_rec.bag_dir)
            time.sleep(1.5)

            # 3. Cold stop -> deactivates REAL lifecycle nodes, confirms continuous zero /cmd_vel, kills REAL tmux sessions by ID, detaches bag finalize!
            res_stop = mgr.stop()
            self.assertTrue(res_stop.ok, f"Cold stop failed: {res_stop.message} | {res_stop.details}")
            self.assertEqual(res_stop.stop_safety.deactivate_status, "deactivated")
            self.assertEqual(res_stop.stop_safety.cancel_status, "no_active_goal")
            self.assertTrue(res_stop.stop_safety.zero_cmd_observed)
            self.assertTrue(res_stop.stop_safety.sole_publisher_verified)
            self.assertEqual(self.store.load().phase, "IDLE")

            # 4. Wait up to 15s for detached `_finalize-bag-bg` worker to SIGINT real recorder, flush bag, and write 3-column report!
            report_json = bag_dir / "bag_check_report.json"
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline and not report_json.is_file():
                time.sleep(0.3)
            self.assertTrue(report_json.is_file(), f"Detached bag report not written in {bag_dir}")
            rep = json.loads(report_json.read_text(encoding="utf-8"))
            self.assertEqual(rep["file_integrity"]["verdict"], "PASS", rep["file_integrity"])
            self.assertEqual(rep["data_analyzability"]["verdict"], "PASS", rep["data_analyzability"])
            self.assertEqual(rep["anomaly_scan"]["verdict"], "INDETERMINATE", rep["anomaly_scan"])
            # Real isolated tmux server MUST have 0 remaining managed sessions!
            self.assertEqual(mgr.tmux.list_sessions(), [])
        finally:
            # Always clean up isolated tmux server
            subprocess.run(["tmux", "kill-server"], capture_output=True, check=False)
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v

    def test_desktop_shortcuts_installer_and_uninstaller(self) -> None:
        desk = self.tmp_path / "Desktop"
        desk.mkdir()
        # Seed legacy 6 shortcuts to verify installer cleans them up automatically
        for old_name in (
            "00-nav-status.desktop",
            "01-start-25d-height-obstacle.desktop",
            "02-start-25d-height-jump.desktop",
            "03-stop-all-navigation.desktop",
            "04-record-bag-start.desktop",
            "05-record-bag-stop-verify.desktop",
        ):
            (desk / old_name).write_text("[Desktop Entry]\nName=old\n", encoding="utf-8")

        installer = PROJECT_ROOT / "scripts" / "install_desktop_shortcuts.sh"
        # P2-1 Regression: if new panel launcher is missing/invalid, installer MUST fail WITHOUT deleting legacy stop icon!
        broken_root = self.tmp_path / "broken_proj"
        broken_root.mkdir()
        res_fail = subprocess.run(
            [
                "/bin/bash",
                str(installer),
                "--desktop-dir",
                str(desk),
                "--project-root",
                str(broken_root),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertNotEqual(res_fail.returncode, 0)
        self.assertTrue(
            (desk / "03-stop-all-navigation.desktop").is_file(),
            "Installer deleted legacy stop shortcut even though new panel installation failed!",
        )
        self.assertEqual(len(list(desk.glob("*.desktop"))), 6)

        # P2 Regression: when `gio` fails (no desktop trust write), installer MUST preserve
        # `03-stop-all-navigation.desktop` as fallback safety icon while installing the new panel!
        fake_bin_fail = self.tmp_path / "bin_gio_fail"
        fake_bin_fail.mkdir()
        (fake_bin_fail / "gio").write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
        (fake_bin_fail / "gio").chmod(0o755)
        env_gio_fail = os.environ.copy()
        env_gio_fail["PATH"] = f"{fake_bin_fail}:{env_gio_fail.get('PATH', '')}"

        res_gio_fail = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk)],
            capture_output=True,
            text=True,
            env=env_gio_fail,
            check=False,
        )
        self.assertEqual(res_gio_fail.returncode, 0, res_gio_fail.stderr)
        files_fail = sorted(p.name for p in desk.glob("*.desktop"))
        self.assertEqual(
            files_fail,
            ["03-stop-all-navigation.desktop", "MPPI-Navigation-Control-Panel.desktop"],
        )

        # When `gio` succeeds (desktop session trusted write OK), all legacy icons including 03 are pruned!
        fake_bin_ok = self.tmp_path / "bin_gio_ok"
        fake_bin_ok.mkdir()
        (fake_bin_ok / "gio").write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        (fake_bin_ok / "gio").chmod(0o755)
        env_gio_ok = os.environ.copy()
        env_gio_ok["PATH"] = f"{fake_bin_ok}:{env_gio_ok.get('PATH', '')}"

        res = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk)],
            capture_output=True,
            text=True,
            env=env_gio_ok,
            check=False,
        )
        self.assertEqual(res.returncode, 0, res.stderr)
        files = sorted(p.name for p in desk.glob("*.desktop"))
        self.assertEqual(files, ["MPPI-Navigation-Control-Panel.desktop"])
        panel_file = desk / "MPPI-Navigation-Control-Panel.desktop"
        panel_text = panel_file.read_text(encoding="utf-8")
        self.assertIn("Terminal=false", panel_text)
        self.assertIn("scripts/nav_panel.sh", panel_text)
        self.assertTrue(os.access(panel_file, os.X_OK))

        res_un = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk), "--uninstall"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res_un.returncode, 0, res_un.stderr)
        self.assertEqual(list(desk.glob("*.desktop")), [])

    def test_livo_stagger_interruptible_and_stop_timeline_logged(self) -> None:
        """LIVO 2s+2s pane stagger responds immediately to stop(), cleans up livo_system, and logs stop timing timeline."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=2.0,
        )

        old_mock = os.environ.get("MPPI_NAV_CTL_LIVO_MOCK_PANES")
        os.environ.pop("MPPI_NAV_CTL_LIVO_MOCK_PANES", None)
        start_out = {}
        try:
            th = threading.Thread(
                target=lambda: start_out.setdefault(
                    "res",
                    mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05),
                )
            )
            th.start()
            time.sleep(0.35)
            t_stop0 = time.monotonic()
            stop_res = mgr.stop()
            elapsed = time.monotonic() - t_stop0
            th.join(timeout=3.0)

            self.assertLess(elapsed, 1.8, "Stop must interrupt LIVO 2s+2s stagger promptly!")
            self.assertTrue(stop_res.ok, stop_res.message)
            self.assertEqual(start_out["res"].code, "INTERRUPTED_BY_STOP")
            self.assertEqual(runner.tmux_sessions, {})
            self.assertTrue(
                any("[停机分段耗时]" in d for d in stop_res.details),
                f"Missing stop timeline in details={stop_res.details}",
            )
            # Pane 2 (PCL) must NOT have been launched because stagger was interrupted after Pane 0
            pcl_cmds = [c for c in runner.commands if any("pcl_to_scan" in a for a in c)]
            self.assertEqual(pcl_cmds, [])

            # Regression: LIVO & Nav2 gnome-terminal attach MUST invoke `tmux attach-session -t <sid>`
            # directly WITHOUT `bash -c` / `bash -lc` (otherwise `$0`/`$1` tmux session IDs get expanded by bash!)
            mgr_fast = StackManager(
                PROJECT_ROOT,
                self.store,
                runner=runner,
                ros_probe=probe,
                recorder_mgr=rec,
                livo_dir=self.livo_dir,
                nav_stop_grace_s=0.15,
                livo_stop_grace_s=0.15,
                livo_pane_stagger_s=0.0,
            )
            old_headless = os.environ.get("MPPI_NAV_CTL_HEADLESS")
            os.environ.pop("MPPI_NAV_CTL_HEADLESS", None)
            try:
                runner.commands.clear()
                res_full = mgr_fast.start(
                    "height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0
                )
                self.assertTrue(res_full.ok, res_full.message)
                livo_gt = [
                    c for c in runner.commands if c and c[0] == "gnome-terminal" and "--title=LIVO SYSTEM" in c
                ]
                self.assertEqual(len(livo_gt), 1, f"Expected 1 LIVO gnome-terminal call, got {livo_gt}")
                self.assertNotIn("bash", livo_gt[0], f"LIVO gnome-terminal must not wrap $sid in bash -c: {livo_gt[0]}")
                self.assertIn("tmux", livo_gt[0])
                self.assertIn("attach-session", livo_gt[0])
                self.assertTrue(livo_gt[0][-1].startswith("$"), f"Expected $sid target, got {livo_gt[0]}")
                self.assertTrue(mgr_fast.stop().ok)
            finally:
                if old_headless is not None:
                    os.environ["MPPI_NAV_CTL_HEADLESS"] = old_headless

            nav_lib_text = (PROJECT_ROOT / "scripts/lib/navigation_session.bash").read_text(encoding="utf-8")
            self.assertIn('-- tmux attach-session -t "${session_target}"', nav_lib_text)
            self.assertNotIn('bash -lc "tmux attach-session -t ${session_target}"', nav_lib_text)
        finally:
            if old_mock is not None:
                os.environ["MPPI_NAV_CTL_LIVO_MOCK_PANES"] = old_mock

    def test_panel_controller_priority_stop_slow_source_diagnostics_and_slow_record_stop(self) -> None:
        """PanelController: stop is never queued behind slow start or slow record_stop; slow-source timeout retains last-probe evidence."""
        from nav_ctl.panel_ui import PanelController

        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = self._make_mgr(runner, probe)
        ctrl = PanelController(
            PROJECT_ROOT,
            self.store,
            stack_mgr=mgr,
            recorder_mgr=mgr.recorder_mgr,
            livo_wait_s=0.05,
            elevation_wait_s=0.05,
            readiness_timeout_s=3.0,
        )

        # 1. Slow source (future stamp / never fresh) times out cleanly and retains last-probe diagnostics in log & events
        probe.future_stamp_topics = {"/elevation_mapping_node/elevation_map"}
        self.assertTrue(ctrl.trigger_start("height_obstacle"))
        deadline = time.monotonic() + 6.0
        done_evt = None
        logs: List[str] = []
        while time.monotonic() < deadline and done_evt is None:
            try:
                kind, payload = ctrl.events.get(timeout=0.1)
                if kind == "log":
                    logs.append(str(payload))
                elif kind == "action_done" and payload.get("action") == "start":
                    done_evt = payload
            except Exception:
                pass
        self.assertIsNotNone(done_evt)
        self.assertFalse(done_evt["ok"])
        joined_logs = "\n".join(logs)
        self.assertIn("就绪等待超时", joined_logs)
        self.assertIn("末轮生命周期快照", joined_logs)
        self.assertIn("末轮话题快照 /elevation_mapping_node/elevation_map", joined_logs)
        probe.future_stamp_topics.clear()
        mgr.stop()

        # 2. Priority stop runs immediately even while slow record_stop is blocked waiting on recorder SIGINT!
        r_ok = mgr.start("height_obstacle", livo_wait_s=0.02, elevation_wait_s=0.02)
        self.assertTrue(r_ok.ok)
        rec_res = mgr.recorder_mgr.start_recording(tag="slow_rec_panel", skip_live_preflight=True)
        self.assertTrue(rec_res.ok)
        rec_bag_dir = Path(rec_res.bag_dir)
        runner.ignore_recorder_sigint = True

        # Start slow record_stop (blocks in recorder thread)
        self.assertTrue(ctrl.trigger_record_stop())
        time.sleep(0.15)
        # Fire priority stop_all -> MUST complete immediately without waiting for slow record_stop,
        # AND emit `bag_report_pending` clearing stale verdicts + watch detached report!
        t0 = time.monotonic()
        self.assertTrue(ctrl.trigger_stop())
        stop_done = None
        saw_pending = None
        while time.monotonic() - t0 < 3.0 and stop_done is None:
            try:
                kind, payload = ctrl.events.get(timeout=0.05)
                if kind == "bag_report_pending":
                    saw_pending = payload
                elif kind == "action_done" and payload.get("action") == "stop":
                    stop_done = payload
            except Exception:
                pass
        self.assertIsNotNone(stop_done, "Priority stop was blocked by slow record_stop!")
        self.assertTrue(stop_done["ok"])
        self.assertIsNotNone(saw_pending, "Panel did not clear stale previous bag verdict to pending!")
        self.assertIn("bag_check_report.json", saw_pending["report_path"])
        self.assertEqual(runner.docker_running, {})
        self.assertNotIn("mppi_nav_height_obstacle", runner.tmux_sessions)

        # Simulate detached _finalize-bag-bg writing bag_check_report.json -> watcher MUST emit bag_report!
        rec_bag_dir.mkdir(parents=True, exist_ok=True)
        (rec_bag_dir / "bag_check_report.json").write_text(
            json.dumps(
                {
                    "bag_dir": str(rec_bag_dir),
                    "checked_at": "2026-12-12T20:15:00+08:00",
                    "profile": "elevation",
                    "activity_mode": "static_idle",
                    "manifest_summary": {},
                    "file_integrity": {"verdict": "PASS", "summary": "ok", "items": [], "metrics": {}},
                    "data_analyzability": {"verdict": "WARN", "summary": "warn", "items": [], "metrics": {}},
                    "anomaly_scan": {"verdict": "INDETERMINATE", "summary": "ind", "items": [], "metrics": {}},
                }
            ),
            encoding="utf-8",
        )
        watched_report = None
        deadline_w = time.monotonic() + 3.0
        while time.monotonic() < deadline_w and watched_report is None:
            try:
                kind, payload = ctrl.events.get(timeout=0.1)
                if kind == "bag_report":
                    watched_report = payload
            except Exception:
                pass
        self.assertIsNotNone(watched_report, "Panel detached bag watcher failed to surface report!")
        self.assertEqual(watched_report.file_integrity.verdict, "PASS")
        self.assertEqual(watched_report.anomaly_scan.verdict, "INDETERMINATE")

        runner.ignore_recorder_sigint = False
        runner.tmux_sessions.pop("mppi_bag_record", None)

    def test_preflight_barrier_and_unscheduled_panel_start_invalidated_by_stop(self) -> None:
        """P1-1 Regression: stop() completing during start preflight OR before UI start thread runs invalidates stale start."""
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=0.0,
        )

        # Case A: Pause StackManager.start() right BEFORE _detect_live_conflicts -> STOP completes IDLE -> release START!
        entered_preflight = threading.Event()
        release_preflight = threading.Event()
        orig_detect = mgr._detect_live_conflicts

        def _gated_detect(network) -> tuple[str, List[str]]:
            entered_preflight.set()
            release_preflight.wait(timeout=5.0)
            return orig_detect(network)

        mgr._detect_live_conflicts = _gated_detect  # type: ignore[method-assign]
        stale_out: Dict[str, Any] = {}
        th = threading.Thread(
            target=lambda: stale_out.setdefault(
                "res",
                mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0),
            )
        )
        th.start()
        self.assertTrue(entered_preflight.wait(timeout=3.0))

        res_stop = mgr.stop()
        self.assertTrue(res_stop.ok, res_stop.message)
        self.assertEqual(self.store.load().phase, "IDLE")

        release_preflight.set()
        th.join(timeout=5.0)
        self.assertFalse(th.is_alive())
        self.assertFalse(stale_out["res"].ok)
        self.assertEqual(stale_out["res"].code, "INTERRUPTED_BY_STOP")
        self.assertEqual(self.store.load().phase, "IDLE")
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})

        # Restore normal preflight: a NEW explicit start after STOPPED MUST succeed!
        mgr._detect_live_conflicts = orig_detect  # type: ignore[method-assign]
        res_new = mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0)
        self.assertTrue(res_new.ok, res_new.message)
        self.assertEqual(self.store.load().phase, "READY")
        self.assertTrue(mgr.stop().ok)

        # Case B: Same preflight barrier on start_nav_session_only("draw")!
        entered_nav_pre = threading.Event()
        release_nav_pre = threading.Event()
        orig_list_tmux = mgr.tmux.list_sessions_tristate

        def _gated_list_tmux():
            entered_nav_pre.set()
            release_nav_pre.wait(timeout=5.0)
            return orig_list_tmux()

        mgr.tmux.list_sessions_tristate = _gated_list_tmux  # type: ignore[method-assign]
        nav_stale: Dict[str, Any] = {}
        th_nav = threading.Thread(
            target=lambda: nav_stale.setdefault(
                "res", mgr.start_nav_session_only("draw", readiness_timeout_s=3.0)
            )
        )
        th_nav.start()
        self.assertTrue(entered_nav_pre.wait(timeout=3.0))

        # Restore tmux list before stop runs so stop doesn't hit the barrier itself
        mgr.tmux.list_sessions_tristate = orig_list_tmux  # type: ignore[method-assign]
        res_stop2 = mgr.stop()
        self.assertTrue(res_stop2.ok, res_stop2.message)
        self.assertEqual(self.store.load().phase, "IDLE")

        release_nav_pre.set()
        th_nav.join(timeout=5.0)
        self.assertFalse(nav_stale["res"].ok)
        self.assertEqual(nav_stale["res"].code, "INTERRUPTED_BY_STOP")
        self.assertEqual(runner.tmux_sessions, {})

        # New explicit start_nav_session_only("draw") MUST succeed after STOPPED!
        res_draw_new = mgr.start_nav_session_only("draw", readiness_timeout_s=3.0)
        self.assertTrue(res_draw_new.ok, res_draw_new.message)
        self.assertTrue(mgr.stop().ok)

        # Case C: PanelController unscheduled start thread window (start thread pauses BEFORE calling mgr.start!)
        from nav_ctl.panel_ui import PanelController

        ctrl = PanelController(
            PROJECT_ROOT,
            self.store,
            stack_mgr=mgr,
            recorder_mgr=rec,
            livo_wait_s=0.0,
            elevation_wait_s=0.0,
            readiness_timeout_s=3.0,
        )
        entered_ui_worker = threading.Event()
        release_ui_worker = threading.Event()
        orig_start = mgr.start

        def _delayed_start(*args, **kwargs):
            entered_ui_worker.set()
            release_ui_worker.wait(timeout=5.0)
            return orig_start(*args, **kwargs)

        mgr.start = _delayed_start  # type: ignore[method-assign]
        self.assertTrue(ctrl.trigger_start("height_obstacle"))
        self.assertTrue(entered_ui_worker.wait(timeout=3.0))

        # Click STOP -> bump_stop_epoch runs synchronously -> stop completes IDLE!
        ctrl.trigger_stop()
        stop_ev = None
        dl = time.monotonic() + 4.0
        while time.monotonic() < dl and stop_ev is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                if k == "action_done" and p.get("action") == "stop":
                    stop_ev = p
            except Exception:
                pass
        self.assertIsNotNone(stop_ev)
        self.assertTrue(stop_ev["ok"])
        self.assertEqual(self.store.load().phase, "IDLE")

        # Now release delayed UI start thread -> MUST see stale ticket_epoch and abort with 0 resources!
        release_ui_worker.set()
        start_ev = None
        dl2 = time.monotonic() + 4.0
        while time.monotonic() < dl2 and start_ev is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                if k == "action_done" and p.get("action") == "start":
                    start_ev = p
            except Exception:
                pass
        self.assertIsNotNone(start_ev)
        self.assertFalse(start_ev["ok"])
        self.assertEqual(start_ev["code"], "INTERRUPTED_BY_STOP")
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})
        self.assertEqual(self.store.load().phase, "IDLE")

        # Restore mgr.start -> fresh UI start after STOPPED MUST succeed!
        mgr.start = orig_start  # type: ignore[method-assign]
        self.assertTrue(ctrl.trigger_start("height_obstacle"))
        start_ev2 = None
        dl3 = time.monotonic() + 4.0
        while time.monotonic() < dl3 and start_ev2 is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                if k == "action_done" and p.get("action") == "start":
                    start_ev2 = p
            except Exception:
                pass
        self.assertIsNotNone(start_ev2)
        self.assertTrue(start_ev2["ok"])
        self.assertEqual(self.store.load().phase, "READY")

    def test_stop_under_held_transition_lock_and_transient_enospc_epoch_bump(self) -> None:
        """P1 Round-2 Fault Injection Regression:
        1. Real flock holding transition.lock: PanelController.trigger_stop returns fast (<0.5s), NEVER drops stop,
           still tears down all 3 resources, and latches fault (no fake success).
        2. Transient ENOSPC on initial bump_stop_epoch only: stop STILL persists advanced stop_epoch before STOPPED,
           invalidating preflight-paused stale start; new explicit start succeeds.
        3. Persistent ENOSPC during stop + recovery via clear_fault=True advances stop_epoch so pre-fault start stays dead.
        """
        import errno
        import fcntl
        from nav_ctl.panel_ui import PanelController

        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=0.0,
        )
        ctrl = PanelController(
            PROJECT_ROOT,
            self.store,
            stack_mgr=mgr,
            recorder_mgr=rec,
            livo_wait_s=0.0,
            elevation_wait_s=0.0,
            readiness_timeout_s=3.0,
        )

        # --- Subtest 1: Real flock holding transition.lock on a READY stack ---
        r0 = mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0)
        self.assertTrue(r0.ok, r0.message)
        self.assertEqual(self.store.load().phase, "READY")

        lock_fd = os.open(str(self.store.lock_path), os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            t_click = time.monotonic()
            ret = ctrl.trigger_stop()
            click_dt = time.monotonic() - t_click
            self.assertTrue(ret)
            self.assertLess(click_dt, 0.5, f"UI trigger_stop blocked {click_dt:.2f}s on held transition.lock!")

            stop_done = None
            dl = time.monotonic() + 6.0
            while time.monotonic() < dl and stop_done is None:
                try:
                    k, p = ctrl.events.get(timeout=0.05)
                    if k == "action_done" and p.get("action") == "stop":
                        stop_done = p
                except Exception:
                    pass
            self.assertIsNotNone(stop_done, "panel-stop-priority thread never finished under held transition.lock!")
            # All 3 managed resources MUST be torn down despite held lock!
            self.assertEqual(runner.tmux_sessions, {})
            self.assertEqual(runner.docker_running, {})
            # Must NOT swallow lock fault into fake success!
            self.assertFalse(stop_done["ok"])
            self.assertEqual(stop_done["code"], "STOP_COMPLETED_WITH_FAULT")
            self.assertTrue(self.store.has_fault_latch())
        finally:
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_UN)
            finally:
                os.close(lock_fd)

        # Clean recovery stop after lock release -> advances stop_epoch & returns IDLE, then new start works!
        ep_before_rec = self.store.load().stop_epoch
        r_rec = mgr.stop()
        self.assertTrue(r_rec.ok, r_rec.message)
        self.assertGreater(self.store.load().stop_epoch, ep_before_rec)
        self.assertEqual(self.store.load().phase, "IDLE")
        r_after_rec = mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0)
        self.assertTrue(r_after_rec.ok, r_after_rec.message)
        self.assertTrue(mgr.stop().ok)

        # --- Subtest 2: Transient ENOSPC ONLY on initial bump_stop_epoch save ---
        entered_pre = threading.Event()
        release_pre = threading.Event()
        orig_detect = mgr._detect_live_conflicts

        def _gated_detect(network):
            entered_pre.set()
            release_pre.wait(timeout=5.0)
            return orig_detect(network)

        mgr._detect_live_conflicts = _gated_detect  # type: ignore[method-assign]
        stale_out: Dict[str, Any] = {}
        th = threading.Thread(
            target=lambda: stale_out.setdefault(
                "res",
                mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0),
            )
        )
        th.start()
        self.assertTrue(entered_pre.wait(timeout=3.0))

        ep_pre = self.store.load().stop_epoch
        orig_save = self.store.save
        save_calls = {"n": 0}

        def _fail_first_save_enospc(state_obj):
            save_calls["n"] += 1
            if save_calls["n"] == 1:
                raise OSError(errno.ENOSPC, "No space left on device")
            return orig_save(state_obj)

        self.store.save = _fail_first_save_enospc  # type: ignore[method-assign]
        try:
            res_stop_t = mgr.stop()
        finally:
            self.store.save = orig_save  # type: ignore[method-assign]

        self.assertTrue(res_stop_t.ok, res_stop_t.message)
        self.assertEqual(self.store.load().phase, "IDLE")
        # stop_epoch MUST have been persisted to ep_pre + 1 even though initial bump_stop_epoch hit ENOSPC!
        self.assertGreater(self.store.load().stop_epoch, ep_pre)

        release_pre.set()
        th.join(timeout=5.0)
        self.assertFalse(stale_out["res"].ok)
        self.assertEqual(stale_out["res"].code, "INTERRUPTED_BY_STOP")
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})

        # Restore preflight & verify a NEW explicit start succeeds!
        mgr._detect_live_conflicts = orig_detect  # type: ignore[method-assign]
        r_new2 = mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0)
        self.assertTrue(r_new2.ok, r_new2.message)
        self.assertTrue(mgr.stop().ok)

        # --- Subtest 3: Persistent ENOSPC during stop + failed clear_fault attempt (still ENOSPC) ---
        # Exact Codex counterexample:
        #   old start paused at preflight -> stop fails ENOSPC (latch=True) -> start(clear_fault=True)
        #   ALSO hits ENOSPC -> latch MUST remain True -> storage recovers -> release old start directly
        #   (NO intermediate stop!) -> MUST be rejected with 0 resources!
        entered_pre3 = threading.Event()
        release_pre3 = threading.Event()

        def _gated_detect3(network):
            entered_pre3.set()
            release_pre3.wait(timeout=5.0)
            return orig_detect(network)

        mgr._detect_live_conflicts = _gated_detect3  # type: ignore[method-assign]
        stale_out3: Dict[str, Any] = {}
        th3 = threading.Thread(
            target=lambda: stale_out3.setdefault(
                "res",
                mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0),
            )
        )
        th3.start()
        self.assertTrue(entered_pre3.wait(timeout=3.0))

        ep_pre3 = self.store.load().stop_epoch

        def _always_enospc(_state_obj):
            raise OSError(errno.ENOSPC, "No space left on device")

        self.store.save = _always_enospc  # type: ignore[method-assign]
        try:
            res_stop_enospc = mgr.stop()
            self.assertFalse(res_stop_enospc.ok)
            self.assertEqual(res_stop_enospc.code, "STOP_COMPLETED_WITH_FAULT")
            self.assertTrue(self.store.has_fault_latch())

            # Attempt --clear-fault start WHILE disk is STILL full -> raises ENOSPC, MUST NOT clear fault_latch!
            mgr._detect_live_conflicts = orig_detect  # type: ignore[method-assign]
            with self.assertRaises(OSError):
                mgr.start(
                    "height_obstacle",
                    clear_fault=True,
                    livo_wait_s=0.0,
                    elevation_wait_s=0.0,
                    readiness_timeout_s=3.0,
                )
            self.assertTrue(
                self.store.has_fault_latch(),
                "Failed clear_fault=True start cleared fault_latch before persisting new stop_epoch!",
            )
        finally:
            self.store.save = orig_save  # type: ignore[method-assign]

        # Storage recovers -> release old pre-fault start DIRECTLY (NO intermediate stop!) -> MUST be blocked with 0 resources!
        release_pre3.set()
        th3.join(timeout=5.0)
        self.assertFalse(stale_out3["res"].ok)
        self.assertIn(stale_out3["res"].code, ("FAULT_LATCHED", "INTERRUPTED_BY_STOP"))
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})

        # Now explicit recovery via start(clear_fault=True) with healthy disk advances stop_epoch & succeeds;
        # a concurrent pre-fault ticket released directly (NO intermediate stop) is ALSO rejected!
        entered_pre4 = threading.Event()
        release_pre4 = threading.Event()

        def _gated_detect4(network):
            # Simulate preflight already succeeded BEFORE r_cf started, then paused right before short_lock!
            res_empty = orig_detect(network)
            entered_pre4.set()
            release_pre4.wait(timeout=5.0)
            return res_empty

        mgr._detect_live_conflicts = _gated_detect4  # type: ignore[method-assign]
        stale_out4: Dict[str, Any] = {}
        th4 = threading.Thread(
            target=lambda: stale_out4.setdefault(
                "res",
                mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0),
            )
        )
        th4.start()
        self.assertTrue(entered_pre4.wait(timeout=3.0))

        mgr._detect_live_conflicts = orig_detect  # type: ignore[method-assign]
        r_cf = mgr.start(
            "height_obstacle",
            clear_fault=True,
            livo_wait_s=0.0,
            elevation_wait_s=0.0,
            readiness_timeout_s=3.0,
        )
        self.assertTrue(r_cf.ok, r_cf.message)
        self.assertGreater(self.store.load().stop_epoch, ep_pre3)

        # Release stale pre-fault start directly (no intermediate stop) -> rejected by epoch mismatch!
        release_pre4.set()
        th4.join(timeout=5.0)
        self.assertFalse(stale_out4["res"].ok)
        self.assertEqual(stale_out4["res"].code, "INTERRUPTED_BY_STOP")
        self.assertTrue(mgr.stop().ok)

    def test_isolated_domain_lifecycle_deactivate_already_inactive_and_autostart_race(self) -> None:
        """Real ROS 2 test (ROS_DOMAIN_ID=95): terminal finalized seal, late activation INSIDE zero-vel window, and unsealed mid-start separation!"""
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "95"
        env["ROS_LOCALHOST_ONLY"] = "0"
        env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        env.pop("SKIP_DEFAULT_XML", None)
        env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)

        lc_script = self.tmp_path / "lc_race_nodes.py"
        lc_script.write_text(
            "import sys, threading, time\n"
            "import rclpy\n"
            "from rclpy.executors import MultiThreadedExecutor\n"
            "from rclpy.lifecycle import LifecycleNode\n"
            "from rclpy.node import Node\n"
            "from lifecycle_msgs.msg import State, Transition\n"
            "from lifecycle_msgs.srv import ChangeState, GetState\n"
            "mode = sys.argv[1]\n"
            "rclpy.init()\n"
            "exec_ = MultiThreadedExecutor()\n"
            "nodes = []\n"
            "if mode == 'unconfigured':\n"
            "    nodes = [LifecycleNode('bt_navigator'), LifecycleNode('controller_server')]\n"
            "elif mode in ('late_zero_window_activate', 'unsealed_refuse_shutdown'):\n"
            "    class StubLC(Node):\n"
            "        def __init__(self, name):\n"
            "            super().__init__(name)\n"
            "            self.state_id = State.PRIMARY_STATE_INACTIVE\n"
            "            self.state_label = 'inactive'\n"
            "            self.get_calls = 0\n"
            "            self.deact_calls = 0\n"
            "            self.create_service(GetState, f'/{name}/get_state', self._on_get)\n"
            "            self.create_service(ChangeState, f'/{name}/change_state', self._on_chg)\n"
            "        def _on_get(self, req, resp):\n"
            "            self.get_calls += 1\n"
            "            # In late_zero_window_activate, stay inactive through pre-window polls (1..2),\n"
            "            # then flip ACTIVE during the zero-velocity observation window!\n"
            "            if mode == 'late_zero_window_activate' and self.get_calls == 3:\n"
            "                self.state_id = State.PRIMARY_STATE_ACTIVE\n"
            "                self.state_label = 'active'\n"
            "            resp.current_state.id = self.state_id\n"
            "            resp.current_state.label = self.state_label\n"
            "            return resp\n"
            "        def _on_chg(self, req, resp):\n"
            "            tid = req.transition.id\n"
            "            if tid == Transition.TRANSITION_DEACTIVATE and self.state_label == 'active':\n"
            "                self.deact_calls += 1\n"
            "                resp.success = False\n"
            "                return resp\n"
            "            # Refuse SHUTDOWN so node is NOT terminally finalized (unpaused autostart gap!)\n"
            "            resp.success = False\n"
            "            return resp\n"
            "    nodes = [StubLC('bt_navigator'), StubLC('controller_server')]\n"
            "for nd in nodes:\n"
            "    exec_.add_node(nd)\n"
            "try:\n"
            "    exec_.spin()\n"
            "except KeyboardInterrupt:\n"
            "    pass\n"
            "finally:\n"
            "    for nd in nodes:\n"
            "        nd.destroy_node()\n"
            "    rclpy.try_shutdown()\n",
            encoding="utf-8",
        )

        keep_zero_py = PROJECT_ROOT / "src/fishbot_navigation2/nodes/keep_zero.py"
        probe = RosProbe(PROJECT_ROOT, ros_domain_id="95", rmw_implementation="rmw_cyclonedds_cpp")

        # Subtest A: real LifecycleNodes in unconfigured -> sealed irreversibly to terminal `finalized`!
        p_kz = subprocess.Popen(
            ["python3", str(keep_zero_py)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        p_lc = subprocess.Popen(
            ["python3", str(lc_script), "unconfigured"],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        try:
            time.sleep(0.9)
            out_a = probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=True,
                deactivate_lifecycle=True,
                cancel_timeout_s=0.4,
                zero_hold_s=0.35,
                observe_timeout_s=2.0,
            )
            self.assertEqual(out_a.deactivate_status, "finalized_sealed", out_a.notes)
            self.assertTrue(out_a.zero_cmd_observed, out_a.notes)
            self.assertTrue(out_a.sole_publisher_verified, out_a.notes)
            snap_a = probe.snapshot(sample_topics=(), check_lifecycle=True)
            self.assertEqual(snap_a.lifecycle_states.get("bt_navigator"), "finalized")
            self.assertEqual(snap_a.lifecycle_states.get("controller_server"), "finalized")
        finally:
            for p in (p_lc, p_kz):
                p.terminate()
                try:
                    p.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    p.kill()

        # Subtest B (Codex P1-2 Counterexample #1): nodes flip ACTIVE during zero-velocity observation window!
        # Probe MUST detect late_activation, NEVER claim already_inactive/deactivated, and reject zero_cmd_observed!
        p_kz2 = subprocess.Popen(
            ["python3", str(keep_zero_py)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        p_lc2 = subprocess.Popen(
            ["python3", str(lc_script), "late_zero_window_activate"],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        try:
            time.sleep(0.9)
            out_b = probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=False,
                deactivate_lifecycle=True,
                cancel_timeout_s=0.4,
                zero_hold_s=0.35,
                observe_timeout_s=1.2,
            )
            self.assertTrue(out_b.late_activation_detected, out_b.notes)
            self.assertEqual(out_b.deactivate_status, "late_activation_unsealed", out_b.notes)
            self.assertFalse(out_b.zero_cmd_observed, out_b.notes)
        finally:
            for p in (p_lc2, p_kz2):
                p.terminate()
                try:
                    p.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    p.kill()

        # Subtest C (Codex P1-2 Counterexample #2): unpaused inactive nodes refusing SHUTDOWN (gap before teardown)
        # MUST return `unsealed_mid_start`, AND StackManager.stop() MUST immediately tear down verified instances
        # while explicitly separating process_teardown_ok=True from stop_control_verified=False!
        p_kz3 = subprocess.Popen(
            ["python3", str(keep_zero_py)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        p_lc3 = subprocess.Popen(
            ["python3", str(lc_script), "unsealed_refuse_shutdown"],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        try:
            time.sleep(0.9)
            out_c = probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=False,
                deactivate_lifecycle=True,
                cancel_timeout_s=0.4,
                zero_hold_s=0.35,
                observe_timeout_s=1.2,
            )
            self.assertEqual(out_c.deactivate_status, "unsealed_mid_start", out_c.notes)
        finally:
            for p in (p_lc3, p_kz3):
                p.terminate()
                try:
                    p.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    p.kill()

        # Verify StackManager.stop() converges teardown immediately & separates process exit vs unverified stop control!
        runner = FakeSystemRunner()
        fake_probe = FakeRosProbe(runner)
        rec = BagRecorderManager(PROJECT_ROOT, self.store, runner=runner, ros_probe=fake_probe, min_free_gb=0.1)
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=fake_probe,
            recorder_mgr=rec,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=0.0,
        )
        self.assertTrue(
            mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0).ok
        )
        fake_probe.deactivate_status = "unsealed_mid_start"
        res_unsealed = mgr.stop()
        self.assertFalse(res_unsealed.ok)
        self.assertEqual(res_unsealed.code, "STOP_COMPLETED_WITH_FAULT")
        self.assertIsNotNone(res_unsealed.stop_safety)
        self.assertTrue(res_unsealed.stop_safety.process_teardown_ok)
        self.assertFalse(res_unsealed.stop_safety.stop_control_verified)
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})
        joined = "\n".join(res_unsealed.details)
        self.assertIn("[停机结果-进程退出] 已退出", joined)
        self.assertIn("[停机结果-停控核实] 停控未核实", joined)

    def test_isolated_domain_live_ros2_sole_vs_duplicate_keep_zero(self) -> None:
        """Live ROS 2 integration test on isolated ROS_DOMAIN_ID=93: sole GID vs duplicate /keep_alive_zero GIDs & service_missing."""
        dds_xml = PROJECT_ROOT / "src/fishbot_navigation2/config/nav_sim_fastdds.xml"
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "93"
        env["ROS_LOCALHOST_ONLY"] = "0"
        env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        if dds_xml.is_file():
            env["SKIP_DEFAULT_XML"] = "1"
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(dds_xml)

        keep_zero_py = PROJECT_ROOT / "src/fishbot_navigation2/nodes/keep_zero.py"
        proc1 = subprocess.Popen(
            ["python3", str(keep_zero_py)],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
        proc2: Optional[subprocess.Popen] = None
        old_env = {
            k: os.environ.get(k)
            for k in (
                "ROS_DOMAIN_ID",
                "ROS_LOCALHOST_ONLY",
                "RMW_IMPLEMENTATION",
                "SKIP_DEFAULT_XML",
                "FASTRTPS_DEFAULT_PROFILES_FILE",
            )
        }
        try:
            for k in old_env:
                if k in env:
                    os.environ[k] = env[k]
            time.sleep(0.9)
            probe = RosProbe(PROJECT_ROOT, ros_domain_id="93", rmw_implementation="rmw_fastrtps_cpp")

            # 1. Single keep_zero.py -> sole GID verified, service_missing distinguished when expect_nav_services=True
            snap1 = probe.snapshot(
                sample_topics=("/cmd_vel",), sample_window_s=0.7, check_lifecycle=False
            )
            self.assertTrue(snap1.probe_ok, snap1.error)
            self.assertEqual(snap1.cmd_vel_endpoint_count, 1)
            self.assertTrue(snap1.has_sole_expected_cmd_vel_publisher)
            self.assertTrue(snap1.cmd_vel_publishers[0].endpoint_gid)

            safety1 = probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=True,
                deactivate_lifecycle=False,
                cancel_timeout_s=0.4,
                zero_hold_s=0.35,
                observe_timeout_s=1.8,
            )
            self.assertEqual(safety1.cancel_status, "service_missing")
            self.assertTrue(safety1.sole_publisher_verified)
            self.assertTrue(safety1.zero_cmd_observed, safety1.notes)

            # 2. Spawn SECOND keep_zero.py -> 2 distinct GIDs detected, sole publisher check MUST FAIL!
            proc2 = subprocess.Popen(
                ["python3", str(keep_zero_py)],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                close_fds=True,
            )
            snap2 = None
            for _ in range(4):
                time.sleep(0.8)
                snap2 = probe.snapshot(sample_topics=(), sample_window_s=0.4, check_lifecycle=False)
                if snap2.probe_ok and snap2.cmd_vel_endpoint_count >= 2:
                    break
            self.assertIsNotNone(snap2)
            self.assertTrue(snap2.probe_ok, snap2.error)
            self.assertEqual(snap2.cmd_vel_endpoint_count, 2)
            self.assertTrue(snap2.duplicate_expected_cmd_vel_publishers)
            self.assertFalse(snap2.has_sole_expected_cmd_vel_publisher)
            self.assertNotEqual(
                snap2.cmd_vel_publishers[0].endpoint_gid,
                snap2.cmd_vel_publishers[1].endpoint_gid,
            )

            safety2 = probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=False,
                deactivate_lifecycle=False,
                zero_hold_s=0.30,
                observe_timeout_s=1.2,
            )
            self.assertFalse(safety2.sole_publisher_verified)
            self.assertFalse(safety2.zero_cmd_observed)
        finally:
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v
            for p in (proc2, proc1):
                if p is not None:
                    p.terminate()
                    try:
                        p.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        p.kill()


    def test_recording_ready_gate_three_column_decoupled_rollback_and_partial_fault_recovery(self) -> None:
        """End-to-end robustness regression covering Codex field-log acceptance set:
        1. STARTING / zero-frame blocks standard recording (STACK_NOT_READY / PREFLIGHT_NO_MESSAGES), emits persistent banner & '未生成',
           and readiness timeout rolls back with structured category `readiness_timeout`.
        2. READY -> start_recording -> stop_recording populates 3-column report while navigation stack stays READY (0 stack teardown).
        3. Recoverable crashed recorder (tmux absent, lease+bag present) is detected by status() and cleanly finalized.
        4. Rollback hands off ONLY a recorder matching exact `stack_run_id` without waiting on verification.
        5. Partial deactivate (controller_server timeout) retains FAULT with separated UI banner; 2nd stop clears latch & advances stop_epoch.
        """
        from nav_ctl.panel_ui import PanelController

        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        rec_mgr = BagRecorderManager(
            PROJECT_ROOT, self.store, runner=runner, ros_probe=probe, min_free_gb=0.1
        )
        rec_mgr.toolkit_root = self.tmp_path / "bags_toolkit_robust"
        (rec_mgr.toolkit_root / "config").mkdir(parents=True, exist_ok=True)
        (rec_mgr.toolkit_root / "config" / "elevation_recording_topics.sh").write_text(
            (PROJECT_ROOT / "nav_experiment_toolkit/config/elevation_recording_topics.sh").read_text(
                encoding="utf-8"
            ),
            encoding="utf-8",
        )
        mgr = StackManager(
            PROJECT_ROOT,
            self.store,
            runner=runner,
            ros_probe=probe,
            recorder_mgr=rec_mgr,
            livo_dir=self.livo_dir,
            nav_stop_grace_s=0.15,
            livo_stop_grace_s=0.15,
            livo_pane_stagger_s=0.0,
        )
        ctrl = PanelController(
            PROJECT_ROOT,
            self.store,
            stack_mgr=mgr,
            recorder_mgr=rec_mgr,
            livo_wait_s=0.0,
            elevation_wait_s=0.0,
            readiness_timeout_s=3.0,
        )

        # 1. Recording in IDLE is rejected with STACK_NOT_READY -> persistent rec_banner + bag_report_none("未生成")
        self.assertTrue(ctrl.trigger_record_start(tag="idle_try"))
        evs1 = []
        dl1 = time.monotonic() + 3.0
        done1 = None
        while time.monotonic() < dl1 and done1 is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                evs1.append((k, p))
                if k == "action_done" and p.get("action") == "record_start":
                    done1 = p
            except Exception:
                pass
        self.assertIsNotNone(done1)
        self.assertFalse(done1["ok"])
        self.assertEqual(done1["code"], "STACK_NOT_READY")
        self.assertTrue(
            any(k == "rec_banner" and "STACK_NOT_READY" in p["text"] for k, p in evs1), evs1
        )
        self.assertTrue(
            any(k == "bag_report_none" and p["label"] == "未生成" for k, p in evs1), evs1
        )

        # Start with unready topic -> during STARTING, standard record_start is rejected (STACK_NOT_READY),
        # and readiness timeout rolls back with structured category `readiness_timeout` + persistent nav_banner!
        probe.future_stamp_topics = {"/elevation_mapping_node/elevation_map"}
        self.assertTrue(ctrl.trigger_start("height_obstacle"))
        # Wait briefly until phase == STARTING
        dl_st = time.monotonic() + 2.0
        while time.monotonic() < dl_st and self.store.load().phase != "STARTING":
            time.sleep(0.05)
        res_rec_starting = rec_mgr.start_recording(tag="mid_start_try", skip_live_preflight=True)
        self.assertFalse(res_rec_starting.ok)
        self.assertEqual(res_rec_starting.code, "STACK_NOT_READY")

        evs_fail = []
        done_start = None
        dl2 = time.monotonic() + 6.0
        while time.monotonic() < dl2 and done_start is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                evs_fail.append((k, p))
                if k == "action_done" and p.get("action") == "start":
                    done_start = p
            except Exception:
                pass
        self.assertIsNotNone(done_start)
        self.assertFalse(done_start["ok"])
        self.assertEqual(done_start["code"], "START_FAILED")
        self.assertTrue(
            any(
                k == "nav_banner"
                and "就绪门禁超时" in p["text"]
                and "已自动回撤" in p["text"]
                for k, p in evs_fail
            ),
            evs_fail,
        )
        probe.future_stamp_topics.clear()
        self.assertTrue(mgr.stop().ok)

        # 2. READY -> start_recording -> stop_recording populates 3-column report AND leaves nav stack READY!
        self.assertTrue(
            mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0).ok
        )
        run_id_active = self.store.load().run_id
        rec_ok = rec_mgr.start_recording(tag="ready_ok", skip_live_preflight=True)
        self.assertTrue(rec_ok.ok, rec_ok.message)
        lease_now = self.store.load_recorder()
        self.assertEqual(lease_now.stack_run_id, run_id_active)
        bag_dir = Path(rec_ok.bag_dir)
        _create_synthetic_bag(bag_dir)

        st_live = mgr.status()["live"]
        self.assertTrue(st_live["recorder_instance_verified"])
        self.assertFalse(st_live["recorder_recoverable"])

        self.assertTrue(ctrl.trigger_record_stop())
        evs_rec_stop = []
        rec_stop_done = None
        dl3 = time.monotonic() + 5.0
        while time.monotonic() < dl3 and rec_stop_done is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                evs_rec_stop.append((k, p))
                if k == "action_done" and p.get("action") == "record_stop":
                    rec_stop_done = p
            except Exception:
                pass
        self.assertIsNotNone(rec_stop_done)
        self.assertTrue(rec_stop_done["ok"])
        bag_reports = [p for k, p in evs_rec_stop if k == "bag_report"]
        self.assertEqual(len(bag_reports), 1, "Expected 3-column bag_report event after stop_recording!")
        self.assertEqual(bag_reports[0].file_integrity.verdict, "PASS")
        self.assertEqual(bag_reports[0].anomaly_scan.verdict, "INDETERMINATE")
        # Navigation stack MUST remain READY and completely untouched!
        self.assertEqual(self.store.load().phase, "READY")
        self.assertIn("mppi_nav_height_obstacle", runner.tmux_sessions)
        self.assertIn("livo_system", runner.tmux_sessions)
        self.assertIn("elevation_env", runner.docker_running)

        # 3. Recoverable crashed recorder (tmux gone, lease & bag present):
        #    MUST release lease & produce 3-column report AND allow new recording,
        #    while HONESTLY reporting `exited_before_stop` / `clean_stop=None` (NEVER fake SIGINT PASS!)
        rec_crash = rec_mgr.start_recording(tag="crashed_rec", skip_live_preflight=True)
        self.assertTrue(rec_crash.ok)
        bag_crash = Path(rec_crash.bag_dir)
        _create_synthetic_bag(bag_crash)
        runner.tmux_sessions.pop("mppi_bag_record", None)  # Simulate unexpected recorder exit
        st_crash = mgr.status()["live"]
        self.assertFalse(st_crash["recorder_instance_verified"])
        self.assertTrue(st_crash["recorder_recoverable"])
        res_recover = rec_mgr.stop_recording()
        self.assertTrue(res_recover.ok, res_recover.message)
        self.assertEqual(res_recover.code, "BAG_VERIFIED_EARLY_EXIT")
        self.assertIsNotNone(res_recover.verification)
        self.assertEqual(res_recover.verification.file_integrity.verdict, "WARN")
        crash_manifest = json.loads((bag_crash / "run_manifest.json").read_text(encoding="utf-8"))
        self.assertIsNone(crash_manifest["clean_stop"])
        self.assertTrue(crash_manifest["process_exited"])
        self.assertEqual(crash_manifest["stop_reason"], "exited_before_stop")
        joined_crash_items = "\n".join(res_recover.verification.file_integrity.items)
        self.assertIn("提前退出，停录方式未证实", joined_crash_items)
        self.assertNotIn("SIGINT 优雅退出落盘", joined_crash_items)
        self.assertFalse(self.store.load_recorder().active)
        self.assertEqual(self.store.load().phase, "READY")

        # Background detached finalize on already-absent recorder MUST share the exact same honest semantics!
        rec_bg_crash = rec_mgr.start_recording(tag="bg_crashed_rec", skip_live_preflight=True)
        self.assertTrue(rec_bg_crash.ok)
        bag_bg_crash = Path(rec_bg_crash.bag_dir)
        _create_synthetic_bag(bag_bg_crash)
        bg_tok = self.store.load_recorder().session_token
        runner.tmux_sessions.pop("mppi_bag_record", None)
        res_bg_rec = rec_mgr.run_detached_finalize(
            expected_recorder_id=rec_bg_crash.recorder_id,
            session="mppi_bag_record",
            session_token=bg_tok,
            bag_dir=bag_bg_crash,
            send_sigint=True,
        )
        self.assertEqual(res_bg_rec.code, "BAG_VERIFIED_EARLY_EXIT")
        self.assertEqual(res_bg_rec.verification.file_integrity.verdict, "WARN")
        bg_manifest = json.loads((bag_bg_crash / "run_manifest.json").read_text(encoding="utf-8"))
        self.assertIsNone(bg_manifest["clean_stop"])
        self.assertEqual(bg_manifest["stop_reason"], "exited_before_stop")
        self.assertFalse(self.store.load_recorder().active)

        # 4. Rollback hands off ONLY a recorder matching exact `stack_run_id` without waiting on verification!
        cur_state = self.store.load()
        foreign_lease = RecorderLease(
            active=True,
            generation=99,
            recorder_id="foreign_rec_01",
            stack_run_id="other_run_id_xyz",
            tmux_session="mppi_bag_record",
            session_token="$99:1700000099",
            bag_dir=str(self.tmp_path / "foreign_bag"),
            profile="height_obstacle",
        )
        self.store.save_recorder(foreign_lease)
        # Foreign recorder MUST NOT be handed off for `cur_state.run_id`!
        self.assertIsNone(
            rec_mgr.notify_stack_stopping_receipt(expected_stack_run_id=cur_state.run_id)
        )
        # Matching recorder IS handed off with structured receipt (non-blocking)!
        matching_lease = RecorderLease(
            active=True,
            generation=100,
            recorder_id="matched_rec_01",
            stack_run_id=cur_state.run_id,
            tmux_session="mppi_bag_record",
            session_token="$100:1700000100",
            bag_dir=str(self.tmp_path / "matched_bag"),
            profile="height_obstacle",
        )
        self.store.save_recorder(matching_lease)
        receipt = rec_mgr.notify_stack_stopping_receipt(expected_stack_run_id=cur_state.run_id)
        self.assertIsNotNone(receipt)
        self.assertEqual(receipt["status"], "dispatched")
        self.assertEqual(receipt["recorder_id"], "matched_rec_01")
        self.store.save_recorder(RecorderLease(generation=100))

        # 5. Partial deactivate (controller_server timeout) -> FAULT latch + separated banner -> 2nd stop clears latch & advances stop_epoch!
        probe.deactivate_status = "partial"
        ep_before = self.store.load().stop_epoch
        self.assertTrue(ctrl.trigger_stop())
        evs_p = []
        done_p = None
        dl4 = time.monotonic() + 4.0
        while time.monotonic() < dl4 and done_p is None:
            try:
                k, p = ctrl.events.get(timeout=0.05)
                evs_p.append((k, p))
                if k == "action_done" and p.get("action") == "stop":
                    done_p = p
            except Exception:
                pass
        self.assertIsNotNone(done_p)
        self.assertFalse(done_p["ok"])
        self.assertEqual(done_p["code"], "STOP_COMPLETED_WITH_FAULT")
        self.assertEqual(self.store.load().phase, "FAULT")
        self.assertEqual(runner.tmux_sessions, {})
        self.assertEqual(runner.docker_running, {})
        self.assertTrue(
            any(
                k == "nav_banner"
                and "受管进程已退出" in p["text"]
                and "停控未核实" in p["text"]
                for k, p in evs_p
            ),
            evs_p,
        )

        # 2nd independent stop verifies 0 residuals, advances stop_epoch, clears FAULT -> IDLE!
        probe.deactivate_status = "deactivated"
        r_clear = mgr.stop()
        self.assertTrue(r_clear.ok, r_clear.message)
        self.assertEqual(self.store.load().phase, "IDLE")
        self.assertGreater(self.store.load().stop_epoch, ep_before + 1)
        r_fresh = mgr.start("height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=3.0)
        self.assertTrue(r_fresh.ok, r_fresh.message)
        self.assertTrue(mgr.stop().ok)

        # 6. P1 Regression: hard `cmd_vel_conflict` rollback MUST NOT run tmux list-panes/capture-pane before teardown!
        orig_run = runner.run
        pane_capture_called = {"n": 0}

        def _forbid_pane_capture(cmd, **kwargs):
            if len(cmd) >= 2 and cmd[0] == "tmux" and (
                cmd[1] == "capture-pane"
                or (cmd[1] == "list-panes" and any("#{pane_title}" in a for a in cmd))
            ):
                pane_capture_called["n"] += 1
                raise AssertionError(f"Hard cmd_vel_conflict MUST NOT capture panes before teardown: {cmd}")
            return orig_run(cmd, **kwargs)

        def _inject_conflict_after_nav():
            if "mppi_nav_height_obstacle" in runner.tmux_sessions and not probe.extra_publishers:
                probe.extra_publishers.append(
                    PublisherEndpoint(
                        node_full_name="/rogue_teleop",
                        endpoint_gid="ff00112233445566",
                        local_pids=[9999],
                    )
                )

        runner.run = _forbid_pane_capture  # type: ignore[method-assign]
        probe.on_snapshot_hook = _inject_conflict_after_nav
        try:
            r_conf = mgr.start(
                "height_obstacle", livo_wait_s=0.0, elevation_wait_s=0.0, readiness_timeout_s=5.0
            )
            self.assertFalse(r_conf.ok)
            self.assertEqual(r_conf.code, "START_FAILED")
            self.assertEqual(r_conf.failure_category, "cmd_vel_conflict")
            self.assertTrue(r_conf.rollback_complete)
            self.assertEqual(pane_capture_called["n"], 0)
            self.assertEqual(runner.tmux_sessions, {})
            self.assertEqual(runner.docker_running, {})
        finally:
            runner.run = orig_run  # type: ignore[method-assign]
            probe.on_snapshot_hook = None
            probe.extra_publishers.clear()
        self.assertTrue(mgr.stop().ok)

        # 7. P2 Regression: partial rollback failure (docker stop fails) MUST show "回撤部分未退出" banner, NOT "已自动回撤"!
        runner.fail_docker_stop = True
        probe.future_stamp_topics = {"/elevation_mapping_node/elevation_map"}
        try:
            self.assertTrue(ctrl.trigger_start("height_obstacle"))
            evs_part = []
            done_part = None
            dl5 = time.monotonic() + 6.0
            while time.monotonic() < dl5 and done_part is None:
                try:
                    k, p = ctrl.events.get(timeout=0.05)
                    evs_part.append((k, p))
                    if k == "action_done" and p.get("action") == "start":
                        done_part = p
                except Exception:
                    pass
            self.assertIsNotNone(done_part)
            self.assertFalse(done_part["ok"])
            self.assertEqual(done_part["code"], "START_FAILED")
            banners = [p["text"] for k, p in evs_part if k == "nav_banner"]
            self.assertTrue(
                any("回撤部分未退出" in b and "已自动回撤" not in b for b in banners),
                f"Expected partial rollback warning banner, got {banners}",
            )
        finally:
            runner.fail_docker_stop = False
            probe.future_stamp_topics.clear()
        self.assertTrue(mgr.stop().ok)


if __name__ == "__main__":
    unittest.main()
