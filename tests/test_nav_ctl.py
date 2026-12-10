#!/usr/bin/env python3
"""Comprehensive unit and isolated-domain tests for modular nav_ctl (Option B v2)."""

from __future__ import annotations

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
        self.ignore_recorder_sigint: bool = False
        self.detached_calls: List[List[str]] = []
        self.commands: List[List[str]] = []

    def _next_token(self, prefix: str) -> str:
        with self._lock:
            self._tok_seq += 1
            return f"{prefix}_{self._tok_seq}"

    def add_tmux_session(self, name: str, token: Optional[str] = None, pid: int = 1234) -> str:
        tok = token or self._next_token("$sess")
        with self._lock:
            self.tmux_sessions[name] = tok
            self.pane_pids[name] = [pid]
        return tok

    def add_docker_container(self, name: str, token: Optional[str] = None) -> str:
        tok = token or self._next_token("cid")
        with self._lock:
            self.docker_running[name] = tok
        return tok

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
                target = argv[3].lstrip("=")
                with self._lock:
                    ok = target in self.tmux_sessions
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
                target = argv[4].lstrip("=")
                fmt = argv[6] if len(argv) > 6 else "#{pane_id}"
                with self._lock:
                    exists = target in self.tmux_sessions
                    pids = list(self.pane_pids.get(target, [1234]))
                if not exists:
                    return CmdResult(1, "", "can't find session")
                if "#{pane_pid}" in fmt:
                    return CmdResult(0, "\n".join(str(p) for p in pids) + "\n", "")
                if "#{pane_dead}" in fmt:
                    return CmdResult(0, "%0 0\n%1 0\n", "")
                return CmdResult(0, "%0\n%1\n", "")
            if sub == "send-keys":
                # Simulate recorder exiting promptly on Ctrl-C unless ignore_recorder_sigint is set
                if not self.ignore_recorder_sigint:
                    with self._lock:
                        if "mppi_bag_record" in self.tmux_sessions and "C-c" in argv:
                            self.tmux_sessions.pop("mppi_bag_record", None)
                return CmdResult(0, "", "")
            if sub == "kill-session":
                target = argv[3].lstrip("=")
                with self._lock:
                    self.tmux_sessions.pop(target, None)
                    self.pane_pids.pop(target, None)
                return CmdResult(0, "", "")
            if sub == "new-session":
                s_idx = argv.index("-s") + 1
                sname = argv[s_idx]
                if sname == "mppi_bag_record" and self.on_recorder_new_session_hook:
                    self.on_recorder_new_session_hook()
                self.add_tmux_session(sname)
                return CmdResult(0, "", "")
            if sub == "set-environment":
                return CmdResult(0, "", "")

        if argv[0] == "docker":
            if self.docker_probe_error:
                return CmdResult(1, "", "Cannot connect to the Docker daemon")
            sub = argv[1]
            if sub == "inspect":
                cname = argv[-1]
                with self._lock:
                    tok = self.docker_running.get(cname)
                if tok:
                    return CmdResult(0, f"true\t{tok}\n", "")
                return CmdResult(0, "false\tstopped_id:0\n", "")
            if sub == "start":
                if self.fail_docker_start:
                    return CmdResult(1, "", "simulated docker start failure")
                self.add_docker_container(argv[-1])
                return CmdResult(0, argv[-1] + "\n", "")
            if sub == "stop":
                if self.fail_docker_stop:
                    return CmdResult(1, "", "simulated docker stop timeout")
                with self._lock:
                    self.docker_running.pop(argv[-1], None)
                return CmdResult(0, argv[-1] + "\n", "")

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
                        self.add_tmux_session(f"mppi_nav_{prof}", pid=1234)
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

    def snapshot(
        self,
        sample_topics: Sequence[str] = (),
        topic_age_limits: Optional[Dict[str, float]] = None,
        sample_window_s: float = 1.0,
        default_max_fresh_age_s: float = 1.0,
        check_lifecycle: bool = True,
    ) -> RosGraphSnapshot:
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
        sole_ok = len(self.extra_publishers) == 0
        return StopSafetyOutcome(
            deactivate_status="deactivated",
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
        )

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

        # Clean up first lease manually
        rec_mgr._clear_lease_if_matches(first_rec_id)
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
        #    File=PASS, Data=PASS, Anomaly=INDETERMINATE (GridMap header fresh, but true scan fusion age lacks independent evidence!), has_failure()=False!
        good_nav = self.tmp_path / "bag_good_25d_nav"
        _create_synthetic_bag(good_nav)
        r_good = verifier.verify(good_nav)
        self.assertEqual(r_good.activity_mode, "active_navigation")
        self.assertEqual(r_good.file_integrity.verdict, "PASS")
        self.assertEqual(r_good.data_analyzability.verdict, "PASS")
        self.assertEqual(r_good.anomaly_scan.verdict, "INDETERMINATE")
        self.assertFalse(r_good.has_failure())
        txt = format_report_text(r_good)
        self.assertIn("ba0ff52945a4", txt)
        self.assertIn("nav2_params_height_obstacle.yaml", txt)
        self.assertIn("真实点云源融合年龄【不可判定】", txt)

        # When independent fusion-age evidence is present -> Anomaly=PASS
        verified_fusion_bag = self.tmp_path / "bag_verified_fusion"
        _create_synthetic_bag(verified_fusion_bag, verified_source_fusion_age=True)
        r_vf = verifier.verify(verified_fusion_bag)
        self.assertEqual(r_vf.anomaly_scan.verdict, "PASS")

        # 2. Healthy static/idle 2.5D bag -> Data=PASS (no false alarm on 0 /plan, 0 /command/cmd_twist*, or 1 /tf_static)
        good_idle = self.tmp_path / "bag_good_idle"
        _create_synthetic_bag(good_idle, static_idle=True, verified_source_fusion_age=True)
        r_idle = verifier.verify(good_idle)
        self.assertEqual(r_idle.activity_mode, "static_idle")
        self.assertEqual(r_idle.file_integrity.verdict, "PASS")
        self.assertEqual(r_idle.data_analyzability.verdict, "PASS")
        self.assertEqual(r_idle.anomaly_scan.verdict, "PASS")

        # 3. Corrupt CDR bytes MUST NOT be swallowed -> Anomaly=FAIL!
        corrupt_bag = self.tmp_path / "bag_corrupt_cdr"
        _create_synthetic_bag(corrupt_bag, inject_corrupt_cdr=True, verified_source_fusion_age=True)
        r_corrupt = verifier.verify(corrupt_bag)
        self.assertEqual(r_corrupt.anomaly_scan.verdict, "FAIL")
        self.assertGreater(r_corrupt.anomaly_scan.metrics["decode_failures"].get("/cmd_vel", 0), 0)

        # 4. Disjoint-time TF edges (map->camera_init at t=0..0.6s, camera_init->base_link at t=2.4..4.0s) -> FAIL!
        disjoint_tf_bag = self.tmp_path / "bag_disjoint_tf"
        _create_synthetic_bag(disjoint_tf_bag, disjoint_time_tf=True, verified_source_fusion_age=True)
        r_disjoint = verifier.verify(disjoint_tf_bag)
        self.assertTrue(r_disjoint.anomaly_scan.metrics["tf_window_check"]["topology_ever_connected"])
        self.assertEqual(r_disjoint.anomaly_scan.verdict, "FAIL")

        # 5. Active-window /cmd_vel dropout (1.5s gap during motion) -> FAIL!
        gap_bag = self.tmp_path / "bag_cmd_gap"
        _create_synthetic_bag(gap_bag, inject_cmd_vel_gap=True, verified_source_fusion_age=True)
        r_gap = verifier.verify(gap_bag)
        self.assertEqual(r_gap.anomaly_scan.verdict, "FAIL")

        # 6. Profile contract enforcement: height_obstacle bag missing height_difference_map -> Data=FAIL!
        missing_hdiff = self.tmp_path / "bag_missing_hdiff"
        _create_synthetic_bag(missing_hdiff, include_height_diff_map=False)
        r_nohdiff = verifier.verify(missing_hdiff)
        self.assertEqual(r_nohdiff.data_analyzability.verdict, "FAIL")

        # 7. NaN velocity & incomplete stop -> FAIL
        bad_anom = self.tmp_path / "bag_nan_broken_tf"
        _create_synthetic_bag(bad_anom, inject_nan_cmd=True, break_tf_chain=True, clean_stop=False)
        r_bad = verifier.verify(bad_anom)
        self.assertEqual(r_bad.file_integrity.verdict, "FAIL")
        self.assertEqual(r_bad.anomaly_scan.verdict, "FAIL")

    def test_desktop_shortcuts_installer_and_uninstaller(self) -> None:
        desk = self.tmp_path / "Desktop"
        installer = PROJECT_ROOT / "scripts" / "install_desktop_shortcuts.sh"
        res = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, res.stderr)
        files = sorted(p.name for p in desk.glob("*.desktop"))
        self.assertEqual(
            files,
            [
                "00-nav-status.desktop",
                "01-start-25d-height-obstacle.desktop",
                "02-start-25d-height-jump.desktop",
                "03-stop-all-navigation.desktop",
                "04-record-bag-start.desktop",
                "05-record-bag-stop-verify.desktop",
            ],
        )
        stop_text = (desk / "03-stop-all-navigation.desktop").read_text(encoding="utf-8")
        self.assertIn("desktop_terminal_wrapper.sh stop_all stop", stop_text)
        self.assertTrue(os.access(desk / "03-stop-all-navigation.desktop", os.X_OK))

        res_un = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk), "--uninstall"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res_un.returncode, 0, res_un.stderr)
        self.assertEqual(list(desk.glob("*.desktop")), [])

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
            time.sleep(0.9)
            snap2 = probe.snapshot(sample_topics=(), sample_window_s=0.4, check_lifecycle=False)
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


if __name__ == "__main__":
    unittest.main()
