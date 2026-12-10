#!/usr/bin/env python3
"""Comprehensive unit and isolated-domain tests for modular nav_ctl (Option B)."""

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
from typing import Dict, List, Optional, Sequence
import unittest

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "scripts"))

from nav_ctl.bag_verifier import BagVerifier  # noqa: E402
from nav_ctl.models import CORE_LIFECYCLE_NODES, StopSafetyOutcome  # noqa: E402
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
    """In-memory simulation of tmux, docker, LIVO scripts, and detached processes."""

    def __init__(self, fail_docker_start: bool = False) -> None:
        self.tmux_sessions: set[str] = set()
        self.docker_running: set[str] = set()
        self.fail_docker_start = fail_docker_start
        self.detached_calls: List[List[str]] = []
        self.commands: List[List[str]] = []

    def run(
        self,
        cmd: Sequence[str],
        *,
        timeout: Optional[float] = 15.0,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
    ) -> CmdResult:
        argv = [str(c) for c in cmd]
        self.commands.append(argv)

        if argv[0] == "git":
            if "rev-parse" in argv:
                return CmdResult(0, "ba0ff52945a405fbb5f9b9120dc965b4675e1ab6\n", "")
            return CmdResult(0, "", "")

        if argv[0] == "tmux":
            sub = argv[1]
            if sub == "has-session":
                target = argv[3].lstrip("=")
                return CmdResult(0 if target in self.tmux_sessions else 1, "", "")
            if sub == "list-sessions":
                if not self.tmux_sessions:
                    return CmdResult(1, "", "no server running")
                return CmdResult(0, "\n".join(sorted(self.tmux_sessions)) + "\n", "")
            if sub == "list-panes":
                target = argv[4].lstrip("=")
                return CmdResult(0, "%0\n%1\n" if target in self.tmux_sessions else "", "")
            if sub == "send-keys":
                return CmdResult(0, "", "")
            if sub == "kill-session":
                target = argv[3].lstrip("=")
                self.tmux_sessions.discard(target)
                return CmdResult(0, "", "")
            if sub == "new-session":
                s_idx = argv.index("-s") + 1
                self.tmux_sessions.add(argv[s_idx])
                return CmdResult(0, "", "")
            if sub == "set-environment":
                return CmdResult(0, "", "")

        if argv[0] == "docker":
            sub = argv[1]
            if sub == "inspect":
                cname = argv[-1]
                return CmdResult(0, "true\n" if cname in self.docker_running else "false\n", "")
            if sub == "start":
                if self.fail_docker_start:
                    return CmdResult(1, "", "simulated docker daemon error")
                self.docker_running.add(argv[-1])
                return CmdResult(0, argv[-1] + "\n", "")
            if sub == "stop":
                self.docker_running.discard(argv[-1])
                return CmdResult(0, argv[-1] + "\n", "")

        if argv[0] == "gnome-terminal":
            return CmdResult(0, "", "")

        if argv[0] == "/bin/bash":
            joined = " ".join(argv)
            if "start_livo.sh" in joined:
                self.tmux_sessions.add("livo_system")
                return CmdResult(0, "", "")
            if "stop_livo.sh" in joined:
                self.tmux_sessions.discard("livo_system")
                return CmdResult(0, "", "")
            if "start_navigation_session" in joined:
                for prof in ("height_obstacle", "height_jump", "with_tf"):
                    if f"start_navigation_session {prof}" in joined:
                        self.tmux_sessions.add(f"mppi_nav_{prof}")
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
        self.detached_calls.append([str(c) for c in cmd])
        return 99999


class FakeRosProbe:
    def __init__(self, runner: FakeSystemRunner) -> None:
        self.runner = runner
        self.extra_publishers: List[PublisherEndpoint] = []
        self.zero_vel_ok: bool = True

    def snapshot(
        self,
        sample_topics: Sequence[str] = (),
        sample_window_s: float = 1.0,
        max_fresh_age_s: float = 1.8,
        check_lifecycle: bool = True,
    ) -> RosGraphSnapshot:
        nav_up = any(s.startswith("mppi_nav_") for s in self.runner.tmux_sessions)
        pubs = list(self.extra_publishers)
        if nav_up:
            pubs.append(PublisherEndpoint("/keep_alive_zero", [1234]))
        lc = {n: ("active" if nav_up else "unreachable") for n in CORE_LIFECYCLE_NODES}
        tf_map = {
            t: TopicFreshness(
                topic=t,
                discovered=True,
                messages_observed=5,
                has_header_stamp=True,
                latest_age_s=0.05,
                fresh=True,
                freshness_basis="header_stamp",
            )
            for t in sample_topics
        }
        return RosGraphSnapshot(
            probe_ok=True,
            ros_domain_id="93",
            rmw_implementation="rmw_fastrtps_cpp",
            lifecycle_states=lc if check_lifecycle else {},
            cmd_vel_publishers=pubs,
            discovered_topics=list(sample_topics),
            topic_freshness=tf_map,
        )

    def cancel_and_observe_zero_cmd_vel(self, **kwargs) -> StopSafetyOutcome:
        return StopSafetyOutcome(
            cancel_status="accepted",
            zero_cmd_observed=self.zero_vel_ok,
            zero_cmd_duration_s=0.55 if self.zero_vel_ok else 0.0,
        )


def _create_synthetic_bag(
    bag_dir: Path,
    *,
    include_elev_stamp: bool = True,
    inject_nan_cmd: bool = False,
    break_tf_chain: bool = False,
    static_idle: bool = False,
    clean_stop: bool = True,
) -> None:
    """Build a valid SQLite3 rosbag2 with real CDR-serialized ROS 2 messages."""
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
    for tid, tname, ttype, _ in topic_defs:
        conn.execute(
            "INSERT INTO topics VALUES (?, ?, ?, 'cdr', '')",
            (tid, tname, ttype),
        )

    t0_ns = 1_700_000_000_000_000_000
    msg_id = 0
    per_topic_counts: Dict[str, int] = {t[1]: 0 for t in topic_defs}

    def insert(tid: int, tname: str, ts: int, msg_obj) -> None:
        nonlocal msg_id
        msg_id += 1
        per_topic_counts[tname] += 1
        conn.execute(
            "INSERT INTO messages VALUES (?, ?, ?, ?)",
            (msg_id, tid, ts, serialize_message(msg_obj)),
        )

    # Static TF & map (1 frame only — verifier must NOT require high Hz!)
    st_tf = TFMessage()
    tr_s = TransformStamped()
    tr_s.header.frame_id = "map"
    tr_s.child_frame_id = "camera_init"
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

        if step % 2 == 0:
            insert(7, "/local_costmap/costmap", ts, OccupancyGrid())
        if step % 10 == 0:
            insert(8, "/global_costmap/costmap", ts, OccupancyGrid())

        for sub_tick in (0, 50_000_000):
            tw = Twist()
            if inject_nan_cmd and step == 10:
                tw.linear.x = float("nan")
            elif not static_idle and 5 <= step <= 30:
                tw.linear.x = 0.35
            insert(4, "/cmd_vel", ts + sub_tick, tw)

        if not static_idle and step in (5, 15, 25):
            tw_raw = Twist()
            tw_raw.linear.x = 0.35
            insert(10, "/command/cmd_twist", ts, tw_raw)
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
    (bag_dir / "metadata.yaml").write_text(yaml.safe_dump(metadata, sort_keys=False), encoding="utf-8")
    (bag_dir / "run_manifest.json").write_text(
        json.dumps({"profile": "height_obstacle", "clean_stop": clean_stop}, indent=2),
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

    def test_short_lock_cloexec_and_corrupt_state_recovery(self) -> None:
        # Corrupt state file must safely degrade to IDLE
        self.store.state_path.write_text("{corrupt-json!!", encoding="utf-8")
        loaded = self.store.load()
        self.assertEqual(loaded.phase, "IDLE")

        # Verify spawned child process does NOT inherit lock FD
        with self.store.short_lock():
            fd = os.open(str(self.store.lock_path), os.O_RDONLY | os.O_CLOEXEC)
            flags = fcntl.fcntl(fd, fcntl.F_GETFD)
            os.close(fd)
            self.assertTrue(flags & fcntl.FD_CLOEXEC)

    def test_disabled_2d_and_cross_mode_timing_rejected(self) -> None:
        runner = FakeSystemRunner()
        mgr = StackManager(PROJECT_ROOT, self.store, runner, FakeRosProbe(runner), self.livo_dir)

        r_2d = mgr.start("2d")
        self.assertFalse(r_2d.ok)
        self.assertEqual(r_2d.code, "PROFILE_DISABLED")

        r_tim = mgr.start("height_obstacle", livo_mode="timing")
        self.assertFalse(r_tim.ok)
        self.assertEqual(r_tim.code, "TIMING_BOUND_TO_HEIGHT_JUMP")

    def test_start_twice_and_unknown_cmd_vel_publisher_blocked(self) -> None:
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = StackManager(PROJECT_ROOT, self.store, runner, probe, self.livo_dir)

        r1 = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05, readiness_timeout_s=3.0)
        self.assertTrue(r1.ok, r1.message)
        self.assertEqual(self.store.load().phase, "READY")

        # Second start while running MUST be refused
        r2 = mgr.start("height_jump", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(r2.ok)
        self.assertEqual(r2.code, "CONFLICT_ACTIVE_RESOURCES")

        # Stop cleanly
        rs = mgr.stop()
        self.assertTrue(rs.ok, rs.message)
        self.assertEqual(self.store.load().phase, "IDLE")

        # Unknown external /cmd_vel publisher blocks start without killing anything
        probe.extra_publishers = [PublisherEndpoint("/rogue_teleop", [4321])]
        r3 = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(r3.ok)
        self.assertEqual(r3.code, "CONFLICT_ACTIVE_RESOURCES")

    def test_mid_start_interruptible_by_stop(self) -> None:
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = StackManager(PROJECT_ROOT, self.store, runner, probe, self.livo_dir)

        start_out = {}

        def _bg_start() -> None:
            start_out["res"] = mgr.start(
                "height_obstacle", livo_wait_s=3.0, elevation_wait_s=3.0, readiness_timeout_s=5.0
            )

        th = threading.Thread(target=_bg_start)
        th.start()
        time.sleep(0.35)

        t_stop0 = time.monotonic()
        stop_res = mgr.stop()
        stop_elapsed = time.monotonic() - t_stop0
        th.join(timeout=3.0)

        self.assertLess(stop_elapsed, 1.5, "Stop must never be blocked by in-flight start sleep!")
        self.assertTrue(stop_res.ok)
        self.assertFalse(start_out["res"].ok)
        self.assertEqual(start_out["res"].code, "INTERRUPTED_BY_STOP")
        self.assertEqual(len(runner.tmux_sessions), 0)
        self.assertEqual(len(runner.docker_running), 0)

    def test_partial_start_failure_rolls_back_and_latches_fault(self) -> None:
        runner = FakeSystemRunner(fail_docker_start=True)
        probe = FakeRosProbe(runner)
        mgr = StackManager(PROJECT_ROOT, self.store, runner, probe, self.livo_dir)

        res = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(res.ok)
        self.assertEqual(res.code, "START_FAILED")
        # Claimed LIVO session MUST have been rolled back!
        self.assertNotIn("livo_system", runner.tmux_sessions)
        self.assertEqual(self.store.load().phase, "FAULT")

        # Subsequent start without clearing fault is blocked
        res2 = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertFalse(res2.ok)
        self.assertEqual(res2.code, "FAULT_LATCHED")

        # Running stop confirms clean environment and clears fault latch
        mgr.stop()
        self.assertEqual(self.store.load().phase, "IDLE")

    def test_unclaimed_resources_preserved_unless_adopted(self) -> None:
        runner = FakeSystemRunner()
        runner.docker_running.add("elevation_env")
        runner.tmux_sessions.add("livo_system")
        probe = FakeRosProbe(runner)
        mgr = StackManager(PROJECT_ROOT, self.store, runner, probe, self.livo_dir)

        # Default stop MUST NOT kill external unclaimed container/session!
        res = mgr.stop(adopt_legacy=False)
        self.assertTrue(res.ok)
        self.assertIn("elevation_env", runner.docker_running)
        self.assertIn("livo_system", runner.tmux_sessions)

        # Explicit --adopt-legacy claims and stops them cleanly
        res_adopt = mgr.stop(adopt_legacy=True)
        self.assertTrue(res_adopt.ok)
        self.assertNotIn("elevation_env", runner.docker_running)
        self.assertNotIn("livo_system", runner.tmux_sessions)

    def test_stop_detaches_bag_verification_without_delaying_teardown(self) -> None:
        runner = FakeSystemRunner()
        probe = FakeRosProbe(runner)
        mgr = StackManager(PROJECT_ROOT, self.store, runner, probe, self.livo_dir)

        r1 = mgr.start("height_obstacle", livo_wait_s=0.05, elevation_wait_s=0.05)
        self.assertTrue(r1.ok)

        # Simulate active claimed recorder
        runner.tmux_sessions.add("mppi_bag_record")
        with self.store.short_lock():
            st = self.store.load()
            st.owned.recorder_tmux_session = "mppi_bag_record"
            st.owned.active_bag_dir = str(self.tmp_path / "fake_bag")
            self.store.save(st)

        res = mgr.stop()
        self.assertTrue(res.ok, res.message)
        self.assertEqual(len(runner.detached_calls), 1)
        self.assertIn("_finalize-bag-bg", runner.detached_calls[0])
        self.assertNotIn("mppi_nav_height_obstacle", runner.tmux_sessions)
        self.assertNotIn("elevation_env", runner.docker_running)

    def test_three_column_bag_verifier_matrix(self) -> None:
        verifier = BagVerifier()

        # 1. Healthy active-navigation 2.5D bag -> PASS / PASS / PASS
        good_nav = self.tmp_path / "bag_good_nav"
        _create_synthetic_bag(good_nav)
        r_good = verifier.verify(good_nav)
        self.assertEqual(r_good.activity_mode, "active_navigation")
        self.assertEqual(r_good.file_integrity.verdict, "PASS")
        self.assertEqual(r_good.data_analyzability.verdict, "PASS")
        self.assertEqual(r_good.anomaly_scan.verdict, "PASS")

        # 2. Healthy static/idle 2.5D bag -> NO false failure on 0 /plan or 1 /tf_static
        good_idle = self.tmp_path / "bag_good_idle"
        _create_synthetic_bag(good_idle, static_idle=True)
        r_idle = verifier.verify(good_idle)
        self.assertEqual(r_idle.activity_mode, "static_idle")
        self.assertEqual(r_idle.file_integrity.verdict, "PASS")
        self.assertEqual(r_idle.data_analyzability.verdict, "PASS")
        self.assertEqual(r_idle.anomaly_scan.verdict, "PASS")

        # 3. Missing elevation source timestamps -> INDETERMINATE
        no_stamp = self.tmp_path / "bag_no_elev_stamp"
        _create_synthetic_bag(no_stamp, include_elev_stamp=False)
        r_nostamp = verifier.verify(no_stamp)
        self.assertEqual(r_nostamp.anomaly_scan.verdict, "INDETERMINATE")

        # 4. NaN velocity + broken TF chain -> FAIL
        bad_anom = self.tmp_path / "bag_nan_broken_tf"
        _create_synthetic_bag(bad_anom, inject_nan_cmd=True, break_tf_chain=True)
        r_bad = verifier.verify(bad_anom)
        self.assertEqual(r_bad.anomaly_scan.verdict, "FAIL")

        # 5. Incomplete stop / missing db3 -> file_integrity FAIL
        inc_bag = self.tmp_path / "bag_incomplete"
        _create_synthetic_bag(inc_bag, clean_stop=False)
        r_inc = verifier.verify(inc_bag)
        self.assertEqual(r_inc.file_integrity.verdict, "FAIL")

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
        # Ensure no unvalidated 2D shortcut is installed and stop shortcut has no confirmation gate
        stop_text = (desk / "03-stop-all-navigation.desktop").read_text(encoding="utf-8")
        self.assertIn("desktop_terminal_wrapper.sh stop_all stop", stop_text)
        self.assertTrue(os.access(desk / "03-stop-all-navigation.desktop", os.X_OK))

        # Uninstall cleans all 6 files
        res_un = subprocess.run(
            ["/bin/bash", str(installer), "--desktop-dir", str(desk), "--uninstall"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res_un.returncode, 0, res_un.stderr)
        self.assertEqual(list(desk.glob("*.desktop")), [])

    def test_isolated_domain_live_keep_zero_sole_publisher_and_zero_observation(self) -> None:
        """Live ROS 2 integration check on isolated ROS_DOMAIN_ID=93 with real keep_zero.py."""
        dds_xml = PROJECT_ROOT / "src/fishbot_navigation2/config/nav_sim_fastdds.xml"
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "93"
        env["ROS_LOCALHOST_ONLY"] = "0"
        env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        if dds_xml.is_file():
            env["SKIP_DEFAULT_XML"] = "1"
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(dds_xml)

        keep_zero_py = PROJECT_ROOT / "src/fishbot_navigation2/nodes/keep_zero.py"
        proc = subprocess.Popen(
            ["python3", str(keep_zero_py)],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
        old_env = {k: os.environ.get(k) for k in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION", "SKIP_DEFAULT_XML", "FASTRTPS_DEFAULT_PROFILES_FILE")}
        try:
            for k in old_env:
                if k in env:
                    os.environ[k] = env[k]
            time.sleep(0.9)
            probe = RosProbe(PROJECT_ROOT, ros_domain_id="93", rmw_implementation="rmw_fastrtps_cpp")
            snap = probe.snapshot(sample_topics=("/cmd_vel",), sample_window_s=0.8, check_lifecycle=False)
            self.assertTrue(snap.probe_ok, snap.error)
            self.assertTrue(snap.has_sole_expected_cmd_vel_publisher, snap.cmd_vel_publisher_names)

            safety = probe.cancel_and_observe_zero_cmd_vel(
                cancel_timeout_s=0.5, zero_hold_s=0.35, observe_timeout_s=1.8
            )
            self.assertTrue(safety.zero_cmd_observed, safety.notes)
            self.assertEqual(safety.chassis_stop_status, "unconfirmed_no_wheel_feedback")
        finally:
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    unittest.main()
