"""Managed rosbag recording bound to active navigation mode, reusing nav_experiment_toolkit."""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shlex
import time
from typing import Dict, List, Optional

from .bag_verifier import BagVerifier, format_report_text
from .models import (
    BagVerificationReport,
    PROFILES,
    RECORDER_TMUX_SESSION,
    ProfileSpec,
)
from .ros_probe import RosProbe
from .state_lock import StateStore, utc_now_iso
from .system_adapters import CommandRunner, TmuxAdapter, disk_free_gb, query_git_metadata

MIN_FREE_DISK_GB = 5.0
WARN_FREE_DISK_GB = 10.0

BASELINE_REQUIRED_TOPICS = (
    "/map",
    "/tf",
    "/tf_static",
    "/aft_mapped_to_init",
    "/local_costmap/costmap",
    "/global_costmap/costmap",
)
BASELINE_TASK_TOPICS = (
    "/path",
    "/amcl_pose",
    "/command/cmd_twist",
    "/cmd_vel",
    "/goal_pose",
    "/plan",
    "/transformed_global_plan",
    "/trajectories",
    "/navigate_to_pose/_action/status",
)


@dataclass
class RecordActionResult:
    ok: bool
    code: str
    message: str
    bag_dir: Optional[str] = None
    details: List[str] = field(default_factory=list)
    verification: Optional[BagVerificationReport] = None


class BagRecorderManager:
    def __init__(
        self,
        project_root: Path,
        store: StateStore,
        runner: Optional[CommandRunner] = None,
        ros_probe: Optional[RosProbe] = None,
        min_free_gb: float = MIN_FREE_DISK_GB,
    ) -> None:
        self.project_root = project_root.resolve()
        self.toolkit_root = self.project_root / "nav_experiment_toolkit"
        self.store = store
        self.runner = runner or CommandRunner()
        self.tmux = TmuxAdapter(self.runner)
        self.ros_domain_id = os.environ.get("ROS_DOMAIN_ID", "42")
        self.rmw_implementation = os.environ.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
        self.ros_probe = ros_probe or RosProbe(
            self.project_root,
            ros_domain_id=self.ros_domain_id,
            rmw_implementation=self.rmw_implementation,
        )
        self.min_free_gb = min_free_gb
        self.verifier = BagVerifier()

    def load_toolkit_elevation_topics(self) -> tuple[List[str], List[str]]:
        """Load exact topic arrays from nav_experiment_toolkit/config/elevation_recording_topics.sh."""
        cfg = self.toolkit_root / "config" / "elevation_recording_topics.sh"
        cmd = (
            f"source {shlex.quote(str(cfg))} && "
            "printf 'REQ:%s\\n' \"${ELEVATION_REQUIRED_TOPICS[@]}\" && "
            "printf 'TASK:%s\\n' \"${ELEVATION_TASK_TOPICS[@]}\""
        )
        res = self.runner.run(["/bin/bash", "-c", cmd], timeout=3.0)
        req: List[str] = []
        task: List[str] = []
        if res.returncode == 0:
            for line in res.stdout.splitlines():
                if line.startswith("REQ:"):
                    req.append(line[4:].strip())
                elif line.startswith("TASK:"):
                    task.append(line[5:].strip())
        if not req:
            req = [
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
        return req, task

    def start_recording(
        self,
        *,
        profile_override: Optional[str] = None,
        tag: Optional[str] = None,
        skip_live_preflight: bool = False,
    ) -> RecordActionResult:
        if self.tmux.has_session(RECORDER_TMUX_SESSION):
            state = self.store.load()
            return RecordActionResult(
                False,
                "ALREADY_RECORDING",
                f"已有正在运行的录包会话（{RECORDER_TMUX_SESSION}，目录：{state.owned.active_bag_dir or '未知'}）。"
                "请先停止当前录包。",
            )

        state = self.store.load()
        profile_name = profile_override or state.profile
        if not profile_name:
            return RecordActionResult(
                False,
                "NO_ACTIVE_PROFILE",
                "当前没有已启动的受管导航模式（默认一包绑定一个模式）。请先启动导航栈，或在命令行通过 --profile 指定模式。",
            )
        if profile_name not in PROFILES:
            return RecordActionResult(False, "INVALID_PROFILE", f"未知模式：{profile_name}")

        spec = PROFILES[profile_name]
        out_subdir = "nav_elevation" if spec.recording_profile == "elevation" else "nav_baseline"
        out_root = self.toolkit_root / "bags" / out_subdir
        out_root.mkdir(parents=True, exist_ok=True)

        free_gb = disk_free_gb(out_root)
        if free_gb < self.min_free_gb:
            return RecordActionResult(
                False,
                "LOW_DISK_SPACE",
                f"目标磁盘剩余空间不足（当前 {free_gb:.2f} GB < 最低要求 {self.min_free_gb:.1f} GB），拒绝启动录包。",
            )

        details: List[str] = []
        if free_gb < WARN_FREE_DISK_GB:
            details.append(f"磁盘余量偏低告警：剩余 {free_gb:.2f} GB，请注意控制单包时长。")
        else:
            details.append(f"磁盘余量充足：{free_gb:.2f} GB。")

        if spec.recording_profile == "elevation":
            req_topics, task_topics = self.load_toolkit_elevation_topics()
        else:
            req_topics = list(BASELINE_REQUIRED_TOPICS)
            task_topics = list(BASELINE_TASK_TOPICS)

        # Preflight check: verify required streams are discovered AND core continuous streams have frames!
        if not skip_live_preflight:
            core_continuous = ["/aft_mapped_to_init", "/tf"]
            if spec.is_25d:
                core_continuous.extend(["/cloud_registered", "/elevation_mapping_node/elevation_map"])
            snap = self.ros_probe.snapshot(
                sample_topics=core_continuous,
                sample_window_s=1.2,
                check_lifecycle=False,
            )
            if not snap.probe_ok:
                return RecordActionResult(
                    False,
                    "PREFLIGHT_PROBE_FAILED",
                    f"录包前 ROS 图预检失败：{snap.error}",
                )
            discovered_set = set(snap.discovered_topics)
            # HeightJump does not publish /height_obstacle_layer/height_difference_map
            mandatory_discovered = [
                t
                for t in req_topics
                if not (
                    profile_name == "height_jump"
                    and t == "/height_obstacle_layer/height_difference_map"
                )
            ]
            missing_topics = [t for t in mandatory_discovered if t not in discovered_set]
            if missing_topics:
                return RecordActionResult(
                    False,
                    "PREFLIGHT_MISSING_TOPICS",
                    "录包预检未通过（缺少必录话题）：" + ", ".join(missing_topics),
                )
            silent_streams = [
                t
                for t in core_continuous
                if snap.topic_freshness.get(t) is None
                or snap.topic_freshness[t].messages_observed == 0
            ]
            if silent_streams:
                return RecordActionResult(
                    False,
                    "PREFLIGHT_NO_MESSAGES",
                    "录包预检未通过（话题存在但无实时数据流入）：" + ", ".join(silent_streams),
                )
            details.append("录包预检通过：核心话题均在线且有实时数据流入。")

        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        safe_tag = re.sub(r"[^A-Za-z0-9_-]+", "_", tag.strip()) if tag else ""
        bag_name = f"nav_{spec.name}_{stamp}" + (f"_{safe_tag}" if safe_tag else "")
        bag_dir = out_root / bag_name
        manifest_path = out_root / f"{bag_name}.manifest.json"

        git_sha, git_dirty = query_git_metadata(self.project_root, self.runner)
        all_topics = list(dict.fromkeys(req_topics + task_topics))

        manifest: Dict[str, object] = {
            "bag_name": bag_name,
            "bag_dir": str(bag_dir),
            "profile": spec.name,
            "recording_profile": spec.recording_profile,
            "params_file": str(
                self.project_root / "src/fishbot_navigation2/config" / spec.params_file
            ),
            "livo_mode": state.livo_mode,
            "livo_build_id": state.livo_build_id,
            "git_sha": git_sha,
            "git_dirty": git_dirty,
            "ros_domain_id": self.ros_domain_id,
            "rmw_implementation": self.rmw_implementation,
            "started_at": utc_now_iso(),
            "stopped_at": None,
            "clean_stop": None,
            "required_topics": req_topics,
            "task_topics": task_topics,
        }
        manifest_path.write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )

        # Launch ros2 bag record inside managed tmux session
        install_setup = self.project_root / "install" / "setup.bash"
        setup_chain = "source /opt/ros/humble/setup.bash"
        if install_setup.is_file():
            setup_chain += f" && source {shlex.quote(str(install_setup))}"
        topics_quoted = " ".join(shlex.quote(t) for t in all_topics)
        rec_cmd = (
            f"{setup_chain} && "
            f"export ROS_DOMAIN_ID={shlex.quote(self.ros_domain_id)} && "
            f"export RMW_IMPLEMENTATION={shlex.quote(self.rmw_implementation)} && "
            f"exec ros2 bag record --include-hidden-topics --output {shlex.quote(str(bag_dir))} {topics_quoted}"
        )

        with self.store.short_lock():
            cur = self.store.load()
            if self.tmux.has_session(RECORDER_TMUX_SESSION):
                return RecordActionResult(False, "ALREADY_RECORDING", "录包会话刚被并发启动。")
            t_res = self.runner.run(
                [
                    "tmux",
                    "new-session",
                    "-d",
                    "-s",
                    RECORDER_TMUX_SESSION,
                    "-n",
                    "recorder",
                    f"bash -lc {shlex.quote(rec_cmd)}",
                ],
                timeout=5.0,
            )
            if t_res.returncode != 0:
                return RecordActionResult(
                    False,
                    "RECORDER_START_FAILED",
                    f"启动录包 tmux 会话失败({t_res.returncode}): {(t_res.stderr or t_res.stdout).strip()}",
                )
            cur.owned.recorder_tmux_session = RECORDER_TMUX_SESSION
            cur.owned.active_bag_dir = str(bag_dir)
            self.store.save(cur)

        # Brief check that session stayed alive and bag folder began initializing
        time.sleep(0.8)
        if not self.tmux.has_session(RECORDER_TMUX_SESSION):
            with self.store.short_lock():
                cur = self.store.load()
                cur.owned.recorder_tmux_session = None
                self.store.save(cur)
            return RecordActionResult(
                False,
                "RECORDER_EXITED_EARLY",
                "ros2 bag record 启动后立即退出，请检查 ROS 环境与输出目录权限。",
            )

        # Copy manifest inside bag_dir once created by ros2 bag record
        for _ in range(15):
            if bag_dir.is_dir():
                (bag_dir / "run_manifest.json").write_text(
                    json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
                break
            time.sleep(0.2)

        details.append(f"录包目录：{bag_dir}")
        details.append(f"元数据清单：{manifest_path}")
        return RecordActionResult(
            True,
            "RECORDING_STARTED",
            f"已启动受管录包（模式：{spec.label}，会话：{RECORDER_TMUX_SESSION}）。",
            bag_dir=str(bag_dir),
            details=details,
        )

    def stop_recording(self, *, flush_timeout_s: float = 15.0) -> RecordActionResult:
        with self.store.short_lock():
            state = self.store.load()
            owned_sess = state.owned.recorder_tmux_session
            bag_dir_str = state.owned.active_bag_dir

        session_live = self.tmux.has_session(RECORDER_TMUX_SESSION)
        if not owned_sess and not session_live:
            return RecordActionResult(False, "NOT_RECORDING", "当前没有正在运行的受管录包。")
        if session_live and owned_sess != RECORDER_TMUX_SESSION:
            return RecordActionResult(
                False,
                "UNCLAIMED_RECORDER",
                f"检测到外部启动的同名会话 {RECORDER_TMUX_SESSION}（非本工具认领），拒绝盲目终止。",
            )

        if session_live:
            self.tmux.send_sigint(RECORDER_TMUX_SESSION)

        clean_exit = self._wait_for_recorder_exit(
            RECORDER_TMUX_SESSION, timeout_s=flush_timeout_s
        )

        with self.store.short_lock():
            cur = self.store.load()
            cur.owned.recorder_tmux_session = None
            cur.owned.active_bag_dir = None
            self.store.save(cur)

        return self.finalize_and_verify_bag(
            Path(bag_dir_str) if bag_dir_str else None, clean_stop=clean_exit
        )

    def finalize_and_verify_bag(
        self, bag_dir: Optional[Path], *, clean_stop: bool
    ) -> RecordActionResult:
        details: List[str] = []
        if not clean_stop:
            details.append(
                "警告：录包进程在超时时间内未自行退出，已保留现场数据并标记为不完整停录（未强制删除数据）。"
            )
        if bag_dir is None or not bag_dir.exists():
            return RecordActionResult(
                False,
                "BAG_DIR_MISSING",
                f"停录后未找到包目录：{bag_dir}",
                details=details,
            )

        # Update manifest both sidecar & inside bag_dir
        sidecar = bag_dir.parent / f"{bag_dir.name}.manifest.json"
        manifest_in_bag = bag_dir / "run_manifest.json"
        manifest_data: Dict[str, object] = {}
        for mp in (manifest_in_bag, sidecar):
            if mp.is_file():
                try:
                    manifest_data = json.loads(mp.read_text(encoding="utf-8"))
                    break
                except Exception:
                    pass
        manifest_data["stopped_at"] = utc_now_iso()
        manifest_data["clean_stop"] = clean_stop
        serialized = json.dumps(manifest_data, indent=2, ensure_ascii=False) + "\n"
        manifest_in_bag.write_text(serialized, encoding="utf-8")
        if sidecar.is_file():
            sidecar.write_text(serialized, encoding="utf-8")

        report = self.verifier.verify(bag_dir)
        text_report = format_report_text(report)
        (bag_dir / "bag_check_report.json").write_text(
            json.dumps(report.to_dict(), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        (bag_dir / "bag_check_report.txt").write_text(text_report + "\n", encoding="utf-8")
        details.append(text_report)

        overall_ok = (
            clean_stop
            and report.file_integrity.verdict == "PASS"
            and report.data_analyzability.verdict in ("PASS", "WARN")
            and report.anomaly_scan.verdict != "FAIL"
        )
        return RecordActionResult(
            overall_ok,
            "BAG_VERIFIED" if overall_ok else "BAG_ISSUES_FOUND",
            f"录包已停止并完成三栏自动体检（目录：{bag_dir}）。",
            bag_dir=str(bag_dir),
            details=details,
            verification=report,
        )

    def _wait_for_recorder_exit(self, session: str, timeout_s: float) -> bool:
        deadline = time.monotonic() + max(1.0, timeout_s)
        while time.monotonic() < deadline:
            if not self.tmux.has_session(session):
                return True
            time.sleep(0.2)
        return not self.tmux.has_session(session)
