"""Managed rosbag recording with independent RecorderLease generation and ENOSPC-safe teardown."""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shlex
import sys
import time
from typing import Dict, List, Optional
import uuid

from .bag_verifier import BagVerifier, format_report_text
from .models import (
    BagVerificationReport,
    PROFILES,
    RECORDER_TMUX_SESSION,
    RecorderLease,
)
from .ros_probe import RosProbe
from .state_lock import StateStore, utc_now_iso
from .system_adapters import (
    CommandRunner,
    TmuxAdapter,
    TriState,
    disk_free_gb,
    query_git_metadata,
)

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
    "/command/cmd_twist_smoothed",
    "/cmd_vel",
    "/goal_pose",
    "/plan",
    "/transformed_global_plan",
    "/trajectories",
    "/navigate_to_pose/_action/status",
    "/follow_path/_action/status",
)


@dataclass
class RecordActionResult:
    ok: bool
    code: str
    message: str
    bag_dir: Optional[str] = None
    recorder_id: Optional[str] = None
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
        if "/command/cmd_twist_smoothed" not in task:
            task.append("/command/cmd_twist_smoothed")
        return req, task

    def start_recording(
        self,
        *,
        profile_override: Optional[str] = None,
        tag: Optional[str] = None,
        skip_live_preflight: bool = False,
        require_stack_ready: bool = True,
    ) -> RecordActionResult:
        # 0. Pre-check tmux session tri-state OUTSIDE any lock!
        sess_state, _, sess_err = self.tmux.probe_session(RECORDER_TMUX_SESSION)
        if sess_state == TriState.ERROR:
            return RecordActionResult(
                False,
                "TMUX_PROBE_ERROR",
                f"无法核实录包 tmux 会话状态：{sess_err}",
            )
        if sess_state == TriState.PRESENT:
            lease = self.store.load_recorder()
            return RecordActionResult(
                False,
                "ALREADY_RECORDING",
                f"已有正在运行的录包会话（{RECORDER_TMUX_SESSION}，目录：{lease.bag_dir or '外部未认领'}）。"
                "请先停止当前录包。",
            )

        stack_state = self.store.load()
        if self.store.is_stop_requested() or stack_state.phase in ("STOPPING", "FAULT"):
            return RecordActionResult(
                False,
                "STACK_STOPPING_OR_FAULT",
                f"当前导航栈处于 {stack_state.phase}（或正在停止），拒绝新建录包。",
            )
        if stack_state.phase == "STARTING" or (
            require_stack_ready and stack_state.phase != "READY"
        ):
            return RecordActionResult(
                False,
                "STACK_NOT_READY",
                f"当前导航栈尚未就绪（阶段={stack_state.phase}）；标准录包仅在导航确认 READY 后可用。",
            )

        expected_stack_run_id = stack_state.run_id
        profile_name = profile_override or stack_state.profile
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

        # Preflight check OUTSIDE locks
        if not skip_live_preflight:
            core_continuous = ["/aft_mapped_to_init", "/tf"]
            if spec.is_25d:
                core_continuous.extend(["/cloud_registered", "/elevation_mapping_node/elevation_map"])
            snap = self.ros_probe.snapshot(
                sample_topics=core_continuous,
                topic_age_limits=dict(spec.required_live_topic_limits),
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

        # 1. Claim RecorderLease under millisecond lock ONLY (no subprocess inside lock!)
        my_rec_id = uuid.uuid4().hex
        with self.store.recorder_short_lock():
            cur_stack = self.store.load()
            if self.store.is_stop_requested() or cur_stack.phase in ("STOPPING", "FAULT"):
                return RecordActionResult(
                    False,
                    "STACK_STOPPING_OR_FAULT",
                    "启动录包前检测到导航栈正在停机或处于故障态，已中止新建录包。",
                )
            if cur_stack.phase == "STARTING" or (
                require_stack_ready and cur_stack.phase != "READY"
            ):
                return RecordActionResult(
                    False,
                    "STACK_NOT_READY",
                    f"提交录包租约时导航栈已不再处于 READY（当前阶段={cur_stack.phase}），已拒绝新建录包。",
                )
            if (
                expected_stack_run_id is not None
                and cur_stack.run_id != expected_stack_run_id
            ):
                return RecordActionResult(
                    False,
                    "STACK_RUN_CHANGED",
                    "预检期间导航栈运行实例已变更，已取消旧录包请求，请重新确认当前模式。",
                )
            prev_lease = self.store.load_recorder()
            if prev_lease.active and not prev_lease.stopping:
                return RecordActionResult(
                    False,
                    "ALREADY_RECORDING",
                    f"已有活跃受管录包租约（recorder_id={prev_lease.recorder_id}）。",
                )
            new_gen = prev_lease.generation + 1
            lease = RecorderLease(
                active=True,
                generation=new_gen,
                recorder_id=my_rec_id,
                stack_run_id=cur_stack.run_id,
                tmux_session=RECORDER_TMUX_SESSION,
                session_token=None,
                bag_dir=str(bag_dir),
                profile=spec.name,
                started_at=utc_now_iso(),
                stopping=False,
            )
            self.store.save_recorder(lease)

        manifest: Dict[str, object] = {
            "recorder_id": my_rec_id,
            "recorder_generation": new_gen,
            "stack_run_id": lease.stack_run_id,
            "bag_name": bag_name,
            "bag_dir": str(bag_dir),
            "profile": spec.name,
            "recording_profile": spec.recording_profile,
            "params_file": str(
                self.project_root / "src/fishbot_navigation2/config" / spec.params_file
            ),
            "livo_mode": stack_state.livo_mode,
            "livo_build_id": stack_state.livo_build_id,
            "git_sha": git_sha,
            "git_dirty": git_dirty,
            "ros_domain_id": self.ros_domain_id,
            "rmw_implementation": self.rmw_implementation,
            "started_at": lease.started_at,
            "stopped_at": None,
            "clean_stop": None,
            "required_topics": req_topics,
            "task_topics": task_topics,
        }
        manifest_path.write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )

        # 2. Atomically create recorder tmux session OUTSIDE lock (fails on duplicate name, returns exact instance token!)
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
        ok_create, sess_tok, create_err = self.tmux.create_session_atomic(
            RECORDER_TMUX_SESSION,
            window_name="recorder",
            command=f"bash -lc {shlex.quote(rec_cmd)}",
            run_id=my_rec_id,
            timeout=5.0,
        )
        if not ok_create or not sess_tok:
            self._clear_lease_if_matches(my_rec_id)
            return RecordActionResult(
                False,
                "RECORDER_START_FAILED",
                f"原子创建录包 tmux 会话失败（不会覆盖外部同名会话）：{create_err}",
            )

        # 3. Re-verify under millisecond lock that stop_all did NOT happen during tmux spawn!
        abort_now = False
        with self.store.recorder_short_lock():
            cur_stack = self.store.load()
            cur_lease = self.store.load_recorder()
            if (
                self.store.is_stop_requested()
                or cur_stack.phase in ("STOPPING", "FAULT")
                or (require_stack_ready and cur_stack.phase != "READY")
                or (expected_stack_run_id is not None and cur_stack.run_id != expected_stack_run_id)
                or cur_lease.recorder_id != my_rec_id
                or cur_lease.stopping
            ):
                abort_now = True
            else:
                cur_lease.session_token = sess_tok
                self.store.save_recorder(cur_lease)

        if abort_now:
            if sess_tok:
                self.tmux.stop_session(
                    RECORDER_TMUX_SESSION,
                    expected_token=sess_tok,
                    require_token=True,
                    grace_seconds=2.0,
                )
            self._clear_lease_if_matches(my_rec_id)
            return RecordActionResult(
                False,
                "INTERRUPTED_BY_STOP",
                "录包启动瞬间收到全栈停止请求，已自动回撤新录包会话。",
            )

        time.sleep(0.5)
        if not self.tmux.has_session(RECORDER_TMUX_SESSION):
            self._clear_lease_if_matches(my_rec_id)
            return RecordActionResult(
                False,
                "RECORDER_EXITED_EARLY",
                "ros2 bag record 启动后立即退出，请检查 ROS 环境与输出目录权限。",
            )

        for _ in range(12):
            if bag_dir.is_dir():
                try:
                    (bag_dir / "run_manifest.json").write_text(
                        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8",
                    )
                except OSError:
                    pass
                break
            time.sleep(0.15)

        details.append(f"录包租约 ID：{my_rec_id} (gen={new_gen})")
        details.append(f"录包目录：{bag_dir}")
        details.append(f"元数据清单：{manifest_path}")
        return RecordActionResult(
            True,
            "RECORDING_STARTED",
            f"已启动受管录包（模式：{spec.label}，会话：{RECORDER_TMUX_SESSION}）。",
            bag_dir=str(bag_dir),
            recorder_id=my_rec_id,
            details=details,
        )

    def notify_stack_stopping_receipt(
        self, *, expected_stack_run_id: Optional[str] = None
    ) -> Optional[Dict[str, str]]:
        """100% non-blocking, exception-proof recorder handoff invoked AFTER stack teardown.

        Does ZERO synchronous tmux commands, ZERO recorder locks, and ZERO sleeps so slow tmux
        or ENOSPC on the recording disk can NEVER delay or abort stack shutdown.
        When `expected_stack_run_id` is given (e.g. rollback), ONLY hands off a lease bound to that exact run!
        """
        try:
            lease = self.store.load_recorder()
            if not lease.active or not lease.recorder_id or not lease.tmux_session:
                return None
            if (
                expected_stack_run_id is not None
                and lease.stack_run_id != expected_stack_run_id
            ):
                return None
            bag_dir_str = lease.bag_dir or ""
            report_path_str = (
                str(Path(bag_dir_str) / "bag_check_report.json") if bag_dir_str else ""
            )
            if not lease.session_token:
                return {
                    "status": "missing_token",
                    "recorder_id": lease.recorder_id,
                    "bag_dir": bag_dir_str,
                    "report_path": report_path_str,
                    "note": (
                        f"录包租约 (id={lease.recorder_id[:8]}) 缺少实例 token，"
                        "跳过自动发信号（请手动核查后执行 record stop）"
                    ),
                }

            bg_log = self.store.logs_dir / f"bag_finalize_{lease.recorder_id[:8]}.log"
            scripts_dir = str(self.project_root / "scripts")
            env = os.environ.copy()
            env["PYTHONPATH"] = (
                f"{scripts_dir}:{env['PYTHONPATH']}" if env.get("PYTHONPATH") else scripts_dir
            )
            self.runner.spawn_detached(
                [
                    sys.executable,
                    "-m",
                    "nav_ctl.cli",
                    "--project-root",
                    str(self.project_root),
                    "--state-dir",
                    str(self.store.runtime_dir),
                    "_finalize-bag-bg",
                    "--recorder-id",
                    lease.recorder_id,
                    "--session",
                    lease.tmux_session,
                    "--session-token",
                    lease.session_token,
                    "--bag-dir",
                    bag_dir_str,
                    "--send-sigint",
                ],
                env=env,
                cwd=self.project_root,
                log_file=bg_log,
            )
            note = (
                f"已派发后台独立录包收尾与三栏验包任务 (id={lease.recorder_id[:8]}, token={lease.session_token})"
                + (f"（目录：{bag_dir_str}）" if bag_dir_str else "")
            )
            return {
                "status": "dispatched",
                "recorder_id": lease.recorder_id,
                "bag_dir": bag_dir_str,
                "report_path": report_path_str,
                "note": note,
            }
        except Exception as exc:
            return {
                "status": "error",
                "recorder_id": "",
                "bag_dir": "",
                "report_path": "",
                "note": f"录包后台收尾触发异常（未影响导航停栈，请手动执行 record stop）：{exc}",
            }

    def notify_stack_stopping_best_effort(
        self, *, expected_stack_run_id: Optional[str] = None
    ) -> Optional[str]:
        receipt = self.notify_stack_stopping_receipt(
            expected_stack_run_id=expected_stack_run_id
        )
        return receipt["note"] if receipt else None

    def run_detached_finalize(
        self,
        *,
        expected_recorder_id: str,
        session: str,
        session_token: str,
        bag_dir: Optional[Path],
        send_sigint: bool = True,
        flush_timeout_s: float = 15.0,
    ) -> RecordActionResult:
        """Background worker entrypoint: verifies instance token, sends SIGINT, waits exit, verifies bag."""
        if not session_token:
            return RecordActionResult(
                False,
                "MISSING_SESSION_TOKEN",
                f"后台收尾拒绝按名称操作 {session}（缺少实例 token）。",
                bag_dir=str(bag_dir) if bag_dir else None,
                recorder_id=expected_recorder_id,
            )

        try:
            with self.store.recorder_short_lock():
                cur = self.store.load_recorder()
                if cur.recorder_id == expected_recorder_id:
                    cur.stopping = True
                    self.store.save_recorder(cur)
        except Exception:
            pass

        st_inst, err_inst = self.tmux.probe_token_alive(session_token)
        if st_inst == TriState.ERROR:
            return RecordActionResult(
                False,
                "TMUX_PROBE_ERROR",
                f"后台收尾检查录包实例 {session_token} 失败：{err_inst}",
                bag_dir=str(bag_dir) if bag_dir else None,
                recorder_id=expected_recorder_id,
            )

        if st_inst == TriState.PRESENT and send_sigint:
            ok_sig, msg_sig = self.tmux.send_sigint(
                session, expected_token=session_token, require_token=True
            )
            if not ok_sig:
                return RecordActionResult(
                    False,
                    "RECORDER_IDENTITY_MISMATCH",
                    f"后台收尾拒绝向外部同名会话发信号：{msg_sig}",
                    bag_dir=str(bag_dir) if bag_dir else None,
                    recorder_id=expected_recorder_id,
                )

        if st_inst == TriState.ABSENT:
            return self.finalize_by_recorder_id(
                expected_recorder_id=expected_recorder_id,
                bag_dir=bag_dir,
                clean_stop=None,
                process_exited=True,
                stop_reason="exited_before_stop",
            )

        clean = self._wait_for_recorder_token_exit(session_token, timeout_s=flush_timeout_s)
        return self.finalize_by_recorder_id(
            expected_recorder_id=expected_recorder_id,
            bag_dir=bag_dir,
            clean_stop=clean,
            process_exited=clean,
            stop_reason="sigint_clean" if clean else "sigint_timeout",
        )

    def stop_recording(
        self, *, adopt_legacy: bool = False, flush_timeout_s: float = 15.0
    ) -> RecordActionResult:
        lease = self.store.load_recorder()
        st, cur_tok, err = self.tmux.probe_session(RECORDER_TMUX_SESSION)
        if st == TriState.ERROR:
            return RecordActionResult(
                False, "TMUX_PROBE_ERROR", f"检查录包会话状态失败：{err}"
            )

        if not lease.active and st == TriState.ABSENT:
            return RecordActionResult(False, "NOT_RECORDING", "当前没有正在运行的受管录包。")

        target_token: Optional[str] = lease.session_token
        if st == TriState.PRESENT:
            missing_or_mismatch = (
                not lease.active
                or not lease.session_token
                or not cur_tok
                or cur_tok != lease.session_token
            )
            if missing_or_mismatch:
                if not adopt_legacy:
                    return RecordActionResult(
                        False,
                        "UNCLAIMED_RECORDER",
                        f"检测到外部或实例身份不匹配的会话 {RECORDER_TMUX_SESSION}"
                        f"（认领={lease.session_token or '无'}，当前={cur_tok or '无'}），拒绝盲目终止；"
                        "如需显式接管，请加 --adopt-legacy。",
                    )
                if not cur_tok:
                    return RecordActionResult(
                        False,
                        "TMUX_TOKEN_MISSING",
                        f"无法获取 {RECORDER_TMUX_SESSION} 的实例 token，拒绝按名称发信号。",
                    )
                target_token = cur_tok

            ok_sig, msg_sig = self.tmux.send_sigint(
                RECORDER_TMUX_SESSION, expected_token=target_token, require_token=True
            )
            if not ok_sig:
                return RecordActionResult(False, "RECORDER_SIGINT_FAILED", msg_sig)

        rec_id = lease.recorder_id or "adopted_legacy"
        bag_dir_str = lease.bag_dir
        early_exited = st == TriState.ABSENT and lease.active
        if early_exited:
            res = self.finalize_by_recorder_id(
                expected_recorder_id=rec_id,
                bag_dir=Path(bag_dir_str) if bag_dir_str else None,
                clean_stop=None,
                process_exited=True,
                stop_reason="exited_before_stop",
            )
            res.details.insert(
                0,
                "提示：受管录包进程在进入停录前已提前退出（停录方式/退出码未证实，非本次 SIGINT 优雅停录），已释放旧租约并完成留存数据三栏体检。",
            )
            return res

        if st == TriState.PRESENT and target_token:
            clean_exit = self._wait_for_recorder_token_exit(
                target_token, timeout_s=flush_timeout_s
            )
        else:
            clean_exit = False
        return self.finalize_by_recorder_id(
            expected_recorder_id=rec_id,
            bag_dir=Path(bag_dir_str) if bag_dir_str else None,
            clean_stop=clean_exit,
            process_exited=clean_exit,
            stop_reason="sigint_clean" if clean_exit else "sigint_timeout",
        )

    def finalize_by_recorder_id(
        self,
        *,
        expected_recorder_id: str,
        bag_dir: Optional[Path],
        clean_stop: Optional[bool],
        process_exited: Optional[bool] = None,
        stop_reason: Optional[str] = None,
    ) -> RecordActionResult:
        """Finalize manifest & 3-column check bound to `expected_recorder_id`.

        Separates `process_exited` (whether lease can be released for new recordings) from
        `clean_stop` / `stop_reason` (whether SIGINT graceful shutdown was actually confirmed).
        """
        exited = bool(clean_stop) if process_exited is None else bool(process_exited)
        reason = stop_reason or (
            "sigint_clean"
            if clean_stop is True
            else ("sigint_timeout" if clean_stop is False else "exited_before_stop")
        )
        details: List[str] = []
        if exited:
            self._clear_lease_if_matches(expected_recorder_id)
        else:
            details.append(
                "警告：录包进程在超时时间内未退出，已保留现场数据与租约所有权（可再次执行 record stop 重试）并标记为不完整停录。"
            )
            try:
                with self.store.recorder_short_lock():
                    cur = self.store.load_recorder()
                    if cur.recorder_id == expected_recorder_id:
                        cur.stopping = True
                        self.store.save_recorder(cur)
            except OSError:
                pass

        if bag_dir is None or not bag_dir.exists():
            return RecordActionResult(
                False,
                "BAG_DIR_MISSING",
                f"停录后未找到包目录：{bag_dir}",
                recorder_id=expected_recorder_id,
                details=details,
            )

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
        # Guard against overwriting manifest if directory somehow belongs to another recorder_id
        rec_in_manifest = manifest_data.get("recorder_id")
        if (
            rec_in_manifest
            and expected_recorder_id != "adopted_legacy"
            and rec_in_manifest != expected_recorder_id
        ):
            return RecordActionResult(
                False,
                "RECORDER_GENERATION_MISMATCH",
                f"包目录租约 ({rec_in_manifest}) 与当前收尾租约 ({expected_recorder_id}) 不一致，跳过覆盖。",
                bag_dir=str(bag_dir),
                recorder_id=expected_recorder_id,
            )

        manifest_data["stopped_at"] = utc_now_iso()
        manifest_data["clean_stop"] = clean_stop
        manifest_data["process_exited"] = exited
        manifest_data["stop_reason"] = reason
        serialized = json.dumps(manifest_data, indent=2, ensure_ascii=False) + "\n"
        try:
            manifest_in_bag.write_text(serialized, encoding="utf-8")
            if sidecar.is_file():
                sidecar.write_text(serialized, encoding="utf-8")
        except OSError as exc:
            details.append(f"写入 manifest 停录状态失败：{exc}")

        report = self.verifier.verify(bag_dir)
        text_report = format_report_text(report)
        try:
            (bag_dir / "bag_check_report.json").write_text(
                json.dumps(report.to_dict(), indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8",
            )
            (bag_dir / "bag_check_report.txt").write_text(
                text_report + "\n", encoding="utf-8"
            )
        except OSError as exc:
            details.append(f"保存验包报告文件失败（可能磁盘已满）：{exc}")

        details.append(text_report)
        if reason == "exited_before_stop":
            overall_ok = exited and not report.has_failure()
            return RecordActionResult(
                overall_ok,
                "BAG_VERIFIED_EARLY_EXIT" if overall_ok else "BAG_ISSUES_FOUND",
                f"录包进程此前已提前退出（停录方式未证实），已释放旧租约并完成三栏体检（目录：{bag_dir}）。",
                bag_dir=str(bag_dir),
                recorder_id=expected_recorder_id,
                details=details,
                verification=report,
            )
        overall_ok = (clean_stop is True) and not report.has_failure()
        return RecordActionResult(
            overall_ok,
            "BAG_VERIFIED" if overall_ok else "BAG_ISSUES_FOUND",
            f"录包已停止并完成三栏自动体检（目录：{bag_dir}）。",
            bag_dir=str(bag_dir),
            recorder_id=expected_recorder_id,
            details=details,
            verification=report,
        )

    def _clear_lease_if_matches(self, expected_recorder_id: str) -> None:
        try:
            with self.store.recorder_short_lock():
                cur = self.store.load_recorder()
                if (
                    expected_recorder_id == "adopted_legacy"
                    or cur.recorder_id == expected_recorder_id
                ):
                    self.store.save_recorder(RecorderLease(generation=cur.generation))
        except OSError:
            pass

    def _wait_for_recorder_token_exit(self, session_token: str, timeout_s: float) -> bool:
        deadline = time.monotonic() + max(0.5, timeout_s)
        while time.monotonic() < deadline:
            st, _ = self.tmux.probe_token_alive(session_token)
            if st == TriState.ABSENT:
                return True
            time.sleep(0.2)
        st_final, _ = self.tmux.probe_token_alive(session_token)
        return st_final == TriState.ABSENT
