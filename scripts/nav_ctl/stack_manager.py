"""Stack lifecycle manager: interruptible start, priority re-entrant stop, and live status."""

from __future__ import annotations

from dataclasses import dataclass, field
import os
from pathlib import Path
import shlex
import sys
import time
from typing import Dict, List, Optional
import uuid

from .models import (
    CORE_LIFECYCLE_NODES,
    ELEVATION_CONTAINER_NAME,
    MANAGED_LIVO_SESSIONS,
    MANAGED_NAV_SESSIONS,
    PROFILES,
    OwnedResources,
    ProfileSpec,
    RECORDER_TMUX_SESSION,
    RuntimeState,
    StopSafetyOutcome,
)
from .ros_probe import RosGraphSnapshot, RosProbe
from .state_lock import StateStore, utc_now_iso
from .system_adapters import (
    CommandRunner,
    DockerAdapter,
    TmuxAdapter,
    disk_free_gb,
    interruptible_sleep,
    query_git_metadata,
)

DEFAULT_LIVO_DIR = Path("/home/nvidia/wsnew/start&close_script")
DEFAULT_TIMING_PREFIX = Path("/home/nvidia/.cache/fastlivo_timing_install/on_optimized_0b4da33")


@dataclass
class StackActionResult:
    ok: bool
    code: str
    message: str
    details: List[str] = field(default_factory=list)
    stop_safety: Optional[StopSafetyOutcome] = None
    recorder_note: Optional[str] = None


class StackManager:
    def __init__(
        self,
        project_root: Path,
        store: StateStore,
        runner: Optional[CommandRunner] = None,
        ros_probe: Optional[RosProbe] = None,
        livo_dir: Optional[Path] = None,
        timing_prefix: Optional[Path] = None,
    ) -> None:
        self.project_root = project_root.resolve()
        self.store = store
        self.runner = runner or CommandRunner()
        self.tmux = TmuxAdapter(self.runner)
        self.docker = DockerAdapter(self.runner)
        self.ros_domain_id = os.environ.get("ROS_DOMAIN_ID", "42")
        self.rmw_implementation = os.environ.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
        self.ros_probe = ros_probe or RosProbe(
            self.project_root,
            ros_domain_id=self.ros_domain_id,
            rmw_implementation=self.rmw_implementation,
        )
        self.livo_dir = livo_dir or Path(
            os.environ.get("MPPI_LIVO_SCRIPT_DIR", str(DEFAULT_LIVO_DIR))
        )
        self.timing_prefix = timing_prefix or Path(
            os.environ.get("MPPI_FASTLIVO_TIMING_PREFIX", str(DEFAULT_TIMING_PREFIX))
        )

    # ------------------------------------------------------------------
    # START
    # ------------------------------------------------------------------
    def start(
        self,
        profile_name: str,
        *,
        livo_mode: str = "standard",
        dry_run: bool = False,
        allow_unvalidated_2d: bool = False,
        clear_fault: bool = False,
        livo_wait_s: float = 5.0,
        elevation_wait_s: float = 5.0,
        readiness_timeout_s: float = 25.0,
    ) -> StackActionResult:
        if profile_name not in PROFILES:
            return StackActionResult(
                False, "INVALID_PROFILE", f"未知导航模式：{profile_name}（可选：{', '.join(PROFILES)}）"
            )
        spec = PROFILES[profile_name]
        if not spec.enabled_for_field and not allow_unvalidated_2d:
            return StackActionResult(
                False,
                "PROFILE_DISABLED",
                f"拒绝启动 {spec.label}：{spec.disabled_reason}",
            )

        if livo_mode not in ("standard", "timing"):
            return StackActionResult(False, "INVALID_LIVO_MODE", f"未知定位模式：{livo_mode}")
        if livo_mode == "timing" and profile_name != "height_jump":
            return StackActionResult(
                False,
                "TIMING_BOUND_TO_HEIGHT_JUMP",
                "当前 timing 定位脚本硬绑定 height_jump，尚未拆出独立定位入口并通过交叉验收；"
                "HeightObstacle / 2D 请使用默认 standard 定位。",
            )

        livo_build_id: Optional[str] = None
        if livo_mode == "timing":
            build_id_file = self.timing_prefix / "share/fast_livo/FASTLIVO_BUILD_ID"
            if not build_id_file.is_file():
                return StackActionResult(
                    False,
                    "TIMING_BUILD_ID_MISSING",
                    f"找不到 timing 定位版本标识文件：{build_id_file}",
                )
            livo_build_id = build_id_file.read_text(encoding="utf-8").strip()

        if dry_run:
            return self._preview_start(spec, livo_mode=livo_mode, livo_build_id=livo_build_id)

        # Pre-check live system outside lock first (fast & non-blocking)
        live_conflicts = self._detect_live_conflicts()
        if live_conflicts:
            return StackActionResult(
                False,
                "CONFLICT_ACTIVE_RESOURCES",
                "拒绝启动：检测到已有运行中的导航/定位或 /cmd_vel 发布者，请先执行「一键停止」。",
                details=live_conflicts,
            )

        git_sha, git_dirty = query_git_metadata(self.project_root, self.runner)

        # Short lock ONLY to validate & claim STARTING state
        with self.store.short_lock():
            cur = self.store.load()
            if cur.phase in ("STARTING", "STOPPING"):
                return StackActionResult(
                    False,
                    "BUSY_PHASE",
                    f"当前处于 {cur.phase} 阶段，拒绝并发启动。",
                )
            if cur.phase == "FAULT" and not clear_fault:
                return StackActionResult(
                    False,
                    "FAULT_LATCHED",
                    f"上一次运行存在未清除故障（{cur.fault_reason}）。"
                    "请先运行一次「一键停止」确认环境干净（或传 --clear-fault）后再启动。",
                )
            self.store.clear_stop_request()
            my_run_id = uuid.uuid4().hex
            state = RuntimeState(
                phase="STARTING",
                run_id=my_run_id,
                profile=spec.name,
                livo_mode=livo_mode,
                livo_build_id=livo_build_id,
                git_sha=git_sha,
                git_dirty=git_dirty,
                params_file=spec.params_file,
                ros_domain_id=self.ros_domain_id,
                rmw_implementation=self.rmw_implementation,
                started_at=utc_now_iso(),
                owned=OwnedResources(
                    recorder_tmux_session=cur.owned.recorder_tmux_session,
                    active_bag_dir=cur.owned.active_bag_dir,
                ),
            )
            self.store.save(state)

        def should_abort() -> bool:
            if self.store.is_stop_requested():
                return True
            cur_st = self.store.load()
            return cur_st.run_id != my_run_id or cur_st.phase in ("STOPPING", "IDLE")

        # Sync tmux global env if tmux server is running
        self.tmux.set_global_env("ROS_DOMAIN_ID", self.ros_domain_id)
        self.tmux.set_global_env("RMW_IMPLEMENTATION", self.rmw_implementation)

        # Stage 1: LIVO (or integrated timing script)
        if should_abort():
            return self._abort_interrupted_start("启动前收到停止请求", my_run_id)

        if livo_mode == "timing":
            # Timing script starts livo_system_timing + elevation_env + mppi_nav_height_jump
            if not self._update_owned(
                my_run_id,
                livo_tmux_session="livo_system_timing",
                started_elevation_container=True,
                nav_tmux_session="mppi_nav_height_jump",
            ):
                return self._abort_interrupted_start("认领 timing 资源前已被停止打断", my_run_id)
            res = self.runner.run(
                ["/bin/bash", str(self.project_root / "scripts/start_all_height_jump_timing.sh")],
                timeout=60.0,
                cwd=self.project_root,
            )
            if res.returncode != 0:
                return self._rollback_failed_start(
                    f"timing 全栈启动脚本失败({res.returncode}): {(res.stderr or res.stdout).strip()}"
                )
        else:
            start_livo_sh = self.livo_dir / "start_livo.sh"
            if not start_livo_sh.is_file():
                return self._rollback_failed_start(f"找不到定位启动脚本：{start_livo_sh}")
            if not self._update_owned(my_run_id, livo_tmux_session="livo_system"):
                return self._abort_interrupted_start("认领 LIVO 前已被停止打断", my_run_id)
            res = self.runner.run(
                ["/bin/bash", str(start_livo_sh)],
                timeout=25.0,
                cwd=self.livo_dir,
            )
            if res.returncode != 0:
                return self._rollback_failed_start(
                    f"LIVO 启动失败({res.returncode}): {(res.stderr or res.stdout).strip()}"
                )
            if not interruptible_sleep(livo_wait_s, should_abort):
                return self._abort_interrupted_start("LIVO 启动等待期间收到停止请求", my_run_id)

            # Stage 2: Elevation Map container (2.5D only)
            if spec.requires_elevation_container:
                if should_abort():
                    return self._abort_interrupted_start("高程图启动前收到停止请求", my_run_id)
                if not self._update_owned(my_run_id, started_elevation_container=True):
                    return self._abort_interrupted_start("认领高程图容器前已被停止打断", my_run_id)
                d_res = self.docker.start_container(ELEVATION_CONTAINER_NAME)
                if d_res.returncode != 0:
                    return self._rollback_failed_start(
                        f"高程图容器 {ELEVATION_CONTAINER_NAME} 启动失败: {(d_res.stderr or d_res.stdout).strip()}"
                    )
                elev_cmd = (
                    f"exec docker exec -it {ELEVATION_CONTAINER_NAME} bash -lc "
                    + shlex.quote(
                        "cd /root/elevation_map && "
                        "source /opt/ros/humble/setup.bash && "
                        "source install/setup.bash && "
                        f"export ROS_DOMAIN_ID={shlex.quote(self.ros_domain_id)} && "
                        f"export RMW_IMPLEMENTATION={shlex.quote(self.rmw_implementation)} && "
                        "exec ros2 launch elevation_mapping_cupy raw_elevation.launch.py"
                    )
                )
                g_res = self.runner.run(
                    ["gnome-terminal", "--window", "--title=Elevation Map", "--", "bash", "-c", elev_cmd],
                    timeout=10.0,
                )
                if g_res.returncode != 0:
                    return self._rollback_failed_start(
                        f"拉起高程图终端失败({g_res.returncode}): {(g_res.stderr or g_res.stdout).strip()}"
                    )
                if not interruptible_sleep(elevation_wait_s, should_abort):
                    return self._abort_interrupted_start("高程图等待期间收到停止请求", my_run_id)

            # Stage 3: Navigation tmux session
            if should_abort():
                return self._abort_interrupted_start("Nav2 启动前收到停止请求", my_run_id)
            nav_session = f"mppi_nav_{spec.nav_session_profile}"
            if not self._update_owned(my_run_id, nav_tmux_session=nav_session):
                return self._abort_interrupted_start("认领 Nav2 会话前已被停止打断", my_run_id)
            nav_cmd = (
                f"source {shlex.quote(str(self.project_root / 'scripts/lib/navigation_session.bash'))} && "
                f"start_navigation_session {shlex.quote(spec.nav_session_profile)} {shlex.quote(str(self.project_root))}"
            )
            n_res = self.runner.run(
                ["/bin/bash", "-c", nav_cmd],
                timeout=20.0,
                cwd=self.project_root,
            )
            if n_res.returncode != 0:
                return self._rollback_failed_start(
                    f"Nav2 会话启动失败({n_res.returncode}): {(n_res.stderr or n_res.stdout).strip()}"
                )

        # Stage 4: Readiness gate (lifecycle + sole /cmd_vel publisher + live input streams)
        ready_ok, ready_details, snap = self._wait_for_readiness(
            spec, timeout_s=readiness_timeout_s, should_abort=should_abort
        )
        if should_abort():
            return self._abort_interrupted_start("就绪检查期间收到停止请求", my_run_id)

        if not ready_ok:
            # Roll back claimed resources so half-broken stack is never left active!
            reason = "; ".join(ready_details) or "就绪门禁超时"
            return self._rollback_failed_start(f"就绪门禁未通过：{reason}", extra_details=ready_details)

        # Transition to READY
        notes = list(ready_details)
        if livo_mode == "standard":
            notes.append("定位后端：standard（无内置 FAST-LIVO2 耗时诊断埋点）")
        elif livo_build_id:
            notes.append(f"定位后端：timing（FASTLIVO_BUILD_ID={livo_build_id}）")

        with self.store.short_lock():
            cur = self.store.load()
            if self.store.is_stop_requested() or cur.run_id != my_run_id or cur.phase == "STOPPING":
                pass
            else:
                cur.phase = "READY"
                cur.fault_reason = None
                self.store.save(cur)
                return StackActionResult(
                    True,
                    "READY",
                    f"{spec.label} 已通过就绪门禁（5 个核心节点 active，/cmd_vel 唯一发布者为 /keep_alive_zero）。",
                    details=notes,
                )

        return self._abort_interrupted_start("就绪切换前收到停止请求", my_run_id)

    # ------------------------------------------------------------------
    # STOP (Highest priority, re-entrant, never blocked by bag check)
    # ------------------------------------------------------------------
    def stop(
        self,
        *,
        dry_run: bool = False,
        adopt_legacy: bool = False,
        clear_fault_on_clean: bool = True,
    ) -> StackActionResult:
        if dry_run:
            return StackActionResult(
                True,
                "DRY_RUN",
                "预览模式：将进入 STOPPING → 取消导航并观察 /cmd_vel 归零 → 独立触发受管录包收尾验包 → 依次停止 Nav2 / elevation_env / LIVO。",
            )

        # Signal stop IMMEDIATELY even before taking short_lock so any running start aborts!
        self.store.request_stop("user_stop")

        with self.store.short_lock():
            state = self.store.load()
            prev_fault = state.fault_reason
            state.phase = "STOPPING"
            state.run_id = None
            if adopt_legacy:
                for s in MANAGED_NAV_SESSIONS:
                    if self.tmux.has_session(s):
                        state.owned.nav_tmux_session = s
                        break
                for s in MANAGED_LIVO_SESSIONS:
                    if self.tmux.has_session(s):
                        state.owned.livo_tmux_session = s
                        break
                if self.docker.is_running(ELEVATION_CONTAINER_NAME):
                    state.owned.started_elevation_container = True
                if self.tmux.has_session(RECORDER_TMUX_SESSION):
                    state.owned.recorder_tmux_session = RECORDER_TMUX_SESSION
            self.store.save(state)

        details: List[str] = []
        fault_reasons: List[str] = []

        # Detect unclaimed resources so we report honestly without blindly killing foreign containers
        unclaimed = self._find_unclaimed_live_resources(state.owned)

        # Step 1: Safe velocity & action cancellation while keep_zero is still running
        nav_running = bool(
            state.owned.nav_tmux_session and self.tmux.has_session(state.owned.nav_tmux_session)
        )
        stop_safety: Optional[StopSafetyOutcome] = None
        if nav_running:
            stop_safety = self.ros_probe.cancel_and_observe_zero_cmd_vel()
            details.append(f"[停控 1/3] CancelGoal 状态：{stop_safety.cancel_status}")
            details.append(
                f"[停控 2/3] 最终 /cmd_vel 持续零速："
                f"{'已确认' if stop_safety.zero_cmd_observed else '未确认（超时或非零）'} "
                f"(持续 {stop_safety.zero_cmd_duration_s:.2f}s)"
            )
            details.append(
                "[停控 3/3] 底盘物理停稳：未确认（无独立轮速反馈，请现场目视确认；软件停机不替代底盘急停！）"
            )
            details.extend(stop_safety.notes)
            if stop_safety.cancel_status in ("timeout", "error") or not stop_safety.zero_cmd_observed:
                fault_reasons.append(
                    f"停机前零速/取消未完全确认(cancel={stop_safety.cancel_status}, zero={stop_safety.zero_cmd_observed})"
                )
        else:
            stop_safety = StopSafetyOutcome(
                cancel_status="skipped",
                zero_cmd_observed=False,
                zero_cmd_duration_s=0.0,
                notes=["无已认领的运行中 Nav2 会话，跳过 Action 取消与零速观测。"],
            )
            details.append("当前无本工具认领的 Nav2 会话在运行。")

        # Step 2: Hand off claimed bag recorder asynchronously (Option C: never block stack stop!)
        recorder_note: Optional[str] = None
        if state.owned.recorder_tmux_session and self.tmux.has_session(
            state.owned.recorder_tmux_session
        ):
            # Keep ~0.4s braking tail, send SIGINT, and spawn detached finalizer + 3-column verifier
            time.sleep(0.4)
            bag_dir = state.owned.active_bag_dir or ""
            self.tmux.send_sigint(state.owned.recorder_tmux_session)
            bg_log = self.store.logs_dir / f"bag_finalize_{int(time.time())}.log"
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
                    "_finalize-bag-bg",
                    "--session",
                    state.owned.recorder_tmux_session,
                    "--bag-dir",
                    bag_dir,
                ],
                env=env,
                cwd=self.project_root,
                log_file=bg_log,
            )
            recorder_note = (
                f"已向受管录包会话 ({state.owned.recorder_tmux_session}) 发送 SIGINT 并在后台独立落盘+三栏验包"
                + (f"（包目录：{bag_dir}，日志：{bg_log}）" if bag_dir else f"（日志：{bg_log}）")
            )
            details.append(f"[录包联动] {recorder_note}")

        # Step 3: Ordered teardown of claimed navigation -> elevation -> LIVO
        if state.owned.nav_tmux_session:
            if not self.tmux.stop_session(state.owned.nav_tmux_session, grace_seconds=2.0):
                fault_reasons.append(f"关闭导航会话失败：{state.owned.nav_tmux_session}")
            else:
                details.append(f"已关闭导航会话：{state.owned.nav_tmux_session}")

        if state.owned.started_elevation_container:
            if not self.docker.stop_container(ELEVATION_CONTAINER_NAME, timeout_s=10):
                fault_reasons.append(f"关闭高程图容器失败：{ELEVATION_CONTAINER_NAME}")
            else:
                details.append(f"已关闭高程图容器：{ELEVATION_CONTAINER_NAME}")

        if state.owned.livo_tmux_session:
            if state.owned.livo_tmux_session == "livo_system":
                stop_livo_sh = self.livo_dir / "stop_livo.sh"
                if stop_livo_sh.is_file():
                    self.runner.run(["/bin/bash", str(stop_livo_sh)], timeout=10.0)
            if not self.tmux.stop_session(state.owned.livo_tmux_session, grace_seconds=2.5):
                fault_reasons.append(f"关闭定位会话失败：{state.owned.livo_tmux_session}")
            else:
                details.append(f"已关闭定位会话：{state.owned.livo_tmux_session}")

        # Step 4: Verify post-stop ROS /cmd_vel graph
        snap = self.ros_probe.snapshot(sample_topics=(), check_lifecycle=False)
        if snap.probe_ok and snap.cmd_vel_publishers:
            pub_desc = ", ".join(
                f"{p.node_full_name}(PID={p.local_pids or '未知'})"
                for p in snap.cmd_vel_publishers
            )
            fault_reasons.append(f"停机后仍检测到 /cmd_vel 发布者：{pub_desc}（未自动强杀未知进程）")

        if unclaimed:
            details.append(
                "注意：检测到非本工具认领的同名资源未自动关闭："
                + ", ".join(unclaimed)
                + "（如需显式接管关闭，请执行 `nav_ctl.sh stop --adopt-legacy`）。"
            )

        with self.store.short_lock():
            final_state = self.store.load()
            final_state.owned = OwnedResources()
            if fault_reasons:
                final_state.phase = "FAULT"
                final_state.fault_reason = " | ".join(fault_reasons)
            else:
                final_state.phase = "IDLE"
                final_state.profile = None
                final_state.fault_reason = None if clear_fault_on_clean else prev_fault
            self.store.save(final_state)
            self.store.clear_stop_request()

        if fault_reasons:
            return StackActionResult(
                False,
                "STOP_COMPLETED_WITH_FAULT",
                "受管导航栈已执行有界停机，但存在未确认项或残留告警（已置故障保护，阻止盲目重启）："
                + "；".join(fault_reasons),
                details=details,
                stop_safety=stop_safety,
                recorder_note=recorder_note,
            )

        return StackActionResult(
            True,
            "STOPPED",
            "受管导航栈、高程图容器与定位会话已按安全顺序全部关闭。",
            details=details,
            stop_safety=stop_safety,
            recorder_note=recorder_note,
        )

    # ------------------------------------------------------------------
    # STATUS
    # ------------------------------------------------------------------
    def status(self) -> Dict[str, object]:
        state = self.store.load()
        spec = PROFILES.get(state.profile or "")
        sample_topics = spec.required_live_topics if spec else (
            "/aft_mapped_to_init",
            "/elevation_mapping_node/elevation_map",
        )
        live_tmux = self.tmux.list_sessions()
        active_nav_sessions = [s for s in MANAGED_NAV_SESSIONS if s in live_tmux]
        active_livo_sessions = [s for s in MANAGED_LIVO_SESSIONS if s in live_tmux]
        elev_running = self.docker.is_running(ELEVATION_CONTAINER_NAME)
        rec_running = RECORDER_TMUX_SESSION in live_tmux
        snap = self.ros_probe.snapshot(
            sample_topics=sample_topics,
            sample_window_s=0.9,
            check_lifecycle=bool(active_nav_sessions),
        )
        bags_root = self.project_root / "nav_experiment_toolkit" / "bags"
        return {
            "persisted_state": state.to_dict(),
            "live": {
                "nav_tmux_sessions": active_nav_sessions,
                "livo_tmux_sessions": active_livo_sessions,
                "elevation_container_running": elev_running,
                "recorder_tmux_running": rec_running,
                "disk_free_gb": round(disk_free_gb(bags_root), 2),
                "unclaimed_resources": self._find_unclaimed_live_resources(state.owned),
            },
            "ros": {
                "probe_ok": snap.probe_ok,
                "error": snap.error,
                "ros_domain_id": snap.ros_domain_id,
                "rmw_implementation": snap.rmw_implementation,
                "lifecycle_states": snap.lifecycle_states,
                "cmd_vel_publishers": [
                    {"node": p.node_full_name, "local_pids": p.local_pids}
                    for p in snap.cmd_vel_publishers
                ],
                "topic_freshness": {
                    k: {
                        "discovered": v.discovered,
                        "messages": v.messages_observed,
                        "fresh": v.fresh,
                        "age_s": v.latest_age_s,
                        "basis": v.freshness_basis,
                    }
                    for k, v in snap.topic_freshness.items()
                },
            },
        }

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _preview_start(
        self, spec: ProfileSpec, *, livo_mode: str, livo_build_id: Optional[str]
    ) -> StackActionResult:
        steps = [
            f"[预览 1] 启动定位后端 ({livo_mode})"
            + (f" build={livo_build_id}" if livo_build_id else f" -> {self.livo_dir / 'start_livo.sh'}"),
        ]
        if spec.requires_elevation_container:
            steps.append(
                f"[预览 2] 启动容器 {ELEVATION_CONTAINER_NAME} -> raw_elevation.launch.py"
            )
        steps.append(
            f"[预览 3] 启动导航会话 mppi_nav_{spec.nav_session_profile} ({spec.params_file})"
        )
        steps.append(
            f"[预览 4] 执行就绪门禁：5 个生命周期节点 active + 源话题新鲜 + /cmd_vel 唯一发布者 /keep_alive_zero"
        )
        return StackActionResult(True, "DRY_RUN", f"预览启动 {spec.label} 完成（未实际启动进程）。", details=steps)

    def _detect_live_conflicts(self) -> List[str]:
        conflicts: List[str] = []
        live_tmux = set(self.tmux.list_sessions())
        for s in MANAGED_NAV_SESSIONS:
            if s in live_tmux:
                conflicts.append(f"导航 tmux 会话仍在运行：{s}")
        for s in MANAGED_LIVO_SESSIONS:
            if s in live_tmux:
                conflicts.append(f"定位 tmux 会话仍在运行：{s}")
        if self.docker.is_running(ELEVATION_CONTAINER_NAME):
            conflicts.append(f"高程图容器仍在运行：{ELEVATION_CONTAINER_NAME}")

        snap = self.ros_probe.snapshot(sample_topics=(), check_lifecycle=False)
        if snap.probe_ok and snap.cmd_vel_publishers:
            for pub in snap.cmd_vel_publishers:
                conflicts.append(
                    f"检测到活跃 /cmd_vel 发布者：{pub.node_full_name} (本机 PID: {pub.local_pids or '未核实'})"
                )
        return conflicts

    def _find_unclaimed_live_resources(self, owned: OwnedResources) -> List[str]:
        unclaimed: List[str] = []
        live_tmux = set(self.tmux.list_sessions())
        for s in MANAGED_NAV_SESSIONS:
            if s in live_tmux and s != owned.nav_tmux_session:
                unclaimed.append(f"tmux:{s}")
        for s in MANAGED_LIVO_SESSIONS:
            if s in live_tmux and s != owned.livo_tmux_session:
                unclaimed.append(f"tmux:{s}")
        if self.docker.is_running(ELEVATION_CONTAINER_NAME) and not owned.started_elevation_container:
            unclaimed.append(f"docker:{ELEVATION_CONTAINER_NAME}")
        if RECORDER_TMUX_SESSION in live_tmux and owned.recorder_tmux_session != RECORDER_TMUX_SESSION:
            unclaimed.append(f"tmux:{RECORDER_TMUX_SESSION}")
        return unclaimed

    def _update_owned(
        self,
        expected_run_id: str,
        *,
        livo_tmux_session: Optional[str] = None,
        nav_tmux_session: Optional[str] = None,
        started_elevation_container: Optional[bool] = None,
    ) -> bool:
        with self.store.short_lock():
            cur = self.store.load()
            if cur.run_id != expected_run_id or self.store.is_stop_requested():
                return False
            if livo_tmux_session is not None:
                cur.owned.livo_tmux_session = livo_tmux_session
            if nav_tmux_session is not None:
                cur.owned.nav_tmux_session = nav_tmux_session
            if started_elevation_container is not None:
                cur.owned.started_elevation_container = started_elevation_container
            self.store.save(cur)
            return True

    def _abort_interrupted_start(self, msg: str, expected_run_id: str) -> StackActionResult:
        # Only run teardown if stop() hasn't already torn down and cleared this run_id
        cur = self.store.load()
        if cur.run_id == expected_run_id or self.store.is_stop_requested():
            self.stop(clear_fault_on_clean=True)
        return StackActionResult(False, "INTERRUPTED_BY_STOP", f"启动已被「一键停止」打断并回撤：{msg}")

    def _rollback_failed_start(
        self, reason: str, extra_details: Optional[List[str]] = None
    ) -> StackActionResult:
        with self.store.short_lock():
            state = self.store.load()
            owned = state.owned

        rollback_notes: List[str] = list(extra_details or [])
        if owned.nav_tmux_session:
            self.tmux.stop_session(owned.nav_tmux_session, grace_seconds=2.0)
            rollback_notes.append(f"已回滚导航会话：{owned.nav_tmux_session}")
        if owned.started_elevation_container:
            self.docker.stop_container(ELEVATION_CONTAINER_NAME, timeout_s=10)
            rollback_notes.append(f"已回滚高程图容器：{ELEVATION_CONTAINER_NAME}")
        if owned.livo_tmux_session:
            if owned.livo_tmux_session == "livo_system":
                stop_livo_sh = self.livo_dir / "stop_livo.sh"
                if stop_livo_sh.is_file():
                    self.runner.run(["/bin/bash", str(stop_livo_sh)], timeout=10.0)
            self.tmux.stop_session(owned.livo_tmux_session, grace_seconds=2.0)
            rollback_notes.append(f"已回滚定位会话：{owned.livo_tmux_session}")

        with self.store.short_lock():
            cur = self.store.load()
            cur.phase = "FAULT"
            cur.fault_reason = reason
            cur.owned.nav_tmux_session = None
            cur.owned.livo_tmux_session = None
            cur.owned.started_elevation_container = False
            self.store.save(cur)

        return StackActionResult(False, "START_FAILED", reason, details=rollback_notes)

    def _wait_for_readiness(
        self, spec: ProfileSpec, timeout_s: float, should_abort=None
    ) -> tuple[bool, List[str], Optional[RosGraphSnapshot]]:
        abort_fn = should_abort or self.store.is_stop_requested
        deadline = time.monotonic() + max(3.0, timeout_s)
        last_snap: Optional[RosGraphSnapshot] = None
        last_issues: List[str] = []

        while time.monotonic() < deadline:
            if abort_fn():
                return False, ["收到停止请求"], last_snap

            snap = self.ros_probe.snapshot(
                sample_topics=spec.required_live_topics,
                sample_window_s=1.0,
                max_fresh_age_s=1.8,
                check_lifecycle=True,
            )
            last_snap = snap
            issues: List[str] = []
            notes: List[str] = []

            if not snap.probe_ok:
                issues.append(f"ROS 图探针失败：{snap.error}")
            else:
                # 1. Unknown /cmd_vel publishers -> immediate hard block!
                if snap.unknown_cmd_vel_publishers:
                    unk = ", ".join(
                        f"{p.node_full_name}(PID={p.local_pids or '未知'})"
                        for p in snap.unknown_cmd_vel_publishers
                    )
                    return False, [f"发现非受管 /cmd_vel 发布者：{unk}"], snap

                if not snap.has_sole_expected_cmd_vel_publisher:
                    issues.append(
                        f"/cmd_vel 发布者尚未就绪（当前：{snap.cmd_vel_publisher_names or '无'}，期望：['/keep_alive_zero']）"
                    )

                # 2. Core Nav2 lifecycle nodes
                not_active = [
                    f"{n}={snap.lifecycle_states.get(n, 'missing')}"
                    for n in CORE_LIFECYCLE_NODES
                    if snap.lifecycle_states.get(n) != "active"
                ]
                if not_active:
                    issues.append("生命周期节点未全部 active：" + ", ".join(not_active))

                # 3. Required live input streams
                for topic in spec.required_live_topics:
                    tf = snap.topic_freshness.get(topic)
                    if tf is None or not tf.discovered:
                        issues.append(f"必有话题未发现：{topic}")
                    elif tf.messages_observed == 0:
                        issues.append(f"话题已发现但无消息流入：{topic}")
                    elif tf.freshness_basis == "header_stamp":
                        if not tf.fresh:
                            issues.append(f"话题源时间戳过期：{topic} (age={tf.latest_age_s}s)")
                        else:
                            notes.append(f"{topic}: 源时间戳新鲜 (age={tf.latest_age_s}s, {tf.messages_observed}帧)")
                    elif tf.freshness_basis == "receipt_only_no_header":
                        notes.append(f"{topic}: 收到 {tf.messages_observed} 帧（消息无源时间戳，源观测年龄不可判定）")

                if not issues:
                    return True, notes, snap

            last_issues = issues
            if not interruptible_sleep(1.0, abort_fn):
                return False, ["收到停止请求"], last_snap

        return False, last_issues, last_snap
