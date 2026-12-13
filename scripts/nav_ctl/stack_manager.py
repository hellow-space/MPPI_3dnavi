"""Stack lifecycle manager: generation-tracked start, priority re-entrant stop, and tri-state probes."""

from __future__ import annotations

from dataclasses import dataclass, field
import errno
import os
from pathlib import Path
import shlex
import threading
import time
from typing import Callable, Dict, List, Optional
import uuid

from .bag_recorder import BagRecorderManager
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
from .state_lock import LockBusyError, StateStore, utc_now_iso
from .system_adapters import (
    CommandRunner,
    DockerAdapter,
    TmuxAdapter,
    TriState,
    disk_free_gb,
    interruptible_sleep,
    query_git_metadata,
)

DEFAULT_LIVO_DIR = Path("/home/nvidia/wsnew/start&close_script")
DEFAULT_TIMING_PREFIX = Path("/home/nvidia/.cache/fastlivo_timing_install/on_optimized_0b4da33")

# In-process registry of currently executing external spawn stages (handles same-process multi-threaded races)
_ACTIVE_INFLIGHT_LOCK = threading.Lock()
_ACTIVE_INFLIGHT_RUN_IDS: set[str] = set()


def _mark_inflight_active(run_id: str) -> None:
    with _ACTIVE_INFLIGHT_LOCK:
        _ACTIVE_INFLIGHT_RUN_IDS.add(run_id)


def _mark_inflight_inactive(run_id: Optional[str]) -> None:
    if not run_id:
        return
    with _ACTIVE_INFLIGHT_LOCK:
        _ACTIVE_INFLIGHT_RUN_IDS.discard(run_id)


def _is_inflight_owner_alive(
    in_flight_run_id: Optional[str], owner_pid: Optional[int]
) -> bool:
    """Return True if the launcher owning `in_flight_run_id` is still running (or cannot be proved dead)."""
    if in_flight_run_id:
        with _ACTIVE_INFLIGHT_LOCK:
            if in_flight_run_id in _ACTIVE_INFLIGHT_RUN_IDS:
                return True
    if owner_pid is None:
        return True
    if owner_pid == os.getpid():
        # Same process, not in _ACTIVE_INFLIGHT_RUN_IDS -> thread already exited or finished stage
        return False
    try:
        os.kill(owner_pid, 0)
        return True
    except OSError as exc:
        if exc.errno == errno.ESRCH:
            return False
        return True


def _parse_created_token(stdout: str, prefix: str) -> Optional[str]:
    """Extract an instance token emitted explicitly by a managed creation operation (`PREFIX=<tok>`)."""
    needle = f"{prefix}="
    for line in stdout.splitlines():
        s = line.strip()
        if s.startswith(needle):
            tok = s[len(needle) :].strip()
            if tok and ":" in tok:
                return tok
    return None


@dataclass
class StackActionResult:
    ok: bool
    code: str
    message: str
    details: List[str] = field(default_factory=list)
    stop_safety: Optional[StopSafetyOutcome] = None
    recorder_note: Optional[str] = None
    failure_category: Optional[str] = None  # cmd_vel_conflict | component_exited | readiness_timeout | user_aborted | launch_error
    recorder_handoff: Optional[Dict[str, str]] = None
    rollback_complete: bool = True


class StackManager:
    def __init__(
        self,
        project_root: Path,
        store: StateStore,
        runner: Optional[CommandRunner] = None,
        ros_probe: Optional[RosProbe] = None,
        recorder_mgr: Optional[BagRecorderManager] = None,
        livo_dir: Optional[Path] = None,
        timing_prefix: Optional[Path] = None,
        in_flight_join_timeout_s: float = 6.0,
        nav_stop_grace_s: float = 2.0,
        livo_stop_grace_s: float = 3.0,
        livo_pane_stagger_s: float = 2.0,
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
        self.recorder_mgr = recorder_mgr or BagRecorderManager(
            self.project_root, self.store, runner=self.runner, ros_probe=self.ros_probe
        )
        self.livo_dir = livo_dir or Path(
            os.environ.get("MPPI_LIVO_SCRIPT_DIR", str(DEFAULT_LIVO_DIR))
        )
        self.timing_prefix = timing_prefix or Path(
            os.environ.get("MPPI_FASTLIVO_TIMING_PREFIX", str(DEFAULT_TIMING_PREFIX))
        )
        self.in_flight_join_timeout_s = in_flight_join_timeout_s
        self.nav_stop_grace_s = nav_stop_grace_s
        self.livo_stop_grace_s = livo_stop_grace_s
        self.livo_pane_stagger_s = livo_pane_stagger_s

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
        readiness_timeout_s: float = 60.0,
        progress_cb: Optional[Callable[[str], None]] = None,
        expected_stop_epoch: Optional[int] = None,
    ) -> StackActionResult:
        def _emit(msg: str) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(msg)
                except Exception:
                    pass
        if profile_name not in PROFILES:
            return StackActionResult(
                False,
                "INVALID_PROFILE",
                f"未知导航模式：{profile_name}（可选：{', '.join(PROFILES)}）",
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

        # Capture or verify monotonic stop_epoch ticket BEFORE preflight conflict checks so any
        # concurrent `stop()` (even one that already converged to IDLE!) permanently invalidates this start!
        if expected_stop_epoch is None:
            ok_ticket, expected_stop_epoch, ticket_msg = self.store.capture_start_ticket()
            if not ok_ticket:
                return StackActionResult(False, "INTERRUPTED_BY_STOP", ticket_msg)
        else:
            with self.store.short_lock():
                pre_cur = self.store.load()
                if (
                    self.store.is_stop_requested()
                    or pre_cur.phase == "STOPPING"
                    or pre_cur.stop_epoch != expected_stop_epoch
                ):
                    return StackActionResult(
                        False,
                        "INTERRUPTED_BY_STOP",
                        "启动请求在预检前已被「一键停止」取消（stop_epoch 已递增），未触碰任何资源。",
                    )

        # Strict tri-state conflict & probe check BEFORE taking transition lock
        conflict_code, live_conflicts = self._detect_live_conflicts()
        if live_conflicts:
            return StackActionResult(
                False,
                conflict_code,
                "拒绝启动：检测到冲突资源或无法确认现有运行环境（请先执行「一键停止」并排除冲突）。",
                details=live_conflicts,
            )

        git_sha, git_dirty = query_git_metadata(self.project_root, self.runner)

        with self.store.short_lock():
            cur = self.store.load()
            if self.store.is_stop_requested() or cur.stop_epoch != expected_stop_epoch:
                return StackActionResult(
                    False,
                    "INTERRUPTED_BY_STOP",
                    "启动请求在预检阶段已被「一键停止」取消（stop_epoch 已递增），未触碰任何资源。",
                )
            if cur.in_flight_stage and _is_inflight_owner_alive(
                cur.in_flight_run_id, cur.in_flight_owner_pid
            ):
                return StackActionResult(
                    False,
                    "IN_FLIGHT_START_UNCONVERGED",
                    f"上一次启动阶段 ({cur.in_flight_stage}) 尚未收敛退出，禁止新建启动（请等待其退出后再次执行一键停止）。",
                )
            if cur.phase in ("STARTING", "STOPPING"):
                return StackActionResult(
                    False,
                    "BUSY_PHASE",
                    f"当前处于 {cur.phase} 阶段，拒绝并发启动。",
                )
            if cur.owned.any_claimed():
                return StackActionResult(
                    False,
                    "RESIDUAL_OWNED_RESOURCES",
                    "存在上次未完成清理的已认领资源，请先运行「一键停止」重试清理。",
                )
            was_faulted = cur.phase == "FAULT" or self.store.has_fault_latch()
            if was_faulted and not clear_fault:
                return StackActionResult(
                    False,
                    "FAULT_LATCHED",
                    f"上一次运行存在未清除故障（{cur.fault_reason or '状态写盘或停控故障标记'}）。"
                    "请先运行一次「一键停止」确认环境干净（或传 --clear-fault）后再启动。",
                )
            # When explicitly recovering from a FAULT latch, advance stop_epoch AND durably persist
            # the new state BEFORE clearing fault_latch / stop_request so a failing save (e.g. ENOSPC)
            # NEVER removes the fault latch guarding against pre-fault stale start tickets!
            if was_faulted and clear_fault:
                cur.stop_epoch = int(cur.stop_epoch) + 1
                expected_stop_epoch = cur.stop_epoch
            my_run_id = uuid.uuid4().hex
            my_gen = cur.generation + 1
            state = RuntimeState(
                phase="STARTING",
                generation=my_gen,
                stop_epoch=cur.stop_epoch,
                run_id=my_run_id,
                in_flight_stage=None,
                in_flight_run_id=None,
                in_flight_owner_pid=None,
                profile=spec.name,
                livo_mode=livo_mode,
                livo_build_id=livo_build_id,
                git_sha=git_sha,
                git_dirty=git_dirty,
                params_file=spec.params_file,
                ros_domain_id=self.ros_domain_id,
                rmw_implementation=self.rmw_implementation,
                started_at=utc_now_iso(),
                owned=OwnedResources(),
            )
            self.store.save(state)
            self.store.clear_stop_request()
            self.store.clear_fault_latch()

        def should_abort() -> bool:
            if self.store.is_stop_requested():
                return True
            cur_st = self.store.load()
            return (
                cur_st.stop_epoch != expected_stop_epoch
                or cur_st.run_id != my_run_id
                or cur_st.phase in ("STOPPING", "IDLE")
            )

        self.tmux.set_global_env("ROS_DOMAIN_ID", self.ros_domain_id)
        self.tmux.set_global_env("RMW_IMPLEMENTATION", self.rmw_implementation)

        if should_abort():
            return self._abort_interrupted_start("启动前收到停止请求", my_run_id)

        nav_tok_for_ready: Optional[str] = None
        if livo_mode == "timing":
            if not self._begin_stage(
                my_run_id,
                stage="timing_full",
                livo_tmux_session="livo_system_timing",
                started_elevation_container=True,
                nav_tmux_session="mppi_nav_height_jump",
            ):
                return self._abort_interrupted_start("认领 timing 资源前已被停止打断", my_run_id)

            timing_env = os.environ.copy()
            timing_env["MPPI_NAV_CTL_INTERNAL_BACKEND"] = "1"
            timing_env["MPPI_NAV_CTL_NO_REPLACE"] = "1"
            timing_env["MPPI_NAV_CTL_RUN_ID"] = my_run_id
            timing_env["LIVO_WAIT_SECONDS"] = str(int(max(0, round(livo_wait_s))))
            timing_env["ELEVATION_WAIT_SECONDS"] = str(int(max(0, round(elevation_wait_s))))
            try:
                res = self.runner.run(
                    ["/bin/bash", str(self.project_root / "scripts/start_all_height_jump_timing.sh")],
                    timeout=60.0,
                    env=timing_env,
                    cwd=self.project_root,
                )
                # Provenance-bound tokens ONLY from explicit creation output (never post-hoc name lookup!)
                livo_tok = _parse_created_token(res.stdout, "MPPI_CREATED_LIVO_TOKEN")
                nav_tok = _parse_created_token(res.stdout, "MPPI_CREATED_SESSION_TOKEN")
                elev_tok = _parse_created_token(res.stdout, "MPPI_CREATED_ELEV_TOKEN")
                nav_tok_for_ready = nav_tok
                still_mine, handed_off, can_self_clean = self._finish_stage(
                    my_run_id,
                    livo_session_token=livo_tok,
                    nav_session_token=nav_tok,
                    elevation_container_token=elev_tok,
                    clear_livo_claim=(livo_tok is None),
                    clear_nav_claim=(nav_tok is None),
                    clear_elevation_claim=(elev_tok is None),
                )
                if not still_mine or should_abort():
                    if can_self_clean:
                        self._self_clean_late_spawn(
                            expected_run_id=my_run_id,
                            nav_session=("mppi_nav_height_jump", nav_tok) if nav_tok else None,
                            stop_elev=(True, elev_tok) if elev_tok else None,
                            livo_session=("livo_system_timing", livo_tok) if livo_tok else None,
                        )
                    return self._abort_interrupted_start("timing 启动命令执行期间被停止打断", my_run_id)
            finally:
                _mark_inflight_inactive(my_run_id)
            if res.returncode != 0 or not livo_tok or not nav_tok or not elev_tok:
                return self._rollback_failed_start(
                    my_run_id,
                    f"timing 全栈启动脚本失败({res.returncode}): {(res.stderr or res.stdout).strip()}",
                )
        else:
            # Stage 1: Standard LIVO (atomic session creation + 2s+2s interruptible pane stagger)
            _emit("[阶段 1/4] 正在启动雷达与定位会话 livo_system（Livox → 2s → FAST-LIVO2 → 2s → PCL）...")
            if not self._begin_stage(my_run_id, stage="livo", livo_tmux_session="livo_system"):
                return self._abort_interrupted_start("认领 LIVO 前已被停止打断", my_run_id)

            try:
                livo_ok, livo_tok, livo_err = self._start_managed_livo_session(
                    my_run_id, should_abort=should_abort, progress_cb=_emit
                )
                still_mine, handed_off, can_self_clean = self._finish_stage(
                    my_run_id,
                    livo_session_token=livo_tok,
                    clear_livo_claim=(livo_tok is None),
                )
                if not still_mine or should_abort():
                    if can_self_clean:
                        self._self_clean_late_spawn(
                            expected_run_id=my_run_id,
                            livo_session=("livo_system", livo_tok) if livo_tok else None,
                        )
                    return self._abort_interrupted_start("LIVO 启动命令执行期间收到停止请求", my_run_id)
            finally:
                _mark_inflight_inactive(my_run_id)
            if not livo_ok or not livo_tok:
                return self._rollback_failed_start(
                    my_run_id,
                    f"LIVO 原子启动失败（不会替换或回滚外部同名会话）：{livo_err}",
                )
            _emit(f"[阶段 1/4] 定位会话已启动，等待 {livo_wait_s:.0f}s 稳定...")
            if not interruptible_sleep(livo_wait_s, should_abort):
                return self._abort_interrupted_start("LIVO 等待期间收到停止请求", my_run_id)

            # Stage 2: Elevation container (atomic Docker Engine API 204-vs-304 exclusive start!)
            if spec.requires_elevation_container:
                _emit(f"[阶段 2/4] 正在独占启动高程图容器 {ELEVATION_CONTAINER_NAME} 并打开高程图窗口...")
                if not self._begin_stage(
                    my_run_id, stage="elevation", started_elevation_container=True
                ):
                    return self._abort_interrupted_start("认领高程图容器前已被停止打断", my_run_id)
                try:
                    d_res_ok, elev_tok, d_err = self.docker.start_container_exclusive(
                        ELEVATION_CONTAINER_NAME
                    )
                    # Preserve PENDING_VERIFY:<cid>:<pre_started_at> token when POST returned 204 but GET failed!
                    if not d_res_ok and not (elev_tok and elev_tok.startswith("PENDING_VERIFY:")):
                        elev_tok = None
                    still_mine, handed_off, can_self_clean = self._finish_stage(
                        my_run_id,
                        elevation_container_token=elev_tok,
                        clear_elevation_claim=(elev_tok is None),
                    )
                    if not still_mine or should_abort():
                        if can_self_clean:
                            self._self_clean_late_spawn(
                                expected_run_id=my_run_id,
                                stop_elev=(True, elev_tok) if elev_tok else None,
                            )
                        return self._abort_interrupted_start("高程图容器启动期间收到停止请求", my_run_id)
                finally:
                    _mark_inflight_inactive(my_run_id)
                if not d_res_ok or not elev_tok:
                    return self._rollback_failed_start(
                        my_run_id,
                        f"高程图容器 {ELEVATION_CONTAINER_NAME} 独占启动失败: {d_err}",
                    )

                if os.environ.get("MPPI_NAV_CTL_HEADLESS") != "1":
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
                        [
                            "gnome-terminal",
                            "--window",
                            "--title=Elevation Map",
                            "--",
                            "bash",
                            "-c",
                            elev_cmd,
                        ],
                        timeout=10.0,
                    )
                    if should_abort():
                        return self._abort_interrupted_start("高程图终端拉起后收到停止请求", my_run_id)
                    if g_res.returncode != 0:
                        return self._rollback_failed_start(
                            my_run_id,
                            f"拉起高程图终端失败({g_res.returncode}): {(g_res.stderr or g_res.stdout).strip()}",
                        )
                _emit(f"[阶段 2/4] 高程图窗口已拉起，等待 {elevation_wait_s:.0f}s 初始化...")
                if not interruptible_sleep(elevation_wait_s, should_abort):
                    return self._abort_interrupted_start("高程图等待期间收到停止请求", my_run_id)

            # Stage 3: Navigation tmux session (no-replace atomic creation emitting MPPI_CREATED_SESSION_TOKEN!)
            nav_session = f"mppi_nav_{spec.nav_session_profile}"
            _emit(f"[阶段 3/4] 正在启动导航窗口 {nav_session} ({spec.params_file})...")
            if not self._begin_stage(my_run_id, stage="nav", nav_tmux_session=nav_session):
                return self._abort_interrupted_start("认领 Nav2 会话前已被停止打断", my_run_id)

            nav_env = os.environ.copy()
            nav_env["MPPI_NAV_CTL_NO_REPLACE"] = "1"
            nav_env["MPPI_NAV_CTL_RUN_ID"] = my_run_id
            nav_env["ROS_DOMAIN_ID"] = self.ros_domain_id
            nav_env["RMW_IMPLEMENTATION"] = self.rmw_implementation
            nav_cmd = (
                f"source {shlex.quote(str(self.project_root / 'scripts/lib/navigation_session.bash'))} && "
                f"start_navigation_session {shlex.quote(spec.nav_session_profile)} {shlex.quote(str(self.project_root))}"
            )
            try:
                n_res = self.runner.run(
                    ["/bin/bash", "-c", nav_cmd],
                    timeout=20.0,
                    env=nav_env,
                    cwd=self.project_root,
                )
                # ONLY trust token explicitly created by THIS run (never post-hoc name lookup!)
                nav_tok = _parse_created_token(n_res.stdout, "MPPI_CREATED_SESSION_TOKEN")
                nav_tok_for_ready = nav_tok
                still_mine, handed_off, can_self_clean = self._finish_stage(
                    my_run_id,
                    nav_session_token=nav_tok,
                    clear_nav_claim=(nav_tok is None),
                )
                if not still_mine or should_abort():
                    if can_self_clean:
                        self._self_clean_late_spawn(
                            expected_run_id=my_run_id,
                            nav_session=(nav_session, nav_tok) if nav_tok else None,
                        )
                    return self._abort_interrupted_start("Nav2 启动命令执行期间被停止打断", my_run_id)
            finally:
                _mark_inflight_inactive(my_run_id)
            if n_res.returncode != 0 or not nav_tok:
                return self._rollback_failed_start(
                    my_run_id,
                    f"Nav2 会话原子启动失败({n_res.returncode}): {(n_res.stderr or n_res.stdout).strip()}",
                )

        # Stage 4: Readiness gate (timed from Nav2 launch, streaming live missing items)
        _emit(f"[阶段 4/4] 开始就绪门禁校验（上限 {readiness_timeout_s:.0f}s，检查 5 个生命周期节点 + 传感器话题 + 唯一 /cmd_vel）...")
        nav_sess_for_pid = f"mppi_nav_{spec.nav_session_profile}"
        ready_ok, ready_details, _, fail_cat = self._wait_for_readiness(
            spec,
            nav_session=nav_sess_for_pid,
            nav_token=nav_tok_for_ready,
            timeout_s=readiness_timeout_s,
            should_abort=should_abort,
            progress_cb=_emit,
        )
        if should_abort():
            return self._abort_interrupted_start("就绪检查期间收到停止请求", my_run_id)

        if not ready_ok:
            reason = "; ".join(ready_details) or "就绪门禁超时"
            return self._rollback_failed_start(
                my_run_id,
                f"就绪门禁未通过：{reason}",
                extra_details=ready_details,
                failure_category=fail_cat or "readiness_timeout",
            )

        notes = list(ready_details)
        if livo_mode == "standard":
            notes.append("定位后端：standard（无内置 FAST-LIVO2 耗时诊断埋点）")
        elif livo_build_id:
            notes.append(f"定位后端：timing（FASTLIVO_BUILD_ID={livo_build_id}）")

        with self.store.short_lock():
            cur = self.store.load()
            if (
                not self.store.is_stop_requested()
                and cur.run_id == my_run_id
                and cur.phase == "STARTING"
            ):
                cur.phase = "READY"
                cur.fault_reason = None
                self.store.save(cur)
                return StackActionResult(
                    True,
                    "READY",
                    f"{spec.label} 已通过就绪门禁（5 个核心节点 active，/cmd_vel 唯一端点为本栈 /keep_alive_zero）。",
                    details=notes,
                )

        return self._abort_interrupted_start("就绪切换前收到停止请求", my_run_id)

    # ------------------------------------------------------------------
    # STOP (Serialized teardown, in-flight barrier, full ENOSPC immunity, instance-bound)
    # ------------------------------------------------------------------
    def stop(
        self,
        *,
        dry_run: bool = False,
        adopt_legacy: bool = False,
        clear_fault_on_clean: bool = True,
        progress_cb: Optional[Callable[[str], None]] = None,
    ) -> StackActionResult:
        if dry_run:
            return StackActionResult(
                True,
                "DRY_RUN",
                "预览模式：将进入 STOPPING → 等待启动阶段边界收敛 → 核验实例身份后取消目标并停用生命周期入口 → 验证 /cmd_vel 唯一连续零速 → 按实例 ID 拆栈 → 拆栈后后台独立通知录包收尾验包。",
            )

        # Immediately assert stop flag AND best-effort increment monotonic stop_epoch BEFORE waiting on teardown_lock.
        # Catches BOTH OSError and LockBusyError so emergency stop NEVER aborts!
        epoch_bumped, _, epoch_err = self.store.bump_stop_epoch("user_stop", blocking_timeout_s=0.4)

        try:
            with self.store.teardown_lock():
                return self._execute_serialized_stop(
                    adopt_legacy=adopt_legacy,
                    clear_fault_on_clean=clear_fault_on_clean,
                    epoch_already_bumped=epoch_bumped,
                    epoch_bump_err=epoch_err,
                    progress_cb=progress_cb,
                )
        except (OSError, LockBusyError) as exc:
            # Even if teardown_lock cannot be opened/locked (ENOSPC or lock contention), NEVER abort stop!
            self.store.mark_fault_latch(f"teardown_lock_error:{exc}")
            return self._execute_serialized_stop(
                adopt_legacy=adopt_legacy,
                clear_fault_on_clean=clear_fault_on_clean,
                epoch_already_bumped=epoch_bumped,
                epoch_bump_err=epoch_err,
                pre_fault=f"获取停栈锁失败（仍继续执行有界停控拆栈）：{exc}",
                progress_cb=progress_cb,
            )

    def _execute_serialized_stop(
        self,
        *,
        adopt_legacy: bool,
        clear_fault_on_clean: bool,
        epoch_already_bumped: bool = False,
        epoch_bump_err: str = "",
        pre_fault: Optional[str] = None,
        progress_cb: Optional[Callable[[str], None]] = None,
    ) -> StackActionResult:
        def _emit(msg: str) -> None:
            if progress_cb is not None:
                try:
                    progress_cb(msg)
                except Exception:
                    pass

        t_stop_total_0 = time.monotonic()
        step_timings: List[str] = []
        self.store.request_stop("user_stop")
        _emit("[停机 1/5] 进入 STOPPING 并收敛在途启动阶段...")
        details: List[str] = []
        fault_reasons: List[str] = []
        if pre_fault:
            fault_reasons.append(pre_fault)
        epoch_persisted = bool(epoch_already_bumped)
        if not epoch_persisted and epoch_bump_err:
            details.append(f"初始递增 stop_epoch 未立即落盘（将在后续短锁阶段重试）：{epoch_bump_err}")

        state = self.store.load()
        prev_fault = state.fault_reason
        state.phase = "STOPPING"
        state.run_id = None
        if adopt_legacy:
            for s in MANAGED_NAV_SESSIONS:
                st, tok, _ = self.tmux.probe_session(s)
                if st == TriState.PRESENT and tok:
                    state.owned.nav_tmux_session = s
                    state.owned.nav_session_token = tok
                    break
            for s in MANAGED_LIVO_SESSIONS:
                st, tok, _ = self.tmux.probe_session(s)
                if st == TriState.PRESENT and tok:
                    state.owned.livo_tmux_session = s
                    state.owned.livo_session_token = tok
                    break
            d_st, d_tok, _ = self.docker.probe_container(ELEVATION_CONTAINER_NAME)
            if d_st == TriState.PRESENT and d_tok:
                state.owned.started_elevation_container = True
                state.owned.elevation_container_token = d_tok

        # Write STOPPING best-effort: ENOSPC or LockBusyError MUST NOT abort safety stop or teardown!
        try:
            with self.store.short_lock(blocking_timeout_s=0.6):
                live_st = self.store.load()
                prev_fault = live_st.fault_reason
                live_st.phase = "STOPPING"
                live_st.run_id = None
                if not epoch_persisted:
                    live_st.stop_epoch = int(live_st.stop_epoch) + 1
                if adopt_legacy:
                    if state.owned.nav_tmux_session:
                        live_st.owned.nav_tmux_session = state.owned.nav_tmux_session
                        live_st.owned.nav_session_token = state.owned.nav_session_token
                    if state.owned.livo_tmux_session:
                        live_st.owned.livo_tmux_session = state.owned.livo_tmux_session
                        live_st.owned.livo_session_token = state.owned.livo_session_token
                    if state.owned.started_elevation_container:
                        live_st.owned.started_elevation_container = True
                        live_st.owned.elevation_container_token = state.owned.elevation_container_token
                state = live_st
                self.store.save(state)
                epoch_persisted = True
        except (OSError, LockBusyError) as exc:
            self.store.mark_fault_latch(f"stopping_write_failed:{exc}")
            fault_reasons.append(f"写入 STOPPING 状态失败（仍继续执行有界停控与拆栈）：{exc}")

        # Wait boundedly for any in-flight external start command to finish spawning before teardown!
        unresolved_inflight_stage: Optional[str] = None
        unresolved_inflight_run_id: Optional[str] = None
        unresolved_inflight_pid: Optional[int] = None

        join_deadline = time.monotonic() + max(0.5, self.in_flight_join_timeout_s)
        while time.monotonic() < join_deadline:
            cur_st = self.store.load()
            if not cur_st.in_flight_stage:
                break
            if not _is_inflight_owner_alive(cur_st.in_flight_run_id, cur_st.in_flight_owner_pid):
                break
            time.sleep(0.1)

        # Atomically close the handoff gate under short_lock() so there is EXACTLY ONE receiver:
        # - If `_finish_stage` ran BEFORE this lock, `in_flight_stage` is None and `owned` HAS the new token -> stop() cleans it.
        # - If `in_flight_stage` is still set HERE, we set `in_flight_handoff_open = False` -> any later `_finish_stage`
        #   MUST self-clean its own newly created token (even while stop() is still in STOPPING!).
        cur_after_join = self.store.load()
        try:
            with self.store.short_lock(blocking_timeout_s=0.6):
                cur_after_join = self.store.load()
                if cur_after_join.in_flight_stage:
                    cur_after_join.in_flight_handoff_open = False
                    if not epoch_persisted:
                        cur_after_join.stop_epoch = int(cur_after_join.stop_epoch) + 1
                    self.store.save(cur_after_join)
                    epoch_persisted = True
        except (OSError, LockBusyError) as exc:
            self.store.mark_fault_latch(f"close_handoff_failed:{exc}")
            fault_reasons.append(f"关闭交接门闸写盘失败：{exc}")

        if cur_after_join.in_flight_stage:
            if _is_inflight_owner_alive(
                cur_after_join.in_flight_run_id, cur_after_join.in_flight_owner_pid
            ):
                unresolved_inflight_stage = cur_after_join.in_flight_stage
                unresolved_inflight_run_id = cur_after_join.in_flight_run_id
                unresolved_inflight_pid = cur_after_join.in_flight_owner_pid
                fault_reasons.append(
                    f"启动命令阶段 ({unresolved_inflight_stage}, run={str(unresolved_inflight_run_id or '')[:8]}) "
                    f"在 {self.in_flight_join_timeout_s:.1f}s 内未退出，已关闭交接门闸并阻断新启动"
                )
            else:
                details.append(
                    f"检测到残留启动阶段 ({cur_after_join.in_flight_stage}) 对应进程已退出，允许收敛清理。"
                )

        # Merge owned from persisted state (or in-memory adopted state if save failed due to ENOSPC)
        owned = (
            cur_after_join.owned
            if cur_after_join.owned.any_claimed()
            else state.owned
        )

        unclaimed = self._find_unclaimed_live_resources(owned)

        # Step 1: Verify Nav2 instance token FIRST, then cancel goals + deactivate lifecycle + observe zero /cmd_vel!
        nav_probe_state = TriState.ABSENT
        nav_cur_tok: Optional[str] = None
        nav_identity_verified = False
        if owned.nav_tmux_session:
            nav_probe_state, nav_cur_tok, nav_err = self.tmux.probe_session(owned.nav_tmux_session)
            if nav_probe_state == TriState.ERROR:
                fault_reasons.append(f"导航会话状态不可确认：{nav_err}")
            elif nav_probe_state == TriState.PRESENT:
                if not owned.nav_session_token or not nav_cur_tok:
                    fault_reasons.append(
                        f"导航会话 {owned.nav_tmux_session} 缺少实例 token（认领={owned.nav_session_token}，当前={nav_cur_tok}），拒绝越权操作"
                    )
                elif nav_cur_tok != owned.nav_session_token:
                    fault_reasons.append(
                        f"导航会话 {owned.nav_tmux_session} 实例身份不匹配（期望 {owned.nav_session_token}，当前 {nav_cur_tok}），拒绝越权停控外部会话"
                    )
                else:
                    nav_identity_verified = True

        stop_safety: Optional[StopSafetyOutcome] = None
        control_fault_reasons: List[str] = []
        teardown_fault_reasons: List[str] = []
        t_safety_0 = time.monotonic()
        if owned.nav_tmux_session and nav_identity_verified:
            _emit("[停机 2/5] 正在取消目标、封口生命周期入口并全窗复核 /cmd_vel 唯一连续零速...")
            stop_safety = self.ros_probe.cancel_deactivate_and_observe_zero_cmd_vel(
                expect_nav_services=True,
                deactivate_lifecycle=True,
            )
            step_timings.append(f"安全停控={time.monotonic() - t_safety_0:.2f}s")
            details.append(
                f"[停控 1/4] 生命周期入口封口：{stop_safety.deactivate_status}"
                f" (lifecycle_manager_paused={stop_safety.lifecycle_manager_paused}, "
                f"late_activation={stop_safety.late_activation_detected})"
            )
            details.append(f"[停控 2/4] CancelGoal 状态：{stop_safety.cancel_status}")
            details.append(
                f"[停控 3/4] 最终 /cmd_vel 唯一连续零速："
                f"{'已确认' if stop_safety.zero_cmd_observed else '未确认'} "
                f"(持续 {stop_safety.zero_cmd_duration_s:.2f}s, 唯一发布者={stop_safety.sole_publisher_verified})"
            )
            details.append(
                "[停控 4/4] 底盘物理停稳：未确认（无独立轮速反馈，请现场目视确认；软件停机不替代硬件急停！）"
            )
            details.extend(stop_safety.notes)
            sealed_statuses = ("deactivated", "finalized_sealed", "already_inactive_sealed")
            deact_ok = stop_safety.deactivate_status in sealed_statuses
            cancel_bad = stop_safety.cancel_status in ("timeout", "error", "rejected") or (
                stop_safety.cancel_status == "service_missing"
                and stop_safety.deactivate_status
                not in ("finalized_sealed", "already_inactive_sealed")
            )
            stop_safety.stop_control_verified = bool(
                deact_ok
                and not cancel_bad
                and stop_safety.zero_cmd_observed
                and stop_safety.sole_publisher_verified
            )
            if not stop_safety.stop_control_verified:
                c_reason = (
                    f"停控未核实(deactivate={stop_safety.deactivate_status}, "
                    f"cancel={stop_safety.cancel_status}, "
                    f"zero={stop_safety.zero_cmd_observed}, sole_pub={stop_safety.sole_publisher_verified})"
                )
                control_fault_reasons.append(c_reason)
                fault_reasons.append(c_reason)
                _emit(f"[停机 2/5] {c_reason}；立即按已核验实例 ID 拆栈收敛...")
        else:
            step_timings.append(f"安全停控(跳过)={time.monotonic() - t_safety_0:.2f}s")
            stop_safety = StopSafetyOutcome(
                deactivate_status="skipped",
                cancel_status="skipped",
                zero_cmd_observed=False,
                zero_cmd_duration_s=0.0,
                stop_control_verified=not bool(owned.nav_tmux_session and nav_probe_state != TriState.ABSENT),
                notes=["无已核验实例身份的运行中 Nav2 会话，跳过全局 Action 取消与零速观测。"],
            )
            if not owned.nav_tmux_session or nav_probe_state == TriState.ABSENT:
                details.append("当前无本工具认领的运行中 Nav2 会话。")

        # Step 2: Ordered instance-bound teardown of claimed stack resources (BEFORE any recorder interaction!)
        remaining_owned = OwnedResources()

        if owned.nav_tmux_session:
            _emit(f"[停机 3/5] 正在关闭导航会话 {owned.nav_tmux_session}...")
            t_nav_0 = time.monotonic()
            ok_nav, msg_nav = self.tmux.stop_session(
                owned.nav_tmux_session,
                expected_token=owned.nav_session_token,
                require_token=True,
                grace_seconds=self.nav_stop_grace_s,
            )
            dt_nav = time.monotonic() - t_nav_0
            step_timings.append(f"拆Nav2={dt_nav:.2f}s")
            if ok_nav:
                details.append(f"已关闭导航会话：{owned.nav_tmux_session} ({msg_nav}, {dt_nav:.2f}s)")
            else:
                r = f"关闭导航会话失败 ({owned.nav_tmux_session})：{msg_nav}"
                teardown_fault_reasons.append(r)
                fault_reasons.append(r)
                remaining_owned.nav_tmux_session = owned.nav_tmux_session
                remaining_owned.nav_session_token = owned.nav_session_token

        if owned.started_elevation_container:
            _emit(f"[停机 3/5] 正在按 ID 关闭高程图容器 {ELEVATION_CONTAINER_NAME}...")
            t_doc_0 = time.monotonic()
            ok_doc, msg_doc = self.docker.stop_container(
                ELEVATION_CONTAINER_NAME,
                expected_token=owned.elevation_container_token,
                require_token=True,
                timeout_s=10,
            )
            dt_doc = time.monotonic() - t_doc_0
            step_timings.append(f"拆容器={dt_doc:.2f}s")
            if ok_doc:
                details.append(f"已关闭高程图容器：{ELEVATION_CONTAINER_NAME} ({msg_doc}, {dt_doc:.2f}s)")
            else:
                r = f"关闭高程图容器失败 ({ELEVATION_CONTAINER_NAME})：{msg_doc}"
                teardown_fault_reasons.append(r)
                fault_reasons.append(r)
                remaining_owned.started_elevation_container = True
                remaining_owned.elevation_container_token = owned.elevation_container_token

        if owned.livo_tmux_session:
            _emit(f"[停机 3/5] 正在关闭定位会话 {owned.livo_tmux_session}...")
            t_livo_0 = time.monotonic()
            # Target immutable tmux session_id directly (NEVER call external stop_livo.sh which kills by name!)
            is_timing_livo = owned.livo_tmux_session == "livo_system_timing"
            timing_grace = float(os.environ.get("TIMING_STOP_TIMEOUT_SECONDS", "15"))
            ok_livo, msg_livo = self.tmux.stop_session(
                owned.livo_tmux_session,
                expected_token=owned.livo_session_token,
                require_token=True,
                grace_seconds=timing_grace if is_timing_livo else self.livo_stop_grace_s,
                wait_panes_dead=is_timing_livo,
                preserve_on_timeout=is_timing_livo,
            )
            dt_livo = time.monotonic() - t_livo_0
            step_timings.append(f"拆LIVO={dt_livo:.2f}s")
            if ok_livo:
                details.append(f"已关闭定位会话：{owned.livo_tmux_session} ({msg_livo}, {dt_livo:.2f}s)")
            else:
                r = f"关闭定位会话失败 ({owned.livo_tmux_session})：{msg_livo}"
                teardown_fault_reasons.append(r)
                fault_reasons.append(r)
                remaining_owned.livo_tmux_session = owned.livo_tmux_session
                remaining_owned.livo_session_token = owned.livo_session_token

        # Step 3: Tri-state post-stop verification (probe failure is NEVER treated as clean!)
        _emit("[停机 4/5] 正在做停机后 ROS 图退出核验（确认 /cmd_vel 无残留发布者）...")
        t_post_0 = time.monotonic()
        snap = self.ros_probe.snapshot(sample_topics=(), check_lifecycle=False)
        step_timings.append(f"退出核验={time.monotonic() - t_post_0:.2f}s")
        if not snap.probe_ok:
            r = f"停机后 ROS 图核验失败（无法确认 /cmd_vel 已清空）：{snap.error}"
            teardown_fault_reasons.append(r)
            fault_reasons.append(r)
        elif snap.cmd_vel_publishers:
            pub_desc = ", ".join(
                f"{p.node_full_name}[gid={p.endpoint_gid[:8] or '?'},PID={p.local_pids or '未核实'}]"
                for p in snap.cmd_vel_publishers
            )
            r = f"停机后仍检测到 /cmd_vel 发布端点：{pub_desc}（未自动强杀未知进程）"
            teardown_fault_reasons.append(r)
            fault_reasons.append(r)

        process_teardown_ok = (
            not teardown_fault_reasons
            and not remaining_owned.any_claimed()
            and not unresolved_inflight_stage
        )
        if stop_safety is not None:
            stop_safety.process_teardown_ok = process_teardown_ok

        # Explicitly report process teardown status SEPARATELY from stop-control verification status!
        proc_line = (
            "[停机结果-进程退出] 已退出（受管资源已全部按实例 ID 退出且停后 ROS 核验 0 残留）"
            if process_teardown_ok
            else "[停机结果-进程退出] 未完全退出或核验失败（"
            + ("；".join(teardown_fault_reasons) or "存在未收敛在途阶段")
            + "）"
        )
        if owned.nav_tmux_session and nav_identity_verified:
            ctrl_line = (
                "[停机结果-停控核实] 已核实（生命周期入口已封口且确认唯一持续零指令）"
                if stop_safety and stop_safety.stop_control_verified
                else "[停机结果-停控核实] 停控未核实（" + "；".join(control_fault_reasons) + "）"
            )
        else:
            ctrl_line = "[停机结果-停控核实] 已跳过（无已核验运行中 Nav2 会话）"
        details.append(proc_line)
        details.append(ctrl_line)
        _emit(proc_line)
        _emit(ctrl_line)

        total_stop_s = time.monotonic() - t_stop_total_0
        timeline_line = f"[停机分段耗时] {' | '.join(step_timings)} | 总计={total_stop_s:.2f}s"
        details.append(timeline_line)
        _emit(f"[停机 5/5] {timeline_line}")

        if unclaimed:
            details.append(
                "注意：检测到非本工具认领的同名资源（默认不越权关闭）："
                + ", ".join(unclaimed)
                + "（如需显式接管关闭，请执行 `nav_ctl.sh stop --adopt-legacy`）。"
            )

        # Step 4: Non-blocking detached recorder handoff AFTER stack teardown is completely finished!
        recorder_handoff = self.recorder_mgr.notify_stack_stopping_receipt()
        recorder_note = recorder_handoff["note"] if recorder_handoff else None
        if recorder_note:
            details.append(f"[录包独立后台收尾] {recorder_note}")

        # Step 5: Persist final state (NEVER overwriting late self-clean retained tokens or already-converged in_flight_*)
        has_faults = bool(
            fault_reasons or remaining_owned.any_claimed() or unresolved_inflight_stage
        )
        try:
            with self.store.short_lock(blocking_timeout_s=0.6):
                final_state = self.store.load()
                final_state.run_id = None
                # Guarantee monotonic stop_epoch advance is durably persisted BEFORE reporting STOPPED
                # (covers transient ENOSPC/LockBusyError during initial bump_stop_epoch)!
                if not epoch_persisted:
                    final_state.stop_epoch = int(final_state.stop_epoch) + 1

                # Preserve any failed-cleanup token that `_self_clean_late_spawn` wrote after the handoff gate closed!
                merged_owned = OwnedResources(**remaining_owned.__dict__)
                if (
                    unresolved_inflight_stage == "nav"
                    and final_state.owned.nav_tmux_session
                    and final_state.owned.nav_session_token
                    and not merged_owned.nav_session_token
                ):
                    merged_owned.nav_tmux_session = final_state.owned.nav_tmux_session
                    merged_owned.nav_session_token = final_state.owned.nav_session_token
                if (
                    unresolved_inflight_stage == "elevation"
                    and final_state.owned.started_elevation_container
                    and final_state.owned.elevation_container_token
                    and not merged_owned.elevation_container_token
                ):
                    merged_owned.started_elevation_container = True
                    merged_owned.elevation_container_token = (
                        final_state.owned.elevation_container_token
                    )
                if (
                    unresolved_inflight_stage == "livo"
                    and final_state.owned.livo_tmux_session
                    and final_state.owned.livo_session_token
                    and not merged_owned.livo_session_token
                ):
                    merged_owned.livo_tmux_session = final_state.owned.livo_tmux_session
                    merged_owned.livo_session_token = final_state.owned.livo_session_token

                # Preserve `in_flight_*` ONLY if the late launcher has NOT already finished self-cleaning!
                if (
                    unresolved_inflight_stage
                    and final_state.in_flight_run_id == unresolved_inflight_run_id
                    and final_state.in_flight_stage == unresolved_inflight_stage
                ):
                    final_state.in_flight_stage = unresolved_inflight_stage
                    final_state.in_flight_run_id = unresolved_inflight_run_id
                    final_state.in_flight_owner_pid = unresolved_inflight_pid
                    final_state.in_flight_handoff_open = False
                else:
                    final_state.in_flight_stage = None
                    final_state.in_flight_run_id = None
                    final_state.in_flight_owner_pid = None
                    final_state.in_flight_handoff_open = False

                final_state.owned = merged_owned
                if has_faults or merged_owned.any_claimed():
                    has_faults = True
                    final_state.phase = "FAULT"
                    final_state.fault_reason = " | ".join(fault_reasons) or "存在未完成清理或未收敛资源"
                else:
                    final_state.phase = "IDLE"
                    final_state.profile = None
                    final_state.fault_reason = None if clear_fault_on_clean else prev_fault
                self.store.save(final_state)
                epoch_persisted = True
                if not has_faults:
                    self.store.clear_fault_latch()
                self.store.clear_stop_request()
        except (OSError, LockBusyError) as exc:
            self.store.mark_fault_latch(f"final_save_failed:{exc}")
            self.store.clear_stop_request()
            if not epoch_persisted:
                fault_reasons.append(f"未能持久化新 stop_epoch（旧启动票据防复活依赖故障锁存阻断）：{exc}")
            fault_reasons.append(f"保存最终状态文件失败（已写入故障锁存阻止盲目重启）：{exc}")
            has_faults = True

        if has_faults:
            return StackActionResult(
                False,
                "STOP_COMPLETED_WITH_FAULT",
                "已执行有界停机，但存在未确认项或残留故障（已保留故障锁存与失败资源认领，阻止盲目重启）："
                + "；".join(fault_reasons),
                details=details,
                stop_safety=stop_safety,
                recorder_note=recorder_note,
                recorder_handoff=recorder_handoff,
            )

        return StackActionResult(
            True,
            "STOPPED",
            "受管导航栈、高程图容器与定位会话已按安全顺序关闭并通过退出核验。",
            details=details,
            stop_safety=stop_safety,
            recorder_note=recorder_note,
            recorder_handoff=recorder_handoff,
        )

    # ------------------------------------------------------------------
    # LEGACY NAV-ONLY ARBITRATION (used by scripts/navigation.sh {start|stop} {2d|draw})
    # ------------------------------------------------------------------
    def start_nav_session_only(
        self,
        mode: str,
        *,
        custom_params: Optional[str] = None,
        allow_unvalidated_2d: bool = False,
        readiness_timeout_s: float = 25.0,
        expected_stop_epoch: Optional[int] = None,
    ) -> StackActionResult:
        if mode == "2d":
            nav_profile = "with_tf"
            profile_label = "2D Navigation (with_tf)"
            params_name = "2d_params.yaml"
            if not allow_unvalidated_2d and os.environ.get("MPPI_ALLOW_UNVALIDATED_2D") != "1":
                return StackActionResult(
                    False,
                    "PROFILE_DISABLED",
                    f"拒绝启动 {profile_label}：{PROFILES['2d'].disabled_reason}"
                    "（如在受控冷启动验收中，可传 --allow-unvalidated-2d 或设置 MPPI_ALLOW_UNVALIDATED_2D=1）",
                )
        elif mode == "draw":
            nav_profile = "draw_path"
            profile_label = "Draw-Path Navigation"
            params_name = custom_params or "nav2_params_draw.yaml"
        else:
            return StackActionResult(False, "INVALID_PROFILE", f"未知单导航会话模式：{mode}")

        # Capture/verify stop_epoch ticket BEFORE preflight conflict checks!
        if expected_stop_epoch is None:
            ok_ticket, expected_stop_epoch, ticket_msg = self.store.capture_start_ticket()
            if not ok_ticket:
                return StackActionResult(False, "INTERRUPTED_BY_STOP", ticket_msg)
        else:
            with self.store.short_lock():
                pre_cur = self.store.load()
                if (
                    self.store.is_stop_requested()
                    or pre_cur.phase == "STOPPING"
                    or pre_cur.stop_epoch != expected_stop_epoch
                ):
                    return StackActionResult(
                        False,
                        "INTERRUPTED_BY_STOP",
                        "单导航启动请求在预检前已被「一键停止」取消（stop_epoch 已递增），未触碰任何资源。",
                    )

        # Tri-state probe check (allow external livo_system, forbid any running nav session or /cmd_vel publisher!)
        t_state, live_tmux_list, t_err = self.tmux.list_sessions_tristate()
        if t_state == TriState.ERROR:
            return StackActionResult(
                False, "PROBE_UNVERIFIABLE", f"无法核实本机 tmux 会话状态：{t_err}"
            )
        live_tmux = set(live_tmux_list)
        nav_conflicts = [f"导航 tmux 会话仍在运行：{s}" for s in MANAGED_NAV_SESSIONS if s in live_tmux]

        snap = self.ros_probe.snapshot(sample_topics=(), check_lifecycle=False)
        if not snap.probe_ok:
            return StackActionResult(
                False,
                "PROBE_UNVERIFIABLE",
                f"启动前 ROS 图探针失败（无法确认 /cmd_vel 无外部占用）：{snap.error}",
            )
        for pub in snap.cmd_vel_publishers:
            nav_conflicts.append(
                f"检测到活跃 /cmd_vel 发布端点：{pub.node_full_name} (GID={pub.endpoint_gid[:8] or '?'})"
            )
        if nav_conflicts:
            return StackActionResult(
                False,
                "CONFLICT_ACTIVE_RESOURCES",
                "拒绝启动：检测到冲突导航会话或 /cmd_vel 占用（请先执行 ./scripts/nav_ctl.sh stop）。",
                details=nav_conflicts,
            )

        git_sha, git_dirty = query_git_metadata(self.project_root, self.runner)
        nav_session = f"mppi_nav_{nav_profile}"

        with self.store.short_lock():
            cur = self.store.load()
            if self.store.is_stop_requested() or cur.stop_epoch != expected_stop_epoch:
                return StackActionResult(
                    False,
                    "INTERRUPTED_BY_STOP",
                    "单导航启动请求在预检阶段已被「一键停止」取消（stop_epoch 已递增），未触碰任何资源。",
                )
            if cur.in_flight_stage and _is_inflight_owner_alive(
                cur.in_flight_run_id, cur.in_flight_owner_pid
            ):
                return StackActionResult(
                    False,
                    "IN_FLIGHT_START_UNCONVERGED",
                    f"上一次启动阶段 ({cur.in_flight_stage}) 尚未收敛退出，拒绝启动 {nav_session}。",
                )
            if cur.phase in ("STARTING", "STOPPING", "READY"):
                return StackActionResult(
                    False,
                    "BUSY_PHASE",
                    f"当前受管状态为 {cur.phase}，拒绝旁路启动 {nav_session}。",
                )
            if cur.owned.any_claimed() or cur.phase == "FAULT" or self.store.has_fault_latch():
                return StackActionResult(
                    False,
                    "FAULT_LATCHED",
                    f"存在未清除故障或残留认领资源（{cur.fault_reason or '故障锁存'}），请先执行 ./scripts/nav_ctl.sh stop。",
                )
            my_run_id = uuid.uuid4().hex
            my_gen = cur.generation + 1
            state = RuntimeState(
                phase="STARTING",
                generation=my_gen,
                stop_epoch=cur.stop_epoch,
                run_id=my_run_id,
                in_flight_stage="nav",
                in_flight_run_id=my_run_id,
                in_flight_owner_pid=os.getpid(),
                in_flight_handoff_open=True,
                profile="2d" if mode == "2d" else "draw",
                livo_mode="external",
                git_sha=git_sha,
                git_dirty=git_dirty,
                params_file=params_name,
                ros_domain_id=self.ros_domain_id,
                rmw_implementation=self.rmw_implementation,
                started_at=utc_now_iso(),
                owned=OwnedResources(nav_tmux_session=nav_session),
            )
            self.store.save(state)
            _mark_inflight_active(my_run_id)
            self.store.clear_stop_request()
            self.store.clear_fault_latch()

        def should_abort() -> bool:
            if self.store.is_stop_requested():
                return True
            cur_st = self.store.load()
            return (
                cur_st.stop_epoch != expected_stop_epoch
                or cur_st.run_id != my_run_id
                or cur_st.phase in ("STOPPING", "IDLE")
            )

        self.tmux.set_global_env("ROS_DOMAIN_ID", self.ros_domain_id)
        self.tmux.set_global_env("RMW_IMPLEMENTATION", self.rmw_implementation)

        extra_arg = f" {shlex.quote(custom_params)}" if custom_params else ""
        nav_env = os.environ.copy()
        nav_env["MPPI_NAV_CTL_NO_REPLACE"] = "1"
        nav_env["MPPI_NAV_CTL_RUN_ID"] = my_run_id
        nav_env["ROS_DOMAIN_ID"] = self.ros_domain_id
        nav_env["RMW_IMPLEMENTATION"] = self.rmw_implementation
        nav_cmd = (
            f"source {shlex.quote(str(self.project_root / 'scripts/lib/navigation_session.bash'))} && "
            f"start_navigation_session {shlex.quote(nav_profile)} {shlex.quote(str(self.project_root))}{extra_arg}"
        )
        try:
            n_res = self.runner.run(
                ["/bin/bash", "-c", nav_cmd], timeout=20.0, env=nav_env, cwd=self.project_root
            )
            nav_tok = _parse_created_token(n_res.stdout, "MPPI_CREATED_SESSION_TOKEN")
            still_mine, handed_off, can_self_clean = self._finish_stage(
                my_run_id,
                nav_session_token=nav_tok,
                clear_nav_claim=(nav_tok is None),
            )
            if not still_mine or should_abort():
                if can_self_clean:
                    self._self_clean_late_spawn(
                        expected_run_id=my_run_id,
                        nav_session=(nav_session, nav_tok) if nav_tok else None,
                    )
                return self._abort_interrupted_start("单导航会话启动期间被停止打断", my_run_id)
        finally:
            _mark_inflight_inactive(my_run_id)
        if n_res.returncode != 0 or not nav_tok:
            return self._rollback_failed_start(
                my_run_id,
                f"单导航会话原子启动失败({n_res.returncode}): {(n_res.stderr or n_res.stdout).strip()}",
            )

        spec_for_gate = (
            PROFILES["2d"]
            if mode == "2d"
            else ProfileSpec(
                name="draw",
                nav_session_profile="draw_path",
                label=profile_label,
                params_file=params_name,
                is_25d=False,
                requires_elevation_container=False,
                recording_profile="baseline",
                enabled_for_field=True,
                required_live_topic_limits=(("/local_costmap/costmap", 1.5),),
            )
        )
        ready_ok, ready_details, _, fail_cat = self._wait_for_readiness(
            spec_for_gate,
            nav_session=nav_session,
            nav_token=nav_tok,
            timeout_s=readiness_timeout_s,
            should_abort=should_abort,
        )
        if should_abort():
            return self._abort_interrupted_start("单导航会话就绪检查期间收到停止请求", my_run_id)
        if not ready_ok:
            return self._rollback_failed_start(
                my_run_id,
                "就绪门禁未通过：" + ("; ".join(ready_details) or "超时"),
                extra_details=ready_details,
                failure_category=fail_cat or "readiness_timeout",
            )

        with self.store.short_lock():
            cur = self.store.load()
            if (
                not self.store.is_stop_requested()
                and cur.run_id == my_run_id
                and cur.phase == "STARTING"
            ):
                cur.phase = "READY"
                cur.fault_reason = None
                self.store.save(cur)
                return StackActionResult(
                    True,
                    "READY",
                    f"{profile_label} 已通过统一仲裁启动并就绪。",
                    details=ready_details,
                )
        return self._abort_interrupted_start("就绪切换前收到停止请求", my_run_id)

    def stop_nav_session_only(
        self, mode: str, *, adopt_legacy: bool = False
    ) -> StackActionResult:
        target_session = "mppi_nav_with_tf" if mode == "2d" else "mppi_nav_draw_path"
        st = self.store.load()
        if st.owned.nav_tmux_session and st.owned.nav_tmux_session != target_session:
            return StackActionResult(
                False,
                "PROFILE_MISMATCH",
                f"当前受管运行的是 {st.owned.nav_tmux_session}（而非 {target_session}）；"
                "如需停止全栈请执行 ./scripts/nav_ctl.sh stop。",
            )
        if st.owned.livo_tmux_session or st.owned.started_elevation_container:
            return StackActionResult(
                False,
                "FULL_STACK_OWNED",
                "当前由全栈模式托管定位/高程图资源，请使用 ./scripts/nav_ctl.sh stop 一键安全全停。",
            )
        if not st.owned.nav_tmux_session and not adopt_legacy:
            probe_st, _, probe_err = self.tmux.probe_session(target_session)
            if probe_st == TriState.ERROR:
                return StackActionResult(
                    False, "PROBE_UNVERIFIABLE", f"无法核实 {target_session} 状态：{probe_err}"
                )
            if probe_st == TriState.PRESENT:
                return StackActionResult(
                    False,
                    "UNCLAIMED_RESOURCE",
                    f"检测到外部未认领会话 {target_session}，普通 stop 不接管外部资源；"
                    "如需显式接管关闭请执行 ./scripts/nav_ctl.sh stop --adopt-legacy。",
                )
        return self.stop(adopt_legacy=adopt_legacy)

    # ------------------------------------------------------------------
    # STATUS
    # ------------------------------------------------------------------
    def status(self) -> Dict[str, object]:
        state = self.store.load()
        rec_lease = self.store.load_recorder()
        spec = PROFILES.get(state.profile or "")
        sample_topics = (
            spec.required_live_topics
            if spec
            else ("/aft_mapped_to_init", "/elevation_mapping_node/elevation_map")
        )
        age_limits = dict(spec.required_live_topic_limits) if spec else {}

        t_state, live_tmux, t_err = self.tmux.list_sessions_tristate()
        d_state, _, d_err = self.docker.probe_container(ELEVATION_CONTAINER_NAME)

        active_nav_sessions = [s for s in MANAGED_NAV_SESSIONS if s in live_tmux]
        active_livo_sessions = [s for s in MANAGED_LIVO_SESSIONS if s in live_tmux]
        rec_state, rec_cur_tok, _ = self.tmux.probe_session(RECORDER_TMUX_SESSION)
        rec_running = rec_state == TriState.PRESENT
        rec_instance_verified = bool(
            rec_lease.active
            and rec_lease.session_token
            and rec_running
            and rec_cur_tok == rec_lease.session_token
        )
        rec_recoverable = bool(
            rec_lease.active and (rec_state == TriState.ABSENT) and rec_lease.bag_dir
        )
        rec_unclaimed = bool(rec_running and not rec_instance_verified)

        snap = self.ros_probe.snapshot(
            sample_topics=sample_topics,
            topic_age_limits=age_limits,
            sample_window_s=0.9,
            check_lifecycle=bool(active_nav_sessions),
        )
        bags_root = self.project_root / "nav_experiment_toolkit" / "bags"
        return {
            "persisted_state": state.to_dict(),
            "recorder_lease": rec_lease.to_dict(),
            "live": {
                "tmux_probe_state": t_state.value,
                "tmux_probe_error": t_err or None,
                "docker_probe_state": d_state.value,
                "docker_probe_error": d_err or None,
                "nav_tmux_sessions": active_nav_sessions,
                "livo_tmux_sessions": active_livo_sessions,
                "elevation_container_running": d_state == TriState.PRESENT,
                "recorder_tmux_running": rec_running,
                "recorder_instance_verified": rec_instance_verified,
                "recorder_recoverable": rec_recoverable,
                "recorder_unclaimed": rec_unclaimed,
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
                    {
                        "node": p.node_full_name,
                        "gid": p.endpoint_gid,
                        "local_pids": p.local_pids,
                    }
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
            + (
                f" build={livo_build_id}"
                if livo_build_id
                else f" -> {self.livo_dir / 'start_livo.sh'}"
            ),
        ]
        if spec.requires_elevation_container:
            steps.append(f"[预览 2] 启动容器 {ELEVATION_CONTAINER_NAME} -> raw_elevation.launch.py")
        steps.append(
            f"[预览 3] 启动导航会话 mppi_nav_{spec.nav_session_profile} ({spec.params_file})"
        )
        steps.append(
            "[预览 4] 执行就绪门禁：5 个生命周期节点 active + 源话题按阈值新鲜 + /cmd_vel 唯一 GID 端点归属本栈 /keep_alive_zero"
        )
        return StackActionResult(
            True, "DRY_RUN", f"预览启动 {spec.label} 完成（未实际启动进程）。", details=steps
        )

    def _detect_live_conflicts(self) -> tuple[str, List[str]]:
        conflicts: List[str] = []

        t_state, live_tmux_list, t_err = self.tmux.list_sessions_tristate()
        if t_state == TriState.ERROR:
            return "PROBE_UNVERIFIABLE", [f"无法核实本机 tmux 会话状态：{t_err}"]
        live_tmux = set(live_tmux_list)

        for s in MANAGED_NAV_SESSIONS:
            if s in live_tmux:
                conflicts.append(f"导航 tmux 会话仍在运行：{s}")
        for s in MANAGED_LIVO_SESSIONS:
            if s in live_tmux:
                conflicts.append(f"定位 tmux 会话仍在运行：{s}")

        d_state, _, d_err = self.docker.probe_container(ELEVATION_CONTAINER_NAME)
        if d_state == TriState.ERROR:
            return "PROBE_UNVERIFIABLE", [
                f"无法核实高程图 Docker 容器 ({ELEVATION_CONTAINER_NAME}) 状态：{d_err}"
            ]
        if d_state == TriState.PRESENT:
            conflicts.append(f"高程图容器仍在运行：{ELEVATION_CONTAINER_NAME}")

        snap = self.ros_probe.snapshot(sample_topics=(), check_lifecycle=False)
        if not snap.probe_ok:
            return "PROBE_UNVERIFIABLE", [
                f"启动前 ROS 图探针失败（无法确认 /cmd_vel 无外部占用）：{snap.error}"
            ]
        for pub in snap.cmd_vel_publishers:
            conflicts.append(
                f"检测到活跃 /cmd_vel 发布端点：{pub.node_full_name} "
                f"(GID={pub.endpoint_gid[:8] or '?'}, 本机 PID={pub.local_pids or '未核实'})"
            )
        return ("CONFLICT_ACTIVE_RESOURCES" if conflicts else "OK"), conflicts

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
        rec_lease = self.store.load_recorder()
        if RECORDER_TMUX_SESSION in live_tmux and not rec_lease.active:
            unclaimed.append(f"tmux:{RECORDER_TMUX_SESSION}")
        return unclaimed

    def _start_managed_livo_session(
        self,
        run_id: str,
        *,
        should_abort: Optional[Callable[[], bool]] = None,
        progress_cb: Optional[Callable[[str], None]] = None,
    ) -> tuple[bool, Optional[str], str]:
        """Atomically create `livo_system` without replacing external sessions, then populate 3 panes with 2s+2s interruptible stagger."""
        ok, token, err = self.tmux.create_session_atomic(
            "livo_system", window_name="main", run_id=run_id, timeout=5.0
        )
        if not ok or not token:
            return False, None, err or "原子创建 livo_system 失败"

        sid = token.split(":", 1)[0]
        abort_fn = should_abort or (lambda: False)
        if os.environ.get("MPPI_NAV_CTL_LIVO_MOCK_PANES") != "1":
            self.runner.run(["tmux", "set-option", "-t", sid, "mouse", "on"], timeout=3.0)
            self.runner.run(
                ["tmux", "set-option", "-t", sid, "pane-border-status", "top"], timeout=3.0
            )
            self.runner.run(
                [
                    "tmux",
                    "set-option",
                    "-t",
                    sid,
                    "pane-border-format",
                    " #{pane_index} | #{pane_title} ",
                ],
                timeout=3.0,
            )
            self.runner.run(
                ["tmux", "select-pane", "-t", f"{sid}:0.0", "-T", "Livox Driver"], timeout=3.0
            )
            self.runner.run(
                [
                    "tmux",
                    "send-keys",
                    "-t",
                    f"{sid}:0.0",
                    f"source /opt/ros/humble/setup.bash && cd ~/wsnew/ws_livox && source install/setup.bash && "
                    f"export ROS_DOMAIN_ID={shlex.quote(self.ros_domain_id)} RMW_IMPLEMENTATION={shlex.quote(self.rmw_implementation)} && "
                    "ros2 launch livox_ros_driver2 msg_MID360_launch.py",
                    "C-m",
                ],
                timeout=3.0,
            )
            if not interruptible_sleep(self.livo_pane_stagger_s, abort_fn):
                return False, token, "LIVO 错峰等待期间收到停止请求 (Livox -> FAST-LIVO2)"
            self.runner.run(["tmux", "split-window", "-h", "-t", f"{sid}:0.0"], timeout=3.0)
            self.runner.run(
                ["tmux", "select-pane", "-t", f"{sid}:0.1", "-T", "FAST-LIVO2"], timeout=3.0
            )
            self.runner.run(
                [
                    "tmux",
                    "send-keys",
                    "-t",
                    f"{sid}:0.1",
                    f"source /opt/ros/humble/setup.bash && cd ~/wsnew/ws_livox && source install/setup.bash && "
                    f"export ROS_DOMAIN_ID={shlex.quote(self.ros_domain_id)} RMW_IMPLEMENTATION={shlex.quote(self.rmw_implementation)} && "
                    "ros2 launch fast_livo nav_test.py",
                    "C-m",
                ],
                timeout=3.0,
            )
            if not interruptible_sleep(self.livo_pane_stagger_s, abort_fn):
                return False, token, "LIVO 错峰等待期间收到停止请求 (FAST-LIVO2 -> PCL)"
            self.runner.run(["tmux", "split-window", "-v", "-t", f"{sid}:0.1"], timeout=3.0)
            self.runner.run(["tmux", "select-pane", "-t", f"{sid}:0.2", "-T", "PCL"], timeout=3.0)
            self.runner.run(
                [
                    "tmux",
                    "send-keys",
                    "-t",
                    f"{sid}:0.2",
                    f"source /opt/ros/humble/setup.bash && cd {shlex.quote(str(self.project_root))} && source install/setup.bash && "
                    f"export ROS_DOMAIN_ID={shlex.quote(self.ros_domain_id)} RMW_IMPLEMENTATION={shlex.quote(self.rmw_implementation)} && "
                    "ros2 launch fishbot_navigation2 pcl_to_scan.launch.py",
                    "C-m",
                ],
                timeout=3.0,
            )
            self.runner.run(["tmux", "select-pane", "-t", f"{sid}:0.0"], timeout=3.0)
            if os.environ.get("MPPI_NAV_CTL_HEADLESS") != "1":
                self.runner.run(
                    [
                        "gnome-terminal",
                        "--window",
                        "--title=LIVO SYSTEM",
                        "--",
                        "tmux",
                        "attach-session",
                        "-t",
                        sid,
                    ],
                    timeout=5.0,
                )
        return True, token, ""

    def _begin_stage(
        self,
        expected_run_id: str,
        *,
        stage: str,
        livo_tmux_session: Optional[str] = None,
        nav_tmux_session: Optional[str] = None,
        started_elevation_container: Optional[bool] = None,
    ) -> bool:
        with self.store.short_lock():
            cur = self.store.load()
            if (
                cur.run_id != expected_run_id
                or cur.phase != "STARTING"
                or self.store.is_stop_requested()
            ):
                return False
            _mark_inflight_active(expected_run_id)
            cur.in_flight_stage = stage
            cur.in_flight_run_id = expected_run_id
            cur.in_flight_owner_pid = os.getpid()
            cur.in_flight_handoff_open = True
            if livo_tmux_session is not None:
                cur.owned.livo_tmux_session = livo_tmux_session
            if nav_tmux_session is not None:
                cur.owned.nav_tmux_session = nav_tmux_session
            if started_elevation_container is not None:
                cur.owned.started_elevation_container = started_elevation_container
            self.store.save(cur)
            return True

    def _finish_stage(
        self,
        expected_run_id: str,
        *,
        livo_session_token: Optional[str] = None,
        nav_session_token: Optional[str] = None,
        elevation_container_token: Optional[str] = None,
        clear_livo_claim: bool = False,
        clear_nav_claim: bool = False,
        clear_elevation_claim: bool = False,
    ) -> tuple[bool, bool, bool]:
        """Finish an in-flight spawn stage with atomic single-receiver handoff.

        Returns (still_mine, handed_off_to_active_stop, can_self_clean).
        - If `stop()` has NOT closed `in_flight_handoff_open` yet (`cur.phase == "STOPPING"` and `cur.in_flight_handoff_open`),
          writes captured tokens into `owned`, closes `in_flight_*`, and hands off to `stop()` as SOLE receiver.
        - If `stop()` ALREADY closed `in_flight_handoff_open = False` (even if `stop()` is STILL in `STOPPING`!),
          returns `can_self_clean=True` so THIS generation becomes the SOLE cleaner of its newly created token.
        """
        with self.store.short_lock():
            cur = self.store.load()
            is_active_stage = cur.in_flight_run_id == expected_run_id
            still_owner = cur.run_id == expected_run_id
            handed_off_to_stop = (
                is_active_stage and cur.phase == "STOPPING" and cur.in_flight_handoff_open
            )
            late_self_clean = (
                is_active_stage
                and cur.run_id is None
                and (not cur.in_flight_handoff_open or cur.phase == "FAULT")
            )

            if not still_owner and not handed_off_to_stop and not late_self_clean:
                return False, False, False

            if still_owner or handed_off_to_stop:
                if is_active_stage:
                    cur.in_flight_stage = None
                    cur.in_flight_run_id = None
                    cur.in_flight_owner_pid = None
                    cur.in_flight_handoff_open = False
                if clear_livo_claim:
                    cur.owned.livo_tmux_session = None
                    cur.owned.livo_session_token = None
                elif livo_session_token is not None:
                    cur.owned.livo_session_token = livo_session_token
                if clear_nav_claim:
                    cur.owned.nav_tmux_session = None
                    cur.owned.nav_session_token = None
                elif nav_session_token is not None:
                    cur.owned.nav_session_token = nav_session_token
                if clear_elevation_claim:
                    cur.owned.started_elevation_container = False
                    cur.owned.elevation_container_token = None
                elif elevation_container_token is not None:
                    cur.owned.elevation_container_token = elevation_container_token
                self.store.save(cur)
                still_mine = (
                    still_owner
                    and not self.store.is_stop_requested()
                    and cur.phase == "STARTING"
                )
                return still_mine, handed_off_to_stop, False

            # Handoff gate was already closed by `stop()`: keep `in_flight_*` until `_self_clean_late_spawn` completes!
            return False, False, True

    def _self_clean_late_spawn(
        self,
        *,
        expected_run_id: str,
        nav_session: Optional[tuple[str, Optional[str]]] = None,
        stop_elev: Optional[tuple[bool, Optional[str]]] = None,
        livo_session: Optional[tuple[str, Optional[str]]] = None,
    ) -> None:
        """Clean up ONLY resources explicitly created by `expected_run_id` after handoff gate closed.

        If cleanup of any created instance fails, retains THAT exact token in `state.owned` under `short_lock()`
        so subsequent `stop()` can retry; never drops tokens or touches foreign sessions!
        """
        cur_check = self.store.load()
        if cur_check.in_flight_run_id != expected_run_id or cur_check.run_id is not None:
            return

        nav_failed = False
        elev_failed = False
        livo_failed = False

        if nav_session and nav_session[1]:
            ok_n, _ = self.tmux.stop_session(
                nav_session[0],
                expected_token=nav_session[1],
                require_token=True,
                grace_seconds=self.nav_stop_grace_s,
            )
            nav_failed = not ok_n
        if stop_elev and stop_elev[0] and stop_elev[1]:
            ok_e, _ = self.docker.stop_container(
                ELEVATION_CONTAINER_NAME,
                expected_token=stop_elev[1],
                require_token=True,
                timeout_s=8,
            )
            elev_failed = not ok_e
        if livo_session and livo_session[1]:
            ok_l, _ = self.tmux.stop_session(
                livo_session[0],
                expected_token=livo_session[1],
                require_token=True,
                grace_seconds=self.livo_stop_grace_s,
            )
            livo_failed = not ok_l

        try:
            with self.store.short_lock():
                cur = self.store.load()
                if cur.in_flight_run_id == expected_run_id:
                    cur.in_flight_stage = None
                    cur.in_flight_run_id = None
                    cur.in_flight_owner_pid = None
                    cur.in_flight_handoff_open = False
                    if nav_session and nav_session[1]:
                        if nav_failed:
                            cur.owned.nav_tmux_session = nav_session[0]
                            cur.owned.nav_session_token = nav_session[1]
                            cur.phase = "FAULT"
                        elif cur.owned.nav_tmux_session == nav_session[0]:
                            cur.owned.nav_tmux_session = None
                            cur.owned.nav_session_token = None
                    if stop_elev and stop_elev[0] and stop_elev[1]:
                        if elev_failed:
                            cur.owned.started_elevation_container = True
                            cur.owned.elevation_container_token = stop_elev[1]
                            cur.phase = "FAULT"
                        else:
                            cur.owned.started_elevation_container = False
                            cur.owned.elevation_container_token = None
                    if livo_session and livo_session[1]:
                        if livo_failed:
                            cur.owned.livo_tmux_session = livo_session[0]
                            cur.owned.livo_session_token = livo_session[1]
                            cur.phase = "FAULT"
                        elif cur.owned.livo_tmux_session == livo_session[0]:
                            cur.owned.livo_tmux_session = None
                            cur.owned.livo_session_token = None
                    self.store.save(cur)
        except OSError:
            self.store.mark_fault_latch("late_clean_save_failed")

    def _abort_interrupted_start(self, msg: str, expected_run_id: str) -> StackActionResult:
        cur = self.store.load()
        if cur.run_id == expected_run_id:
            self.stop(clear_fault_on_clean=True)
        return StackActionResult(
            False, "INTERRUPTED_BY_STOP", f"启动已被「一键停止」打断并回撤：{msg}"
        )

    def _capture_panes_before_rollback(
        self, owned: OwnedResources, *, total_budget_s: float = 1.5
    ) -> Optional[Path]:
        """Bounded best-effort snapshot of tmux pane scrollback ONLY for non-conflict timeouts."""
        deadline = time.monotonic() + max(0.3, total_budget_s)
        chunks: List[str] = []
        for label, sname, tok in (
            ("LIVO", owned.livo_tmux_session, owned.livo_session_token),
            ("NAV", owned.nav_tmux_session, owned.nav_session_token),
        ):
            if time.monotonic() >= deadline:
                break
            if not sname or not tok or ":" not in tok:
                continue
            sid = tok.split(":", 1)[0]
            try:
                rem = max(0.2, deadline - time.monotonic())
                lp = self.runner.run(
                    ["tmux", "list-panes", "-s", "-t", sid, "-F", "#{pane_id}\t#{pane_title}"],
                    timeout=min(0.8, rem),
                )
                if lp.returncode != 0 or not lp.stdout.strip():
                    continue
                for line in lp.stdout.splitlines():
                    if time.monotonic() >= deadline:
                        break
                    parts = line.split("\t", 1)
                    pid = parts[0].strip()
                    ptitle = parts[1].strip() if len(parts) > 1 else pid
                    rem2 = max(0.2, deadline - time.monotonic())
                    cap = self.runner.run(
                        ["tmux", "capture-pane", "-p", "-t", pid, "-S", "-120"],
                        timeout=min(0.6, rem2),
                    )
                    if cap.returncode == 0 and cap.stdout.strip():
                        chunks.append(f"=== {label} ({sname}) pane {pid} [{ptitle}] ===\n{cap.stdout.strip()}\n")
            except Exception:
                continue
        if not chunks:
            return None
        try:
            self.store.logs_dir.mkdir(parents=True, exist_ok=True)
            stamp = utc_now_iso().replace(":", "").replace("-", "").replace("T", "_")[:15]
            out_path = self.store.logs_dir / f"{stamp}_rollback_panes.log"
            out_path.write_text("\n".join(chunks), encoding="utf-8")
            return out_path
        except OSError:
            return None

    def _rollback_failed_start(
        self,
        expected_run_id: str,
        reason: str,
        extra_details: Optional[List[str]] = None,
        failure_category: str = "launch_error",
    ) -> StackActionResult:
        with self.store.short_lock():
            state = self.store.load()
            if state.run_id != expected_run_id:
                return StackActionResult(
                    False,
                    "INTERRUPTED_BY_STOP",
                    f"启动失败回滚前已被新操作接管（原原因：{reason}）",
                    failure_category="user_aborted",
                )
            owned = OwnedResources(**state.owned.__dict__)
            state.in_flight_stage = None
            state.in_flight_run_id = None
            state.in_flight_owner_pid = None
            self.store.save(state)

        rollback_notes: List[str] = list(extra_details or [])
        # NEVER delay hard safety conflict (`cmd_vel_conflict`) teardown with synchronous tmux log capture!
        # Bounded pane snapshot is ONLY taken for ordinary `readiness_timeout` with a strict total wall budget.
        if failure_category == "readiness_timeout":
            pane_log = self._capture_panes_before_rollback(owned, total_budget_s=1.5)
            if pane_log is not None:
                rollback_notes.append(f"回撤前已留存终端窗口日志：{pane_log}")

        remaining = OwnedResources()

        if owned.nav_tmux_session:
            ok, msg = self.tmux.stop_session(
                owned.nav_tmux_session,
                expected_token=owned.nav_session_token,
                require_token=True,
                grace_seconds=self.nav_stop_grace_s,
            )
            if ok:
                rollback_notes.append(f"已回滚导航会话：{owned.nav_tmux_session}")
            else:
                rollback_notes.append(f"回滚导航会话失败：{owned.nav_tmux_session} ({msg})")
                remaining.nav_tmux_session = owned.nav_tmux_session
                remaining.nav_session_token = owned.nav_session_token

        if owned.started_elevation_container:
            ok, msg = self.docker.stop_container(
                ELEVATION_CONTAINER_NAME,
                expected_token=owned.elevation_container_token,
                require_token=True,
                timeout_s=10,
            )
            if ok:
                rollback_notes.append(f"已回滚高程图容器：{ELEVATION_CONTAINER_NAME}")
            else:
                rollback_notes.append(f"回滚高程图容器失败：{msg}")
                remaining.started_elevation_container = True
                remaining.elevation_container_token = owned.elevation_container_token

        if owned.livo_tmux_session:
            ok, msg = self.tmux.stop_session(
                owned.livo_tmux_session,
                expected_token=owned.livo_session_token,
                require_token=True,
                grace_seconds=self.livo_stop_grace_s,
            )
            if ok:
                rollback_notes.append(f"已回滚定位会话：{owned.livo_tmux_session}")
            else:
                rollback_notes.append(f"回滚定位会话失败：{owned.livo_tmux_session} ({msg})")
                remaining.livo_tmux_session = owned.livo_tmux_session
                remaining.livo_session_token = owned.livo_session_token

        # Non-blocking decoupled handoff ONLY for a managed recorder bound to THIS exact run_id!
        rec_handoff = self.recorder_mgr.notify_stack_stopping_receipt(
            expected_stack_run_id=expected_run_id
        )
        rec_note = rec_handoff["note"] if rec_handoff else None
        if rec_note:
            rollback_notes.append(f"[录包独立后台收尾] {rec_note}")

        with self.store.short_lock():
            cur = self.store.load()
            if cur.run_id == expected_run_id:
                cur.phase = "FAULT"
                cur.run_id = None
                cur.in_flight_stage = None
                cur.in_flight_run_id = None
                cur.in_flight_owner_pid = None
                cur.fault_reason = reason
                cur.owned = remaining
                self.store.save(cur)

        return StackActionResult(
            False,
            "START_FAILED",
            reason,
            details=rollback_notes,
            recorder_note=rec_note,
            failure_category=failure_category,
            recorder_handoff=rec_handoff,
            rollback_complete=not remaining.any_claimed(),
        )

    def _wait_for_readiness(
        self,
        spec: ProfileSpec,
        *,
        nav_session: str,
        nav_token: Optional[str] = None,
        timeout_s: float,
        should_abort: Callable[[], bool],
        progress_cb: Optional[Callable[[str], None]] = None,
    ) -> tuple[bool, List[str], Optional[RosGraphSnapshot], Optional[str]]:
        t0 = time.monotonic()
        effective_timeout = max(3.0, timeout_s)
        deadline = t0 + effective_timeout
        last_snap: Optional[RosGraphSnapshot] = None
        last_issues: List[str] = []
        age_limits = dict(spec.required_live_topic_limits)
        poll_idx = 0
        warned_imminent_rollback = False

        while time.monotonic() < deadline:
            if should_abort():
                return False, ["收到停止请求"], last_snap, "user_aborted"

            if nav_token:
                nav_st, _ = self.tmux.probe_token_alive(nav_token)
                if nav_st == TriState.ABSENT:
                    return (
                        False,
                        [f"受管导航会话 {nav_session} ({nav_token}) 在就绪前已意外退出"],
                        last_snap,
                        "component_exited",
                    )

            poll_idx += 1
            snap = self.ros_probe.snapshot(
                sample_topics=spec.required_live_topics,
                topic_age_limits=age_limits,
                sample_window_s=1.0,
                default_max_fresh_age_s=1.0,
                check_lifecycle=True,
            )
            last_snap = snap
            issues: List[str] = []
            notes: List[str] = []

            if not snap.probe_ok:
                issues.append(f"ROS 图探针失败：{snap.error}")
            else:
                if snap.unknown_cmd_vel_publishers:
                    unk = ", ".join(
                        f"{p.node_full_name}[gid={p.endpoint_gid[:8] or '?'},PID={p.local_pids or '未知'}]"
                        for p in snap.unknown_cmd_vel_publishers
                    )
                    return False, [f"发现非受管 /cmd_vel 发布端点：{unk}"], snap, "cmd_vel_conflict"

                if snap.duplicate_expected_cmd_vel_publishers:
                    dup = ", ".join(
                        f"{p.node_full_name}[gid={p.endpoint_gid[:8] or '?'},PID={p.local_pids or '未知'}]"
                        for p in snap.cmd_vel_publishers
                    )
                    return (
                        False,
                        [f"检测到多个同名 /keep_alive_zero 发布端点（破坏唯一性）：{dup}"],
                        snap,
                        "cmd_vel_conflict",
                    )

                # NEVER relax multi-publisher gate even if one of the endpoints is still DDS-unresolved!
                if snap.cmd_vel_endpoint_count > 1:
                    multi = ", ".join(
                        f"{p.node_full_name}[gid={p.endpoint_gid[:8] or '?'}]"
                        for p in snap.cmd_vel_publishers
                    )
                    return (
                        False,
                        [f"检测到多个 /cmd_vel 发布端点（拒绝放宽多发布者门禁）：{multi}"],
                        snap,
                        "cmd_vel_conflict",
                    )

                if snap.unresolved_cmd_vel_publishers:
                    unres = ", ".join(
                        f"{p.node_full_name}[gid={p.endpoint_gid[:8] or '?'}]"
                        for p in snap.unresolved_cmd_vel_publishers
                    )
                    issues.append(f"/cmd_vel 唯一端点身份暂未解析，有界复核中：{unres}")
                elif not snap.has_sole_expected_cmd_vel_publisher:
                    issues.append(
                        f"/cmd_vel 唯一发布者未就绪（当前端点数={snap.cmd_vel_endpoint_count}）"
                    )
                else:
                    # Verify local PID ownership against our claimed nav_session pane tree when resolvable
                    sole_pub = snap.cmd_vel_publishers[0]
                    pane_tree_pids = self.tmux.list_pane_tree_pids(
                        nav_session, expected_token=nav_token
                    )
                    if sole_pub.local_pids and pane_tree_pids:
                        if not (set(sole_pub.local_pids) & set(pane_tree_pids)):
                            return (
                                False,
                                [
                                    f"/keep_alive_zero 进程 PID={sole_pub.local_pids} 不属于本工具认领会话 {nav_session} (树 PID={pane_tree_pids})"
                                ],
                                snap,
                                "cmd_vel_conflict",
                            )

                not_active = [
                    f"{n}={snap.lifecycle_states.get(n, 'missing')}"
                    for n in CORE_LIFECYCLE_NODES
                    if snap.lifecycle_states.get(n) != "active"
                ]
                if not_active:
                    issues.append("生命周期节点未全部 active：" + ", ".join(not_active))

                for topic, limit_s in spec.required_live_topic_limits:
                    tf = snap.topic_freshness.get(topic)
                    if tf is None or not tf.discovered:
                        issues.append(f"必有话题未发现：{topic}")
                    elif tf.messages_observed == 0:
                        issues.append(f"话题已发现但无消息流入：{topic}")
                    elif tf.freshness_basis == "future_header_stamp":
                        issues.append(f"话题存在超前/未来时间戳：{topic} (age={tf.latest_age_s}s)")
                    elif tf.freshness_basis == "header_stamp":
                        if not tf.fresh:
                            issues.append(
                                f"话题消息头时间戳超限：{topic} (age={tf.latest_age_s}s > {limit_s}s)"
                            )
                        else:
                            notes.append(
                                f"{topic}: 消息头年龄 {tf.latest_age_s}s (<= {limit_s}s, {tf.messages_observed}帧；注：消息头新不代表底层点云源融合无滞后)"
                            )
                    elif tf.freshness_basis == "receipt_only_no_header":
                        notes.append(
                            f"{topic}: 收到 {tf.messages_observed} 帧（消息无 header.stamp，源观测年龄不可判定）"
                        )

                if not issues:
                    elapsed_ok = time.monotonic() - t0
                    if progress_cb is not None:
                        try:
                            progress_cb(f"[就绪检查 {elapsed_ok:.1f}s/{effective_timeout:.0f}s] 全部门禁通过！")
                        except Exception:
                            pass
                    return True, notes, snap, None

            last_issues = issues
            elapsed_now = time.monotonic() - t0
            remaining_s = max(0.0, deadline - time.monotonic())
            if progress_cb is not None:
                try:
                    progress_cb(
                        f"[就绪检查 {elapsed_now:.1f}s/{effective_timeout:.0f}s | 第 {poll_idx} 轮] "
                        + "；".join(issues)
                    )
                    if (
                        not warned_imminent_rollback
                        and effective_timeout >= 20.0
                        and 0.0 < remaining_s <= 15.0
                    ):
                        warned_imminent_rollback = True
                        progress_cb(
                            f"[ATTENTION] 就绪等待将在约 {remaining_s:.0f}s 后超时并自动回撤全部受管组件"
                            f"（防止 Nav2 后续自动激活）；当前仍缺失：{'；'.join(issues)}"
                        )
                except Exception:
                    pass
            if not interruptible_sleep(1.0, should_abort):
                return False, ["收到停止请求"], last_snap, "user_aborted"

        # Preserve full last-probe diagnostics so operator can inspect root cause after rollback!
        elapsed_final = time.monotonic() - t0
        timeout_diagnostics = [
            f"就绪等待超时（已等待 {elapsed_final:.1f}s / 上限 {effective_timeout:.0f}s，共探针 {poll_idx} 轮）"
        ]
        timeout_diagnostics.extend(last_issues)
        if last_snap is not None and last_snap.probe_ok:
            lc_dump = ", ".join(
                f"{n}={last_snap.lifecycle_states.get(n, 'missing')}" for n in CORE_LIFECYCLE_NODES
            )
            timeout_diagnostics.append(f"末轮生命周期快照：{lc_dump}")
            for topic, _ in spec.required_live_topic_limits:
                tf = last_snap.topic_freshness.get(topic)
                if tf is not None:
                    timeout_diagnostics.append(
                        f"末轮话题快照 {topic}: discovered={tf.discovered}, frames={tf.messages_observed}, age={tf.latest_age_s}s, basis={tf.freshness_basis}"
                    )
        return False, timeout_diagnostics, last_snap, "readiness_timeout"
