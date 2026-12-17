"""Single-window Tkinter control panel (thin UI over modular nav_ctl orchestration)."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import sys
import threading
import time
from typing import Any, Dict, List, Optional

from .bag_recorder import BagRecorderManager, RecordActionResult
from .models import (
    BagVerificationReport, ColumnReport, CORE_LIFECYCLE_NODES, EXPECTED_CMD_VEL_PUBLISHER, PROFILES,
)
from .panel_bridge import PanelBridge
from .stack_manager import StackActionResult, StackManager
from .state_lock import LockBusyError, StateStore


def _ts_hms() -> str:
    return datetime.now().strftime("%H:%M:%S")


class PanelController:
    """Headless, thread-safe controller driving StackManager and BagRecorderManager for the GUI.

    Guarantees:
    - `trigger_stop()` ALWAYS runs in its own independent thread immediately (never queued behind
      start, status refresh, or bag verification).
    - Every button action writes a timestamped log + exit code to `store.logs_dir` without spawning
      redundant wrapper terminals.
    """

    def __init__(
        self,
        project_root: Path,
        store: StateStore,
        *,
        stack_mgr: Optional[StackManager] = None,
        recorder_mgr: Optional[BagRecorderManager] = None,
        livo_wait_s: float = 5.0,
        elevation_wait_s: float = 5.0,
        readiness_timeout_s: float = 60.0,
    ) -> None:
        self.project_root = project_root.resolve()
        self.store = store
        self.stack_mgr = stack_mgr or StackManager(self.project_root, self.store)
        self.recorder_mgr = recorder_mgr or self.stack_mgr.recorder_mgr
        self.livo_wait_s = livo_wait_s
        self.elevation_wait_s = elevation_wait_s
        self.readiness_timeout_s = readiness_timeout_s
        self.events: "queue.Queue[tuple[str, Any]]" = queue.Queue()

        self.bridge = PanelBridge(
            self.project_root / "scripts/cmd_vel_bridge.sh", self.store,
            lambda: self.events.put(("bridge", None)), self._emit_log,
        )
        self._lock = threading.Lock()
        self._start_busy = False
        self._stop_active_count = 0
        self._ui_stop_seq = 0  # Non-blocking in-process monotonic stop sequence (never waits on file lock!)
        self._bag_watch_seq = 0  # Monotonic bag report token so older watchers never overwrite newer bags!
        self._rec_busy = False
        self._status_busy = False

    def _emit_log(self, line: str) -> None:
        self.events.put(("log", f"[{_ts_hms()}] {line}"))

    def _write_action_log(self, tag: str, lines: List[str], exit_code: int) -> Optional[Path]:
        try:
            self.store.logs_dir.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            log_path = self.store.logs_dir / f"{stamp}_panel_{tag}.log"
            exit_path = self.store.logs_dir / f"{stamp}_panel_{tag}.exit"
            log_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            exit_path.write_text(f"{exit_code}\n", encoding="utf-8")
            return log_path
        except OSError:
            return None

    def _next_bag_watch_seq(self) -> int:
        with self._lock:
            self._bag_watch_seq += 1
            return self._bag_watch_seq

    def _start_detached_bag_watch(self, bag_dir: Path, *, watch_seq: int) -> None:
        threading.Thread(
            target=self._watch_detached_bag_report,
            args=(bag_dir, watch_seq),
            name="panel-bag-watch",
            daemon=True,
        ).start()

    def _format_start_failure_banner(self, res: StackActionResult, log_path: Optional[Path]) -> str:
        cat_map = {
            "cmd_vel_conflict": "速度发布冲突",
            "component_exited": "受管组件提前退出",
            "readiness_timeout": "就绪门禁超时",
            "user_aborted": "用户中止",
            "launch_error": "组件启动失败",
        }
        cat_lbl = cat_map.get(res.failure_category or "", res.code)
        missing_hint = res.message
        if len(missing_hint) > 95:
            missing_hint = missing_hint[:92] + "..."
        log_hint = f"；日志：{log_path.name}" if log_path else ""
        if res.code == "START_FAILED":
            if res.rollback_complete:
                return f"导航启动失败（{cat_lbl}）：{missing_hint}；已自动回撤{log_hint}"
            return (
                f"导航启动失败（{cat_lbl}）：{missing_hint}；"
                f"回撤部分未退出（仍保留认领），请立即点击「一键停止全部导航栈」重试{log_hint}"
            )
        return f"启动未执行（{res.code}）：{missing_hint}{log_hint}"

    def _format_stop_fault_banner(self, res: StackActionResult) -> str:
        ss = res.stop_safety
        if ss is not None and ss.process_teardown_ok and not ss.stop_control_verified:
            return (
                "受管进程已退出（0残留） / 停控未核实 — 故障已锁存；"
                "请确认现场后再次点击「一键停止全部导航栈」做独立复核并清锁（非物理停稳确认）"
            )
        msg = res.message
        if len(msg) > 105:
            msg = msg[:102] + "..."
        return f"停机存在未确认项或残留故障（已锁存）：{msg}"

    def _emit_busy(self) -> None:
        with self._lock:
            snap = {
                "start_busy": self._start_busy,
                "stop_busy": self._stop_active_count > 0,
                "rec_busy": self._rec_busy,
                "status_busy": self._status_busy,
            }
        self.events.put(("busy", snap))

    def is_transition_busy(self) -> bool:
        with self._lock:
            return self._start_busy or self._stop_active_count > 0

    def trigger_status_refresh(self, *, skip_if_transitioning: bool = False) -> bool:
        with self._lock:
            if self._status_busy:
                return False
            if skip_if_transitioning and (self._start_busy or self._stop_active_count > 0):
                return False
            self._status_busy = True
        self._emit_busy()

        def _worker() -> None:
            try:
                data = self.stack_mgr.status()
                self.bridge.refresh_external()
                self.events.put(("status", data))
            except Exception as exc:
                self._emit_log(f"[状态刷新异常] {exc}")
            finally:
                with self._lock:
                    self._status_busy = False
                self._emit_busy()

        threading.Thread(target=_worker, name="panel-status", daemon=True).start()
        return True

    def trigger_start(self, profile: str) -> bool:
        with self._lock:
            if self._start_busy:
                self._emit_log("已有启动流程正在执行，请勿重复点击；如需中止请直接点击「一键停止」。")
                return False
            self._start_busy = True
            ui_stop_seq_at_submit = self._ui_stop_seq
        self._emit_busy()

        # Synchronously capture monotonic stop_epoch ticket BEFORE spawning worker thread!
        # Any subsequent `trigger_stop()` immediately increments `_ui_stop_seq` (non-blocking) AND
        # raises stop_flag / bumps stop_epoch in its priority thread, so even an unscheduled
        # start thread can NEVER run after STOP finishes.
        try:
            ok_ticket, ticket_epoch, ticket_msg = self.store.capture_start_ticket()
        except Exception as exc:
            with self._lock:
                self._start_busy = False
            self._emit_busy()
            self._emit_log(f"[启动仲裁失败] {exc}")
            self.events.put(("action_done", {"action": "start", "ok": False, "code": "LOCK_BUSY"}))
            return False

        if not ok_ticket:
            with self._lock:
                self._start_busy = False
            self._emit_busy()
            self._emit_log(f"[INTERRUPTED_BY_STOP] {ticket_msg}")
            self.events.put(
                ("action_done", {"action": "start", "ok": False, "code": "INTERRUPTED_BY_STOP"})
            )
            return False

        def _worker() -> None:
            collected: List[str] = [f"action=start profile={profile} ticket_epoch={ticket_epoch}"]

            def _progress(msg: str) -> None:
                collected.append(msg)
                self._emit_log(msg)

            try:
                with self._lock:
                    ui_aborted = self._ui_stop_seq != ui_stop_seq_at_submit
                if ui_aborted:
                    msg = "启动线程调度前已收到面板「一键停止」请求，已取消且未触碰任何资源。"
                    collected.append(f"[ERROR] (INTERRUPTED_BY_STOP) {msg}")
                    self._emit_log(f"[INTERRUPTED_BY_STOP] {msg}")
                    self._write_action_log(f"start_{profile}", collected, 1)
                    self.events.put(
                        ("action_done", {"action": "start", "ok": False, "code": "INTERRUPTED_BY_STOP"})
                    )
                    return

                _progress(f"开始启动 {PROFILES[profile].label if profile in PROFILES else profile}...")
                self.events.put(
                    (
                        "nav_banner",
                        {
                            "level": "info",
                            "text": f"正在启动 {PROFILES[profile].label if profile in PROFILES else profile}，就绪门禁通过前不会放行标准录包...",
                        },
                    )
                )
                res: StackActionResult = self.stack_mgr.start(
                    profile,
                    livo_wait_s=self.livo_wait_s,
                    elevation_wait_s=self.elevation_wait_s,
                    readiness_timeout_s=self.readiness_timeout_s,
                    progress_cb=_progress,
                    expected_stop_epoch=ticket_epoch,
                )
                tag = "OK" if res.ok else "ERROR"
                summary = f"[{tag}] ({res.code}) {res.message}"
                collected.append(summary)
                self._emit_log(summary)
                for line in res.details:
                    collected.append(f"  - {line}")
                    self._emit_log(f"  • {line}")
                log_path = self._write_action_log(f"start_{profile}", collected, 0 if res.ok else 1)
                if res.ok:
                    self.events.put(
                        (
                            "nav_banner",
                            {
                                "level": "ok",
                                "text": f"{PROFILES[profile].label if profile in PROFILES else profile} 已确认就绪 (READY)，现在可开始托管录包。",
                            },
                        )
                    )
                else:
                    self.events.put(
                        (
                            "nav_banner",
                            {
                                "level": "err",
                                "text": self._format_start_failure_banner(res, log_path),
                            },
                        )
                    )
                    if res.recorder_handoff and res.recorder_handoff.get("bag_dir"):
                        bdir = Path(res.recorder_handoff["bag_dir"])
                        seq = self._next_bag_watch_seq()
                        self.events.put(
                            (
                                "bag_report_pending",
                                {
                                    "bag_dir": str(bdir),
                                    "report_path": str(bdir / "bag_check_report.json"),
                                    "watch_seq": seq,
                                },
                            )
                        )
                        self._start_detached_bag_watch(bdir, watch_seq=seq)
                self.events.put(("action_done", {"action": "start", "ok": res.ok, "code": res.code}))
            except LockBusyError as exc:
                collected.append(f"[BUSY] {exc}")
                self._emit_log(f"[BUSY] {exc}")
                self._write_action_log(f"start_{profile}", collected, 2)
                self.events.put(("nav_banner", {"level": "err", "text": f"启动仲裁忙：{exc}"}))
                self.events.put(("action_done", {"action": "start", "ok": False, "code": "LOCK_BUSY"}))
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[启动异常] {exc}")
                self._write_action_log(f"start_{profile}", collected, 1)
                self.events.put(("nav_banner", {"level": "err", "text": f"启动异常：{exc}"}))
                self.events.put(("action_done", {"action": "start", "ok": False, "code": "EXCEPTION"}))
            finally:
                with self._lock:
                    self._start_busy = False
                self._emit_busy()
                self.trigger_status_refresh()

        # Non-daemon so closing the GUI window never aborts an active start/rollback mid-flight
        threading.Thread(target=_worker, name="panel-start", daemon=False).start()
        return True

    def _watch_detached_bag_report(
        self, bag_dir: Path, watch_seq: int, timeout_s: float = 45.0
    ) -> None:
        """Background daemon watcher for detached `_finalize-bag-bg` report (never blocks stop!)."""
        report_path = bag_dir / "bag_check_report.json"
        deadline = time.monotonic() + max(2.0, timeout_s)
        while time.monotonic() < deadline:
            with self._lock:
                if self._bag_watch_seq != watch_seq:
                    return
            if report_path.is_file():
                try:
                    raw = json.loads(report_path.read_text(encoding="utf-8"))
                    rep = BagVerificationReport(
                        bag_dir=str(raw.get("bag_dir") or bag_dir),
                        checked_at=str(raw.get("checked_at") or ""),
                        profile=str(raw.get("profile") or "unknown"),
                        activity_mode=str(raw.get("activity_mode") or "unknown"),
                        manifest_summary=dict(raw.get("manifest_summary") or {}),
                        file_integrity=ColumnReport(**raw["file_integrity"]),
                        data_analyzability=ColumnReport(**raw["data_analyzability"]),
                        anomaly_scan=ColumnReport(**raw["anomaly_scan"]),
                    )
                    with self._lock:
                        if self._bag_watch_seq != watch_seq:
                            return
                    self.events.put(("bag_report", rep))
                    self.events.put(
                        (
                            "rec_banner",
                            {
                                "level": "ok" if not rep.has_failure() else "err",
                                "text": f"后台验包完成：{bag_dir.name}（文件={rep.file_integrity.verdict} / 可分析={rep.data_analyzability.verdict} / 异常={rep.anomaly_scan.verdict}）",
                            },
                        )
                    )
                    self._emit_log(
                        f"[后台自动验包完成] 文件={rep.file_integrity.verdict} | "
                        f"可分析={rep.data_analyzability.verdict} | 异常={rep.anomaly_scan.verdict} | "
                        f"报告: {report_path}"
                    )
                    return
                except Exception:
                    # File may still be mid-write if not atomic; retry briefly
                    pass
            time.sleep(0.4)
        with self._lock:
            if self._bag_watch_seq != watch_seq:
                return
        self.events.put(
            (
                "bag_report_pending_timeout",
                {"bag_dir": str(bag_dir), "report_path": str(report_path)},
            )
        )
        self._emit_log(f"[后台自动验包] 仍在运行或超时未落盘，请稍后查看：{report_path}")

    def trigger_stop(self, *, adopt_legacy: bool = False) -> bool:
        """Highest-priority independent stop thread: NEVER blocks Tk click callback or throws on lock contention!"""
        # Non-blocking immediate invalidation on the UI thread (ZERO file-lock wait -> returns in <1ms!):
        # - `_ui_stop_seq` immediately invalidates any unscheduled `panel-start` thread in this process
        # - `request_stop()` best-effort raises disk flag without acquiring `short_lock()`
        # - `StackManager.stop()` handles monotonic `stop_epoch` bump + lock/ENOSPC fault handling on the priority thread!
        with self._lock:
            self._ui_stop_seq += 1
            self._stop_active_count += 1
        self.bridge.stop()
        self.store.request_stop("panel_stop")
        self._emit_busy()

        # Check if a managed recording is active so UI immediately clears stale previous-bag verdict to "验包中"
        rec_lease = self.store.load_recorder()
        pending_bag_dir: Optional[Path] = (
            Path(rec_lease.bag_dir) if (rec_lease.active and rec_lease.bag_dir) else None
        )
        watch_seq: Optional[int] = None
        if pending_bag_dir is not None:
            watch_seq = self._next_bag_watch_seq()
            self.events.put(
                (
                    "bag_report_pending",
                    {
                        "bag_dir": str(pending_bag_dir),
                        "report_path": str(pending_bag_dir / "bag_check_report.json"),
                        "watch_seq": watch_seq,
                    },
                )
            )
            self.events.put(
                (
                    "rec_banner",
                    {
                        "level": "info",
                        "text": f"全停已独立派发录包收尾与验包：{pending_bag_dir.name}（不阻塞停栈）",
                    },
                )
            )

        def _worker() -> None:
            collected: List[str] = [f"action=stop adopt_legacy={adopt_legacy}"]

            def _progress(msg: str) -> None:
                collected.append(msg)
                self._emit_log(msg)

            try:
                _progress("收到「一键停止全部导航栈」指令（最高优先级，立即执行）...")
                res: StackActionResult = self.stack_mgr.stop(
                    adopt_legacy=adopt_legacy,
                    progress_cb=_progress,
                )
                tag = "OK" if res.ok else "WARN/FAULT"
                summary = f"[{tag}] ({res.code}) {res.message}"
                collected.append(summary)
                self._emit_log(summary)
                for line in res.details:
                    collected.append(f"  - {line}")
                    self._emit_log(f"  • {line}")
                self._write_action_log("stop_all", collected, 0 if res.ok else 1)
                if res.ok:
                    self.events.put(
                        (
                            "nav_banner",
                            {
                                "level": "ok",
                                "text": "受管导航栈已安全关闭并核验 0 残留（当前 IDLE；软件停机非物理急停）。",
                            },
                        )
                    )
                else:
                    self.events.put(
                        (
                            "nav_banner",
                            {"level": "err", "text": self._format_stop_fault_banner(res)},
                        )
                    )
                self.events.put(("action_done", {"action": "stop", "ok": res.ok, "code": res.code}))
                target_bag = pending_bag_dir
                if target_bag is None and res.recorder_handoff and res.recorder_handoff.get("bag_dir"):
                    target_bag = Path(res.recorder_handoff["bag_dir"])
                if target_bag is not None:
                    seq = watch_seq if watch_seq is not None else self._next_bag_watch_seq()
                    self._start_detached_bag_watch(target_bag, watch_seq=seq)
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[停机异常] {exc}")
                self._write_action_log("stop_all", collected, 1)
                self.events.put(("nav_banner", {"level": "err", "text": f"停机异常：{exc}"}))
                self.events.put(("action_done", {"action": "stop", "ok": False, "code": "EXCEPTION"}))
            finally:
                with self._lock:
                    self._stop_active_count = max(0, self._stop_active_count - 1)
                self._emit_busy()
                self.trigger_status_refresh()

        # Non-daemon so closing the GUI window mid-stop still completes full safe teardown!
        threading.Thread(target=_worker, name="panel-stop-priority", daemon=False).start()
        return True

    def trigger_record_start(self, *, tag: Optional[str] = None) -> bool:
        with self._lock:
            if self._rec_busy:
                self._emit_log("录包操作正在执行中，请稍候。")
                return False
            self._rec_busy = True
        self._emit_busy()

        def _worker() -> None:
            collected: List[str] = [f"action=record_start tag={tag or ''}"]
            try:
                self._emit_log("正在执行录包预检并启动受管 rosbag 录制...")
                res: RecordActionResult = self.recorder_mgr.start_recording(tag=tag or None)
                status_tag = "OK" if res.ok else "ATTENTION"
                summary = f"[{status_tag}] ({res.code}) {res.message}"
                collected.append(summary)
                self._emit_log(summary)
                for line in res.details:
                    collected.append(line)
                    self._emit_log(f"  • {line}")
                self._write_action_log("record_start", collected, 0 if res.ok else 1)
                if res.ok and res.bag_dir:
                    self._next_bag_watch_seq()  # Invalidate any older bag watcher
                    bpath = Path(res.bag_dir)
                    self.events.put(
                        (
                            "rec_banner",
                            {
                                "level": "ok",
                                "text": f"录包已启动：{bpath.name}（停录后自动生成三栏体检报告）",
                            },
                        )
                    )
                    self.events.put(
                        (
                            "bag_report_none",
                            {
                                "label": "录包中(待停录)",
                                "path_text": f"当前录制目录：{bpath}",
                            },
                        )
                    )
                else:
                    self._next_bag_watch_seq()
                    self.events.put(
                        (
                            "rec_banner",
                            {
                                "level": "warn",
                                "text": f"录包未启动（{res.code}）：{res.message}",
                            },
                        )
                    )
                    self.events.put(
                        (
                            "bag_report_none",
                            {
                                "label": "未生成",
                                "path_text": f"最近录包尝试未生成包（{res.code}）",
                            },
                        )
                    )
                self.events.put(
                    ("action_done", {"action": "record_start", "ok": res.ok, "code": res.code})
                )
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[开始录包异常] {exc}")
                self._write_action_log("record_start", collected, 1)
                self.events.put(("rec_banner", {"level": "err", "text": f"开始录包异常：{exc}"}))
            finally:
                with self._lock:
                    self._rec_busy = False
                self._emit_busy()
                self.trigger_status_refresh()

        threading.Thread(target=_worker, name="panel-rec-start", daemon=False).start()
        return True

    def trigger_record_stop(self, *, adopt_legacy: bool = False) -> bool:
        with self._lock:
            if self._rec_busy:
                self._emit_log("录包操作正在执行中，请稍候。")
                return False
            self._rec_busy = True
        self._emit_busy()

        def _worker() -> None:
            collected: List[str] = [f"action=record_stop adopt_legacy={adopt_legacy}"]
            rec_lease = self.store.load_recorder()
            seq = self._next_bag_watch_seq()
            if rec_lease.bag_dir:
                self.events.put(
                    (
                        "bag_report_pending",
                        {
                            "bag_dir": rec_lease.bag_dir,
                            "report_path": str(Path(rec_lease.bag_dir) / "bag_check_report.json"),
                            "watch_seq": seq,
                        },
                    )
                )
                self.events.put(
                    (
                        "rec_banner",
                        {
                            "level": "info",
                            "text": f"正在收尾并三栏验包：{Path(rec_lease.bag_dir).name}（不影响导航栈运行）...",
                        },
                    )
                )
            try:
                self._emit_log("正在向受管录包发送 SIGINT 落盘并执行三栏自动体检...")
                res: RecordActionResult = self.recorder_mgr.stop_recording(
                    adopt_legacy=adopt_legacy
                )
                status_tag = "OK" if res.ok else "ATTENTION"
                summary = f"[{status_tag}] ({res.code}) {res.message}"
                collected.append(summary)
                self._emit_log(summary)
                for line in res.details:
                    collected.append(line)
                    self._emit_log(line)
                if res.verification is not None:
                    self.events.put(("bag_report", res.verification))
                    rep = res.verification
                    bname = Path(rep.bag_dir).name
                    self.events.put(
                        (
                            "rec_banner",
                            {
                                "level": "ok" if res.ok else "warn",
                                "text": f"三栏体检完成：{bname}（文件={rep.file_integrity.verdict} / 可分析={rep.data_analyzability.verdict} / 异常={rep.anomaly_scan.verdict}）",
                            },
                        )
                    )
                else:
                    self.events.put(
                        (
                            "rec_banner",
                            {
                                "level": "warn",
                                "text": f"停录/验包未完成（{res.code}）：{res.message}",
                            },
                        )
                    )
                    self.events.put(
                        (
                            "bag_report_none",
                            {
                                "label": "未生成",
                                "path_text": f"未生成验包报告（{res.code}）",
                            },
                        )
                    )
                self._write_action_log("record_stop", collected, 0 if res.ok else 1)
                self.events.put(
                    ("action_done", {"action": "record_stop", "ok": res.ok, "code": res.code})
                )
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[停录验包异常] {exc}")
                self._write_action_log("record_stop", collected, 1)
                self.events.put(("rec_banner", {"level": "err", "text": f"停录验包异常：{exc}"}))
            finally:
                with self._lock:
                    self._rec_busy = False
                self._emit_busy()
                self.trigger_status_refresh()

        threading.Thread(target=_worker, name="panel-rec-stop", daemon=False).start()
        return True


# View-only theme. Negative Tk font sizes are pixels: desktop and remote X servers
# on the same Jetson can report very different physical DPI for the same resolution.
INK = "#132F39"
MUTED = "#526A74"
PAPER = "#FFFFFF"
CANVAS = "#EFF3F5"
LINE = "#DAE4E7"
TEAL = "#006F68"
HEADER = "#102D37"
CONSOLE = "#12262F"
FONT = "Noto Sans CJK SC"
TONES = {
    "neutral": (MUTED, "#F1F5F7"),
    "ok": ("#00685B", "#E0F6EF"),
    "info": ("#215E85", "#E9F3FB"),
    "warn": ("#905308", "#FFF2D7"),
    "err": ("#AA2534", "#FFEBEE"),
}
PHASES = {
    "IDLE": ("待机", "neutral"), "READY": ("已就绪", "ok"),
    "STARTING": ("启动中", "warn"), "STOPPING": ("停止中", "warn"),
    "FAULT": ("故障锁存", "err"),
}
VERDICTS = {
    "PASS": ("通过", "ok"), "WARN": ("需关注", "warn"),
    "FAIL": ("未通过", "err"), "INDETERMINATE": ("无法判定", "info"),
}


class NavControlPanelApp:
    """Tk view of PanelController. No ROS, filesystem probes or process control on the UI thread."""

    def __init__(self, controller: PanelController) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.tk, self.ttk = tk, ttk
        self.controller = controller
        self.root = tk.Tk()
        self.root.title("MPPI 导航控制台")
        self.root.configure(bg=CANVAS)
        sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        self.root.geometry(f"{min(1060, max(800, sw - 48))}x{min(764, max(600, sh - 90))}")
        self.root.minsize(800, 600)
        self.adopt_legacy_var = tk.BooleanVar(value=False)
        self.tag_var = tk.StringVar()
        self._busy_state: Dict[str, bool] = {}
        self._last_phase = "UNKNOWN"
        self._run_id = ""
        self._rec_verified = self._rec_recoverable = self._rec_unclaimed = False
        self._rec_check_pending = False
        self._nav_message: Dict[str, Any] = {}
        self._rec_message: Dict[str, Any] = {}
        self._status_detail = ""
        self._diagnostics = "正在获取状态…"
        self._report_detail = ""
        self._last_profile = ""
        self._closing = False
        self._poll_job: Optional[str] = None
        self._status_job: Optional[str] = None
        self._images: Dict[str, Any] = {}
        self._setup_theme()
        self._build_ui()
        self.adopt_legacy_var.trace_add("write", lambda *_: self._reconcile_buttons())
        self._reconcile_buttons()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._schedule_queue_poll()
        self.controller.trigger_status_refresh()
        self._status_job = self.root.after(5000, self._schedule_periodic_status)

    def _setup_theme(self) -> None:
        # Keep real ttk buttons (focus, keyboard, pressed/disabled states and full hit areas).
        # A small stretchable background avoids redrawing controls on every status update.
        style = self.ttk.Style(self.root)
        for key in ("mark", "contours", "obstacle", "jump"):
            try:
                self._images[key] = self.tk.PhotoImage(file=str(Path(__file__).with_name("art") / (key + ".png")))
            except self.tk.TclError:
                # A missing illustration in an older deployment must not block access to Stop.
                self._images[key] = self.tk.PhotoImage(width=1, height=1)
        self.root.iconphoto(True, self._images["mark"])

        def surface(fill: str, edge: str) -> Any:
            key = fill + edge
            if key not in self._images:
                image = self.tk.PhotoImage(width=20, height=20)
                image.put(edge, to=(0, 0, 20, 20))
                image.put(fill, to=(1, 1, 19, 19))
                for y, cut in enumerate((5, 3, 2, 1, 1)):
                    for x in range(cut + 1):
                        for xx in (x, 19 - x):
                            for yy in (y, 19 - y):
                                if x < cut:
                                    image.transparency_set(xx, yy, True)
                                else:
                                    image.put(edge, (xx, yy))
                self._images[key] = image
            return self._images[key]

        style.element_create("Panel.surface", "image", surface(PAPER, LINE), border=8, sticky="nsew")
        style.layout("Panel.TFrame", [("Panel.surface", {"sticky": "nsew"})])
        style.configure("Panel.TFrame", background=CANVAS)
        for name, normal, hover, down, fg, border, outer in (
            ("Launch", TEAL, "#005D56", "#004B47", PAPER, TEAL, PAPER),
            ("Stop", "#D73543", "#C42535", "#AB1929", PAPER, "#D73543", HEADER),
            ("Soft", "#E2F4EF", "#CDEEE6", "#B8E8DF", "#006458", "#C5E7DF", PAPER),
            ("Light", PAPER, "#F2F7F8", "#DFE9EC", INK, "#C7D5DB", PAPER),
        ):
            element = name + ".surface"
            theme = name + ".TButton"
            style.element_create(
                element, "image", surface(normal, border),
                ("disabled", surface("#EFF3F5", "#E3E9EC")),
                ("pressed", surface(down, down)),
                ("focus", surface(normal, "#4499FF")),
                ("active", surface(hover, border)), border=7, sticky="nsew",
            )
            style.layout(theme, [(element, {"sticky": "nsew", "children": [
                ("Button.label", {"sticky": "nsew"})
            ]})])
            style.configure(theme, foreground=fg, background=outer, anchor="center",
                            font=(FONT, -16 if name == "Stop" else -14, "bold"))
            style.map(theme, foreground=[("disabled", "#71838D"), ("!disabled", fg)],
                      background=[("active", outer)])

    def _label(self, parent: Any, text: str, size: int = 14, color: str = INK,
               bold: bool = False, **kw: Any) -> Any:
        return self.tk.Label(parent, text=text, fg=color, bg=kw.pop("bg", parent["bg"]),
                             font=(FONT, -size, "bold" if bold else "normal"), bd=0,
                             padx=kw.pop("padx", 0), pady=kw.pop("pady", 0), **kw)

    def _button(self, parent: Any, text: str, action: Any, style: str = "Light") -> Any:
        return self.ttk.Button(parent, text=text, command=action, style=style + ".TButton",
                               width=1, cursor="hand2", takefocus=True)

    def _link(self, parent: Any, text: str, action: Any, fg: str = TEAL) -> Any:
        return self.tk.Button(parent, text=text, font=(FONT, -13), command=action, bg=parent["bg"],
                              fg=fg, activeforeground=fg, activebackground=parent["bg"],
                              bd=0, relief="flat", cursor="hand2", padx=3, pady=0, takefocus=True,
                              highlightthickness=1, highlightcolor="#409FE6", highlightbackground=parent["bg"])

    def _build_ui(self) -> None:
        tk = self.tk
        self._build_header()
        self._build_metrics()
        body = tk.Frame(self.root, bg=CANVAS)
        body.pack(fill="both", expand=True, padx=18, pady=(14, 5))
        body.columnconfigure(0, weight=1, uniform="sides")
        body.columnconfigure(1, weight=1, uniform="sides")
        body.rowconfigure(0, minsize=320)
        body.rowconfigure(1, weight=1)
        body.rowconfigure(2, minsize=34)
        for index, build in enumerate((self._build_navigation, self._build_recording)):
            card = self.ttk.Frame(body, style="Panel.TFrame")
            card.grid(row=0, column=index, sticky="nsew", padx=(0, 7) if not index else (7, 0))
            card.grid_propagate(False)
            inner = tk.Frame(card, bg=PAPER)
            inner.place(x=18, y=12, relwidth=1, width=-36, relheight=1, height=-25)
            build(inner)
        self._build_log(body)
        footer = tk.Frame(body, bg=CANVAS)
        footer.grid(row=2, columnspan=2, sticky="ew")
        self.sync_lbl = self._label(footer, "正在读取状态", 12, MUTED)
        self.sync_lbl.pack(side="right")
        tk.Checkbutton(
            footer, text="停机或停录时接管旧脚本启动的同名会话及容器",
            variable=self.adopt_legacy_var, font=(FONT, -12), fg=MUTED, bg=CANVAS,
            activebackground=CANVAS, activeforeground=INK, selectcolor=PAPER,
            cursor="hand2", highlightbackground=CANVAS, highlightcolor=TEAL, bd=0,
        ).pack(side="left")

    def _build_header(self) -> None:
        tk = self.tk
        top = tk.Frame(self.root, bg=HEADER, height=106)
        top.pack(fill="x")
        # Clip the map decoration to the space between the title and Stop at small widths.
        terrain = tk.Frame(top, bg=HEADER)
        terrain.place(x=418, relwidth=1, width=-670, relheight=1)
        self._label(terrain, "", image=self._images["contours"]).place(relx=.5, x=-72, rely=.5, anchor="center")
        self._label(top, "", image=self._images["mark"]).place(x=22, rely=.5, anchor="w")
        self._label(top, "MPPI 导航控制台", 24, PAPER, True).place(x=88, y=20)
        self.phase_badge = self._label(top, "检查中", 13, MUTED, True, padx=10, pady=2)
        self.phase_badge.place(x=290, y=26)
        self.mode_lbl = self._label(top, "正在读取导航状态…", 13, "#BDCFD4", anchor="w")
        self.mode_lbl.place(x=89, y=61)
        self.btn_stop_all = self._button(
            top, "■   一键停止全部导航栈",
            lambda: self.controller.trigger_stop(adopt_legacy=self.adopt_legacy_var.get()), "Stop",
        )
        self.btn_stop_all.place(relx=1, x=-24, y=17, anchor="ne", width=218, height=48)
        self._label(top, "软件停机不能替代硬件急停", 12, "#D4E1E4").place(
            relx=1, x=-133, y=70, anchor="n")

    def _build_metrics(self) -> None:
        tk = self.tk
        bar = tk.Frame(self.root, bg=PAPER, height=78)
        bar.pack(fill="x")
        bar.grid_propagate(False)
        bar.rowconfigure(0, weight=1)
        self.metrics = {}
        for i, (key, title) in enumerate((
            ("nodes", "Nav2 节点"), ("odom", "定位消息时龄"), ("map", "高程图消息时龄"),
            ("pub", "速度发布者"), ("disk", "可用磁盘"),
        )):
            bar.columnconfigure(i, weight=1, uniform="metric")
            tile = tk.Frame(bar, bg=PAPER)
            tile.grid(row=0, column=i, sticky="nsew")
            if i:
                tk.Frame(tile, bg=LINE).place(width=1, height=38, anchor="w", rely=.5)
            self._label(tile, title, 13, MUTED).place(x=22, y=11)
            self.metrics[key] = self._label(tile, "—", 18, INK, True, anchor="w")
            self.metrics[key].place(x=22, y=33, relwidth=1, width=-26)
        tools = tk.Frame(bar, bg=PAPER, width=106)
        tools.grid(row=0, column=5, sticky="ns")
        self.refresh_btn = self._button(tools, "↻  刷新", self.controller.trigger_status_refresh)
        self.refresh_btn.place(width=83, height=34, y=10)
        self._link(tools, "状态详情", lambda: self._show_detail(self._diagnostics)).place(
            x=41, y=59, anchor="center")
        tk.Frame(self.root, bg=LINE, height=1).pack(fill="x")

    def _notice(self, parent: Any) -> Any:
        # Fixed two-line area. Full messages stay accessible in the non-modal log pane.
        label = self._label(parent, "", 13, MUTED, anchor="w", justify="left", padx=9, cursor="hand2")
        label.place(x=0, rely=1, anchor="sw", height=52, relwidth=1)
        label.bind("<Configure>", lambda e: label.configure(wraplength=max(100, e.width - 18)))
        label.bind("<Button-1>", lambda _: self._show_detail(label.full_text))
        return label

    def _build_navigation(self, parent: Any) -> None:
        self._label(parent, "导航模式", 18, INK, True).place(x=0, y=0)
        self._label(parent, "2D 暂未开放", 12, MUTED).place(relx=1, y=6, anchor="ne")
        self.tk.Frame(parent, bg=LINE).place(y=189, height=1, relwidth=1)
        for index, (key, title, image) in enumerate((
            ("height_obstacle", "高程障碍层", "obstacle"),
            ("height_jump", "高度跳变代价", "jump"),
        )):
            name = PROFILES[key].label
            y = 68 + index * 80
            self._label(parent, "", image=self._images[image]).place(x=0, y=y, anchor="w")
            self._label(parent, title, 17, INK, True).place(x=98, y=y - 26)
            self._label(parent, name, 13, MUTED).place(x=98, y=y + 3)
            btn = self._button(parent, "▶  启动", lambda mode=key: self.controller.trigger_start(mode), "Launch")
            btn.place(relx=1, y=y, anchor="e", width=94, height=42)
            if index:
                self.btn_start_hj = btn
            else:
                self.btn_start_ho = btn
        self._label(parent, "速度桥", 15, INK, True).place(x=0, y=215, anchor="w")
        self._label(parent, "52 → 42", 13, MUTED).place(x=61, y=215, anchor="w")
        self.bridge_badge = self._label(parent, "", 13, MUTED, True, padx=8, pady=2)
        self.bridge_badge.place(x=133, y=215, anchor="w")
        self.btn_bridge = self._button(parent, "开启桥接", self._toggle_bridge, "Soft")
        self.btn_bridge.place(relx=1, y=215, anchor="e", width=94, height=36)
        self.nav_banner_lbl = self._notice(parent)

    def _bridge_ready(self) -> bool:
        return bool(self._last_phase == "READY" and self._run_id and not self._status_detail
                    and not self._busy_state.get("start_busy") and not self._busy_state.get("stop_busy"))

    def _toggle_bridge(self) -> None:
        # An exit event may still be in the Tk queue. Never reinterpret a Close click as Start.
        if self._bridge_open_action:
            if self._bridge_ready():
                self.controller.bridge.start(self._run_id)
        else:
            self.controller.bridge.stop()
        self._reconcile_buttons()

    def _render_bridge(self) -> None:
        state, _, _ = self.controller.bridge.snapshot()
        text, tone, action = {
            "off": ("已关闭", "neutral", "开启桥接"),
            "starting": ("检查中", "info", "取消"),
            "arming": ("等待零速", "warn", "取消"),
            "on": ("● 转发中", "ok", "关闭桥接"),
            "stopping": ("关闭中", "warn", "请稍候"),
            "external": ("外部占用", "warn", "外部管理"),
            "error": ("已中断", "err", "重新开启"),
        }[state]
        fg, bg = TONES[tone]
        self.bridge_badge.configure(text=text, fg=fg, bg=bg)
        self._bridge_open_action = state in ("off", "error")
        enable = self._bridge_ready() if self._bridge_open_action else state not in ("external", "stopping")
        self._enable(self.btn_bridge, enable, action)
        self.btn_bridge.configure(style="Launch.TButton" if state == "on" else "Soft.TButton")

    def _build_recording(self, parent: Any) -> None:
        tk = self.tk
        self._label(parent, "录包与验包", 18, INK, True).place(x=0, y=0)
        self.rec_badge = self._label(parent, "检查中", 13, MUTED, True, padx=9, pady=2)
        self.rec_badge.place(relx=1, y=2, anchor="ne")
        self._label(parent, "包标签", 14, MUTED).place(y=59, anchor="w")
        outline = tk.Frame(parent, bg=PAPER, highlightthickness=1, highlightbackground="#BCCDD2")
        outline.place(x=59, y=41, height=36, relwidth=1, width=-59)
        self.tag_entry = tk.Entry(outline, textvariable=self.tag_var, font=(FONT, -14),
                                  fg=INK, bg=PAPER, bd=0, relief="flat", highlightthickness=0)
        self.tag_entry.pack(fill="both", expand=True, padx=8)
        self.tag_hint = self._label(parent, "选填，例如 stairs_01", 13, "#687E88", cursor="xterm")
        self.tag_hint.bind("<Button-1>", lambda _: self.tag_entry.focus_set())
        def toggle_hint(*_: Any) -> None:
            focused = self.root.focus_get() == self.tag_entry
            outline.configure(highlightbackground=TEAL if focused else "#BCCDD2")
            if self.tag_var.get() or focused:
                self.tag_hint.place_forget()
            else:
                self.tag_hint.place(x=68, y=59, anchor="w")
        self.tag_entry.bind("<FocusIn>", toggle_hint)
        self.tag_entry.bind("<FocusOut>", toggle_hint)
        self.tag_var.trace_add("write", toggle_hint)
        toggle_hint()
        self.btn_rec_start = self._button(parent, "●  开始录包",
            lambda: self.controller.trigger_record_start(tag=self.tag_var.get().strip()), "Soft")
        self.btn_rec_start.place(y=88, height=40, relwidth=.5, width=-5)
        self.btn_rec_stop = self._button(parent, "停录并验包",
            lambda: self.controller.trigger_record_stop(adopt_legacy=self.adopt_legacy_var.get()))
        self.btn_rec_stop.place(relx=.5, x=5, y=88, height=40, relwidth=.5, width=-5)

        self.tiles = []
        for i, title in enumerate(("文件完整性", "数据可分析性", "异常快检")):
            tile = tk.Frame(parent, bg=CANVAS)
            tile.place(relx=i/3, x=i*3, y=142, relwidth=1/3, width=-6, height=66)
            head = self._label(tile, title, 12, MUTED)
            head.pack(fill="x", pady=(5, 0))
            value = self._label(tile, "待检", 16, INK, True)
            value.pack(fill="x")
            self.tiles.append((tile, head, value))
        self.col_file_lbl, self.col_data_lbl, self.col_anom_lbl = [t[2] for t in self.tiles]
        self.bag_report_path_lbl = self._label(parent, "尚无验包报告", 12, MUTED, anchor="w")
        self.bag_report_path_lbl.place(y=214, relwidth=1, width=-50)
        self.report_link = self._link(parent, "详情", lambda: self._show_detail(self._report_detail))
        self.rec_banner_lbl = self._notice(parent)
        self._apply_bag_report_none({"label": "待检", "path_text": "尚无验包报告"})

    def _build_log(self, body: Any) -> None:
        tk = self.tk
        box = tk.Frame(body, bg=CONSOLE)
        box.grid(row=1, columnspan=2, sticky="nsew", pady=(14, 0))
        bar = tk.Frame(box, bg=CONSOLE, padx=16, height=40)
        bar.pack(fill="x")
        bar.pack_propagate(False)
        self._label(bar, ">_", 17, "#65D6C1", True).pack(side="left", padx=(0, 9))
        self._label(bar, "运行日志", 15, PAPER, True).pack(side="left")
        for title, action in (("清空显示", self._clear_log), ("复制日志", self._copy_log)):
            self._link(bar, title, action, "#CDDEE4").pack(side="right", padx=(14, 0))
        self._label(bar, str(self.controller.store.logs_dir), 12, "#A5BBC3").pack(side="left", padx=15)
        tk.Frame(bar, bg="#30464F").place(x=-16, rely=1, y=-1, height=1, relwidth=1, width=32)
        self.log_box = tk.Text(box, font=("Ubuntu Mono", -15), bg=CONSOLE, fg="#DBE7EA", bd=0,
                               padx=16, pady=6, height=1, width=1, state="disabled", highlightthickness=0,
                               wrap="char", spacing3=3, selectbackground="#2B6576")
        style = self.ttk.Style(self.root)
        style.layout("Panel.Vertical.TScrollbar", [("Vertical.Scrollbar.trough", {
            "sticky": "ns", "children": [("Vertical.Scrollbar.thumb", {"sticky": "nswe"})]
        })])
        style.configure("Panel.Vertical.TScrollbar", width=10, arrowsize=10, borderwidth=0,
                        relief="flat", troughcolor=CONSOLE, background="#48616A")
        scroll = self.ttk.Scrollbar(box, orient="vertical", command=self.log_box.yview,
                                    style="Panel.Vertical.TScrollbar")
        def scroll_range(first: str, last: str) -> None:
            if float(first) <= 0 and float(last) >= 1:
                scroll.pack_forget()
            elif not scroll.winfo_manager():
                scroll.pack(side="right", fill="y", before=self.log_box)
            scroll.set(first, last)
        self.log_box.configure(yscrollcommand=scroll_range)
        self.log_box.pack(fill="both", expand=True)
        # On very short displays reclaim the log toolbar before sacrificing log content.
        def fit_console(event: Any) -> None:
            if event.height < 82:
                bar.pack_forget()
            elif not bar.winfo_manager():
                bar.pack(fill="x", before=scroll if scroll.winfo_manager() else self.log_box)
        box.bind("<Configure>", fit_console)
        for tag, color in (("time", "#91AAB4"), ("err", "#FFADB3"), ("warn", "#FFD18D"),
                           ("ok", "#7FE6CB"), ("detail", "#9EDAF5")):
            self.log_box.tag_configure(tag, foreground=color)

    def _append_log(self, text: str) -> None:
        log = self.log_box
        at_bottom = log.yview()[1] >= .98
        tag = ""
        if any(k in text for k in ("[ERROR]", "[WARN/FAULT]", "[EXCEPTION]", "停控未核实", "故障锁存", "异常]")):
            tag = "err"
        elif any(k in text for k in ("[ATTENTION]", "预检未通过", "未就绪")):
            tag = "warn"
        elif "[OK]" in text:
            tag = "ok"
        elif any(k in text for k in ("[停机结果-", "[停机分段耗时]", "[后台自动验包完成]", "[详情]")):
            tag = "detail"
        log.configure(state="normal")
        if text.startswith("[") and text[3:4] == ":" and text[9:10] == "]":
            log.insert("end", text[:10] + "  ", "time")
            text = text[10:].lstrip()
        log.insert("end", text + "\n", (tag,) if tag else ())
        if int(log.index("end-1c").split(".")[0]) > 2500:
            log.delete("1.0", "251.0")
        if at_bottom:
            log.see("end")
        log.configure(state="disabled")

    def _show_detail(self, text: str) -> None:
        if text:
            self._append_log(f"[{_ts_hms()}] [详情] {text}")
            self.log_box.see("end")

    def _copy_log(self) -> None:
        self.root.clipboard_clear()
        self.root.clipboard_append(self.log_box.get("1.0", "end-1c"))

    def _clear_log(self) -> None:
        self.log_box.configure(state="normal")
        self.log_box.delete("1.0", "end")
        self.log_box.configure(state="disabled")

    def _apply_nav_banner(self, payload: Dict[str, Any]) -> None:
        self._nav_message = payload
        self._render_notices()

    def _apply_rec_banner(self, payload: Dict[str, Any]) -> None:
        self._rec_message = payload
        self._rec_check_pending = "录包已启动" in str(payload.get("text"))
        self._reconcile_buttons()

    def _notice_text(self, label: Any, tone: str, text: str) -> None:
        label.full_text = text
        if "回撤部分未退出" in text:
            text = "回撤未完成，仍有受管资源。请立即点击「一键停止全部导航栈」重试。"
        elif "停控未核实" in text and "0残留" in text:
            text = "进程已退出，停控未核实。请确认现场后再次点击全停复核。"
        elif "完成" in text and "文件=" in text:
            text = "验包已完成，分项结论见上方。点击「详情」查看报告摘要。"
            if tone == "ok":
                tone = "neutral"
        elif len(text) > 44:
            text = text[:35] + "… 点击展开"
        fg, bg = TONES.get(tone, TONES["neutral"])
        label.configure(text=text, fg=fg, bg=bg)

    def _render_notices(self) -> None:
        nav, rec = self._nav_message, self._rec_message
        bridge, _, detail = self.controller.bridge.snapshot()
        if self._busy_state.get("stop_busy") or self._last_phase == "STOPPING":
            self._notice_text(self.nav_banner_lbl, "warn", "正在停止全部导航栈，等待停控和进程退出核验。")
        elif nav and nav.get("level") in ("err", "warn"):
            self._notice_text(self.nav_banner_lbl, nav["level"], nav["text"])
        elif self._status_detail:
            self._notice_text(self.nav_banner_lbl, "err", self._status_detail)
        elif self._busy_state.get("start_busy") or self._last_phase == "STARTING":
            self._notice_text(self.nav_banner_lbl, "info", "正在启动并检查节点及话题，详细进度见下方日志。")
        elif self._last_phase == "READY":
            tone, message = {
                "off": ("ok", "本机导航已就绪。需要向底盘发送 /cmd_vel 时开启速度桥。"),
                "starting": ("info", "检查本机导航和 TITA 热点，准备直接开启 52 → 42 转发。"),
                "arming": ("info", "正在等待 52 域连续零速，通过后直接向 42 域发布 /cmd_vel。"),
                "on": ("ok", f"正在直接向 42 域发布 /cmd_vel（{detail or '底盘随时可读取'}）。"),
                "external": ("warn", "其他面板或终端正在管理速度桥，请在原窗口查看。"),
                "stopping": ("info", "正在关闭速度桥，本机导航保持运行。"),
                "error": ("err", f"速度桥未转发，{detail}"),
            }[bridge]
            self._notice_text(self.nav_banner_lbl, tone, message)
        elif self._last_phase == "FAULT":
            self._notice_text(self.nav_banner_lbl, "err", "故障已锁存，请确认现场后点击全停复核。")
        elif self._last_phase == "IDLE":
            self._notice_text(self.nav_banner_lbl, "neutral", "导航在本机 52 域运行。速度桥需在就绪后单独开启。")
        else:
            self._notice_text(self.nav_banner_lbl, "neutral", "请查看当前导航状态及运行日志。")
        if self._busy_state.get("rec_busy"):
            self._notice_text(self.rec_banner_lbl, "info", "正在处理录包请求，详细进度见下方日志。")
        elif self._rec_check_pending:
            self._notice_text(self.rec_banner_lbl, "info", "已发出录包请求，正在核对录包进程。")
        elif self._rec_recoverable:
            self._notice_text(self.rec_banner_lbl, "warn", "录包进程已退出，请点击「收尾并验包」检查已有数据。")
        elif self._rec_unclaimed:
            self._notice_text(self.rec_banner_lbl, "warn", "检测到外部录包。如需接管，请勾选窗口底部的接管选项。")
        elif rec and rec.get("level") in ("err", "warn"):
            self._notice_text(self.rec_banner_lbl, rec["level"], rec["text"])
        elif self._rec_verified:
            self._notice_text(self.rec_banner_lbl, "ok", "正在录包。停录会自动验包，导航继续运行。")
        elif rec and "录包已启动" not in str(rec.get("text")):
            self._notice_text(self.rec_banner_lbl, rec["level"], rec["text"])
        elif self._last_phase == "READY" and self._status_detail:
            self._notice_text(self.rec_banner_lbl, "warn", "当前状态需核实，开始录包时将重新检查必录话题。")
        elif self._last_phase == "READY":
            self._notice_text(self.rec_banner_lbl, "neutral", "可以开始录包。停录后自动检查文件、数据和异常。")
        else:
            self._notice_text(self.rec_banner_lbl, "neutral", "导航就绪后可开始录包。停录后自动验包。")

    def _apply_status(self, data: Dict[str, Any]) -> None:
        st, live, ros = (data.get(k) or {} for k in ("persisted_state", "live", "ros"))
        self._last_phase = str(st.get("phase") or "UNKNOWN")
        self._last_profile = str(st.get("profile") or "")
        self._run_id = str(st.get("run_id") or "")
        mode = PROFILES.get(self._last_profile)
        domain = ros.get("ros_domain_id") or st.get("ros_domain_id") or "—"
        if ros.get("ros_localhost_only") == "1":
            domain = f"{domain}（仅本机）"
        rmw = str(ros.get("rmw_implementation") or "—").replace("rmw_cyclonedds_cpp", "Cyclone DDS").replace("rmw_fastrtps_cpp", "Fast DDS")
        self.mode_lbl.configure(text=f"{mode.label if mode else '未选择模式'}    /    ROS 域 {domain}    /    {rmw}")
        self._rec_verified = bool(live.get("recorder_instance_verified"))
        if self._rec_check_pending and not self._rec_verified:
            self._rec_message = {"level": "warn", "text": "录包进程未核实，请检查录包状态与日志。"}
        self._rec_check_pending = False
        self._rec_recoverable = bool(live.get("recorder_recoverable"))
        self._rec_unclaimed = bool(live.get("recorder_unclaimed"))
        ok = bool(ros.get("probe_ok"))
        lc = ros.get("lifecycle_states") or {}
        pubs = ros.get("cmd_vel_publishers") or []
        names = [str(p.get("node") or "?") for p in pubs]
        active = sum(lc.get(node) == "active" for node in CORE_LIFECYCLE_NODES)
        total = len(CORE_LIFECYCLE_NODES)
        self.metrics["nodes"].configure(text=f"{active} / {total} 激活" if ok and lc else "—",
                                       fg=TEAL if ok and lc and active == total else INK)
        self.metrics["pub"].configure(text=f"{len(pubs)} 个" if ok else "—",
                                      fg=TONES["err"][0] if len(pubs) > 1 else INK)
        self.metrics["disk"].configure(text=f"{live.get('disk_free_gb', '—')} GB")
        for key, topic in (("odom", "/aft_mapped_to_init"), ("map", "/elevation_mapping_node/elevation_map")):
            sample = (ros.get("topic_freshness") or {}).get(topic, {})
            if not ok or not sample:
                value, color = "—", MUTED
            elif sample.get("fresh"):
                age = sample.get("age_s")
                value, color = (f"{age*1000:.0f} ms" if isinstance(age, (int, float)) else "新鲜"), TEAL
            else:
                value = {"no_messages": "无数据", "future_header_stamp": "时间异常",
                         "receipt_only_no_header": "无时间戳"}.get(sample.get("basis"), "已过期" if sample.get("messages") else "无数据")
                color = MUTED if self._last_phase == "IDLE" else TONES["warn"][0]
            self.metrics[key].configure(text=value, fg=color)

        problems = []
        if st.get("fault_reason"):
            problems.append("故障锁存：" + str(st["fault_reason"]))
        if not ok:
            problems.append("ROS 探针异常：" + str(ros.get("error") or "未取得状态"))
        if len(names) > 1 or (names and names[0] != EXPECTED_CMD_VEL_PUBLISHER):
            problems.append("速度发布者需核对：" + ", ".join(names))
        if self._last_phase == "READY" and ok:
            if not names:
                problems.append("未检测到速度发布者")
            if active != total:
                problems.append("Nav2 节点未全部激活")
            for topic, sample in (ros.get("topic_freshness") or {}).items():
                if not sample.get("fresh"):
                    problems.append("请检查话题 " + topic)
        if live.get("unclaimed_resources"):
            problems.append("外部未认领资源：" + ", ".join(live["unclaimed_resources"]))
        self._status_detail = "；".join(problems)
        details = [
            self._status_detail, self.mode_lbl["text"],
            "Nav2  " + (", ".join(f"{k}={v}" for k, v in lc.items()) or "无节点数据"),
            "/cmd_vel  " + (", ".join(names) or ("无发布者" if ok else "未知")),
        ]
        for topic, sample in (ros.get("topic_freshness") or {}).items():
            details.append(f"{topic}  消息数 {sample.get('messages', '—')}    "
                           f"时龄 {sample.get('age_s')} s    {sample.get('basis', '—')}")
        self._diagnostics = "\n".join(d for d in details if d)
        self.sync_lbl.configure(text=f"状态更新于  {_ts_hms()}")
        self._reconcile_buttons()

    def _verdict(self, tile: Any, title: str, tone: str) -> None:
        frame, head, value = tile
        fg, bg = TONES[tone]
        frame.configure(bg=bg)
        head.configure(bg=bg, fg=fg)
        value.configure(text=title, fg=fg, bg=bg)

    def _report_path(self, title: str, detail: str = "") -> None:
        self._report_detail = detail
        self.bag_report_path_lbl.configure(text=title)
        if detail:
            self.report_link.place(relx=1, y=211, anchor="ne")
        else:
            self.report_link.place_forget()

    def _apply_bag_report_none(self, info: Dict[str, Any]) -> None:
        label = str(info.get("label") or "未生成")
        for tile in self.tiles:
            self._verdict(tile, "待停录" if "录包中" in label else label, "neutral")
        path = str(info.get("path_text") or "未生成验包报告")
        self._report_path("录制目录  " + Path(path).name if "/" in path else path, path if "/" in path else "")

    def _apply_bag_report_pending(self, info: Dict[str, Any], *, timed_out: bool = False) -> None:
        for tile in self.tiles:
            self._verdict(tile, "待核实" if timed_out else "验包中", "warn" if timed_out else "info")
        self._report_path("后台验包超时，请查看报告文件" if timed_out else "正在落盘并检查录包…",
                          str(info.get("report_path") or info.get("bag_dir") or ""))

    def _apply_bag_report(self, report: BagVerificationReport) -> None:
        path = Path(report.bag_dir)
        details = [str(path / "bag_check_report.json")]
        for tile, column in zip(self.tiles, (report.file_integrity, report.data_analyzability, report.anomaly_scan)):
            self._verdict(tile, *VERDICTS.get(column.verdict, ("未知", "warn")))
            details.append(f"{tile[1]['text']}  {column.verdict}  {column.summary}")
        self._report_path("最近验包  " + path.name, "\n".join(details))

    @staticmethod
    def _enable(btn: Any, enabled: bool, text: str) -> None:
        btn.configure(state="normal" if enabled else "disabled",
                      cursor="hand2" if enabled else "arrow", text=text)

    def _reconcile_buttons(self) -> None:
        starting = self._busy_state.get("start_busy")
        stopping = self._busy_state.get("stop_busy")
        recording_busy = self._busy_state.get("rec_busy")
        phase = "STOPPING" if stopping else "STARTING" if starting else self._last_phase
        label, tone = PHASES.get(phase, ("检查中", "neutral"))
        if self._status_detail and phase == "READY":
            label, tone = "待核实", "warn"
        fg, bg = TONES[tone]
        self.phase_badge.configure(text=f"●  {label}", fg=fg, bg=bg)
        for key, btn in (("height_obstacle", self.btn_start_ho), ("height_jump", self.btn_start_hj)):
            active = phase == "READY" and key == self._last_profile
            self._enable(btn, phase == "IDLE", "运行中" if active else "▶  启动")
        self._render_bridge()
        if self._rec_check_pending:
            rec, tone = "核实中", "info"
        elif self._rec_verified:
            rec, tone = "●  录包中", "ok"
        elif self._rec_recoverable:
            rec, tone = "待收尾", "warn"
        elif self._rec_unclaimed:
            rec, tone = "外部录包", "warn"
        else:
            rec, tone = ("检查中" if phase == "UNKNOWN" else "未录包"), "neutral"
        fg, bg = TONES[tone]
        self.rec_badge.configure(text=rec, fg=fg, bg=bg)
        adopt = self.adopt_legacy_var.get() and self._rec_unclaimed
        can_start = (phase == "READY" and not recording_busy and not self._rec_check_pending and not self._rec_verified
                     and not self._rec_recoverable and not self._rec_unclaimed)
        self._enable(self.btn_rec_start, can_start, "●  开始录包")
        can_stop = not recording_busy and (self._rec_verified or self._rec_recoverable or adopt)
        action = "收尾并验包" if self._rec_recoverable else "接管停录并验包" if adopt else "停录并验包"
        self._enable(self.btn_rec_stop, can_stop, "处理中…" if recording_busy else action)
        self._enable(self.refresh_btn, not self._busy_state.get("status_busy"),
                     "刷新中…" if self._busy_state.get("status_busy") else "↻  刷新")
        # Stop is independent of navigation, probe and recorder busy states. Never disable it.
        self._render_notices()

    def _apply_busy(self, busy: Dict[str, bool]) -> None:
        # Once a transition completes, don't re-enable actions from the pre-transition snapshot.
        for key in ("stop_busy", "start_busy"):
            if self._busy_state.get(key) and not busy.get(key):
                self._last_phase = "UNKNOWN"
        self._busy_state = dict(busy)
        self._reconcile_buttons()

    def _on_close(self) -> None:
        self._closing = True
        self.controller.bridge.stop()
        for job in (self._poll_job, self._status_job):
            if job is not None:
                try:
                    self.root.after_cancel(job)
                except Exception:
                    pass
        self.root.destroy()

    def _schedule_queue_poll(self) -> None:
        if self._closing:
            return
        try:
            for _ in range(48):  # Yield to UI input during a burst of logs.
                kind, payload = self.controller.events.get_nowait()
                if kind == "log":
                    self._append_log(str(payload))
                    if "[状态刷新异常]" in str(payload):
                        self._status_detail = "状态刷新失败，请重新刷新。"
                        self._diagnostics = str(payload)
                        self._reconcile_buttons()
                elif kind == "bridge":
                    self._reconcile_buttons()
                elif kind == "nav_banner":
                    self._apply_nav_banner(payload)
                elif kind == "rec_banner":
                    self._apply_rec_banner(payload)
                elif kind == "status":
                    self._apply_status(payload)
                elif kind == "bag_report_none":
                    self._apply_bag_report_none(payload)
                elif kind == "bag_report_pending":
                    self._apply_bag_report_pending(payload, timed_out=False)
                elif kind == "bag_report_pending_timeout":
                    self._apply_bag_report_pending(payload, timed_out=True)
                elif kind == "bag_report":
                    self._apply_bag_report(payload)
                elif kind == "busy":
                    self._apply_busy(payload)
        except queue.Empty:
            pass
        if not self._closing:
            self._poll_job = self.root.after(100, self._schedule_queue_poll)

    def _schedule_periodic_status(self) -> None:
        if self._closing:
            return
        self.controller.trigger_status_refresh(skip_if_transitioning=True)
        if not self._closing:
            self._status_job = self.root.after(5000, self._schedule_periodic_status)

    def run(self) -> int:
        self._append_log(f"[{_ts_hms()}] 控制台已打开，正在读取导航和录包状态。")
        self.root.mainloop()
        return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="nav_panel", description="MPPI 导航与录包单窗口控制面板")
    parser.add_argument("--project-root", default=None)
    parser.add_argument("--state-dir", default=None)
    parser.add_argument("--readiness-timeout", type=float, default=60.0)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    project_root = (
        Path(args.project_root).resolve()
        if args.project_root
        else Path(__file__).resolve().parents[2]
    )
    store = StateStore(args.state_dir)
    controller = PanelController(
        project_root, store, readiness_timeout_s=args.readiness_timeout
    )
    app = NavControlPanelApp(controller)
    return app.run()


if __name__ == "__main__":
    sys.exit(main())
