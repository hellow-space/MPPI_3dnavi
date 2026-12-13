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
from .models import BagVerificationReport, ColumnReport, PROFILES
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


# Unified Light Industrial Workstation palette (restrained: neutral surfaces + 1 slate-blue primary + 1 danger red)
UI_PALETTE: Dict[str, str] = {
    "canvas": "#F3F5F8",
    "card": "#FFFFFF",
    "card_border": "#D8E0EA",
    "divider": "#E5EAF1",
    "header_bg": "#111827",
    "header_fg": "#F8FAFC",
    "header_muted": "#CBD5E1",
    "telemetry_bg": "#E9EEF5",
    "ink_primary": "#0F172A",
    "ink_secondary": "#334155",
    "ink_muted": "#475569",
    "primary_bg": "#1E3A5F",
    "primary_hover": "#2B4C7E",
    "primary_active": "#162B47",
    "primary_disabled_bg": "#94A3B8",
    "secondary_bg": "#FFFFFF",
    "secondary_hover": "#F1F5F9",
    "secondary_active": "#E2E8F0",
    "secondary_border": "#CBD5E1",
    "danger_bg": "#DC2626",
    "danger_hover": "#B91C1C",
    "danger_active": "#991B1B",
    "danger_text": "#991B1B",
    "focus_ring": "#2563EB",
    "console_bg": "#0F172A",
    "console_fg": "#E2E8F0",
    "console_err": "#FCA5A5",
    "console_warn": "#FCD34D",
    "console_stop": "#93C5FD",
}


def _banner_style(level: str) -> tuple[str, str, str]:
    mapping = {
        "ok": ("#065F46", "#ECFDF5", "#A7F3D0"),
        "info": ("#1E40AF", "#EFF6FF", "#BFDBFE"),
        "warn": ("#92400E", "#FFFBEB", "#FDE68A"),
        "err": ("#991B1B", "#FEF2F2", "#FECACA"),
    }
    return mapping.get(level, ("#475569", "#F8FAFC", "#E2E8F0"))


def _verdict_style(verdict: str) -> tuple[str, str, str]:
    """Returns (fg, bg, border) using low-saturation tinted surfaces with dark high-contrast ink."""
    mapping = {
        "PASS": ("#065F46", "#ECFDF5", "#A7F3D0"),
        "WARN": ("#92400E", "#FFFBEB", "#FDE68A"),
        "INDETERMINATE": ("#1E40AF", "#EFF6FF", "#BFDBFE"),
        "FAIL": ("#991B1B", "#FEF2F2", "#FECACA"),
    }
    return mapping.get(verdict, ("#334155", "#F1F5F9", "#CBD5E1"))


def _phase_style(phase: str) -> tuple[str, str, str]:
    """Returns (fg, bg, border) for persisted stack phase pills."""
    mapping = {
        "IDLE": ("#334155", "#F1F5F9", "#CBD5E1"),
        "STARTING": ("#92400E", "#FFFBEB", "#FDE68A"),
        "READY": ("#065F46", "#ECFDF5", "#A7F3D0"),
        "STOPPING": ("#991B1B", "#FEF2F2", "#FECACA"),
        "FAULT": ("#991B1B", "#FEF2F2", "#FECACA"),
    }
    return mapping.get(phase, ("#334155", "#F1F5F9", "#CBD5E1"))


class NavControlPanelApp:
    """Clean Light-Industrial single-window Tkinter control panel (pure view over PanelController)."""

    def __init__(self, controller: PanelController) -> None:
        import tkinter as tk
        from tkinter import scrolledtext, ttk

        self.tk = tk
        self.ttk = ttk
        self.controller = controller
        self.root = tk.Tk()
        self.root.title("MPPI 导航与录包控制面板")
        self.root.geometry("880x760")
        self.root.minsize(760, 660)
        self.root.configure(bg=UI_PALETTE["canvas"])

        self.adopt_legacy_var = tk.BooleanVar(value=False)
        self.tag_var = tk.StringVar(value="")

        # Strict UI button state machine inputs (reconciled from BOTH busy + live status!)
        self._busy_state: Dict[str, bool] = {
            "start_busy": False,
            "stop_busy": False,
            "rec_busy": False,
            "status_busy": False,
        }
        self._last_phase: str = "IDLE"
        self._rec_verified: bool = False
        self._rec_recoverable: bool = False
        self._rec_unclaimed: bool = False

        self._build_ui(scrolledtext)
        self.adopt_legacy_var.trace_add("write", lambda *_: self._reconcile_buttons())
        self._reconcile_buttons()
        self._closing = False
        self._poll_job: Optional[str] = None
        self._status_job: Optional[str] = None
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._schedule_queue_poll()
        self.controller.trigger_status_refresh()
        self._status_job = self.root.after(5000, self._schedule_periodic_status)

    def _make_card(self, parent: Any, *, pady: tuple[int, int] = (0, 12)) -> Any:
        tk = self.tk
        outer = tk.Frame(
            parent,
            bg=UI_PALETTE["card"],
            highlightthickness=1,
            highlightbackground=UI_PALETTE["card_border"],
            highlightcolor=UI_PALETTE["card_border"],
            bd=0,
        )
        outer.pack(fill=tk.X, pady=pady)
        inner = tk.Frame(outer, bg=UI_PALETTE["card"], padx=16, pady=10)
        inner.pack(fill=tk.BOTH, expand=True)
        return outer, inner

    def _bind_hover(self, btn: Any, normal_bg: str, hover_bg: str) -> None:
        def _on_enter(_evt: Any) -> None:
            if str(btn.cget("state")) != "disabled":
                btn.configure(bg=hover_bg)

        def _on_leave(_evt: Any) -> None:
            if str(btn.cget("state")) != "disabled":
                btn.configure(bg=normal_bg)

        btn.bind("<Enter>", _on_enter)
        btn.bind("<Leave>", _on_leave)

    def _make_flat_button(
        self,
        parent: Any,
        *,
        text: str,
        command: Any,
        bg: str,
        hover_bg: str,
        active_bg: str,
        fg: str,
        border_color: str,
        font: tuple[Any, ...],
        padx: int = 14,
        pady: int = 10,
    ) -> Any:
        tk = self.tk
        btn = tk.Button(
            parent,
            text=text,
            font=font,
            bg=bg,
            fg=fg,
            activebackground=active_bg,
            activeforeground=fg,
            disabledforeground="#94A3B8",
            relief=tk.FLAT,
            bd=0,
            highlightthickness=1,
            highlightbackground=border_color,
            highlightcolor=UI_PALETTE["focus_ring"],
            takefocus=1,
            cursor="hand2",
            padx=padx,
            pady=pady,
            command=command,
        )
        self._bind_hover(btn, bg, hover_bg)
        return btn

    def _build_ui(self, scrolledtext: Any) -> None:
        tk = self.tk
        P = UI_PALETTE
        ui_font = "Sans"
        mono_font = "Ubuntu Mono"

        # 1. Top dark industrial status bar
        top = tk.Frame(self.root, bg=P["header_bg"], padx=18, pady=11)
        top.pack(fill=tk.X)

        tk.Label(
            top,
            text="MPPI 导航控制面板",
            font=(ui_font, 12, "bold"),
            fg=P["header_fg"],
            bg=P["header_bg"],
        ).pack(side=tk.LEFT)

        self.phase_badge = tk.Label(
            top,
            text="阶段: 检查中",
            font=(ui_font, 9, "bold"),
            fg="#334155",
            bg="#F1F5F9",
            padx=10,
            pady=3,
            highlightthickness=1,
            highlightbackground="#CBD5E1",
        )
        self.phase_badge.pack(side=tk.LEFT, padx=(14, 10))

        self.mode_lbl = tk.Label(
            top, text="模式: 无", font=(ui_font, 9), fg=P["header_fg"], bg=P["header_bg"]
        )
        self.mode_lbl.pack(side=tk.LEFT, padx=(0, 12))

        self.rec_badge = tk.Label(
            top,
            text="○ 未录包",
            font=(ui_font, 9, "bold"),
            fg="#334155",
            bg="#E2E8F0",
            padx=9,
            pady=2,
            highlightthickness=1,
            highlightbackground="#CBD5E1",
        )
        self.rec_badge.pack(side=tk.LEFT)

        self.refresh_btn = self._make_flat_button(
            top,
            text="刷新状态",
            command=self.controller.trigger_status_refresh,
            bg="#1F2937",
            hover_bg="#374151",
            active_bg="#4B5563",
            fg=P["header_fg"],
            border_color="#374151",
            font=(ui_font, 9),
            padx=11,
            pady=4,
        )
        self.refresh_btn.pack(side=tk.RIGHT)

        self.disk_lbl = tk.Label(
            top, text="磁盘: -- GB", font=(ui_font, 9), fg=P["header_muted"], bg=P["header_bg"]
        )
        self.disk_lbl.pack(side=tk.RIGHT, padx=(0, 12))

        # Fixed-height live ROS telemetry strip (never grows vertically to shift the STOP button!)
        sub_info = tk.Frame(
            self.root,
            bg=P["telemetry_bg"],
            height=32,
            highlightthickness=1,
            highlightbackground=P["card_border"],
        )
        sub_info.pack(fill=tk.X)
        sub_info.pack_propagate(False)
        self.live_detail_lbl = tk.Label(
            sub_info,
            text="正在读取 ROS 域与受管状态...",
            font=(ui_font, 9),
            fg=P["ink_secondary"],
            bg=P["telemetry_bg"],
            anchor="w",
            padx=18,
        )
        self.live_detail_lbl.pack(fill=tk.BOTH, expand=True)

        # Main scrollable-priority vertical stack (log card absorbs height changes; controls never vanish)
        body = tk.Frame(self.root, bg=P["canvas"], padx=16, pady=12)
        body.pack(fill=tk.BOTH, expand=True)

        # 2. Card 1: Navigation Stack Launch + Dedicated Fixed STOP Section
        _, nav_card = self._make_card(body, pady=(0, 12))

        nav_hdr = tk.Frame(nav_card, bg=P["card"])
        nav_hdr.pack(fill=tk.X, pady=(0, 10))
        tk.Label(
            nav_hdr,
            text="导航栈控制",
            font=(ui_font, 10, "bold"),
            fg=P["ink_primary"],
            bg=P["card"],
        ).pack(side=tk.LEFT)
        tk.Label(
            nav_hdr,
            text="2D 导航：待冷启动验收（当前禁用）",
            font=(ui_font, 9),
            fg=P["ink_muted"],
            bg=P["card"],
        ).pack(side=tk.RIGHT)

        # Two equal-width side-by-side 2.5D mode buttons (UNIFIED slate-blue primary style!)
        launch_row = tk.Frame(nav_card, bg=P["card"])
        launch_row.pack(fill=tk.X)
        launch_row.columnconfigure(0, weight=1, uniform="launch")
        launch_row.columnconfigure(1, weight=1, uniform="launch")

        self.btn_start_ho = self._make_flat_button(
            launch_row,
            text="▶  启动 2.5D HeightObstacle\n高程障碍层 · standard 定位",
            command=lambda: self.controller.trigger_start("height_obstacle"),
            bg=P["primary_bg"],
            hover_bg=P["primary_hover"],
            active_bg=P["primary_active"],
            fg="#FFFFFF",
            border_color=P["primary_bg"],
            font=(ui_font, 10, "bold"),
            padx=14,
            pady=11,
        )
        self.btn_start_ho.grid(row=0, column=0, sticky="ew", padx=(0, 7))

        self.btn_start_hj = self._make_flat_button(
            launch_row,
            text="▶  启动 2.5D HeightJump\n高度跳变代价 · standard 定位",
            command=lambda: self.controller.trigger_start("height_jump"),
            bg=P["primary_bg"],
            hover_bg=P["primary_hover"],
            active_bg=P["primary_active"],
            fg="#FFFFFF",
            border_color=P["primary_bg"],
            font=(ui_font, 10, "bold"),
            padx=14,
            pady=11,
        )
        self.btn_start_hj.grid(row=0, column=1, sticky="ew", padx=(7, 0))

        # Dedicated >=22px visual isolation before the SOLE red STOP button (anti-misclick!)
        tk.Frame(nav_card, bg=P["divider"], height=1).pack(fill=tk.X, pady=(14, 12))

        self.btn_stop_all = self._make_flat_button(
            nav_card,
            text="■  一键停止全部导航栈",
            command=lambda: self.controller.trigger_stop(
                adopt_legacy=self.adopt_legacy_var.get()
            ),
            bg=P["danger_bg"],
            hover_bg=P["danger_hover"],
            active_bg=P["danger_active"],
            fg="#FFFFFF",
            border_color=P["danger_bg"],
            font=(ui_font, 11, "bold"),
            padx=16,
            pady=13,
        )
        self.btn_stop_all.pack(fill=tk.X)

        stop_meta = tk.Frame(nav_card, bg=P["card"])
        stop_meta.pack(fill=tk.X, pady=(6, 0))
        tk.Label(
            stop_meta,
            text="随时可点 · 最高优先级 · 无二次确认 · 启动中也可立即中止",
            font=(ui_font, 8),
            fg=P["ink_muted"],
            bg=P["card"],
        ).pack(side=tk.LEFT)
        tk.Label(
            stop_meta,
            text="软件停机，非硬件急停",
            font=(ui_font, 9, "bold"),
            fg=P["danger_text"],
            bg=P["card"],
        ).pack(side=tk.RIGHT)

        # Persistent fixed-height navigation feedback banner (never shifts STOP or gets wiped by 5s refresh!)
        nav_banner_box = tk.Frame(nav_card, bg=P["card"], height=28)
        nav_banner_box.pack(fill=tk.X, pady=(8, 0))
        nav_banner_box.pack_propagate(False)
        b_fg, b_bg, b_bd = _banner_style("neutral")
        self.nav_banner_lbl = tk.Label(
            nav_banner_box,
            text="导航状态：待机（点击上方按钮启动 2.5D 导航栈）",
            font=(ui_font, 8, "bold"),
            fg=b_fg,
            bg=b_bg,
            anchor="w",
            padx=8,
            highlightthickness=1,
            highlightbackground=b_bd,
        )
        self.nav_banner_lbl.pack(fill=tk.BOTH, expand=True)

        # 3. Card 2: Recording & 3-Column Automated Bag Verification
        _, rec_card = self._make_card(body, pady=(0, 12))

        rec_hdr = tk.Frame(rec_card, bg=P["card"])
        rec_hdr.pack(fill=tk.X, pady=(0, 8))
        tk.Label(
            rec_hdr,
            text="托管录包与三栏体检",
            font=(ui_font, 10, "bold"),
            fg=P["ink_primary"],
            bg=P["card"],
        ).pack(side=tk.LEFT)
        self.rec_card_status_lbl = tk.Label(
            rec_hdr,
            text="○ 待机",
            font=(ui_font, 9),
            fg=P["ink_secondary"],
            bg=P["card"],
        )
        self.rec_card_status_lbl.pack(side=tk.RIGHT)

        rec_row = tk.Frame(rec_card, bg=P["card"])
        rec_row.pack(fill=tk.X)

        tk.Label(
            rec_row, text="包标签", font=(ui_font, 9), fg=P["ink_secondary"], bg=P["card"]
        ).pack(side=tk.LEFT, padx=(0, 6))
        self.tag_entry = tk.Entry(
            rec_row,
            textvariable=self.tag_var,
            width=18,
            font=(ui_font, 9),
            bg="#FFFFFF",
            fg=P["ink_primary"],
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=P["secondary_border"],
            highlightcolor=P["focus_ring"],
        )
        self.tag_entry.pack(side=tk.LEFT, ipady=6, padx=(0, 12))

        self.btn_rec_start = self._make_flat_button(
            rec_row,
            text="● 开始录包",
            command=lambda: self.controller.trigger_record_start(tag=self.tag_var.get().strip()),
            bg=P["secondary_bg"],
            hover_bg=P["secondary_hover"],
            active_bg=P["secondary_active"],
            fg=P["ink_primary"],
            border_color=P["secondary_border"],
            font=(ui_font, 9, "bold"),
            padx=14,
            pady=7,
        )
        self.btn_rec_start.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        self.btn_rec_stop = self._make_flat_button(
            rec_row,
            text="■ 停录并验包（当前未录包）",
            command=lambda: self.controller.trigger_record_stop(
                adopt_legacy=self.adopt_legacy_var.get()
            ),
            bg=P["secondary_bg"],
            hover_bg=P["secondary_hover"],
            active_bg=P["secondary_active"],
            fg=P["ink_primary"],
            border_color=P["secondary_border"],
            font=(ui_font, 9, "bold"),
            padx=14,
            pady=7,
        )
        self.btn_rec_stop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        # Persistent fixed-height recording feedback banner (retains preflight failure & missing topics across 5s refreshes!)
        rec_banner_box = tk.Frame(rec_card, bg=P["card"], height=28)
        rec_banner_box.pack(fill=tk.X, pady=(8, 0))
        rec_banner_box.pack_propagate(False)
        rb_fg, rb_bg, rb_bd = _banner_style("neutral")
        self.rec_banner_lbl = tk.Label(
            rec_banner_box,
            text="录包状态：当前未录包（导航确认 READY 后可开始标准录包）",
            font=(ui_font, 8, "bold"),
            fg=rb_fg,
            bg=rb_bg,
            anchor="w",
            padx=8,
            highlightthickness=1,
            highlightbackground=rb_bd,
        )
        self.rec_banner_lbl.pack(fill=tk.BOTH, expand=True)

        # Three independent verification tiles (always showing column name + verdict)
        verdict_row = tk.Frame(rec_card, bg=P["card"])
        verdict_row.pack(fill=tk.X, pady=(8, 0))
        verdict_row.columnconfigure(0, weight=1, uniform="verdict")
        verdict_row.columnconfigure(1, weight=1, uniform="verdict")
        verdict_row.columnconfigure(2, weight=1, uniform="verdict")

        def _make_verdict_tile(col: int, title: str, padx: tuple[int, int]) -> Any:
            fg, bg, border = _verdict_style("IDLE")
            lbl = tk.Label(
                verdict_row,
                text=f"{title}：待检",
                font=(ui_font, 9, "bold"),
                fg=fg,
                bg=bg,
                padx=10,
                pady=6,
                highlightthickness=1,
                highlightbackground=border,
            )
            lbl.grid(row=0, column=col, sticky="ew", padx=padx)
            return lbl

        self.col_file_lbl = _make_verdict_tile(0, "文件完整性", (0, 5))
        self.col_data_lbl = _make_verdict_tile(1, "数据可分析性", (5, 5))
        self.col_anom_lbl = _make_verdict_tile(2, "异常快检", (5, 0))

        self.bag_report_path_lbl = tk.Label(
            rec_card,
            text="最近验包报告：无",
            font=(ui_font, 8),
            fg=P["ink_muted"],
            bg=P["card"],
            anchor="w",
        )
        self.bag_report_path_lbl.pack(fill=tk.X, pady=(6, 0))

        # 4. Card 3: Resizable Monospace Log Console (shrinks first when window gets shorter)
        log_outer = tk.Frame(
            body,
            bg=P["card"],
            highlightthickness=1,
            highlightbackground=P["card_border"],
            bd=0,
        )
        log_outer.pack(fill=tk.BOTH, expand=True)
        log_inner = tk.Frame(log_outer, bg=P["card"], padx=14, pady=10)
        log_inner.pack(fill=tk.BOTH, expand=True)

        log_bar = tk.Frame(log_inner, bg=P["card"])
        log_bar.pack(fill=tk.X, pady=(0, 6))
        tk.Label(
            log_bar,
            text="实时进度与运行日志",
            font=(ui_font, 10, "bold"),
            fg=P["ink_primary"],
            bg=P["card"],
        ).pack(side=tk.LEFT)
        tk.Label(
            log_bar,
            text=f"  ({self.controller.store.logs_dir})",
            font=(ui_font, 8),
            fg=P["ink_muted"],
            bg=P["card"],
        ).pack(side=tk.LEFT)
        self.clear_log_btn = self._make_flat_button(
            log_bar,
            text="清空显示",
            command=self._clear_log,
            bg=P["secondary_bg"],
            hover_bg=P["secondary_hover"],
            active_bg=P["secondary_active"],
            fg=P["ink_secondary"],
            border_color=P["secondary_border"],
            font=(ui_font, 8),
            padx=9,
            pady=3,
        )
        self.clear_log_btn.pack(side=tk.RIGHT)

        self.log_box = scrolledtext.ScrolledText(
            log_inner,
            wrap=tk.WORD,
            font=(mono_font, 9),
            bg=P["console_bg"],
            fg=P["console_fg"],
            insertbackground="#FFFFFF",
            relief=tk.FLAT,
            bd=0,
            padx=10,
            pady=8,
            height=4,
            state=tk.DISABLED,
        )
        self.log_box.tag_configure("err", foreground=P["console_err"])
        self.log_box.tag_configure("warn", foreground=P["console_warn"])
        self.log_box.tag_configure("stop_hl", foreground=P["console_stop"])
        self.log_box.pack(fill=tk.BOTH, expand=True)

        # 5. Low-frequency Advanced Footer (intentionally separated from the red STOP button!)
        adv_bar = tk.Frame(body, bg=P["canvas"])
        adv_bar.pack(fill=tk.X, pady=(8, 0))
        tk.Label(
            adv_bar,
            text="高级选项：",
            font=(ui_font, 8, "bold"),
            fg=P["ink_muted"],
            bg=P["canvas"],
        ).pack(side=tk.LEFT)
        tk.Checkbutton(
            adv_bar,
            text="停机/停录时一并接管外部旧脚本手工启动的同名会话或容器 (--adopt-legacy)",
            variable=self.adopt_legacy_var,
            font=(ui_font, 8),
            fg=P["ink_secondary"],
            bg=P["canvas"],
            activebackground=P["canvas"],
            activeforeground=P["ink_primary"],
            selectcolor="#FFFFFF",
            cursor="hand2",
            highlightthickness=1,
            highlightbackground=P["canvas"],
            highlightcolor=P["focus_ring"],
        ).pack(side=tk.LEFT)

    def _append_log(self, text: str) -> None:
        tk = self.tk
        # Only auto-scroll if user is already at the bottom (never yank back when reading history!)
        try:
            at_bottom = float(self.log_box.yview()[1]) >= 0.98
        except Exception:
            at_bottom = True

        tag = None
        if any(k in text for k in ("[ERROR]", "[WARN/FAULT]", "[EXCEPTION]", "停控未核实", "故障锁存")):
            tag = "err"
        elif any(k in text for k in ("[ATTENTION]", "预检未通过", "未就绪")):
            tag = "warn"
        elif any(k in text for k in ("[停机结果-", "[停机分段耗时]", "[后台自动验包完成]")):
            tag = "stop_hl"

        self.log_box.configure(state=tk.NORMAL)
        if tag:
            self.log_box.insert(tk.END, text + "\n", tag)
        else:
            self.log_box.insert(tk.END, text + "\n")
        if at_bottom:
            self.log_box.see(tk.END)
        self.log_box.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        tk = self.tk
        self.log_box.configure(state=tk.NORMAL)
        self.log_box.delete("1.0", tk.END)
        self.log_box.configure(state=tk.DISABLED)

    def _apply_nav_banner(self, payload: Dict[str, Any]) -> None:
        level = str(payload.get("level") or "neutral")
        text = str(payload.get("text") or "")
        if len(text) > 120:
            text = text[:117] + "..."
        fg, bg, bd = _banner_style(level)
        self.nav_banner_lbl.configure(text=text, fg=fg, bg=bg, highlightbackground=bd)

    def _apply_rec_banner(self, payload: Dict[str, Any]) -> None:
        level = str(payload.get("level") or "neutral")
        text = str(payload.get("text") or "")
        if len(text) > 120:
            text = text[:117] + "..."
        fg, bg, bd = _banner_style(level)
        self.rec_banner_lbl.configure(text=text, fg=fg, bg=bg, highlightbackground=bd)

    def _apply_status(self, data: Dict[str, Any]) -> None:
        st = data.get("persisted_state") or {}
        live = data.get("live") or {}
        ros = data.get("ros") or {}
        phase = str(st.get("phase") or "IDLE")
        self._last_phase = phase
        fg, bg, border = _phase_style(phase)
        self.phase_badge.configure(
            text=f"阶段: {phase}", fg=fg, bg=bg, highlightbackground=border
        )
        self.mode_lbl.configure(text=f"模式: {st.get('profile') or '无'}")
        self.disk_lbl.configure(text=f"磁盘余量: {live.get('disk_free_gb', '--')} GB")

        rec_verified = bool(live.get("recorder_instance_verified"))
        rec_recoverable = bool(live.get("recorder_recoverable"))
        rec_unclaimed = bool(live.get("recorder_unclaimed"))
        # Backward-compat fallback when mocked status dict only supplies recorder_tmux_running
        if (
            "recorder_instance_verified" not in live
            and "recorder_recoverable" not in live
            and bool(live.get("recorder_tmux_running"))
        ):
            rec_verified = True
        self._rec_verified = rec_verified
        self._rec_recoverable = rec_recoverable
        self._rec_unclaimed = rec_unclaimed

        # Recording indicator uses neutral charcoal badge (never a second bright red competing with STOP!)
        if rec_verified:
            self.rec_badge.configure(
                text="● 录包中", fg="#F8FAFC", bg="#334155", highlightbackground="#64748B"
            )
            self.rec_card_status_lbl.configure(text="● 正在录包（实例已核验）", fg="#0F172A")
        elif rec_recoverable:
            self.rec_badge.configure(
                text="▲ 待收尾验包", fg="#92400E", bg="#FFFBEB", highlightbackground="#FDE68A"
            )
            self.rec_card_status_lbl.configure(
                text="▲ 录包进程已退出（可点击「收尾并验包」）", fg="#92400E"
            )
        elif rec_unclaimed:
            self.rec_badge.configure(
                text="▲ 外部录包", fg="#92400E", bg="#FFFBEB", highlightbackground="#FDE68A"
            )
            self.rec_card_status_lbl.configure(
                text="▲ 检测到外部未认领录包（需勾选 --adopt-legacy 才可接管）", fg="#92400E"
            )
        else:
            self.rec_badge.configure(
                text="○ 当前未录包", fg="#334155", bg="#E2E8F0", highlightbackground="#CBD5E1"
            )
            self.rec_card_status_lbl.configure(text="○ 当前未录包", fg=UI_PALETTE["ink_secondary"])

        parts = [f"ROS_DOMAIN_ID={ros.get('ros_domain_id', '?')} ({ros.get('rmw_implementation', '?')})"]
        pubs = ros.get("cmd_vel_publishers") or []
        if not ros.get("probe_ok"):
            parts.append(f"ROS探针异常: {ros.get('error')}")
        elif not pubs:
            parts.append("/cmd_vel: 无发布者")
        else:
            pub_str = ", ".join(p["node"] for p in pubs)
            parts.append(f"/cmd_vel({len(pubs)}): {pub_str}")

        lc = ros.get("lifecycle_states") or {}
        if lc:
            active_cnt = sum(1 for v in lc.values() if v == "active")
            parts.append(f"Nav2节点: {active_cnt}/{len(lc)} active")
        if st.get("fault_reason"):
            parts.append(f"故障锁存: {st['fault_reason']}")
        unclaimed = live.get("unclaimed_resources") or []
        if unclaimed:
            parts.append(f"外部未认领资源: {', '.join(unclaimed)}")

        summary = "  |  ".join(parts)
        if len(summary) > 120:
            summary = summary[:117] + "..."
        self.live_detail_lbl.configure(text=summary)
        self._reconcile_buttons()

    def _apply_bag_report_none(self, info: Dict[str, Any]) -> None:
        label = str(info.get("label") or "未生成")
        fg, bg, border = _verdict_style("IDLE")
        self.col_file_lbl.configure(text=f"文件完整性：{label}", fg=fg, bg=bg, highlightbackground=border)
        self.col_data_lbl.configure(text=f"数据可分析性：{label}", fg=fg, bg=bg, highlightbackground=border)
        self.col_anom_lbl.configure(text=f"异常快检：{label}", fg=fg, bg=bg, highlightbackground=border)
        path_text = str(info.get("path_text") or "最近验包报告：未生成")
        self.bag_report_path_lbl.configure(text=path_text)

    def _apply_bag_report_pending(self, info: Dict[str, Any], *, timed_out: bool = False) -> None:
        tag = "后台验包中(请查落盘)" if timed_out else "收尾/验包中..."
        fg, bg, border = _verdict_style("WARN" if timed_out else "INDETERMINATE")
        self.col_file_lbl.configure(text=f"文件完整性：{tag}", fg=fg, bg=bg, highlightbackground=border)
        self.col_data_lbl.configure(text=f"数据可分析性：{tag}", fg=fg, bg=bg, highlightbackground=border)
        self.col_anom_lbl.configure(text=f"异常快检：{tag}", fg=fg, bg=bg, highlightbackground=border)
        rpath = info.get("report_path") or info.get("bag_dir") or "未知"
        self.bag_report_path_lbl.configure(text=f"验包报告路径：{rpath}")

    def _apply_bag_report(self, report: BagVerificationReport) -> None:
        f_fg, f_bg, f_bd = _verdict_style(report.file_integrity.verdict)
        d_fg, d_bg, d_bd = _verdict_style(report.data_analyzability.verdict)
        a_fg, a_bg, a_bd = _verdict_style(report.anomaly_scan.verdict)
        self.col_file_lbl.configure(
            text=f"文件完整性：{report.file_integrity.verdict}",
            fg=f_fg,
            bg=f_bg,
            highlightbackground=f_bd,
        )
        self.col_data_lbl.configure(
            text=f"数据可分析性：{report.data_analyzability.verdict}",
            fg=d_fg,
            bg=d_bg,
            highlightbackground=d_bd,
        )
        self.col_anom_lbl.configure(
            text=f"异常快检：{report.anomaly_scan.verdict}",
            fg=a_fg,
            bg=a_bg,
            highlightbackground=a_bd,
        )
        self.bag_report_path_lbl.configure(
            text=f"最近验包报告：{Path(report.bag_dir) / 'bag_check_report.json'}"
        )

    def _reconcile_buttons(self) -> None:
        tk = self.tk
        P = UI_PALETTE
        start_busy = bool(self._busy_state.get("start_busy"))
        rec_busy = bool(self._busy_state.get("rec_busy"))

        for btn in (self.btn_start_ho, self.btn_start_hj):
            if start_busy:
                btn.configure(state=tk.DISABLED, bg=P["primary_disabled_bg"], cursor="arrow")
            else:
                btn.configure(state=tk.NORMAL, bg=P["primary_bg"], cursor="hand2")

        # Standard recording start is enabled ONLY when stack is confirmed READY and no recording is active/recoverable!
        can_rec_start = (
            not rec_busy
            and not start_busy
            and self._last_phase == "READY"
            and not self._rec_verified
            and not self._rec_recoverable
        )
        if can_rec_start:
            self.btn_rec_start.configure(
                state=tk.NORMAL, text="● 开始录包", bg=P["secondary_bg"], cursor="hand2"
            )
        else:
            why = (
                "● 录包中"
                if self._rec_verified
                else ("● 请先收尾旧包" if self._rec_recoverable else "● 开始录包（需先 READY）")
            )
            self.btn_rec_start.configure(
                state=tk.DISABLED, text=why, bg="#F8FAFC", cursor="arrow"
            )

        # Recording stop/finalize: NEVER hide recoverable crashed bags behind a grey button!
        adopt = bool(self.adopt_legacy_var.get())
        if rec_busy:
            self.btn_rec_stop.configure(
                state=tk.DISABLED, text="■ 正在停录/验包...", bg="#F8FAFC", cursor="arrow"
            )
        elif self._rec_verified:
            self.btn_rec_stop.configure(
                state=tk.NORMAL, text="■ 停录并验包", bg=P["secondary_bg"], cursor="hand2"
            )
        elif self._rec_recoverable:
            self.btn_rec_stop.configure(
                state=tk.NORMAL, text="■ 收尾并验包", bg=P["secondary_bg"], cursor="hand2"
            )
        elif adopt and self._rec_unclaimed:
            self.btn_rec_stop.configure(
                state=tk.NORMAL, text="■ 接管停录并验包", bg=P["secondary_bg"], cursor="hand2"
            )
        else:
            self.btn_rec_stop.configure(
                state=tk.DISABLED, text="■ 停录并验包（当前未录包）", bg="#F8FAFC", cursor="arrow"
            )

        # Priority STOP button is NEVER disabled!
        self.btn_stop_all.configure(state=tk.NORMAL, bg=P["danger_bg"], cursor="hand2")

    def _apply_busy(self, busy: Dict[str, bool]) -> None:
        self._busy_state = dict(busy)
        self._reconcile_buttons()

    def _on_close(self) -> None:
        self._closing = True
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
            while True:
                kind, payload = self.controller.events.get_nowait()
                if kind == "log":
                    self._append_log(str(payload))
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
        self._append_log("控制面板已就绪。点启动仅打开原有功能窗口；随时可点红色按钮一键安全全停。")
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
