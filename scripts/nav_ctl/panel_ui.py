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
                self._write_action_log(f"start_{profile}", collected, 0 if res.ok else 1)
                self.events.put(("action_done", {"action": "start", "ok": res.ok, "code": res.code}))
            except LockBusyError as exc:
                collected.append(f"[BUSY] {exc}")
                self._emit_log(f"[BUSY] {exc}")
                self._write_action_log(f"start_{profile}", collected, 2)
                self.events.put(("action_done", {"action": "start", "ok": False, "code": "LOCK_BUSY"}))
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[启动异常] {exc}")
                self._write_action_log(f"start_{profile}", collected, 1)
                self.events.put(("action_done", {"action": "start", "ok": False, "code": "EXCEPTION"}))
            finally:
                with self._lock:
                    self._start_busy = False
                self._emit_busy()
                self.trigger_status_refresh()

        # Non-daemon so closing the GUI window never aborts an active start/rollback mid-flight
        threading.Thread(target=_worker, name="panel-start", daemon=False).start()
        return True

    def _watch_detached_bag_report(self, bag_dir: Path, timeout_s: float = 45.0) -> None:
        """Background daemon watcher for detached `_finalize-bag-bg` report (never blocks stop!)."""
        report_path = bag_dir / "bag_check_report.json"
        deadline = time.monotonic() + max(2.0, timeout_s)
        while time.monotonic() < deadline:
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
                    self.events.put(("bag_report", rep))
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
        if pending_bag_dir is not None:
            self.events.put(
                (
                    "bag_report_pending",
                    {
                        "bag_dir": str(pending_bag_dir),
                        "report_path": str(pending_bag_dir / "bag_check_report.json"),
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
                self.events.put(("action_done", {"action": "stop", "ok": res.ok, "code": res.code}))
                if pending_bag_dir is not None:
                    threading.Thread(
                        target=self._watch_detached_bag_report,
                        args=(pending_bag_dir,),
                        name="panel-bag-watch",
                        daemon=True,
                    ).start()
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[停机异常] {exc}")
                self._write_action_log("stop_all", collected, 1)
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
                self.events.put(
                    ("action_done", {"action": "record_start", "ok": res.ok, "code": res.code})
                )
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[开始录包异常] {exc}")
                self._write_action_log("record_start", collected, 1)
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
            if rec_lease.bag_dir:
                self.events.put(
                    (
                        "bag_report_pending",
                        {
                            "bag_dir": rec_lease.bag_dir,
                            "report_path": str(Path(rec_lease.bag_dir) / "bag_check_report.json"),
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
                self._write_action_log("record_stop", collected, 0 if res.ok else 1)
                self.events.put(
                    ("action_done", {"action": "record_stop", "ok": res.ok, "code": res.code})
                )
            except Exception as exc:
                collected.append(f"[EXCEPTION] {exc}")
                self._emit_log(f"[停录验包异常] {exc}")
                self._write_action_log("record_stop", collected, 1)
            finally:
                with self._lock:
                    self._rec_busy = False
                self._emit_busy()
                self.trigger_status_refresh()

        threading.Thread(target=_worker, name="panel-rec-stop", daemon=False).start()
        return True


def _verdict_colors(verdict: str) -> tuple[str, str]:
    mapping = {
        "PASS": ("#1b5e20", "#c8e6c9"),
        "WARN": ("#e65100", "#ffe0b2"),
        "INDETERMINATE": ("#1565c0", "#bbdefb"),
        "FAIL": ("#b71c1c", "#ffcdd2"),
    }
    return mapping.get(verdict, ("#37474f", "#eceff1"))


def _phase_colors(phase: str) -> tuple[str, str]:
    mapping = {
        "IDLE": ("#37474f", "#eceff1"),
        "STARTING": ("#e65100", "#ffe0b2"),
        "READY": ("#1b5e20", "#c8e6c9"),
        "STOPPING": ("#bf360c", "#ffccbc"),
        "FAULT": ("#b71c1c", "#ffcdd2"),
    }
    return mapping.get(phase, ("#37474f", "#eceff1"))


class NavControlPanelApp:
    """Compact native Tkinter single-window control panel (zero extra wrapper terminals)."""

    def __init__(self, controller: PanelController) -> None:
        import tkinter as tk
        from tkinter import scrolledtext, ttk

        self.tk = tk
        self.ttk = ttk
        self.controller = controller
        self.root = tk.Tk()
        self.root.title("MPPI 导航与录包控制面板")
        self.root.geometry("860x680")
        self.root.minsize(760, 580)
        self.root.configure(bg="#f5f7fa")

        self.adopt_legacy_var = tk.BooleanVar(value=False)
        self.tag_var = tk.StringVar(value="")

        self._build_ui(scrolledtext)
        self._closing = False
        self._poll_job: Optional[str] = None
        self._status_job: Optional[str] = None
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._schedule_queue_poll()
        self.controller.trigger_status_refresh()
        self._status_job = self.root.after(5000, self._schedule_periodic_status)

    def _build_ui(self, scrolledtext: Any) -> None:
        tk = self.tk
        ttk = self.ttk

        # 1. Top status summary bar
        top = tk.Frame(self.root, bg="#1e293b", padx=14, pady=10)
        top.pack(fill=tk.X)

        tk.Label(
            top,
            text="MPPI 四轮足导航控制面板",
            font=("Sans", 13, "bold"),
            fg="#ffffff",
            bg="#1e293b",
        ).pack(side=tk.LEFT)

        self.phase_badge = tk.Label(
            top,
            text=" 阶段: 检查中... ",
            font=("Sans", 10, "bold"),
            fg="#37474f",
            bg="#eceff1",
            padx=8,
            pady=3,
        )
        self.phase_badge.pack(side=tk.LEFT, padx=(14, 8))

        self.mode_lbl = tk.Label(
            top, text="模式: 无", font=("Sans", 10), fg="#e2e8f0", bg="#1e293b"
        )
        self.mode_lbl.pack(side=tk.LEFT, padx=8)

        self.rec_badge = tk.Label(
            top,
            text=" 录包: 否 ",
            font=("Sans", 9, "bold"),
            fg="#37474f",
            bg="#e2e8f0",
            padx=6,
            pady=2,
        )
        self.rec_badge.pack(side=tk.LEFT, padx=8)

        self.disk_lbl = tk.Label(
            top, text="磁盘: -- GB", font=("Sans", 10), fg="#cbd5e1", bg="#1e293b"
        )
        self.disk_lbl.pack(side=tk.RIGHT, padx=(8, 0))

        self.refresh_btn = tk.Button(
            top,
            text="刷新状态",
            font=("Sans", 9),
            bg="#334155",
            fg="#ffffff",
            activebackground="#475569",
            activeforeground="#ffffff",
            relief=tk.FLAT,
            padx=10,
            pady=3,
            command=self.controller.trigger_status_refresh,
        )
        self.refresh_btn.pack(side=tk.RIGHT, padx=6)

        # Secondary live details strip (cmd_vel + lifecycle + unclaimed/fault)
        sub_info = tk.Frame(self.root, bg="#e2e8f0", padx=14, pady=6)
        sub_info.pack(fill=tk.X)
        self.live_detail_lbl = tk.Label(
            sub_info,
            text="正在读取 ROS 域与受管状态...",
            font=("Sans", 9),
            fg="#1e293b",
            bg="#e2e8f0",
            anchor="w",
            justify=tk.LEFT,
        )
        self.live_detail_lbl.pack(fill=tk.X)

        body = tk.Frame(self.root, bg="#f5f7fa", padx=14, pady=10)
        body.pack(fill=tk.BOTH, expand=True)

        # 2. Navigation stack launch buttons
        sec_nav = tk.LabelFrame(
            body,
            text=" 一、启动导航栈（仅按原脚本打开功能窗口，无多余包装终端） ",
            font=("Sans", 10, "bold"),
            fg="#0f172a",
            bg="#f5f7fa",
            padx=10,
            pady=8,
        )
        sec_nav.pack(fill=tk.X, pady=(0, 8))

        btn_row = tk.Frame(sec_nav, bg="#f5f7fa")
        btn_row.pack(fill=tk.X)

        self.btn_start_ho = tk.Button(
            btn_row,
            text="▶ 启动 2.5D HeightObstacle",
            font=("Sans", 10, "bold"),
            bg="#1d4ed8",
            fg="#ffffff",
            activebackground="#1e40af",
            activeforeground="#ffffff",
            pady=8,
            command=lambda: self.controller.trigger_start("height_obstacle"),
        )
        self.btn_start_ho.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        self.btn_start_hj = tk.Button(
            btn_row,
            text="▶ 启动 2.5D HeightJump",
            font=("Sans", 10, "bold"),
            bg="#0f766e",
            fg="#ffffff",
            activebackground="#115e59",
            activeforeground="#ffffff",
            pady=8,
            command=lambda: self.controller.trigger_start("height_jump"),
        )
        self.btn_start_hj.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)

        self.btn_start_2d = tk.Button(
            btn_row,
            text="⊘ 2D 导航（待冷启动验收）",
            font=("Sans", 10),
            bg="#cbd5e1",
            fg="#64748b",
            state=tk.DISABLED,
            pady=8,
        )
        self.btn_start_2d.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        # 3. Highest-priority unified STOP button (ALWAYS clickable!)
        sec_stop = tk.Frame(body, bg="#f5f7fa")
        sec_stop.pack(fill=tk.X, pady=(0, 8))

        self.btn_stop_all = tk.Button(
            sec_stop,
            text="■ 一键停止全部导航栈（最高优先级，随时可用，无二次确认）",
            font=("Sans", 11, "bold"),
            bg="#dc2626",
            fg="#ffffff",
            activebackground="#991b1b",
            activeforeground="#ffffff",
            pady=10,
            command=lambda: self.controller.trigger_stop(
                adopt_legacy=self.adopt_legacy_var.get()
            ),
        )
        self.btn_stop_all.pack(fill=tk.X)

        stop_opts = tk.Frame(sec_stop, bg="#f5f7fa")
        stop_opts.pack(fill=tk.X, pady=(4, 0))
        tk.Checkbutton(
            stop_opts,
            text="停止时一并接管外部旧脚本手工启动的同名会话/容器 (--adopt-legacy)",
            variable=self.adopt_legacy_var,
            font=("Sans", 9),
            bg="#f5f7fa",
            fg="#475569",
            activebackground="#f5f7fa",
        ).pack(side=tk.LEFT)
        tk.Label(
            stop_opts,
            text="注：软件停机不替代底盘物理急停",
            font=("Sans", 9, "italic"),
            fg="#b91c1c",
            bg="#f5f7fa",
        ).pack(side=tk.RIGHT)

        # 4. Recording & 3-column verification section
        sec_rec = tk.LabelFrame(
            body,
            text=" 二、托管录包与三栏自动体检 ",
            font=("Sans", 10, "bold"),
            fg="#0f172a",
            bg="#f5f7fa",
            padx=10,
            pady=8,
        )
        sec_rec.pack(fill=tk.X, pady=(0, 8))

        rec_row = tk.Frame(sec_rec, bg="#f5f7fa")
        rec_row.pack(fill=tk.X)

        tk.Label(rec_row, text="包标签:", font=("Sans", 9), bg="#f5f7fa", fg="#334155").pack(
            side=tk.LEFT, padx=(0, 4)
        )
        tk.Entry(rec_row, textvariable=self.tag_var, width=16, font=("Sans", 9)).pack(
            side=tk.LEFT, padx=(0, 10)
        )

        self.btn_rec_start = tk.Button(
            rec_row,
            text="● 开始录包",
            font=("Sans", 10, "bold"),
            bg="#ea580c",
            fg="#ffffff",
            activebackground="#c2410c",
            activeforeground="#ffffff",
            padx=14,
            pady=6,
            command=lambda: self.controller.trigger_record_start(tag=self.tag_var.get().strip()),
        )
        self.btn_rec_start.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        self.btn_rec_stop = tk.Button(
            rec_row,
            text="■ 停止录包并三栏验包",
            font=("Sans", 10, "bold"),
            bg="#4338ca",
            fg="#ffffff",
            activebackground="#3730a3",
            activeforeground="#ffffff",
            padx=14,
            pady=6,
            command=lambda: self.controller.trigger_record_stop(
                adopt_legacy=self.adopt_legacy_var.get()
            ),
        )
        self.btn_rec_stop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        verdict_row = tk.Frame(sec_rec, bg="#f5f7fa")
        verdict_row.pack(fill=tk.X, pady=(8, 0))

        self.col_file_lbl = tk.Label(
            verdict_row,
            text="文件完整性: 待检",
            font=("Sans", 9, "bold"),
            fg="#37474f",
            bg="#eceff1",
            padx=8,
            pady=4,
        )
        self.col_file_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        self.col_data_lbl = tk.Label(
            verdict_row,
            text="数据可分析性: 待检",
            font=("Sans", 9, "bold"),
            fg="#37474f",
            bg="#eceff1",
            padx=8,
            pady=4,
        )
        self.col_data_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)

        self.col_anom_lbl = tk.Label(
            verdict_row,
            text="异常/风险快检: 待检",
            font=("Sans", 9, "bold"),
            fg="#37474f",
            bg="#eceff1",
            padx=8,
            pady=4,
        )
        self.col_anom_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        self.bag_report_path_lbl = tk.Label(
            sec_rec,
            text="最近验包报告: 无",
            font=("Sans", 8),
            fg="#475569",
            bg="#f5f7fa",
            anchor="w",
        )
        self.bag_report_path_lbl.pack(fill=tk.X, pady=(4, 0))

        # 5. Live streaming log & 3-column report panel
        sec_log = tk.LabelFrame(
            body,
            text=" 三、实时进度、停机时间线与验包详细报告 ",
            font=("Sans", 10, "bold"),
            fg="#0f172a",
            bg="#f5f7fa",
            padx=8,
            pady=6,
        )
        sec_log.pack(fill=tk.BOTH, expand=True)

        log_bar = tk.Frame(sec_log, bg="#f5f7fa")
        log_bar.pack(fill=tk.X, pady=(0, 4))
        tk.Label(
            log_bar,
            text=f"日志落盘目录: {self.controller.store.logs_dir}",
            font=("Sans", 8),
            fg="#64748b",
            bg="#f5f7fa",
        ).pack(side=tk.LEFT)
        ttk.Button(log_bar, text="清空面板显示", command=self._clear_log).pack(side=tk.RIGHT)

        self.log_box = scrolledtext.ScrolledText(
            sec_log,
            wrap=tk.WORD,
            font=("Monospace", 9),
            bg="#0f172a",
            fg="#e2e8f0",
            insertbackground="#ffffff",
            state=tk.DISABLED,
        )
        self.log_box.pack(fill=tk.BOTH, expand=True)

    def _append_log(self, text: str) -> None:
        tk = self.tk
        self.log_box.configure(state=tk.NORMAL)
        self.log_box.insert(tk.END, text + "\n")
        self.log_box.see(tk.END)
        self.log_box.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        tk = self.tk
        self.log_box.configure(state=tk.NORMAL)
        self.log_box.delete("1.0", tk.END)
        self.log_box.configure(state=tk.DISABLED)

    def _apply_status(self, data: Dict[str, Any]) -> None:
        st = data.get("persisted_state") or {}
        live = data.get("live") or {}
        ros = data.get("ros") or {}
        phase = str(st.get("phase") or "IDLE")
        fg, bg = _phase_colors(phase)
        self.phase_badge.configure(text=f" 阶段: {phase} ", fg=fg, bg=bg)
        self.mode_lbl.configure(text=f"模式: {st.get('profile') or '无'}")
        self.disk_lbl.configure(text=f"磁盘余量: {live.get('disk_free_gb', '--')} GB")

        if live.get("recorder_tmux_running"):
            self.rec_badge.configure(text=" 录包中 ", fg="#ffffff", bg="#dc2626")
        else:
            self.rec_badge.configure(text=" 未录包 ", fg="#37474f", bg="#e2e8f0")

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
        self.live_detail_lbl.configure(text="  |  ".join(parts))

    def _apply_bag_report_pending(self, info: Dict[str, Any], *, timed_out: bool = False) -> None:
        tag = "后台验包中(请查落盘)" if timed_out else "验包中..."
        fg, bg = ("#e65100", "#ffe0b2") if timed_out else ("#1565c0", "#e3f2fd")
        self.col_file_lbl.configure(text=f"文件完整性: {tag}", fg=fg, bg=bg)
        self.col_data_lbl.configure(text=f"数据可分析性: {tag}", fg=fg, bg=bg)
        self.col_anom_lbl.configure(text=f"异常/风险快检: {tag}", fg=fg, bg=bg)
        rpath = info.get("report_path") or info.get("bag_dir") or "未知"
        self.bag_report_path_lbl.configure(text=f"后台验包报告路径: {rpath}")

    def _apply_bag_report(self, report: BagVerificationReport) -> None:
        f_fg, f_bg = _verdict_colors(report.file_integrity.verdict)
        d_fg, d_bg = _verdict_colors(report.data_analyzability.verdict)
        a_fg, a_bg = _verdict_colors(report.anomaly_scan.verdict)
        self.col_file_lbl.configure(
            text=f"文件完整性: {report.file_integrity.verdict}", fg=f_fg, bg=f_bg
        )
        self.col_data_lbl.configure(
            text=f"数据可分析性: {report.data_analyzability.verdict}", fg=d_fg, bg=d_bg
        )
        self.col_anom_lbl.configure(
            text=f"异常/风险快检: {report.anomaly_scan.verdict}", fg=a_fg, bg=a_bg
        )
        self.bag_report_path_lbl.configure(
            text=f"最近验包报告: {Path(report.bag_dir) / 'bag_check_report.json'}"
        )

    def _apply_busy(self, busy: Dict[str, bool]) -> None:
        tk = self.tk
        start_state = tk.DISABLED if busy.get("start_busy") else tk.NORMAL
        rec_state = tk.DISABLED if busy.get("rec_busy") else tk.NORMAL
        self.btn_start_ho.configure(state=start_state)
        self.btn_start_hj.configure(state=start_state)
        self.btn_rec_start.configure(state=rec_state)
        self.btn_rec_stop.configure(state=rec_state)
        # Priority STOP button is NEVER disabled!
        self.btn_stop_all.configure(state=tk.NORMAL)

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
                elif kind == "status":
                    self._apply_status(payload)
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
