"""Panel-owned, foreground velocity bridge. Closing its input revokes the output lease."""
import fcntl
import os
from pathlib import Path
import subprocess
import threading
import time
from typing import Callable

from .state_lock import StateStore


class PanelBridge:
    def __init__(self, command: Path, store: StateStore, changed: Callable, log: Callable):
        self.command, self.store = command, store
        self.changed, self.log = changed, log
        self._lock = threading.Lock()
        self._state = "off"
        self._readers = ()
        self._detail = ""
        self._proc = None

    def _emit_log(self, msg: str) -> None:
        try:
            log_dir = self.store.runtime_dir / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            ts = time.strftime("%Y-%m-%d %H:%M:%S")
            with (log_dir / "cmd_vel_bridge_latest.log").open("a", encoding="utf-8") as fh:
                fh.write(f"[{ts}] {msg}\n")
        except OSError:
            pass
        self.log(msg)

    def snapshot(self):
        with self._lock:
            return self._state, self._readers, self._detail

    def refresh_external(self):
        """Called on the status thread. Never adopt or signal a bridge started elsewhere."""
        with self._lock:
            if self._state not in ("off", "external", "error"):
                return
        try:
            with (self.store.runtime_dir / "cmd_vel_bridge.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            external = False
        except BlockingIOError:
            external = True
        except OSError:
            return
        with self._lock:
            if external and self._state in ("off", "error"):
                self._state = "external"
            elif not external and self._state == "external":
                self._state = "off"

    def start(self, run_id: str) -> bool:
        with self._lock:
            if not run_id or self._state not in ("off", "error"):
                return False
            self._state, self._readers, self._detail = "starting", (), ""
        self.changed()
        threading.Thread(target=self._run, args=(run_id,), name="panel-bridge", daemon=True).start()
        return True

    def stop(self):
        with self._lock:
            if self._state in ("off", "error", "external", "stopping"):
                return
            self._state = "stopping"
            if self._proc is not None:
                self._proc.stdin.close()
        self.changed()

    def _run(self, run_id):
        error = "速度桥意外退出"
        try:
            env = dict(os.environ, MPPI_NAV_CTL_STATE_DIR=str(self.store.runtime_dir), PYTHONUNBUFFERED="1")
            self._emit_log("[速度桥] 正在检查本机导航和 TITA 热点")
            with subprocess.Popen([self.command, "--panel", run_id], env=env,
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, bufsize=0) as proc:
                with self._lock:
                    self._proc = proc
                    if self._state == "stopping":
                        proc.stdin.close()
                for raw in proc.stdout:
                    line = raw.decode(errors="replace").strip()
                    if not line:
                        continue
                    if line == "MPPI_ARMING":
                        with self._lock:
                            if self._state != "starting":
                                continue
                            self._state = "arming"
                        self._emit_log("[速度桥] 正在等待 52 域连续零速")
                    elif line == "MPPI_ACTIVE":
                        with self._lock:
                            if self._state not in ("starting", "arming"):
                                continue
                            self._state = "on"
                            self._detail = "42 域发现中"
                        self._emit_log("[速度桥] 已开启 /cmd_vel 52 → 42（直接发布到 42 域，底盘随时可读取）")
                    elif line.startswith("MPPI_SUBS "):
                        parts = line.split(" ", 2)
                        count = parts[1] if len(parts) > 1 else "0"
                        names = parts[2] if len(parts) > 2 else ""
                        summary = (
                            f"42 域已匹配 {count} 个订阅者" + (f" ({names})" if names else "")
                            if count != "0"
                            else "42 域当前 0 个订阅者，仍在持续发布"
                        )
                        with self._lock:
                            if self._state != "on":
                                continue
                            self._detail = summary
                        self._emit_log(f"[速度桥] {summary}")
                    else:
                        with self._lock:
                            if self._state == "stopping":
                                continue
                        self._emit_log("[速度桥] " + line)
                        if not line.startswith("未打开速度桥"):
                            error = line
                        continue
                    self.changed()
        except OSError as exc:
            error = str(exc)
        finally:
            with self._lock:
                stopped = self._state == "stopping"
                self._state = "off" if stopped else "error"
                self._detail = "" if stopped else error
                self._readers, self._proc = (), None
            self._emit_log("[速度桥] 已关闭" if stopped else f"[速度桥] 未转发，{error}")
            self.changed()
