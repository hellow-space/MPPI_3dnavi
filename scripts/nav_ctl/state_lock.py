"""Private runtime directory, short-lived non-inheritable locks, and stop signaling."""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import tempfile
from typing import Iterator, Optional

from .models import RuntimeState


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def resolve_runtime_dir(override: Optional[str | Path] = None) -> Path:
    """Resolve a user-private runtime directory (never world-writable /tmp)."""
    if override:
        base = Path(override)
    else:
        env_dir = os.environ.get("MPPI_NAV_CTL_STATE_DIR")
        if env_dir:
            base = Path(env_dir)
        else:
            xdg_state = os.environ.get("XDG_STATE_HOME")
            if xdg_state:
                base = Path(xdg_state) / "mppi_nav_ctl"
            else:
                base = Path.home() / ".local" / "state" / "mppi_nav_ctl"
    base.mkdir(parents=True, exist_ok=True)
    try:
        base.chmod(0o700)
    except OSError:
        pass
    (base / "logs").mkdir(parents=True, exist_ok=True)
    return base


class LockBusyError(RuntimeError):
    """Raised when a short state-transition lock is currently held by another transition."""


class StateStore:
    """Manages atomic state JSON, short-lived transition locks, and interruptible stop flags."""

    def __init__(self, runtime_dir: Optional[str | Path] = None) -> None:
        self.runtime_dir = resolve_runtime_dir(runtime_dir)
        self.state_path = self.runtime_dir / "runtime_state.json"
        self.lock_path = self.runtime_dir / "transition.lock"
        self.stop_flag_path = self.runtime_dir / "stop_requested.flag"
        self.logs_dir = self.runtime_dir / "logs"

    @contextmanager
    def short_lock(self, blocking_timeout_s: float = 1.5) -> Iterator[None]:
        """Acquire a short-lived non-inheritable (O_CLOEXEC) lock around state mutations only."""
        import time

        flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0)
        fd = os.open(str(self.lock_path), flags, 0o600)
        # Explicitly enforce FD_CLOEXEC so spawned daemons/recorders never inherit the lock.
        old_fd_flags = fcntl.fcntl(fd, fcntl.F_GETFD)
        fcntl.fcntl(fd, fcntl.F_SETFD, old_fd_flags | fcntl.FD_CLOEXEC)

        deadline = time.monotonic() + max(0.0, blocking_timeout_s)
        acquired = False
        try:
            while True:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    acquired = True
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise LockBusyError(
                            f"另一个启停状态切换正在进行中（锁：{self.lock_path}），请稍后重试。"
                        )
                    time.sleep(0.05)
            yield
        finally:
            if acquired:
                try:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                except OSError:
                    pass
            os.close(fd)

    def load(self) -> RuntimeState:
        if not self.state_path.is_file():
            return RuntimeState()
        try:
            raw = json.loads(self.state_path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                return RuntimeState()
            return RuntimeState.from_dict(raw)
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            # Corrupt or stale state file must never crash status/stop; treat as empty state.
            return RuntimeState()

    def save(self, state: RuntimeState) -> None:
        state.updated_at = utc_now_iso()
        payload = json.dumps(state.to_dict(), indent=2, ensure_ascii=False) + "\n"
        fd, tmp_name = tempfile.mkstemp(
            prefix=".runtime_state.", suffix=".tmp", dir=str(self.runtime_dir)
        )
        try:
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(payload)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_name, self.state_path)
        except Exception:
            try:
                os.unlink(tmp_name)
            except OSError:
                pass
            raise

    def request_stop(self, reason: str = "user_stop") -> None:
        """Atomically signal any in-flight start sequence to abort immediately."""
        payload = json.dumps({"requested_at": utc_now_iso(), "reason": reason}) + "\n"
        fd, tmp_name = tempfile.mkstemp(
            prefix=".stop_flag.", suffix=".tmp", dir=str(self.runtime_dir)
        )
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
        os.replace(tmp_name, self.stop_flag_path)

    def clear_stop_request(self) -> None:
        try:
            self.stop_flag_path.unlink()
        except FileNotFoundError:
            pass

    def is_stop_requested(self) -> bool:
        return self.stop_flag_path.exists()
