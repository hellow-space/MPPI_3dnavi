"""Private runtime directory, short-lived non-inheritable locks, and decoupled state stores."""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import tempfile
import time
from typing import Any, Dict, Iterator, Optional

from .models import RecorderLease, RuntimeState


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
    try:
        (base / "logs").mkdir(parents=True, exist_ok=True)
    except OSError:
        pass
    return base


class LockBusyError(RuntimeError):
    """Raised when a short state-transition lock is currently held by another transition."""


def _acquire_cloexec_flock(lock_path: Path, timeout_s: float) -> int:
    flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0)
    fd = os.open(str(lock_path), flags, 0o600)
    old_fd_flags = fcntl.fcntl(fd, fcntl.F_GETFD)
    fcntl.fcntl(fd, fcntl.F_SETFD, old_fd_flags | fcntl.FD_CLOEXEC)

    deadline = time.monotonic() + max(0.0, timeout_s)
    while True:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return fd
        except BlockingIOError:
            if time.monotonic() >= deadline:
                os.close(fd)
                raise LockBusyError(
                    f"另一个状态切换正在进行中（锁：{lock_path}），请稍后重试。"
                )
            time.sleep(0.04)


def _atomic_write_json(target: Path, data: Dict[str, Any]) -> None:
    payload = json.dumps(data, indent=2, ensure_ascii=False) + "\n"
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=str(target.parent)
    )
    try:
        os.fchmod(fd, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, target)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


class StateStore:
    """Manages atomic stack & recorder JSON states, short locks, teardown lock, and stop flags."""

    def __init__(self, runtime_dir: Optional[str | Path] = None) -> None:
        self.runtime_dir = resolve_runtime_dir(runtime_dir)
        self.state_path = self.runtime_dir / "runtime_state.json"
        self.recorder_state_path = self.runtime_dir / "recorder_state.json"
        self.lock_path = self.runtime_dir / "transition.lock"
        self.recorder_lock_path = self.runtime_dir / "recorder.lock"
        self.teardown_lock_path = self.runtime_dir / "teardown.lock"
        self.stop_flag_path = self.runtime_dir / "stop_requested.flag"
        self.fault_marker_path = self.runtime_dir / "fault_latched.flag"
        self.logs_dir = self.runtime_dir / "logs"

    @contextmanager
    def short_lock(self, blocking_timeout_s: float = 2.0) -> Iterator[None]:
        """Millisecond-level non-inheritable lock for stack state transitions ONLY."""
        fd = _acquire_cloexec_flock(self.lock_path, blocking_timeout_s)
        try:
            yield
        finally:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                pass
            os.close(fd)

    @contextmanager
    def recorder_short_lock(self, blocking_timeout_s: float = 2.0) -> Iterator[None]:
        """Independent millisecond-level lock for recorder lease mutations ONLY."""
        fd = _acquire_cloexec_flock(self.recorder_lock_path, blocking_timeout_s)
        try:
            yield
        finally:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                pass
            os.close(fd)

    @contextmanager
    def teardown_lock(self, blocking_timeout_s: float = 35.0) -> Iterator[None]:
        """Serializes concurrent `stop()` invocations so a 2nd `stop` joins the active teardown."""
        fd = _acquire_cloexec_flock(self.teardown_lock_path, blocking_timeout_s)
        try:
            yield
        finally:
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
            return RuntimeState()

    def save(self, state: RuntimeState) -> None:
        state.updated_at = utc_now_iso()
        _atomic_write_json(self.state_path, state.to_dict())

    def load_recorder(self) -> RecorderLease:
        if not self.recorder_state_path.is_file():
            return RecorderLease()
        try:
            raw = json.loads(self.recorder_state_path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                return RecorderLease()
            return RecorderLease.from_dict(raw)
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            return RecorderLease()

    def save_recorder(self, lease: RecorderLease) -> None:
        lease.updated_at = utc_now_iso()
        _atomic_write_json(self.recorder_state_path, lease.to_dict())

    def request_stop(self, reason: str = "user_stop") -> None:
        """Best-effort stop signal (survives even if disk is nearly full by falling back to touch)."""
        try:
            _atomic_write_json(
                self.stop_flag_path, {"requested_at": utc_now_iso(), "reason": reason}
            )
        except OSError:
            try:
                fd = os.open(
                    str(self.stop_flag_path),
                    os.O_CREAT | os.O_WRONLY | os.O_TRUNC | getattr(os, "O_CLOEXEC", 0),
                    0o600,
                )
                os.close(fd)
            except OSError:
                pass

    def clear_stop_request(self) -> None:
        try:
            self.stop_flag_path.unlink()
        except OSError:
            pass

    def is_stop_requested(self) -> bool:
        return self.stop_flag_path.exists()

    def capture_start_ticket(self) -> tuple[bool, int, str]:
        """Atomically capture current monotonic stop_epoch before preflight so any concurrent stop invalidates this start."""
        with self.short_lock():
            cur = self.load()
            if self.is_stop_requested() or cur.phase == "STOPPING":
                return (
                    False,
                    cur.stop_epoch,
                    "当前正在执行或已收到「一键停止」请求，拒绝提交新启动。",
                )
            return True, cur.stop_epoch, ""

    def bump_stop_epoch(
        self, reason: str = "user_stop", *, blocking_timeout_s: float = 0.5
    ) -> tuple[bool, int, str]:
        """Immediately raise stop flag AND best-effort increment monotonic stop_epoch under short_lock().

        Catches BOTH OSError (e.g. ENOSPC) and LockBusyError so emergency stop NEVER aborts or throws!
        Returns `(persisted, new_epoch, err_msg)`. Callers MUST NOT treat `persisted=False` as clean.
        """
        self.request_stop(reason)
        try:
            with self.short_lock(blocking_timeout_s=blocking_timeout_s):
                cur = self.load()
                cur.stop_epoch = int(cur.stop_epoch) + 1
                self.save(cur)
                return True, cur.stop_epoch, ""
        except (OSError, LockBusyError) as exc:
            self.mark_fault_latch(f"stop_epoch_bump_failed:{exc}")
            return False, -1, str(exc)

    def mark_fault_latch(self, reason: str = "state_write_failed") -> None:
        """Zero-byte fallback fault marker that survives ENOSPC when JSON state cannot be written."""
        try:
            _atomic_write_json(
                self.fault_marker_path, {"marked_at": utc_now_iso(), "reason": reason}
            )
        except OSError:
            try:
                fd = os.open(
                    str(self.fault_marker_path),
                    os.O_CREAT | os.O_WRONLY | os.O_TRUNC | getattr(os, "O_CLOEXEC", 0),
                    0o600,
                )
                os.close(fd)
            except OSError:
                pass

    def clear_fault_latch(self) -> None:
        try:
            self.fault_marker_path.unlink()
        except OSError:
            pass

    def has_fault_latch(self) -> bool:
        return self.fault_marker_path.exists()
