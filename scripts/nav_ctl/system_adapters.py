"""Injectable OS, tmux, Docker, Git, and disk adapters for nav_ctl."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import subprocess
import time
from typing import Callable, Dict, List, Optional, Sequence


@dataclass
class CmdResult:
    returncode: int
    stdout: str
    stderr: str


class CommandRunner:
    """Thin subprocess wrapper that can be stubbed in offline unit tests."""

    def run(
        self,
        cmd: Sequence[str],
        *,
        timeout: Optional[float] = 15.0,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
    ) -> CmdResult:
        try:
            completed = subprocess.run(
                [str(c) for c in cmd],
                capture_output=True,
                text=True,
                timeout=timeout,
                env=env,
                cwd=str(cwd) if cwd else None,
                check=False,
                close_fds=True,
            )
            return CmdResult(completed.returncode, completed.stdout, completed.stderr)
        except FileNotFoundError as exc:
            return CmdResult(127, "", str(exc))
        except subprocess.TimeoutExpired as exc:
            out = exc.stdout.decode("utf-8", "replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
            err = exc.stderr.decode("utf-8", "replace") if isinstance(exc.stderr, bytes) else (exc.stderr or "")
            return CmdResult(124, out, f"Command timed out after {timeout}s: {err}")

    def spawn_detached(
        self,
        cmd: Sequence[str],
        *,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
        log_file: Optional[Path] = None,
    ) -> int:
        stdout_target = subprocess.DEVNULL
        handle = None
        if log_file is not None:
            log_file.parent.mkdir(parents=True, exist_ok=True)
            handle = open(log_file, "a", encoding="utf-8")
            stdout_target = handle
        try:
            proc = subprocess.Popen(
                [str(c) for c in cmd],
                stdin=subprocess.DEVNULL,
                stdout=stdout_target,
                stderr=subprocess.STDOUT if handle else subprocess.DEVNULL,
                env=env,
                cwd=str(cwd) if cwd else None,
                start_new_session=True,
                close_fds=True,
            )
            return proc.pid
        finally:
            if handle is not None:
                handle.close()


class TmuxAdapter:
    def __init__(self, runner: CommandRunner) -> None:
        self.runner = runner

    def available(self) -> bool:
        return shutil.which("tmux") is not None

    def has_session(self, session: str) -> bool:
        # Prefix '=' forces exact tmux session name match (no prefix collision).
        res = self.runner.run(["tmux", "has-session", "-t", f"={session}"], timeout=3.0)
        return res.returncode == 0

    def list_sessions(self) -> List[str]:
        res = self.runner.run(["tmux", "list-sessions", "-F", "#{session_name}"], timeout=3.0)
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]

    def list_panes(self, session: str) -> List[str]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", f"={session}", "-F", "#{pane_id}"], timeout=3.0
        )
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]

    def list_pane_pids(self, session: str) -> List[int]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", f"={session}", "-F", "#{pane_pid}"], timeout=3.0
        )
        if res.returncode != 0:
            return []
        pids: List[int] = []
        for line in res.stdout.splitlines():
            line = line.strip()
            if line.isdigit():
                pids.append(int(line))
        return pids

    def send_sigint(self, session: str) -> None:
        for pane in self.list_panes(session):
            self.runner.run(["tmux", "send-keys", "-t", pane, "C-c"], timeout=2.0)

    def stop_session(self, session: str, grace_seconds: float = 2.0) -> bool:
        if not self.has_session(session):
            return True
        self.send_sigint(session)
        deadline = time.monotonic() + max(0.2, grace_seconds)
        while time.monotonic() < deadline:
            if not self.has_session(session):
                return True
            time.sleep(0.15)
        self.runner.run(["tmux", "kill-session", "-t", f"={session}"], timeout=3.0)
        return not self.has_session(session)

    def set_global_env(self, key: str, value: str) -> None:
        if self.list_sessions():
            self.runner.run(["tmux", "set-environment", "-g", key, value], timeout=2.0)


class DockerAdapter:
    def __init__(self, runner: CommandRunner) -> None:
        self.runner = runner

    def is_running(self, container: str) -> bool:
        res = self.runner.run(
            ["docker", "inspect", "-f", "{{.State.Running}}", container], timeout=5.0
        )
        return res.returncode == 0 and res.stdout.strip().lower() == "true"

    def start_container(self, container: str) -> CmdResult:
        return self.runner.run(["docker", "start", container], timeout=15.0)

    def stop_container(self, container: str, timeout_s: int = 10) -> bool:
        if not self.is_running(container):
            return True
        self.runner.run(
            ["docker", "stop", "--timeout", str(timeout_s), container],
            timeout=float(timeout_s + 8),
        )
        return not self.is_running(container)


def query_git_metadata(project_root: Path, runner: CommandRunner) -> tuple[str, bool]:
    sha_res = runner.run(["git", "-C", str(project_root), "rev-parse", "HEAD"], timeout=3.0)
    sha = sha_res.stdout.strip() if sha_res.returncode == 0 else "unknown"
    st_res = runner.run(["git", "-C", str(project_root), "status", "--porcelain"], timeout=3.0)
    dirty = bool(st_res.stdout.strip()) if st_res.returncode == 0 else False
    return sha, dirty


def disk_free_gb(target_dir: Path) -> float:
    check_path = target_dir
    while not check_path.exists() and check_path.parent != check_path:
        check_path = check_path.parent
    usage = shutil.disk_usage(check_path)
    return usage.free / (1024.0 ** 3)


def find_local_ros_node_pids(node_name: str, runner: CommandRunner) -> List[int]:
    """Best-effort local PID lookup for a ROS node name (only for diagnostic reporting)."""
    base = node_name.lstrip("/").split("/")[-1]
    if not base:
        return []
    res = runner.run(["pgrep", "-f", f"(__node:={base}|/{base}([[:space:]]|$))"], timeout=2.0)
    if res.returncode != 0:
        return []
    my_pid = os.getpid()
    pids = []
    for tok in res.stdout.splitlines():
        tok = tok.strip()
        if tok.isdigit() and int(tok) != my_pid:
            pids.append(int(tok))
    return pids


def interruptible_sleep(
    seconds: float, should_abort: Callable[[], bool], step: float = 0.2
) -> bool:
    """Sleep up to `seconds`, returning False immediately if `should_abort()` fires."""
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        if should_abort():
            return False
        remaining = deadline - time.monotonic()
        time.sleep(min(step, max(0.01, remaining)))
    return not should_abort()
