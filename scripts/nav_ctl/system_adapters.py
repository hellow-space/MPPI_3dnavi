"""Injectable OS, tmux, Docker, Git, and disk adapters with tri-state observability."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import os
from pathlib import Path
import shutil
import subprocess
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple


class TriState(str, Enum):
    PRESENT = "present"
    ABSENT = "absent"
    ERROR = "error"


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
            out = (
                exc.stdout.decode("utf-8", "replace")
                if isinstance(exc.stdout, bytes)
                else (exc.stdout or "")
            )
            err = (
                exc.stderr.decode("utf-8", "replace")
                if isinstance(exc.stderr, bytes)
                else (exc.stderr or "")
            )
            return CmdResult(124, out, f"Command timed out after {timeout}s: {err}")

    def spawn_detached(
        self,
        cmd: Sequence[str],
        *,
        env: Optional[Dict[str, str]] = None,
        cwd: Optional[str | Path] = None,
        log_file: Optional[Path] = None,
    ) -> int:
        """Spawn detached process; falls back to DEVNULL if log_file cannot be opened (e.g. ENOSPC)."""
        stdout_target = subprocess.DEVNULL
        handle = None
        if log_file is not None:
            try:
                log_file.parent.mkdir(parents=True, exist_ok=True)
                handle = open(log_file, "a", encoding="utf-8")
                stdout_target = handle
            except OSError:
                handle = None
                stdout_target = subprocess.DEVNULL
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
                try:
                    handle.close()
                except OSError:
                    pass


class TmuxAdapter:
    def __init__(self, runner: CommandRunner) -> None:
        self.runner = runner

    def probe_session(self, session: str) -> Tuple[TriState, Optional[str], str]:
        """Return (PRESENT|ABSENT|ERROR, session_token, detail)."""
        res = self.runner.run(["tmux", "has-session", "-t", f"={session}"], timeout=3.0)
        if res.returncode == 0:
            tok = self.get_session_token(session)
            return TriState.PRESENT, tok, ""
        if res.returncode in (124, 127):
            return TriState.ERROR, None, (res.stderr or res.stdout or f"tmux rc={res.returncode}").strip()
        err_low = (res.stderr or "").lower()
        # Standard tmux session-not-found / no-server exits 1
        if res.returncode == 1 and (
            not err_low
            or "can't find session" in err_low
            or "no server running" in err_low
            or "error connecting to" in err_low
            or "no current client" in err_low
        ):
            return TriState.ABSENT, None, ""
        return TriState.ERROR, None, (res.stderr or f"tmux rc={res.returncode}").strip()

    def has_session(self, session: str) -> bool:
        state, _, _ = self.probe_session(session)
        return state == TriState.PRESENT

    def get_session_token(self, session: str) -> Optional[str]:
        res = self.runner.run(
            [
                "tmux",
                "list-sessions",
                "-F",
                "#{session_name}\t#{session_id}:#{session_created}",
            ],
            timeout=3.0,
        )
        if res.returncode != 0:
            return None
        for line in res.stdout.splitlines():
            parts = line.split("\t", 1)
            if len(parts) == 2 and parts[0].strip() == session:
                return parts[1].strip() or None
        return None

    def list_sessions_tristate(self) -> Tuple[TriState, List[str], str]:
        res = self.runner.run(["tmux", "list-sessions", "-F", "#{session_name}"], timeout=3.0)
        if res.returncode == 0:
            return (
                TriState.PRESENT,
                [line.strip() for line in res.stdout.splitlines() if line.strip()],
                "",
            )
        err_low = (res.stderr or "").lower()
        if res.returncode == 1 and (
            not err_low
            or "no server running" in err_low
            or "error connecting to" in err_low
        ):
            return TriState.ABSENT, [], ""
        return TriState.ERROR, [], (res.stderr or f"tmux list-sessions rc={res.returncode}").strip()

    def list_sessions(self) -> List[str]:
        _, sessions, _ = self.list_sessions_tristate()
        return sessions

    def list_panes(self, session: str) -> List[str]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", f"={session}", "-F", "#{pane_id}"], timeout=3.0
        )
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]

    def list_pane_tree_pids(self, session: str) -> List[int]:
        """Return pane root PIDs and direct/descendant PIDs belonging to a tmux session."""
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", f"={session}", "-F", "#{pane_pid}"], timeout=3.0
        )
        if res.returncode != 0:
            return []
        roots = [int(ln.strip()) for ln in res.stdout.splitlines() if ln.strip().isdigit()]
        if not roots:
            return []
        ps_res = self.runner.run(["ps", "-eo", "pid=,ppid="], timeout=2.0)
        if ps_res.returncode != 0:
            return roots
        children: Dict[int, List[int]] = {}
        for line in ps_res.stdout.splitlines():
            parts = line.split()
            if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
                children.setdefault(int(parts[1]), []).append(int(parts[0]))
        all_pids: List[int] = []
        queue = list(roots)
        seen = set(roots)
        while queue:
            cur = queue.pop(0)
            all_pids.append(cur)
            for ch in children.get(cur, ()):
                if ch not in seen:
                    seen.add(ch)
                    queue.append(ch)
        return all_pids

    def list_panes_with_dead_flag(self, session: str) -> List[Tuple[str, bool]]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", f"={session}", "-F", "#{pane_id} #{pane_dead}"],
            timeout=3.0,
        )
        if res.returncode != 0:
            return []
        panes: List[Tuple[str, bool]] = []
        for line in res.stdout.splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            pid = parts[0]
            dead = len(parts) >= 2 and parts[1] == "1"
            panes.append((pid, dead))
        return panes

    def send_sigint(self, session: str) -> None:
        panes = self.list_panes_with_dead_flag(session)
        if panes:
            for pane_id, is_dead in panes:
                if not is_dead:
                    self.runner.run(["tmux", "send-keys", "-t", pane_id, "C-c"], timeout=2.0)
            return
        for pane in self.list_panes(session):
            self.runner.run(["tmux", "send-keys", "-t", pane, "C-c"], timeout=2.0)

    def stop_session(
        self,
        session: str,
        *,
        expected_token: Optional[str] = None,
        grace_seconds: float = 2.0,
        wait_panes_dead: bool = False,
        preserve_on_timeout: bool = False,
    ) -> Tuple[bool, str]:
        state, cur_tok, err = self.probe_session(session)
        if state == TriState.ABSENT:
            return True, "已不存在"
        if state == TriState.ERROR:
            return False, f"检查 tmux 会话失败：{err}"
        if expected_token and cur_tok and cur_tok != expected_token:
            return (
                False,
                f"会话身份不匹配（期望 {expected_token}，当前 {cur_tok}），拒绝误杀后起同名会话",
            )

        self.send_sigint(session)
        deadline = time.monotonic() + max(0.2, grace_seconds)
        while time.monotonic() < deadline:
            st_now, _, _ = self.probe_session(session)
            if st_now == TriState.ABSENT:
                return True, "已优雅退出"
            if wait_panes_dead:
                panes = self.list_panes_with_dead_flag(session)
                if panes and all(is_dead for _, is_dead in panes):
                    break
            time.sleep(0.15)
        else:
            if preserve_on_timeout:
                st_still, _, _ = self.probe_session(session)
                if st_still != TriState.ABSENT:
                    return (
                        False,
                        f"等待 {grace_seconds:.1f}s 超时，保留会话 {session} 以便完成写盘（请稍后重试停止）",
                    )

        self.runner.run(["tmux", "kill-session", "-t", f"={session}"], timeout=3.0)
        st_final, _, err_final = self.probe_session(session)
        if st_final == TriState.ABSENT:
            return True, "已终止会话"
        return False, f"会话仍存活或状态不可确认 ({st_final.value}: {err_final})"

    def set_global_env(self, key: str, value: str) -> None:
        if self.list_sessions():
            self.runner.run(["tmux", "set-environment", "-g", key, value], timeout=2.0)


class DockerAdapter:
    def __init__(self, runner: CommandRunner) -> None:
        self.runner = runner

    def probe_container(self, container: str) -> Tuple[TriState, Optional[str], str]:
        """Return (PRESENT if running | ABSENT if stopped/not-found | ERROR if daemon error, token, detail)."""
        res = self.runner.run(
            [
                "docker",
                "inspect",
                "-f",
                "{{.State.Running}}\t{{.Id}}:{{.State.StartedAt}}",
                container,
            ],
            timeout=5.0,
        )
        if res.returncode == 0:
            parts = res.stdout.strip().split("\t", 1)
            running = parts[0].strip().lower() == "true"
            tok = parts[1].strip() if len(parts) == 2 and parts[1].strip() else None
            return (TriState.PRESENT if running else TriState.ABSENT), tok, ""
        err_low = (res.stderr or "").lower()
        if "no such object" in err_low or "no such container" in err_low:
            return TriState.ABSENT, None, ""
        return TriState.ERROR, None, (res.stderr or res.stdout or f"docker rc={res.returncode}").strip()

    def is_running(self, container: str) -> bool:
        st, _, _ = self.probe_container(container)
        return st == TriState.PRESENT

    def start_container(self, container: str) -> CmdResult:
        return self.runner.run(["docker", "start", container], timeout=15.0)

    def stop_container(
        self,
        container: str,
        *,
        expected_token: Optional[str] = None,
        timeout_s: int = 10,
    ) -> Tuple[bool, str]:
        st, cur_tok, err = self.probe_container(container)
        if st == TriState.ABSENT:
            return True, "容器未运行"
        if st == TriState.ERROR:
            return False, f"检查容器状态失败：{err}"
        if expected_token and cur_tok and cur_tok != expected_token:
            return (
                False,
                f"容器启动实例不匹配（期望 {expected_token}，当前 {cur_tok}），拒绝误停外部容器实例",
            )
        self.runner.run(
            ["docker", "stop", "--timeout", str(timeout_s), container],
            timeout=float(timeout_s + 8),
        )
        st_after, _, err_after = self.probe_container(container)
        if st_after == TriState.ABSENT:
            return True, "容器已停止"
        return False, f"容器停止后仍运行或不可确认 ({st_after.value}: {err_after})"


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
    """Best-effort local PID lookup for a ROS node name (only for diagnostic/ownership matching)."""
    base = node_name.lstrip("/").split("/")[-1]
    if not base:
        return []
    # Match either `__node:=keep_alive_zero` or script name `keep_zero.py` for `/keep_alive_zero`
    patterns = [f"__node:={base}", f"/{base}([[:space:]]|$)"]
    if base == "keep_alive_zero":
        patterns.append("keep_zero\\.py")
    regex = "(" + "|".join(patterns) + ")"
    res = runner.run(["pgrep", "-f", regex], timeout=2.0)
    if res.returncode != 0:
        return []
    my_pid = os.getpid()
    pids = []
    for tok in res.stdout.splitlines():
        tok = tok.strip()
        if tok.isdigit() and int(tok) != my_pid:
            pids.append(int(tok))
    return sorted(set(pids))


def interruptible_sleep(
    seconds: float, should_abort: Callable[[], bool], step: float = 0.15
) -> bool:
    """Sleep up to `seconds`, returning False immediately if `should_abort()` fires."""
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        if should_abort():
            return False
        remaining = deadline - time.monotonic()
        time.sleep(min(step, max(0.01, remaining)))
    return not should_abort()
