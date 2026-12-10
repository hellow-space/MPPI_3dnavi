"""Injectable OS, tmux, Docker, Git, and disk adapters with tri-state observability and strict instance-ID binding."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import http.client
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
from urllib.parse import quote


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


def _parse_tmux_session_id(token: Optional[str]) -> Optional[str]:
    """Extract immutable tmux session_id (e.g. '$3') from '<session_id>:<created>' token."""
    if not token:
        return None
    head = token.split(":", 1)[0].strip()
    return head if head else None


def _parse_docker_container_id(token: Optional[str]) -> Optional[str]:
    """Extract immutable Docker container ID from '<container_id>:<StartedAt>' token."""
    if not token:
        return None
    head = token.split(":", 1)[0].strip()
    return head if head else None


class TmuxAdapter:
    def __init__(self, runner: CommandRunner) -> None:
        self.runner = runner

    def probe_session(self, session: str) -> Tuple[TriState, Optional[str], str]:
        """Return (PRESENT|ABSENT|ERROR, session_token '<id>:<created>', detail)."""
        res = self.runner.run(["tmux", "has-session", "-t", f"={session}"], timeout=3.0)
        if res.returncode == 0:
            tok = self.get_session_token(session)
            return TriState.PRESENT, tok, ""
        if res.returncode in (124, 127):
            return (
                TriState.ERROR,
                None,
                (res.stderr or res.stdout or f"tmux rc={res.returncode}").strip(),
            )
        err_low = (res.stderr or "").lower()
        if res.returncode == 1 and (
            not err_low
            or "can't find session" in err_low
            or "no server running" in err_low
            or "error connecting to" in err_low
            or "no current client" in err_low
        ):
            return TriState.ABSENT, None, ""
        return TriState.ERROR, None, (res.stderr or f"tmux rc={res.returncode}").strip()

    def probe_token_alive(self, expected_token: str) -> Tuple[TriState, str]:
        """Verify whether the EXACT tmux session instance matching `expected_token` still exists."""
        res = self.runner.run(
            [
                "tmux",
                "list-sessions",
                "-F",
                "#{session_name}\t#{session_id}:#{session_created}",
            ],
            timeout=3.0,
        )
        if res.returncode == 0:
            for line in res.stdout.splitlines():
                parts = line.split("\t", 1)
                if len(parts) == 2 and parts[1].strip() == expected_token:
                    return TriState.PRESENT, ""
            return TriState.ABSENT, ""
        err_low = (res.stderr or "").lower()
        if res.returncode == 1 and (
            not err_low
            or "no server running" in err_low
            or "error connecting to" in err_low
        ):
            return TriState.ABSENT, ""
        return TriState.ERROR, (res.stderr or f"tmux list-sessions rc={res.returncode}").strip()

    def create_session_atomic(
        self,
        session: str,
        *,
        window_name: str = "main",
        command: Optional[str] = None,
        run_id: Optional[str] = None,
        timeout: float = 5.0,
    ) -> Tuple[bool, Optional[str], str]:
        """Atomically create a new tmux session without replacing existing ones, returning its immutable token.

        Uses `tmux new-session -d -s <session> -P -F '#{session_id}:#{session_created}'` so tmux itself
        rejects duplicate names and emits the exact newly created instance token on stdout (zero name-based lookup!).
        """
        cmd = [
            "tmux",
            "new-session",
            "-d",
            "-s",
            session,
            "-n",
            window_name,
            "-P",
            "-F",
            "#{session_id}:#{session_created}",
        ]
        if command:
            cmd.append(command)
        res = self.runner.run(cmd, timeout=timeout)
        if res.returncode != 0:
            err = (res.stderr or res.stdout or f"tmux new-session rc={res.returncode}").strip()
            return False, None, err

        token = ""
        for line in res.stdout.splitlines():
            line = line.strip()
            if line and ":" in line:
                token = line
                break
        if not token:
            return False, None, "tmux new-session 未返回有效实例 token"

        sid = _parse_tmux_session_id(token)
        if run_id and sid:
            self.runner.run(
                ["tmux", "set-environment", "-t", sid, "MPPI_NAV_CTL_RUN_ID", run_id],
                timeout=2.0,
            )
        return True, token, ""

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

    def _target_for(self, session: str, expected_token: Optional[str]) -> str:
        """Prefer immutable tmux session_id ('$N') over mutable session name whenever token is known."""
        sid = _parse_tmux_session_id(expected_token)
        if sid:
            return sid
        return f"={session}"

    def list_panes(self, target: str) -> List[str]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", target, "-F", "#{pane_id}"], timeout=3.0
        )
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]

    def list_panes_with_dead_flag(self, target: str) -> List[Tuple[str, bool]]:
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", target, "-F", "#{pane_id} #{pane_dead}"],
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

    def list_pane_tree_pids(self, session: str, expected_token: Optional[str] = None) -> List[int]:
        """Return pane root PIDs and direct/descendant PIDs belonging to a tmux session."""
        target = self._target_for(session, expected_token)
        res = self.runner.run(
            ["tmux", "list-panes", "-s", "-t", target, "-F", "#{pane_pid}"], timeout=3.0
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

    def send_sigint(
        self,
        session: str,
        *,
        expected_token: Optional[str] = None,
        require_token: bool = True,
    ) -> Tuple[bool, str]:
        """Send Ctrl-C to every non-dead pane of the verified session instance (targeted by session_id)."""
        if require_token:
            if not expected_token:
                return False, f"会话 {session} 缺少实例 token，拒绝按名称发 SIGINT"
            st_tok, err_tok = self.probe_token_alive(expected_token)
            if st_tok == TriState.ERROR:
                return False, f"核验会话实例 {expected_token} 失败：{err_tok}"
            if st_tok == TriState.ABSENT:
                return False, f"认领实例 {expected_token} 已不存在或已被同名新会话替换，拒绝发 SIGINT"

        target = self._target_for(session, expected_token)
        panes = self.list_panes_with_dead_flag(target)
        if panes:
            for pane_id, is_dead in panes:
                if not is_dead:
                    self.runner.run(["tmux", "send-keys", "-t", pane_id, "C-c"], timeout=2.0)
            return True, "ok"
        for pane in self.list_panes(target):
            self.runner.run(["tmux", "send-keys", "-t", pane, "C-c"], timeout=2.0)
        return True, "ok"

    def stop_session(
        self,
        session: str,
        *,
        expected_token: Optional[str] = None,
        require_token: bool = True,
        grace_seconds: float = 2.0,
        wait_panes_dead: bool = False,
        preserve_on_timeout: bool = False,
    ) -> Tuple[bool, str]:
        """End-to-end instance-bound stop: never kills a foreign session that reuses `session` name."""
        state, cur_tok, err = self.probe_session(session)
        if state == TriState.ERROR:
            return False, f"检查 tmux 会话失败：{err}"

        if require_token:
            if not expected_token:
                if state == TriState.ABSENT:
                    return True, "已不存在"
                return False, f"会话 {session} 缺少实例 token，拒绝按名称盲杀"
            st_inst, err_inst = self.probe_token_alive(expected_token)
            if st_inst == TriState.ERROR:
                return False, f"核验会话实例 {expected_token} 失败：{err_inst}"
            if st_inst == TriState.ABSENT:
                if state == TriState.PRESENT:
                    return (
                        False,
                        f"会话身份不匹配（期望 {expected_token}，当前同名会话 {cur_tok or '未知'}），拒绝误杀外部同名会话",
                    )
                return True, "已不存在"
        else:
            if state == TriState.ABSENT:
                return True, "已不存在"

        target = self._target_for(session, expected_token)
        ok_sig, msg_sig = self.send_sigint(
            session, expected_token=expected_token, require_token=require_token
        )
        if not ok_sig:
            return False, msg_sig

        deadline = time.monotonic() + max(0.2, grace_seconds)
        while time.monotonic() < deadline:
            if expected_token:
                st_now, _ = self.probe_token_alive(expected_token)
            else:
                st_now, _, _ = self.probe_session(session)
            if st_now == TriState.ABSENT:
                # Our claimed instance A is GONE (even if a foreign session B took the name!)
                return True, "认领实例已优雅退出"
            if wait_panes_dead:
                panes = self.list_panes_with_dead_flag(target)
                if panes and all(is_dead for _, is_dead in panes):
                    break
            time.sleep(0.15)
        else:
            if preserve_on_timeout:
                st_still = (
                    self.probe_token_alive(expected_token)[0]
                    if expected_token
                    else self.probe_session(session)[0]
                )
                if st_still != TriState.ABSENT:
                    return (
                        False,
                        f"等待 {grace_seconds:.1f}s 超时，保留会话 {session}({expected_token}) 以便完成写盘（请稍后重试停止）",
                    )

        # Re-verify exact instance identity immediately BEFORE kill-session!
        if expected_token:
            st_prekill, err_prekill = self.probe_token_alive(expected_token)
            if st_prekill == TriState.ABSENT:
                return True, "认领实例已退出（未越权终止后续同名会话）"
            if st_prekill == TriState.ERROR:
                return False, f"kill 前核验实例身份失败：{err_prekill}"

        self.runner.run(["tmux", "kill-session", "-t", target], timeout=3.0)

        if expected_token:
            st_final, err_final = self.probe_token_alive(expected_token)
        else:
            st_final, _, err_final = self.probe_session(session)
        if st_final == TriState.ABSENT:
            return True, "已终止认领会话实例"
        return False, f"认领会话实例仍存活或状态不可确认 ({st_final.value}: {err_final})"

    def set_global_env(self, key: str, value: str) -> None:
        if self.list_sessions():
            self.runner.run(["tmux", "set-environment", "-g", key, value], timeout=2.0)


class _UnixSocketHTTPConnection(http.client.HTTPConnection):
    """Minimal stdlib HTTP-over-Unix-domain-socket client for Docker Engine API (zero external deps)."""

    def __init__(self, socket_path: str, timeout: float = 10.0) -> None:
        super().__init__("localhost", timeout=timeout)
        self._socket_path = socket_path

    def connect(self) -> None:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.timeout)
        sock.connect(self._socket_path)
        self.sock = sock


def _resolve_docker_unix_socket(override: Optional[str] = None) -> Optional[str]:
    raw = override or os.environ.get("MPPI_DOCKER_SOCKET") or os.environ.get("DOCKER_HOST") or ""
    if not raw:
        return "/var/run/docker.sock"
    if raw.startswith("unix://"):
        return raw[len("unix://") :]
    if raw.startswith("/"):
        return raw
    return None


class DockerAdapter:
    def __init__(self, runner: CommandRunner, socket_path: Optional[str] = None) -> None:
        self.runner = runner
        self._socket_override = socket_path

    def _engine_request(
        self, method: str, path: str, *, timeout: float = 10.0
    ) -> Tuple[Optional[int], Any, str]:
        """Execute a Docker Engine API request over Unix socket. Returns (status_code, parsed_json_or_text, err)."""
        sock_path = _resolve_docker_unix_socket(self._socket_override)
        if not sock_path:
            return None, None, "不支持非 unix:// 的 DOCKER_HOST"
        conn = _UnixSocketHTTPConnection(sock_path, timeout=timeout)
        try:
            conn.request(method, path, headers={"Host": "localhost"})
            resp = conn.getresponse()
            body = resp.read().decode("utf-8", "replace").strip()
            parsed: Any = None
            if body:
                try:
                    parsed = json.loads(body)
                except json.JSONDecodeError:
                    parsed = body
            return resp.status, parsed, ""
        except OSError as exc:
            return None, None, str(exc)
        finally:
            try:
                conn.close()
            except Exception:
                pass

    def probe_container(self, container: str) -> Tuple[TriState, Optional[str], str]:
        """Return (PRESENT if running | ABSENT if stopped/not-found | ERROR if daemon error, token '<id>:<StartedAt>', detail)."""
        # Prefer direct Unix Engine API when socket override or explicit DOCKER_HOST=unix:// is set
        if self._socket_override or os.environ.get("MPPI_DOCKER_SOCKET"):
            status, data, err = self._engine_request(
                "GET", f"/containers/{quote(container, safe='')}/json", timeout=5.0
            )
            if status == 200 and isinstance(data, dict):
                st_obj = data.get("State") or {}
                running = bool(st_obj.get("Running", False))
                cid = str(data.get("Id") or "").strip()
                started_at = str(st_obj.get("StartedAt") or "").strip()
                tok = f"{cid}:{started_at}" if cid else None
                return (TriState.PRESENT if running else TriState.ABSENT), tok, ""
            if status == 404:
                return TriState.ABSENT, None, ""
            return TriState.ERROR, None, err or f"Docker Engine API HTTP {status}: {data}"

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

    def start_container_exclusive(
        self, container: str, *, timeout: float = 15.0
    ) -> Tuple[bool, Optional[str], str]:
        """Atomically start `container` by immutable container ID and distinguish HTTP 204 (we started it) vs 304 (already running).

        - If Engine API returns 204: WE started it -> inspect `<id>:<StartedAt>` and return (True, token, 'STARTED_204').
        - If Engine API returns 304: container was ALREADY running externally -> REFUSE claim (False, None, 'ALREADY_RUNNING_304')!
        - Falls back to CommandRunner ONLY when runner is a test stub (not raw CommandRunner) and no explicit unix socket is configured.
        """
        use_engine_api = bool(
            self._socket_override
            or os.environ.get("MPPI_DOCKER_SOCKET")
            or type(self.runner) is CommandRunner
        )
        if use_engine_api:
            st_code, data, err = self._engine_request(
                "GET", f"/containers/{quote(container, safe='')}/json", timeout=5.0
            )
            if st_code == 404:
                return False, None, f"容器 {container} 不存在 (HTTP 404)"
            if st_code != 200 or not isinstance(data, dict):
                return False, None, f"查询容器 {container} 失败：{err or f'HTTP {st_code}: {data}'}"
            cid = str(data.get("Id") or "").strip()
            st_obj = data.get("State") or {}
            pre_started_at = str(st_obj.get("StartedAt") or "").strip()
            if not cid:
                return False, None, f"容器 {container} 未返回有效 Id"
            if bool(st_obj.get("Running", False)):
                return False, None, f"ALREADY_RUNNING_304: 容器 {container}({cid[:12]}) 已在运行，拒绝接管外部实例"

            # Atomic start by immutable container ID: 204 = we started it; 304 = already running externally!
            start_code, start_body, start_err = self._engine_request(
                "POST", f"/containers/{quote(cid, safe='')}/start", timeout=timeout
            )
            if start_code == 304:
                return False, None, f"ALREADY_RUNNING_304: 容器 {container}({cid[:12]}) 在启动瞬间已由外部运行，拒绝认领"
            if start_code != 204:
                return (
                    False,
                    None,
                    f"Docker Engine 启动容器失败：{start_err or f'HTTP {start_code}: {start_body}'}",
                )

            # POST returned 204: WE definitely started `cid`! Retry GET briefly; if GET still fails,
            # return a PENDING_VERIFY token preserving `cid` and `pre_started_at` so ownership is NEVER dropped!
            last_post_err = ""
            for delay_s in (0.0, 0.15, 0.30):
                if delay_s > 0:
                    time.sleep(delay_s)
                post_code, post_data, post_err = self._engine_request(
                    "GET", f"/containers/{quote(cid, safe='')}/json", timeout=5.0
                )
                if post_code == 200 and isinstance(post_data, dict):
                    post_st = post_data.get("State") or {}
                    started_at = str(post_st.get("StartedAt") or "").strip()
                    if bool(post_st.get("Running", False)) and started_at:
                        return True, f"{cid}:{started_at}", "STARTED_204"
                    last_post_err = f"容器状态未就绪(running={post_st.get('Running')}, started_at={started_at})"
                else:
                    last_post_err = post_err or f"HTTP {post_code}"

            pending_tok = f"PENDING_VERIFY:{cid}:{pre_started_at}"
            return (
                False,
                pending_tok,
                f"STARTED_204_VERIFY_PENDING: 容器 {container}({cid[:12]}) 已由本次 204 启动但启动后核验失败({last_post_err})，已保留待核验 ID",
            )

        # Test-stub fallback path (for injected FakeSystemRunner): requires runner to support exclusive start status!
        res = self.runner.run(["docker", "start-exclusive", container], timeout=timeout)
        if res.returncode == 34 or "ALREADY_RUNNING_304" in (res.stderr or res.stdout):
            return False, None, f"ALREADY_RUNNING_304: 容器 {container} 已由外部运行，拒绝认领"
        if res.returncode != 0:
            return False, None, (res.stderr or res.stdout or f"docker start rc={res.returncode}").strip()
        tok = ""
        for line in res.stdout.splitlines():
            line = line.strip()
            if line and ":" in line:
                tok = line
                break
        if not tok:
            return False, None, "docker start-exclusive 未返回实例 token"
        return True, tok, "STARTED_204"

    def stop_container(
        self,
        container: str,
        *,
        expected_token: Optional[str] = None,
        require_token: bool = True,
        timeout_s: int = 10,
    ) -> Tuple[bool, str]:
        """Instance-bound container stop: targets immutable container ID and handles PENDING_VERIFY tokens."""
        # Handle PENDING_VERIFY:<cid>:<pre_started_at> (POST returned 204, immediate GET failed):
        if expected_token and expected_token.startswith("PENDING_VERIFY:"):
            rest = expected_token[len("PENDING_VERIFY:") :]
            parts = rest.split(":", 1)
            pending_cid = parts[0].strip()
            pre_started_at = parts[1].strip() if len(parts) == 2 else ""
            if not pending_cid:
                return False, "待核验容器 token 缺少不可变 ID，维持故障"
            st_p, cur_p_tok, err_p = self.probe_container(pending_cid)
            if st_p == TriState.ERROR:
                return (
                    False,
                    f"204 已启动容器 ({pending_cid[:12]}) 仍无法核验（禁止无证据盲停或报完成）：{err_p}",
                )
            if st_p == TriState.ABSENT:
                return True, "待核验 204 容器实例已停止"
            if not cur_p_tok:
                return False, f"204 已启动容器 ({pending_cid[:12]}) 缺少有效实例 token，维持故障"
            cur_cid, cur_started_at = (
                cur_p_tok.split(":", 1) if ":" in cur_p_tok else (cur_p_tok, "")
            )
            if cur_cid != pending_cid or (pre_started_at and cur_started_at == pre_started_at):
                return (
                    False,
                    f"待核验容器身份变化或不匹配（期望 cid={pending_cid[:12]} 且 StartedAt!={pre_started_at}，当前={cur_p_tok}），维持故障",
                )
            # Identity verified after recovery -> promote to verified token and stop by immutable ID!
            expected_token = cur_p_tok

        st, cur_tok, err = self.probe_container(container)
        if st == TriState.ABSENT:
            return True, "容器未运行"
        if st == TriState.ERROR:
            return False, f"检查容器状态失败：{err}"

        if require_token:
            if not expected_token or not cur_tok:
                return False, f"容器 {container} 缺少实例 token（期望={expected_token}，当前={cur_tok}），拒绝按名称盲停"
            if cur_tok != expected_token:
                return (
                    False,
                    f"容器启动实例不匹配（期望 {expected_token}，当前 {cur_tok}），拒绝误停外部容器实例",
                )

        target = _parse_docker_container_id(expected_token) or container
        if self._socket_override or os.environ.get("MPPI_DOCKER_SOCKET"):
            code, body, stop_err = self._engine_request(
                "POST",
                f"/containers/{quote(target, safe='')}/stop?t={int(timeout_s)}",
                timeout=float(timeout_s + 8),
            )
            if code not in (204, 304, 404):
                return False, f"Docker Engine 停止容器失败：{stop_err or f'HTTP {code}: {body}'}"
        else:
            self.runner.run(
                ["docker", "stop", "--timeout", str(timeout_s), target],
                timeout=float(timeout_s + 8),
            )
        st_after, tok_after, err_after = self.probe_container(target)
        if st_after == TriState.ABSENT:
            return True, "认领容器实例已停止"
        if expected_token and tok_after and tok_after != expected_token:
            return False, f"容器已被替换重启为新实例 ({tok_after})"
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
