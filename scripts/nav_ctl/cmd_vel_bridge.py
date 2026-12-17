"""Foreground supervisor for the single 52 -> 42 velocity output."""
import argparse
import fcntl
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time

import dbus

from .ros_network import NAVIGATION_NETWORK
from .state_lock import StateStore
from .system_adapters import CommandRunner, TmuxAdapter

IFACE = "wlP1p1s0"
SSID = "TITA4252955"
PROFILE = "6917c95a-0aa3-4ed5-9531-083d5d700e29"
ADDRESS = "10.42.0.2"
DOG_PEER = "10.42.0.1"
NM = "org.freedesktop.NetworkManager"


def check_wifi(runner):
    result = runner.run(["nmcli", "-g", "GENERAL.CONNECTION,GENERAL.CON-UUID,IP4.ADDRESS",
                         "device", "show", IFACE], timeout=2)
    if result.returncode or result.stdout.splitlines() != [SSID, PROFILE, ADDRESS + "/24"]:
        raise RuntimeError(f"需要 {IFACE} 连接 {SSID} ({ADDRESS}/24)，当前 " +
                           " ".join(result.stdout.splitlines()))


class WifiWatch:
    """Pin a single NetworkManager activation. Never follow a reconnect."""
    def __init__(self):
        self.bus = dbus.SystemBus()
        manager = self.bus.get_object(NM, "/org/freedesktop/NetworkManager")
        self.device = manager.GetDeviceByIpIface(IFACE, dbus_interface=NM)
        self.connection = self.get(self.device, "Device", "ActiveConnection")
        if self.connection == "/" or self.get(self.connection, "Connection.Active", "Uuid") != PROFILE:
            raise RuntimeError("TITA 连接未激活")
        ap = self.get(self.device, "Device.Wireless", "ActiveAccessPoint")
        if ap == "/" or bytes(self.get(ap, "AccessPoint", "Ssid")) != SSID.encode():
            raise RuntimeError("当前 SSID 不匹配")
        self.ap = ap

    def get(self, path, obj, key):
        proxy = self.bus.get_object(NM, path, introspect=False)
        return proxy.Get(NM + "." + obj, key, dbus_interface=dbus.PROPERTIES_IFACE, timeout=0.5)

    def check(self):
        ip4 = self.get(self.device, "Device", "Ip4Config")
        if (ip4 == "/" or self.get(self.device, "Device", "State") != 100 or
                self.get(self.device, "Device", "ActiveConnection") != self.connection or
                [a["address"] for a in self.get(ip4, "IP4Config", "AddressData")] != [ADDRESS]):
            raise RuntimeError("TITA 热点、接口或地址已变化")


def check_run(store, expected=None):
    state = store.load()
    identity = (state.run_id, state.stop_epoch, state.owned.nav_tmux_session,
                state.owned.nav_session_token)
    if (state.phase != "READY" or not state.run_id or not all(identity[2:]) or
            state.ros_domain_id != "52" or state.ros_localhost_only != "1" or
            state.rmw_implementation != NAVIGATION_NETWORK.rmw or
            store.is_stop_requested() or store.has_fault_latch() or
            (expected is not None and expected != identity)):
        raise RuntimeError(f"需要同一次本机 52 域受管导航保持 READY，当前 {state.phase}")
    return identity


def source_pid(runner, identity):
    session, token = identity[2:]
    tmux = TmuxAdapter(runner)
    if tmux.get_session_token(session) != token:
        raise RuntimeError("导航 tmux 实例不匹配")
    found = []
    for pid in tmux.list_pane_tree_pids(session, expected_token=token):
        try:
            proc = Path("/proc") / str(pid)
            args = (proc / "cmdline").read_bytes().split(b"\0")
            if len(args) < 2 or not args[1].endswith(b"/keep_zero.py"):
                continue
            env = (proc / "environ").read_bytes().split(b"\0")
            if b"ROS_DOMAIN_ID=52" in env and b"ROS_LOCALHOST_ONLY=1" in env:
                found.append(pid)
        except FileNotFoundError:
            continue
    if len(found) != 1:
        raise RuntimeError(f"未找到本次导航唯一的 52 域 keep_zero.py，匹配 PID {found}")
    return found[0]


def dds_env(directory, *, loopback_test=False):
    files = []
    for domain, address in ((52, "127.0.0.1"), (53, "127.0.0.1") if loopback_test else (42, ADDRESS)):
        interface = "" if address == "127.0.0.1" else f' name="{IFACE}"'
        if address == "127.0.0.1":
            multicast = "false"
            discovery = (
                "<Discovery><ParticipantIndex>auto</ParticipantIndex>"
                "<MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>"
                '<Peers><Peer address="127.0.0.1"/></Peers></Discovery>'
            )
        else:
            multicast = "spdp"
            # Add direct unicast SPDP peer to the TITA AP gateway (10.42.0.1) in addition
            # to multicast SPDP, so Wi-Fi multicast loss never blocks dog discovery.
            discovery = f'<Discovery><Peers><Peer address="{DOG_PEER}"/></Peers></Discovery>'
        path = directory / f"domain-{domain}.xml"
        path.write_text(
            f'<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="{domain}">'
            f'<General><Interfaces><NetworkInterface{interface} address="{address}" '
            f'presence_required="true"/></Interfaces><AllowMulticast>{multicast}</AllowMulticast>'
            f'</General>{discovery}</Domain></CycloneDDS>')
        files.append(path.as_uri())
    env = NAVIGATION_NETWORK.child_env()
    env.pop("MPPI_BRIDGE_PANEL", None)
    env.update(ROS_LOCALHOST_ONLY="0", CYCLONEDDS_URI=",".join(files))
    return env


def supervise(binary, store, identity, pid, *, panel=False):
    wifi = WifiWatch()
    wifi.check()
    monitor = select.poll()
    with os.fdopen(os.pidfd_open(pid), "rb", buffering=0) as pidfd, tempfile.TemporaryDirectory() as tmp:
        monitor.register(pidfd, select.POLLIN)
        env = dds_env(Path(tmp))
        if panel:
            # The panel owns the only writer. Monitor hangup even after the C++ worker
            # has read its one receiver selection, including if the panel crashes.
            monitor.register(sys.stdin.fileno(), select.POLLHUP | select.POLLERR)
            env["MPPI_BRIDGE_PANEL"] = "1"
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with parent, child:
            # Seed the lease before exec so the worker can check it before joining either domain.
            check_run(store, identity)
            if monitor.poll(0):
                raise RuntimeError("速度源已退出或面板已关闭速度桥")
            parent.send(struct.pack("=q", time.monotonic_ns()))
            proc = subprocess.Popen([binary, str(child.fileno()), "42"], pass_fds=[child.fileno()],
                                    stdin=subprocess.DEVNULL, env=env)
            child.close()
            try:
                last_wifi_check = time.monotonic()
                while proc.poll() is None:
                    check_run(store, identity)
                    if monitor.poll(0):
                        raise RuntimeError("速度源已退出或面板已关闭速度桥")
                    now = time.monotonic()
                    if now - last_wifi_check >= 0.25:
                        wifi.check()
                        last_wifi_check = now
                    parent.send(struct.pack("=q", time.monotonic_ns()))
                    time.sleep(0.05)
                return proc.returncode
            finally:
                parent.close()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False, description="仅转发 /cmd_vel 52 → 42，默认只做离线检查")
    parser.add_argument("binary", help=argparse.SUPPRESS)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", action="store_true", help="只检查本机环境，不加入 42")
    action.add_argument("--start", action="store_true", help="前台启动，确认静止零速后直接向 42 域发布 /cmd_vel")
    action.add_argument("--panel", metavar="RUN_ID", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.panel is not None and (not args.panel or sys.stdin.isatty()):
        raise RuntimeError("面板模式需要导航运行编号与面板管道")
    store = StateStore()
    runner = CommandRunner()
    with (store.runtime_dir / "cmd_vel_bridge.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("已有速度桥运行")
        failed = False
        try:
            identity = check_run(store)
            if args.panel and identity[0] != args.panel:
                raise RuntimeError("导航运行实例已变化，请刷新面板")
            pid = source_pid(runner, identity)
            print(f"导航 52 已就绪，keep_zero.py PID {pid}")
        except RuntimeError as exc:
            print(exc, file=sys.stderr)
            failed = True
        try:
            check_wifi(runner)
            WifiWatch().check()
            print(f"热点 {SSID} 已连接")
        except RuntimeError as exc:
            print(exc, file=sys.stderr)
            failed = True
        if failed or not (args.start or args.panel):
            print("未打开速度桥，未加入 42 域")
            return int(failed)
        return supervise(args.binary, store, identity, pid, panel=bool(args.panel))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (RuntimeError, OSError, dbus.DBusException) as exc:
        sys.exit(f"速度桥未运行，{exc}")
