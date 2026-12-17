"""Explicit, local-only Humble integration test. Run only while navigation is IDLE."""
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from nav_ctl.cmd_vel_bridge import dds_env, StateStore
from nav_ctl.ros_network import NAVIGATION_NETWORK

os.environ.pop("CYCLONEDDS_URI", None)
os.environ.update(NAVIGATION_NETWORK.child_env())
import rclpy
from geometry_msgs.msg import Twist
from rclpy.context import Context

topic = "/cmd_vel"
binary = Path(os.environ.get("XDG_CACHE_HOME", Path.home()/".cache"))/"mppi_cmd_vel_bridge/cmd_vel_bridge"


def trial(src, dst, mode):
    with tempfile.TemporaryDirectory() as tmp:
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.send(struct.pack("=q", time.monotonic_ns()))
        env = dds_env(Path(tmp), loopback_test=True)
        if mode in ("stop", "late_receiver"):
            env["MPPI_BRIDGE_PANEL"] = "1"
        with parent, child, subprocess.Popen(
                [binary, str(child.fileno()), "53"], pass_fds=[child.fileno()],
                env=env, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE if mode in ("stop", "late_receiver") else None) as worker:
            child.close()
            received = []
            reader = None if mode == "late_receiver" else dst.create_subscription(Twist, topic, lambda x: None, 10)
            pub = src.create_publisher(Twist, topic, 1)
            competitor = None
            started = time.monotonic()
            active = False
            gap_started = None
            gap_resumed = False
            gap_closed = False
            command = Twist()
            if mode == "moving":
                command.linear.x = 0.013
            try:
                while time.monotonic() - started < 8:
                    if worker.poll() is None:
                        try:
                            if not active or mode != "stalled":
                                parent.send(struct.pack("=q", time.monotonic_ns()))
                        except OSError:
                            pass
                    else:
                        break
                    if mode == "late_receiver" and reader is None and time.monotonic() - started > 1.8:
                        assert dst.count_publishers(topic) == 1
                        reader = dst.create_subscription(Twist, topic, lambda x: None, 10)
                    in_handover_gap = False
                    if mode == "handover_gap" and gap_started is not None:
                        elapsed_gap = time.monotonic() - gap_started
                        if elapsed_gap < 0.55:
                            in_handover_gap = True
                        elif not gap_resumed:
                            gap_resumed = True
                            command.linear.x, command.angular.z = 0.025, 0.011
                    if (not active or mode != "timeout") and not in_handover_gap:
                        pub.publish(command)
                    time.sleep(0.04)
                    while reader is not None:
                        taken = reader.handle.take_message(Twist, False)
                        if taken is None:
                            break
                        received.append(taken[0])
                    if received and not command.linear.x:
                        assert received[-1] == Twist()
                        assert src.count_publishers(topic) == 1
                        assert dst.count_publishers(topic) == 1
                        assert dst.count_subscribers(topic) == 1
                        assert not dst.count_publishers("/mock_other")
                        command.linear.x, command.angular.z = 0.013, -0.027
                    if command.linear.x and not active and command in received:
                        active = True
                        if mode == "duplicate":
                            competitor = src.create_publisher(Twist, topic, 1)
                        elif mode == "swap":
                            src.destroy_publisher(pub)
                            pub = src.create_publisher(Twist, topic, 1)
                        elif mode == "target_conflict":
                            competitor = dst.create_publisher(Twist, topic, 1)
                        elif mode == "handover_gap":
                            gap_started = time.monotonic()
                        elif mode in ("stop", "late_receiver"):
                            parent.close()
                    if mode == "handover_gap" and gap_resumed and not gap_closed and command in received:
                        # Must have emitted a fail-safe zero during the 550ms gap and then resumed without dropping!
                        assert worker.poll() is None
                        assert Twist() in received
                        gap_closed = True
                        parent.close()
                if mode == "moving":
                    assert worker.poll() == 1 and not received
                    print("PASS moving (blocked before first output)", flush=True)
                    return
                assert worker.poll() == 1 and active, (mode, worker.poll(), received)
                if mode in ("stop", "late_receiver"):
                    output = worker.stdout.read().splitlines()
                    assert b"MPPI_ARMING" in output and b"MPPI_ACTIVE" in output
                assert len(received) >= 5 and received[-3:] == [Twist()] * 3, received
                print(f"PASS {mode} (52 -> 53) frames={len(received)}", flush=True)
            finally:
                if worker.poll() is None:
                    worker.terminate()
                if competitor:
                    (dst if mode == "target_conflict" else src).destroy_publisher(competitor)
                src.destroy_publisher(pub)
                if reader is not None:
                    dst.destroy_subscription(reader)


if __name__ == "__main__":
    if StateStore().load().phase != "IDLE":
        sys.exit("导航未停止")
    contexts = [Context(), Context()]
    nodes = []
    try:
        for ctx, domain, name in zip(contexts, (52, 53), ("keep_alive_zero", "mock_receiver")):
            ctx.init(args=[], domain_id=domain)
            nodes.append(rclpy.create_node(name, context=ctx))
        time.sleep(1)
        if any(n.count_publishers(topic) or n.count_subscribers(topic) for n in nodes):
            sys.exit("已有速度端点，停止模拟")
        other = nodes[0].create_publisher(Twist, "/mock_other", 1)
        for mode in ("late_receiver", "handover_gap", "timeout", "duplicate", "swap", "target_conflict", "stop", "stalled", "moving"):
            trial(*nodes, mode)
    finally:
        for node in nodes:
            node.destroy_node()
        for ctx in contexts:
            if ctx.ok():
                ctx.shutdown()
