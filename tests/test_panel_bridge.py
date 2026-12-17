"""Panel bridge lifecycle using a fake worker, with no DDS or live navigation."""
import fcntl
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from nav_ctl.panel_bridge import PanelBridge
from nav_ctl.state_lock import StateStore


class PanelBridgeTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = Path(directory.name)
        self.store = StateStore(root / "state")
        self.command = root / "fake.sh"
        self.command.write_text("""#!/usr/bin/env bash
[[ "$1" == --panel && "$2" == run-a ]] || exit 2
echo 'MPPI_ARMING'
sleep 0.05
echo 'MPPI_ACTIVE'
echo 'MPPI_SUBS 0'
sleep 0.05
echo 'MPPI_SUBS 1 /tita_cmd'
read -r || exit 0
""")
        self.command.chmod(0o700)
        self.bridge = PanelBridge(self.command, self.store, lambda: None, lambda line: None)
        self.addCleanup(self.bridge.stop)

    def wait_for(self, target):
        end = time.monotonic() + 3
        while time.monotonic() < end:
            state = self.bridge.snapshot()
            if state[0] == target:
                return state
            time.sleep(.01)
        self.fail(f"expected {target}, got {state}")

    def test_direct_start_and_independent_stop(self):
        self.assertFalse(self.bridge.start(""))
        self.assertTrue(self.bridge.start("run-a"))
        self.assertFalse(self.bridge.start("run-a"))
        self.wait_for("on")
        end = time.monotonic() + 2
        while time.monotonic() < end and "/tita_cmd" not in self.bridge.snapshot()[2]:
            time.sleep(0.01)
        self.assertIn("/tita_cmd", self.bridge.snapshot()[2])
        self.bridge.stop()
        self.wait_for("off")
        self.assertFalse(self.store.is_stop_requested())

    def test_external_lock_is_never_adopted(self):
        with (self.store.runtime_dir / "cmd_vel_bridge.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            self.bridge.refresh_external()
            self.assertFalse(self.bridge.start("run-a"))
            self.bridge.stop()
            self.assertEqual(self.bridge.snapshot()[0], "external")
        self.bridge.refresh_external()
        self.assertEqual(self.bridge.snapshot()[0], "off")

    def test_cancel_and_restart(self):
        self.bridge.start("run-a")
        self.bridge.stop()
        self.wait_for("off")
        self.assertTrue(self.bridge.start("run-a"))
        self.wait_for("on")
        end = time.monotonic() + 2
        while time.monotonic() < end and "/tita_cmd" not in self.bridge.snapshot()[2]:
            time.sleep(0.01)
        self.assertIn("/tita_cmd", self.bridge.snapshot()[2])
        self.bridge.stop()
        self.wait_for("off")

    def test_exit_without_active_is_error(self):
        self.bridge.start("invalid-run")
        self.wait_for("error")
        self.assertTrue(self.bridge.start("run-a"))
        self.wait_for("on")
        end = time.monotonic() + 2
        while time.monotonic() < end and "/tita_cmd" not in self.bridge.snapshot()[2]:
            time.sleep(0.01)
        self.assertIn("/tita_cmd", self.bridge.snapshot()[2])
        self.bridge.stop()
        self.wait_for("off")

    @unittest.skipUnless(os.environ.get("MPPI_PANEL_TEST_GUI") == "1", "requires a test display")
    def test_tk_switch_direct_and_stop_all(self):
        from unittest.mock import Mock
        from nav_ctl.panel_ui import CORE_LIFECYCLE_NODES, NavControlPanelApp, PanelController
        from nav_ctl.stack_manager import StackActionResult

        manager = Mock()
        manager.status.return_value = {
            "persisted_state": {"phase": "READY", "run_id": "run-a", "profile": "height_obstacle"},
            "ros": {"probe_ok": True, "ros_domain_id": "52", "ros_localhost_only": "1",
                    "lifecycle_states": dict.fromkeys(CORE_LIFECYCLE_NODES, "active"),
                    "cmd_vel_publishers": [{"node": "/keep_alive_zero"}]},
        }
        manager.stop.return_value = StackActionResult(True, "OK", "mock stop")
        ctrl = PanelController(self.command.parent, self.store, stack_mgr=manager)
        ctrl.bridge.command = self.command
        self.bridge = ctrl.bridge
        app = NavControlPanelApp(ctrl)
        self.addCleanup(app._on_close)
        app.root.geometry("800x600")

        def until(check):
            deadline = time.monotonic() + 3
            while not check() and time.monotonic() < deadline:
                app.root.update()
                time.sleep(.01)
            self.assertTrue(check())

        until(lambda: app.btn_bridge.instate(["!disabled"]))
        app.btn_bridge.invoke()
        until(lambda: app.btn_bridge["text"] == "关闭桥接")
        app.btn_stop_all.invoke()
        until(lambda: self.bridge.snapshot()[0] == "off" and not ctrl.is_transition_busy())
        manager.stop.assert_called_once()
        self.assertTrue(self.store.is_stop_requested())
