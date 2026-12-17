"""Offline checks. No real DDS, tmux, or wireless connection."""
from pathlib import Path
import os
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from nav_ctl.cmd_vel_bridge import check_run, check_wifi, dds_env, source_pid, supervise
from nav_ctl.models import RuntimeState
from nav_ctl.state_lock import StateStore


class GuardTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = StateStore(tmp.name)
        self.state = RuntimeState(phase="READY", run_id="current")
        self.state.owned.nav_tmux_session = "nav"
        self.state.owned.nav_session_token = "$3:123"
        self.store.save(self.state)

    def test_only_current_local_run(self):
        token = check_run(self.store)
        for k, v in (("phase", "STOPPING"), ("run_id", "new"), ("ros_domain_id", "43"),
                     ("ros_domain_id", "42"), ("ros_localhost_only", "0"), ("stop_epoch", 2)):
            changed = self.store.load()
            setattr(changed, k, v)
            self.store.save(changed)
            with self.assertRaises(RuntimeError, msg=k):
                check_run(self.store, token)
            self.store.save(self.state)
        for path in (self.store.stop_flag_path, self.store.fault_marker_path):
            path.touch()
            with self.assertRaises(RuntimeError):
                check_run(self.store, token)
            path.unlink()

    def test_pinned_wifi(self):
        runner = Mock()
        wifi = "TITA4252955\n6917c95a-0aa3-4ed5-9531-083d5d700e29\n10.42.0.2/24\n"
        runner.run.return_value = Mock(returncode=0, stdout=wifi)
        check_wifi(runner)
        for old in ("10.42.0.2", "TITA4252955", "6917c95a"):
            runner.run.return_value.stdout = wifi.replace(old, "changed")
            with self.assertRaises(RuntimeError):
                check_wifi(runner)

    @patch("nav_ctl.cmd_vel_bridge.TmuxAdapter")
    def test_keep_zero_ownership(self, adapter):
        tmux = adapter.return_value
        tmux.get_session_token.return_value = "$3:123"
        tmux.list_pane_tree_pids.return_value = [123]
        token = check_run(self.store)
        with patch.object(Path, "read_bytes", side_effect=[
            b"python3\0/install/keep_zero.py\0", b"ROS_DOMAIN_ID=52\0ROS_LOCALHOST_ONLY=1\0"
        ]):
            self.assertEqual(source_pid(Mock(), token), 123)
        tmux.get_session_token.return_value = "$3:456"
        with self.assertRaises(RuntimeError):
            source_pid(Mock(), token)

    @patch("nav_ctl.cmd_vel_bridge.WifiWatch")
    @patch("nav_ctl.cmd_vel_bridge.subprocess.Popen")
    def test_stop_closes_supervisor_channel(self, popen, wifi):
        proc = popen.return_value
        token = check_run(self.store)

        def request_stop():
            self.store.stop_flag_path.touch()
            return None

        proc.poll.side_effect = request_stop
        with self.assertRaises(RuntimeError):
            supervise("mock", self.store, token, os.getpid())
        proc.wait.assert_called_once()
        self.assertEqual(popen.call_args.args[0][-1], "42")
        self.assertEqual(popen.call_args.kwargs["env"]["ROS_LOCALHOST_ONLY"], "0")

    def test_domain_scoped_interfaces(self):
        env = dds_env(self.store.runtime_dir)
        import xml.etree.ElementTree as ET
        result = {}
        max_auto = {}
        for uri in env["CYCLONEDDS_URI"].split(","):
            domain = ET.parse(uri.removeprefix("file://")).getroot()[0]
            result[domain.attrib["Id"]] = domain[0][0][0].attrib["address"]
            cap = domain.find(".//{https://cdds.io/config}MaxAutoParticipantIndex")
            max_auto[domain.attrib["Id"]] = cap.text if cap is not None else None
        self.assertEqual(result, {"52": "127.0.0.1", "42": "10.42.0.2"})
        self.assertEqual(max_auto["52"], "64")
        self.assertEqual(env["ROS_LOCALHOST_ONLY"], "0")
        domain42 = ET.parse(env["CYCLONEDDS_URI"].split(",")[1].removeprefix("file://")).getroot()[0]
        peers42 = [p.attrib.get("address") for p in domain42.findall(".//{https://cdds.io/config}Peer")]
        self.assertIn("10.42.0.1", peers42)
