"""Exercise orchestration using stub commands; never launch ROS nodes or Docker."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TimingScriptsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="timing scripts ")
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.log = self.base / "commands"
        self.log.touch()
        self.env = dict(os.environ, PATH=f"{self.base}:{os.environ['PATH']}",
                        CALL_LOG=str(self.log), FASTLIVO_TIMING_DIR=str(self.base / "data"),
                        LIVO_WAIT_SECONDS="0", ELEVATION_WAIT_SECONDS="0",
                        TIMING_STOP_TIMEOUT_SECONDS="0")
        for name, body in {
            "docker": 'exit 0',
            "gnome-terminal": 'exit 0',
            "sleep": 'exit 0',
            "pgrep": 'exit 1',
            "tmux": '''case "$1" in
has-session)
    [[ "${SESSION_EXISTS:-0}" = 1 && "${@: -1}" = =livo_system_timing ]] ||
    [[ "${ORIGINAL_SESSION_EXISTS:-0}" = 1 && "${@: -1}" = =livo_system ]] ;;
list-sessions) exit 1 ;;
list-panes)
    dead=${PANE_DEAD:-1}
    if [[ "${EXIT_AFTER_INTERRUPT:-0}" = 1 && ! -f "$CALL_LOG.interrupted" ]]; then dead=0; fi
    printf '%%10 %s\\n%%11 %s\\n' "$dead" "$dead" ;;
send-keys) touch "$CALL_LOG.interrupted" ;;
respawn-pane)
    if [[ "$*" == *:0.1* ]]; then printf '%s' "${@: -1}" > "$CALL_LOG.lio"; fi ;;
show-environment) printf 'FASTLIVO_TIMING_DIR=/tmp/timing-test\\n' ;;
esac''',
        }.items():
            path = self.base / name
            path.write_text('#!/bin/bash\nprintf "%s " "${0##*/}" >> "$CALL_LOG"\n'
                            'printf "%q " "$@" >> "$CALL_LOG"\nprintf "\\n" >> "$CALL_LOG"\n' + body + '\n')
            path.chmod(0o755)

    def run_script(self, name, *args, **env):
        return subprocess.run(["bash", str(ROOT / "scripts" / name), *args],
                              env=dict(self.env, **env), text=True, capture_output=True)

    def test_start_preview_has_no_side_effects(self):
        result = self.run_script("start_all_height_jump_timing.sh", "--dry-run",
                                 ROS_DOMAIN_ID="42", ROS_LOCALHOST_ONLY="0", CYCLONEDDS_URI="file:///wifi.xml")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("ROS_DOMAIN_ID=42", result.stdout)
        self.assertGreaterEqual(result.stdout.count("ROS_DOMAIN_ID=52"), 5)
        self.assertGreaterEqual(result.stdout.count("ROS_LOCALHOST_ONLY=1"), 5)
        self.assertIn("fastlivo_timing_install/on_optimized_0b4da33", result.stdout)
        self.assertIn("livo_system_timing", result.stdout)
        self.assertFalse((self.base / "data").exists())
        self.assertEqual(self.log.read_text(), "")

    def test_repeated_start_rejected_before_launch(self):
        result = self.run_script("start_all_height_jump_timing.sh", SESSION_EXISTS="1")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("stop_all_height_jump_timing.sh", result.stderr)
        self.assertNotIn("new-session", self.log.read_text())
        self.assertNotIn("docker start", self.log.read_text())

    def test_stop_preview_has_no_side_effects(self):
        result = self.run_script("stop_all_height_jump_timing.sh", "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.log.read_text(), "")

    def test_stop_dead_panes_closes_session_after_interrupt(self):
        result = self.run_script("stop_all_height_jump_timing.sh", SESSION_EXISTS="1", EXIT_AFTER_INTERRUPT="1")
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.log.read_text()
        self.assertLess(calls.index("C-c"), calls.index("kill-session"))
        self.assertIn("docker stop --timeout 10 elevation_env", calls)

    def test_start_selects_diagnostic_prefix_inside_lio_pane(self):
        result = self.run_script("start_all_height_jump_timing.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.log.read_text()
        self.assertIn("new-session -d -s livo_system_timing", calls)
        self.assertIn("fastlivo_timing_install/on_optimized_0b4da33", calls)
        self.assertIn("FASTLIVO_TIMING_DIR", calls)
        self.assertIn("remain-on-exit on", calls)
        self.assertIn("docker start elevation_env", calls)
        self.assertIn("new-session -d -s mppi_nav_height_jump", calls)
        self.assertIn("nav2_params_height_jump.yaml", calls)
        self.assertEqual(len(list((self.base / "data").glob("session_*"))), 1)
        # Execute the actual pane environment setup with only the final launch
        # replaced by a print. This checks shell quoting and paths containing spaces.
        command = shlex.split(Path(str(self.log) + ".lio").read_text())
        self.assertIn("exec ros2 launch fast_livo nav_test.py", command[2])
        command[2] = command[2].replace(
            "exec ros2 launch fast_livo nav_test.py",
            'printf "SELECTED=%s\\nDATA=%s\\nROS=%s\\n" "$(ros2 pkg prefix fast_livo)" "$FASTLIVO_TIMING_DIR" "$ROS_DOMAIN_ID"')
        checked = subprocess.run(command, env=self.env, text=True, capture_output=True)
        self.assertEqual(checked.returncode, 0, checked.stderr)
        self.assertIn("SELECTED=/home/nvidia/.cache/fastlivo_timing_install/on_optimized_0b4da33", checked.stdout)
        self.assertIn(f"DATA={self.base / 'data'}/session_", checked.stdout)
        self.assertIn("ROS=52", checked.stdout)

    def test_stop_timeout_preserves_session_and_reports_failure(self):
        result = self.run_script("stop_all_height_jump_timing.sh", SESSION_EXISTS="1", PANE_DEAD="0")
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn("kill-session", self.log.read_text())
        self.assertIn("未强制", result.stderr)

    def test_stop_refuses_original_system_before_touching_shared_components(self):
        result = self.run_script("stop_all_height_jump_timing.sh", ORIGINAL_SESSION_EXISTS="1")
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn("docker stop", self.log.read_text())
        self.assertNotIn("mppi_nav_height_jump", self.log.read_text())

    def test_stop_absent_timing_session_leaves_shared_components_alone(self):
        result = self.run_script("stop_all_height_jump_timing.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("docker stop", self.log.read_text())
        self.assertNotIn("mppi_nav_height_jump", self.log.read_text())


if __name__ == "__main__":
    unittest.main()
