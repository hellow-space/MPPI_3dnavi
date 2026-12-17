"""Check mode selection, unified arbitration, and shutdown through the four public scripts."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = PROJECT_ROOT / "scripts"
PROFILES = ("height_jump", "height_obstacle")


class HeightStackTest(unittest.TestCase):
    def test_start_preview_selects_navigation_after_elevation(self):
        for profile in PROFILES:
            with self.subTest(profile=profile):
                result = subprocess.run(
                    [SCRIPTS / f"start_all_{profile}.sh", "--dry-run"],
                    cwd="/",
                    check=True,
                    capture_output=True,
                    text=True,
                )
                commands = [
                    line for line in result.stdout.splitlines() if line.startswith("[预览]")
                ]
                stages = [
                    "livo_system",
                    "raw_elevation.launch.py",
                    f"start_navigation_session {profile} ",
                ]
                self.assertEqual(
                    [stage for command in commands for stage in stages if stage in command],
                    stages,
                )
                self.assertIn("ROS_DOMAIN_ID=52", result.stdout)
                self.assertIn("ROS_LOCALHOST_ONLY=1", result.stdout)
                self.assertNotIn("ROS_DOMAIN_ID=42", result.stdout)
                self.assertNotIn("start_livo.sh", result.stdout)

    def test_obstacle_cli_preview_shows_managed_local_stack(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = subprocess.run(
                [SCRIPTS / "nav_ctl.sh", "--state-dir", tmp, "start", "height_obstacle", "--dry-run"],
                env=dict(os.environ, ROS_DOMAIN_ID="42", ROS_LOCALHOST_ONLY="0",
                         CYCLONEDDS_URI="file:///wifi.xml", RMW_IMPLEMENTATION="rmw_fastrtps_cpp"),
                check=True, capture_output=True, text=True,
            )
            self.assertIn("livo_system", result.stdout)
            self.assertIn("ROS_DOMAIN_ID=52", result.stdout)
            self.assertIn("ROS_LOCALHOST_ONLY=1", result.stdout)
            self.assertNotIn("start_livo.sh", result.stdout)

    def test_stop_does_not_kill_unclaimed_shared_container(self):
        """Ordinary stop_all_height_*.sh must NOT blindly stop an unclaimed elevation_env container."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            fake_bin = tmp_path / "bin"
            fake_bin.mkdir()
            state_dir = tmp_path / "state"
            state_dir.mkdir()
            log = tmp_path / "calls"
            log.write_text("")

            (fake_bin / "docker").write_text(
                '#!/bin/sh\n'
                'echo "docker $*" >> "$CALL_LOG"\n'
                'if [ "$1" = "inspect" ]; then printf "true\\text_cid:1\\n"; exit 0; fi\n'
                'exit 0\n'
            )
            (fake_bin / "tmux").write_text(
                '#!/bin/sh\n'
                'echo "tmux $*" >> "$CALL_LOG"\n'
                'exit 1\n'
            )
            (fake_bin / "docker").chmod(0o755)
            (fake_bin / "tmux").chmod(0o755)

            env = dict(
                os.environ,
                PATH=str(fake_bin) + os.pathsep + os.environ["PATH"],
                CALL_LOG=str(log),
                MPPI_NAV_CTL_STATE_DIR=str(state_dir),
                ROS_DOMAIN_ID="94",
                RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
            )
            for profile in PROFILES:
                with self.subTest(profile=profile):
                    log.write_text("")
                    res = subprocess.run(
                        ["/bin/bash", str(SCRIPTS / f"stop_all_{profile}.sh")],
                        cwd="/",
                        env=env,
                        capture_output=True,
                        text=True,
                    )
                    self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                    calls = log.read_text().splitlines()
                    self.assertFalse(
                        any(c.startswith("docker stop") for c in calls),
                        f"Unclaimed container was stopped! calls={calls}",
                    )

    def test_stop_finishes_cleanup_after_docker_failure_and_retains_claim(self):
        """When resources ARE claimed, docker stop failure still cleans LIVO, exits 1, and retains failed container claim."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            fake_bin = tmp_path / "bin"
            fake_bin.mkdir()
            livo_dir = tmp_path / "livo"
            livo_dir.mkdir()
            log = tmp_path / "calls"

            (livo_dir / "stop_livo.sh").write_text(
                '#!/bin/sh\necho "stop_livo.sh" >> "$CALL_LOG"\nexit 0\n'
            )
            (livo_dir / "stop_livo.sh").chmod(0o755)

            # docker inspect reports running (matches both name and container ID 'cid_1'); docker stop fails with rc=1!
            (fake_bin / "docker").write_text(
                '#!/bin/sh\n'
                'echo "docker $*" >> "$CALL_LOG"\n'
                'if [ "$1" = "inspect" ]; then printf "true\\tcid_1:started\\n"; exit 0; fi\n'
                'exit 1\n'
            )
            # tmux reports absent after stop_livo
            (fake_bin / "tmux").write_text(
                '#!/bin/sh\n'
                'echo "tmux $*" >> "$CALL_LOG"\n'
                'exit 1\n'
            )
            (fake_bin / "docker").chmod(0o755)
            (fake_bin / "tmux").chmod(0o755)

            for profile in PROFILES:
                with self.subTest(profile=profile):
                    state_dir = tmp_path / f"state_{profile}"
                    state_dir.mkdir()
                    (state_dir / "runtime_state.json").write_text(
                        json.dumps(
                            {
                                "phase": "READY",
                                "generation": 1,
                                "profile": profile,
                                "owned": {
                                    "nav_tmux_session": f"mppi_nav_{profile}",
                                    "nav_session_token": "$1:100",
                                    "started_elevation_container": True,
                                    "elevation_container_token": "cid_1:started",
                                    "livo_tmux_session": "livo_system",
                                    "livo_session_token": "$2:100",
                                },
                            }
                        ),
                        encoding="utf-8",
                    )
                    log.write_text("")
                    env = dict(
                        os.environ,
                        PATH=str(fake_bin) + os.pathsep + os.environ["PATH"],
                        CALL_LOG=str(log),
                        MPPI_NAV_CTL_STATE_DIR=str(state_dir),
                        MPPI_LIVO_SCRIPT_DIR=str(livo_dir),
                        ROS_DOMAIN_ID="94",
                        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                    )
                    result = subprocess.run(
                        ["/bin/bash", str(SCRIPTS / f"stop_all_{profile}.sh")],
                        cwd="/",
                        env=env,
                        capture_output=True,
                        text=True,
                    )
                    self.assertEqual(result.returncode, 1)
                    calls = log.read_text().splitlines()
                    self.assertTrue(
                        any("docker stop --timeout 10 cid_1" in c for c in calls),
                        f"Expected instance-ID docker stop, got calls={calls}",
                    )
                    self.assertTrue(any("tmux has-session -t =livo_system" in c for c in calls))
                    saved = json.loads((state_dir / "runtime_state.json").read_text(encoding="utf-8"))
                    self.assertEqual(saved["phase"], "FAULT")
                    self.assertTrue(saved["owned"]["started_elevation_container"])
                    self.assertIsNone(saved["owned"]["nav_tmux_session"])
                    self.assertIsNone(saved["owned"]["livo_tmux_session"])


if __name__ == "__main__":
    unittest.main()
