"""Check mode selection and shutdown through the four public scripts."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
PROFILES = ("height_jump", "height_obstacle")


class HeightStackTest(unittest.TestCase):
    def test_start_preview_selects_navigation_after_elevation(self):
        for profile in PROFILES:
            with self.subTest(profile=profile):
                result = subprocess.run(
                    [SCRIPTS / f"start_all_{profile}.sh", "--dry-run"], cwd="/",
                    check=True, capture_output=True, text=True)
                commands = [line for line in result.stdout.splitlines()
                            if line.startswith("[预览]")]
                stages = ["start_livo.sh", "raw_elevation.launch.py", f"start_navigation_session {profile} "]
                self.assertEqual([stage for command in commands for stage in stages if stage in command],
                                 stages)

    def test_stop_finishes_cleanup_after_docker_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            fake_bin = Path(tmp)
            for name, status in (("bash", 0), ("docker", 1), ("tmux", 1)):
                command = fake_bin / name
                command.write_text(f'#!/bin/sh\necho "{name} $*" >> "$CALL_LOG"\nexit {status}\n')
                command.chmod(0o755)
            log = fake_bin / "calls"
            env = dict(os.environ, PATH=tmp + os.pathsep + os.environ["PATH"], CALL_LOG=str(log))
            for profile in PROFILES:
                with self.subTest(profile=profile):
                    log.write_text("")
                    result = subprocess.run(
                        ["/bin/bash", SCRIPTS / f"stop_all_{profile}.sh"], cwd="/",
                        env=env, capture_output=True, text=True)
                    self.assertEqual(result.returncode, 1)
                    calls = log.read_text().splitlines()
                    self.assertEqual(len(calls), 5)
                    self.assertEqual(calls[0], f"tmux has-session -t mppi_nav_{profile}")
                    self.assertEqual(calls[1], "docker stop --timeout 10 elevation_env")
                    self.assertTrue(calls[2].endswith("/stop_livo.sh"))
                    self.assertEqual(calls[3:], [f"tmux has-session -t =mppi_nav_{profile}",
                                                 "tmux has-session -t =livo_system"])
