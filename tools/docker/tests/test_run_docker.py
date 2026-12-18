# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check shell-helper arguments without starting an application container."""

from __future__ import annotations

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "run_docker.sh"


class RunDockerTests(unittest.TestCase):
    """Keep the default shell flow and opt into UID setup explicitly."""

    def _run(self, *arguments: str) -> list[str]:
        with tempfile.TemporaryDirectory(prefix="isaac-sim-docker-cli-") as temporary:
            root = Path(temporary)
            docker = root / "docker"
            docker.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
            docker.chmod(0o755)
            result = subprocess.run(
                ["bash", str(SCRIPT), *arguments],
                env={"PATH": f"{root}:{os.defpath}"},
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout.splitlines()

    def test_default_shell_and_arguments_are_preserved(self) -> None:
        """Existing calls still override the entrypoint with bash."""
        arguments = self._run("-c", "printf 'hello world'")
        index = arguments.index("--entrypoint")
        self.assertEqual(arguments[index + 1], "bash")
        self.assertNotIn("--user", arguments)
        self.assertEqual(arguments[-3:], ["isaac-sim-docker:latest", "-c", "printf 'hello world'"])

    def test_host_user_uses_setup_before_the_shell(self) -> None:
        """The opt-in flow passes numeric host IDs through the image entrypoint."""
        arguments = self._run("--host-user", "-c", "printf 'hello world'")
        self.assertNotIn("--entrypoint", arguments)
        self.assertIn(f"LOCAL_UID={os.getuid()}", arguments)
        self.assertIn(f"LOCAL_GID={os.getgid()}", arguments)
        index = arguments.index("--user")
        self.assertEqual(arguments[index + 1], "0:0")
        self.assertEqual(arguments[-4:], ["isaac-sim-docker:latest", "bash", "-c", "printf 'hello world'"])


if __name__ == "__main__":
    unittest.main()
