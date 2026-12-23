# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check Windows prerequisites for the shared Python test configuration."""

from __future__ import annotations

import os
import subprocess
import sys
import unittest
from pathlib import Path

CONFIGURATION = Path(__file__).resolve().parents[2] / "testing/python/conftest.py"


@unittest.skipUnless(sys.platform == "win32", "Windows socket provider environment")
class PythonTestEnvironmentTests(unittest.TestCase):
    """Exercise setup in fresh interpreters before Winsock has initialized."""

    def test_missing_system_root_is_restored_before_hypothesis_import(self) -> None:
        """A stripped runner environment must support Hypothesis and asyncio."""
        environment = {name: value for name, value in os.environ.items() if name.casefold() != "systemroot"}
        code = (
            "import os, runpy\n"
            "assert not os.environ.get('SystemRoot')\n"
            f"runpy.run_path({str(CONFIGURATION)!r})\n"
            "import asyncio, socket\n"
            "assert os.path.isdir(os.environ['SystemRoot'])\n"
            "with socket.socket(): pass\n"
        )
        result = subprocess.run(
            [sys.executable, "-s", "-c", code], env=environment, capture_output=True, text=True, check=False
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_existing_system_root_is_preserved(self) -> None:
        """Keep the runner's existing Windows environment intact."""
        code = (
            "import os, runpy\n"
            "original = os.environ['SystemRoot']\n"
            f"runpy.run_path({str(CONFIGURATION)!r})\n"
            "assert os.environ['SystemRoot'] == original\n"
        )
        result = subprocess.run([sys.executable, "-s", "-c", code], capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
