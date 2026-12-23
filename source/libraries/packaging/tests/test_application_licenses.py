# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise the Electron notice gate without configuring the library build."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

LIBRARIES = Path(__file__).resolve().parents[2]
CHECK = LIBRARIES / "isaacsim/application_runtime/runtime/VerifyElectronLicenses.cmake"


@unittest.skipUnless(shutil.which("cmake"), "cmake is required for the notice gate")
class ElectronLicenseTests(unittest.TestCase):
    """Reject notice loss and stale snapshots before runtime packaging."""

    def test_runtime_notice_validation(self) -> None:
        """Check matching, missing, empty, and changed inputs on both sides."""
        for windows in (False, True):
            with self.subTest(windows=windows):
                self._validate_notice_platform(windows)

    def _validate_notice_platform(self, windows: bool) -> None:
        """Check that each platform validates its own snapshot, including nested paths.

        Args:
            windows: Whether to select the Windows notice collection.
        """
        mapping = {
            "LICENSE": "Electron-LICENSE.txt",
            "LICENSES.chromium.html": "windows/LICENSES.chromium.html" if windows else "LICENSES.chromium.html",
            "version": "electron-version.txt",
        }
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            runtime = root / "runtime"
            snapshots = root / "licenses"
            runtime.mkdir()
            snapshots.mkdir()
            for upstream, snapshot in mapping.items():
                (runtime / upstream).write_text(f"original {upstream}\n", encoding="utf-8")
                (snapshots / snapshot).parent.mkdir(parents=True, exist_ok=True)
                (snapshots / snapshot).write_bytes((runtime / upstream).read_bytes())
            # CMake initializes WIN32 from its host after processing -D arguments.
            # Override it inside a script so both notice layouts are tested on every host.
            script = root / "validate-notices.cmake"
            script.write_text(
                f"set(WIN32 {'TRUE' if windows else 'FALSE'})\ninclude(\"{CHECK.as_posix()}\")\n",
                encoding="utf-8",
            )
            command = [
                "cmake",
                f"-Delectron_dist={runtime}",
                f"-Delectron_license_dir={snapshots}",
                "-P",
                str(script),
            ]
            result = subprocess.run(command, capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            for directory, names in (
                (runtime, mapping.keys()),
                (snapshots, mapping.values()),
            ):
                for name in names:
                    path = directory / name
                    original = path.read_bytes()
                    for damage in ("missing", "empty", "changed"):
                        with self.subTest(directory=directory.name, name=name, damage=damage):
                            if damage == "missing":
                                path.unlink()
                            else:
                                path.write_bytes(b"" if damage == "empty" else b"changed\n")
                            result = subprocess.run(command, capture_output=True, text=True, check=False)
                            self.assertNotEqual(result.returncode, 0)
                            self.assertIn("Electron license", result.stderr)
                            path.write_bytes(original)
