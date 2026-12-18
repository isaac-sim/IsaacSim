# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Select the production base stage when a builder lacks automatic platform arguments."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

DOCKER_ROOT = Path(__file__).resolve().parents[1]
SCRIPT = DOCKER_ROOT / "build_docker.sh"

BUILDER = r'''
import json
import os
import re
import sys
from pathlib import Path

args = sys.argv[1:]
if args[0] == "info":
    print(os.environ["ISAACSIM_TEST_DOCKER_ARCH"])
elif args[:2] == ["buildx", "inspect"]:
    if os.environ["ISAACSIM_TEST_BUILDX_SUPPORT"] == "0":
        raise SystemExit(1)
    print("Platforms: linux/amd64, linux/arm64")
elif args[:2] == ["buildx", "build"]:
    def values(name: str) -> list[str]:
        """Read either standard spelling of a Docker option."""
        return [
            args[i + 1] if arg == name else arg.split("=", 1)[1]
            for i, arg in enumerate(args)
            if arg == name or arg.startswith(name + "=")
        ]

    # Model a frontend with no automatic TARGETARCH value.
    architecture = ""
    for argument in values("--build-arg"):
        if argument.startswith("TARGETARCH="):
            architecture = argument.split("=", 1)[1]
    dockerfile = Path((values("-f") or values("--file"))[-1]).read_text()
    stages = re.findall(r"(?im)^FROM .+ AS (base-[a-z0-9]+)$", dockerfile)
    selector = re.findall(r"(?im)^FROM (\S+)\s*$", dockerfile)[-1]
    selected = selector.replace("${TARGETARCH}", architecture)
    if selected not in stages:
        print("failed to parse stage name: " + selected, file=sys.stderr)
        raise SystemExit(1)
    Path(os.environ["ISAACSIM_TEST_BUILD_RESULT"]).write_text(json.dumps({
        "platform": values("--platform")[-1],
        "selected_stage": selected,
        "tag": (values("-t") or values("--tag"))[-1],
        "push": "--push" in args,
    }))
else:
    raise SystemExit("Unexpected Docker command")
'''


class BuildDockerTests(unittest.TestCase):
    """Run the actual helper against an explicit-stage-only builder."""

    def _build(self, *arguments: str, host: str = "x86_64", supported: bool = True) -> dict[str, str | bool]:
        """Read the production base selected by the real helper's build request."""
        with tempfile.TemporaryDirectory(prefix="isaac-sim build cli ") as temporary:
            root = Path(temporary)
            docker = root / "docker"
            docker.write_text(f"#!{sys.executable}\n" + BUILDER)
            docker.chmod(0o755)
            record = root / "result.json"
            result = subprocess.run(
                ["sh", str(SCRIPT), *arguments],
                cwd=DOCKER_ROOT.parents[1],
                env={
                    "PATH": f"{root}:{os.defpath}",
                    "ISAACSIM_TEST_DOCKER_ARCH": host,
                    "ISAACSIM_TEST_BUILDX_SUPPORT": str(int(supported)),
                    "ISAACSIM_TEST_BUILD_RESULT": str(record),
                },
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            return json.loads(record.read_text())

    def test_default_build_selects_the_amd64_base(self) -> None:
        """Resolve the default x86 base without automatic arguments."""
        result = self._build()
        self.assertEqual(result["platform"], "linux/amd64")
        self.assertEqual(result["selected_stage"], "base-amd64")
        self.assertEqual(result["tag"], "isaac-sim-docker:latest")
        self.assertFalse(result["push"])

    def test_selected_platform_and_push_are_preserved(self) -> None:
        """Select the matching base and retain publication options for both architectures."""
        for flag, architecture in (("--x86_64", "amd64"), ("--aarch64", "arm64")):
            with self.subTest(platform=architecture):
                result = self._build(flag, "--tag", "candidate:test", "--push")
                self.assertEqual(result["platform"], f"linux/{architecture}")
                self.assertEqual(result["selected_stage"], f"base-{architecture}")
                self.assertEqual(result["tag"], "candidate:test")
                self.assertTrue(result["push"])

    def test_native_arm_fallback_selects_the_arm64_base(self) -> None:
        """Supply the native ARM base when builder inspection is unavailable."""
        result = self._build("--aarch64", host="aarch64", supported=False)
        self.assertEqual(result["platform"], "linux/arm64")
        self.assertEqual(result["selected_stage"], "base-arm64")


if __name__ == "__main__":
    unittest.main()
