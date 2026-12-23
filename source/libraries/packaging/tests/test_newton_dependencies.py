# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep the standalone Newton runtime and published wheel requirements compatible."""

from __future__ import annotations

import tomllib
import unittest
from pathlib import Path

from packaging.requirements import Requirement

ROOT = Path(__file__).resolve().parents[4]
COHORT = {
    "newton": "1.8.0",
    "mujoco": "3.17.0",
    "mujoco-warp": "3.17.0",
    "mujoco-usd-converter": "0.9.0",
}


class NewtonDependencyTests(unittest.TestCase):
    """Check locked and minimum profiles against both consumer distributions."""

    def test_runtime_profiles_select_the_same_supported_cohort(self) -> None:
        """Keep the minimum profile on the same Newton and MuJoCo API generation."""
        manifest = tomllib.loads((ROOT / "pixi.toml").read_text(encoding="utf-8"))
        for profile in ("runtime", "minimum-runtime"):
            dependencies = manifest["feature"][profile]["pypi-dependencies"]
            for name, version in COHORT.items():
                with self.subTest(profile=profile, package=name):
                    selected = dependencies[name]
                    if isinstance(selected, dict):
                        selected = selected["version"]
                    self.assertEqual(selected, f"=={version}")

    def test_consumer_wheels_accept_the_selected_runtime(self) -> None:
        """Make the provider and MJCF importer installable with the selected cohort."""
        for distribution in ("isaacsim/physics_engines/newton", "isaacsim/asset"):
            path = ROOT / "source/libraries" / distribution / "pyproject.toml"
            project = tomllib.loads(path.read_text(encoding="utf-8"))["project"]
            dependencies = {requirement.name: requirement for requirement in map(Requirement, project["dependencies"])}
            for name, version in COHORT.items():
                if name not in dependencies:
                    continue
                with self.subTest(distribution=distribution, package=name):
                    self.assertIn(version, dependencies[name].specifier)
            if distribution.endswith("/newton"):
                self.assertNotIn("1.7.0", dependencies["newton"].specifier)
                self.assertNotIn("1.9.0", dependencies["newton"].specifier)
