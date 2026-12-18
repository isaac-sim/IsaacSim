# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for bundled SimReady profile resolution."""

import json
import tempfile
from pathlib import Path

import omni.kit.test
from isaacsim.asset.validation.ui.profile_resolver import ProfileResolutionError, ProfileResolver

_FIXTURE_PROFILES = """
[Fixture]
"1.0.0" = {features = [
    {selector = "FET901_Extra.*", optional = true},
    {selector = "FET900_Base.0-1-0"},
], capabilities = [
    {selector = "CAP900_Meta.0-1-0", optional = true},
]}
"2.0.0" = {features = [
    {selector = "FET999_Missing.0-1-0"},
]}
"""


def _write_fixture_feature(directory: Path, feature_id: str, requirement: str, dependencies: list[str]) -> None:
    """Write one runtime-tested fixture feature contract.

    Args:
        directory: Feature directory.
        feature_id: Canonical feature identifier.
        requirement: Requirement code declared by the feature.
        dependencies: Feature dependencies.
    """
    contract = {
        "id": feature_id,
        "display_name": f"{feature_id} name",
        "additional_requirements": [requirement],
        "adapters": ["fixture"],
        "runtime_tests": ["fixture:test"],
        "dependencies": dependencies,
    }
    (directory / f"{feature_id}.json").write_text(json.dumps(contract), encoding="utf-8")


class TestProfileResolver(omni.kit.test.AsyncTestCase):
    """Verify profile discovery and dependency expansion."""

    async def setUp(self) -> None:
        """Create a resolver for each test."""
        self.resolver = ProfileResolver()

    def _fixture_resolver(self) -> ProfileResolver:
        """Create a resolver over a small selector-based contract catalog.

        Returns:
            Resolver reading only the fixture contracts.
        """
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        profiles, features, capabilities = (root / "profiles", root / "features", root / "capabilities")
        for directory in (profiles, features, capabilities):
            directory.mkdir()
        (profiles / "fixture.toml").write_text(_FIXTURE_PROFILES, encoding="utf-8")
        _write_fixture_feature(features, "FET900_Base.0-1-0", "RC.001", [])
        _write_fixture_feature(features, "FET901_Extra.PhysX.0-1-0", "RC.004", ["FET900_Base.0-1-0"])
        (capabilities / "CAP900_Meta.0-1-0.json").write_text(
            json.dumps({"id": "CAP900_Meta.0-1-0", "display_name": "Meta", "requirements": ["RC.005"]}),
            encoding="utf-8",
        )
        return ProfileResolver((profiles,), (features,), (capabilities,))

    async def test_discovers_profiles_and_sorts_versions(self) -> None:
        """Discover bundled profiles and return newest resolvable versions first."""
        self.assertIn("Robot-Body", self.resolver.profile_ids)
        self.assertIn("Robotics-Prop", self.resolver.profile_ids)
        versions = self.resolver.versions("Robot-Body")
        self.assertIn("3.1.0", versions)
        self.assertIn("2.0.0", versions)
        self.assertEqual(versions[0], self.resolver.latest_version("Robot-Body"))

    async def test_resolves_cross_tier_profile_requirements(self) -> None:
        """Resolve selector-based features and capabilities in one profile."""
        profile = self.resolver.resolve("Robot-Body", "3.1.0")
        feature_ids = [feature.definition.feature_id for feature in profile.features]
        requirement_codes = {
            requirement.code.removeprefix("com.nvidia.simready.") for requirement in profile.requirements
        }

        self.assertIn("FET001_MinimalPlaceableVisual.1-0-1", feature_ids)
        self.assertIn("FET022_DrivenJoints.PhysX.0-2-0", feature_ids)
        self.assertIn("CAP021_RobotCore.Isaac.0-3-0", feature_ids)
        self.assertIn("RC.001", requirement_codes)
        self.assertIn("DJ.008", requirement_codes)

    async def test_preserves_optional_profile_features(self) -> None:
        """Keep explicitly optional profile features optional."""
        profile = self.resolver.resolve("Robotics-Prop", "5.0.0")
        optional = {feature.definition.feature_id for feature in profile.features if feature.optional}

        self.assertIn("FET003_RigidBody.PhysX.0-4-0", optional)
        self.assertNotIn("FET003_RigidBody.0-2-0", optional)

    async def test_required_reference_overrides_optional_dependency(self) -> None:
        """Treat a contract as required when any profile reference requires it."""
        profile = self._fixture_resolver().resolve("Fixture", "1.0.0")
        selected = {feature.definition.feature_id: feature.optional for feature in profile.features}

        self.assertEqual(
            {"FET900_Base.0-1-0": False, "FET901_Extra.PhysX.0-1-0": True, "CAP900_Meta.0-1-0": True}, selected
        )
        self.assertEqual("Meta", profile.features[-1].definition.display_name)

    async def test_hides_profile_versions_needing_uninstalled_contracts(self) -> None:
        """Offer only versions whose required selectors resolve and explain the others."""
        resolver = self._fixture_resolver()

        self.assertEqual(("1.0.0",), resolver.versions("Fixture"))
        self.assertEqual("1.0.0", resolver.latest_version("Fixture"))
        with self.assertRaisesRegex(ProfileResolutionError, "FET999_Missing"):
            resolver.resolve("Fixture", "2.0.0")
        with self.assertRaisesRegex(ProfileResolutionError, "Unknown SimReady profile"):
            resolver.resolve("Fixture", "9.0.0")
