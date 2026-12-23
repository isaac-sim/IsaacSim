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

"""Test standalone library version synchronization."""

from __future__ import annotations

import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

UPDATE_VERSION_PATH = Path(__file__).parents[1] / "update_version.py"
UPDATE_VERSION_SPEC = importlib.util.spec_from_file_location("isaacsim_update_version", UPDATE_VERSION_PATH)
if UPDATE_VERSION_SPEC is None or UPDATE_VERSION_SPEC.loader is None:
    raise RuntimeError(f"Cannot load version tool from {UPDATE_VERSION_PATH}")
update_version = importlib.util.module_from_spec(UPDATE_VERSION_SPEC)
sys.modules[UPDATE_VERSION_SPEC.name] = update_version
UPDATE_VERSION_SPEC.loader.exec_module(update_version)


class VersionSynchronizationTests(unittest.TestCase):
    """Test shared version updates and consistency checks."""

    def setUp(self) -> None:
        """Handle setUp."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        self.root.joinpath("VERSION").write_text("6.1.0\n", encoding="utf-8")
        self._write_project("isaacsim/common", "isaacsim_common", [])
        self.consumer = self._write_project(
            "isaacsim/simulation",
            "isaacsim-simulation",
            ["usd-exchange==2.3.0"],
            ["isaacsim_common"],
        )

    def tearDown(self) -> None:
        """Handle tearDown."""
        self.temporary_directory.cleanup()

    def _write_project(
        self,
        relative_path: str,
        name: str,
        dependencies: list[str],
        internal_dependencies: list[str] | None = None,
    ) -> Path:
        path = self.root / relative_path / "pyproject.toml"
        path.parent.mkdir(parents=True, exist_ok=True)
        dependency_lines = "\n".join(f'    "{dependency}",' for dependency in dependencies)
        dynamic = '["dependencies"]' if internal_dependencies else "[]"
        dynamic_metadata = ""
        if internal_dependencies:
            internal_names = ", ".join(f'"{dependency}"' for dependency in internal_dependencies)
            dynamic_metadata = (
                "\n[[tool.dynamic-metadata]]\n"
                'provider = { path = "../../packaging", module = "isaacsim_libraries_metadata" }\n'
                'field = "dependencies"\n'
                f"names = [{internal_names}]\n"
            )
        path.write_text(
            f'[project]\nname = "{name}"\ndynamic = {dynamic}\ndependencies = [\n{dependency_lines}\n]\n'
            f"{dynamic_metadata}",
            encoding="utf-8",
        )
        return path

    def test_update_version_changes_only_the_shared_version(self) -> None:
        """Update only the canonical version file when dependencies are dynamic."""
        consumer_before = self.consumer.read_text(encoding="utf-8")

        update_version.update_version(self.root, "7.0.0a1")

        self.assertEqual(self.root.joinpath("VERSION").read_text(encoding="utf-8"), "7.0.0a1\n")
        self.assertEqual(self.consumer.read_text(encoding="utf-8"), consumer_before)

    def test_check_version_sync_rejects_a_static_internal_pin(self) -> None:
        """Reject internal requirements declared in the static dependency list."""
        self._write_project(
            "isaacsim/simulation",
            "isaacsim-simulation",
            ["isaacsim_common==6.1.0", "usd-exchange==2.3.0"],
        )

        with self.assertRaisesRegex(update_version.VersionError, "must use the shared-version metadata provider"):
            update_version.check_version_sync(self.root)

    def test_check_version_sync_rejects_an_unknown_internal_dependency(self) -> None:
        """Reject dynamic internal requirements that name no library distribution."""
        self._write_project(
            "isaacsim/simulation",
            "isaacsim-simulation",
            ["usd-exchange==2.3.0"],
            ["isaacsim-missing"],
        )

        with self.assertRaisesRegex(update_version.VersionError, "Unknown internal dependency"):
            update_version.check_version_sync(self.root)

    def test_update_version_rejects_a_noncanonical_version(self) -> None:
        """Test update version rejects a noncanonical version."""
        with self.assertRaisesRegex(update_version.VersionError, "Invalid canonical PEP 440"):
            update_version.update_version(self.root, "7.0-pre-alpha")

    def test_shared_version_optional_dependencies(self) -> None:
        """Optional runtime wheels follow the same version and discovery checks."""
        text = self.consumer.read_text().replace('"dependencies"', '"optional-dependencies"')
        text += 'extra = "runtime"\n'
        self.consumer.write_text(text)
        self.assertEqual(update_version.check_version_sync(self.root), "6.1.0")
        self.consumer.write_text(text.replace('dynamic = ["optional-dependencies"]', "dynamic = []"))
        with self.assertRaisesRegex(update_version.VersionError, "listed as dynamic"):
            update_version.check_version_sync(self.root)

    def test_required_dependencies_cannot_declare_an_extra(self) -> None:
        """Reject a feature label on an unconditional dependency entry."""
        self.consumer.write_text(self.consumer.read_text() + 'extra = "runtime"\n')
        with self.assertRaisesRegex(update_version.VersionError, "Only optional dependencies may declare an extra"):
            update_version.check_version_sync(self.root)

    def _add_forwarded_extras(self) -> None:
        """Declare two independently forwarded features on the fixture consumer."""
        target = self.root / "isaacsim/common/pyproject.toml"
        target.write_text(target.read_text() + "\n[project.optional-dependencies]\nlite-gl = []\nfull-rtx = []\n")
        text = self.consumer.read_text().replace(
            'dynamic = ["dependencies"]', 'dynamic = ["dependencies", "optional-dependencies"]'
        )
        for extra in ("lite-gl", "full-rtx"):
            text += (
                "\n[[tool.dynamic-metadata]]\n"
                'provider = { path = "../../packaging", module = "isaacsim_libraries_metadata" }\n'
                'field = "optional-dependencies"\n'
                f'extra = "{extra}"\n'
                f'names = ["isaacsim_common[{extra}]"]\n'
            )
        self.consumer.write_text(text)

    def test_multiple_extras_can_forward_the_same_dependency(self) -> None:
        """Base and optional scopes can require the same shared-version package."""
        self._add_forwarded_extras()
        self.assertEqual(update_version.check_version_sync(self.root), "6.1.0")

    def test_unknown_forwarded_extra_is_rejected(self) -> None:
        """Catch feature spelling mistakes before producing a wheel."""
        self._add_forwarded_extras()
        self.consumer.write_text(
            self.consumer.read_text().replace("isaacsim_common[full-rtx]", "isaacsim_common[missing]")
        )
        with self.assertRaisesRegex(update_version.VersionError, "Unknown extras missing"):
            update_version.check_version_sync(self.root)

    def test_duplicate_dependency_in_one_extra_is_rejected(self) -> None:
        """Separate provider entries cannot duplicate one feature's dependency."""
        self._add_forwarded_extras()
        self.consumer.write_text(self.consumer.read_text().replace('extra = "full-rtx"', 'extra = "lite-gl"'))
        with self.assertRaisesRegex(update_version.VersionError, "Duplicate shared-version"):
            update_version.check_version_sync(self.root)

    def test_static_optional_internal_pin_is_rejected(self) -> None:
        """Optional internal dependencies must also follow the shared version."""
        self.consumer.write_text(
            self.consumer.read_text() + '\n[project.optional-dependencies]\nrendering = ["isaacsim_common==6.1.0"]\n'
        )
        with self.assertRaisesRegex(update_version.VersionError, "must use the shared-version metadata provider"):
            update_version.check_version_sync(self.root)


if __name__ == "__main__":
    unittest.main()
