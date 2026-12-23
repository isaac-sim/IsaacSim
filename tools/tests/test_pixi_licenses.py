# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test license collection from Pixi-managed Python distributions."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_DIRECTORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_DIRECTORY))

import pixi_licenses  # noqa: E402


class PixiLicenseCollectionTestCase(unittest.TestCase):
    """Tests for deterministic installed-distribution license collection."""

    def setUp(self) -> None:
        """Create isolated Pixi environment directories."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        self.first_site_packages = self.root / "first" / "site-packages"
        self.second_site_packages = self.root / "second" / "site-packages"
        self.first_site_packages.mkdir(parents=True)
        self.second_site_packages.mkdir(parents=True)
        self.output_path = self.root / "licenses" / "PIP-LICENSES.txt"

    def tearDown(self) -> None:
        """Remove isolated Pixi environment directories."""
        self.temporary_directory.cleanup()

    @staticmethod
    def _write_distribution(
        site_packages: Path,
        name: str,
        version: str,
        *,
        license_value: str | None = None,
        license_expression: str | None = None,
        license_files: dict[str, str] | None = None,
    ) -> None:
        """Write minimal installed distribution metadata and license files."""
        distribution = site_packages / f"{name.replace('-', '_')}-{version}.dist-info"
        distribution.mkdir()
        metadata = ["Metadata-Version: 2.4", f"Name: {name}", f"Version: {version}"]
        if license_value is not None:
            metadata.append(f"License: {license_value}")
        if license_expression is not None:
            metadata.append(f"License-Expression: {license_expression}")
        (distribution / "METADATA").write_text("\n".join(metadata) + "\n", encoding="utf-8")
        for relative, contents in (license_files or {}).items():
            destination = distribution / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(contents, encoding="utf-8")

    def test_collect_python_licenses_deduplicates_environments_and_preserves_notices(self) -> None:
        """Aggregate each package version once while retaining all bundled notices."""
        license_files = {
            "licenses/LICENSE.md": "Apache license text.",
            "licenses/THIRD_PARTY_NOTICES.md": "Third-party notice text.",
        }
        self._write_distribution(
            self.first_site_packages,
            "example-package",
            "1.2.3",
            license_expression="Apache-2.0",
            license_files=license_files,
        )
        self._write_distribution(
            self.second_site_packages,
            "example_package",
            "1.2.3",
            license_expression="Apache-2.0",
            license_files=license_files,
        )

        count = pixi_licenses.collect_python_licenses(
            [self.second_site_packages, self.first_site_packages], self.output_path
        )

        contents = self.output_path.read_text(encoding="utf-8")
        self.assertEqual(count, 1)
        self.assertEqual(contents.count("example-package-1.2.3"), 1)
        self.assertIn("License-Expression: Apache-2.0", contents)
        self.assertIn("[licenses/LICENSE.md]", contents)
        self.assertIn("Third-party notice text.", contents)

    def test_collect_python_licenses_uses_legacy_metadata_when_wheel_has_no_license_file(self) -> None:
        """Retain a package's declared license when its wheel contains no license document."""
        self._write_distribution(
            self.first_site_packages,
            "proprietary-package",
            "4.5.6",
            license_value="NVIDIA Proprietary Software",
        )

        count = pixi_licenses.collect_python_licenses([self.first_site_packages], self.output_path)

        self.assertEqual(count, 1)
        self.assertIn("License: NVIDIA Proprietary Software", self.output_path.read_text(encoding="utf-8"))

    def test_legacy_declaration_is_preserved_with_full_text(self) -> None:
        """A legal file must not suppress the wheel's legacy license declaration."""
        self._write_distribution(
            self.first_site_packages,
            "example",
            "1.0",
            license_value="Apache-2.0",
            license_files={"licenses/LICENSE": "Full retained legal text."},
        )
        pixi_licenses.collect_python_licenses([self.first_site_packages], self.output_path)
        text = self.output_path.read_text(encoding="utf-8")
        self.assertIn("License: Apache-2.0", text)
        self.assertIn("Full retained legal text.", text)
        self.assertNotIn("License-Expression:", text)

    def test_collect_python_licenses_rejects_distribution_without_license_information(self) -> None:
        """Fail compliance collection when a distribution provides no license declaration or file."""
        self._write_distribution(self.first_site_packages, "unlicensed-package", "7.8.9")

        with self.assertRaisesRegex(pixi_licenses.PixiLicenseError, "does not provide license information"):
            pixi_licenses.collect_python_licenses([self.first_site_packages], self.output_path)

    def test_collection_failure_preserves_existing_aggregate(self) -> None:
        """Keep the last complete aggregate when new environment metadata is invalid."""
        self.output_path.parent.mkdir(parents=True)
        self.output_path.write_text("previous complete aggregate\n", encoding="utf-8")
        self._write_distribution(self.first_site_packages, "unlicensed-package", "7.8.9")

        with self.assertRaises(pixi_licenses.PixiLicenseError):
            pixi_licenses.collect_python_licenses([self.first_site_packages], self.output_path)

        self.assertEqual(self.output_path.read_text(encoding="utf-8"), "previous complete aggregate\n")

    def test_conflicting_duplicate_license_files_are_rejected(self) -> None:
        """Reject inconsistent notices for one normalized package name and version."""
        self._write_distribution(
            self.first_site_packages,
            "example-package",
            "1.2.3",
            license_files={"licenses/LICENSE.txt": "first license text"},
        )
        self._write_distribution(
            self.second_site_packages,
            "example_package",
            "1.2.3",
            license_files={"licenses/LICENSE.txt": "conflicting license text"},
        )

        with self.assertRaisesRegex(pixi_licenses.PixiLicenseError, "conflicting license contents"):
            pixi_licenses.collect_python_licenses(
                [self.first_site_packages, self.second_site_packages], self.output_path
            )


if __name__ == "__main__":
    unittest.main()
