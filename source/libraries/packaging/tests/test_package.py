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

"""Test native module archive metadata validation."""

from __future__ import annotations

import hashlib
import importlib.util
import io
import json
import os
import random
import shutil
import sys
import tarfile
import tempfile
import threading
import unittest
import zipfile
from concurrent.futures import Future
from pathlib import Path
from types import ModuleType
from unittest import mock


def _load_package_module() -> ModuleType:
    """Load the native packaging tool from its source path.

    Returns:
        The resulting value.
    """
    path = Path(__file__).parents[1] / "package.py"
    spec = importlib.util.spec_from_file_location("isaacsim_module_package_tool", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load package tool: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


_PACKAGE = _load_package_module()


class NativePackageTests(unittest.TestCase):
    """Test native archive package-manifest contracts."""

    @mock.patch.dict(os.environ, {"ISAACSIM_SKIP_PACKAGE_NOTICES": ""})
    def test_package_notices_omit_reviewed_mdl_metadata_without_changing_attribution(self) -> None:
        """Retain the legal bytes in the original notice and the consolidated copy."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            stage = Path(temporary_directory)
            group = "isaacsim_rendering_lite_vk"
            notice = stage / "share/licenses" / group / "mdl-sdk-LICENSE_THIRDPARTY.md"
            notice.parent.mkdir(parents=True)
            review = b"#swipat review metadata\n"
            legal = b"Copyright OpenJPH contributors\n\nBSD-2-Clause text.\n"
            notice.write_bytes(review + legal)
            with mock.patch.object(
                _PACKAGE._NOTICES, "_MDL_OPENJPH_REVIEW_LINE_SHA256", hashlib.sha256(review).hexdigest()
            ):
                consolidated = _PACKAGE._NOTICES.write_package_notices(stage, group)
            self.assertEqual(notice.read_bytes(), legal)
            self.assertIn(legal, consolidated)
            self.assertNotIn(review, consolidated)

    @mock.patch.dict(os.environ, {"ISAACSIM_SKIP_PACKAGE_NOTICES": ""})
    def test_physx_schema_notice_matches_the_staged_payload(self) -> None:
        """Include only the reviewed file declarations in wheel and native notices."""
        notices = _PACKAGE._NOTICES
        anchor = "physx_usd_schemas/__init__.py"
        resource = "physx_usd_schemas/resources/generatedSchema.usda"
        declaration = b"# SPDX-License-Identifier: Apache-2.0\n"
        terms = b"Reviewed Apache terms.\n"
        payload = {anchor: declaration + b"import sys\n", resource: b"#usda 1.0\n"}
        pin = {
            "wheel_sha256": "reviewed-wheel",
            "wheel_files": {path: hashlib.sha256(data).hexdigest() for path, data in payload.items()},
        }
        header = {
            "license_family": "Apache-2.0",
            "notice_sha256": hashlib.sha256(declaration).hexdigest(),
            "sources": [{"path": anchor, "slices": [{"offset": 0, "bytes": len(declaration)}]}],
            "standard_terms": {"text": terms.decode("utf-8"), "sha256": hashlib.sha256(terms).hexdigest()},
        }
        attribution = {"name": "physx-usd-schemas", "version": "25.11.1", "wheel_sha256": pin["wheel_sha256"]}
        attribution["headers"] = [header]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bundled_pins = root / "bundled-pins.json"
            attribution_pins = root / "attribution-pins.json"
            bundled_pins.write_text(json.dumps({"packages": {"physx-usd-schemas": pin}}), encoding="utf-8")
            attribution_pins.write_text(json.dumps({"packages": [attribution]}), encoding="utf-8")
            with (
                mock.patch.object(notices, "_BUNDLED_PYTHON_NOTICE_PINS", bundled_pins),
                mock.patch.object(notices, "_RUNTIME_ATTRIBUTION_PINS", attribution_pins),
            ):
                for layout, matches in (
                    ("python/isaacsim/lib/third-party-schemas", True),
                    ("python", True),
                    ("bin/third-party-schemas", True),
                    ("lib/third-party-schemas", False),
                ):
                    with self.subTest(layout=layout):
                        stage = root / layout.replace("/", "-")
                        schema = stage / layout
                        for path, data in payload.items():
                            file = schema / path
                            file.parent.mkdir(parents=True, exist_ok=True)
                            file.write_bytes(data)
                        if not matches:
                            (schema / resource).write_bytes(b"# Changed schema\n")
                        generated = notices.write_package_notices(stage, "example")
                        if matches:
                            self.assertIn(f"- {anchor}\n".encode("utf-8"), generated)
                            self.assertIn(declaration, generated)
                            self.assertIn(terms, generated)
                            self.assertNotIn(resource.encode("utf-8"), generated)
                        else:
                            self.assertIsNone(generated)

    @mock.patch.dict(os.environ, {"ISAACSIM_SKIP_PACKAGE_NOTICES": ""})
    def test_package_notices_edit_reviewed_nested_members(self) -> None:
        """Edit only matching members and retain the archive as a discoverable notice."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            stage = Path(temporary_directory)
            group = "isaacsim_physics_engines_physx"
            supplier = stage / "share/licenses" / group / "ovphysx-LICENSES.zip"
            supplier.parent.mkdir(parents=True)
            legal = b"Copyright Example\n\nComplete license text.\n"
            script = b"Example implementation bytes.\n"
            reviewed = legal + script + legal
            cleaned = legal + legal
            catalog = {"example": {"1.0": {"license": "MIT", "swipat_url": "review"}}}
            catalog_bytes = json.dumps(catalog).encode()
            clean_catalog = {"example": {"1.0": {"license": "MIT"}}}
            clean_catalog_bytes = (json.dumps(clean_catalog, indent=2) + "\n").encode()
            rules = {
                "archives": {
                    supplier.name: {
                        "nested.zip!NOTICE.txt": "idl",
                        "nested.zip!catalog.json": "catalog",
                        "nested.zip!slang-LICENSE.md": "slang",
                        "other.txt": "idl",
                    }
                },
                "catalog_field": "swipat_url",
                "edits": {
                    "idl": {
                        hashlib.sha256(reviewed).hexdigest(): {
                            "offsets": [len(legal)],
                            "size": len(script),
                            "output_sha256": hashlib.sha256(cleaned).hexdigest(),
                        }
                    },
                    "catalog": {
                        hashlib.sha256(catalog_bytes).hexdigest(): {
                            "output_sha256": hashlib.sha256(clean_catalog_bytes).hexdigest()
                        }
                    },
                    "slang": {
                        hashlib.sha256(legal).hexdigest(): {
                            "output_sha256": hashlib.sha256(legal + b"\n" + legal).hexdigest()
                        }
                    },
                },
            }
            nested_bytes = io.BytesIO()
            with zipfile.ZipFile(nested_bytes, "w") as nested:
                nested.comment = b"Archive metadata"
                nested.writestr("NOTICE.txt", reviewed)
                nested.writestr("catalog.json", catalog_bytes)
                nested.writestr("slang-LICENSE.md", legal)
                nested.writestr("original.txt", legal)
            with zipfile.ZipFile(supplier, "w") as outer:
                outer.writestr("other.txt", legal)
                outer.writestr("nested.zip", nested_bytes.getvalue())
            receipt_path = stage / "receipt.json"
            receipt_path.write_text(json.dumps(rules), encoding="utf-8")
            pins = stage / "supplier-pins.json"
            pins.write_text(
                json.dumps({"ovphysx_build_notices": {"bundle_sha256": [], "attributions": {}}}), encoding="utf-8"
            )
            apache = stage / "Apache-2.0.txt"
            apache.write_bytes(legal.replace(b"\n", b"\r\n"))
            with (
                mock.patch.object(_PACKAGE._NOTICES, "_SUPPLIER_COMPONENT_PINS", pins),
                mock.patch.object(_PACKAGE._NOTICES, "_SUPPLIER_NOTICE_EDITS", receipt_path),
                mock.patch.object(_PACKAGE._NOTICES, "_APACHE_LICENSE", apache),
            ):
                consolidated = _PACKAGE._NOTICES.write_package_notices(stage, group)
                self.assertEqual(_PACKAGE._NOTICES.complete_slang_notice(legal + b"\n" + legal), legal + b"\n" + legal)
                self.assertIsNone(_PACKAGE._NOTICES.complete_slang_notice(b"Unreviewed notice.\n"))
            self.assertIn(supplier.name.encode(), consolidated)
            self.assertNotIn(script, consolidated)
            with zipfile.ZipFile(supplier) as outer:
                self.assertEqual(outer.namelist(), ["other.txt", "nested.zip"])
                self.assertEqual(outer.read("other.txt"), legal)
                with zipfile.ZipFile(io.BytesIO(outer.read("nested.zip"))) as nested:
                    self.assertEqual(nested.comment, b"Archive metadata")
                    self.assertEqual(nested.read("NOTICE.txt"), cleaned)
                    self.assertEqual(nested.read("original.txt"), legal)
                    self.assertEqual(nested.read("slang-LICENSE.md"), legal + b"\n" + legal)
                    self.assertEqual(json.loads(nested.read("catalog.json")), clean_catalog)

    def test_release_archives_strip_only_real_elf_files(self) -> None:
        """Strip only runtime Release ELF symbols, retaining Debug and relocatable object payloads."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "CMakeCache.txt").write_text(
                "CMAKE_BUILD_TYPE:STRING=Release\nCMAKE_STRIP:FILEPATH=/toolchain/strip\n", encoding="utf-8"
            )
            stage = root / "stage"
            stage.mkdir()
            binary = stage / "library.so"
            binary.write_bytes(b"\x7fELF\x02\x01" + bytes(10) + b"\x03\x00payload")
            (stage / "object.o").write_bytes(b"\x7fELF\x02\x01" + bytes(10) + b"\x01\x00payload")
            (stage / "header.h").write_text("header", encoding="utf-8")
            if sys.platform != "win32":
                (stage / "alias.so").symlink_to(binary.name)
            arguments = _PACKAGE._ArchiveArguments("sdk", root, root, "acme", "", "cmake")
            with mock.patch.object(_PACKAGE.subprocess, "run") as run:
                _PACKAGE._strip_release_elf_files(arguments, stage)
                run.assert_called_once_with(
                    ["/toolchain/strip", "--strip-unneeded", "--preserve-dates", str(binary)], check=True
                )
                run.reset_mock()
                _PACKAGE._strip_release_elf_files(_PACKAGE.replace(arguments, config="Debug"), stage)
                run.assert_not_called()

    def test_archive_links_identical_binaries_with_matching_metadata(self) -> None:
        """Keep binary aliases extractable without duplicating bytes or merging different metadata or directories."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            stage.mkdir()
            binary = stage / "library.so"
            binary.write_bytes(b"\x7fELF\x02\x01" + bytes(10) + b"\x03\x00payload")
            shutil.copy2(binary, stage / "library.so.1")
            (stage / "other").mkdir()
            shutil.copy2(binary, stage / "other/library.so")
            shutil.copy2(binary, stage / "different-metadata.so")
            os.utime(stage / "different-metadata.so", (1, 1))
            arguments = _PACKAGE._ArchiveArguments("sdk", root, root, "acme", "Release", "cmake")
            with (
                mock.patch.object(_PACKAGE, "_run_install"),
                mock.patch.object(_PACKAGE, "_strip_release_elf_files"),
                mock.patch.object(_PACKAGE, "_load_manifest", return_value={"version": "1.2.3", "dependencies": {}}),
            ):
                output, metrics = _PACKAGE._create_native_archive(arguments, stage)
            with tarfile.open(output) as archive:
                self.assertTrue(archive.getmember("library.so").isfile())
                alias = archive.getmember("library.so.1")
                self.assertTrue(alias.islnk())
                self.assertEqual(alias.linkname, "library.so")
                self.assertTrue(archive.getmember("different-metadata.so").isfile())
                self.assertTrue(archive.getmember("other/library.so").isfile())
                archive.extractall(root / "installed", filter="data")
            self.assertEqual((root / "installed/library.so.1").read_bytes(), binary.read_bytes())
            self.assertEqual(metrics["size_bytes"], output.stat().st_size)
            # The alias shares a payload; the other directory and different metadata do not.
            license_size = (stage / "share/licenses/acme/LICENSE").stat().st_size
            self.assertEqual(metrics["installed_size_bytes"], 3 * binary.stat().st_size + license_size)
            self.assertEqual(metrics["file_count"], 5)

    def test_physx_archives_carry_notices_for_the_reviewed_plugin(self) -> None:
        """Ship full notices for matching payload bytes and respect other plugin builds."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            pins = json.loads(_PACKAGE._PHYSX_COMPRESSION_NOTICE_PINS.read_text(encoding="utf-8"))
            pin = next(item for item in pins["sdk_copies"] if item["platform"] == "linux-x86_64")
            payload = b"reviewed test plugin"
            pin["binary_sha256"] = hashlib.sha256(payload).hexdigest()
            pin_file = root / "notices.json"
            pin_file.write_text(json.dumps(pins), encoding="utf-8")
            group = pins["package_group"]
            arguments = _PACKAGE._ArchiveArguments("sdk", root, root, group, "Release", "cmake")

            with (
                mock.patch.object(_PACKAGE, "_PHYSX_COMPRESSION_NOTICE_PINS", pin_file),
                mock.patch.object(_PACKAGE.sysconfig, "get_platform", return_value=pin["platform"]),
                mock.patch.object(_PACKAGE, "_run_install"),
                mock.patch.object(_PACKAGE, "_strip_release_elf_files"),
                mock.patch.object(_PACKAGE, "_load_manifest", return_value={"version": "1.2.3", "dependencies": {}}),
            ):
                for case, binary in (("reviewed", payload), ("different", b"other test plugin")):
                    with self.subTest(case=case):
                        stage = root / case
                        plugin = stage / pin["sdk_member"]
                        plugin.parent.mkdir(parents=True)
                        plugin.write_bytes(binary)
                        output, _ = _PACKAGE._create_native_archive(arguments, stage)
                        with tarfile.open(output) as archive:
                            for component in pins["components"]:
                                name = f"share/licenses/{group}/{component['notice_file']}"
                                if case == "reviewed" and pin["platform"] in component["platforms"]:
                                    expected = ("\n".join(component["notice"]) + "\n").encode("utf-8")
                                    with archive.extractfile(name) as notice:
                                        self.assertEqual(notice.read(), expected)
                                else:
                                    self.assertNotIn(name, archive.getnames())

    def test_windows_physx_notice_installation_keeps_platform_scope(self) -> None:
        """Install only the attribution selected for a matching Windows plugin."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            stage = Path(temporary_directory)
            pins = json.loads(_PACKAGE._PHYSX_COMPRESSION_NOTICE_PINS.read_text(encoding="utf-8"))
            old, *_, pin = (item for item in pins["sdk_copies"] if item["platform"] == "windows-x86_64")
            self.assertEqual(old["sdk_member"], pin["sdk_member"])
            plugin = stage / pin["sdk_member"]
            plugin.parent.mkdir(parents=True)
            plugin.write_bytes(b"reviewed Windows plugin")
            pin["binary_sha256"] = hashlib.sha256(plugin.read_bytes()).hexdigest()
            receipt = stage / "receipt.json"
            receipt.write_text(json.dumps(pins), encoding="utf-8")
            with (
                mock.patch.object(_PACKAGE, "_PHYSX_COMPRESSION_NOTICE_PINS", receipt),
                mock.patch.object(_PACKAGE.sysconfig, "get_platform", return_value="win-amd64"),
            ):
                _PACKAGE._install_reviewed_physx_notices(stage)
            notice_directory = stage / "share/licenses" / pins["package_group"]
            expected = {
                component["notice_file"]: "\n".join(component["notice"]) + "\n"
                for component in pins["components"]
                if pin["platform"] in component["platforms"]
            }
            self.assertEqual({path.name: path.read_text() for path in notice_directory.iterdir()}, expected)

    @mock.patch.dict(os.environ, {"ISAACSIM_SKIP_PACKAGE_NOTICES": ""})
    def test_package_all_distributions(self) -> None:
        """Verify that batch archives retain their own runtime, headers, and package metadata."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build = root / "build"
            groups = ("acme_core", "acme_robotics")
            for group in groups:
                manifest = build / "packages" / group / "package.json"
                manifest.parent.mkdir(parents=True)
                manifest.write_text(
                    json.dumps(
                        {
                            "name": group,
                            "version": "1.2.3",
                            "complete": True,
                            "modules": [],
                            "python_imports": [],
                            "dependencies": {"acme_core": "==1.2.3"} if group == "acme_robotics" else {},
                        }
                    ),
                    encoding="utf-8",
                )

            install_barrier = threading.Barrier(len(groups))

            def install(arguments: object, component: str, stage: Path) -> None:
                if component.endswith("-runtime"):
                    install_barrier.wait(timeout=5)
                manifest = stage / "share/isaacsim/packages" / arguments.group / "package.json"
                manifest.parent.mkdir(parents=True, exist_ok=True)
                manifest.write_bytes((build / "packages" / arguments.group / "package.json").read_bytes())
                (stage / component).touch()
                notice = stage / "share/licenses" / arguments.group / f"{component}-LICENSE.txt"
                notice.parent.mkdir(parents=True, exist_ok=True)
                notice.write_bytes(f"Copyright {component}\r\n".encode())

            arguments = _PACKAGE._ArchiveArguments("sdk", build, root / "dist", "", "Release", "cmake", jobs=2)
            with (
                mock.patch.object(_PACKAGE, "_parse_arguments", return_value=arguments),
                mock.patch.object(_PACKAGE, "_run_install", side_effect=install),
            ):
                self.assertEqual(_PACKAGE._main(), 0)
            archives = sorted((root / "dist").glob("*.tar.xz"))
            metrics = json.loads((root / "dist/sdk_sizes.json").read_text(encoding="utf-8"))
            self.assertEqual(metrics["schema_version"], 2)
            self.assertEqual({row["name"] for row in metrics["sdks"]}, set(groups))
            self.assertEqual(
                {row["name"]: row["dependencies"] for row in metrics["sdks"]},
                {"acme_core": {}, "acme_robotics": {"acme_core": "==1.2.3"}},
            )
            self.assertEqual(metrics["totals"]["size_bytes"], sum(path.stat().st_size for path in archives))
            self.assertEqual(
                metrics["totals"]["installed_size_bytes"],
                sum(row["installed_size_bytes"] for row in metrics["sdks"]),
            )
            self.assertEqual(len(archives), len(groups))
            for group, path in zip(groups, archives, strict=True):
                with tarfile.open(path, "r:xz") as archive:
                    names = archive.getnames()
                    with archive.extractfile(f"share/licenses/{group}/THIRD-PARTY.txt") as notice:
                        data = notice.read()
                        self.assertIn(f"Copyright {group}-runtime\r\n".encode(), data)
                        self.assertIn(f"Copyright {group}-development\r\n".encode(), data)
                    with archive.extractfile(f"THIRD-PARTY-{group}.txt") as notice:
                        self.assertEqual(notice.read(), data)
                    with archive.extractfile(f"share/licenses/{group}/LICENSE") as license_file:
                        canonical = Path(__file__).resolve().parents[4] / "LICENSE"
                        self.assertEqual(license_file.read(), canonical.read_text(encoding="utf-8").encode("utf-8"))
                    self.assertNotIn(f"share/licenses/{group}/LICENSE".encode(), data)
                    archive.extractall(root / "installed", filter="data")
                self.assertIn(f"{group}-runtime", names)
                self.assertIn(f"{group}-development", names)
                self.assertIn(f"share/isaacsim/packages/{group}/package.json", names)
                self.assertNotIn(f"{next(other for other in groups if other != group)}-runtime", names)
            for group in groups:
                self.assertIn(
                    f"Copyright {group}-runtime".encode(),
                    (root / "installed" / f"THIRD-PARTY-{group}.txt").read_bytes(),
                )
            self.assertFalse((root / "dist/.staging").exists())

    def test_package_jobs_are_bounded_and_results_keep_group_order(self) -> None:
        """Run independent packages concurrently without exceeding the requested limit."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            groups = [f"acme_{index}" for index in range(6)]
            for group in groups:
                manifest = root / "build/packages" / group / "package.json"
                manifest.parent.mkdir(parents=True)
                manifest.write_text("{}", encoding="utf-8")
            arguments = _PACKAGE._ArchiveArguments("sdk", root / "build", root / "dist", "", "", "cmake", jobs=2)
            arguments.output_directory.mkdir()
            barrier = threading.Barrier(2)
            lock = threading.Lock()
            active = 0
            maximum_active = 0

            def package(arguments: object) -> dict[str, object]:
                nonlocal active, maximum_active
                with lock:
                    active += 1
                    maximum_active = max(maximum_active, active)
                barrier.wait(timeout=5)
                with lock:
                    active -= 1
                return {"name": arguments.group, "size_bytes": 1, "installed_size_bytes": 2, "file_count": 3}

            with (
                mock.patch.object(_PACKAGE, "_parse_arguments", return_value=arguments),
                mock.patch.object(_PACKAGE, "_package", side_effect=package),
            ):
                self.assertEqual(_PACKAGE._main(), 0)
            self.assertEqual(maximum_active, 2)
            report = json.loads((root / "dist/sdk_sizes.json").read_text(encoding="utf-8"))
            self.assertEqual([row["name"] for row in report["sdks"]], groups)
            self.assertEqual(report["totals"], {"size_bytes": 6, "installed_size_bytes": 12, "file_count": 18})

    def test_package_failure_waits_for_workers_and_removes_stages(self) -> None:
        """Propagate a worker failure after cleaning both failed and successful staging directories."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            groups = ("acme_core", "acme_robotics")
            for group in groups:
                manifest = root / "build/packages" / group / "package.json"
                manifest.parent.mkdir(parents=True)
                manifest.write_text("{}", encoding="utf-8")
            arguments = _PACKAGE._ArchiveArguments("sdk", root / "build", root / "dist", "", "", "cmake", jobs=2)
            barrier = threading.Barrier(2)
            completed = threading.Event()

            def create_archive(arguments: object, stage: Path) -> tuple[Path, dict[str, object]]:
                (stage / "payload").write_bytes(b"payload")
                barrier.wait(timeout=5)
                if arguments.group == "acme_core":
                    raise RuntimeError("Archive failed")
                completed.set()
                return root / "success.tar.xz", {"name": arguments.group}

            with (
                mock.patch.object(_PACKAGE, "_parse_arguments", return_value=arguments),
                mock.patch.object(_PACKAGE, "_create_native_archive", side_effect=create_archive),
            ):
                with self.assertRaisesRegex(RuntimeError, "Archive failed"):
                    _PACKAGE._main()
            self.assertTrue(completed.is_set())
            self.assertFalse((root / "dist/.staging").exists())
            self.assertFalse((root / "dist/sdk_sizes.json").exists())

    def test_package_failure_cancels_queued_work(self) -> None:
        """Stop queued packages while allowing already-running workers to clean up."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            groups = [f"acme_{index}" for index in range(6)]
            for group in groups:
                manifest = root / "build/packages" / group / "package.json"
                manifest.parent.mkdir(parents=True)
                manifest.write_text("{}")
            arguments = _PACKAGE._ArchiveArguments("sdk", root / "build", root / "dist", "", "", "cmake", jobs=2)
            started = []
            barrier = threading.Barrier(2, timeout=5)
            cancelled = threading.Event()

            class ObservedExecutor(_PACKAGE.ThreadPoolExecutor):
                """Release active work once the executor cancels a queued future."""

                def submit(self, *args: object, **kwargs: object) -> Future:
                    future = super().submit(*args, **kwargs)
                    future.add_done_callback(lambda done: cancelled.set() if done.cancelled() else None)
                    return future

            def package(selected: object) -> dict[str, object]:
                started.append(selected.group)
                if selected.group in groups[:2]:
                    barrier.wait()
                if selected.group == groups[0]:
                    raise RuntimeError("Archive failed")
                self.assertTrue(cancelled.wait(timeout=5), "Queued packages were not cancelled")
                return {"name": selected.group}

            with (
                mock.patch.object(_PACKAGE, "_parse_arguments", return_value=arguments),
                mock.patch.object(_PACKAGE, "ThreadPoolExecutor", ObservedExecutor),
                mock.patch.object(_PACKAGE, "_package", side_effect=package),
            ):
                with self.assertRaisesRegex(RuntimeError, "Archive failed"):
                    _PACKAGE._main()
            self.assertTrue(cancelled.is_set())
            self.assertLess(len(started), len(groups))
            self.assertFalse((root / "dist/sdk_sizes.json").exists())

    def test_package_worker_defaults_and_overrides_follow_cpu_allocation(self) -> None:
        """Use one shared cap for CLI and direct argument defaults, including small runners."""
        base = ["package.py", "sdk", "--build-dir", "build", "--output-dir", "dist"]
        for budget, expected in ((1, 1), (2, 2), (64, 4)):
            with (
                self.subTest(budget=budget),
                mock.patch.object(_PACKAGE._BUILD_RESOURCES, "available_cpu_count", return_value=budget),
                mock.patch.object(sys, "argv", base),
            ):
                self.assertEqual(_PACKAGE._parse_arguments().jobs, expected)
                self.assertEqual(
                    _PACKAGE._ArchiveArguments("sdk", Path("build"), Path("dist"), "", "", "cmake").jobs, expected
                )
                with mock.patch.object(sys, "argv", [*base, "--jobs", "128"]):
                    self.assertEqual(_PACKAGE._parse_arguments().jobs, budget)
                with mock.patch.object(sys, "argv", [*base, "--jobs", "1"]):
                    self.assertEqual(_PACKAGE._parse_arguments().jobs, 1)

    def test_package_arguments_reject_invalid_resource_options(self) -> None:
        """Reject nonpositive job counts and unsupported xz presets before staging packages."""
        base = ["package.py", "sdk", "--build-dir", "build", "--output-dir", "dist"]
        for option, value in (("--jobs", "0"), ("--jobs", "-1"), ("--compression-level", "10")):
            with (
                self.subTest(option=option, value=value),
                mock.patch.object(sys, "argv", [*base, option, value]),
                mock.patch("sys.stderr", new_callable=io.StringIO) as stderr,
            ):
                with self.assertRaises(SystemExit) as error:
                    _PACKAGE._parse_arguments()
                self.assertEqual(error.exception.code, 2)
                if option == "--jobs":
                    self.assertIn("--jobs must be at least 1", stderr.getvalue())
        with mock.patch.object(sys, "argv", base):
            self.assertEqual(_PACKAGE._parse_arguments().compression_level, 6)
        self.assertEqual(
            _PACKAGE._ArchiveArguments("sdk", Path("build"), Path("dist"), "", "", "cmake").compression_level, 6
        )
        with mock.patch.object(sys, "argv", [*base, "--jobs", "1", "--compression-level", "1"]):
            arguments = _PACKAGE._parse_arguments()
        self.assertEqual(arguments.jobs, 1)
        self.assertEqual(arguments.compression_level, 1)

    def test_sdk_compression_presets_preserve_payload_and_metadata(self) -> None:
        """Keep archive members and hardlink aliases identical at fast and maximum compression."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            stage.mkdir()
            binary = stage / "library.so"
            binary.write_bytes(b"\x7fELF\x02\x01" + bytes(10) + b"\x03\x00" + b"payload" * 100)
            shutil.copy2(binary, stage / "library.so.1")
            snapshots = []
            for preset in (1, 6, 9):
                destination = root / str(preset)
                destination.mkdir()
                package_stage = root / f"stage-{preset}"
                shutil.copytree(stage, package_stage)
                arguments = _PACKAGE._ArchiveArguments(
                    "sdk", root, destination, "acme", "Release", "cmake", compression_level=preset
                )
                with (
                    mock.patch.object(_PACKAGE, "_run_install"),
                    mock.patch.object(_PACKAGE, "_strip_release_elf_files"),
                    mock.patch.object(
                        _PACKAGE, "_load_manifest", return_value={"version": "1.2.3", "dependencies": {}}
                    ),
                    mock.patch.object(_PACKAGE.lzma, "open", wraps=_PACKAGE.lzma.open) as open_xz,
                ):
                    output, _ = _PACKAGE._create_native_archive(arguments, package_stage)
                if preset == 1:
                    open_xz.assert_called_once_with(
                        output,
                        "wb",
                        filters=[{"id": _PACKAGE.lzma.FILTER_LZMA2, "preset": 1, "dict_size": 8 * 1024 * 1024}],
                    )
                else:
                    open_xz.assert_called_once_with(output, "wb", preset=preset)
                with tarfile.open(output, "r:xz") as archive:
                    snapshots.append(
                        [
                            (
                                member.name,
                                member.type,
                                member.linkname,
                                member.mode,
                                member.mtime if (stage / member.name).is_file() else None,
                                archive.extractfile(member).read() if member.isfile() or member.islnk() else None,
                            )
                            for member in archive.getmembers()
                        ]
                    )
            self.assertEqual(snapshots[0], snapshots[1])
            self.assertEqual(snapshots[0], snapshots[2])

    def test_fast_sdk_compression_retains_long_distance_matches(self) -> None:
        """Compress repeated dependency payloads separated by more than the fast preset's native dictionary."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            stage.mkdir()
            payload = random.Random(0).randbytes(2 * 1024 * 1024)
            (stage / "first.bin").write_bytes(payload)
            (stage / "second.bin").write_bytes(payload)
            arguments = _PACKAGE._ArchiveArguments("sdk", root, root, "acme", "Release", "cmake", compression_level=1)
            with (
                mock.patch.object(_PACKAGE, "_run_install"),
                mock.patch.object(_PACKAGE, "_strip_release_elf_files"),
                mock.patch.object(_PACKAGE, "_load_manifest", return_value={"version": "1.2.3", "dependencies": {}}),
            ):
                output, _ = _PACKAGE._create_native_archive(arguments, stage)
            self.assertLess(output.stat().st_size, len(payload) * 1.1)
            with tarfile.open(output, "r:xz") as archive:
                for name in ("first.bin", "second.bin"):
                    self.assertEqual(archive.extractfile(name).read(), payload)

    def test_load_manifest_accepts_exact_shared_version_dependencies(self) -> None:
        """Preserve lockstep internal dependencies in native artifacts."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            manifest_path = stage / "share" / "isaacsim" / "packages" / "acme_robotics" / "package.json"
            manifest_path.parent.mkdir(parents=True)
            manifest_path.write_text(
                json.dumps(
                    {
                        "name": "acme_robotics",
                        "version": "1.2.3",
                        "complete": True,
                        "modules": ["acme.robotics"],
                        "python_imports": [],
                        "dependencies": {"acme_core": "==1.2.3"},
                    }
                ),
                encoding="utf-8",
            )
            arguments = _PACKAGE._ArchiveArguments("sdk", root / "build", root / "dist", "acme_robotics", "", "cmake")

            manifest = _PACKAGE._load_manifest(arguments, stage)

            self.assertEqual(manifest["dependencies"], {"acme_core": "==1.2.3"})

    def test_load_manifest_rejects_non_lockstep_dependency(self) -> None:
        """Reject internal metadata that accepts another package release."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            manifest_path = stage / "share" / "isaacsim" / "packages" / "acme_robotics" / "package.json"
            manifest_path.parent.mkdir(parents=True)
            manifest_path.write_text(
                json.dumps(
                    {
                        "name": "acme_robotics",
                        "version": "1.2.3",
                        "complete": True,
                        "modules": ["acme.robotics"],
                        "python_imports": [],
                        "dependencies": {"acme_core": ">=1.2,<2"},
                    }
                ),
                encoding="utf-8",
            )
            arguments = _PACKAGE._ArchiveArguments("sdk", root / "build", root / "dist", "acme_robotics", "", "cmake")

            with self.assertRaisesRegex(RuntimeError, "exact shared-version"):
                _PACKAGE._load_manifest(arguments, stage)


if __name__ == "__main__":
    unittest.main()
