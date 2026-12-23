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

"""Test module wheel assembly without compiling module targets."""

from __future__ import annotations

import base64
import csv
import hashlib
import importlib.util
import io
import json
import os
import subprocess
import sys
import tempfile
import threading
import unittest
import venv
import zipfile
from pathlib import Path
from types import ModuleType
from typing import Any
from unittest import mock


def _load_wheel_module() -> ModuleType:
    """Load the wheel tool without conflicting with the third-party wheel package.

    Returns:
        The resulting value.
    """
    path = Path(__file__).parents[1] / "wheel.py"
    spec = importlib.util.spec_from_file_location("isaacsim_module_wheel_tool", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load wheel tool: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


_WHEEL = _load_wheel_module()


def _write_pyproject(path: Path, name: str) -> None:
    """Write the project metadata needed by package discovery.

    Args:
        path: Filesystem path to process.
        name: Name of the item.
    """
    path.parent.mkdir(parents=True)
    path.write_text(f"[project]\nname = {name!r}\n", encoding="utf-8")


def _write_test_wheel(
    path: Path,
    group: str,
    version: str,
    import_name: str,
    dependencies: dict[str, str] | None = None,
    requirements: tuple[str, ...] = (),
    modules: tuple[str, ...] | None = None,
    license_text: str | None = "acme dependency license\n",
    extras: tuple[str, ...] = (),
    python_imports: tuple[str, ...] | None = None,
) -> None:
    """Write a minimal valid wheel archive for content validation tests.

    Args:
        path: Filesystem path to process.
        group: Wheel distribution group.
        version: Package version.
        import_name: Top-level Python import name.
        dependencies: Package dependency names.
        requirements: Python requirement specifications.
        modules: Python modules included in the wheel.
        license_text: Package license contents.
        extras: Optional dependency groups exposed by the distribution.
        python_imports: Registered Python packages, defaulting to ``import_name``.
    """
    imports = (import_name,) if python_imports is None else python_imports
    distribution = group.replace("-", "_")
    manifest_path = f"{distribution}-{version}.data/data/share/isaacsim/packages/{group}/package.json"
    metadata_path = f"{distribution}-{version}.dist-info/METADATA"
    manifest = {
        "name": group,
        "version": version,
        "complete": True,
        "dependencies": dependencies or {},
        "python_imports": list(imports),
    }
    if modules is not None:
        manifest["modules"] = list(modules)
    requirement_metadata = "".join(f"Requires-Dist: {requirement}\n" for requirement in requirements)
    requirement_metadata += "".join(f"Provides-Extra: {extra}\n" for extra in extras)
    with zipfile.ZipFile(path, "w") as archive:
        for package in imports:
            archive.writestr(package.replace(".", "/") + "/__init__.py", "")
            archive.writestr(package.replace(".", "/") + "/py.typed", "")
        archive.writestr(manifest_path, json.dumps(manifest))
        if license_text is not None:
            license_path = f"{distribution}-{version}.data/data/share/licenses/{group}/{_WHEEL._PIP_LICENSE_FILENAME}"
            archive.writestr(license_path, license_text)
        archive.writestr(
            metadata_path,
            f"Metadata-Version: 2.2\nName: {group}\nVersion: {version}\n{requirement_metadata}",
        )


class WheelToolTests(unittest.TestCase):
    """Tests for package discovery, build validation, and wheel assembly."""

    def test_wheel_alias_has_one_payload_owner_and_valid_record(self) -> None:
        """Build a compatibility distribution with an exact dependency and valid file hashes."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "isaacsim_asset-7.0.0-py3-none-any.whl"
            _write_test_wheel(
                source,
                "isaacsim_asset",
                "7.0.0",
                "isaacsim.asset.importer.urdf",
                modules=("isaacsim.asset.importer.urdf",),
                dependencies={"isaacsim_common": "==7.0.0"},
                requirements=("isaacsim-common==7.0.0", "urdf-usd-converter==0.4.0"),
                extras=("optional",),
            )
            with zipfile.ZipFile(source, "a") as archive:
                archive.writestr("isaacsim_asset-7.0.0.dist-info/WHEEL", "Wheel-Version: 1.0\nTag: py3-none-any\n")
                archive.writestr("isaacsim_asset-7.0.0.dist-info/RECORD", "old record\n")
                archive.writestr(
                    "isaacsim_asset-7.0.0.dist-info/entry_points.txt",
                    "[console_scripts]\nasset-tool = isaacsim.asset.importer.urdf:main\n",
                )
                archive.writestr(
                    "isaacsim_asset-7.0.0.data/data/share/licenses/isaacsim_asset/THIRD-PARTY.txt", "Notices\n"
                )
            original_bytes = source.read_bytes()
            project = root / "project"
            _write_pyproject(project / "pyproject.toml", "isaacsim-asset")
            with (project / "pyproject.toml").open("a") as stream:
                stream.write('\n[tool.isaacsim-library]\nwheel-aliases = ["isaacsim-asset-isolated"]\n')
            arguments = _WHEEL._WheelArguments(root, root / "build", root, "release", (), "cmake", root, jobs=1)
            with mock.patch.object(_WHEEL, "_assemble_group", return_value=source):
                artifacts = _WHEEL._assemble_groups(
                    arguments, ("isaacsim_asset",), {"isaacsim_asset": project, "isaacsim_common": root / "common"}
                )
            self.assertEqual(artifacts[0], source)
            self.assertEqual(len(artifacts), 2)
            alias = artifacts[1]
            self.assertEqual(source.read_bytes(), original_bytes)
            self.assertEqual(alias.name, "isaacsim_asset_isolated-7.0.0-py3-none-any.whl")
            with zipfile.ZipFile(source) as original, zipfile.ZipFile(alias) as archive:
                metadata = _WHEEL._read_wheel_metadata(archive)
                self.assertEqual(metadata["Name"], "isaacsim-asset-isolated")
                self.assertEqual(metadata["Version"], "7.0.0")
                self.assertNotIn("isaacsim_asset_isolated-7.0.0.dist-info/entry_points.txt", archive.namelist())
                self.assertEqual(
                    metadata.get_all("Requires-Dist"),
                    ["isaacsim-asset==7.0.0", 'isaacsim-asset[optional]==7.0.0; extra == "optional"'],
                )
                for name in original.namelist():
                    if name.startswith("isaacsim/"):
                        self.assertNotIn(name, archive.namelist())
                manifest = json.loads(
                    archive.read(
                        "isaacsim_asset_isolated-7.0.0.data/data/share/isaacsim/packages/isaacsim_asset_isolated/package.json"
                    )
                )
                self.assertEqual(manifest["dependencies"], {"isaacsim_asset": "==7.0.0"})
                self.assertEqual(manifest["modules"], [])
                self.assertEqual(manifest["python_imports"], [])
                records = list(
                    csv.reader(io.StringIO(archive.read("isaacsim_asset_isolated-7.0.0.dist-info/RECORD").decode()))
                )
                self.assertEqual({row[0] for row in records}, set(archive.namelist()))
                for name, digest, size in records:
                    if name.endswith("/RECORD"):
                        self.assertEqual((digest, size), ("", ""))
                        continue
                    payload = archive.read(name)
                    expected = base64.urlsafe_b64encode(hashlib.sha256(payload).digest()).rstrip(b"=").decode()
                    self.assertEqual(digest, f"sha256={expected}")
                    self.assertEqual(int(size), len(payload))
            _WHEEL._validate_wheel(
                alias, "isaacsim_asset_isolated", manifest, frozenset(("isaacsim_asset",)), notices=b"Notices\n"
            )

    def test_uninstall_wheel_alias_preserves_primary_imports(self) -> None:
        """Resolve the primary from the alias and preserve its imports after uninstalling the alias."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "isaacsim_asset-7.0.0-py3-none-any.whl"
            _write_test_wheel(source, "isaacsim_asset", "7.0.0", "isaacsim.asset.importer.urdf")
            with zipfile.ZipFile(source, "a") as archive:
                archive.writestr(
                    "isaacsim_asset-7.0.0.dist-info/WHEEL",
                    "Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
                )
                records = io.StringIO(newline="")
                writer = csv.writer(records)
                for name in archive.namelist():
                    payload = archive.read(name)
                    digest = base64.urlsafe_b64encode(hashlib.sha256(payload).digest()).rstrip(b"=").decode()
                    writer.writerow((name, f"sha256={digest}", str(len(payload))))
                writer.writerow(("isaacsim_asset-7.0.0.dist-info/RECORD", "", ""))
                archive.writestr("isaacsim_asset-7.0.0.dist-info/RECORD", records.getvalue())
            alias = _WHEEL._ALIASES.build_wheel_alias(source, "isaacsim_asset_isolated", root)
            for installation in ("alias-only", "both"):
                with self.subTest(installation=installation):
                    environment = root / installation
                    venv.EnvBuilder(with_pip=True).create(environment)
                    python = environment / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
                    pip = [str(python), "-I", "-m", "pip", "--disable-pip-version-check", "--no-cache-dir"]

                    def run(arguments: list[str]) -> None:
                        result = subprocess.run(arguments, capture_output=True, text=True, cwd=root, check=False)
                        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

                    wheels = [str(alias)] if installation == "alias-only" else [str(source), str(alias)]
                    run([*pip, "install", "--no-index", "--find-links", str(root), *wheels])
                    probe = (
                        "from importlib.metadata import distribution; "
                        "import isaacsim.asset.importer.urdf; "
                        "assert distribution('isaacsim-asset').version == '7.0.0'"
                    )
                    run([str(python), "-I", "-c", probe])
                    run([*pip, "uninstall", "-y", "isaacsim-asset-isolated"])
                    run([str(python), "-I", "-c", probe])

    def test_wheel_alias_declarations_reject_invalid_names(self) -> None:
        """Reject malformed, self-referencing, and duplicate alternative names."""
        for value in ('"isaacsim-asset"', '["isaacsim-asset"]', '["bad/name"]', '["other", "other"]'):
            with self.subTest(value=value), tempfile.TemporaryDirectory() as directory:
                project = Path(directory)
                (project / "pyproject.toml").write_text(
                    f'[project]\nname = "isaacsim-asset"\n[tool.isaacsim-library]\nwheel-aliases = {value}\n'
                )
                with self.assertRaises(RuntimeError):
                    _WHEEL._ALIASES.read_wheel_aliases(project)

    def test_size_manifest_preserves_rendering_dependencies_and_extra_markers(self) -> None:
        """Expose built-wheel identities and declared requirements without installing the wheels."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            requirements = {
                "isaacsim-rendering": (
                    'isaacsim-rendering-lite-gl==1.2.3; extra == "lite-gl"',
                    'isaacsim-rendering-full-rtx==1.2.3; extra == "full-rtx"',
                ),
                "isaacsim-rendering-lite-gl": ("isaacsim-rendering==1.2.3", "ovstage==0.3.0"),
                "isaacsim-rendering-full-rtx": ("isaacsim-rendering==1.2.3", 'ovrtx==0.6.0; sys_platform == "linux"'),
            }
            for name, dependencies in requirements.items():
                path = root / f"{name.replace('-', '_')}-1.2.3-py3-none-any.whl"
                _write_test_wheel(path, name, "1.2.3", "isaacsim.rendering", requirements=dependencies)

            manifest = _WHEEL._write_wheel_size_manifest(root, "Release")
            self.assertEqual(manifest["schema_version"], 2)
            self.assertEqual(manifest["configuration"], "Release")
            self.assertEqual(
                {row["name"]: row["requires_dist"] for row in manifest["wheels"]},
                {name: list(dependencies) for name, dependencies in requirements.items()},
            )
            self.assertTrue(all(row["version"] == "1.2.3" for row in manifest["wheels"]))
            self.assertEqual(manifest["totals"]["size_bytes"], sum(path.stat().st_size for path in root.glob("*.whl")))
            self.assertEqual(json.loads((root / "wheel_sizes.json").read_text(encoding="utf-8")), manifest)

    def test_size_manifest_records_empty_requirements(self) -> None:
        """Distinguish a wheel with no dependencies from missing dependency metadata."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            _write_test_wheel(root / "acme-1.0-py3-none-any.whl", "acme", "1.0", "acme")
            manifest = _WHEEL._build_wheel_size_manifest(root, "Release")
            self.assertEqual(manifest["wheels"][0]["requires_dist"], [])

    def test_parse_arguments_validates_jobs_and_limits_default(self) -> None:
        """Use a small CPU-aware default and reject invalid worker counts."""
        command = [
            "wheel.py",
            "--repo-root",
            ".",
            "--build-dir",
            "build",
            "--output-dir",
            "dist",
            "--build-deps-dir",
            "deps",
        ]
        for cpus, expected in ((1, 1), (2, 2), (64, 4)):
            with (
                self.subTest(cpus=cpus),
                mock.patch.object(_WHEEL.sys, "argv", command),
                mock.patch.object(_WHEEL._BUILD_RESOURCES, "available_cpu_count", return_value=cpus),
            ):
                self.assertEqual(_WHEEL._parse_arguments().jobs, expected)
                self.assertEqual(
                    _WHEEL._WheelArguments(
                        Path("."), Path("build"), Path("dist"), "release", (), "cmake", Path("deps")
                    ).jobs,
                    expected,
                )
                with mock.patch.object(_WHEEL.sys, "argv", [*command, "--jobs", "128"]):
                    self.assertEqual(_WHEEL._parse_arguments().jobs, cpus)
        for jobs in ("0", "-1"):
            with (
                self.subTest(jobs=jobs),
                mock.patch.object(_WHEEL.sys, "argv", [*command, "--jobs", jobs]),
                mock.patch("sys.stderr", new_callable=io.StringIO) as stderr,
                self.assertRaises(SystemExit),
            ):
                _WHEEL._parse_arguments()
            self.assertIn("--jobs must be at least 1", stderr.getvalue())
        with (
            mock.patch.object(_WHEEL.sys, "argv", [*command, "--jobs", "3"]),
            mock.patch.object(_WHEEL._BUILD_RESOURCES, "available_cpu_count", return_value=8),
        ):
            self.assertEqual(_WHEEL._parse_arguments().jobs, 3)

    def test_assemble_groups_limits_concurrency_and_preserves_selection_order(self) -> None:
        """Overlap independent work while preserving the caller's reporting order."""
        for jobs in (1, 2):
            with self.subTest(jobs=jobs), tempfile.TemporaryDirectory() as temporary_directory:
                root = Path(temporary_directory)
                groups = ("acme_alpha", "acme_beta", "acme_gamma", "acme_delta")
                projects = {group: root / group for group in groups}
                for group, project in projects.items():
                    _write_pyproject(project / "pyproject.toml", group)
                arguments = _WHEEL._WheelArguments(
                    root, root / "build", root / "dist", "release", (), "cmake", root, jobs=jobs
                )
                barrier = threading.Barrier(jobs, timeout=5)
                lock = threading.Lock()
                active = 0
                maximum = 0
                completed = []
                second_completed = threading.Event()

                def assemble(_arguments: Any, group: str, project: Path, internal: frozenset[str]) -> Path:
                    """Keep each batch active together and reverse its first pair."""
                    nonlocal active, maximum
                    self.assertEqual(project, projects[group])
                    self.assertEqual(internal, frozenset(groups))
                    with lock:
                        active += 1
                        maximum = max(maximum, active)
                    try:
                        barrier.wait()
                        if jobs == 2 and group == groups[0]:
                            self.assertTrue(second_completed.wait(timeout=5))
                        with lock:
                            completed.append(group)
                        if group == groups[1]:
                            second_completed.set()
                        barrier.wait()
                        return arguments.output_directory / f"{group}.whl"
                    finally:
                        with lock:
                            active -= 1

                with mock.patch.object(_WHEEL, "_assemble_group", side_effect=assemble):
                    wheels = _WHEEL._assemble_groups(arguments, groups, projects)

                self.assertEqual(maximum, jobs)
                self.assertEqual(active, 0)
                self.assertEqual(wheels, tuple(arguments.output_directory / f"{group}.whl" for group in groups))
                if jobs == 2:
                    self.assertLess(completed.index(groups[1]), completed.index(groups[0]))

    def test_failed_parallel_assembly_waits_for_cleanup_and_omits_summary(self) -> None:
        """Propagate failures only after active staging directories are removed."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            groups = ("acme_alpha", "acme_beta")
            projects = {group: root / group for group in groups}
            for group, project in projects.items():
                _write_pyproject(project / "pyproject.toml", group)
            arguments = _WHEEL._WheelArguments(
                root, root / "build", root / "dist", "release", (), "cmake", root, jobs=2
            )
            barrier = threading.Barrier(2, timeout=5)
            stages = []

            def assemble(_arguments: Any, group: str, _project: Path, _internal: frozenset[str]) -> Path:
                """Exercise cleanup in both a failed worker and its active peer."""
                with tempfile.TemporaryDirectory(prefix=group, dir=root) as stage:
                    stages.append(Path(stage))
                    barrier.wait()
                    if group == groups[0]:
                        raise RuntimeError("wheel assembly failed")
                    return root / f"{group}.whl"

            with (
                mock.patch.object(_WHEEL, "_parse_arguments", return_value=arguments),
                mock.patch.object(_WHEEL, "_validate_cmake_build"),
                mock.patch.object(_WHEEL, "_discover_groups", return_value=projects),
                mock.patch.object(_WHEEL, "_select_groups", return_value=groups),
                mock.patch.object(_WHEEL, "_assemble_group", side_effect=assemble),
                mock.patch.object(_WHEEL, "_write_wheel_size_manifest") as write_manifest,
                mock.patch.object(_WHEEL, "_print_wheel_sizes") as print_sizes,
                self.assertRaisesRegex(RuntimeError, "wheel assembly failed"),
            ):
                _WHEEL._main()
            write_manifest.assert_not_called()
            print_sizes.assert_not_called()
            self.assertEqual(len(stages), 2)
            self.assertTrue(all(not stage.exists() for stage in stages))

    def test_discover_groups_accepts_any_two_component_package_root(self) -> None:
        """Test discover groups accepts any two component package root."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            package_root = repo_root / "source" / "libraries" / "acme" / "robotics"
            _write_pyproject(package_root / "pyproject.toml", "acme-robotics")

            self.assertEqual(_WHEEL._discover_groups(repo_root), {"acme_robotics": package_root})

    def test_discover_groups_accepts_flat_package_root(self) -> None:
        """Test discover groups accepts flat package root."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            package_root = repo_root / "source" / "libraries" / "acme_robotics"
            _write_pyproject(package_root / "pyproject.toml", "acme-robotics")

            self.assertEqual(_WHEEL._discover_groups(repo_root), {"acme_robotics": package_root})

    def test_discover_groups_includes_nested_backend_roots(self) -> None:
        """Discover both a domain package and independently owned backend packages."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            rendering = repo_root / "source" / "libraries" / "isaacsim" / "rendering"
            _write_pyproject(rendering / "pyproject.toml", "isaacsim-rendering")
            _write_pyproject(rendering / "raster" / "pyproject.toml", "isaacsim-rendering-raster")
            _write_pyproject(rendering / "path_tracer" / "pyproject.toml", "isaacsim-rendering-path-tracer")

            self.assertEqual(
                _WHEEL._discover_groups(repo_root),
                {
                    "isaacsim_rendering": rendering,
                    "isaacsim_rendering_raster": rendering / "raster",
                    "isaacsim_rendering_path_tracer": rendering / "path_tracer",
                },
            )

    def test_discover_groups_includes_four_level_roots_below_plain_directory(self) -> None:
        """Discover four-directory roots that share a plain namespace directory below a domain package."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            rendering = repo_root / "source" / "libraries" / "isaacsim" / "rendering"
            _write_pyproject(rendering / "pyproject.toml", "isaacsim-rendering")
            _write_pyproject(rendering / "lite" / "gl" / "pyproject.toml", "isaacsim-rendering-lite-gl")
            _write_pyproject(rendering / "lite" / "vk" / "pyproject.toml", "isaacsim-rendering-lite-vk")

            self.assertEqual(
                _WHEEL._discover_groups(repo_root),
                {
                    "isaacsim_rendering": rendering,
                    "isaacsim_rendering_lite_gl": rendering / "lite" / "gl",
                    "isaacsim_rendering_lite_vk": rendering / "lite" / "vk",
                },
            )

    def test_discover_groups_ignores_deeper_build_projects(self) -> None:
        """Do not discover projects inside a backend's build or vendor directories."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            rendering = repo_root / "source" / "libraries" / "isaacsim" / "rendering"
            _write_pyproject(rendering / "raster" / "pyproject.toml", "isaacsim-rendering-raster")
            _write_pyproject(rendering / "raster" / "build" / "pyproject.toml", "unrelated-build-project")

            self.assertEqual(_WHEEL._discover_groups(repo_root), {"isaacsim_rendering_raster": rendering / "raster"})

    def test_discover_groups_rejects_duplicate_flat_and_two_component_roots(self) -> None:
        """Test discover groups rejects duplicate flat and two component roots."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            flat_root = repo_root / "source" / "libraries" / "acme_robotics"
            nested_root = repo_root / "source" / "libraries" / "acme" / "robotics"
            _write_pyproject(flat_root / "pyproject.toml", "acme-robotics")
            _write_pyproject(nested_root / "pyproject.toml", "acme-robotics")

            with self.assertRaisesRegex(RuntimeError, "Duplicate module package group"):
                _WHEEL._discover_groups(repo_root)

    def test_discover_groups_uses_project_name_when_namespace_differs_from_distribution(
        self,
    ) -> None:
        """Test discover groups uses project name when namespace differs from distribution."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            pyproject = repo_root / "source" / "libraries" / "acme" / "robotics" / "pyproject.toml"
            _write_pyproject(pyproject, "isaacsim-robot-schema")

            self.assertEqual(
                _WHEEL._discover_groups(repo_root),
                {"isaacsim_robot_schema": pyproject.parent},
            )

    def test_discover_groups_rejects_invalid_project_name(self) -> None:
        """Test discover groups rejects invalid project name."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            package_root = repo_root / "source" / "libraries" / "acme_schemas" / "robot"
            _write_pyproject(package_root / "pyproject.toml", "123-invalid")

            with self.assertRaisesRegex(RuntimeError, "invalid distribution name"):
                _WHEEL._discover_groups(repo_root)

    def test_validate_cmake_build_checks_configuration_and_python(self) -> None:
        """Test validate cmake build checks configuration and python."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_directory = repo_root / "build"
            build_directory.mkdir()
            source_directory = repo_root / "source" / "libraries"
            source_directory.mkdir(parents=True)
            (build_directory / "CMakeCache.txt").write_text(
                "\n".join(
                    (
                        f"CMAKE_HOME_DIRECTORY:INTERNAL={source_directory.as_posix()}",
                        "CMAKE_BUILD_TYPE:STRING=Release",
                        "ISAACSIM_ENABLE_PYTHON:BOOL=ON",
                        "ISAACSIM_ENABLE_PYTHON_BINDINGS:BOOL=ON",
                        "ISAACSIM_ENFORCE_COMPLETE_PACKAGES:BOOL=ON",
                        f"Python_EXECUTABLE:FILEPATH={sys.executable}",
                    )
                ),
                encoding="utf-8",
            )
            build_dependencies = repo_root / "wheel-build"
            arguments = _WHEEL._WheelArguments(
                repo_root,
                build_directory,
                repo_root / "dist",
                "release",
                (),
                "cmake",
                build_dependencies,
            )

            _WHEEL._validate_cmake_build(arguments)
            incompatible = _WHEEL._WheelArguments(
                repo_root,
                build_directory,
                repo_root / "dist",
                "debug",
                (),
                "cmake",
                build_dependencies,
            )
            with self.assertRaisesRegex(RuntimeError, "CMAKE_BUILD_TYPE"):
                _WHEEL._validate_cmake_build(incompatible)

    def test_build_environment_disables_cmake_and_uses_unique_stage(self) -> None:
        """Test build environment disables cmake and uses unique stage."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            backend_path = repo_root / "wheel-build"
            backend_path.mkdir(parents=True)
            stage = repo_root / "stage"
            (stage / "python").mkdir(parents=True)
            (stage / "share").mkdir()
            arguments = _WHEEL._WheelArguments(
                repo_root,
                repo_root / "build",
                repo_root / "dist",
                "release",
                (),
                "cmake",
                backend_path,
            )

            with mock.patch.dict(os.environ, {"PYTHONPATH": "existing"}, clear=True):
                environment = _WHEEL._build_environment(arguments, stage)

            self.assertEqual(environment["SKBUILD_WHEEL_CMAKE"], "false")
            self.assertEqual(
                environment["SKBUILD_WHEEL_FORCE_INCLUDE"],
                f"{stage / 'python'}=.;{stage / 'share'}=${{SKBUILD_DATA_DIR}}/share",
            )
            self.assertEqual(environment["PYTHONPATH"], str(backend_path))
            self.assertEqual(environment["PYTHONDONTWRITEBYTECODE"], "1")

    def test_schema_variant_selects_component_and_pure_wheel_build_tag(self) -> None:
        """Keep USD-specific schema payloads distinguishable without making them native wheels."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            project = root / "project"
            _write_pyproject(project / "pyproject.toml", "acme-schema")
            with (project / "pyproject.toml").open("a", encoding="utf-8") as stream:
                stream.write(
                    "\n[tool.isaacsim-library]\n"
                    'default-wheel-variant = "usd2608"\n'
                    'wheel-variants = ["usd2608", "usd2511"]\n'
                )
            arguments = _WHEEL._WheelArguments(
                root,
                root / "build",
                root / "dist",
                "release",
                (),
                "cmake",
                root / "wheel-build",
                variants=(("acme_schema", "usd2511"),),
            )

            variant = _WHEEL._select_wheel_variant(arguments, "acme_schema", project)
            with mock.patch.object(_WHEEL.subprocess, "run") as run:
                _WHEEL._run_install(arguments, "acme_schema", root / "stage", variant)

            self.assertEqual(variant, "usd2511")
            self.assertIn("acme_schema-python-usd2511", run.call_args.args[0])

    def test_strip_release_elf_files_uses_configured_toolchain(self) -> None:
        """Strip ELF payloads in release stages while leaving ordinary data alone."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_directory = root / "build"
            build_directory.mkdir()
            strip = root / "toolchain" / "strip"
            strip.parent.mkdir()
            strip.touch()
            (build_directory / "CMakeCache.txt").write_text(f"CMAKE_STRIP:FILEPATH={strip}\n", encoding="utf-8")
            stage = root / "stage"
            stage.mkdir()
            elf = stage / "module.so"
            elf.write_bytes(b"\x7fELFpayload")
            electron = stage / "lib/python3.12/site-packages/isaacsim/application_runtime/runtime/electron/electron"
            electron.parent.mkdir(parents=True)
            electron.write_bytes(b"\x7fELFupstream")
            (stage / "module.py").write_text("value = 1\n", encoding="utf-8")
            arguments = _WHEEL._WheelArguments(
                root,
                build_directory,
                root / "dist",
                "release",
                (),
                "cmake",
                root / "wheel-build",
            )

            with mock.patch.object(_WHEEL.subprocess, "run") as run:
                stripped = _WHEEL._strip_release_elf_files(arguments, stage)

            self.assertEqual(stripped, (elf,))
            run.assert_called_once_with([str(strip), "--strip-unneeded", str(elf)], check=True)

    def test_strip_release_elf_files_preserves_debug_stage(self) -> None:
        """Keep ELF symbols when assembling a debug wheel."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            stage = root / "stage"
            stage.mkdir()
            (stage / "module.so").write_bytes(b"\x7fELFpayload")
            arguments = _WHEEL._WheelArguments(
                root,
                root / "build",
                root / "dist",
                "debug",
                (),
                "cmake",
                root / "wheel-build",
            )

            with mock.patch.object(_WHEEL.subprocess, "run") as run:
                stripped = _WHEEL._strip_release_elf_files(arguments, stage)

            self.assertEqual(stripped, ())
            run.assert_not_called()

    def test_select_groups_skips_native_only_packages_unless_requested(self) -> None:
        """Test select groups skips native only packages unless requested."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_directory = repo_root / "build"
            discovered_groups: dict[str, Path] = {}
            for group, imports in (
                ("acme_native", []),
                ("acme_python", ["acme.python"]),
                ("acme_runtime", []),
            ):
                package_root = repo_root / "source" / "libraries" / Path(*group.split("_", 1))
                _write_pyproject(package_root / "pyproject.toml", group.replace("_", "-"))
                if group == "acme_runtime":
                    with (package_root / "pyproject.toml").open("a", encoding="utf-8") as stream:
                        stream.write("\n[tool.isaacsim-library]\nwheel-runtime-only = true\n")
                discovered_groups[group] = package_root
                manifest_path = build_directory / "packages" / group / "package.json"
                manifest_path.parent.mkdir(parents=True)
                manifest_path.write_text(
                    json.dumps(
                        {
                            "name": group,
                            "version": "1.2.3",
                            "complete": True,
                            "modules": [f"acme.{group.removeprefix('acme_')}"],
                            "dependencies": {},
                            "python_imports": imports,
                        }
                    ),
                    encoding="utf-8",
                )
            build_dependencies = repo_root / "wheel-build"
            arguments = _WHEEL._WheelArguments(
                repo_root,
                build_directory,
                repo_root / "dist",
                "release",
                (),
                "cmake",
                build_dependencies,
            )

            groups = _WHEEL._select_groups(arguments, discovered_groups)
            self.assertEqual(groups, ("acme_python", "acme_runtime"))

            with (discovered_groups["acme_native"] / "pyproject.toml").open("a", encoding="utf-8") as stream:
                stream.write("\n[tool.isaacsim-library]\nsdk-only = true\n")
            self.assertEqual(_WHEEL._select_groups(arguments, discovered_groups), groups)
            native_manifest = build_directory / "packages/acme_native/package.json"
            manifest = json.loads(native_manifest.read_text(encoding="utf-8"))
            manifest["python_imports"] = ["acme.native"]
            native_manifest.write_text(json.dumps(manifest), encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "SDK-only package"):
                _WHEEL._select_groups(arguments, discovered_groups)
            manifest["python_imports"] = []
            native_manifest.write_text(json.dumps(manifest), encoding="utf-8")

            explicit = _WHEEL._WheelArguments(
                repo_root,
                build_directory,
                repo_root / "dist",
                "release",
                ("acme_native",),
                "cmake",
                build_dependencies,
            )
            with self.assertRaisesRegex(
                RuntimeError, "does not set \\[tool\\.isaacsim-library\\]\\.wheel-runtime-only"
            ):
                _WHEEL._select_groups(explicit, discovered_groups)

    def test_rejects_non_boolean_runtime_only_option(self) -> None:
        """Reject flags that could accidentally make a native package publishable."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            project = Path(temporary_directory) / "runtime"
            _write_pyproject(project / "pyproject.toml", "acme-runtime")
            with (project / "pyproject.toml").open("a", encoding="utf-8") as stream:
                stream.write('\n[tool.isaacsim-library]\nwheel-runtime-only = "false"\n')

            with self.assertRaisesRegex(RuntimeError, "wheel-runtime-only must be a boolean"):
                _WHEEL._read_library_options(project)

    def test_runtime_only_stage_can_omit_python_payload(self) -> None:
        """Permit metadata-only runtimes while still requiring declared Python imports."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            stage = Path(temporary_directory)
            manifest_path = stage / "share" / "isaacsim" / "packages" / "acme_runtime" / "package.json"
            manifest_path.parent.mkdir(parents=True)
            manifest = {
                "name": "acme_runtime",
                "version": "1.2.3",
                "complete": True,
                "modules": ["acme.runtime"],
                "dependencies": {},
                "python_imports": [],
            }
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            license_path = stage / "share" / "licenses" / "acme_runtime" / _WHEEL._PIP_LICENSE_FILENAME
            license_path.parent.mkdir(parents=True)
            license_path.write_text("Runtime license\n", encoding="utf-8")

            with self.assertRaisesRegex(RuntimeError, "did not install a payload"):
                _WHEEL._load_staged_manifest(stage, "acme_runtime")
            self.assertEqual(
                _WHEEL._load_staged_manifest(stage, "acme_runtime", allow_empty_payload=True),
                manifest,
            )
            manifest["python_imports"] = ["acme.runtime"]
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "did not install a payload"):
                _WHEEL._load_staged_manifest(stage, "acme_runtime", allow_empty_payload=True)

    def test_select_groups_skips_an_optional_group_that_was_not_configured(self) -> None:
        """Test select groups skips an optional group without a manifest unless it is requested."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_directory = repo_root / "build"
            manifest_path = build_directory / "packages" / "acme_python" / "package.json"
            manifest_path.parent.mkdir(parents=True)
            manifest_path.write_text(
                json.dumps(
                    {
                        "name": "acme_python",
                        "version": "1.2.3",
                        "complete": True,
                        "modules": ["acme.python"],
                        "dependencies": {},
                        "python_imports": ["acme.python"],
                    }
                ),
                encoding="utf-8",
            )
            discovered_groups = {
                "acme_python": repo_root / "source" / "libraries" / "acme" / "python",
                "acme_optional": repo_root / "source" / "libraries" / "acme" / "optional",
            }
            _write_pyproject(discovered_groups["acme_python"] / "pyproject.toml", "acme-python")
            _write_pyproject(discovered_groups["acme_optional"] / "pyproject.toml", "acme-optional")
            with (discovered_groups["acme_optional"] / "pyproject.toml").open("a", encoding="utf-8") as stream:
                stream.write("\n[tool.isaacsim-library]\noptional = true\n")
            arguments = _WHEEL._WheelArguments(
                repo_root, build_directory, repo_root / "dist", "release", (), "cmake", repo_root / "wheel-build"
            )

            self.assertEqual(_WHEEL._select_groups(arguments, discovered_groups), ("acme_python",))

            explicit = _WHEEL._WheelArguments(
                repo_root,
                build_directory,
                repo_root / "dist",
                "release",
                ("acme_optional",),
                "cmake",
                repo_root / "wheel-build",
            )
            with self.assertRaisesRegex(RuntimeError, "Package manifest is missing"):
                _WHEEL._select_groups(explicit, discovered_groups)

    def test_select_groups_fails_a_required_group_without_a_manifest(self) -> None:
        """Test select groups fails a group that is not optional and wrote no manifest."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_directory = repo_root / "build"
            build_directory.mkdir()
            core = repo_root / "source" / "libraries" / "acme" / "core"
            _write_pyproject(core / "pyproject.toml", "acme-core")
            arguments = _WHEEL._WheelArguments(
                repo_root, build_directory, repo_root / "dist", "release", (), "cmake", repo_root / "wheel-build"
            )

            with self.assertRaisesRegex(RuntimeError, "Package manifest is missing"):
                _WHEEL._select_groups(arguments, {"acme_core": core})

    def test_select_groups_rejects_a_non_boolean_optional_option(self) -> None:
        """Test select groups rejects an optional option that is not a boolean."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_directory = repo_root / "build"
            build_directory.mkdir()
            core = repo_root / "source" / "libraries" / "acme" / "core"
            _write_pyproject(core / "pyproject.toml", "acme-core")
            with (core / "pyproject.toml").open("a", encoding="utf-8") as stream:
                stream.write('\n[tool.isaacsim-library]\noptional = "yes"\n')
            arguments = _WHEEL._WheelArguments(
                repo_root, build_directory, repo_root / "dist", "release", (), "cmake", repo_root / "wheel-build"
            )

            with self.assertRaisesRegex(RuntimeError, "optional must be a boolean"):
                _WHEEL._select_groups(arguments, {"acme_core": core})

    def test_validate_wheel_rejects_tests(self) -> None:
        """Test validate wheel rejects tests."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            _write_test_wheel(wheel_path, "acme_robotics", "1.2.3", "acme.robotics")
            with zipfile.ZipFile(wheel_path, "a") as archive:
                archive.writestr("acme/robotics/tests/test_api.py", "")
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": {},
                "python_imports": ["acme.robotics"],
            }

            with self.assertRaisesRegex(RuntimeError, "forbidden"):
                _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_accepts_registered_parent_package(self) -> None:
        """Allow a distribution to expose a parent facade alongside its child packages."""
        imports = ("acme.robotics", "acme.robotics.adapters")
        manifest = {
            "name": "acme_robotics",
            "version": "1.2.3",
            "complete": True,
            "dependencies": {},
            "python_imports": list(imports),
        }
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            _write_test_wheel(wheel_path, "acme_robotics", "1.2.3", imports[0], python_imports=imports)
            _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_rejects_unregistered_parent_initializer(self) -> None:
        """Keep namespace parents free of initializers unless this distribution registers them."""
        manifest = {
            "name": "acme_robotics",
            "version": "1.2.3",
            "complete": True,
            "dependencies": {},
            "python_imports": ["acme.robotics.adapters"],
        }
        for initializer in ("acme/__init__.py", "acme/robotics/__init__.py"):
            with self.subTest(initializer=initializer), tempfile.TemporaryDirectory() as temporary_directory:
                wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
                _write_test_wheel(wheel_path, "acme_robotics", "1.2.3", "acme.robotics.adapters")
                with zipfile.ZipFile(wheel_path, "a") as archive:
                    archive.writestr(initializer, "")
                with self.assertRaisesRegex(RuntimeError, "namespace package initializers"):
                    _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_requires_nonempty_license_aggregate(self) -> None:
        """Reject a wheel that omits or empties its redistributed dependency notices."""
        manifest = {
            "name": "acme_robotics",
            "version": "1.2.3",
            "complete": True,
            "dependencies": {},
            "python_imports": ["acme.robotics"],
        }
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            missing = root / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            _write_test_wheel(missing, "acme_robotics", "1.2.3", "acme.robotics", license_text=None)
            with self.assertRaisesRegex(RuntimeError, "must contain exactly one.*PIP-LICENSES"):
                _WHEEL._validate_wheel(missing, "acme_robotics", manifest)

            empty = root / "acme_robotics-1.2.3-cp312-abi3-empty.whl"
            _write_test_wheel(empty, "acme_robotics", "1.2.3", "acme.robotics", license_text="")
            with self.assertRaisesRegex(RuntimeError, "empty license aggregate"):
                _WHEEL._validate_wheel(empty, "acme_robotics", manifest)

    def test_validate_wheel_accepts_exact_internal_dependency(self) -> None:
        """Test validate wheel accepts exact internal dependency."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_core": "==1.2.3"}
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies,
                ("acme-core==1.2.3",),
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }

            _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_internal_extra_requires_a_declared_extra_and_exact_shared_version(self) -> None:
        """Runtime extras may remain outside the mandatory native dependency closure."""
        with tempfile.TemporaryDirectory() as directory:
            wheel = Path(directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": {},
                "python_imports": ["acme.robotics"],
            }
            for requirement, extras, valid in (
                ('acme-runtime==1.2.3; extra == "runtime"', ("runtime",), True),
                ('acme-runtime>=1.2.3; extra == "runtime"', ("runtime",), False),
                ('acme-runtime==1.2.3; extra == "runtime"', (), False),
                ('acme-runtime==1.2.3; sys_platform == "linux"', ("runtime",), False),
            ):
                with self.subTest(requirement=requirement, extras=extras):
                    _write_test_wheel(
                        wheel,
                        "acme_robotics",
                        "1.2.3",
                        "acme.robotics",
                        requirements=(requirement,),
                        extras=extras,
                    )
                    if valid:
                        _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, ("acme_runtime",))
                    else:
                        with self.assertRaisesRegex(RuntimeError, "native package manifest"):
                            _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, ("acme_runtime",))

    def test_forwarded_extras_preserve_the_mandatory_native_dependency(self) -> None:
        """Allow base and feature-specific clauses for the same internal package."""
        with tempfile.TemporaryDirectory() as directory:
            wheel = Path(directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_rendering": "==1.2.3"}
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }
            optional_requirements = (
                'acme-rendering[lite-gl]==1.2.3; extra == "lite-gl"',
                'acme-rendering[full-rtx]==1.2.3; extra == "full-rtx"',
            )
            for base in ("acme-rendering==1.2.3", "acme-rendering[lite-gl]==1.2.3"):
                with self.subTest(base=base):
                    _write_test_wheel(
                        wheel,
                        "acme_robotics",
                        "1.2.3",
                        "acme.robotics",
                        dependencies=dependencies,
                        requirements=(base, *optional_requirements),
                        extras=("lite-gl", "full-rtx"),
                    )
                    _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, frozenset(("acme_rendering",)))
            _write_test_wheel(
                wheel,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies=dependencies,
                requirements=optional_requirements,
                extras=("lite-gl", "full-rtx"),
            )
            with self.assertRaisesRegex(RuntimeError, "must be unconditional"):
                _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, frozenset(("acme_rendering",)))

    def test_optional_forwarding_checks_every_version_and_marker(self) -> None:
        """Reject invalid optional clauses even when a valid base clause exists."""
        with tempfile.TemporaryDirectory() as directory:
            wheel = Path(directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_rendering": "==1.2.3"}
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }
            for optional in (
                'acme-rendering[full-rtx]==1.2.2; extra == "full-rtx"',
                'acme-rendering[full-rtx]>=1.2.3; extra == "full-rtx"',
                'acme-rendering[full-rtx]==1.2.3; extra == "missing"',
                'acme-rendering[full-rtx]==1.2.3; sys_platform == "linux"',
            ):
                with self.subTest(optional=optional):
                    _write_test_wheel(
                        wheel,
                        "acme_robotics",
                        "1.2.3",
                        "acme.robotics",
                        dependencies=dependencies,
                        requirements=("acme-rendering==1.2.3", optional),
                        extras=("full-rtx",),
                    )
                    with self.assertRaises(RuntimeError):
                        _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, frozenset(("acme_rendering",)))

    def test_separate_extras_can_select_the_same_optional_provider(self) -> None:
        """Retain every feature clause for a provider outside the native graph."""
        with tempfile.TemporaryDirectory() as directory:
            wheel = Path(directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": {},
                "python_imports": ["acme.robotics"],
            }
            _write_test_wheel(
                wheel,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                requirements=(
                    'acme-rendering[lite-gl]==1.2.3; extra == "lite-gl"',
                    'acme-rendering[full-rtx]==1.2.3; extra == "full-rtx"',
                ),
                extras=("lite-gl", "full-rtx"),
            )
            _WHEEL._validate_wheel(wheel, "acme_robotics", manifest, frozenset(("acme_rendering",)))

    def test_validate_wheel_accepts_legacy_import_owned_by_compatibility_distribution(self) -> None:
        """Test validate wheel accepts legacy import owned by compatibility distribution."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_deprecated-1.2.3-cp312-abi3-any.whl"
            _write_test_wheel(wheel_path, "acme_deprecated", "1.2.3", "acme.core.legacy")
            manifest = {
                "name": "acme_deprecated",
                "version": "1.2.3",
                "complete": True,
                "dependencies": {},
                "python_imports": ["acme.core.legacy"],
            }

            _WHEEL._validate_wheel(wheel_path, "acme_deprecated", manifest)

    def test_validate_wheel_accepts_omitted_native_only_dependency(self) -> None:
        """Test validate wheel accepts omitted native only dependency."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_core": "==1.2.3"}
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies,
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }

            _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_rejects_different_internal_dependency_version(self) -> None:
        """Test validate wheel rejects different internal dependency version."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_core": "==1.2.3"}
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies,
                ("acme-core==1.2.2",),
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }

            with self.assertRaisesRegex(RuntimeError, "must require acme_core==1.2.3"):
                _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_rejects_ranged_internal_dependency_manifest(self) -> None:
        """Test validate wheel rejects ranged internal dependency manifest."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_core": ">=1.2,<2"}
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies,
                ("acme-core>=1.2,<2",),
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }

            with self.assertRaisesRegex(RuntimeError, "must require acme_core==1.2.3"):
                _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_rejects_conditional_internal_dependency(self) -> None:
        """Test validate wheel rejects conditional internal dependency."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            dependencies = {"acme_core": "==1.2.3"}
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                dependencies,
                ("acme-core==1.2.3; sys_platform == 'linux'",),
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": dependencies,
                "python_imports": ["acme.robotics"],
            }

            with self.assertRaisesRegex(RuntimeError, "must be unconditional"):
                _WHEEL._validate_wheel(wheel_path, "acme_robotics", manifest)

    def test_validate_wheel_rejects_undeclared_internal_requirement(self) -> None:
        """Test validate wheel rejects undeclared internal requirement."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel_path = Path(temporary_directory) / "acme_robotics-1.2.3-cp312-abi3-any.whl"
            _write_test_wheel(
                wheel_path,
                "acme_robotics",
                "1.2.3",
                "acme.robotics",
                requirements=("acme-core==1.2.3",),
            )
            manifest = {
                "name": "acme_robotics",
                "version": "1.2.3",
                "complete": True,
                "dependencies": {},
                "python_imports": ["acme.robotics"],
            }

            with self.assertRaisesRegex(RuntimeError, "native package manifest does not"):
                _WHEEL._validate_wheel(
                    wheel_path,
                    "acme_robotics",
                    manifest,
                    frozenset(("acme_core", "acme_robotics")),
                )

    @mock.patch.dict(os.environ, {"ISAACSIM_SKIP_PACKAGE_NOTICES": ""})
    def test_assemble_group_uses_temporary_stage_and_publishes_one_wheel(self) -> None:
        """Test assemble group uses temporary stage and publishes one wheel."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            build_dependencies = repo_root / "wheel-build"
            build_dependencies.mkdir()
            output_directory = repo_root / "dist"
            project_directory = repo_root / "source" / "libraries" / "acme" / "robotics"
            _write_pyproject(project_directory / "pyproject.toml", "acme-robotics")
            arguments = _WHEEL._WheelArguments(
                repo_root,
                repo_root / "build",
                output_directory,
                "release",
                (),
                "cmake",
                build_dependencies,
            )

            def install_component(
                _arguments: Any,
                group: str,
                stage: Path,
                _variant: str | None = None,
            ) -> None:
                (stage / "python" / "acme" / "robotics").mkdir(parents=True)
                (stage / "share" / "isaacsim" / "packages" / group).mkdir(parents=True)
                manifest = {
                    "name": group,
                    "version": "1.2.3",
                    "complete": True,
                    "modules": ["acme.robotics"],
                    "dependencies": {},
                    "python_imports": ["acme.robotics"],
                }
                (stage / "share" / "isaacsim" / "packages" / group / "package.json").write_text(
                    json.dumps(manifest), encoding="utf-8"
                )
                license_path = stage / "share" / "licenses" / group / "isaacsim-libraries-PIP-LICENSES.txt"
                license_path.parent.mkdir(parents=True)
                # Exact bytes: text mode would write CRLF on Windows, which the notice keeps verbatim.
                license_path.write_bytes(b"acme dependency license\n")

            def build_wheel(command: list[str], *, check: bool, env: dict[str, str]) -> None:
                self.assertTrue(check)
                self.assertEqual(env["SKBUILD_WHEEL_CMAKE"], "false")
                output = Path(command[command.index("--outdir") + 1])
                path = output / "acme_robotics-1.2.3-cp312-abi3-any.whl"
                _write_test_wheel(
                    path,
                    "acme_robotics",
                    "1.2.3",
                    "acme.robotics",
                    modules=("acme.robotics",),
                )
                stage_share = Path(env["SKBUILD_WHEEL_FORCE_INCLUDE"].split(";")[1].split("=")[0])
                license_path = "share/licenses/acme_robotics/LICENSE"
                license_bytes = (stage_share.parent / license_path).read_bytes()
                canonical = Path(__file__).resolve().parents[4] / "LICENSE"
                self.assertEqual(license_bytes, canonical.read_text(encoding="utf-8").encode("utf-8"))
                with zipfile.ZipFile(path, "a") as archive:
                    archive.writestr(f"acme_robotics-1.2.3.data/data/{license_path}", license_bytes)
                notice_path = "share/licenses/acme_robotics/THIRD-PARTY.txt"
                consolidated = (stage_share.parent / notice_path).read_bytes()
                self.assertIn(b"acme dependency license\n", consolidated)
                self.assertNotIn(license_path.encode(), consolidated)
                with zipfile.ZipFile(path, "a") as archive:
                    archive.writestr(f"acme_robotics-1.2.3.data/data/{notice_path}", consolidated)

            with (
                mock.patch.object(_WHEEL, "_run_install", side_effect=install_component),
                mock.patch.object(_WHEEL.subprocess, "run", side_effect=build_wheel),
            ):
                wheel = _WHEEL._assemble_group(arguments, "acme_robotics", project_directory)

            self.assertEqual(wheel, output_directory / "acme_robotics-1.2.3-cp312-abi3-any.whl")
            self.assertTrue(wheel.is_file())
            self.assertEqual(list((repo_root / "_build" / "isaacsim-libraries-wheel-stage").iterdir()), [])

    def test_assemble_group_removes_temporary_stage_after_failure(self) -> None:
        """Test assemble group removes temporary stage after failure."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repo_root = Path(temporary_directory)
            project_directory = repo_root / "source" / "libraries" / "acme" / "robotics"
            _write_pyproject(project_directory / "pyproject.toml", "acme-robotics")
            arguments = _WHEEL._WheelArguments(
                repo_root,
                repo_root / "build",
                repo_root / "dist",
                "release",
                (),
                "cmake",
                repo_root / "wheel-build",
            )

            with (
                mock.patch.object(_WHEEL, "_run_install", side_effect=RuntimeError("install failed")),
                self.assertRaisesRegex(RuntimeError, "install failed"),
            ):
                _WHEEL._assemble_group(arguments, "acme_robotics", project_directory)

            self.assertEqual(list((repo_root / "_build" / "isaacsim-libraries-wheel-stage").iterdir()), [])


if __name__ == "__main__":
    unittest.main()
