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

"""Test clean wheelhouse installation and metrics."""

from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest import mock


def _load_validator_module() -> ModuleType:
    """Load the wheelhouse validation tool.

    Returns:
        Loaded validation module.
    """
    path = Path(__file__).parents[1] / "validate_wheelhouse.py"
    spec = importlib.util.spec_from_file_location("isaacsim_validate_wheelhouse_test_tool", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load wheelhouse validator: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


_VALIDATOR = _load_validator_module()


def _write_test_wheel(path: Path, requirements: tuple[str, ...] = (), extras: tuple[str, ...] = ()) -> None:
    """Write an installable wheel with a source-library package manifest.

    Args:
        path: Wheel output path.
        requirements: Distribution requirements to encode in wheel metadata.
        extras: Optional features declared by the wheel.
    """
    manifest = {
        "name": "acme-demo",
        "version": "1.0",
        "python_imports": ["acme_demo"],
    }
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as wheel:
        wheel.writestr("acme_demo/__init__.py", "VALUE = 1\n")
        wheel.writestr(
            "acme_demo-1.0.data/data/share/isaacsim/packages/acme_demo/package.json",
            json.dumps(manifest),
        )
        wheel.writestr(
            "acme_demo-1.0.dist-info/METADATA",
            "Metadata-Version: 2.2\nName: acme-demo\nVersion: 1.0\n"
            + "".join(f"Provides-Extra: {extra}\n" for extra in extras)
            + "".join(f"Requires-Dist: {requirement}\n" for requirement in requirements),
        )
        wheel.writestr(
            "acme_demo-1.0.dist-info/WHEEL",
            "Wheel-Version: 1.0\nGenerator: test\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
        )
        wheel.writestr("acme_demo-1.0.dist-info/RECORD", "")


def _write_dependency_wheel(path: Path) -> None:
    """Write a dependency wheel without a source-library package manifest.

    Args:
        path: Wheel output path.
    """
    version = path.name.split("-")[1]
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as wheel:
        wheel.writestr("acme_dependency/__init__.py", "PAYLOAD = b'x' * 4096\n")
        wheel.writestr(
            f"acme_dependency-{version}.dist-info/METADATA",
            f"Metadata-Version: 2.2\nName: acme-dependency\nVersion: {version}\n",
        )
        wheel.writestr(
            f"acme_dependency-{version}.dist-info/WHEEL",
            "Wheel-Version: 1.0\nGenerator: test\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
        )
        wheel.writestr(f"acme_dependency-{version}.dist-info/RECORD", "")


class DependencyPathTests(unittest.TestCase):
    """Test native dependencies installed through wheel .pth files."""

    def test_import_processes_installed_pth_files(self) -> None:
        """A clean wheel import must resolve the cmeel-style nested package layout."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            site_packages = Path(temporary_directory)
            nested = site_packages / "cmeel.prefix/lib/python3.12/site-packages"
            nested.mkdir(parents=True)
            (nested / "acme_pink_native.py").write_text("VALUE = 42\n")
            (site_packages / "cmeel.pth").write_text("cmeel.prefix/lib/python3.12/site-packages\n")
            (site_packages / "acme_pink.py").write_text("from acme_pink_native import VALUE\nassert VALUE == 42\n")
            result = subprocess.run(
                [sys.executable, "-I", "-c", _VALIDATOR._IMPORT_MODULE_CODE, str(site_packages), "acme_pink"],
                capture_output=True,
                text=True,
                timeout=30,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class ValidateWheelhouseTests(unittest.TestCase):
    """Clean wheelhouse validation tests."""

    def setUp(self) -> None:
        environment = mock.patch.dict(
            os.environ,
            {
                "PIP_INDEX_URL": "https://pypi.org/simple",
                "PIP_EXTRA_INDEX_URL": "https://internal.invalid/simple",
                "PIP_NO_INDEX": "1",
            },
        )
        environment.start()
        self.addCleanup(environment.stop)

    def test_provenance_requires_local_source_and_current_bytes(self) -> None:
        """Reject substitutions and stale reports even if the version matches."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            wheel = root / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel)
            report = root / "report.json"
            args = (report, [wheel], [wheel], root)
            with self.assertRaisesRegex(RuntimeError, "Missing pip"):
                _VALIDATOR._validate_provenance(*args)
            report.write_text('{"install":[]}')
            with self.assertRaisesRegex(RuntimeError, "Missing wheel provenance"):
                _VALIDATOR._validate_provenance(*args)
            digest = hashlib.sha256(wheel.read_bytes()).hexdigest()
            for url, value, error in (
                ("https://example.invalid/" + wheel.name, digest, "wheelhouse URL"),
                ((root / "other" / wheel.name).as_uri(), digest, "wheelhouse URL"),
                (wheel.as_uri(), None, "SHA-256"),
                (wheel.as_uri(), digest, "SHA-256"),
            ):
                with self.subTest(url=url, value=value):
                    info = {"url": url, "archive_info": {"hashes": {"sha256": value}}}
                    entry = {"metadata": {"name": "Acme_Demo"}, "download_info": info}
                    report.write_text(json.dumps({"install": [entry]}))
                    if url == wheel.as_uri() and value == digest:
                        _VALIDATOR._validate_provenance(*args)
                        wheel.write_bytes(b"same name and version, new build")
                    with self.assertRaisesRegex(RuntimeError, error):
                        _VALIDATOR._validate_provenance(*args)

    def test_transitive_isaacsim_provenance(self) -> None:
        """A valid root must not mask an Isaac Sim dependency supplied by an index."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            wheel = root / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel)
            metadata = root / "isaacsim_part-1.0.dist-info"
            metadata.mkdir()
            (metadata / "METADATA").write_text("Name: isaacsim-part\nVersion: 1.0\n")
            dependency = root / "isaacsim_part-1.0-py3-none-any.whl"
            dependency.write_bytes(b"expected local dependency")
            info = {
                "url": wheel.as_uri(),
                "archive_info": {"hashes": {"sha256": hashlib.sha256(wheel.read_bytes()).hexdigest()}},
            }
            entry = {"metadata": {"name": "acme-demo"}, "download_info": info}
            alternate = root / "acme_demo-1.0-2-py3-none-any.whl"
            alternate.write_bytes(wheel.read_bytes())
            report = root / "report.json"
            report.write_text(json.dumps({"install": [entry]}))
            with self.assertRaisesRegex(RuntimeError, "wheelhouse URL for acme-demo"):
                _VALIDATOR._validate_provenance(report, [wheel, alternate], [alternate], root)
            other = {
                "metadata": {"name": "isaacsim-part"},
                "download_info": {"url": "https://example.invalid/" + dependency.name},
            }
            report.write_text(json.dumps({"install": [entry, other]}))
            for available in ([wheel], [wheel, dependency]):
                with self.assertRaisesRegex(RuntimeError, "wheelhouse URL for isaacsim-part"):
                    _VALIDATOR._validate_provenance(report, available, [wheel], root)

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux loader paths")
    def test_loader_excludes_linked_sdk_and_mixed_separators(self) -> None:
        """A checkout link to a dependency cache must not supply native libraries."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sdk = root / "sdk"
            sdk.mkdir()
            (sdk / "linked").symlink_to(root / "cached", target_is_directory=True)
            paths = f"{sdk}/linked/lib:/drivers;{sdk}/lib"
            with mock.patch.dict(os.environ, {"CMAKE_PREFIX_PATH": str(sdk), "LD_LIBRARY_PATH": paths}):
                self.assertEqual(_VALIDATOR._import_environment()["LD_LIBRARY_PATH"], "/drivers")

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux loader paths")
    def test_preload_keeps_coverage_and_drivers_only_outside_sdk(self) -> None:
        """Filter SDK and checkout preloads while preserving the coverage exit helper."""
        checkout = Path(_VALIDATOR.__file__).resolve().parents[3]
        tools = checkout / "_build/library-coverage-tools"
        helper = tools / "libisaacsim-gcov-exit.so"
        preload = f"{helper}:/sdk/lib/dependency.so /drivers/probe.so:{tools}/other.so:libdriver.so"
        values = {"CMAKE_PREFIX_PATH": "/sdk", "ISAACSIM_PYTHON_COVERAGE_DIR": str(tools), "LD_PRELOAD": preload}
        with mock.patch.dict(os.environ, values):
            env = _VALIDATOR._import_environment()
        self.assertEqual(env["LD_PRELOAD"], f"{helper}:/drivers/probe.so:libdriver.so")

    def test_import_rejects_external_pth_and_symlink(self) -> None:
        """An installed path hook or symlink must not supply a missing module from the checkout."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            target = root / "target"
            target.mkdir()
            source = root / "shadow.py"
            source.write_text("VALUE = 1")
            hook = target / "shadow.pth"
            hook.write_text(str(root))
            for error in ("external path", "did not load"):
                if error == "did not load":
                    hook.unlink()
                    try:
                        (target / source.name).symlink_to(source)
                    except OSError:
                        self.skipTest("Creating symlinks requires privileges")
                result = subprocess.run(
                    [sys.executable, "-I", "-S", "-c", _VALIDATOR._IMPORT_MODULE_CODE, str(target), "shadow"],
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(error, result.stderr)

    def test_import_environment_retains_drivers(self) -> None:
        """Strip checkout and SDK paths while preserving unrelated driver directories."""
        checkout = Path(_VALIDATOR.__file__).resolve().parents[3]
        paths = os.pathsep.join([str(checkout / "_build/lib"), "/sdk/lib", "/drivers"])
        with mock.patch.dict(os.environ, {"CMAKE_PREFIX_PATH": "/sdk", "LD_LIBRARY_PATH": paths, "PYTHONPATH": "."}):
            env = _VALIDATOR._import_environment()
        self.assertEqual(env["LD_LIBRARY_PATH"], "/drivers")
        self.assertNotIn("PYTHONPATH", env)
        self.assertNotIn("CMAKE_PREFIX_PATH", env)

    def test_install_uses_required_dependency_sources(self) -> None:
        """Use pip indexes from the caller without overriding them."""
        wheel_directory = Path("/tmp/wheels")
        install_directory = Path("/tmp/install")
        cache_directory = Path("/tmp/cache")

        with (
            mock.patch.object(_VALIDATOR.subprocess, "run") as run,
            mock.patch.object(_VALIDATOR.time, "perf_counter", side_effect=(1.0, 2.0)),
        ):
            duration = _VALIDATOR._install_wheels(
                wheel_directory,
                install_directory,
                [wheel_directory / "acme_demo-1.0-py3-none-any.whl"],
                cache_directory,
            )

        self.assertEqual(duration, 1.0)
        command = run.call_args.args[0]
        self.assertNotIn("--index-url", command)
        self.assertNotIn("--extra-index-url", command)
        self.assertEqual(run.call_args.kwargs["env"]["PIP_INDEX_URL"], "https://pypi.org/simple")
        self.assertEqual(run.call_args.kwargs["env"]["PIP_EXTRA_INDEX_URL"], "https://internal.invalid/simple")
        self.assertEqual(command.count("--find-links"), 1)

    def test_selected_extras_install_only_their_dependency_closure(self) -> None:
        """Resolve real local wheels with each extra and their union in clean targets."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            wheel = root / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel, ('acme-dependency==1.0; extra == "full-rtx"',), ("lite-gl", "full-rtx"))
            _write_dependency_wheel(root / "acme_dependency-1.0-py3-none-any.whl")
            for extra, expected_count in (("lite-gl", 1), ("full-rtx", 2), ("full-rtx,lite-gl", 2)):
                with self.subTest(extra=extra):
                    metrics_path = root / f"{extra}.json"
                    arguments = [
                        "validate_wheelhouse.py",
                        str(root),
                        "--metrics-output",
                        str(metrics_path),
                        "--requirement",
                        f"acme-demo[{extra}]",
                    ]
                    if extra == "lite-gl":
                        arguments.extend(("--forbid-distribution", "acme-dependency"))
                    with (
                        mock.patch.object(sys, "argv", arguments),
                        mock.patch.object(_VALIDATOR, "_validate_example_requirements") as validate_examples,
                        mock.patch.object(_VALIDATOR, "_measure_wheel_dependency_closures") as measure_closures,
                    ):
                        self.assertEqual(_VALIDATOR._main(), 0)
                    metrics = json.loads(metrics_path.read_text())
                    self.assertEqual(metrics["installed_distribution_count"], expected_count)
                    self.assertEqual(metrics["wheel_count"], 1)
                    validate_examples.assert_not_called()
                    measure_closures.assert_not_called()

    def test_select_roots_rejects_unknown_extras_and_unavailable_wheels(self) -> None:
        """Reject invalid profiles before invoking pip, which otherwise only warns for unknown extras."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel = Path(temporary_directory) / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel, extras=("lite-gl", "full-rtx"))
            for selector in ("acme-demo[typo]", "absent", "acme-demo==1.0", "acme-demo; sys_platform == 'linux'"):
                with self.subTest(selector=selector), self.assertRaises(RuntimeError):
                    _VALIDATOR._select_wheel_requirements([wheel], [selector])
            selected, requirements = _VALIDATOR._select_wheel_requirements(
                [wheel], ["acme-demo[lite-gl]", "acme-demo[full-rtx]"]
            )
            self.assertEqual(selected, [wheel])
            # Windows temporary directories may use short paths that resolve to their full names.
            self.assertEqual(requirements, [f"acme-demo[full-rtx,lite-gl] @ {wheel.resolve().as_uri()}"])

    def test_forbidden_distribution_is_rejected(self) -> None:
        """Fail when an unwanted package arrives through resolution."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            metadata = root / "acme_dependency-1.0.dist-info"
            metadata.mkdir()
            (metadata / "METADATA").write_text("Name: acme-dependency\nVersion: 1.0\n")
            with self.assertRaisesRegex(RuntimeError, "Forbidden distributions installed: acme-dependency"):
                _VALIDATOR._validate_absent_distributions(root, ["acme_dependency"])

    def test_forbidden_names_must_occur_in_wheel_metadata(self) -> None:
        """Reject typos while accepting absent optional dependencies and normalized names."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            wheel = Path(temporary_directory) / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel, ('ovrtx==1.0; extra == "full-rtx"',), extras=("full-rtx",))
            _VALIDATOR._validate_forbidden_names([wheel], ["OVRTX", "acme_demo"])
            with self.assertRaisesRegex(RuntimeError, "Unknown forbidden distributions: ovrtxx"):
                _VALIDATOR._validate_forbidden_names([wheel], ["ovrtxx"])
            for invalid in ("", "ovrtx[all]", "ovrtx==1.0", "-ovrtx"):
                with self.subTest(name=invalid), self.assertRaisesRegex(RuntimeError, "Invalid forbidden"):
                    _VALIDATOR._validate_forbidden_names([wheel], [invalid])

            arguments = [
                "validate_wheelhouse.py",
                str(wheel.parent),
                "--requirement",
                "acme-demo",
                "--forbid-distribution",
                "ovrtxx",
                "--metrics-output",
                str(wheel.parent / "metrics.json"),
            ]
            with (
                mock.patch.object(sys, "argv", arguments),
                mock.patch.object(_VALIDATOR, "_download_wheel_dependencies", return_value=0),
                mock.patch.object(_VALIDATOR, "_install_wheels") as install,
                self.assertRaisesRegex(RuntimeError, "Unknown forbidden distributions: ovrtxx"),
            ):
                _VALIDATOR._main()
            install.assert_not_called()
            self.assertFalse((wheel.parent / "metrics.json").exists())

    def test_import_probe_cannot_use_validator_site_packages(self) -> None:
        """Do not let packages installed beside the validator conceal missing wheel dependencies."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "acme_demo.py").write_text("import packaging\n")
            metadata = root / "acme_demo-1.0.dist-info"
            metadata.mkdir()
            (metadata / "METADATA").write_text("Name: acme-demo\nVersion: 1.0\n")
            with self.assertRaises(subprocess.CalledProcessError):
                _VALIDATOR._validate_imports(
                    root, [{"name": "acme-demo", "version": "1.0", "python_imports": ["acme_demo"]}]
                )

    def test_download_uses_required_dependency_sources(self) -> None:
        """Pass configured pip indexes through to wheel downloads."""
        wheel_directory = Path("/tmp/wheels")
        download_directory = Path("/tmp/downloads")
        cache_directory = Path("/tmp/cache")

        with (
            mock.patch.object(_VALIDATOR.subprocess, "run") as run,
            mock.patch.object(_VALIDATOR.time, "perf_counter", side_effect=(1.0, 3.0)),
            mock.patch.object(Path, "mkdir"),
        ):
            duration = _VALIDATOR._download_wheel_dependencies(
                wheel_directory,
                download_directory,
                cache_directory,
                requirements=[str(wheel_directory / "acme_demo-1.0-py3-none-any.whl")],
            )

        self.assertEqual(duration, 2.0)
        command = run.call_args.args[0]
        self.assertIn("download", command)
        self.assertNotIn("--index-url", command)
        self.assertNotIn("--extra-index-url", command)
        self.assertEqual(run.call_args.kwargs["env"]["PIP_INDEX_URL"], "https://pypi.org/simple")
        self.assertEqual(run.call_args.kwargs["env"]["PIP_EXTRA_INDEX_URL"], "https://internal.invalid/simple")
        self.assertEqual(command.count("--find-links"), 1)
        self.assertIn(str(download_directory), command)

    def test_validate_imports_uses_fresh_processes(self) -> None:
        """Import each module in a distinct child process."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            install_directory = Path(temporary_directory) / "site-packages"
            install_directory.mkdir()
            marker_path = Path(temporary_directory) / "imports.txt"
            module_source = (
                "import os\n"
                "from pathlib import Path\n"
                'with Path(os.environ["ISAACSIM_IMPORT_MARKER"]).open("a", encoding="utf-8") as stream:\n'
                '    stream.write(f"{os.getpid()}\\n")\n'
            )
            (install_directory / "acme_first.py").write_text(module_source, encoding="utf-8")
            (install_directory / "acme_second.py").write_text(module_source, encoding="utf-8")
            metadata_directory = install_directory / "acme_demo-1.0.dist-info"
            metadata_directory.mkdir()
            (metadata_directory / "METADATA").write_text(
                "Metadata-Version: 2.2\nName: acme-demo\nVersion: 1.0\n",
                encoding="utf-8",
            )
            manifests = [
                {
                    "name": "acme-demo",
                    "version": "1.0",
                    "python_imports": ["acme_first", "acme_second"],
                }
            ]

            with mock.patch.dict(os.environ, {"ISAACSIM_IMPORT_MARKER": str(marker_path)}):
                import_count = _VALIDATOR._validate_imports(install_directory, manifests)

            process_ids = marker_path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(import_count, 2)
            self.assertEqual(len(set(process_ids)), 2)
            self.assertNotIn(str(os.getpid()), process_ids)

    def test_coverage_companion_still_installs_and_imports_wheels(self) -> None:
        """Keep clean installation/import checks without repeating size benchmarks."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            wheel_directory = root / "wheels"
            wheel_directory.mkdir()
            _write_test_wheel(wheel_directory / "acme_demo-1.0-py3-none-any.whl")
            metrics_path = root / "metrics.json"
            with (
                mock.patch.object(
                    sys, "argv", ["validate_wheelhouse.py", str(wheel_directory), "--metrics-output", str(metrics_path)]
                ),
                mock.patch.dict(os.environ, {"ISAACSIM_COVERAGE_WHEEL_SMOKE": "1"}),
                mock.patch.object(_VALIDATOR, "_measure_wheel_dependency_closures") as measure_closures,
                mock.patch.object(_VALIDATOR, "_validate_example_requirements") as validate_examples,
            ):
                self.assertEqual(_VALIDATOR._main(), 0)
            measure_closures.assert_not_called()
            validate_examples.assert_not_called()
            metrics = json.loads(metrics_path.read_text())
            self.assertEqual(metrics["import_count"], 1)
            self.assertEqual(metrics["package_count"], 1)
            self.assertEqual(metrics["wheels"], [])

    def test_validate_imports_rejects_dependencies_only_on_pythonpath(self) -> None:
        """Reject missing wheel dependencies even when the build environment supplies them."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            install_directory = root / "installed"
            install_directory.mkdir()
            ambient_directory = root / "build-dependencies"
            ambient_directory.mkdir()
            (ambient_directory / "acme_missing_dependency.py").write_text("VALUE = 1\n", encoding="utf-8")
            (install_directory / "acme_demo.py").write_text("import acme_missing_dependency\n", encoding="utf-8")
            metadata_directory = install_directory / "acme_demo-1.0.dist-info"
            metadata_directory.mkdir()
            (metadata_directory / "METADATA").write_text(
                "Metadata-Version: 2.2\nName: acme-demo\nVersion: 1.0\n", encoding="utf-8"
            )
            manifests = [{"name": "acme-demo", "version": "1.0", "python_imports": ["acme_demo"]}]

            with mock.patch.dict(os.environ, {"PYTHONPATH": str(ambient_directory)}):
                with self.assertRaises(subprocess.CalledProcessError):
                    _VALIDATOR._validate_imports(install_directory, manifests)

                (ambient_directory / "acme_missing_dependency.py").replace(
                    install_directory / "acme_missing_dependency.py"
                )
                self.assertEqual(_VALIDATOR._validate_imports(install_directory, manifests), 1)

    def test_main_installs_imports_and_writes_metrics(self) -> None:
        """Install a wheel, import its module, and record the footprint."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            wheel_directory = root / "wheels"
            wheel_directory.mkdir()
            _write_test_wheel(wheel_directory / "acme_demo-1.0-py3-none-any.whl")
            metrics_path = root / "metrics.json"

            with (
                mock.patch.object(
                    sys,
                    "argv",
                    [
                        "validate_wheelhouse.py",
                        str(wheel_directory),
                        "--metrics-output",
                        str(metrics_path),
                    ],
                ),
                mock.patch.object(_VALIDATOR, "_validate_example_requirements") as validate_examples,
            ):
                status = _VALIDATOR._main()

            self.assertEqual(status, 0)
            validate_examples.assert_called_once()
            metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
            self.assertEqual(metrics["schema_version"], 4)
            self.assertEqual(metrics["wheel_count"], 1)
            self.assertEqual(metrics["package_count"], 1)
            self.assertEqual(metrics["import_count"], 1)
            self.assertGreater(metrics["install_duration_seconds"], 0)
            self.assertGreater(metrics["installed_size_bytes"], 0)
            self.assertEqual(metrics["installed_distribution_count"], 1)
            self.assertEqual(metrics["downloaded_dependency_distributions"], [])
            self.assertEqual(metrics["dependency_distributions"], [])
            self.assertEqual(len(metrics["wheels"]), 1)
            wheel_metrics = metrics["wheels"][0]
            self.assertEqual(wheel_metrics["filename"], "acme_demo-1.0-py3-none-any.whl")
            self.assertGreater(wheel_metrics["installed_size_bytes"], 0)
            self.assertGreaterEqual(
                wheel_metrics["dependency_install_size_bytes"], wheel_metrics["installed_size_bytes"]
            )
            self.assertEqual(wheel_metrics["dependency_distribution_count"], 1)

    def test_manifest_loads_from_cli_directory(self) -> None:
        """Read the CLI dependencies through the examples runner package."""
        source = Path(_VALIDATOR.__file__).resolve().parents[2]
        manifest = _VALIDATOR._load_manifest(source / "cli")
        self.assertIn("dependencies", manifest._read_toml(source / "cli/pyproject.toml")["project"])

    def test_example_resolution_rejects_conflicting_transitive_dependency(self) -> None:
        """Reject an example pin incompatible with a built wheel's dependency."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            wheel = root / "acme_demo-1.0-py3-none-any.whl"
            _write_test_wheel(wheel, ("acme-dependency==2.0",))
            _write_dependency_wheel(root / "acme_dependency-2.0-py3-none-any.whl")
            _write_dependency_wheel(root / "acme_dependency-1.0-py3-none-any.whl")
            manifest = SimpleNamespace(
                _load_collection=lambda _: ((), ()),
                _collect_python_packages=lambda _: [SimpleNamespace(specifier="acme-dependency==1.0")],
                _read_toml=lambda _: {"project": {"dependencies": []}},
            )
            with (
                mock.patch.object(_VALIDATOR, "_load_manifest", return_value=manifest),
                mock.patch.dict(os.environ, {"PIP_NO_INDEX": "1"}),
            ):
                _VALIDATOR._validate_example_requirements([], root, root / "cache")
                with self.assertRaises(subprocess.CalledProcessError):
                    _VALIDATOR._validate_example_requirements([wheel], root, root / "cache")

    def test_dependency_closure_includes_resolved_distribution(self) -> None:
        """Measure dependency files and distributions for each root wheel."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            wheel_directory = root / "wheels"
            wheel_directory.mkdir()
            root_wheel = wheel_directory / "acme_demo-1.0-py3-none-any.whl"
            dependency_wheel = wheel_directory / "acme_dependency-2.0-py3-none-any.whl"
            _write_test_wheel(root_wheel, ("acme-dependency==2.0",))
            _write_dependency_wheel(dependency_wheel)

            rows = _VALIDATOR._measure_wheel_dependency_closures(
                wheel_directory, [root_wheel], root / "cache", use_indexes=False
            )

            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["dependency_distribution_count"], 2)
            self.assertGreater(rows[0]["dependency_install_size_bytes"], rows[0]["installed_size_bytes"])

            install_directory = root / "installed"
            _VALIDATOR._install_wheels(
                wheel_directory,
                install_directory,
                [root_wheel],
                root / "dependency-cache",
                use_indexes=False,
            )
            dependency_rows = _VALIDATOR._measure_installed_distributions(install_directory, {"acme-demo"})

            download_directory = root / "downloaded"
            _VALIDATOR._download_wheel_dependencies(
                wheel_directory,
                download_directory,
                root / "download-cache",
                requirements=[str(root_wheel)],
                use_indexes=False,
            )
            downloaded_rows = _VALIDATOR._measure_downloaded_distributions(download_directory, {"acme-demo"})

            self.assertEqual([row["name"] for row in dependency_rows], ["acme-dependency"])
            self.assertEqual(dependency_rows[0]["version"], "2.0")
            self.assertGreater(dependency_rows[0]["installed_size_bytes"], 0)
            self.assertEqual([row["name"] for row in downloaded_rows], ["acme-dependency"])
            self.assertEqual(downloaded_rows[0]["version"], "2.0")
            self.assertEqual(downloaded_rows[0]["filename"], dependency_wheel.name)
            self.assertEqual(downloaded_rows[0]["archive_size_bytes"], dependency_wheel.stat().st_size)


if __name__ == "__main__":
    unittest.main()
