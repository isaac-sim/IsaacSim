# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the Pixi bootstrap scripts and the locked library build launcher."""

from __future__ import annotations

import hashlib
import json
import os
import platform
import runpy
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

TOOLS_DIRECTORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_DIRECTORY))

import pixi_run  # noqa: E402


@unittest.skipIf(os.name == "nt" or shutil.which("curl") is None, "POSIX bootstrap script with curl")
class PixiShellBootstrapTests(unittest.TestCase):
    """Verify tools/pixi.sh downloads, verifies, and runs the pinned release."""

    def setUp(self) -> None:
        """Create a checkout whose pinned release is a local file."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        (self.root / "tools").mkdir()
        self.script = self.root / "tools" / "pixi.sh"
        shutil.copy2(TOOLS_DIRECTORY / "pixi.sh", self.script)
        self.release = self.root / "release"
        # The fake release prints its arguments and selected environment variables.
        self.release.write_text('#!/bin/sh\necho "$* PIXI_NO_CONFIG=$PIXI_NO_CONFIG CC=${CC:-unset}"\n')

    def tearDown(self) -> None:
        """Remove the checkout."""
        self.temporary_directory.cleanup()

    def _pin(self, digest: str) -> None:
        """Pin the fake release for the host platform."""
        machine = "aarch64" if platform.machine().lower() in {"aarch64", "arm64"} else "x86_64"
        document = {
            "version": "0.0.1",
            "platforms": {f"linux-{machine}": {"url": self.release.as_uri(), "sha256": digest}},
        }
        metadata = self.root / "source" / "cli" / "core" / "pixi-bootstrap.json"
        metadata.parent.mkdir(parents=True)
        metadata.write_text(json.dumps(document, indent=2), encoding="utf-8")

    def _run(self, *arguments: str) -> subprocess.CompletedProcess[str]:
        """Run the bootstrap script with a caller compiler variable."""
        environment = {**os.environ, "CC": "caller-gcc"}
        return subprocess.run(
            [str(self.script), *arguments], capture_output=True, text=True, env=environment, check=False
        )

    def test_downloads_verifies_and_runs_with_repository_manifest(self) -> None:
        """Run the verified release with this manifest and without caller toolchain variables."""
        self._pin(hashlib.sha256(self.release.read_bytes()).hexdigest())
        result = self._run("run", "-e", "test", "--", "python")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            result.stdout.strip(),
            f"run --manifest-path {self.root / 'pixi.toml'} -e test -- python PIXI_NO_CONFIG=1 CC=unset",
        )
        path = self._run("--path")
        self.assertEqual(path.returncode, 0, path.stderr)
        self.assertTrue(Path(path.stdout.strip()).is_file())
        self.assertNotIn("Downloading", path.stderr)

    def test_preserves_verified_executable_installed_during_download(self) -> None:
        """Keep the inode another bootstrap installed while this one was downloading."""
        self._pin(hashlib.sha256(self.release.read_bytes()).hexdigest())
        downloader = self.root / "curl"
        downloader.write_text(
            "#!/bin/sh\n"
            "set -eu\n"
            'while [ "$1" != --output ]; do shift; done\n'
            'cp "$RELEASE" "$2"\n'
            'ln "$RELEASE" "${2%/*}/pixi"\n'
        )
        downloader.chmod(0o700)
        with mock.patch.dict(os.environ, PATH=f"{self.root}:{os.environ['PATH']}", RELEASE=str(self.release)):
            result = self._run("--path")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(self.release.samefile(result.stdout.strip()))

    def test_repairs_execute_bit_of_verified_cache(self) -> None:
        """Run a preseeded cache entry that has the pinned digest but no execute bit."""
        self._pin(hashlib.sha256(self.release.read_bytes()).hexdigest())
        cached = Path(self._run("--path").stdout.strip())
        cached.chmod(0o600)
        result = self._run("run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("Downloading", result.stderr)

    def test_rejects_digest_mismatch_without_installing(self) -> None:
        """Never install or run a release whose digest differs from the pin."""
        self._pin("0" * 64)
        result = self._run("--path")
        self.assertEqual(result.returncode, 1)
        self.assertIn("does not match its pinned SHA-256", result.stderr)
        self.assertEqual([path for path in (self.root / "_build").rglob("*") if path.is_file()], [])


class CliEntryTests(unittest.TestCase):
    """Verify the CLI entry that the Windows completion adapter starts with a captured interpreter."""

    def test_forwards_literal_arguments_after_separator(self) -> None:
        """Hand the exact argument array after ``cli --`` to the CLI, including empty and option-like tokens."""
        for arguments in (
            ["run", "", "two words", "--", "-h", "--help", "--source-root", "x"],
            ["--", "x"],
            ["-h"],
            [],
        ):
            with (
                self.subTest(arguments=arguments),
                mock.patch.object(sys, "argv", ["pixi_run.py", "cli", "--", *arguments]),
                mock.patch.object(pixi_run, "_run_cli", return_value=0) as run_cli,
            ):
                self.assertEqual(pixi_run._main(), 0)
                run_cli.assert_called_once_with(arguments)

    def test_runs_locked_runner_in_caller_directory(self) -> None:
        """Run the checkout CLI under examples-runner where the caller started it."""
        root = pixi_run._repository_root()
        with (
            mock.patch.object(pixi_run, "ensure_pixi", return_value=Path("/cache/pixi")),
            mock.patch.object(pixi_run, "_run_foreground", return_value=5) as run,
        ):
            self.assertEqual(pixi_run._run_cli(["list", "a&b"]), 5)
        self.assertEqual(
            run.call_args.args[0],
            [
                str(Path("/cache/pixi")),
                "run",
                "--manifest-path",
                str(root / "pixi.toml"),
                "--locked",
                "--environment",
                "examples-runner",
                "--",
                "python",
                "-B",
                str(root / "source" / "cli" / "_run.py"),
                "list",
                "a&b",
            ],
        )
        self.assertEqual(run.call_args.kwargs["cwd"], Path.cwd())


class EnsurePixiTests(unittest.TestCase):
    """Verify how the library launcher finds the pinned Pixi executable."""

    def test_reuses_pixi_that_runs_this_checkout(self) -> None:
        """Use PIXI_EXE inside pixi run for the same manifest."""
        root = pixi_run._repository_root()
        environment = {"PIXI_EXE": "/cache/pixi", "PIXI_PROJECT_ROOT": str(root)}
        with mock.patch.dict(os.environ, environment), mock.patch.object(pixi_run.subprocess, "run") as run:
            self.assertEqual(pixi_run.ensure_pixi(), Path("/cache/pixi"))
        run.assert_not_called()

    def test_bootstraps_pixi_for_another_checkout(self) -> None:
        """Ask the other checkout's bootstrap script for its pinned executable."""
        other = Path(tempfile.gettempdir()) / "other-checkout"
        script = other / "tools" / ("pixi.bat" if os.name == "nt" else "pixi.sh")
        result = subprocess.CompletedProcess([], 0, stdout="Downloading\n/other/pixi\n", stderr="")
        with (
            mock.patch.dict(os.environ, {"PIXI_EXE": "/cache/pixi", "PIXI_PROJECT_ROOT": "/elsewhere"}),
            mock.patch.object(pixi_run.subprocess, "run", return_value=result) as run,
        ):
            self.assertEqual(pixi_run.ensure_pixi(repository_root=other), Path("/other/pixi"))
        self.assertEqual(run.call_args.args[0], [str(script.resolve()), "--path"])

    def test_reports_bootstrap_failure(self) -> None:
        """Report the bootstrap script error instead of running an unverified executable."""
        result = subprocess.CompletedProcess([], 1, stdout="", stderr="digest mismatch\n")
        with (
            mock.patch.dict(os.environ, {}, clear=True),
            mock.patch.object(pixi_run.subprocess, "run", return_value=result),
            self.assertRaisesRegex(pixi_run.PixiBootstrapError, "digest mismatch"),
        ):
            pixi_run.ensure_pixi()


class PixiBootstrapTestCase(unittest.TestCase):
    """Tests for the controlled Pixi invocation."""

    def setUp(self) -> None:
        """Create an isolated repository layout."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.repository_root = Path(self.temporary_directory.name)

    def tearDown(self) -> None:
        """Remove the isolated repository layout."""
        self.temporary_directory.cleanup()

    def test_run_pixi_uses_locked_manifest_and_disables_user_config(self) -> None:
        """Verify the exact Pixi invocation and controlled environment."""
        executable = self.repository_root / "pixi"
        with mock.patch.object(pixi_run, "_run_foreground", return_value=0) as mocked_run:
            status = pixi_run._run_pixi(
                executable,
                ["run", "--locked", "--environment", "test", "--", "python", "-V"],
                repository_root=self.repository_root,
            )
        self.assertEqual(status, 0)
        invocation = mocked_run.call_args
        self.assertEqual(
            invocation.args[0],
            [
                str(executable),
                "run",
                "--manifest-path",
                str(self.repository_root / "pixi.toml"),
                "--locked",
                "--environment",
                "test",
                "--",
                "python",
                "-V",
            ],
        )
        self.assertEqual(invocation.kwargs["env"]["PIXI_NO_CONFIG"], "1")
        self.assertEqual(invocation.kwargs["env"]["PIXI_TLS_ROOT_CERTS"], "webpki")
        self.assertEqual(invocation.kwargs["env"]["PYTHONDONTWRITEBYTECODE"], "1")
        self.assertNotIn("PYTHONHOME", invocation.kwargs["env"])
        self.assertNotIn("PYTHONPATH", invocation.kwargs["env"])

    def test_windows_failure_diagnostics_preserve_exit_and_environment(self) -> None:
        """Record dependency setup before failure and inspect activation files without retrying."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            environment = {"PATH": "C:\\tools"}
            with (
                mock.patch.object(pixi_run.os, "name", "nt"),
                mock.patch.object(pixi_run, "_run_foreground", return_value=255) as run,
                mock.patch.object(pixi_run, "log_windows_diagnostics") as diagnostics,
                mock.patch.object(pixi_run, "log_dependency_activation") as activation,
            ):
                result = pixi_run._run_pixi(
                    root / "pixi.exe", ["install"], repository_root=root, environment=environment
                )
            self.assertEqual(result, 255)
            run.assert_called_once()
            self.assertIs(run.call_args.kwargs["env"], environment)
            self.assertEqual(
                [call.args[1] for call in diagnostics.call_args_list], ["pixi-install-before", "pixi-failed"]
            )
            self.assertTrue(diagnostics.call_args.kwargs["force"])
            activation.assert_called_once()

    def test_windows_spawn_failure_records_error_without_changing_exception(self) -> None:
        """A missing executable still raises the original process-launch exception."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            error = FileNotFoundError("sensitive spawn detail")
            with (
                mock.patch.object(pixi_run.os, "name", "nt"),
                mock.patch.object(pixi_run, "_run_foreground", side_effect=error),
                mock.patch.object(pixi_run, "log_windows_diagnostics") as diagnostics,
            ):
                with self.assertRaises(FileNotFoundError) as raised:
                    pixi_run._run_pixi(root / "pixi.exe", ["run"], repository_root=root, environment={})
            self.assertIs(raised.exception, error)
            self.assertEqual(diagnostics.call_args.args[1], "pixi-launch-failed")
            self.assertNotIn("sensitive spawn detail", str(diagnostics.call_args))

    def test_install_environment_scrubs_root_build_toolchain(self) -> None:
        """Scrub root toolchain variables without hiding runner utilities from Pixi."""
        inherited = {
            "SystemRoot": "C:\\Windows",
            "PATH": "C:\\root-build\\bin;C:\\other",
            "CC": "/usr/bin/gcc",
            "CXX": "/usr/bin/g++",
            "CUDAHOSTCXX": "/usr/bin/g++",
            "INCLUDE": "C:\\root-build\\include",
            "LIB": "C:\\root-build\\lib",
            "LIBPATH": "C:\\root-build\\libpath",
        }
        with mock.patch.object(pixi_run.os.environ, "copy", return_value=inherited.copy()):
            environment = pixi_run._create_pixi_environment()
        self.assertEqual(environment["PATH"], inherited["PATH"])
        self.assertNotIn("INCLUDE", environment)
        self.assertNotIn("LIB", environment)
        self.assertNotIn("LIBPATH", environment)
        for variable in ("CC", "CXX", "CUDAHOSTCXX"):
            self.assertNotIn(variable, environment)

    def test_windows_environment_unquotes_path_entries(self) -> None:
        """Preserve search order while avoiding cmd parsing failures in Visual Studio setup."""
        inherited = {"Path": 'C:\\tools;"C:\\Program Files (x86)\\Microsoft Visual Studio";;C:\\Windows'}
        with (
            mock.patch.object(pixi_run.os, "name", "nt"),
            mock.patch.object(pixi_run.os.environ, "copy", return_value=inherited.copy()),
        ):
            environment = pixi_run._create_pixi_environment()
        self.assertEqual(environment["Path"], "C:\\tools;C:\\Program Files (x86)\\Microsoft Visual Studio;;C:\\Windows")
        self.assertIn('"', inherited["Path"])

    def test_windows_path_unquotes_a_block_of_directories(self) -> None:
        """Handle the quoted multi-directory block captured from the failing CI runner."""
        environment = {
            "Path": (
                'C:\\tools;"C:\\Program Files\\CMake\\bin;'
                'C:\\Program Files (x86)\\Microsoft Visual Studio;C:\\Users\\runner\\npm";;C:\\Windows'
            )
        }
        pixi_run.normalize_windows_path(environment)
        self.assertEqual(
            environment["Path"],
            "C:\\tools;C:\\Program Files\\CMake\\bin;"
            "C:\\Program Files (x86)\\Microsoft Visual Studio;C:\\Users\\runner\\npm;;C:\\Windows",
        )

    def test_windows_path_unquotes_components_and_unmatched_quotes(self) -> None:
        """Keep directory names while removing quotes embedded in or left around a path."""
        environment = {"PATH": '"C:\\Program Files (x86)"\\Microsoft Visual Studio;"C:\\tools'}
        pixi_run.normalize_windows_path(environment)
        self.assertEqual(environment["PATH"], "C:\\Program Files (x86)\\Microsoft Visual Studio;C:\\tools")

    def test_posix_environment_preserves_path_quotes(self) -> None:
        """Quotes can be literal filename characters on POSIX."""
        inherited = {"PATH": '/tools/"quoted":/usr/bin'}
        with (
            mock.patch.object(pixi_run.os, "name", "posix"),
            mock.patch.object(pixi_run.os.environ, "copy", return_value=inherited.copy()),
        ):
            environment = pixi_run._create_pixi_environment()
        self.assertEqual(environment["PATH"], inherited["PATH"])

    def test_windows_environment_bypasses_cuda_driver_probes(self) -> None:
        """Do not load the stale NVIDIA driver installed on the Windows 10 CPU build pool."""
        with (
            mock.patch.object(pixi_run.os, "name", "nt"),
            mock.patch.object(pixi_run.os.environ, "copy", return_value={}),
        ):
            environment = pixi_run._create_pixi_environment()
        self.assertEqual(environment["CONDA_OVERRIDE_CUDA"], "0")
        self.assertEqual(environment["CONDA_OVERRIDE_CUDA_ARCH"], "0.0")


class PixiEnvironmentSelectionTestCase(unittest.TestCase):
    """Tests for deterministic concern-specific environment selection."""

    def test_test_only_environments_follow_selection(self) -> None:
        """Skip build-only schema tools and unused example test dependencies."""
        self.assertEqual(
            pixi_run._select_library_environments(["--test-only"]),
            ("build-driver", "native-runtime", "runtime", "test"),
        )
        self.assertEqual(
            pixi_run._select_library_environments(["--test-only", "--test-regex=^tests-examples$"]),
            ("build-driver", "native-runtime", "runtime"),
        )
        self.assertEqual(
            pixi_run._select_library_environments(["--test-only", "--test-regex=examples|physics"]),
            ("build-driver", "native-runtime", "runtime", "test"),
        )

    def test_default_build_records_test_environment_for_later_ctest_job(self) -> None:
        """Configure CTest with locked dependencies even when tests run in a later CI job."""
        selected = pixi_run._select_library_environments([])
        self.assertEqual(selected, ("build-driver", "native-runtime", "runtime", "schema-build", "test"))

    def test_test_and_wheel_build_select_isolated_environments(self) -> None:
        """Add wheel tooling while retaining the configuration-time test environment."""
        selected = pixi_run._select_library_environments(["--test", "--wheel"])
        self.assertEqual(
            selected,
            ("build-driver", "native-runtime", "runtime", "schema-build", "test", "wheel-build"),
        )

    def test_wheel_group_selects_wheel_build_environment(self) -> None:
        """Include wheel tooling when packaging a selected distribution."""
        selected = pixi_run._select_library_environments(["--wheel", "--group", "acme_runtime"])
        self.assertEqual(
            selected,
            ("build-driver", "native-runtime", "runtime", "schema-build", "test", "wheel-build"),
        )

    def test_minimum_profile_selects_only_minimum_python_environments(self) -> None:
        """Route lower-bound validation through the approved minimum lock solution."""
        selected = pixi_run._select_library_environments(["--dependency-profile=minimum", "--test", "--wheel"])
        self.assertEqual(
            selected,
            (
                "build-driver",
                "native-runtime",
                "minimum-runtime",
                "schema-build",
                "minimum-test",
                "minimum-wheel-build",
            ),
        )

    def test_repeated_dependency_profile_uses_downstream_last_value(self) -> None:
        """Match argparse's last-value-wins behavior before selecting dependencies."""
        selected = pixi_run._select_library_environments(
            ["--dependency-profile", "minimum", "--dependency-profile=locked"]
        )
        self.assertEqual(selected, ("build-driver", "native-runtime", "runtime", "schema-build", "test"))

    def test_abbreviated_dependency_profile_is_rejected(self) -> None:
        """Do not let argparse abbreviations disagree with launcher selection."""
        with self.assertRaisesRegex(pixi_run.PixiBootstrapError, "Abbreviated option.*--dependency-profile"):
            pixi_run._select_library_environments(["--dependency-p", "minimum"])

    def test_python_disabled_profile_uses_cpp_runtime(self) -> None:
        """Avoid exposing runtime Python packages to a Python-disabled build."""
        selected = pixi_run._select_library_environments(["--profile", "cpp-tests", "--test"])
        self.assertEqual(selected, ("build-driver", "native-runtime", "schema-build"))

    def test_latest_profile_is_rejected(self) -> None:
        """Never solve a floating dependency profile during an ordinary build."""
        with self.assertRaisesRegex(pixi_run.PixiBootstrapError, "not reproducible"):
            pixi_run._select_library_environments(["--dependency-profile", "latest"])

    def test_pull_only_populates_every_approved_environment(self) -> None:
        """Prepare locked and minimum environments in one explicit dependency operation."""
        selected = pixi_run._select_library_environments(["--pull-only"])
        self.assertEqual(
            selected,
            (
                "examples-runner",
                "build-driver",
                "native-runtime",
                "runtime",
                "schema-build",
                "test",
                "wheel-build",
                "minimum-runtime",
                "minimum-test",
                "minimum-wheel-build",
            ),
        )

    def test_license_output_is_scoped_to_lock_and_platform(self) -> None:
        """Keep incompatible lock solutions and platforms from sharing one mutable aggregate."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            lock_file = repository_root / "pixi.lock"
            lock_file.write_text("first lock\n", encoding="utf-8")
            with mock.patch.object(pixi_run, "_detect_platform", return_value="linux-x86_64"):
                locked = pixi_run._license_output_path(repository_root)
                repeated = pixi_run._license_output_path(repository_root)
                lock_file.write_text("second lock\n", encoding="utf-8")
                updated_lock = pixi_run._license_output_path(repository_root)
            with mock.patch.object(pixi_run, "_detect_platform", return_value="windows-x86_64"):
                windows = pixi_run._license_output_path(repository_root)

        self.assertEqual(locked, repeated)
        self.assertNotEqual(locked, updated_lock)
        self.assertNotEqual(updated_lock, windows)
        self.assertEqual(locked.name, pixi_run.PIXI_LICENSE_FILENAME)
        self.assertEqual(locked.parent.parent, repository_root / pixi_run.PIXI_LICENSE_DIRECTORY)

    def test_clean_does_not_bootstrap_or_install_pixi(self) -> None:
        """Keep cleanup available without network access or prepared environments."""
        completed = mock.Mock(returncode=0)
        with (
            mock.patch.object(pixi_run, "ensure_pixi") as ensure_pixi,
            mock.patch.object(pixi_run.subprocess, "run", return_value=completed) as run,
        ):
            status = pixi_run._run_libraries(["--clean", "--no-pull"])

        self.assertEqual(status, 0)
        ensure_pixi.assert_not_called()
        self.assertIn("build.py", str(run.call_args.args[0][1]))
        self.assertEqual(run.call_args.kwargs["cwd"], pixi_run._repository_root())

    def test_no_pull_installs_locked_environment_offline(self) -> None:
        """Prevent a no-pull build from contacting package indexes through Pixi."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            with (
                mock.patch.object(pixi_run, "_run_foreground", return_value=0) as mocked_run,
                mock.patch.object(pixi_run, "_create_pixi_environment", return_value={}) as create_environment,
            ):
                pixi_run._install_locked_environment(
                    repository_root / "pixi",
                    repository_root,
                    "runtime",
                    offline=True,
                )
        command = mocked_run.call_args.args[0]
        self.assertIn("--locked", command)
        self.assertIn("--offline", command)
        create_environment.assert_called_once_with()

    def test_install_failure_reports_native_exit_code(self) -> None:
        """Preserve a platform process failure code in CI diagnostics."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            with mock.patch.object(pixi_run, "_run_foreground", return_value=123):
                with self.assertRaisesRegex(pixi_run.PixiBootstrapError, "exit code 123"):
                    pixi_run._install_locked_environment(
                        repository_root / "pixi",
                        repository_root,
                        "build-driver",
                        offline=False,
                    )

    def test_library_build_runs_through_activated_build_driver(self) -> None:
        """Let Pixi activate the build driver instead of reconstructing platform paths."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            executable = repository_root / "pixi"
            completed = mock.Mock(returncode=0)
            with (
                mock.patch.object(pixi_run, "_repository_root", return_value=repository_root),
                mock.patch.object(pixi_run, "ensure_pixi", return_value=executable),
                mock.patch.object(pixi_run, "_install_locked_environment"),
                mock.patch.object(
                    pixi_run,
                    "_pixi_environment_prefix",
                    side_effect=lambda _root, name: repository_root / name,
                ),
                mock.patch.object(
                    pixi_run,
                    "_python_site_packages",
                    side_effect=lambda prefix: prefix / "site-packages",
                ),
                mock.patch.object(
                    pixi_run,
                    "_license_output_path",
                    return_value=repository_root / "selected-environment-licenses.txt",
                ),
                mock.patch.object(pixi_run, "collect_python_licenses") as collect_licenses,
                mock.patch.object(pixi_run, "_run_pixi", return_value=completed.returncode) as mocked_run,
            ):
                self.assertEqual(pixi_run._run_libraries(["--profile", "standard", "--no-pull"]), 0)
                schema_command = next(
                    call.args[1] for call in mocked_run.call_args_list if "prepare-ovrtx-schemas" in call.args[1]
                )
                self.assertIn("--offline", schema_command)
                self.assertIn("--no-install", schema_command)
                mocked_run.reset_mock()
                collect_licenses.reset_mock()
                status = pixi_run._run_libraries(["--profile", "standard"])
                schema_command = next(
                    call.args[1] for call in mocked_run.call_args_list if "prepare-ovrtx-schemas" in call.args[1]
                )
                self.assertNotIn("--offline", schema_command)

        self.assertEqual(status, 0)
        invocation = mocked_run.call_args
        self.assertEqual(
            invocation.args[1],
            [
                "run",
                "--locked",
                "--no-install",
                "--environment",
                "build-driver",
                "--",
                "python",
                str(repository_root / "source" / "libraries" / "tools" / "build.py"),
                "--profile",
                "standard",
            ],
        )
        self.assertEqual(invocation.args[0], executable)
        environment = invocation.kwargs["environment"]
        self.assertEqual(invocation.kwargs["repository_root"], repository_root)
        self.assertEqual(environment["PIXI_NO_CONFIG"], "1")
        self.assertEqual(environment["PIXI_TLS_ROOT_CERTS"], "webpki")
        self.assertEqual(environment["PYTHONDONTWRITEBYTECODE"], "1")
        if os.name == "nt":
            self.assertNotIn("LD_LIBRARY_PATH", environment)
        else:
            self.assertEqual(environment["LD_LIBRARY_PATH"], str(repository_root / "build-driver" / "lib"))
        collect_licenses.assert_called_once_with(
            [repository_root / "native-runtime" / "site-packages"],
            repository_root / "selected-environment-licenses.txt",
        )
        self.assertEqual(
            environment[pixi_run.PIXI_LICENSE_FILE_VARIABLE],
            str(repository_root / "selected-environment-licenses.txt"),
        )

    def test_public_launcher_ignores_internal_collector_settings(self) -> None:
        """CI installation settings must not add work to the public launcher."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            with (
                mock.patch.dict(
                    os.environ,
                    {
                        "ISAACSIM_CI_OVPERF_COLLECTOR_VERSION": "0.4.1",
                        "ISAACSIM_CI_OVPERF_FIND_LINKS": "https://example.invalid/wheels/",
                    },
                ),
                mock.patch.object(pixi_run, "_repository_root", return_value=root),
                mock.patch.object(pixi_run, "ensure_pixi", return_value=root / "pixi"),
                mock.patch.object(pixi_run, "_install_locked_environment"),
                mock.patch.object(pixi_run, "_pixi_environment_prefix", side_effect=lambda _root, name: root / name),
                mock.patch.object(
                    pixi_run, "_python_site_packages", side_effect=lambda prefix: prefix / "site-packages"
                ),
                mock.patch.object(pixi_run.subprocess, "run") as run,
                mock.patch.object(pixi_run, "_run_pixi", return_value=0) as run_pixi,
            ):
                self.assertEqual(pixi_run._run_libraries(["--test-only"]), 0)

            run.assert_not_called()
            run_pixi.assert_called_once()
            self.assertNotIn("pip", run_pixi.call_args.args[1])

    def test_non_building_library_commands_skip_license_collection(self) -> None:
        """Avoid creating unused aggregates for dependency pulls and restored test runs."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            executable = repository_root / "pixi"
            for command in ("--pull-only", "--test-only"):
                with (
                    self.subTest(command=command),
                    mock.patch.object(pixi_run, "_repository_root", return_value=repository_root),
                    mock.patch.object(pixi_run, "ensure_pixi", return_value=executable),
                    mock.patch.object(pixi_run, "_install_locked_environment"),
                    mock.patch.object(
                        pixi_run,
                        "_pixi_environment_prefix",
                        side_effect=lambda _root, name: repository_root / name,
                    ),
                    mock.patch.object(
                        pixi_run,
                        "_python_site_packages",
                        side_effect=lambda prefix: prefix / "site-packages",
                    ),
                    mock.patch.object(pixi_run, "_license_output_path") as license_output_path,
                    mock.patch.object(pixi_run, "_collect_native_runtime_licenses") as collect_licenses,
                    mock.patch.object(pixi_run, "_run_pixi", return_value=0) as run_pixi,
                ):
                    status = pixi_run._run_libraries([command])

                self.assertEqual(status, 0)
                license_output_path.assert_not_called()
                collect_licenses.assert_not_called()
                self.assertNotIn(pixi_run.PIXI_LICENSE_FILE_VARIABLE, run_pixi.call_args.kwargs["environment"])

    @unittest.skipIf(os.name == "nt", "The symlink-shaped conda layout is specific to Unix environments.")
    def test_site_packages_ignores_conda_compatibility_symlink(self) -> None:
        """Select the real Python directory when conda also creates a version symlink."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            prefix = Path(temporary_directory)
            real_python = prefix / "lib" / "python3.12"
            site_packages = real_python / "site-packages"
            site_packages.mkdir(parents=True)
            (prefix / "lib" / "python3.1").symlink_to(real_python, target_is_directory=True)
            self.assertEqual(pixi_run._python_site_packages(prefix), site_packages)


class RootBuildTests(unittest.TestCase):
    """Verify root builds coordinate libraries and examples without hiding failures."""

    def _example_command(self, configuration: str) -> list[str]:
        root = pixi_run._repository_root()
        cli = str(root / "source" / "cli" / "_run.py")
        return [sys.executable, "-B", cli, "build", "--source-root", str(root), "--config", configuration]

    def test_selected_target_preserves_arguments_and_exit_status(self) -> None:
        """Dispatch explicit targets without parsing their backend options or building examples."""
        for target, worker, arguments in (
            ("libraries", "_run_libraries", ["--test-only", "--profile", "cpp-tests"]),
            ("cli", "_run_installer", ["--test-wheelhouse", "/wheel output", "--"]),
        ):
            with (
                self.subTest(target=target),
                mock.patch.object(pixi_run, worker, return_value=7) as build,
                mock.patch.object(pixi_run, "_run_foreground") as examples,
            ):
                self.assertEqual(pixi_run._run_all([target, *arguments]), 7)
                build.assert_called_once_with(arguments)
                examples.assert_not_called()

    def test_cli_target_uses_installer_environment(self) -> None:
        """Run CLI packaging with its existing interpreter and literal options."""
        root = pixi_run._repository_root()
        arguments = ["--test-wheelhouse", "/wheel output"]
        with (
            mock.patch.object(pixi_run, "ensure_pixi", return_value=Path("pixi")),
            mock.patch.object(pixi_run, "_run_pixi", return_value=9) as run,
        ):
            self.assertEqual(pixi_run._run_all(["cli", *arguments]), 9)
        run.assert_called_once_with(
            Path("pixi"),
            ["run", "--locked", "-e", "installer-build", "--", "python", str(root / "source/cli/build.py"), *arguments],
            repository_root=root,
        )

    def test_builds_examples_after_libraries_in_each_configuration(self) -> None:
        """Use the same configuration for the SDK and every example."""
        for arguments, configurations in (([], ["Release"]), (["-d"], ["Debug"]), (["-rd"], ["Release", "Debug"])):
            with self.subTest(arguments=arguments):
                calls = []
                with (
                    mock.patch.object(
                        pixi_run, "_run_libraries", side_effect=lambda args: calls.append(("libraries", args)) or 0
                    ),
                    mock.patch.object(
                        pixi_run,
                        "_run_foreground",
                        side_effect=lambda command, **options: calls.append(("examples", command, options)) or 0,
                    ),
                ):
                    self.assertEqual(pixi_run._run_all(arguments), 0)
                self.assertEqual(
                    calls,
                    [("libraries", arguments)]
                    + [
                        ("examples", self._example_command(config), {"cwd": pixi_run._repository_root()})
                        for config in configurations
                    ],
                )

    def test_no_pull_keeps_example_dependency_installs_offline(self) -> None:
        """Carry the offline policy to both example dependency installers."""
        if "isaacsim_cli" not in sys.modules:
            runpy.run_path(str(TOOLS_DIRECTORY.parent / "source/cli/_run.py"))["load_package"]()
        from isaacsim_cli.core import dependencies

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pixi = root / "pixi"
            pixi.touch()
            with (
                mock.patch.object(pixi_run, "_run_libraries", return_value=0),
                mock.patch.object(pixi_run, "ensure_pixi", return_value=pixi),
                mock.patch.object(pixi_run, "_run_foreground", return_value=0) as run,
                mock.patch.dict(
                    os.environ,
                    {"PIP_FIND_LINKS": "https://example.invalid", "PIP_NO_INDEX": "0", "PIXI_OFFLINE": "false"},
                ),
            ):
                self.assertEqual(pixi_run._run_all(["--no-pull"]), 0)
            environment = run.call_args.kwargs["env"]
            self.assertNotIn("PIP_FIND_LINKS", environment)
            self.assertEqual(run.call_args.args[0], self._example_command("Release"))
            with (
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.object(dependencies, "_ambient_python_versions", return_value={}),
                mock.patch.object(dependencies, "_collect_cpp_packages", return_value=(("fmt", "1"),)),
                mock.patch.object(dependencies, "_run_checked") as run_checked,
            ):
                dependencies._install_python_dependencies(
                    (), root / "target", root, dependencies._dependency_environment()
                )
                workspace = root / dependencies.CPP_DEPENDENCY_DIRECTORY
                (workspace / ".pixi/envs/default").mkdir(parents=True)
                (workspace / "pixi.lock").touch()
                dependencies._prepare_cpp_dependencies((), root)
            pip_call, pixi_call = run_checked.call_args_list
            self.assertEqual(pip_call.args[2]["PIP_NO_INDEX"], "1")
            self.assertEqual(pip_call.args[2]["PIP_CONFIG_FILE"], os.devnull)
            self.assertEqual(pixi_call.args[2]["PIXI_OFFLINE"], "true")
            self.assertEqual(pixi_call.args[0][0], str(pixi))

    def test_library_failure_prevents_example_build(self) -> None:
        """Do not use stale SDK output when the library build fails."""
        with (
            mock.patch.object(pixi_run, "_run_libraries", return_value=7),
            mock.patch.object(pixi_run, "_run_foreground") as examples,
        ):
            self.assertEqual(pixi_run._run_all([]), 7)
            examples.assert_not_called()

    def test_example_failure_stops_remaining_configurations(self) -> None:
        """Return the example failure instead of reporting a successful root build."""
        with (
            mock.patch.object(pixi_run, "_run_libraries", return_value=0),
            mock.patch.object(pixi_run, "_run_foreground", return_value=9) as examples,
        ):
            self.assertEqual(pixi_run._run_all(["-r", "-d"]), 9)
            examples.assert_called_once_with(self._example_command("Release"), cwd=pixi_run._repository_root())


if __name__ == "__main__":
    unittest.main()
