# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep the default policy executor required and optional executors execution-isolated."""

from __future__ import annotations

import _thread
import concurrent.futures
import importlib.util
import os
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
import types
import unittest
from pathlib import Path
from unittest import mock

_LIBRARIES = Path(__file__).resolve().parents[2]
_PROJECT = _LIBRARIES / "isaacsim/robot_motion/pyproject.toml"
_RUNNER = _PROJECT.parent / "policy/tests/run_isolated_providers.py"
_SPEC = importlib.util.spec_from_file_location("policy_provider_install", _RUNNER)
if _SPEC is None or _SPEC.loader is None:
    raise RuntimeError(f"Cannot load provider installation checks from {_RUNNER}.")
runner = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(runner)


class _RecordingPool(concurrent.futures.ThreadPoolExecutor):
    """Thread pool that keeps its instances and submitted futures, so tests can synchronize with them."""

    instances: list[_RecordingPool] = []

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.futures: list[concurrent.futures.Future] = []
        _RecordingPool.instances.append(self)

    def submit(self, *args, **kwargs) -> concurrent.futures.Future:
        future = super().submit(*args, **kwargs)
        self.futures.append(future)
        return future


class PolicyProviderInstallTests(unittest.TestCase):
    """Check dependency metadata and the prepared installation/import boundaries."""

    def setUp(self) -> None:
        """Prepare the environments of a host without a CUDA device, so that counts do not depend on the host."""
        device = mock.patch.object(runner, "has_cuda_device", return_value=False)
        device.start()
        self.addCleanup(device.stop)

    def test_warp_nn_is_an_optional_extra_not_a_base_dependency(self) -> None:
        """A plain installation stays free of inference packages; the `policy` extra adds Warp-NN."""
        project = tomllib.loads(_PROJECT.read_text(encoding="utf-8"))["project"]
        self.assertFalse(any("warp-nn" in requirement for requirement in project["dependencies"]))
        self.assertTrue(
            any(requirement.startswith("warp-nn[onnx]==") for requirement in project["optional-dependencies"]["policy"])
        )

    def test_prepared_environments_are_distinct_and_use_declared_extras(self) -> None:
        """Never install the same dependency set twice, and only name extras that exist."""
        project = tomllib.loads(_PROJECT.read_text(encoding="utf-8"))["project"]
        extras = list(runner.RUNTIMES.values())
        self.assertEqual(len(extras), len(set(extras)))
        self.assertTrue(all(extra in project["optional-dependencies"] for extra in extras if extra))

    def test_each_environment_exposes_exactly_its_own_provider(self) -> None:
        """Every prepared environment has only the selected executor, or none for the base environment."""
        for runtime in runner.RUNTIMES:
            available = {runner.MODULES.get(runtime)}
            with (
                self.subTest(runtime=runtime),
                mock.patch.object(
                    runner.importlib.util, "find_spec", side_effect=lambda name: object() if name in available else None
                ),
                mock.patch.dict(sys.modules, dict.fromkeys(runner.MODULES.values())),
            ):
                runner.check_isolation(runtime)

    def test_base_environment_rejects_any_installed_provider(self) -> None:
        """The no-extra environment cannot pass when an executor is discoverable."""
        with mock.patch.object(runner.importlib.util, "find_spec", return_value=object()):
            with self.assertRaisesRegex(RuntimeError, "unexpected provider availability"):
                runner.check_isolation("base")

    def test_optional_executor_must_not_import_another_provider(self) -> None:
        """A discoverable provider is not permission to execute the wrong one."""
        with (
            mock.patch.object(
                runner.importlib.util, "find_spec", side_effect=lambda name: object() if name == "torch" else None
            ),
            mock.patch.dict(sys.modules, {"warp_nn": types.ModuleType("warp_nn"), "torch": None}),
        ):
            with self.assertRaisesRegex(RuntimeError, "import"):
                runner.check_isolation("torch")

    def test_preparation_installs_base_requirements_and_the_selected_extra(self) -> None:
        """Every environment gets the actual base requirements before its selected extra."""
        project = tomllib.loads(_PROJECT.read_text(encoding="utf-8"))["project"]
        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(runner, "check_isolation"),
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run") as run,
        ):
            runner.prepare_and_test(Path(directory), None)
        # Environments are prepared concurrently, so match each install to its runtime by environment directory.
        installs = [call.args[0] for call in run.call_args_list if "install" in call.args[0]]
        self.assertEqual(len(installs), len(runner.RUNTIMES))
        commands = {Path(command[0]).parents[1].name.rsplit("-", 1)[0]: command for command in installs}
        self.assertEqual(set(commands), set(runner.RUNTIMES))
        for runtime, extra in runner.RUNTIMES.items():
            command = commands[runtime]
            for requirement in project["dependencies"]:
                self.assertIn(requirement, command)
            for requirement in project["optional-dependencies"].get(extra, []):
                self.assertIn(requirement, command)

    def test_selected_h1_rollout_reaches_every_provider_environment(self) -> None:
        """Each provider's test command names the rollout exactly when one was selected."""
        for rollout in (None, Path("materialized/locomotion/test.py").resolve()):
            with (
                self.subTest(rollout=rollout),
                tempfile.TemporaryDirectory() as directory,
                mock.patch.object(runner, "check_isolation"),
                mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
                mock.patch.object(runner.subprocess, "run") as run,
            ):
                runner.prepare_and_test(Path(directory), None, h1_rollout=rollout)
                tests = [call.args[0] for call in run.call_args_list if "--runtime" in call.args[0]]
                self.assertEqual(len(tests), len(runner.RUNTIMES))
                for command in tests:
                    if rollout is None:
                        self.assertNotIn("--h1-rollout", command)
                    else:
                        self.assertEqual(command[command.index("--h1-rollout") + 1], str(rollout))

    def test_h1_benchmark_rollout_goes_to_the_cpu_ort_environment(self) -> None:
        """The isolated environment launch passes the benchmark to ONNX Runtime only."""
        rollout = Path("materialized/benchmarks/h1/test.py").resolve()
        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run") as run,
        ):
            runner.prepare_and_test(Path(directory), None, h1_benchmark_rollout=rollout)
        tests = [call.args[0] for call in run.call_args_list if "--runtime" in call.args[0]]
        self.assertEqual(len(tests), len(runner.RUNTIMES))
        for command in tests:
            provider = command[command.index("--runtime") + 1]
            if provider == "onnxruntime":
                self.assertEqual(command[command.index("--h1-benchmark-rollout") + 1], str(rollout))
            else:
                self.assertNotIn("--h1-benchmark-rollout", command)

    def test_entry_point_passes_h1_rollouts_to_both_modes(self) -> None:
        """The preparation mode and the single-runtime mode receive the resolved rollout paths."""
        rollout = Path("materialized/locomotion/test.py")
        benchmark = Path("materialized/benchmarks/h1/test.py")
        options = ["--h1-rollout", str(rollout), "--h1-benchmark-rollout", str(benchmark)]
        expected = {"h1_rollout": rollout.resolve(), "h1_benchmark_rollout": benchmark.resolve()}
        with (
            mock.patch.object(sys, "argv", ["runner", "--dependencies-dir", "providers", *options]),
            mock.patch.object(runner, "prepare_and_test") as prepare,
        ):
            self.assertEqual(runner.main(), 0)
        prepare.assert_called_once_with(Path("providers").resolve(), None, **expected)
        with (
            mock.patch.object(sys, "argv", ["runner", "--runtime", "onnxruntime", *options]),
            mock.patch.object(runner, "run_tests", return_value=3) as run_tests,
        ):
            self.assertEqual(runner.main(), 3)
        run_tests.assert_called_once_with("onnxruntime", None, **expected)

    def test_torch_uses_the_cpu_release_with_normal_dependency_validation(self) -> None:
        """Source the declared Torch release from its CPU index, then resolve and check all dependencies."""
        project = tomllib.loads(_PROJECT.read_text(encoding="utf-8"))["project"]
        wheel = "torch-2.12.0+cpu-py3-none-any.whl"

        def run_command(command, **kwargs):
            if "download" in command:
                destination = Path(command[command.index("--dest") + 1])
                destination.mkdir(parents=True, exist_ok=True)
                (destination / wheel).touch()

        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run", side_effect=run_command) as run,
        ):
            runner.prepare_and_test(Path(directory), None)
        commands = [call.args[0] for call in run.call_args_list]
        downloads = [command for command in commands if "download" in command]
        self.assertEqual(len(downloads), 1)
        download = downloads[0]
        self.assertIn("--no-index", download)
        self.assertEqual(download[download.index("--find-links") + 1], "https://download.pytorch.org/whl/cpu/torch/")
        self.assertIn("--only-binary=:all:", download)
        for requirement in project["optional-dependencies"]["policy-torch"]:
            self.assertIn(requirement, download)
        installs = [command for command in commands if "install" in command]
        torch_install = next(command for command in installs if any(Path(part).name == wheel for part in command))
        self.assertNotIn("--no-deps", torch_install)
        self.assertNotIn("--index-url", torch_install)
        self.assertEqual(len([command for command in commands if command[-2:] == ["pip", "check"]]), 4)
        self.assertEqual(len([command for command in commands if "--runtime" in command]), 4)
        for command in commands:
            self.assertNotIn("--examples-root", command)
            self.assertNotIn("--rollout", command)
        for command in commands:
            if "install" in command or "check" in command or "--runtime" in command:
                self.assertNotEqual(command[0], sys.executable)

    def test_environments_are_prepared_concurrently(self) -> None:
        """Start every environment's install before any finishes; a serial order would time out at the barrier."""
        all_installing = threading.Barrier(len(runner.RUNTIMES), timeout=10)

        def run_command(command, **kwargs):
            if "install" in command:
                all_installing.wait()

        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run", side_effect=run_command),
        ):
            runner.prepare_and_test(Path(directory), None)

    def test_failures_wait_for_every_environment_and_raise_in_declaration_order(self) -> None:
        """Raise the first failing runtime in RUNTIMES order even when a later one fails first, noting the other."""
        for step in ("install", "check"):
            first, second = list(runner.RUNTIMES)[1:3]
            second_index = list(runner.RUNTIMES).index(second)
            _RecordingPool.instances.clear()
            tested = []
            lock = threading.Lock()

            def run_command(command, **kwargs):
                runtime = Path(command[0]).parents[1].name.rsplit("-", 1)[0] if command[0] != sys.executable else None
                if step in command and runtime == second:
                    raise subprocess.CalledProcessError(1, command, output=runtime)
                if step in command and runtime == first:
                    # A worker can start before `submit` records its future. Wait for the later runtime to be
                    # recorded and completed, so only declaration-order reporting passes.
                    deadline = time.monotonic() + 10
                    futures = _RecordingPool.instances[0].futures
                    while len(futures) <= second_index or not futures[second_index].done():
                        self.assertLess(time.monotonic(), deadline)
                        time.sleep(0.01)
                    raise subprocess.CalledProcessError(1, command, output=runtime)
                if "--runtime" in command:
                    with lock:
                        tested.append(command[command.index("--runtime") + 1])

            with (
                self.subTest(step=step),
                tempfile.TemporaryDirectory() as directory,
                mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
                mock.patch.object(runner.subprocess, "run", side_effect=run_command),
                mock.patch.object(runner.concurrent.futures, "ThreadPoolExecutor", _RecordingPool),
            ):
                with self.assertRaises(subprocess.CalledProcessError) as raised:
                    runner.prepare_and_test(Path(directory), None)
                self.assertEqual(raised.exception.output, first)
                self.assertIn(f"{second} also failed", "".join(raised.exception.__notes__))
                self.assertCountEqual(
                    tested, [runtime for runtime in runner.RUNTIMES if runtime not in (first, second)]
                )

    def test_interrupt_starts_no_further_steps(self) -> None:
        """After an interrupt, re-raise it and let no environment start another step."""
        started = threading.Barrier(len(runner.RUNTIMES) + 1, timeout=10)
        release = threading.Event()
        later_steps = []

        def run_command(command, **kwargs):
            if "install" in command:
                started.wait()
                self.assertTrue(release.wait(timeout=10))
            elif command[0] != sys.executable:
                later_steps.append(command)

        def interrupt_when_installing() -> None:
            started.wait()
            _thread.interrupt_main()

        _RecordingPool.instances.clear()
        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run", side_effect=run_command),
            mock.patch.object(runner.concurrent.futures, "ThreadPoolExecutor", _RecordingPool),
        ):
            threading.Thread(target=interrupt_when_installing).start()
            with self.assertRaises(KeyboardInterrupt):
                runner.prepare_and_test(Path(directory), None)
            release.set()
            # Let the released environments try their next step before checking that none started.
            _RecordingPool.instances[0].shutdown(wait=True)
        self.assertEqual(later_steps, [])

    def test_environment_packages_precede_the_inherited_python_path(self) -> None:
        """What an environment installs wins over the same package on the caller's PYTHONPATH, which stays visible."""
        inherited = ["/sdk/python", "/runtime/site-packages"]
        caller_python_path = os.pathsep.join(["", *inherited, ""])
        checked = []

        def run_command(command, **kwargs):
            if "download" in command:
                # The base interpreter downloads Torch with the caller's PYTHONPATH, unchanged.
                self.assertEqual(kwargs["env"]["PYTHONPATH"], caller_python_path)
                return
            if not ("install" in command or "check" in command or "--runtime" in command):
                return
            entries = kwargs["env"]["PYTHONPATH"].split(os.pathsep)
            # The environment exists during the call: its first entry is the interpreter's own site-packages.
            environment_root = Path(command[0]).parents[1]
            if os.name == "nt":
                site_packages = environment_root / "Lib" / "site-packages"
            else:
                site_packages = (
                    environment_root
                    / "lib"
                    / f"python{sys.version_info.major}.{sys.version_info.minor}"
                    / "site-packages"
                )
            self.assertTrue(site_packages.is_dir(), site_packages)
            self.assertEqual(Path(entries[0]), site_packages)
            self.assertEqual(entries[1:], inherited)
            checked.append(command)

        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.dict(runner.os.environ, {"PYTHONPATH": caller_python_path}),
            mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
            mock.patch.object(runner.subprocess, "run", side_effect=run_command),
        ):
            runner.prepare_and_test(Path(directory), None)
        self.assertEqual(len(checked), 3 * len(runner.RUNTIMES))

    def test_torch_download_and_package_check_failures_are_not_bypassed(self) -> None:
        """Never fall back to a different wheel or run Torch tests after failed package validation."""
        for failure in ("download", "check"):
            downloaded = False

            def run_command(command, **kwargs):
                nonlocal downloaded
                if "download" in command:
                    downloaded = True
                if downloaded and failure in command:
                    raise subprocess.CalledProcessError(1, command)

            with (
                self.subTest(failure=failure),
                tempfile.TemporaryDirectory() as directory,
                mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
                mock.patch.object(runner.subprocess, "run", side_effect=run_command) as run,
            ):
                with self.assertRaises(subprocess.CalledProcessError):
                    runner.prepare_and_test(Path(directory), None)
                commands = [call.args[0] for call in run.call_args_list]
                self.assertFalse(any("--runtime" in command and "torch" in command for command in commands))

    def test_installed_provider_dependencies_override_inherited_pythonpath(self) -> None:
        """Use the virtual environment's dependency version for imports and metadata checks."""
        run_subprocess = subprocess.run
        with tempfile.TemporaryDirectory() as directory:
            parent = Path(directory) / "parent"
            parent.mkdir()

            def write_distribution(path: Path, version: str) -> None:
                metadata = path / f"policy_precedence_probe-{version}.dist-info"
                metadata.mkdir(parents=True)
                (metadata / "METADATA").write_text(
                    f"Metadata-Version: 2.1\nName: policy-precedence-probe\nVersion: {version}\n", encoding="utf-8"
                )
                (path / "policy_precedence_probe.py").write_text(f"VERSION = {version!r}\n", encoding="utf-8")

            write_distribution(parent, "2.0")

            def run_command(command, **kwargs):
                if "install" in command:
                    result = run_subprocess(
                        [command[0], "-c", "import sysconfig; print(sysconfig.get_path('purelib'))"],
                        env=kwargs["env"],
                        capture_output=True,
                        text=True,
                        check=True,
                    )
                    write_distribution(Path(result.stdout.strip()), "1.0")
                elif command[-2:] == ["pip", "check"]:
                    result = run_subprocess(
                        [
                            command[0],
                            "-c",
                            "import importlib.metadata, policy_precedence_probe; "
                            "assert policy_precedence_probe.VERSION == '1.0'; "
                            "assert importlib.metadata.version('policy-precedence-probe') == '1.0'",
                        ],
                        env=kwargs["env"],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertIn(str(parent), kwargs["env"]["PYTHONPATH"].split(os.pathsep))

            with (
                mock.patch.dict(os.environ, {"PYTHONPATH": str(parent)}),
                mock.patch.object(runner, "RUNTIMES", {"base": None}),
                mock.patch.object(runner.importlib.metadata, "distributions", return_value=[]),
                mock.patch.object(runner.subprocess, "run", side_effect=run_command),
            ):
                runner.prepare_and_test(Path(directory) / "providers", None)


if __name__ == "__main__":
    unittest.main()
