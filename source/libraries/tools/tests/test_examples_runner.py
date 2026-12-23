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

"""Test the example actions of the CLI core."""

from __future__ import annotations

import _thread
import ast
import concurrent.futures
import contextlib
import hashlib
import importlib.machinery
import importlib.metadata
import importlib.util
import io
import json
import os
import shlex
import shutil
import signal
import site
import stat
import subprocess
import sys
import sysconfig
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
import zipfile
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest import mock

CLI_DIR = Path(__file__).resolve().parents[3] / "cli"
WORKER_PATH = CLI_DIR / "core" / "_worker.py"
REPOSITORY_ROOT = CLI_DIR.parents[1]
EXAMPLES_DIR = REPOSITORY_ROOT / "source" / "examples"
CLI_PACKAGE_SETUP = f"""
import sys
from types import ModuleType
sys.modules['cli_under_test'] = ModuleType('cli_under_test')
sys.modules['cli_under_test'].__path__ = [{str(CLI_DIR)!r}]
"""
sys.modules["cli_under_test"] = ModuleType("cli_under_test")
sys.modules["cli_under_test"].__path__ = [str(CLI_DIR)]
previous_bytecode_setting = sys.dont_write_bytecode
try:
    sys.dont_write_bytecode = True
    import cli_under_test.core.actions
    import cli_under_test.core.arguments
    import cli_under_test.core.build
    import cli_under_test.core.catalog
    import cli_under_test.core.contract
    import cli_under_test.core.dependencies
    import cli_under_test.core.execution
    import cli_under_test.core.manifest
    import cli_under_test.core.models
    import cli_under_test.core.output
    import cli_under_test.core.process
finally:
    sys.dont_write_bytecode = previous_bytecode_setting
core = cli_under_test.core


@contextlib.contextmanager
def patch_core(name: str, *args: object, **kwargs: object) -> Iterator[object]:
    """Patch one name in every loaded core module that binds it.

    Args:
        name: Attribute name to patch.
        *args: Positional arguments for ``mock.patch.object``.
        **kwargs: Keyword arguments for ``mock.patch.object``.

    Yields:
        Replacement object shared by every patched module.
    """
    modules = [
        module for key, module in sys.modules.items() if key.startswith("cli_under_test.") and name in vars(module)
    ]
    with contextlib.ExitStack() as stack:
        replacement = stack.enter_context(mock.patch.object(modules[0], name, *args, **kwargs))
        for module in modules[1:]:
            stack.enter_context(mock.patch.object(module, name, replacement))
        yield replacement


def example_request(argv: list[str], source_root: Path = REPOSITORY_ROOT) -> object:
    """Parse a canonical command line into its example request.

    Args:
        argv: CLI arguments, starting with the command.
        source_root: Checkout that the request reads unless the command line selects one.

    Returns:
        Validated example request.
    """
    options = core.arguments.parse_arguments(core.arguments.create_parser("test"), argv)
    return core.arguments.example_request(options, Path(options.source_root or source_root).resolve())


def execute(request: object) -> int:
    """Execute an example request in this process, as the request worker does.

    Args:
        request: Validated example request.

    Returns:
        Worker exit status.
    """
    return core.actions.execute_request(request, worker_path=WORKER_PATH, request_path=Path("request.json"))


EXAMPLES_INTEGRATION_PATH = Path(__file__).resolve().parents[2] / "testing" / "examples" / "run_examples_test.py"
examples_integration = None
if sys.version_info >= (3, 11):
    EXAMPLES_INTEGRATION_SPEC = importlib.util.spec_from_file_location(
        "isaacsim_examples_integration", EXAMPLES_INTEGRATION_PATH
    )
    if EXAMPLES_INTEGRATION_SPEC is None or EXAMPLES_INTEGRATION_SPEC.loader is None:
        raise RuntimeError(f"Cannot load examples integration runner from {EXAMPLES_INTEGRATION_PATH}")
    examples_integration = importlib.util.module_from_spec(EXAMPLES_INTEGRATION_SPEC)
    sys.modules[EXAMPLES_INTEGRATION_SPEC.name] = examples_integration
    EXAMPLES_INTEGRATION_SPEC.loader.exec_module(examples_integration)


class ExamplesCommandTests(unittest.TestCase):
    """Test machine-readable discovery and execution commands."""

    @unittest.skipUnless(
        os.name != "nt" and all(shutil.which(tool) for tool in ("cmake", "cc", "make")),
        "Requires a POSIX CMake/C toolchain",
    )
    def test_readiness_recovers_after_successful_incremental_build(self) -> None:
        """Accept no-op rebuilds while rejecting edits, failed builds, and missing outputs."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            dependencies = root / "python-dependencies"
            dependencies.mkdir()
            (dependencies / "StagedDependencyConfig.cmake").write_text("# Staged Python wheel CMake package.\n")
            script = source / "main.c"
            script.write_text("int main(void) { return 0; }\n", encoding="utf-8")
            readme = source / "README.md"
            readme.write_text("Documentation\n", encoding="utf-8")
            (source / "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.16)\nproject(probe C)\n"
                "find_package(StagedDependency CONFIG REQUIRED)\n"
                'set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")\n'
                "add_executable(demo main.c)\n",
                encoding="utf-8",
            )
            example = SimpleNamespace(
                id="demo",
                root=source,
                requirements=SimpleNamespace(platforms=(), depends=(), python_packages=(), cpp_packages=(), system=()),
                build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                run=SimpleNamespace(adapter="executable", target="demo", path=None),
            )
            requirements = SimpleNamespace(
                cmake_minimum_version="3.16",
                cmake_policy_maximum_version="3.30",
                c_standard="11",
                cpp_standard="17",
                python_version="3.11",
            )
            build_root = root / "build"
            library_build = root / "library-build"
            library_build.mkdir()
            (library_build / "CMakeCache.txt").write_text(
                f"CMAKE_C_COMPILER:FILEPATH={shutil.which('cc')}\nCMAKE_CXX_COMPILER:FILEPATH={shutil.which('c++')}\n",
                encoding="utf-8",
            )

            def build(sdk_digest: str = "sdk-one") -> Path:
                return core.build._build_example(
                    example,
                    core.models._RuntimeContext({"demo": dependencies}, None),
                    requirements,
                    build_root,
                    shutil.which("cmake"),
                    "Release",
                    "Unix Makefiles",
                    None,
                    None,
                    None,
                    developer_build=SimpleNamespace(library_build_dir=library_build, artifact_digest=sdk_digest),
                )

            def check(sdk_digest: str = "sdk-one") -> list[str]:
                return core.build._find_runnable_examples((example,), build_root, "Release", sdk_digest=sdk_digest)

            build_dir = build()
            executable = build_dir / "bin/demo"
            self.assertEqual(check(), ["demo"])
            self.assertEqual(check("sdk-two"), [])
            build("sdk-two")
            self.assertEqual(check("sdk-two"), ["demo"])
            build()
            original_time = executable.stat().st_mtime_ns
            readme.write_text("Updated documentation\n", encoding="utf-8")
            os.utime(readme, ns=(original_time + 1_000_000, original_time + 1_000_000))
            self.assertEqual(check(), [])
            build()
            self.assertEqual(executable.stat().st_mtime_ns, original_time)
            self.assertEqual(check(), ["demo"])

            # Input contents, rather than timestamps alone, invalidate the record.
            script.write_text("int main(void) { return 1; }\n", encoding="utf-8")
            self.assertEqual(check(), [])
            build()
            self.assertEqual(check(), ["demo"])
            with patch_core("_run_checked", side_effect=[None, core.models.ExampleError("failed")]):
                with self.assertRaisesRegex(core.models.ExampleError, "failed"):
                    build()
            self.assertEqual(check(), [])
            build()
            self.assertEqual(check(), ["demo"])

            # An edit during compilation must not certify the changed inputs.
            run_checked = core.process._run_checked

            def change_during_build(command: list[str], working_directory: Path, environment: dict[str, str]) -> None:
                run_checked(command, working_directory, environment)
                if "--build" in command:
                    readme.write_text("Changed while building\n", encoding="utf-8")

            with patch_core("_run_checked", side_effect=change_during_build):
                build()
            self.assertEqual(check(), [])
            build()
            self.assertEqual(check(), ["demo"])
            executable.unlink()
            self.assertEqual(check(), [])

    @unittest.skipUnless(
        os.name != "nt" and all(shutil.which(tool) for tool in ("cmake", "cc", "make")),
        "Requires a POSIX CMake/C toolchain",
    )
    @unittest.skipIf(examples_integration is None, "Requires Python 3.11 or newer")
    def test_prepare_then_no_build_accepts_python_launcher_for_native_executable(self) -> None:
        """Run the split test phases against a real CMake executable launched through Python."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/examples/libraries/demo"
            source.mkdir(parents=True)
            requirements = root / "source/libraries/system_requirements.toml"
            requirements.parent.mkdir()
            requirements.write_text(
                'cmake_minimum_version = "3.16"\ncmake_policy_maximum_version = "3.30"\n'
                f'c_standard = 11\ncpp_standard = 17\npython_version = "{sys.version_info.major}.{sys.version_info.minor}"\n',
                encoding="utf-8",
            )
            (source / "README.md").write_text("Native executable with a Python launcher.\n", encoding="utf-8")
            (source / "isaacsim.toml").write_text(
                'id = "demo"\ntitle = "Demo"\nsummary = "Native launcher"\nowners = ["isaacsim.common"]\n'
                '[build]\nadapter = "cmake"\ntargets = ["demo"]\n'
                '[run]\nadapter = "python"\npath = "main.py"\n'
                '[[test]]\nname = "lite_gl"\nstdout_contains = ["native executed"]\n'
                '[[test]]\nname = "full_rtx"\nstdout_contains = ["native executed"]\n'
                '[[test]]\nname = "compare"\nstdout_contains = ["native executed"]\n'
                '[requirements]\nsystem = ["cmake", "c", "python", "python_development"]\n'
                'modules = [{name = "isaacsim_common", surfaces = ["native_sdk"]}]\n',
                encoding="utf-8",
            )
            native_source = source / "main.c"
            native_source.write_text(
                '#include <stdio.h>\nint main(void) { puts("native executed"); return 0; }\n', encoding="utf-8"
            )
            (source / "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.16)\nproject(probe C)\n"
                'set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")\n'
                "add_executable(demo main.c)\n"
                'file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/python/native_path.py" CONTENT "EXECUTABLE = \'$<TARGET_FILE:demo>\'\\n")\n',
                encoding="utf-8",
            )
            (source / "main.py").write_text(
                "import subprocess\nfrom native_path import EXECUTABLE\nraise SystemExit(subprocess.call([EXECUTABLE]))\n",
                encoding="utf-8",
            )
            build_root = root / "build"
            report = root / "results.xml"
            command = [
                sys.executable,
                "-c",
                examples_integration._CLI_ADAPTER,
                str(CLI_DIR / "_run.py"),
                str(root),
                "test",
                "--build-root",
                str(build_root),
                "--cmake",
                shutil.which("cmake"),
                "--generator",
                "Unix Makefiles",
                "--installed",
                "--junit-output",
                str(report),
            ]

            def run_phase(option: str, expected: int = 0) -> None:
                """Run a public CLI phase and retain diagnostics on failure.

                Args:
                    option: Preparation or execution phase option.
                    expected: Expected process exit status.
                """
                environment = os.environ.copy()
                # This fixture has no installed SDK dependencies. Do not turn Pixi's compiler
                # sysroot in `CMAKE_PREFIX_PATH` into runtime library paths for the Python launcher.
                environment.pop("CMAKE_PREFIX_PATH", None)
                result = subprocess.run(
                    [*command, option], capture_output=True, text=True, check=False, timeout=60, env=environment
                )
                self.assertEqual(result.returncode, expected, result.stdout + result.stderr)

            run_phase("--prepare-only")
            run_phase("--no-build")
            cases = ET.parse(report).getroot().findall("testcase")
            self.assertEqual([case.get("name") for case in cases], ["lite_gl", "full_rtx", "compare"])
            self.assertTrue(all(case.find("failure") is None for case in cases))
            native_source.write_text(native_source.read_text() + "// Changed source.\n", encoding="utf-8")
            run_phase("--no-build", 1)
            run_phase("--prepare-only")
            run_phase("--no-build")
            (build_root / "demo/bin/demo").unlink()
            run_phase("--no-build", 1)
            self.assertEqual(len(ET.parse(report).getroot().findall("testcase/failure")), 3)

    def test_readiness_reuses_existing_outputs_and_rejects_stale_or_missing_builds(self) -> None:
        """Discover disk builds without an in-memory record or running build tools."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            script = source / "main.py"
            script.write_text("print('hello')", encoding="utf-8")
            example = SimpleNamespace(
                id="demo",
                requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=()),
                root=source,
                build=SimpleNamespace(adapter="cmake", targets=("demo",)),
                run=SimpleNamespace(adapter="executable", target="demo", path=None),
            )
            build_root = root / "build"
            build_dir = build_root / "demo"
            (build_dir / "bin").mkdir(parents=True)
            cache = build_dir / "CMakeCache.txt"
            cache.write_text(
                f"CMAKE_BUILD_TYPE:STRING=Release\nCMAKE_HOME_DIRECTORY:INTERNAL={source}\n",
                encoding="utf-8",
            )
            executable = build_dir / "bin" / ("demo.exe" if os.name == "nt" else "demo")
            with (
                patch_core("_require_python_dependencies", return_value=None),
                patch_core("_run_checked", side_effect=AssertionError("Readiness must not build")),
            ):
                check = lambda config="Release": core.build._find_runnable_examples((example,), build_root, config)
                executable.touch()
                self.assertEqual(check(), [])
                state = {"config": "release", "source_digest": core.build._source_digest(source)}
                state_path = build_dir / ".example-build-state.json"
                state_path.write_text(json.dumps(state), encoding="utf-8")
                self.assertEqual(check(), ["demo"])
                self.assertEqual(
                    core.build._find_runnable_examples((example,), build_root, "Release", sdk_digest="sdk"), []
                )
                self.assertEqual(check("Debug"), [])
                script.write_text("print('changed')", encoding="utf-8")
                self.assertEqual(check(), [])
                state["source_digest"] = core.build._source_digest(source)
                state_path.write_text(json.dumps(state), encoding="utf-8")
                self.assertEqual(check(), ["demo"])
                executable.unlink()
                self.assertEqual(check(), [])
                example.run.adapter = "python"
                example.run.path = script
                self.assertEqual(check(), [])
                (build_dir / "python").mkdir()
                (build_dir / "python" / f"demo.incompatible{'.pyd' if os.name == 'nt' else '.so'}").touch()
                self.assertEqual(check(), [])
                (build_dir / "python" / f"demo{importlib.machinery.EXTENSION_SUFFIXES[0]}").touch()
                self.assertEqual(check(), ["demo"])
                example.build.targets = ("demo", "support")
                self.assertEqual(check(), [])
                (build_dir / "python" / f"support{importlib.machinery.EXTENSION_SUFFIXES[0]}").touch()
                self.assertEqual(check(), ["demo"])
                example.build.targets = ("demo", "support", "helper")
                self.assertEqual(check(), [])
                (build_dir / "bin" / ("helper.exe" if os.name == "nt" else "helper")).touch()
                self.assertEqual(check(), ["demo"])
                example.build.adapter = "none"
                self.assertEqual(check(), ["demo"])
                script.unlink()
                self.assertEqual(check(), [])
            with patch_core("_require_python_dependencies", side_effect=core.models.ExampleError("Missing")):
                self.assertEqual(core.build._find_runnable_examples((example,), build_root, "Release"), [])

    def test_readiness_requires_existing_cpp_dependencies(self) -> None:
        """Require a matching on-disk C++ environment before offering an otherwise runnable example."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            script = source / "main.cpp"
            script.write_text("int main() { return 0; }", encoding="utf-8")
            packages = (("fmt", "11.1.4"),)
            example = SimpleNamespace(
                id="demo",
                root=source,
                requirements=SimpleNamespace(platforms=(), depends=(), python_packages=(), cpp_packages=packages),
                build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                run=SimpleNamespace(adapter="executable", path=None, target="demo", arguments=()),
            )
            build_root = root / "build"
            build_dir = build_root / "demo"
            (build_dir / "bin").mkdir(parents=True)
            (build_dir / "bin" / ("demo.exe" if os.name == "nt" else "demo")).touch()
            (build_dir / "CMakeCache.txt").write_text(
                f"CMAKE_BUILD_TYPE:STRING=Release\nCMAKE_HOME_DIRECTORY:INTERNAL={source}\n", encoding="utf-8"
            )
            (build_dir / ".example-build-state.json").write_text(
                json.dumps({"config": "release", "source_digest": core.build._source_digest(source)}),
                encoding="utf-8",
            )
            workspace = build_root / core.models.CPP_DEPENDENCY_DIRECTORY
            with patch_core("_find_pixi", return_value=Path(sys.executable)):
                self.assertEqual(core.build._find_runnable_examples((example,), build_root, "Release"), [])
                (workspace / ".pixi/envs/default").mkdir(parents=True)
                (workspace / "pixi.toml").write_text(
                    core.dependencies._cpp_dependency_manifest(packages), encoding="utf-8"
                )
                (workspace / "pixi.lock").touch()
                (workspace / core.models.DEPENDENCY_STATE_FILE).write_text(
                    json.dumps(core.dependencies._cpp_dependency_state(packages)), encoding="utf-8"
                )
                self.assertEqual(core.build._find_runnable_examples((example,), build_root, "Release"), ["demo"])
                example.requirements.cpp_packages = (("fmt", "12.0.0"),)
                self.assertEqual(core.build._find_runnable_examples((example,), build_root, "Release"), [])

    def test_run_no_build_skips_compilation_and_preserves_arguments(self) -> None:
        """Build dependencies first, run only the root, and preserve its arguments."""
        example = SimpleNamespace(
            id="demo",
            requirements=SimpleNamespace(platforms=(), depends=("leaf",), cpp_packages=()),
            build=SimpleNamespace(adapter="none"),
        )
        leaf = SimpleNamespace(
            id="leaf", requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=()), build=example.build
        )
        for no_build in (False, True):
            with self.subTest(no_build=no_build):
                arguments = ["run", "--installed"]
                arguments.extend(["--no-build"] if no_build else [])
                arguments.extend(["demo", "--", "--name", "two words"])
                with (
                    patch_core("_load_collection", return_value=((example, leaf), ())),
                    patch_core("_select_run_example", return_value=example),
                    patch_core("_load_system_requirements"),
                    patch_core("_validate_python_version"),
                    patch_core("_collect_python_packages", return_value=()),
                    patch_core("_require_python_dependencies", return_value=None),
                    patch_core("_build_example") as build,
                    patch_core("_find_runnable_examples", return_value=["leaf", "demo"]) as find,
                    patch_core("_run_example", return_value=0) as run,
                ):
                    self.assertEqual(execute(example_request(arguments)), 0)
                    self.assertEqual(
                        [call.args[0].id for call in build.call_args_list], [] if no_build else ["leaf", "demo"]
                    )
                    self.assertEqual(find.call_count, 1 if no_build else 0)
                    self.assertIs(run.call_args.args[0], example)
                    self.assertEqual(run.call_args.args[2], ("--name", "two words"))

    def test_run_no_build_rejects_stale_selected_example(self) -> None:
        """Recheck the selected artifact in the execution process before launching it."""
        example = SimpleNamespace(id="demo", requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=()))
        with (
            patch_core("_load_collection", return_value=((example,), ())),
            patch_core("_select_run_example", return_value=example),
            patch_core("_load_system_requirements"),
            patch_core("_validate_python_version"),
            patch_core("_collect_python_packages", return_value=()),
            patch_core("_require_python_dependencies", return_value=None),
            patch_core("_find_runnable_examples", return_value=[]) as find,
            patch_core("_run_example") as run,
            mock.patch.object(sys, "stderr", stderr := io.StringIO()),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(execute(example_request(["run", "--installed", "--no-build", "demo"])), 1)
        find.assert_called_once()
        self.assertEqual(find.call_args.kwargs["selected_examples"], (example,))
        run.assert_not_called()
        self.assertIn("Example demo has no current successful build; run the build command first", stderr.getvalue())

    def test_requirements_always_use_the_extras_schema(self) -> None:
        """Report requirements with and without extras in schema 2, without a protocol opt-in."""
        first = self._requirement_example("first", ("lite-gl",))
        second = self._requirement_example("second", ())
        with patch_core("_load_collection", return_value=((first, second), ())):
            for selectors, extras in ((["first", "second"], ["lite-gl"]), (["second"], None)):
                with self.subTest(selectors=selectors):
                    document = core.catalog._serialize_requirements(EXAMPLES_DIR, selectors)
                    self.assertEqual(document["schema_version"], 2)
                    self.assertEqual(document["modules"][0].get("extras"), extras)

    @staticmethod
    def _requirement_example(example_id: str, extras: tuple[str, ...]) -> SimpleNamespace:
        """Create an example that requires the Python surface of one module with the given extras."""
        module = SimpleNamespace(name="isaacsim_rendering", surfaces=("python",), extras=extras)
        return SimpleNamespace(
            id=example_id,
            requirements=SimpleNamespace(
                platforms=(), depends=(), modules=(module,), python_packages=(), cpp_packages=(), system=("python",)
            ),
        )

    def test_renderer_examples_request_separate_distributions(self) -> None:
        """Install only declared renderer implementations."""
        for selector, expected_renderers in (
            ("viewer.viewport_direct", {"isaacsim_rendering", "isaacsim_rendering_lite_gl"}),
            (
                "viewer.viewport_orchestrated",
                {"isaacsim_rendering", "isaacsim_rendering_lite_gl", "isaacsim_rendering_full_rtx"},
            ),
            (
                "viewer.viewport_multiple",
                {"isaacsim_rendering", "isaacsim_rendering_lite_gl", "isaacsim_rendering_full_rtx"},
            ),
            ("viewer.viewport_callback", {"isaacsim_rendering", "isaacsim_rendering_lite_gl"}),
        ):
            with self.subTest(selector=selector):
                result = subprocess.run(
                    [
                        sys.executable,
                        str(CLI_DIR / "_run.py"),
                        "requirements",
                        "--source-root",
                        REPOSITORY_ROOT,
                        selector,
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                document = json.loads(result.stdout)
                self.assertEqual(document["schema_version"], 2)
                rendering = {
                    item["name"] for item in document["modules"] if item["name"].startswith("isaacsim_rendering")
                }
                self.assertEqual(rendering, expected_renderers)
                self.assertTrue(all("extras" not in item for item in document["modules"]))

    def test_structured_listing_needs_no_built_library_catalog(self) -> None:
        """Expose validated local examples and ordered series without SDK output."""
        with patch_core("_load_library_catalog", side_effect=AssertionError("SDK catalog read")):
            listing = core.catalog._serialize_listing(EXAMPLES_DIR)
        self.assertEqual(listing["schema_version"], 3)
        example_ids = {item["id"] for item in listing["examples"]}
        self.assertIn("hello_world.python", example_ids)
        self.assertTrue(all(item["description"] for item in listing["examples"]))
        self.assertTrue(listing["series"])
        for series in listing["series"]:
            self.assertTrue(all(step["example"] in example_ids for step in series["steps"]))

    def test_check_json_shares_keys_between_installed_and_developer_modes(self) -> None:
        """Expose the same readiness fields from both check shapes."""
        output = io.StringIO()
        with (
            patch_core("_load_collection", return_value=((), ())),
            patch_core("_find_runnable_examples", return_value=["demo"]),
            contextlib.redirect_stdout(output),
        ):
            request = core.models.ExampleRequest("check", str(REPOSITORY_ROOT), environment="installed")
            self.assertEqual(execute(request), 0)
        installed = json.loads(output.getvalue())
        with patch_core("_read_developer_build", side_effect=core.models.ExampleError("x")):
            developer, _ = core.build._check_developer_build(Path("."), "Release")
        self.assertTrue(installed["ready"])
        self.assertEqual(installed.keys() - {"runnable_examples"}, developer.keys())

    def test_check_reports_unreadable_build_files_instead_of_requesting_a_rebuild(self) -> None:
        """Request a library build only for missing or stale builds, never for unreadable build files."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            status, _ = core.build._check_developer_build(root, "Release")
            self.assertFalse(status["ready"])
            self.assertIn(
                "build.bat libraries -r" if os.name == "nt" else "build.sh libraries -r", status["instructions"]
            )
            cache = root / "_build/isaacsim-libraries-release/CMakeCache.txt"
            cache.parent.mkdir(parents=True)
            cache.write_text("CMAKE_BUILD_TYPE:STRING=Release\n", encoding="utf-8")
            with (
                mock.patch.object(Path, "read_text", side_effect=PermissionError("Permission denied")),
                self.assertRaisesRegex(core.models.ExampleError, "Cannot read the configured library build"),
            ):
                core.build._check_developer_build(root, "Release")

    def test_check_validates_sdk_once_in_each_environment(self) -> None:
        """Defer source hashing until the selected interpreter and retain shared locks."""
        repository_root = REPOSITORY_ROOT
        library_build_dir = repository_root / "_build" / "isaacsim-libraries-release"
        build = SimpleNamespace(
            library_build_dir=library_build_dir,
            python=Path(sys.executable),
            artifact_digest="sdk-digest",
        )
        for active in (False, True):
            with (
                self.subTest(active=active),
                mock.patch.dict(
                    os.environ,
                    {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: (str(library_build_dir.resolve()) if active else "")},
                ),
                patch_core("_developer_environment_lock") as sdk_lock,
                patch_core("_dependency_lock") as dependency_lock,
                patch_core("_read_developer_build", return_value=build) as read,
                patch_core("_create_developer_environment", return_value={}),
                patch_core("_restart_in_environment", return_value=0) as restart,
                patch_core("_load_collection", return_value=((), ())),
                patch_core("_collect_python_packages", return_value=("package",)),
                patch_core("_collect_cpp_packages", return_value=("package",)),
                patch_core("_find_runnable_examples", return_value=["demo"]) as find,
                mock.patch("builtins.print") as output,
            ):
                self.assertEqual(execute(example_request(["check"])), 0)
                read.assert_called_once_with(repository_root, "Release", validate_sources=active)
                sdk_lock.assert_called_once_with(library_build_dir, exclusive=False)
                if active:
                    restart.assert_not_called()
                    self.assertEqual(json.loads(output.call_args.args[0])["runnable_examples"], ["demo"])
                    self.assertEqual(
                        dependency_lock.call_args_list,
                        [
                            mock.call(find.call_args.args[1], directory, exclusive=False)
                            for directory in (
                                core.models.PYTHON_DEPENDENCY_DIRECTORY,
                                core.models.CPP_DEPENDENCY_DIRECTORY,
                            )
                        ],
                    )
                    self.assertEqual(dependency_lock.return_value.__enter__.call_count, 2)
                    self.assertEqual(dependency_lock.return_value.__exit__.call_count, 2)
                else:
                    restart.assert_called_once_with(build.python, {}, WORKER_PATH, Path("request.json"))
                    find.assert_not_called()
                    output.assert_not_called()

    def test_check_rejects_invalid_build_root_before_reading_sdk(self) -> None:
        """Report a forbidden build root even when the SDK is missing, so callers do not prepare it."""
        repository_root = REPOSITORY_ROOT
        stderr = io.StringIO()
        request = core.models.ExampleRequest(
            "check", str(repository_root), build_root=str(repository_root / "source/examples/out")
        )
        with (
            mock.patch.object(sys, "stderr", stderr),
            patch_core("_read_developer_build", side_effect=AssertionError("read SDK")),
        ):
            self.assertEqual(execute(request), 1)
        self.assertIn("Error: Build root must remain outside source/examples", stderr.getvalue())


class ExamplesListFormattingTests(unittest.TestCase):
    """Test user-facing example list formatting."""

    def test_format_examples_table_aligns_ids_and_titles(self) -> None:
        """Align table columns to the longest values."""
        examples = (
            SimpleNamespace(id="short", title="A longer title"),
            SimpleNamespace(id="example.with_a_long_id", title="Title"),
        )

        table = core.catalog._format_examples_table(examples)

        self.assertEqual(
            table,
            "\n".join(
                (
                    "ID                     | TITLE",
                    "-----------------------+---------------",
                    "short                  | A longer title",
                    "example.with_a_long_id | Title",
                )
            ),
        )


@unittest.skipIf(examples_integration is None, "Examples integration requires Python 3.11 or newer")
class ExamplesBuildMetricsTests(unittest.TestCase):
    """Test example build storage measurements."""

    @unittest.skipIf(os.name == "nt", "Symlink identity test requires Unix filesystem semantics")
    def test_directory_storage_counts_unique_regular_files(self) -> None:
        """Exclude symlinks and count hard-linked content once."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            original = root / "original.bin"
            original.write_bytes(b"x" * 100)
            os.link(original, root / "hard-link.bin")
            (root / "symbolic-link.bin").symlink_to(original)

            metrics = examples_integration._directory_storage(root)

        self.assertEqual(metrics["logical_size_bytes"], 100)
        self.assertGreaterEqual(metrics["disk_size_bytes"], 100)
        self.assertEqual(metrics["file_count"], 1)


class PythonExampleInterruptHandlingTests(unittest.TestCase):
    """Require published Python examples to exit cleanly when interrupted."""

    def test_interactive_runner_interrupt_handling(self) -> None:
        """Exit 130 on interrupt: wait for graceful cleanup, terminate if unresponsive."""
        example = SimpleNamespace(
            id="demo",
            root=Path("/example"),
            run=SimpleNamespace(arguments=()),
            requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=()),
        )
        timeout = core.models.PROCESS_TERMINATION_TIMEOUT_SECONDS
        cases = [
            ("graceful", [KeyboardInterrupt, 0], False),
            (
                "unresponsive",
                [KeyboardInterrupt, subprocess.TimeoutExpired(["python"], timeout), 0],
                True,
            ),
        ]
        for name, wait_effects, expect_terminate in cases:
            with self.subTest(name=name):
                process = mock.Mock()
                process.wait.side_effect = wait_effects
                with (
                    patch_core("_create_run_command", return_value=["python", "main.py"]),
                    patch_core("_create_runtime_environment", return_value={}),
                    mock.patch.object(subprocess, "Popen", return_value=process),
                    mock.patch("builtins.print"),
                ):
                    result = core.execution._run_example(example, Path("/build"), ())
                self.assertEqual(result, 130)
                self.assertEqual(process.terminate.call_count, int(expect_terminate))
                self.assertEqual(process.wait.call_args_list[:2], [mock.call(), mock.call(timeout=timeout)])
                process.kill.assert_not_called()

    def test_python_entry_points_swallow_keyboard_interrupt(self) -> None:
        """Keep `KeyboardInterrupt` tracebacks out of directly executed examples."""
        examples, _ = core.manifest._load_collection(EXAMPLES_DIR)
        for example in examples:
            if example.run.adapter != "python":
                continue
            with self.subTest(example=example.id):
                tree = ast.parse(example.run.path.read_text(encoding="utf-8"), filename=str(example.run.path))
                main_guards = [
                    node
                    for node in tree.body
                    if isinstance(node, ast.If)
                    and isinstance(node.test, ast.Compare)
                    and isinstance(node.test.left, ast.Name)
                    and node.test.left.id == "__name__"
                    and len(node.test.ops) == 1
                    and isinstance(node.test.ops[0], ast.Eq)
                    and len(node.test.comparators) == 1
                    and isinstance(node.test.comparators[0], ast.Constant)
                    and node.test.comparators[0].value == "__main__"
                ]
                self.assertEqual(len(main_guards), 1)
                handlers = [
                    handler
                    for statement in main_guards[0].body
                    if isinstance(statement, ast.Try)
                    for handler in statement.handlers
                    if isinstance(handler.type, ast.Name) and handler.type.id == "KeyboardInterrupt"
                ]
                self.assertEqual(len(handlers), 1)
                self._assert_clean_interrupt(
                    handlers[0],
                    require_exit_code=example.root.is_relative_to(EXAMPLES_DIR.parent / "benchmarks"),
                )

    def _assert_clean_interrupt(self, handler: ast.ExceptHandler, *, require_exit_code: bool) -> None:
        """Execute only the interrupt handler and require a clean exit, without importing the example.

        The handler runs with only ``sys`` in its globals, so interrupt handlers must not depend on other
        module-level names; a reference to one fails as a ``NameError``.

        Args:
            handler: Parsed handler to execute while processing a keyboard interrupt.
            require_exit_code: Whether interruption must exit with status 130 instead of returning normally.
        """
        probe = ast.parse("try:\n    raise KeyboardInterrupt\nexcept KeyboardInterrupt:\n    pass\n")
        probe.body[0].handlers = [handler]
        output = io.StringIO()
        exit_code = 0
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            try:
                exec(compile(ast.fix_missing_locations(probe), "<interrupt-handler>", "exec"), {"sys": sys})
            except SystemExit as error:
                self.assertEqual(error.code, 130)
                exit_code = error.code
            except BaseException as error:
                self.fail(f"Interrupt handler raised {type(error).__name__}: {error}")
        self.assertNotIn("Traceback (most recent call last)", output.getvalue())
        if require_exit_code:
            self.assertEqual(exit_code, 130)

    def test_interrupt_handler_validation_checks_behavior(self) -> None:
        """Allow diagnostics and explicit interruption status while rejecting reraises and unrelated errors."""
        cases = [
            ("pass", False, True),
            ('print("Interrupted", file=sys.stderr)\nraise SystemExit(130) from None', True, True),
            ("raise", False, False),
            ('raise ValueError("unrelated failure")', False, False),
            ("raise SystemExit(1)", False, False),
            ("pass", True, False),
            ('print("Traceback (most recent call last):")', False, False),
        ]
        for body, require_exit_code, valid in cases:
            with self.subTest(body=body, require_exit_code=require_exit_code):
                source = "try:\n    pass\nexcept KeyboardInterrupt:\n" + "".join(
                    f"    {line}\n" for line in body.splitlines()
                )
                handler = ast.parse(source).body[0].handlers[0]
                if valid:
                    self._assert_clean_interrupt(handler, require_exit_code=require_exit_code)
                else:
                    with self.assertRaises(AssertionError):
                        self._assert_clean_interrupt(handler, require_exit_code=require_exit_code)

    def test_termination_signals_raise_keyboard_interrupt(self) -> None:
        """Reap child process trees when a supervisor terminates the runner."""
        names = [name for name in ("SIGTERM", "SIGHUP") if hasattr(signal, name)]
        previous = {name: signal.getsignal(getattr(signal, name)) for name in names}
        try:
            core.process._interrupt_on_termination()
            for name in names:
                with self.subTest(signal=name), self.assertRaises(KeyboardInterrupt):
                    signal.raise_signal(getattr(signal, name))
        finally:
            for name, handler in previous.items():
                signal.signal(getattr(signal, name), handler)

    def test_wheel_package_metadata_reports_malformed_toml_with_its_path(self) -> None:
        """Raise a path-qualified runner error instead of a TOML traceback."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "source/libraries/demo/pyproject.toml"
            path.parent.mkdir(parents=True)
            path.write_text("[project\n", encoding="utf-8")
            with self.assertRaisesRegex(core.models.ExampleError, "pyproject.toml"):
                core.catalog._read_wheel_packages(Path(directory))


class RuntimeEnvironmentTests(unittest.TestCase):
    """Test environment construction for each example child process."""

    def test_runtime_environment_adds_windows_ovstage_search_paths(self) -> None:
        """Prepend every installed prefix's OVStage runtime directories."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            prefix = root / "sdk"
            python_directory = root / "python"
            inherited = root / "inherited"
            plugins = prefix / "bin" / "plugins"
            prefix_paths = (
                prefix / "bin",
                prefix / "plugins",
                plugins,
                plugins / "omni.client.lib",
                plugins / "omni.usd_resolver",
            )
            for directory in (*prefix_paths, python_directory):
                directory.mkdir(parents=True, exist_ok=True)
            example = SimpleNamespace(
                run=SimpleNamespace(adapter="executable"),
                build=SimpleNamespace(adapter="none"),
            )
            environment = {"CMAKE_PREFIX_PATH": str(prefix), "PATH": str(inherited)}

            with (
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.object(os, "name", "nt"),
                patch_core("Path", type(root)),
                mock.patch.object(sys, "executable", str(python_directory / "python.exe")),
            ):
                actual = core.build._create_runtime_environment(example, root / "build")

            self.assertEqual(
                actual["PATH"].split(os.pathsep),
                [*map(str, prefix_paths), str(python_directory), str(inherited)],
            )

    @unittest.skipIf(os.name == "nt", "Windows resolves native dependencies through PATH.")
    def test_python_native_libraries_precede_cmake_prefixes(self) -> None:
        """Preserve the native dependency family selected by the Python interpreter."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            python = root / "python-environment" / "bin" / "python"
            prefix_a = root / "prefix-a"
            prefix_b = root / "prefix-b"
            inherited = root / "inherited"
            for directory in (python.parent.parent / "lib", prefix_a / "lib", prefix_b / "lib"):
                directory.mkdir(parents=True)
            environment = {
                "CMAKE_PREFIX_PATH": os.pathsep.join(map(str, (prefix_a, prefix_b))),
                "LD_LIBRARY_PATH": str(inherited),
            }
            example = SimpleNamespace(
                run=SimpleNamespace(adapter="python"),
                build=SimpleNamespace(adapter="none"),
            )

            with (
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.object(sys, "executable", str(python)),
            ):
                actual = core.build._create_runtime_environment(example, root / "build")

            self.assertEqual(
                actual["LD_LIBRARY_PATH"].split(os.pathsep),
                [str(python.parent.parent / "lib"), str(prefix_a / "lib"), str(prefix_b / "lib"), str(inherited)],
            )


class CommandRunTests(unittest.TestCase):
    """Test command run adapters."""

    def setUp(self) -> None:
        """Load a self-contained example with a Python run."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name) / "example"
        root.mkdir()
        for name in ("README.md", "main.py", "test.py"):
            (root / name).touch()
        (root / "isaacsim.toml").write_text(
            'id="demo"\ntitle="Demo"\nsummary="Named commands"\nowners=["demo"]\n'
            '[build]\nadapter="none"\n[run]\nadapter="python"\npath="main.py"\n'
            '[requirements]\nmodules=[{name="demo", surfaces=["python"]}]\nsystem=["python"]\n'
            '[[test]]\nname="default"\npath="test.py"\n',
            encoding="utf-8",
        )
        self.example = core.manifest._load_example(root)

    def test_rejects_malformed_runs(self) -> None:
        """Reject unknown fields and executable names that are paths or shell fragments."""
        for command in ("../server", "/bin/server", "server --flag", "a;b", "$(server)", "-server", "C:\\server.exe"):
            with self.subTest(command=command), self.assertRaisesRegex(core.models.ExampleError, "executable name"):
                core.manifest._load_run_configuration(
                    {"adapter": "command", "command": command}, self.example.root, "run"
                )
        for table in (
            {"adapter": "python", "path": "main.py", "typo": "ignored"},
            {"adapter": "python", "path": "main.py", "server": {"adapter": "command", "command": "server"}},
            {"adapter": "python", "path": "../main.py"},
            {"adapter": "command", "command": "server", "background": True},
        ):
            with self.subTest(table=table), self.assertRaises(core.models.ExampleError):
                core.manifest._load_run_configuration(table, self.example.root, "run")

    def test_command_lookup_uses_prepared_environment(self) -> None:
        """Resolve an installed executable even when it is absent from the parent PATH."""
        selected = replace(
            self.example, run=core.manifest._RunConfiguration("command", command=Path(sys.executable).name)
        )
        with mock.patch.dict(os.environ, {"PATH": ""}):
            command = core.build._create_run_command(
                selected, Path("build"), ("--version",), environment={"PATH": str(Path(sys.executable).parent)}
            )
        self.assertEqual(Path(command[0]), Path(sys.executable).absolute())
        self.assertEqual(command[1:], ["--version"])
        with (
            tempfile.TemporaryDirectory() as empty_path,
            self.assertRaisesRegex(core.models.ExampleError, "unavailable in the prepared environment"),
        ):
            core.build._create_run_command(selected, Path("build"), (), environment={"PATH": empty_path})

    @unittest.skipIf(os.name == "nt", "Creating executable symlinks requires Windows privileges")
    def test_command_lookup_preserves_environment_symlinks(self) -> None:
        """Keep the selected executable path so virtual environments remain active."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            executable = Path(temporary_directory) / "environment-python"
            executable.symlink_to(sys.executable)
            selected = replace(self.example, run=core.manifest._RunConfiguration("command", command=executable.name))
            actual = core.build._create_run_command(
                selected, Path("build"), (), environment={"PATH": temporary_directory}
            )
            self.assertEqual(actual, [str(executable)])

    def test_command_runs_in_foreground_and_preserves_arguments(self) -> None:
        """Wait for a real child, preserve literal arguments, and return its exit status."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            script = root / "record.py"
            script.write_text(
                'import json, pathlib, sys\npathlib.Path("result.json").write_text(json.dumps(sys.argv[1:]))\nsys.exit(7)\n',
                encoding="utf-8",
            )
            selected = replace(
                self.example,
                root=root,
                run=core.manifest._RunConfiguration(
                    "command", command=Path(sys.executable).name, arguments=(str(script), "default argument")
                ),
            )
            environment = dict(os.environ, PATH=str(Path(sys.executable).parent))
            with patch_core("_create_runtime_environment", return_value=environment):
                result = core.execution._run_example(selected, root / "build", ("two words", "$(not-a-shell)", "--"))
            self.assertEqual(result, 7)
            self.assertEqual(
                json.loads((root / "result.json").read_text()),
                ["default argument", "two words", "$(not-a-shell)", "--"],
            )

    def test_executable_must_match_build_targets(self) -> None:
        """Reject invalid native targets before invoking CMake or launching a process."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "main.py").touch()
            (root / "README.md").write_text("# Fixture\n")
            manifest = (
                (self.example.root / "isaacsim.toml")
                .read_text()
                .replace('adapter="python"\npath="main.py"', 'adapter="executable"\ntarget="server"')
            )
            # This fixture has no tests; only native command validation should fail.
            (root / "isaacsim.toml").write_text(manifest.split("[[test]]")[0], encoding="utf-8")
            with self.assertRaisesRegex(core.models.ExampleError, "run.target must name a declared CMake build target"):
                core.manifest._load_example(root)


class PythonTestEntryPointTests(unittest.TestCase):
    """Test Python-specific entry points in example test configurations."""

    def test_loads_test_path_relative_to_example(self) -> None:
        """Resolve an explicit test script without changing the normal run path."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory).resolve()
            main_path = root / "main.py"
            test_path = root / "test.py"
            main_path.touch()
            test_path.touch()
            run = core.manifest._RunConfiguration(adapter="python", path=main_path)

            tests = core.manifest._load_test_configurations(
                [{"name": "headless", "path": "test.py"}], root, run, "isaacsim.toml.test"
            )

            self.assertEqual(tests[0].path, test_path.resolve())
            example = SimpleNamespace(id="demo", run=run)
            self.assertEqual(
                core.build._create_run_command(example, root / "build", (), python_path=tests[0].path),
                [sys.executable, str(test_path.resolve())],
            )

    def test_loads_python_test_path_for_executable_example(self) -> None:
        """Give the test script the built executable and its workload arguments."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory).resolve()
            test_path = root / "test.py"
            test_path.touch()
            run = core.manifest._RunConfiguration(adapter="executable", target="demo")
            tests = core.manifest._load_test_configurations(
                [{"name": "default", "path": "test.py"}], root, run, "isaacsim.toml.test"
            )
            executable = root / "build" / "bin" / ("demo.exe" if os.name == "nt" else "demo")
            executable.parent.mkdir(parents=True)
            executable.touch()
            example = SimpleNamespace(id="demo", run=run)
            self.assertEqual(
                core.build._create_run_command(example, root / "build", ("--frames", "3"), python_path=tests[0].path),
                [sys.executable, str(test_path), str(executable), "--frames", "3"],
            )
            executable.unlink()
            with self.assertRaisesRegex(core.models.ExampleError, "Built executable does not exist"):
                core.build._create_run_command(example, root / "build", (), python_path=tests[0].path)

    def test_rejects_python_test_path_for_command_example(self) -> None:
        """Keep external command tests on their declared command."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "test.py").touch()
            run = core.manifest._RunConfiguration(adapter="command", command="demo")
            with self.assertRaisesRegex(core.models.ExampleError, "Python or executable run adapter"):
                core.manifest._load_test_configurations(
                    [{"name": "default", "path": "test.py"}], root, run, "isaacsim.toml.test"
                )


@unittest.skipIf(examples_integration is None, "Examples integration tests require Python 3.11 or newer")
class ExamplesIntegrationParallelismTests(unittest.TestCase):
    """Share the runner allocation across concurrent example compiler pools."""

    def test_parallelism_stays_within_cpu_allocation(self) -> None:
        """Bound both explicit pools and defaults, including uneven allocations."""
        cases = (
            (1, {}, (1, 1)),
            (7, {}, (1, 7)),
            (7, {"ISAACSIM_EXAMPLES_BUILD_JOBS": "3"}, (3, 2)),
            (7, {"ISAACSIM_EXAMPLES_COMPILE_JOBS": "2"}, (1, 2)),
            (7, {"ISAACSIM_EXAMPLES_BUILD_JOBS": "3", "ISAACSIM_EXAMPLES_COMPILE_JOBS": "5"}, (3, 2)),
            (2, {"ISAACSIM_EXAMPLES_BUILD_JOBS": "64", "ISAACSIM_EXAMPLES_COMPILE_JOBS": "64"}, (2, 1)),
            (7, {"CMAKE_BUILD_PARALLEL_LEVEL": "1"}, (1, 7)),
        )
        for budget, environment, expected in cases:
            with (
                self.subTest(budget=budget, environment=environment),
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.object(examples_integration._BUILD_RESOURCES, "available_cpu_count", return_value=budget),
            ):
                actual = examples_integration._read_example_parallelism()
                self.assertEqual(actual, expected)
                self.assertLessEqual(actual[0] * actual[1], budget)

    def test_example_test_jobs_setting_defaults_to_serial_and_rejects_invalid_values(self) -> None:
        """Read ISAACSIM_EXAMPLES_TEST_JOBS as a positive integer, defaulting to ordered tests."""
        for environment, expected in (({}, 1), ({"ISAACSIM_EXAMPLES_TEST_JOBS": "4"}, 4)):
            with self.subTest(environment=environment), mock.patch.dict(os.environ, environment, clear=True):
                self.assertEqual(examples_integration._read_test_jobs(), expected)
        for value in ("0", "-2", "many", ""):
            with (
                self.subTest(value=value),
                mock.patch.dict(os.environ, {"ISAACSIM_EXAMPLES_TEST_JOBS": value}, clear=True),
            ):
                with self.assertRaisesRegex(ValueError, "ISAACSIM_EXAMPLES_TEST_JOBS must be a positive integer"):
                    examples_integration._read_test_jobs()

    def test_invalid_parallelism_fails_before_workspace_cleanup(self) -> None:
        """Reject malformed limits without removing an existing integration workspace."""
        for name in ("ISAACSIM_EXAMPLES_BUILD_JOBS", "ISAACSIM_EXAMPLES_COMPILE_JOBS", "ISAACSIM_EXAMPLES_TEST_JOBS"):
            for value in ("0", "-1", "", "1.5", "invalid"):
                with (
                    self.subTest(name=name, value=value),
                    mock.patch.dict(os.environ, {name: value}, clear=True),
                    mock.patch.object(examples_integration._BUILD_RESOURCES, "available_cpu_count", return_value=4),
                    mock.patch.object(examples_integration, "_remove_test_tree") as cleanup,
                    self.assertRaisesRegex(ValueError, f"{name} must be a positive integer"),
                ):
                    examples_integration._run_full_integration(SimpleNamespace())
                cleanup.assert_not_called()


@unittest.skipIf(examples_integration is None, "Examples integration tests require Python 3.11 or newer")
class ExamplesIntegrationPackageRequirementTests(unittest.TestCase):
    """Test installed package dependency resolution for examples."""

    def test_invalid_source_fixtures_reach_the_expected_validation(self) -> None:
        """Include system requirements so each fixture reaches its intended rejection."""
        repository = REPOSITORY_ROOT
        with tempfile.TemporaryDirectory() as directory:
            examples_integration._exercise_invalid_source_rejections(
                SimpleNamespace(
                    test_root=Path(directory),
                    examples_dir=repository / "source/examples",
                    system_requirements_file=repository / "source/libraries/system_requirements.toml",
                    python=Path(sys.executable),
                ),
                dict(os.environ),
            )

    def _write_example(
        self,
        examples_dir: Path,
        name: str,
        requirements: tuple[tuple[str, tuple[str, ...]], ...],
    ) -> None:
        """Write one minimal example with direct package requirements.

        Args:
            examples_dir: Root of the examples collection.
            name: Example directory name.
            requirements: Direct package names and surfaces.
        """
        example_root = examples_dir / "libraries" / name
        example_root.mkdir(parents=True)
        (example_root / "README.md").write_text(f"# {name}\n", encoding="utf-8")
        (example_root / "main.py").write_text("", encoding="utf-8")
        lines = [
            f'id = "{name}"\ntitle = "{name}"\nsummary = "A package resolution fixture."\n'
            'owners = ["isaacsim.performance.benchmarking"]\n'
            '[build]\nadapter = "none"\n[run]\nadapter = "python"\npath = "main.py"\n'
            '[requirements]\nsystem = ["python"]'
        ]
        for package_name, surfaces in requirements:
            lines.extend(
                (
                    "",
                    "[[requirements.modules]]",
                    f'name = "{package_name}"',
                    f"surfaces = {json.dumps(surfaces)}",
                )
            )
        (example_root / "isaacsim.toml").write_text("\n".join(lines) + "\n", encoding="utf-8")

    def _write_package(self, build_dir: Path, name: str, dependencies: tuple[str, ...] = ()) -> None:
        """Write one canonical generated package manifest.

        Args:
            build_dir: Library build directory.
            name: Package group name.
            dependencies: Direct internal package dependencies.
        """
        manifest_path = build_dir / "packages" / name / "package.json"
        manifest_path.parent.mkdir(parents=True)
        manifest_path.write_text(
            json.dumps(
                {
                    "name": name,
                    "version": "1.0.0",
                    "version_scheme": "pep440",
                    "complete": True,
                    "dependencies": dict.fromkeys(dependencies, "==1.0.0"),
                    "modules": [f"isaacsim.{name}"],
                    "python_imports": [],
                    "components": {
                        "runtime": f"{name}-runtime",
                        "development": f"{name}-development",
                        "python": f"{name}-python",
                        "documentation": f"{name}-documentation",
                    },
                }
            ),
            encoding="utf-8",
        )

    def _arguments(self, build_dir: Path, package_groups: tuple[str, ...]) -> SimpleNamespace:
        """Create package installation arguments.

        Args:
            build_dir: Library build directory.
            package_groups: Available internal package groups.

        Returns:
            Minimal arguments consumed by package resolution.
        """
        return SimpleNamespace(
            cmake=Path("/cmake"),
            library_build_dir=build_dir,
            package_group=list(package_groups),
            config="Release",
        )

    def test_install_declared_requirements_expands_recursive_dependency_closure(self) -> None:
        """Install transitive internal dependencies from generated manifests."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            examples_dir = root / "examples"
            build_dir = root / "build"
            sdk_prefix = root / "sdk"
            python_prefix = root / "python"
            self._write_example(examples_dir, "demo", (("root_package", ("native_sdk",)),))
            self._write_package(build_dir, "root_package", ("middle_package",))
            self._write_package(build_dir, "middle_package", ("leaf_package",))
            self._write_package(build_dir, "leaf_package")
            arguments = self._arguments(build_dir, ("root_package", "middle_package", "leaf_package"))

            with mock.patch.object(examples_integration, "_install_component") as install_component:
                examples_integration._install_declared_requirements(
                    arguments,
                    examples_dir,
                    sdk_prefix,
                    python_prefix,
                )

            self.assertEqual(
                install_component.call_args_list,
                [
                    mock.call(arguments, sdk_prefix, "leaf_package-runtime"),
                    mock.call(arguments, sdk_prefix, "leaf_package-development"),
                    mock.call(arguments, sdk_prefix, "middle_package-runtime"),
                    mock.call(arguments, sdk_prefix, "middle_package-development"),
                    mock.call(arguments, sdk_prefix, "root_package-runtime"),
                    mock.call(arguments, sdk_prefix, "root_package-development"),
                ],
            )

    def test_install_declared_requirements_unions_surfaces_and_installs_each_component_once(self) -> None:
        """Union surfaces propagated to a shared dependency without duplicate installs."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            examples_dir = root / "examples"
            build_dir = root / "build"
            sdk_prefix = root / "sdk"
            python_prefix = root / "python"
            self._write_example(examples_dir, "native", (("native_root", ("native_sdk",)),))
            self._write_example(examples_dir, "python", (("python_root", ("python",)),))
            self._write_package(build_dir, "native_root", ("shared_dependency",))
            self._write_package(build_dir, "python_root", ("shared_dependency",))
            self._write_package(build_dir, "shared_dependency")
            arguments = self._arguments(build_dir, ("native_root", "python_root", "shared_dependency"))

            with mock.patch.object(examples_integration, "_install_component") as install_component:
                examples_integration._install_declared_requirements(
                    arguments,
                    examples_dir,
                    sdk_prefix,
                    python_prefix,
                )

            self.assertEqual(
                install_component.call_args_list,
                [
                    mock.call(arguments, sdk_prefix, "shared_dependency-runtime"),
                    mock.call(arguments, sdk_prefix, "shared_dependency-development"),
                    mock.call(arguments, python_prefix, "shared_dependency-python"),
                    mock.call(arguments, sdk_prefix, "native_root-runtime"),
                    mock.call(arguments, sdk_prefix, "native_root-development"),
                    mock.call(arguments, sdk_prefix, "python_root-runtime"),
                    mock.call(arguments, python_prefix, "python_root-python"),
                ],
            )

    def test_install_declared_requirements_rejects_invalid_dependencies_before_install(self) -> None:
        """Reject missing dependencies and cycles before installing."""
        cases = [
            (
                "missing",
                (("root_package", ("missing_package",)),),
                ("root_package",),
                ValueError,
                "root_package -> missing_package",
            ),
            (
                "cycle",
                (("package_a", ("package_b",)), ("package_b", ("package_a",))),
                ("package_a", "package_b"),
                RuntimeError,
                "package_a -> package_b -> package_a",
            ),
        ]
        for label, packages, available, error_type, error_pattern in cases:
            with self.subTest(case=label), tempfile.TemporaryDirectory() as temporary_directory:
                root = Path(temporary_directory)
                examples_dir = root / "examples"
                build_dir = root / "build"
                self._write_example(
                    examples_dir, "demo", ((packages[0][0], ("python" if label == "missing" else "native_sdk",)),)
                )
                for name, deps in packages:
                    self._write_package(build_dir, name, deps)
                arguments = self._arguments(build_dir, available)
                with (
                    mock.patch.object(examples_integration, "_install_component") as install_component,
                    self.assertRaisesRegex(error_type, error_pattern),
                ):
                    examples_integration._install_declared_requirements(
                        arguments, examples_dir, root / "sdk", root / "python"
                    )
                install_component.assert_not_called()


@unittest.skipIf(examples_integration is None, "Examples integration tests require Python 3.11 or newer")
class ExamplesIntegrationCleanupTests(unittest.TestCase):
    """Test retention of examples integration diagnostics."""

    def test_remove_test_tree_handles_legacy_read_only_dependencies(self) -> None:
        """Remove dependency directories hardened by the previous layout."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            test_root = Path(temporary_directory) / "examples-test"
            package_dir = test_root / "python-dependencies" / "key" / "package"
            package_dir.mkdir(parents=True)
            (package_dir / "dependency.py").touch()
            package_dir.chmod(stat.S_IMODE(package_dir.stat().st_mode) & ~0o222)

            examples_integration._remove_test_tree(test_root)

            self.assertFalse(test_root.exists())

    def test_remove_test_tree_retries_a_directory_still_locked_by_an_exiting_process(self) -> None:
        """Retry a transient lock, but surface one that never clears."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            test_root = Path(temporary_directory) / "examples-test"
            test_root.mkdir()
            locked = PermissionError("in use")
            with (
                mock.patch.object(examples_integration, "_REMOVE_TIMEOUT_SECONDS", 60),
                mock.patch.object(examples_integration.time, "monotonic", side_effect=[0, 16]),
                mock.patch.object(examples_integration.time, "sleep") as sleep,
                mock.patch.object(examples_integration.shutil, "rmtree", side_effect=[locked, None]) as remove,
            ):
                examples_integration._remove_test_tree(test_root)
                self.assertEqual(remove.call_count, 2)
                sleep.assert_called_once_with(1)
            with (
                mock.patch.object(examples_integration, "_REMOVE_TIMEOUT_SECONDS", 60),
                mock.patch.object(examples_integration.time, "monotonic", side_effect=[0, 59, 60]),
                mock.patch.object(examples_integration.time, "sleep"),
                mock.patch.object(examples_integration.shutil, "rmtree", side_effect=locked),
            ):
                with self.assertRaises(PermissionError):
                    examples_integration._remove_test_tree(test_root)

    @unittest.skipUnless(os.name == "nt", "Requires Windows working-directory locking.")
    def test_remove_test_tree_waits_for_a_real_child_working_directory_lock(self) -> None:
        """Remove a partially deleted tree after its last child releases a directory."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            test_root = Path(temporary_directory) / "examples-test"
            locked_directory = test_root / "capture_event"
            locked_directory.mkdir(parents=True)
            (test_root / "diagnostic.txt").touch()
            with subprocess.Popen(
                [sys.executable, "-c", "import time; print('Ready', flush=True); time.sleep(0.2)"],
                cwd=locked_directory,
                stdout=subprocess.PIPE,
                text=True,
            ) as process:
                try:
                    self.assertEqual(process.stdout.readline().strip(), "Ready")
                    examples_integration._remove_test_tree(test_root)
                    self.assertFalse(test_root.exists())
                finally:
                    process.kill()
                    process.wait()

    @unittest.skipIf(os.name == "nt", "Symbolic-link creation requires additional privileges on Windows.")
    def test_remove_test_tree_does_not_chmod_symlink_target(self) -> None:
        """Remove a nested symlink without changing its external target."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            target = root / "keep.py"
            target.touch(mode=0o400)
            test_root = root / "examples-test"
            test_root.mkdir()
            (test_root / "redirect.py").symlink_to(target)
            test_root.chmod(0o500)

            examples_integration._remove_test_tree(test_root)

            self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o400)

    def _run_integration(self, *, error: Exception | None = None) -> bool:
        """Run a stubbed integration and report whether its test root remains.

        Args:
            error: Exception raised by the example.

        Returns:
            The resulting value.
        """
        with tempfile.TemporaryDirectory() as temporary_directory:
            test_root = Path(temporary_directory) / "examples-test"
            arguments = SimpleNamespace(test_root=test_root)

            def run_integration(_arguments: object) -> None:
                test_root.mkdir()
                (test_root / "diagnostic.txt").touch()
                if error is not None:
                    raise error

            with (
                mock.patch.object(examples_integration, "_parse_arguments", return_value=arguments),
                mock.patch.object(examples_integration, "_run_full_integration", side_effect=run_integration),
            ):
                if error is None:
                    self.assertEqual(examples_integration.main(), 0)
                else:
                    with self.assertRaises(type(error)):
                        examples_integration.main()
            return test_root.exists()

    def test_main_keeps_successful_tree_on_request(self) -> None:
        """Keep the example builds after success when CI asks to lint them."""
        with mock.patch.dict(examples_integration.os.environ, {"ISAACSIM_EXAMPLES_KEEP_TEST_ROOT": "1"}):
            self.assertTrue(self._run_integration(error=None))

    def test_main_removes_or_preserves_tree_based_on_success(self) -> None:
        """Remove scratch output on success; preserve it on failure for diagnosis."""
        environment = {key: value for key, value in os.environ.items() if key != "ISAACSIM_EXAMPLES_KEEP_TEST_ROOT"}
        for error, expected in [(None, False), (RuntimeError("failure"), True)]:
            with (
                self.subTest(error=type(error).__name__ if error else "success"),
                mock.patch.dict(os.environ, environment, clear=True),
            ):
                self.assertEqual(self._run_integration(error=error), expected)

    @unittest.skipIf(os.name == "nt", "Windows resolves native dependencies through PATH.")
    def test_runtime_environment_keeps_python_native_libraries_first(self) -> None:
        """Keep the native dependency family selected by the Python interpreter coherent."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            python = root / "python-environment" / "bin" / "python"
            sdk_prefix = root / "sdk"
            python_prefix = root / "python-package"
            runtime_dependencies = root / "runtime-dependencies"
            arguments = SimpleNamespace(
                python=python,
                python_install_dir="python",
                python_runtime_deps_dir=runtime_dependencies,
            )
            for inherited_paths in ((), (root / "inherited-a", root / "inherited-b")):
                with self.subTest(inherited=bool(inherited_paths)):
                    inherited_environment = {}
                    if inherited_paths:
                        inherited_environment["LD_LIBRARY_PATH"] = os.pathsep.join(map(str, inherited_paths))
                    with mock.patch.dict(examples_integration.os.environ, inherited_environment, clear=True):
                        environment = examples_integration._runtime_environment(arguments, sdk_prefix, python_prefix)

                    self.assertEqual(
                        environment["LD_LIBRARY_PATH"].split(os.pathsep),
                        [str(python.parent.parent / "lib"), str(sdk_prefix / "lib"), *map(str, inherited_paths)],
                    )

    @unittest.skipUnless(shutil.which("cmake"), "Requires CMake package discovery.")
    def test_runtime_environment_prefers_sdk_then_declared_example_dependencies(self) -> None:
        """Resolve SDK packages before external pins, and external pins before ambient packages."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            sdk = root / "sdk"
            dependencies = root / "example-dependencies"
            ambient = root / "ambient"
            for prefix in (sdk, dependencies, ambient):
                prefix.mkdir()
            for prefix, origin in ((sdk, "sdk"), (dependencies, "wrong")):
                (prefix / "isaacsim_commonConfig.cmake").write_text(f'set(sdk_origin "{origin}")\n', encoding="utf-8")
            for prefix, origin in ((dependencies, "declared"), (ambient, "wrong")):
                (prefix / "example_dependencyConfig.cmake").write_text(
                    f'set(dependency_origin "{origin}")\n', encoding="utf-8"
                )
            probe = root / "probe.cmake"
            probe.write_text(
                "find_package(isaacsim_common CONFIG REQUIRED)\n"
                "find_package(example_dependency CONFIG REQUIRED)\n"
                'if(NOT sdk_origin STREQUAL "sdk" OR NOT dependency_origin STREQUAL "declared")\n'
                '    message(FATAL_ERROR "Resolved a shadowing package")\n'
                "endif()\n",
                encoding="utf-8",
            )
            arguments = SimpleNamespace(
                python=Path(sys.executable), python_install_dir="python", python_runtime_deps_dir=ambient
            )
            environment = examples_integration._runtime_environment(
                arguments, sdk, root / "python-package", python_dependency_dir=dependencies
            )
            result = subprocess.run(
                [shutil.which("cmake"), "-P", str(probe)],
                cwd=root,
                env=environment,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class DeveloperArtifactStateTests(unittest.TestCase):
    """Test rejection of absent, partial, and changed developer artifacts."""

    @unittest.skipIf(os.name == "nt" or os.geteuid() == 0, "Directory permissions do not restrict this user")
    def test_unreadable_source_directory_fails_the_check_instead_of_requesting_a_rebuild(self) -> None:
        """An unreadable source subtree must not produce a partial fingerprint that looks stale."""
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / "source"
            unreadable = source / "package"
            unreadable.mkdir(parents=True)
            (unreadable / "module.py").write_text("authored")
            cache = Path(temporary) / "cache.json"
            unreadable.chmod(0)
            try:
                with self.assertRaises(PermissionError):
                    core.build._source_digest(source)
                with (
                    patch_core(
                        "_read_developer_build",
                        side_effect=lambda *_, **__: core.build._cached_source_digest(source, cache),
                    ),
                    self.assertRaises(PermissionError),
                ):
                    core.build._check_developer_build(Path(temporary), "Release")
            finally:
                unreadable.chmod(0o700)

    @unittest.skipUnless(sys.platform == "linux", "The validation cache uses Linux inode change times")
    def test_source_cache_detects_edits_with_restored_mtime_and_tree_changes(self) -> None:
        """Reuse stable sources without hiding edits, additions, removals or cache corruption."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "source"
            source.mkdir()
            authored = source / "module.py"
            authored.write_text("before")
            cache = root / "cache.json"
            original = core.build._source_digest
            with (
                patch_core("_source_digest", wraps=original) as digest,
                mock.patch.object(time, "time_ns", return_value=authored.stat().st_ctime_ns + 5_000_000_000),
            ):
                first = core.build._cached_source_digest(source, cache)
                self.assertEqual(core.build._cached_source_digest(source, cache), first)
                self.assertEqual(digest.call_count, 1)
                info = authored.stat()
                replacement = source / "replacement.py"
                replacement.write_text("edited")
                os.utime(replacement, ns=(info.st_atime_ns, info.st_mtime_ns))
                replacement.replace(authored)
                changed = core.build._cached_source_digest(source, cache)
                self.assertNotEqual(changed, first)
                added = source / "added.py"
                added.write_text("new")
                self.assertNotEqual(core.build._cached_source_digest(source, cache), changed)
                added.unlink()
                self.assertEqual(core.build._cached_source_digest(source, cache), changed)
                cache.write_text("invalid")
                self.assertEqual(core.build._cached_source_digest(source, cache), changed)
                self.assertEqual(digest.call_count, 5)

    @unittest.skipUnless(sys.platform == "linux", "The validation cache uses Linux inode change times")
    def test_source_cache_detects_in_place_edits_with_restored_mtime(self) -> None:
        """Recent same-inode writes cannot reuse a racy cache entry."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "source"
            source.mkdir()
            path = source / "module.py"
            path.write_text("before")
            cache = root / "cache.json"
            first = core.build._cached_source_digest(source, cache)
            info = path.stat()
            path.write_text("edited")
            os.utime(path, ns=(info.st_atime_ns, info.st_mtime_ns))
            self.assertNotEqual(core.build._cached_source_digest(source, cache), first)

    @unittest.skipUnless(sys.platform == "linux", "The validation cache uses Linux inode change times")
    def test_source_cache_change_time_invalidates_an_aged_entry(self) -> None:
        """Detect a same-size in-place edit when the timestamp freshness guard permits reuse."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "source"
            source.mkdir()
            path = source / "module.py"
            path.write_text("before")
            info = path.stat()
            cache = root / "cache.json"
            with (
                mock.patch.object(time, "time_ns", return_value=info.st_ctime_ns + 5_000_000_000),
                patch_core("_source_digest", wraps=core.build._source_digest) as digest,
            ):
                first = core.build._cached_source_digest(source, cache)
                self.assertEqual(core.build._cached_source_digest(source, cache), first)
                self.assertEqual(digest.call_count, 1)
                time.sleep(0.01)
                path.write_text("edited")
                os.utime(path, ns=(info.st_atime_ns, info.st_mtime_ns))
                self.assertEqual(path.stat().st_ino, info.st_ino)
                self.assertNotEqual(path.stat().st_ctime_ns, info.st_ctime_ns)
                self.assertNotEqual(core.build._cached_source_digest(source, cache), first)
                self.assertEqual(digest.call_count, 2)

    def test_source_digest_matches_original_path_semantics(self) -> None:
        """Preserve fingerprint bytes for relative roots, exclusions, Unicode, and links."""
        excluded = {"__pycache__", ".mypy_cache", ".pytest_cache", ".ruff_cache", "dist"}

        def original_digest(root: Path) -> str:
            """Compute the build-compatible reference fingerprint.

            Args:
                root: Repository or fixture root directory.

            Returns:
                Reference fingerprint for the source tree.
            """
            digest = hashlib.sha256()
            for path in sorted(root.rglob("*")):
                relative = path.relative_to(root)
                if any(part in excluded for part in relative.parts) or not path.is_file():
                    continue
                digest.update(relative.as_posix().encode())
                digest.update(b"\0")
                with path.open("rb") as stream:
                    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                        digest.update(chunk)
            return digest.hexdigest()

        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory) / "libraries"
            for name in ("root.py", "nested/a.cpp", "nested/deeper/cube.c", "nested/日本語.py", "file/dist"):
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(f"Contents for {name}\n", encoding="utf-8")
            for name in excluded:
                path = root / "generated" / name / "ignored.py"
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("Generated output\n", encoding="utf-8")
            if os.name != "nt":
                (root / "linked-file.py").symlink_to(root / "root.py")
                (root / "linked-directory").symlink_to(root / "nested", target_is_directory=True)
                (root / "dangling-link.py").symlink_to(root / "missing.py")
                (root / "loop.py").symlink_to("loop.py")
                (root / "not-directory.py").symlink_to(root / "root.py" / "child")
            expected = original_digest(root)
            for candidate in (root, Path(os.path.relpath(root))):
                with self.subTest(root=candidate):
                    self.assertEqual(original_digest(candidate), expected)
                    self.assertEqual(core.build._source_digest(candidate), expected)
                    self.assertEqual(core.build._cached_source_digest(candidate, root.parent / "cache.json"), expected)

    def _write_state(self, repository_root: Path, build_dir: Path, *, targets: list[str]) -> Path:
        """Write matching completed-build state and return its tracked input.

        Args:
            repository_root: Repository root directory.
            build_dir: Directory containing built examples.
            targets: Selected example targets.

        Returns:
            The resulting value.
        """
        source_root = repository_root / "source" / "libraries"
        source_root.mkdir(parents=True, exist_ok=True)
        manifest = repository_root / "pixi.toml"
        manifest.write_text("locked\n", encoding="utf-8")
        developer_environment = build_dir / core.models.DEVELOPER_ENVIRONMENT_DIRECTORY
        developer_environment.mkdir(exist_ok=True)
        (build_dir / "artifact-state.json").write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "configuration": "Release",
                    "profile": "standard",
                    "dependency_profile": "locked",
                    "inputs": {"pixi.toml": hashlib.sha256(manifest.read_bytes()).hexdigest()},
                    "source_digest": core.build._source_digest(source_root),
                    "targets": targets,
                    "developer_environment": {
                        "path": core.models.DEVELOPER_ENVIRONMENT_DIRECTORY,
                        "components": ["isaacsim_common-runtime"],
                    },
                }
            ),
            encoding="utf-8",
        )
        return manifest

    def test_validate_developer_artifact_state_accepts_matching_full_build(self) -> None:
        """Accept a full build whose locked inputs have not changed."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            build_dir = repository_root / "build"
            build_dir.mkdir()
            self._write_state(repository_root, build_dir, targets=["all"])

            actual_environment = core.build._validate_developer_artifact_state(repository_root, build_dir, "Release")

            self.assertEqual(actual_environment, build_dir / core.models.DEVELOPER_ENVIRONMENT_DIRECTORY)

    def test_artifact_state_digest_tracks_sdk_identity_without_build_time(self) -> None:
        """Invalidate examples for changed SDK inputs without invalidating identical rebuilds."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            build_dir = repository_root / "build"
            build_dir.mkdir()
            self._write_state(repository_root, build_dir, targets=["all"])
            artifact_path = build_dir / "artifact-state.json"
            original = core.build._artifact_state_digest(artifact_path)
            state = json.loads(artifact_path.read_text(encoding="utf-8"))
            state["completed_at"] = "later"
            artifact_path.write_text(json.dumps(state), encoding="utf-8")
            self.assertEqual(core.build._artifact_state_digest(artifact_path), original)
            state["source_digest"] = "0" * 64
            artifact_path.write_text(json.dumps(state), encoding="utf-8")
            self.assertNotEqual(core.build._artifact_state_digest(artifact_path), original)

    def test_validate_developer_artifact_state_rejects_invalid_state(self) -> None:
        """Reject changed input, partial builds, and missing environments."""
        cases = [
            (
                "changed input",
                lambda r, b: self._write_state(r, b, targets=["all"]).write_text("changed\n", encoding="utf-8"),
                "changed since the build",
            ),
            ("partial build", lambda r, b: self._write_state(r, b, targets=["isaacsim_common"]), "stale or partial"),
            (
                "missing environment",
                lambda r, b: (
                    self._write_state(r, b, targets=["all"]),
                    (b / core.models.DEVELOPER_ENVIRONMENT_DIRECTORY).rmdir(),
                ),
                "missing or redirected",
            ),
        ]
        for label, setup, error_pattern in cases:
            with self.subTest(case=label), tempfile.TemporaryDirectory() as temporary_directory:
                repository_root = Path(temporary_directory)
                build_dir = repository_root / "build"
                build_dir.mkdir()
                setup(repository_root, build_dir)
                with self.assertRaisesRegex(core.models.ExampleError, error_pattern):
                    core.build._validate_developer_artifact_state(repository_root, build_dir, "Release")

    def test_validate_developer_artifact_state_rejects_changed_library_sources(self) -> None:
        """Reject changed library sources until the libraries are rebuilt."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            build_dir = repository_root / "build"
            source_root = repository_root / "source" / "libraries"
            build_dir.mkdir()
            source_root.mkdir(parents=True)
            source_path = source_root / "Module.py"
            source_path.write_text("original\n", encoding="utf-8")
            self._write_state(repository_root, build_dir, targets=["all"])
            source_path.write_text("changed\n", encoding="utf-8")

            with self.assertRaisesRegex(core.models.ExampleError, "sources changed since the build"):
                core.build._validate_developer_artifact_state(repository_root, build_dir, "Release")

    def test_validate_developer_artifact_state_accepts_changed_example_sources(self) -> None:
        """Keep the environment valid after example changes."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            build_dir = repository_root / "build"
            example_root = repository_root / "source" / "examples"
            build_dir.mkdir()
            example_root.mkdir(parents=True)
            source_path = example_root / "main.py"
            source_path.write_text("original\n", encoding="utf-8")
            self._write_state(repository_root, build_dir, targets=["all"])
            source_path.write_text("changed\n", encoding="utf-8")
            core.build._validate_developer_artifact_state(repository_root, build_dir, "Release")

    def test_bootstrap_preserves_metadata_checks_when_source_hash_is_deferred(self) -> None:
        """Reject malformed source metadata and changed configure inputs before restarting."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_dir = root / "build"
            build_dir.mkdir()
            manifest = self._write_state(root, build_dir, targets=["all"])
            artifact_path = build_dir / "artifact-state.json"
            state = json.loads(artifact_path.read_text(encoding="utf-8"))
            for digest in (None, "not-a-digest", 42):
                with self.subTest(digest=digest):
                    artifact_path.write_text(json.dumps({**state, "source_digest": digest}), encoding="utf-8")
                    with self.assertRaisesRegex(core.models.ExampleError, "sources changed"):
                        core.build._validate_developer_artifact_state(
                            root, build_dir, "Release", validate_sources=False
                        )
            artifact_path.write_text(json.dumps(state), encoding="utf-8")
            manifest.write_text("changed\n", encoding="utf-8")
            with self.assertRaisesRegex(core.models.ExampleError, "configure input changed"):
                core.build._validate_developer_artifact_state(root, build_dir, "Release", validate_sources=False)

    def test_deferred_source_hash_is_required_in_final_validation(self) -> None:
        """Allow bootstrap metadata reads but reject changed sources before execution."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_dir = root / "build"
            build_dir.mkdir()
            self._write_state(root, build_dir, targets=["all"])
            (root / "source" / "libraries" / "new.py").write_text("changed\n", encoding="utf-8")
            core.build._validate_developer_artifact_state(root, build_dir, "Release", validate_sources=False)
            with self.assertRaisesRegex(core.models.ExampleError, "sources changed"):
                core.build._validate_developer_artifact_state(root, build_dir, "Release")


class DeveloperRunnerStartupTests(unittest.TestCase):
    """Test environment selection before version-specific manifest parsing."""

    def test_restart_selects_python_and_environment_before_loading_manifests(self) -> None:
        """Bootstrap directly into the full environment, including from Python 3.10."""
        root = REPOSITORY_ROOT
        build_dir = root / "_build" / "isaacsim-libraries-release"
        developer_build = core.models._DeveloperBuild(
            library_build_dir=build_dir,
            cmake=Path("/tools/cmake"),
            python=Path("/tools/python"),
            python_install_dir="python",
            python_runtime_dependencies=Path("/tools/dependencies"),
            developer_environment=build_dir / "developer-environment",
            artifact_digest="sdk-digest",
            generator="Ninja",
            generator_platform=None,
            generator_toolset=None,
            make_program=None,
        )
        for marker, executable in (
            ("", "/tools/python"),
            ("another-build", "/tools/python"),
            (f"bootstrap:{build_dir}", "/tools/python"),
            (str(build_dir), "/tools/python"),
            ("", sys.executable),
        ):
            developer_build = replace(developer_build, python=Path(executable))
            with (
                self.subTest(marker=marker, executable=executable),
                mock.patch.dict(os.environ, {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: marker}, clear=True),
                patch_core("tomllib", None),
                patch_core("_developer_environment_lock"),
                patch_core("_read_developer_build", return_value=developer_build) as read_build,
                patch_core("_load_collection") as load_collection,
                patch_core("_load_system_requirements") as load_requirements,
                patch_core("_restart_in_environment", return_value=7) as restart,
                mock.patch("builtins.print"),
            ):
                self.assertEqual(execute(example_request(["run", "--dev", "hello_world.c"])), 7)
                read_build.assert_called_once_with(root, "Release", validate_sources=marker == str(build_dir))
                restart.assert_called_once()
                executable, environment, worker, request = restart.call_args.args
                self.assertEqual((worker, request), (WORKER_PATH, Path("request.json")))
                self.assertEqual(executable, developer_build.python)
                self.assertEqual(environment[core.models.DEVELOPER_ENVIRONMENT_VARIABLE], str(build_dir))
                self.assertEqual(
                    environment["CMAKE_PREFIX_PATH"],
                    os.pathsep.join(
                        (
                            str(developer_build.developer_environment),
                            str(developer_build.python_runtime_dependencies),
                        )
                    ),
                )
                self.assertEqual(
                    environment["PYTHONPATH"],
                    os.pathsep.join(
                        (
                            str(developer_build.developer_environment / "python"),
                            str(developer_build.python_runtime_dependencies),
                        )
                    ),
                )
                load_collection.assert_not_called()
                load_requirements.assert_not_called()

    def test_active_environment_still_rejects_stale_artifacts(self) -> None:
        """Never treat an inherited environment marker as proof of fresh artifacts."""
        root = REPOSITORY_ROOT
        build_dir = root / "_build" / "isaacsim-libraries-release"
        with (
            mock.patch.dict(os.environ, {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: str(build_dir)}),
            patch_core("_developer_environment_lock") as lock,
            patch_core("_read_developer_build", side_effect=core.models.ExampleError("Stale artifacts")) as read_build,
            patch_core("_run_example") as run_example,
            mock.patch("builtins.print"),
        ):
            self.assertEqual(execute(example_request(["run", "--dev", "hello_world.c"])), 1)
            lock.assert_called_once_with(build_dir, exclusive=False)
            read_build.assert_called_once_with(root, "Release", validate_sources=True)
            run_example.assert_not_called()

    def test_matching_interpreter_and_environment_do_not_restart(self) -> None:
        """Continue to manifest parsing after validating an already selected environment."""
        root = REPOSITORY_ROOT
        build_dir = root / "_build" / "isaacsim-libraries-release"
        build = SimpleNamespace(
            library_build_dir=build_dir,
            python=Path(sys.executable),
            artifact_digest="sdk-digest",
            cmake=Path("cmake"),
            generator="Ninja",
            generator_platform=None,
            generator_toolset=None,
            make_program=None,
        )
        with (
            mock.patch.dict(os.environ, {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: str(build_dir)}),
            patch_core("_developer_environment_lock"),
            patch_core("_read_developer_build", return_value=build) as read_build,
            patch_core(
                "_load_system_requirements", side_effect=core.models.ExampleError("Stop parsing")
            ) as load_requirements,
            patch_core("_restart_in_environment") as restart,
            mock.patch("builtins.print"),
        ):
            self.assertEqual(execute(example_request(["run", "--dev", "hello_world.c"])), 1)
            read_build.assert_called_once_with(root, "Release", validate_sources=True)
            load_requirements.assert_called_once()
            restart.assert_not_called()

    def test_developer_mode_selects_runtime_dependency_reuse(self) -> None:
        """Enable reuse automatically after the matching developer environment is selected."""
        root = REPOSITORY_ROOT
        build_dir = root / "_build" / "isaacsim-libraries-release"
        build = SimpleNamespace(
            library_build_dir=build_dir,
            python=Path(sys.executable),
            artifact_digest="sdk-digest",
            cmake=Path("cmake"),
            generator="Ninja",
            generator_platform=None,
            generator_toolset=None,
            make_program=None,
        )

        def inspect_dependencies(
            request: object, examples: object, build_root: Path, config: object, *_: object, **__: object
        ):
            self.assertTrue(config.reuse_environment)
            raise core.models.ExampleError("Stop after checking dependency mode")

        with (
            mock.patch.dict(os.environ, {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: str(build_dir)}),
            patch_core("_developer_environment_lock"),
            patch_core("_read_developer_build", return_value=build),
            patch_core("_load_system_requirements"),
            patch_core("_validate_python_version"),
            patch_core("_load_collection", return_value=((), ())),
            patch_core("_prepare_dependencies", side_effect=inspect_dependencies) as prepare,
            mock.patch("builtins.print"),
        ):
            self.assertEqual(execute(example_request(["build", "--dev"])), 1)
            prepare.assert_called_once()

    def test_windows_restart_forwards_request_environment_and_exit_code(self) -> None:
        """Wait for the replacement worker and return its exit status on Windows."""
        executable = Path("/tools/python")
        environment = {"EXAMPLE": "value"}
        request = Path("/requests/request with spaces.json")
        with (
            patch_core("os", SimpleNamespace(name="nt")),
            mock.patch.object(subprocess, "run", return_value=SimpleNamespace(returncode=9)) as run,
        ):
            self.assertEqual(core.process._restart_in_environment(executable, environment, WORKER_PATH, request), 9)
            run.assert_called_once_with([str(executable), str(WORKER_PATH), str(request)], env=environment, check=False)

    def test_unix_restart_replaces_process_with_the_same_request(self) -> None:
        """Forward the worker, request file, and complete environment directly to exec."""
        executable = Path("/tools/python")
        environment = {"EXAMPLE": "value"}
        request = Path("/requests/request.json")
        execve = mock.Mock(side_effect=SystemExit(0))
        with (
            patch_core("os", SimpleNamespace(name="posix", execve=execve)),
            self.assertRaises(SystemExit),
        ):
            core.process._restart_in_environment(executable, environment, WORKER_PATH, request)
        execve.assert_called_once_with(executable, [str(executable), str(WORKER_PATH), str(request)], environment)


class DeveloperEnvironmentTests(unittest.TestCase):
    """Test read-only use of the complete build-owned developer environment."""

    def test_create_developer_environment_adds_windows_ovstage_search_paths(self) -> None:
        """Prepend developer-prefix OVStage directories before other runtime paths."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            prefix = root / "developer-environment"
            python_directory = root / "python-environment"
            runtime_dependencies = root / "runtime-dependencies"
            inherited = root / "inherited"
            plugins = prefix / "bin" / "plugins"
            prefix_paths = (
                prefix / "bin",
                prefix / "plugins",
                plugins,
                plugins / "omni.client.lib",
                plugins / "omni.usd_resolver",
            )
            usd_exchange_libraries = runtime_dependencies / "usd_exchange.libs"
            for directory in (*prefix_paths, python_directory, usd_exchange_libraries):
                directory.mkdir(parents=True, exist_ok=True)
            executable = python_directory / "python.exe"
            executable.touch()
            developer_build = core.models._DeveloperBuild(
                library_build_dir=root,
                cmake=root / "cmake.exe",
                python=executable,
                python_install_dir="python",
                python_runtime_dependencies=runtime_dependencies,
                developer_environment=prefix,
                artifact_digest="sdk-digest",
                generator="Ninja",
                generator_platform=None,
                generator_toolset=None,
                make_program=None,
            )

            with (
                mock.patch.dict(os.environ, {"PATH": str(inherited)}, clear=True),
                mock.patch.object(os, "name", "nt"),
            ):
                actual = core.build._create_developer_environment(developer_build)

            self.assertEqual(
                actual["PATH"].split(os.pathsep),
                [*map(str, prefix_paths), str(python_directory), str(usd_exchange_libraries), str(inherited)],
            )

    def test_create_developer_environment_uses_one_unified_prefix(self) -> None:
        """Expose native and Python surfaces without invoking installation."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            prefix = root / "developer-environment"
            python_prefix = root / "python-environment"
            runtime_dependencies = root / "runtime-dependencies"
            for directory in (
                prefix / "bin",
                prefix / "lib",
                prefix / "python",
                python_prefix / "bin",
                python_prefix / "lib",
                runtime_dependencies,
            ):
                directory.mkdir(parents=True)
            executable = python_prefix / "bin" / "python"
            executable.touch()
            developer_build = core.models._DeveloperBuild(
                library_build_dir=root,
                cmake=executable,
                python=executable,
                python_install_dir="python",
                python_runtime_dependencies=runtime_dependencies,
                developer_environment=prefix,
                artifact_digest="sdk-digest",
                generator="Ninja",
                generator_platform=None,
                generator_toolset=None,
                make_program=None,
            )

            with mock.patch.object(subprocess, "run") as run:
                first = core.build._create_developer_environment(developer_build)
                second = core.build._create_developer_environment(developer_build)

            self.assertEqual(
                first["CMAKE_PREFIX_PATH"].split(os.pathsep),
                [str(prefix), str(runtime_dependencies)],
            )
            self.assertEqual(first["PYTHONPATH"].split(os.pathsep)[0], str(prefix / "python"))
            if os.name != "nt":
                self.assertEqual(
                    first["LD_LIBRARY_PATH"].split(os.pathsep)[:2],
                    [str(python_prefix / "lib"), str(prefix / "lib")],
                )
            self.assertEqual(first, second)
            run.assert_not_called()

    def test_validate_developer_artifact_state_rejects_redirected_environment(self) -> None:
        """Reject a developer environment redirected outside its build tree."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            repository_root = Path(temporary_directory)
            build_dir = repository_root / "build"
            external_environment = repository_root / "external"
            build_dir.mkdir()
            external_environment.mkdir()
            fixture = DeveloperArtifactStateTests()
            fixture._write_state(repository_root, build_dir, targets=["all"])
            environment_path = build_dir / core.models.DEVELOPER_ENVIRONMENT_DIRECTORY
            environment_path.rmdir()
            try:
                environment_path.symlink_to(external_environment, target_is_directory=True)
            except OSError as error:
                self.skipTest(f"Directory symlinks are unavailable: {error}")

            with self.assertRaisesRegex(core.models.ExampleError, "missing or redirected"):
                core.build._validate_developer_artifact_state(repository_root, build_dir, "Release")


class PythonPackageRequirementTests(unittest.TestCase):
    """Test external Python package parsing and shared preparation."""

    def test_module_extras_are_sorted_and_require_python(self) -> None:
        """Keep feature selection on the Python surface and reject malformed names."""
        module = {"name": "isaacsim_rendering", "surfaces": ["python"], "extras": ["lite-gl", "full-rtx"]}
        parsed = core.manifest._load_requirements({"modules": [module]}, "requirements")
        self.assertEqual(parsed.modules[0].extras, ("full-rtx", "lite-gl"))
        for changes in ({"extras": ["FULL-RTX"]}, {"extras": ["full-rtx", "full-rtx"]}, {"surfaces": ["native_sdk"]}):
            with self.subTest(changes=changes), self.assertRaises(core.models.ExampleError):
                core.manifest._load_requirements({"modules": [{**module, **changes}]}, "requirements")

    def test_catalog_keeps_empty_and_forwarded_extras(self) -> None:
        """Expose declared feature names even when their dependencies are external or empty."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "source/libraries/demo/pyproject.toml"
            path.parent.mkdir(parents=True)
            path.write_text(
                '[project]\nname = "isaacsim-demo"\n'
                '[project.optional-dependencies]\nlite-gl = []\nfull-rtx = ["ovrtx==1"]\n'
                '[[tool.dynamic-metadata]]\nfield = "optional-dependencies"\nextra = "viewer"\n'
                'names = ["isaacsim-rendering[lite-gl]"]\n',
                encoding="utf-8",
            )
            project = core.catalog._read_wheel_packages(root)["isaacsim-demo"]
            self.assertEqual(
                project["optional_dependencies"],
                {"lite-gl": [], "full-rtx": [], "viewer": ["isaacsim-rendering[lite-gl]"]},
            )

    def test_package_versions_are_reused_only_within_a_command(self) -> None:
        """Read each distribution once, and discard the snapshot after an installation."""
        distributions = [mock.Mock(metadata={"Name": "Demo", "Version": "1.0"})]
        token = core.dependencies._PACKAGE_VERSIONS.set({})
        try:
            with mock.patch.object(importlib.metadata, "distributions", return_value=distributions) as discover:
                self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "1.0"})
                self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "1.0"})
                discover.assert_called_once()
                distributions[0].metadata["Version"] = "2.0"
                core.dependencies._invalidate_package_versions()
                self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "2.0"})
                self.assertEqual(discover.call_count, 2)
        finally:
            core.dependencies._PACKAGE_VERSIONS.reset(token)

    def test_python_override_options_and_recovery_preserve_experiment(self) -> None:
        """Accept overrides on every example action and retain them in recovery commands."""
        for action in ("build", "run", "test"):
            with self.subTest(action=action):
                request = example_request(
                    [
                        action,
                        "--build-root",
                        str(Path("build").resolve()),
                        "--python-override",
                        "alpha==1",
                        "--python-override",
                        "beta==2",
                        "--allow-incompatible-dependencies",
                        "demo",
                    ]
                )
                self.assertEqual(request.python_overrides, ("alpha==1", "beta==2"))
                self.assertTrue(request.allow_incompatible_dependencies)
        command = core.dependencies._dependency_build_command(request, "installed", (SimpleNamespace(id="demo"),))
        self.assertIn("--allow-incompatible-dependencies", command)
        self.assertEqual(command.count("--python-override"), 2)
        with self.assertRaisesRegex(ValueError, "requires --python-override"):
            example_request(["run", "--allow-incompatible-dependencies", "demo"])

    def test_python_overrides_replace_pins_and_include_transitive_packages(self) -> None:
        """One effective requirement contract serves local and workspace consumers."""
        first = self._make_example(Path("first"), "first", "demo==1")
        second = self._make_example(Path("second"), "second", "demo==2")
        overrides = core.manifest._parse_python_packages(["Demo==3", "Transitive_Package==4"])
        with patch_core("_load_collection", return_value=((first, second), ())):
            document = core.catalog._serialize_requirements(
                Path("examples"),
                ["first", "second"],
                allow_partial_series=True,
                action="build",
                dependency_config=core.manifest._DependencyConfig(overrides),
            )
        self.assertEqual(document["python_packages"], ["demo==3", "transitive-package==4"])
        self.assertEqual(
            [item["requirement"] for item in document["python_override_state"].values()], document["python_packages"]
        )
        self.assertNotIn("baseline_python_packages", document)
        with patch_core("_load_collection", return_value=((first,), ())):
            document = core.catalog._serialize_requirements(
                Path("examples"),
                ["first"],
                allow_partial_series=True,
                dependency_config=core.manifest._DependencyConfig(overrides, allow_incompatible=True),
            )
        self.assertEqual(document["baseline_python_packages"], ["demo==1"])
        self.assertEqual(document["python_override_state"]["demo"], {"requirement": "demo==3", "version": "3"})

    def test_python_override_wheel_identity_and_validation(self) -> None:
        """Validate named wheel references and detect rebuilt local wheel contents."""
        with tempfile.TemporaryDirectory() as directory:
            wheel = Path(directory) / "demo-2.0-py3-none-any.whl"
            wheel.write_bytes(b"first wheel contents")
            requirement = f"Demo @ {wheel.as_uri()}"
            overrides = core.manifest._parse_python_packages([requirement])
            self.assertEqual(overrides[0].version, "2.0")
            state = core.manifest._python_override_state(overrides)
            wheel.write_bytes(b"replacement wheel contents")
            replacement = core.manifest._parse_python_packages([requirement])
            self.assertNotEqual(state, core.manifest._python_override_state(replacement))
            for invalid in (
                "demo>=2",
                "demo==2.*",
                "demo[extra]==2",
                "isaacsim-common==2",
                "demo @ http://example.invalid/demo-2.0-py3-none-any.whl",
                "other @ https://example.invalid/demo-2.0-py3-none-any.whl",
            ):
                with self.subTest(invalid=invalid), self.assertRaises(core.models.ExampleError):
                    core.manifest._parse_python_packages([invalid])
            with (
                mock.patch.object(
                    importlib.metadata,
                    "distributions",
                    return_value=[SimpleNamespace(metadata={"Name": "demo"}, version="1")],
                ),
                self.assertRaises(core.models.ExampleError),
            ):
                core.dependencies._validate_installed_python_dependencies(overrides, None)

    def test_forced_source_overrides_replace_target_cleanly_and_check_once(self) -> None:
        """Keep baseline resolution while removing obsolete files and checking the final target."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            example = self._make_example(root, "demo", "demo==1")
            overrides = core.manifest._parse_python_packages(["demo==2", "transitive==3"])
            installs = []
            baseline_mtime_ns = 0

            def install(
                requirements: tuple, destination: Path, cwd: Path, environment: dict, config: object, **options: object
            ) -> None:
                nonlocal baseline_mtime_ns
                self.assertEqual(config.python_overrides, overrides)
                installs.append(options)
                self._publish_fake_distributions(requirements, destination, cwd, environment)
                if not options.get("no_deps"):
                    (destination / "obsolete.py").write_text("removed by replacement wheel")
                    baseline_mtime_ns = destination.stat().st_mtime_ns
                else:
                    # Reproduce metadata caching on filesystems with coarse timestamps.
                    os.utime(destination, ns=(baseline_mtime_ns, baseline_mtime_ns))

            with (
                patch_core("_install_python_dependencies", side_effect=install),
                patch_core("_run_checked", return_value=1) as check,
            ):
                config = core.manifest._DependencyConfig(overrides, allow_incompatible=True)
                prepared = core.dependencies._prepare_python_dependencies((example,), root / "build", config)
            self.assertEqual(
                installs,
                [{}, {"no_deps": True}],
            )
            check.assert_called_once()
            self.assertEqual(check.call_args.kwargs, {"allowed_returncodes": (0, 1)})
            self.assertFalse((prepared / "obsolete.py").exists())
            self.assertFalse((prepared / "demo-1.dist-info").exists())
            self.assertTrue((prepared / "demo-2.dist-info").is_dir())
            self.assertEqual(
                core.dependencies._require_python_dependencies((example,), root / "build", config), prepared
            )
            with self.assertRaises(core.models._DependencyBuildRequiredError):
                core.dependencies._require_python_dependencies(
                    (example,), root / "build", core.manifest._DependencyConfig(overrides)
                )

    def test_removing_override_only_dependencies_invalidates_native_build(self) -> None:
        """Require preparation when removing the last package, then discard its native consumers."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            example = self._make_example(root, "native", "demo==1")
            example = replace(
                example,
                requirements=replace(example.requirements, python_packages=()),
                build=core.manifest._BuildConfiguration(adapter="cmake"),
            )
            overrides = core.manifest._parse_python_packages(["demo==2"])
            with (
                patch_core("_install_python_dependencies", side_effect=self._publish_fake_distributions) as install,
                patch_core("_run_checked", return_value=0),
            ):
                target = core.dependencies._prepare_python_dependencies(
                    (example,), root / "build", core.manifest._DependencyConfig(overrides)
                )
            self.assertEqual(install.call_args.args[4].python_overrides, overrides)
            self.assertEqual(install.call_args.kwargs, {"no_deps": False})
            build_dir = root / "build/native"
            build_dir.mkdir()
            (build_dir / "CMakeCache.txt").write_text("old dependency path")
            with self.assertRaises(core.models._DependencyBuildRequiredError):
                core.dependencies._require_python_dependencies((example,), root / "build")
            self.assertIsNone(core.dependencies._prepare_python_dependencies((example,), root / "build"))
            self.assertFalse(target.exists())
            self.assertFalse(build_dir.exists())
            self.assertIsNone(core.dependencies._require_python_dependencies((example,), root / "build"))

    @staticmethod
    def _requirements(python_packages: list[str]) -> dict[str, object]:
        """Create a requirements table with external Python packages.

        Args:
            python_packages: PEP 508 requirement strings.

        Returns:
            Manifest requirements table.
        """
        return {
            "modules": [{"name": "isaacsim_common", "surfaces": ["python"]}],
            "python_packages": python_packages,
            "system": ["python"],
        }

    def _make_example(self, root: Path, example_id: str, package: str) -> object:
        """Create one Python example with an external package requirement.

        Args:
            root: Example source directory.
            example_id: Unique example identifier.
            package: Exact external package requirement.

        Returns:
            Parsed example definition.
        """
        requirements = core.manifest._load_requirements(self._requirements([package]), "requirements")
        return core.manifest._Example(
            id=example_id,
            title=example_id.title(),
            summary="Demo.",
            owners=("isaacsim.common.logging",),
            categories=(),
            topics=(),
            root=root,
            build=core.manifest._BuildConfiguration(adapter="none"),
            run=core.manifest._RunConfiguration(adapter="python", path=root / "main.py"),
            requirements=requirements,
            tests=(),
        )

    @staticmethod
    def _publish_fake_distributions(
        requirements: tuple[object, ...],
        destination: Path,
        _working_directory: Path,
        _environment: dict[str, str],
        _config: object = None,
        *,
        no_deps: bool = False,
    ) -> None:
        """Publish minimal distribution metadata for a mocked installation.

        Args:
            requirements: Resolved external package requirements.
            destination: Directory that receives the distribution metadata.
            _working_directory: Unused mocked installer working directory.
            _environment: Unused mocked installer environment.
            _config: Unused dependency settings.
            no_deps: Unused resolution flag.
        """
        for requirement in requirements:
            metadata_dir = destination / f"{requirement.name}-{requirement.version}.dist-info"
            metadata_dir.mkdir()
            metadata_dir.joinpath("METADATA").write_text(
                f"Metadata-Version: 2.1\nName: {requirement.name}\nVersion: {requirement.version}\n",
                encoding="utf-8",
            )
            payload = destination / f"{requirement.name}.py"
            payload.touch()
            metadata_dir.joinpath("RECORD").write_text(
                f"{payload.name},,\n{metadata_dir.name}/METADATA,,\n{metadata_dir.name}/RECORD,,\n",
                encoding="utf-8",
            )

    def test_load_requirements_accepts_and_sorts_exact_pep508_pins(self) -> None:
        """Accept exact pins and normalize their distribution names."""
        requirements = core.manifest._load_requirements(
            self._requirements(["Transitions == 0.9.3", "typing_extensions==4.15.0"]), "requirements"
        )

        self.assertEqual(
            [requirement.specifier for requirement in requirements.python_packages],
            ["transitions==0.9.3", "typing-extensions==4.15.0"],
        )

    def test_load_requirements_rejects_unsupported_pep508_features(self) -> None:
        """Reject non-exact, conditional, extra, direct, and malformed requirements."""
        cases = {
            "range": "demo>=1.0",
            "wildcard": "demo==1.*",
            "marker": 'demo==1.0; python_version > "3.11"',
            "extra": "demo[feature]==1.0",
            "url": "demo @ https://example.invalid/demo.whl",
            "malformed": "not a requirement ==",
        }
        for name, requirement in cases.items():
            with self.subTest(name=name), self.assertRaises(core.models.ExampleError):
                core.manifest._load_requirements(self._requirements([requirement]), "requirements")

    def test_load_requirements_rejects_duplicate_normalized_names(self) -> None:
        """Reject spelling variants of the same distribution name."""
        with self.assertRaisesRegex(core.models.ExampleError, "duplicate distribution"):
            core.manifest._load_requirements(
                self._requirements(["demo-package==1.0", "demo_package==1.0"]), "requirements"
            )

    def test_load_requirements_rejects_isaac_distribution_as_external(self) -> None:
        """Keep Isaac Sim distributions in the version-matched module contract."""
        with self.assertRaisesRegex(core.models.ExampleError, "through requirements.modules"):
            core.manifest._load_requirements(self._requirements(["isaacsim-common==7.0.0"]), "requirements")

    def test_validate_requirement_coherence_requires_python_execution(self) -> None:
        """Reject external packages on a native-only example."""
        requirements = core.manifest._load_requirements(self._requirements(["demo==1.0"]), "requirements")

        with self.assertRaisesRegex(core.models.ExampleError, "without a Python run adapter"):
            core.manifest._validate_requirement_coherence(
                core.manifest._BuildConfiguration(adapter="none"),
                core.manifest._RunConfiguration(adapter="executable", target="demo"),
                requirements,
                "isaacsim.toml",
            )

    def test_collect_python_packages_accepts_equivalent_versions(self) -> None:
        """Choose equivalent PEP 440 spellings independently of example order."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            examples = (
                self._make_example(root, "first", "demo-package==1.0.0"),
                self._make_example(root, "second", "demo-package==1.0"),
            )

            forward = core.manifest._collect_python_packages(examples)
            reverse = core.manifest._collect_python_packages(tuple(reversed(examples)))

            self.assertEqual(forward, reverse)
            self.assertEqual([requirement.specifier for requirement in forward], ["demo-package==1.0"])

    def test_test_environment_rejects_bytecode_override_case_insensitively(self) -> None:
        """Keep tests from enabling bytecode generation."""
        with self.assertRaisesRegex(core.models.ExampleError, "must not override PYTHONDONTWRITEBYTECODE"):
            core.manifest._load_test_configurations(
                [{"name": "default", "environment": {"pythondontwritebytecode": "0"}}],
                Path(),
                core.manifest._RunConfiguration(adapter="python", path=Path("main.py")),
                "isaacsim.toml.test",
            )

    def test_test_environment_appends_both_helper_directories(self) -> None:
        """Run test helpers without shadowing installed packages or user overrides."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            example = self._make_example(root, "sample", "demo==1.0")
            (root / "dependencies").mkdir()
            test = core.manifest._load_test_configurations(
                [{"name": "smoke", "environment": {"PYTHONPATH": str(root / "user")}}],
                root,
                example.run,
                "example.test",
            )[0]
            with patch_core("_run_captured") as run:
                run.return_value = SimpleNamespace(stdout="", stderr="", timed_out=False, returncode=0)
                core.execution._test_example(
                    example, test, root / "build", core.models._RuntimeContext({"sample": root / "dependencies"}, None)
                )
            environment = run.call_args.args[2]
            self.assertEqual(
                environment["PYTHONPATH"].split(os.pathsep),
                [
                    str(root / "dependencies"),
                    str(root / "user"),
                ],
            )

    @staticmethod
    def _write_test_wheel(directory: Path, name: str, requires: tuple[str, ...] = ()) -> Path:
        """Create an offline pure-Python wheel with optional runtime dependencies.

        Args:
            directory: Directory receiving the wheel.
            name: Underscore-normalized package name.
            requires: Dependency declarations for its metadata.

        Returns:
            Path to the generated wheel.
        """
        directory.mkdir(exist_ok=True)
        wheel = directory / f"{name}-1.0-py3-none-any.whl"
        metadata = f"{name}-1.0.dist-info"
        with zipfile.ZipFile(wheel, "w") as archive:
            archive.writestr(f"{name}.py", "VALUE = 1\n")
            archive.writestr(
                f"{metadata}/METADATA",
                f"Metadata-Version: 2.1\nName: {name.replace('_', '-')}\nVersion: 1.0\n"
                + "".join(f"Requires-Dist: {requirement}\n" for requirement in requires),
            )
            archive.writestr(
                f"{metadata}/WHEEL",
                "Wheel-Version: 1.0\nGenerator: tests\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
            )
            archive.writestr(f"{metadata}/RECORD", "")
        return wheel

    def test_developer_dependencies_reuse_ambient_transitive_packages_offline(self) -> None:
        """Install only the missing wheel, even when it depends on an unavailable runtime wheel."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ambient = root / "runtime"
            ambient.mkdir()
            runtime = core.manifest._PythonPackageRequirement("isaac-test-runtime", "1.0")
            self._publish_fake_distributions((runtime,), ambient, root, {})
            (ambient / "isaac-test-runtime-1.0.dist-info").rename(ambient / "isaac_test_runtime-1.0.dist-info")
            wheels = root / "wheels"
            self._write_test_wheel(wheels, "isaac_test_extra", ("isaac-test-runtime==1.0",))
            environment = os.environ.copy()
            environment.update(
                PIP_NO_INDEX="1",
                PIP_FIND_LINKS=str(wheels),
                PIP_CONFIG_FILE=os.devnull,
                PYTHONPATH=str(ambient),
                PYTHONNOUSERSITE="1",
                PYTHONDONTWRITEBYTECODE="1",
            )
            examples = (
                self._make_example(root, "runtime", "isaac-test-runtime==1.0"),
                self._make_example(root, "extra", "isaac-test-extra==1.0"),
            )
            config = core.manifest._DependencyConfig(reuse_environment=True)
            with (
                mock.patch.dict(os.environ, environment, clear=True),
                patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                patch_core("_pip_check", return_value=0),
            ):
                prepared = core.dependencies._prepare_python_dependencies(examples, root / "build", config)
                self.assertEqual(
                    core.dependencies._require_python_dependencies(examples, root / "build", config), prepared
                )
                self.assertTrue((prepared / "isaac_test_extra.py").is_file())
                self.assertFalse(list(prepared.glob("*runtime*")))
                self.assertTrue((ambient / "isaac-test-runtime.py").is_file())
                with patch_core("_install_python_dependencies") as installer:
                    self.assertEqual(
                        core.dependencies._prepare_python_dependencies(examples, root / "build", config), prepared
                    )
                installer.assert_not_called()
                metadata_path = ambient / "isaac_test_runtime-1.0.dist-info" / "METADATA"
                metadata_path.write_text("Metadata-Version: 2.1\nName: isaac-test-runtime\nVersion: 2.0\n")
                importlib.invalidate_caches()
                with self.assertRaises(core.models.ExampleError):
                    core.dependencies._require_python_dependencies(examples, root / "build", config)

    def test_developer_dependencies_accept_fully_provided_runtime_offline(self) -> None:
        """Do not fetch or copy requirements already supplied by the selected runtime."""
        for version in ("1.0", "1.0+cpu"):
            with self.subTest(version=version), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                ambient = root / "runtime"
                ambient.mkdir()
                requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", version)
                self._publish_fake_distributions((requirement,), ambient, root, {})
                (ambient / f"isaac-test-runtime-{version}.dist-info").rename(
                    ambient / f"isaac_test_runtime-{version}.dist-info"
                )
                example = self._make_example(root, "runtime", "isaac-test-runtime==1.0")
                config = core.manifest._DependencyConfig(reuse_environment=True)
                with (
                    mock.patch.dict(
                        os.environ,
                        {"PIP_NO_INDEX": "1", "PIP_FIND_LINKS": "", "PYTHONPATH": str(ambient)},
                    ),
                    patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                    patch_core("_pip_check", return_value=0),
                ):
                    prepared = core.dependencies._prepare_python_dependencies((example,), root / "build", config)
                    core.dependencies._require_python_dependencies((example,), root / "build", config)
                if prepared is not None:
                    self.assertFalse(list(prepared.glob("*.dist-info")))

    def test_developer_dependencies_reject_runtime_version_mismatch(self) -> None:
        """Keep a conflicting example requirement from replacing a runtime dependency."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ambient = root / "runtime"
            ambient.mkdir()
            requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", "1.0")
            self._publish_fake_distributions((requirement,), ambient, root, {})
            (ambient / "isaac-test-runtime-1.0.dist-info").rename(ambient / "isaac_test_runtime-1.0.dist-info")
            example = self._make_example(root, "runtime", "isaac-test-runtime==2.0")
            with (
                mock.patch.dict(
                    os.environ,
                    {"PIP_NO_INDEX": "1", "PIP_FIND_LINKS": "", "PYTHONPATH": str(ambient)},
                ),
                patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                self.assertRaises(core.models.ExampleError),
            ):
                core.dependencies._prepare_python_dependencies(
                    (example,), root / "build", core.manifest._DependencyConfig(reuse_environment=True)
                )
            self.assertFalse((root / "build" / core.models.PYTHON_DEPENDENCY_DIRECTORY).exists())

    def test_developer_dependencies_preserve_same_version_wheel_override(self) -> None:
        """Publish an explicitly rebuilt wheel even when the runtime has the same version."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ambient = root / "runtime"
            ambient.mkdir()
            requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", "1.0")
            self._publish_fake_distributions((requirement,), ambient, root, {})
            (ambient / "isaac-test-runtime-1.0.dist-info").rename(ambient / "isaac_test_runtime-1.0.dist-info")
            wheel = self._write_test_wheel(root / "wheels", "isaac_test_runtime")
            override = core.manifest._parse_python_packages([f"isaac-test-runtime @ {wheel.as_uri()}"])
            example = self._make_example(root, "runtime", "isaac-test-runtime==1.0")
            config = core.manifest._DependencyConfig(override, reuse_environment=True)
            with (
                mock.patch.dict(
                    os.environ,
                    {"PIP_NO_INDEX": "1", "PIP_FIND_LINKS": "", "PYTHONPATH": str(ambient)},
                ),
                patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                patch_core("_pip_check", return_value=0),
            ):
                prepared = core.dependencies._prepare_python_dependencies((example,), root / "build", config)
                self.assertEqual((prepared / "isaac_test_runtime.py").read_text(), "VALUE = 1\n")
                core.dependencies._require_python_dependencies((example,), root / "build", config)
                (prepared / "isaac_test_runtime.py").unlink()
                shutil.rmtree(prepared / "isaac_test_runtime-1.0.dist-info")
                importlib.invalidate_caches()
                self.assertTrue((prepared / core.models.DEPENDENCY_STATE_FILE).is_file())
                with self.assertRaises(core.models._DependencyBuildRequiredError):
                    core.dependencies._require_python_dependencies((example,), root / "build", config)
                rebuilt = core.dependencies._prepare_python_dependencies((example,), root / "build", config)
                self.assertEqual(rebuilt, prepared)
                self.assertEqual((rebuilt / "isaac_test_runtime.py").read_text(), "VALUE = 1\n")
                core.dependencies._require_python_dependencies((example,), root / "build", config)
            self.assertEqual((ambient / "isaac-test-runtime.py").read_text(), "")

    def test_developer_check_recognizes_prepared_runtime_dependency_overlay(self) -> None:
        """Report examples as runnable after developer preparation reused their runtime packages."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ambient = root / "runtime"
            ambient.mkdir()
            requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", "1.0")
            self._publish_fake_distributions((requirement,), ambient, root, {})
            example = self._make_example(root, "runtime", "isaac-test-runtime==1.0")
            (root / "main.py").write_text("pass\n")
            build_root = root / "build"
            repository_root = REPOSITORY_ROOT
            library_build_dir = repository_root / "_build" / "isaacsim-libraries-release"
            build = SimpleNamespace(
                library_build_dir=library_build_dir,
                python=Path(sys.executable),
                artifact_digest="sdk-digest",
            )
            output = io.StringIO()
            with (
                patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                patch_core("_pip_check", return_value=0),
            ):
                core.dependencies._prepare_python_dependencies(
                    (example,),
                    build_root,
                    core.build._developer_dependency_config(
                        repository_root, core.manifest._DependencyConfig(), (example,)
                    ),
                )
                request = core.models.ExampleRequest(
                    "check", str(repository_root), environment="dev", build_root=str(build_root)
                )
                with (
                    mock.patch.dict(os.environ, {core.models.DEVELOPER_ENVIRONMENT_VARIABLE: str(library_build_dir)}),
                    patch_core("_developer_environment_lock"),
                    patch_core("_read_developer_build", return_value=build),
                    patch_core("_load_collection", return_value=((example,), ())),
                    contextlib.redirect_stdout(output),
                ):
                    self.assertEqual(execute(request), 0)
            status = json.loads(output.getvalue())
            self.assertTrue(status["ready"])
            self.assertEqual(status["runnable_examples"], ["runtime"])

    def test_developer_mixed_platform_test_prepares_only_supported_examples(self) -> None:
        """Skip dependency preparation for unsupported examples in a mixed test selection."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            supported = replace(
                self._make_example(root, "supported", "demo==1"), tests=(SimpleNamespace(name="smoke"),)
            )
            unsupported = replace(
                self._make_example(root, "unsupported", "other==1"), tests=(SimpleNamespace(name="smoke"),)
            )
            build = mock.Mock(library_build_dir=root, artifact_digest="sdk")
            request = core.models.ExampleRequest(
                "test", str(REPOSITORY_ROOT), environment="dev", build_root=str(root / "build")
            )
            with (
                patch_core("_enter_developer_environment", return_value=(None, False)),
                patch_core("_read_developer_build", return_value=build),
                patch_core("_developer_environment_is_active", return_value=True),
                patch_core("_load_collection", return_value=((supported, unsupported), ())),
                patch_core(
                    "_platform_unavailable_reason",
                    side_effect=lambda example, *_: "unsupported" if example.id == "unsupported" else None,
                ),
                patch_core("_prepare_dependencies", return_value=core.models._RuntimeContext({}, None)) as prepare,
                patch_core("_test_selected", return_value=0) as test_selected,
            ):
                self.assertEqual(execute(request), 0)
            self.assertEqual(prepare.call_args.kwargs["selected_examples"], (supported,))
            self.assertEqual(len(test_selected.call_args.args[2]), 2)

    def test_developer_dependencies_use_separate_overlay(self) -> None:
        """Keep installed overlays separate and do not copy runtime distributions into developer overlays."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ambient = root / "runtime"
            ambient.mkdir()
            requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", "1.0")
            self._publish_fake_distributions((requirement,), ambient, root, {})
            example = self._make_example(root, "runtime", "isaac-test-runtime==1.0")
            with (
                patch_core("_ambient_python_paths", return_value=[str(ambient)]),
                patch_core("_pip_check", return_value=0),
            ):
                with patch_core("_install_python_dependencies", side_effect=self._publish_fake_distributions):
                    old = core.dependencies._prepare_python_dependencies((example,), root / "build")
                prepared = core.dependencies._prepare_python_dependencies(
                    (example,), root / "build", core.manifest._DependencyConfig(reuse_environment=True)
                )
                self.assertNotEqual(prepared, old)
                self.assertTrue(list(old.glob("*.dist-info")))
                self.assertFalse(list(prepared.glob("*.dist-info")))
                self.assertTrue((ambient / "isaac-test-runtime.py").is_file())

    def test_combined_dependencies_use_overlay_then_first_runtime_distribution(self) -> None:
        """Validate the versions imports actually see when multiple prefixes contain a package."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            paths = {name: root / name for name in ("overlay", "first", "second")}
            for name, version in (("first", "1.0"), ("second", "2.0")):
                paths[name].mkdir()
                requirement = core.manifest._PythonPackageRequirement("isaac-test-runtime", version)
                self._publish_fake_distributions((requirement,), paths[name], root, {})
            paths["overlay"].mkdir()
            requirements = (core.manifest._PythonPackageRequirement("isaac-test-runtime", "2.0"),)
            with patch_core("_ambient_python_paths", return_value=[str(paths["first"]), str(paths["second"])]):
                with self.assertRaises(core.models.ExampleError):
                    core.dependencies._validate_installed_python_dependencies(
                        requirements, paths["overlay"], reuse_environment=True
                    )
                self._publish_fake_distributions(requirements, paths["overlay"], root, {})
                importlib.invalidate_caches()
                core.dependencies._validate_installed_python_dependencies(
                    requirements, paths["overlay"], reuse_environment=True
                )

    def test_prepare_python_dependencies_installs_union_into_shared_directory(self) -> None:
        """Install the collection's requirement union into one shared directory."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()

            examples = (
                self._make_example(example_root, "first", "zebra-package==2.0"),
                self._make_example(example_root, "second", "alpha-package==1.0"),
            )
            build_root = root / "build"
            installed_python_path = str(root / "installed" / "isaac")

            with (
                mock.patch.dict(os.environ, {"PYTHONPATH": installed_python_path}),
                mock.patch.object(importlib.util, "find_spec", return_value=object()),
                patch_core(
                    "_install_python_dependencies",
                    side_effect=self._publish_fake_distributions,
                ) as install_dependencies,
                patch_core("_run_checked") as run_checked,
            ):
                prepared = core.dependencies._prepare_python_dependencies(examples, build_root)
                required = core.dependencies._require_python_dependencies(examples, build_root)

            self.assertEqual(prepared, required)
            self.assertEqual(prepared, build_root / core.models.PYTHON_DEPENDENCY_DIRECTORY)
            install_dependencies.assert_called_once()
            installed_requirements = install_dependencies.call_args.args[0]
            self.assertEqual(
                [requirement.specifier for requirement in installed_requirements],
                ["alpha-package==1.0", "zebra-package==2.0"],
            )
            self.assertNotIn("PYTHONPATH", install_dependencies.call_args.args[3])
            run_checked.assert_called_once()
            check_environment = run_checked.call_args.args[2]
            self.assertEqual(check_environment["PYTHONPATH"].split(os.pathsep)[1], installed_python_path)
            for example in examples:
                runtime_environment = core.build._create_runtime_environment(
                    example,
                    build_root / example.id,
                    prepared,
                    {"PYTHONPATH": str(root / "test-packages")},
                )
                self.assertEqual(
                    runtime_environment["PYTHONPATH"].split(os.pathsep),
                    [str(prepared), str(root / "test-packages")],
                )

    def test_remove_dependency_tree_handles_legacy_and_corrupt_targets(self) -> None:
        """Remove a legacy read-only tree or a regular file at the target path."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            dependency_dir = root / "python-dependencies"
            package_dir = dependency_dir / "key" / "package"
            package_dir.mkdir(parents=True)
            (package_dir / "dependency.py").touch()
            package_dir.chmod(stat.S_IMODE(package_dir.stat().st_mode) & ~0o222)

            core.dependencies._remove_dependency_tree(dependency_dir)
            dependency_dir.touch()
            core.dependencies._remove_dependency_tree(dependency_dir)

            self.assertFalse(dependency_dir.exists())

    @unittest.skipIf(os.name == "nt", "Creating an unprivileged symlink is not portable on Windows")
    def test_remove_dependency_tree_does_not_chmod_symlink_target(self) -> None:
        """Remove a nested symlink without changing its external target."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            target = root / "keep.py"
            target.touch(mode=0o400)
            dependency_dir = root / "python-dependencies"
            dependency_dir.mkdir()
            (dependency_dir / "redirect.py").symlink_to(target)
            dependency_dir.chmod(0o500)

            core.dependencies._remove_dependency_tree(dependency_dir)

            self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o400)

    def test_install_python_dependencies_uses_declared_union(self) -> None:
        """Preserve ambient pins except explicit overrides in regular and forced installs."""
        requirements = (
            core.manifest._PythonPackageRequirement(name="alpha-package", version="1.0"),
            core.manifest._PythonPackageRequirement(name="zebra-package", version="2.0"),
        )
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            distributions = [
                mock.Mock(metadata={"Name": "packaging"}, version="23.2"),
                mock.Mock(metadata={"Name": "Zebra_Package"}, version="1.0"),
            ]

            def check_constraints(command: list[str], working_directory: Path, environment: dict[str, str]) -> None:
                constraints = Path(command[command.index("--constraint") + 1])
                expected = "packaging==23.2\n" + ("" if override_names else "zebra-package==1.0\n")
                self.assertEqual(constraints.read_text(), expected)
                self.assertEqual(command[-2:], ["alpha-package==1.0", "zebra-package==2.0"])
                self.assertIn("--no-compile", command)
                self.assertEqual("--no-deps" in command, no_deps)
                self.assertEqual(working_directory, root)
                self.assertEqual(environment, {"SAFE": "1"})

            for override_names, no_deps in (
                (frozenset(), False),
                (frozenset({"zebra-package"}), False),
                (frozenset({"zebra-package"}), True),
            ):
                with (
                    self.subTest(override_names=override_names, no_deps=no_deps),
                    patch_core("_run_checked", side_effect=check_constraints) as run_checked,
                    mock.patch.object(importlib.metadata, "distributions", return_value=distributions),
                ):
                    core.dependencies._install_python_dependencies(
                        requirements,
                        root / "destination",
                        root,
                        {"SAFE": "1"},
                        core.manifest._DependencyConfig(
                            tuple(core.manifest._PythonPackageRequirement(name, "2.0") for name in override_names)
                        ),
                        no_deps=no_deps,
                    )
                run_checked.assert_called_once()
            self.assertEqual(list(root.iterdir()), [])

    def test_require_python_dependencies_never_installs_missing_target(self) -> None:
        """Require a build before runtime instead of invoking pip."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()
            example = self._make_example(example_root, "demo", "demo-package==1.2.3")

            with (
                patch_core("_run_checked") as run_checked,
                self.assertRaisesRegex(core.models.ExampleError, "dependencies are not built"),
            ):
                core.dependencies._require_python_dependencies((example,), root / "build")
            run_checked.assert_not_called()

    def test_require_python_dependencies_rejects_incomplete_target(self) -> None:
        """Reject a matching state marker when its declared distribution is missing."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example = self._make_example(root, "demo", "demo-package==1.0")
            requirements = core.manifest._collect_python_packages((example,))
            dependency_dir = root / "build" / core.models.PYTHON_DEPENDENCY_DIRECTORY
            dependency_dir.mkdir(parents=True)
            dependency_dir.joinpath(core.models.DEPENDENCY_STATE_FILE).write_text(
                json.dumps(core.dependencies._python_dependency_state(requirements)), encoding="utf-8"
            )

            with self.assertRaisesRegex(core.models.ExampleError, "dependencies are invalid"):
                core.dependencies._require_python_dependencies((example,), root / "build")

    def test_prepare_python_dependencies_reuses_previous_install(self) -> None:
        """Keep valid packages and generated caches during repeated builds."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()
            example = self._make_example(example_root, "demo", "demo-package==1.0")
            with (
                mock.patch.object(importlib.util, "find_spec", return_value=object()),
                patch_core(
                    "_install_python_dependencies",
                    side_effect=self._publish_fake_distributions,
                ) as install_dependencies,
                patch_core("_run_checked"),
            ):
                first = core.dependencies._prepare_python_dependencies((example,), root / "build")
                (first / "generated-cache").touch()
                second = core.dependencies._prepare_python_dependencies((example,), root / "build")

            self.assertEqual(first, second)
            self.assertEqual(install_dependencies.call_count, 1)
            self.assertTrue((second / "generated-cache").exists())
            self.assertEqual(list((root / "build").iterdir()), [second])

    def test_prepare_python_dependencies_refreshes_stale_or_incomplete_install(self) -> None:
        """Repair missing files, changed requirements, and explicitly refreshed installations."""
        for reason in ("refresh", "requirements", "payload", "metadata", "record", "pip-check"):
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as temporary_directory:
                root = Path(temporary_directory)
                example = self._make_example(root, "demo", "demo-package==1.0")
                with (
                    mock.patch.object(importlib.util, "find_spec", return_value=object()),
                    patch_core("_install_python_dependencies", side_effect=self._publish_fake_distributions) as install,
                    patch_core("_run_checked") as run,
                ):
                    first = core.dependencies._prepare_python_dependencies((example,), root / "build")
                    (first / "generated-cache").touch()
                    if reason == "requirements":
                        example = self._make_example(root, "demo", "demo-package==2.0")
                    elif reason == "payload":
                        (first / "demo-package.py").unlink()
                    elif reason in ("metadata", "record"):
                        (first / "demo-package-1.0.dist-info" / reason.upper()).unlink()
                    elif reason == "pip-check":
                        run.side_effect = [subprocess.CalledProcessError(1, ["pip", "check"]), None]
                    second = core.dependencies._prepare_python_dependencies(
                        (example,), root / "build", refresh=reason == "refresh"
                    )
                self.assertEqual(install.call_count, 2)
                self.assertFalse((second / "generated-cache").exists())

    def test_prepare_python_dependencies_restores_previous_install_on_publish_failure(self) -> None:
        """Keep the previous shared directory when publishing its replacement fails."""
        failures = (
            (OSError("injected publication failure"), False, core.models.ExampleError),
            (KeyboardInterrupt("injected backup interruption"), True, KeyboardInterrupt),
        )
        for failure, interrupt_after_backup, expected_error in failures:
            with self.subTest(failure=type(failure).__name__), tempfile.TemporaryDirectory() as temporary_directory:
                root = Path(temporary_directory)
                build_root = root / "build"
                dependency_dir = build_root / core.models.PYTHON_DEPENDENCY_DIRECTORY
                dependency_dir.mkdir(parents=True)
                previous_file = dependency_dir / "previous.txt"
                previous_file.write_text("keep", encoding="utf-8")
                example = self._make_example(root, "demo", "demo-package==1.0")
                real_rename = Path.rename

                def fail_staging_publish(source: Path, target: Path) -> Path:
                    if interrupt_after_backup:
                        result = real_rename(source, target)
                        if source == dependency_dir:
                            raise failure
                        return result
                    if source.joinpath(core.models.DEPENDENCY_STATE_FILE).is_file():
                        raise failure
                    return real_rename(source, target)

                with (
                    mock.patch.object(importlib.util, "find_spec", return_value=object()),
                    patch_core(
                        "_install_python_dependencies",
                        side_effect=self._publish_fake_distributions,
                    ),
                    patch_core("_run_checked"),
                    mock.patch.object(Path, "rename", autospec=True, side_effect=fail_staging_publish),
                    self.assertRaisesRegex(expected_error, str(failure)),
                ):
                    core.dependencies._prepare_python_dependencies((example,), build_root)

                self.assertEqual(previous_file.read_text(encoding="utf-8"), "keep")
                self.assertEqual(list(build_root.iterdir()), [dependency_dir])

    def test_installed_dependencies_accept_matching_local_build(self) -> None:
        """Use requirement semantics while rejecting incompatible installed versions."""
        requirement = core.manifest._PythonPackageRequirement(name="demo", version="1.0")
        for version in ("1.0+cuda", "1.1"):
            with (
                self.subTest(version=version),
                mock.patch.object(
                    importlib.metadata,
                    "distributions",
                    return_value=[SimpleNamespace(metadata={"Name": "demo"}, version=version)],
                ),
            ):
                if version == "1.0+cuda":
                    core.dependencies._validate_installed_python_dependencies((requirement,), None)
                else:
                    with self.assertRaises(core.models.ExampleError):
                        core.dependencies._validate_installed_python_dependencies((requirement,), None)

    def test_prepare_python_dependencies_rejects_dry_run_without_install(self) -> None:
        """Do not publish a marker when pip reports success without installing packages."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()
            example = self._make_example(example_root, "demo", "demo-package==1.0")
            with (
                mock.patch.dict(os.environ, {"PIP_DRY_RUN": "1"}),
                mock.patch.object(importlib.util, "find_spec", return_value=object()),
                patch_core("_install_python_dependencies") as install_dependencies,
                patch_core("_run_checked") as run_checked,
                self.assertRaisesRegex(core.models.ExampleError, "did not produce demo-package==1.0"),
            ):
                core.dependencies._prepare_python_dependencies((example,), root / "build")

            self.assertEqual(install_dependencies.call_args.args[3]["PIP_DRY_RUN"], "1")
            run_checked.assert_not_called()
            self.assertFalse((root / "build" / core.models.PYTHON_DEPENDENCY_DIRECTORY).exists())

    def test_prepare_python_dependencies_requires_pip(self) -> None:
        """Report a clear build-time error when pip is unavailable."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()
            example = self._make_example(example_root, "demo", "demo-package==1.0")
            with (
                mock.patch.object(importlib.util, "find_spec", return_value=None),
                self.assertRaisesRegex(core.models.ExampleError, "requires pip"),
            ):
                core.dependencies._prepare_python_dependencies((example,), root / "build")

    def test_require_python_dependencies_does_not_need_pip(self) -> None:
        """Consume a transferred target without invoking or probing pip."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example_root = root / "example"
            example_root.mkdir()
            example = self._make_example(example_root, "demo", "portable-demo-package==1.0")
            with (
                mock.patch.object(importlib.util, "find_spec", return_value=object()),
                patch_core(
                    "_install_python_dependencies",
                    side_effect=self._publish_fake_distributions,
                ),
                patch_core("_run_checked"),
            ):
                prepared = core.dependencies._prepare_python_dependencies((example,), root / "build")

            with (
                mock.patch.object(sys, "executable", "/different/consumer/python"),
                mock.patch.dict(os.environ, {}, clear=True),
                mock.patch.object(importlib.util, "find_spec", return_value=None) as find_spec,
            ):
                required = core.dependencies._require_python_dependencies((example,), root / "build")

            self.assertEqual(required, prepared)
            find_spec.assert_not_called()

    def test_ambient_paths_reject_relative_pythonpath_entries(self) -> None:
        """Avoid validating relative paths against a different child working directory."""
        with (
            mock.patch.dict(os.environ, {"PYTHONPATH": "relative/packages"}),
            self.assertRaisesRegex(core.models.ExampleError, "PYTHONPATH entries must be absolute"),
        ):
            core.dependencies._ambient_python_paths()

    def test_dependency_state_rejects_different_requirements(self) -> None:
        """Reject a shared target prepared for a different requirement union."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            dependency_dir = Path(temporary_directory)
            expected_state = {"schema_version": 1, "requirements": ["demo==1.0"]}
            state = {"schema_version": 1, "requirements": ["demo==2.0"]}
            (dependency_dir / core.models.DEPENDENCY_STATE_FILE).write_text(json.dumps(state), encoding="utf-8")

            self.assertFalse(core.dependencies._dependency_state_matches(dependency_dir, expected_state))

    def test_dependency_state_ignores_compatible_tag_list_variation(self) -> None:
        """Accept compatible runtimes whose ordered wheel tag lists differ."""
        requirements = (core.manifest._PythonPackageRequirement(name="demo", version="1.0"),)
        with (
            patch_core(
                "sys_tags",
                return_value=iter(
                    (
                        SimpleNamespace(interpreter="cp312", abi="cp312", platform="manylinux_2_17_x86_64"),
                        SimpleNamespace(interpreter="cp312", abi="abi3", platform="manylinux_2_17_x86_64"),
                    )
                ),
            ),
            mock.patch.object(sysconfig, "get_platform", return_value="linux-x86_64"),
        ):
            first = core.dependencies._python_dependency_state(requirements)
        with (
            patch_core(
                "sys_tags",
                return_value=iter(
                    (
                        SimpleNamespace(interpreter="cp312", abi="cp312", platform="manylinux_2_39_x86_64"),
                        SimpleNamespace(interpreter="cp312", abi="abi3", platform="manylinux_2_39_x86_64"),
                        SimpleNamespace(interpreter="py3", abi="none", platform="any"),
                    )
                ),
            ),
            mock.patch.object(sysconfig, "get_platform", return_value="linux-x86_64"),
        ):
            second = core.dependencies._python_dependency_state(requirements)

        self.assertEqual(first, second)

    def test_dependency_state_changes_with_abi_or_platform(self) -> None:
        """Reject a transferred dependency directory built for another Python ABI or platform."""
        requirements = (core.manifest._PythonPackageRequirement(name="demo", version="1.0"),)
        with (
            patch_core("sys_tags", return_value=iter((SimpleNamespace(abi="cp312"),))),
            mock.patch.object(sysconfig, "get_platform", return_value="linux-x86_64"),
        ):
            expected = core.dependencies._python_dependency_state(requirements)
        with (
            patch_core("sys_tags", return_value=iter((SimpleNamespace(abi="cp312t"),))),
            mock.patch.object(sysconfig, "get_platform", return_value="linux-x86_64"),
        ):
            different_abi = core.dependencies._python_dependency_state(requirements)
        with (
            patch_core("sys_tags", return_value=iter((SimpleNamespace(abi="cp312"),))),
            mock.patch.object(sysconfig, "get_platform", return_value="win-amd64"),
        ):
            different_platform = core.dependencies._python_dependency_state(requirements)

        self.assertNotEqual(expected, different_abi)
        self.assertNotEqual(expected, different_platform)

    def test_external_closure_rejects_transitive_isaac_distributions(self) -> None:
        """Do not let an external dependency shadow an installed Isaac distribution."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            metadata_dir = Path(temporary_directory) / "isaacsim_common-7.0.dist-info"
            metadata_dir.mkdir()
            metadata_dir.joinpath("METADATA").write_text(
                "Metadata-Version: 2.1\nName: isaacsim-common\nVersion: 7.0\n",
                encoding="utf-8",
            )

            with self.assertRaisesRegex(core.models.ExampleError, "contains Isaac Sim distribution"):
                core.dependencies._validate_external_distributions(Path(temporary_directory))

    def test_external_closure_ignores_disabled_user_site_distributions(self) -> None:
        """Do not report conflicts from user-site packages hidden from example children."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            overlay = root / "overlay"
            user_site = root / "user-site"
            for directory, version in ((overlay, "2.0"), (user_site, "1.0")):
                metadata_dir = directory / f"demo-{version}.dist-info"
                metadata_dir.mkdir(parents=True)
                metadata_dir.joinpath("METADATA").write_text(
                    f"Metadata-Version: 2.1\nName: demo\nVersion: {version}\n",
                    encoding="utf-8",
                )

            with (
                mock.patch.object(sys, "path", [str(user_site)]),
                mock.patch.object(site, "getusersitepackages", return_value=str(user_site)),
                mock.patch.dict(os.environ, {"PYTHONPATH": ""}),
            ):
                core.dependencies._validate_external_distributions(overlay)
                with (
                    mock.patch.dict(os.environ, {"PYTHONPATH": str(user_site)}),
                    self.assertRaisesRegex(
                        core.models.ExampleError,
                        "demo==1.0 provided by the active Isaac Sim environment.*relevant isaacsim.toml requirement",
                    ),
                ):
                    core.dependencies._validate_external_distributions(overlay)

    def test_external_closure_uses_first_ambient_distribution(self) -> None:
        """Match Python's first-path-wins import precedence for duplicate distributions."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            paths = {name: root / name for name in ("overlay", "first", "second")}
            for name, version in (("overlay", "2.0"), ("first", "1.0"), ("second", "2.0")):
                metadata_dir = paths[name] / f"demo-{version}.dist-info"
                metadata_dir.mkdir(parents=True)
                metadata_dir.joinpath("METADATA").write_text(
                    f"Metadata-Version: 2.1\nName: demo\nVersion: {version}\n",
                    encoding="utf-8",
                )

            with (
                mock.patch.object(sys, "path", [str(paths["first"]), str(paths["second"])]),
                mock.patch.dict(os.environ, {"PYTHONPATH": ""}),
                self.assertRaisesRegex(
                    core.models.ExampleError,
                    "demo==1.0 provided by the active Isaac Sim environment.*relevant isaacsim.toml requirement",
                ),
            ):
                core.dependencies._validate_external_distributions(paths["overlay"])


class CppPackageRequirementTests(unittest.TestCase):
    """Test external C++ package parsing and Pixi preparation."""

    def test_find_pixi_uses_the_shared_bootstrap_without_host_lookup(self) -> None:
        """Bootstrap in the build root and translate failures without searching the host PATH."""
        with (
            mock.patch.dict(os.environ, {}, clear=True),
            mock.patch.object(shutil, "which", side_effect=AssertionError("Host tool lookup")),
            mock.patch.object(core.dependencies, "ensure_pixi", return_value=Path("pinned-pixi")) as bootstrap,
        ):
            self.assertEqual(core.dependencies._find_pixi(Path("build")), Path("pinned-pixi"))
            bootstrap.assert_called_once_with(repository_root=Path("build"))
            bootstrap.side_effect = core.dependencies.PixiBootstrapError("bootstrap failed")
            with self.assertRaisesRegex(core.models.ExampleError, "bootstrap failed"):
                core.dependencies._find_pixi(Path("build"))

    def test_find_pixi_honors_an_explicit_executable(self) -> None:
        """Use PIXI_EXE without bootstrapping, and reject a missing explicit file."""
        with tempfile.TemporaryDirectory() as directory:
            executable = Path(directory) / "pixi"
            executable.touch()
            with (
                mock.patch.dict(os.environ, {"PIXI_EXE": str(executable)}),
                mock.patch.object(core.dependencies, "ensure_pixi") as bootstrap,
            ):
                self.assertEqual(core.dependencies._find_pixi(Path("build")), executable.resolve())
                executable.unlink()
                with self.assertRaisesRegex(core.models.ExampleError, "PIXI_EXE is not a file"):
                    core.dependencies._find_pixi(Path("build"))
                bootstrap.assert_not_called()

    @staticmethod
    def _requirements(cpp_packages: list[str]) -> dict[str, object]:
        """Create native requirements with external C++ packages.

        Args:
            cpp_packages: External C++ package specifications.

        Returns:
            Native dependency declarations.
        """
        return {
            "modules": [{"name": "isaacsim_common", "surfaces": ["native_sdk"]}],
            "cpp_packages": cpp_packages,
            "system": ["cmake", "cpp"],
        }

    def _make_example(self, root: Path, example_id: str, package: str) -> object:
        """Create one native example with an external package requirement.

        Args:
            root: Repository or fixture root directory.
            example_id: Stable example identifier.
            package: External C++ dependency specification.

        Returns:
            Native example metadata.
        """
        return core.manifest._Example(
            id=example_id,
            title=example_id.title(),
            summary="Demo.",
            owners=("isaacsim.common.logging",),
            categories=(),
            topics=(),
            root=root,
            build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
            run=core.manifest._RunConfiguration(adapter="executable", target="demo"),
            requirements=core.manifest._load_requirements(self._requirements([package]), "requirements"),
            tests=(),
        )

    def test_load_requirements_accepts_exact_cpp_packages(self) -> None:
        """Accept exact Pixi pins and sort them by package name."""
        requirements = core.manifest._load_requirements(
            self._requirements(["zlib==1.3.2", "fmt==7.0.3"]), "requirements"
        )

        self.assertEqual(requirements.cpp_packages, (("fmt", "7.0.3"), ("zlib", "1.3.2")))

    def test_load_requirements_rejects_invalid_cpp_packages(self) -> None:
        """Reject ranges, channels, wildcards, uppercase, and duplicate package names."""
        for requirement in ("fmt>=7.0.3", "conda-forge::fmt==7.0.3", "Fmt==7.0.3", "fmt==7.*"):
            with self.subTest(requirement=requirement), self.assertRaises(core.models.ExampleError):
                core.manifest._load_requirements(self._requirements([requirement]), "requirements")
        with self.assertRaisesRegex(core.models.ExampleError, "duplicates"):
            core.manifest._load_requirements(self._requirements(["fmt==7.0.3", "fmt==7.0.3"]), "requirements")

    def test_load_requirements_accepts_exact_npm_packages(self) -> None:
        """Accept exact npm pins, including scoped names, and reject other forms."""
        requirements = {"modules": [{"name": "isaacsim_application", "surfaces": ["python"]}]}
        requirements["npm_packages"] = ["typescript==5.9.3", "@types/node==24.19.2"]
        self.assertEqual(
            core.manifest._load_requirements(requirements, "requirements").npm_packages,
            (("@types/node", "24.19.2"), ("typescript", "5.9.3")),
        )
        for requirement in ("typescript@5.9.3", "typescript>=5", "TypeScript==5.9.3"):
            requirements["npm_packages"] = [requirement]
            with self.subTest(requirement=requirement), self.assertRaises(core.models.ExampleError):
                core.manifest._load_requirements(requirements, "requirements")

    def test_cpp_dependency_platform_maps_supported_hosts(self) -> None:
        """Map supported host platform spellings to Pixi platforms."""
        for host, expected in (
            ("linux-x86_64", "linux-64"),
            ("linux-aarch64", "linux-aarch64"),
            ("win-amd64", "win-64"),
        ):
            with (
                self.subTest(host=host),
                mock.patch.object(sysconfig, "get_platform", return_value=host),
            ):
                self.assertEqual(core.dependencies._cpp_dependency_platform(), expected)
        with mock.patch.object(sysconfig, "get_platform", return_value="unsupported"):
            with self.assertRaisesRegex(core.models.ExampleError, "unsupported"):
                core.dependencies._cpp_dependency_platform()

    def test_collect_cpp_packages_rejects_conflicts(self) -> None:
        """Reject incompatible direct pins before invoking Pixi."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            examples = (
                self._make_example(root, "first", "fmt==7.0.3"),
                self._make_example(root, "second", "fmt==8.0.0"),
            )

            with self.assertRaisesRegex(core.models.ExampleError, r"conflicting C\+\+ package requirements"):
                core.manifest._collect_cpp_packages(examples)

    def test_pixi_packages_alias_supplies_node_to_npm(self) -> None:
        """Accept pinned Node through the Pixi alias and reject ambiguous package fields."""
        document = self._requirements(["nodejs==26.12.1"])
        document["pixi_packages"] = document.pop("cpp_packages")
        document["system"] = ["python"]
        requirements = core.manifest._load_requirements(document, "requirements")
        core.manifest._validate_requirement_coherence(
            core.manifest._BuildConfiguration(adapter="npm"),
            core.manifest._RunConfiguration(adapter="python", path=Path("main.py")),
            requirements,
            "isaacsim.toml",
        )
        document["cpp_packages"] = []
        with self.assertRaisesRegex(core.models.ExampleError, "cannot declare both cpp_packages and pixi_packages"):
            core.manifest._load_requirements(document, "requirements")

    def test_validate_requirement_coherence_requires_cmake_cpp(self) -> None:
        """Reject C++ packages without a CMake C++ consumer."""
        requirements = core.manifest._load_requirements(self._requirements(["fmt==7.0.3"]), "requirements")

        with self.assertRaisesRegex(core.models.ExampleError, "without an npm adapter or a CMake adapter"):
            core.manifest._validate_requirement_coherence(
                core.manifest._BuildConfiguration(adapter="none"),
                core.manifest._RunConfiguration(adapter="executable", target="demo"),
                requirements,
                "isaacsim.toml",
            )

    def test_prepare_cpp_dependencies_installs_union_once(self) -> None:
        """Generate one workspace and install its complete requirement union."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            pixi = root / "pixi"
            pixi.touch()
            examples = (
                self._make_example(root, "first", "zlib==1.3.2"),
                self._make_example(root, "second", "fmt==7.0.3"),
            )

            def install(_command: list[str], working_directory: Path, _environment: dict[str, str]) -> None:
                self.assertFalse(
                    {name.upper() for name in _environment} & {"PIXI_FROZEN", "PIXI_LOCKED", "PIXI_NO_INSTALL"}
                )
                working_directory.joinpath("pixi.lock").touch()
                working_directory.joinpath(".pixi", "envs", "default").mkdir(parents=True)

            with (
                patch_core("_find_pixi", return_value=pixi),
                patch_core("_cpp_dependency_platform", return_value="linux-64"),
                patch_core("_run_checked", side_effect=install) as run_checked,
                mock.patch.dict(
                    os.environ,
                    {"PIXI_FROZEN": "1", "pixi_locked": "1", "PiXi_No_Install": "1"},
                ),
            ):
                prepared = core.dependencies._prepare_cpp_dependencies(examples, root / "build")
                required = core.dependencies._require_cpp_dependencies(examples, root / "build")

            self.assertEqual(prepared, required)
            self.assertIsNotNone(prepared)
            manifest = prepared.manifest.read_text(encoding="utf-8")
            self.assertIn('"fmt" = "==7.0.3"\n"zlib" = "==1.3.2"', manifest)
            run_checked.assert_called_once()
            command = run_checked.call_args.args[0]
            self.assertEqual(command[1], "install")
            self.assertIn("--manifest-path", command)

    def test_require_cpp_dependencies_never_installs(self) -> None:
        """Require a build before runtime without invoking Pixi."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example = self._make_example(root, "demo", "fmt==7.0.3")
            with (
                patch_core("_find_pixi") as find_pixi,
                patch_core("_run_checked") as run_checked,
                self.assertRaisesRegex(core.models.ExampleError, "dependencies are not built"),
            ):
                core.dependencies._require_cpp_dependencies((example,), root / "build")

            find_pixi.assert_not_called()
            run_checked.assert_not_called()

    def test_failed_cpp_dependency_update_invalidates_workspace(self) -> None:
        """Reject an old environment after installation of a changed pin fails."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            pixi = root / "pixi"
            pixi.touch()
            old_example = self._make_example(root, "demo", "demo-package==1.0")
            new_example = self._make_example(root, "demo", "demo-package==2.0")

            def install(_command: list[str], working_directory: Path, _environment: dict[str, str]) -> None:
                working_directory.joinpath("pixi.lock").touch()
                working_directory.joinpath(".pixi", "envs", "default").mkdir(parents=True)

            with (
                patch_core("_find_pixi", return_value=pixi),
                patch_core("_cpp_dependency_platform", return_value="linux-64"),
                patch_core("_run_checked", side_effect=install),
            ):
                core.dependencies._prepare_cpp_dependencies((old_example,), root / "build")

            with (
                patch_core("_find_pixi", return_value=pixi),
                patch_core("_cpp_dependency_platform", return_value="linux-64"),
                patch_core("_run_checked", side_effect=core.models.ExampleError("failed")),
                self.assertRaisesRegex(core.models.ExampleError, "failed"),
            ):
                core.dependencies._prepare_cpp_dependencies((new_example,), root / "build")

            with (
                patch_core("_cpp_dependency_platform", return_value="linux-64"),
                self.assertRaisesRegex(core.models.ExampleError, "dependencies are not built"),
            ):
                core.dependencies._require_cpp_dependencies((new_example,), root / "build")

    def test_wrap_cpp_dependency_command_uses_existing_environment(self) -> None:
        """Use Pixi's locked no-install execution mode for consumers."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            example = self._make_example(root, "demo", "fmt==7.0.3")
            dependencies = core.models._CppDependencyEnvironment(pixi=root / "pixi", manifest=root / "pixi.toml")

            environment = {"PIXI_FROZEN": "true", "PATH": "bin"}

            command = core.dependencies._wrap_cpp_dependency_command(example, dependencies, ["demo"], environment)

            self.assertIn("--no-install", command)
            self.assertIn("--locked", command)
            self.assertNotIn("install", command)
            self.assertEqual(command[-2:], ["--", "demo"])
            self.assertEqual(environment, {"PATH": "bin"})


class LinuxCompilerTests(unittest.TestCase):
    """Reuse the library compiler when building examples from source."""

    def test_configure_only_passes_declared_language_settings(self) -> None:
        """Do not cause unused-variable warnings in C-only or C++-only projects."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "CMakeCache.txt").write_text(
                "CMAKE_C_COMPILER:FILEPATH=/tools/gcc\nCMAKE_CXX_COMPILER:FILEPATH=/tools/g++\n"
            )
            requirements = SimpleNamespace(
                cmake_minimum_version="3.26",
                cmake_policy_maximum_version="4.3",
                c_standard=11,
                cpp_standard=17,
                python_version="3.12",
            )
            for system in (("c",), ("cpp",), ("cpp", "python", "python_development")):
                with self.subTest(system=system):
                    example = SimpleNamespace(
                        id="demo",
                        root=root,
                        build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                        requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=(), system=system),
                    )
                    with (
                        mock.patch.object(sys, "platform", "linux"),
                        patch_core("_run_checked") as run,
                    ):
                        core.build._build_example(
                            example,
                            core.models._RuntimeContext({}, None),
                            requirements,
                            root,
                            "cmake",
                            "Release",
                            None,
                            None,
                            None,
                            None,
                            SimpleNamespace(library_build_dir=root, artifact_digest="fixture"),
                            compile_jobs=4,
                        )
                    self.assertEqual(run.call_args_list[1].args[0][-2:], ["--parallel", "4"])
                    self.assertIn("-DCMAKE_EXPORT_COMPILE_COMMANDS=ON", run.call_args_list[0].args[0])
                    definitions = {argument.split("=", 1)[0] for argument in run.call_args_list[0].args[0]}
                    for requirement, options in (
                        ("c", ("-DCMAKE_C_COMPILER", "-DISAACSIM_C_STANDARD")),
                        ("cpp", ("-DCMAKE_CXX_COMPILER", "-DISAACSIM_CXX_STANDARD")),
                        ("python_development", ("-DPython_EXECUTABLE", "-DISAACSIM_PYTHON_VERSION")),
                    ):
                        for option in options:
                            self.assertEqual(option in definitions, requirement in system, option)

    def test_build_respects_inherited_cmake_parallelism(self) -> None:
        """Preserve inherited CMake limits unless an explicit compiler count overrides them."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "CMakeCache.txt").write_text(
                "CMAKE_C_COMPILER:FILEPATH=/tools/gcc\nCMAKE_CXX_COMPILER:FILEPATH=/tools/g++\n"
            )
            example = SimpleNamespace(
                id="demo",
                root=root,
                build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=(), system=("cpp",)),
            )
            requirements = SimpleNamespace(
                cmake_minimum_version="3.26",
                cmake_policy_maximum_version="4.3",
                c_standard=11,
                cpp_standard=17,
                python_version="3.12",
            )
            for inherited, explicit, expected in (
                (None, None, ["--parallel"]),
                ("2", None, []),
                ("2", 4, ["--parallel", "4"]),
            ):
                environment = {} if inherited is None else {"CMAKE_BUILD_PARALLEL_LEVEL": inherited}
                with (
                    self.subTest(inherited=inherited, explicit=explicit),
                    mock.patch.dict(os.environ, environment, clear=True),
                    mock.patch.object(sys, "platform", "linux"),
                    patch_core("_run_checked") as run,
                ):
                    core.build._build_example(
                        example,
                        core.models._RuntimeContext({}, None),
                        requirements,
                        root,
                        "cmake",
                        "Release",
                        None,
                        None,
                        None,
                        None,
                        SimpleNamespace(library_build_dir=root, artifact_digest="fixture"),
                        compile_jobs=explicit,
                    )
                build_command = run.call_args_list[1].args[0]
                self.assertEqual(build_command[build_command.index("demo") + 1 :], expected)
                self.assertEqual(run.call_args_list[1].args[2].get("CMAKE_BUILD_PARALLEL_LEVEL"), inherited)

    def test_developer_example_refreshes_only_mismatched_compiler_cache(self) -> None:
        """Migrate old host-compiler caches without discarding matching caches."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            gcc, gxx = root / "gcc", root / "g++"
            (root / "CMakeCache.txt").write_text(
                f"CMAKE_C_COMPILER:FILEPATH={gcc}\nCMAKE_CXX_COMPILER:FILEPATH={gxx}\n"
            )
            developer = SimpleNamespace(library_build_dir=root, artifact_digest="sdk-one")
            source = root / "source"
            source.mkdir()
            example = SimpleNamespace(
                id="demo",
                root=source,
                build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=(), system=("c", "cpp")),
            )
            requirements = SimpleNamespace(
                cmake_minimum_version="3.26",
                cmake_policy_maximum_version="4.3",
                c_standard=11,
                cpp_standard=17,
                python_version="3.12",
            )
            build_dir = root / "demo"
            build_dir.mkdir()
            # The matching cache comes first: it survives without a previous build record.
            for cached, fresh in ((str(gcc), False), ("/usr/bin/gcc", True)):
                with self.subTest(cached=cached):
                    (build_dir / "CMakeCache.txt").write_text(f"CMAKE_C_COMPILER:FILEPATH={cached}\n")
                    (build_dir / "CMakeFiles").mkdir(exist_ok=True)
                    with (
                        mock.patch.object(sys, "platform", "linux"),
                        patch_core("_run_checked") as run,
                    ):
                        core.build._build_example(
                            example,
                            core.models._RuntimeContext({}, None),
                            requirements,
                            root,
                            "cmake",
                            "Release",
                            "Ninja",
                            None,
                            None,
                            "ninja",
                            developer,
                        )
                    command = run.call_args_list[0].args[0]
                    self.assertNotIn("--fresh", command)
                    self.assertEqual((build_dir / "CMakeCache.txt").exists(), not fresh)
                    self.assertEqual((build_dir / "CMakeFiles").exists(), not fresh)
                    self.assertIn(f"-DCMAKE_C_COMPILER={gcc}", command)
                    self.assertIn(f"-DCMAKE_CXX_COMPILER={gxx}", command)
                    self.assertEqual(
                        json.loads((build_dir / ".example-build-state.json").read_text())["sdk_digest"], "sdk-one"
                    )


class GpuProbeTests(unittest.TestCase):
    """Test the host GPU probe that decides whether a GPU example's tests can run."""

    def setUp(self) -> None:
        """Start each case without an answer cached from the host or another case."""
        core.process._has_gpu.cache_clear()
        self.addCleanup(core.process._has_gpu.cache_clear)

    def test_probe_reports_a_gpu_when_the_driver_lists_one(self) -> None:
        """Report a GPU when the driver utility lists a device."""
        listed = subprocess.CompletedProcess([], 0, stdout="GPU 0: NVIDIA GeForce RTX 5080 (UUID: GPU-0)\n", stderr="")
        with (
            mock.patch.object(shutil, "which", return_value="/usr/bin/nvidia-smi"),
            mock.patch.object(subprocess, "run", return_value=listed),
        ):
            self.assertTrue(core.process._has_gpu())

    def test_probe_reports_no_gpu(self) -> None:
        """Report no GPU when driver is missing, empty, or unusable."""
        empty = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        failed = subprocess.CompletedProcess([], 9, stdout="", stderr="couldn't communicate with the driver\n")
        expired = subprocess.TimeoutExpired("nvidia-smi", core.models.GPU_PROBE_TIMEOUT_SECONDS)
        cases = [
            ("no driver", {"which": None}),
            ("empty list", {"which": "/usr/bin/nvidia-smi", "run": {"return_value": empty}}),
            ("failed", {"which": "/usr/bin/nvidia-smi", "run": {"return_value": failed}}),
            ("timeout", {"which": "/usr/bin/nvidia-smi", "run": {"side_effect": expired}}),
            ("error", {"which": "/usr/bin/nvidia-smi", "run": {"side_effect": OSError()}}),
        ]
        for label, mocks in cases:
            with self.subTest(case=label):
                core.process._has_gpu.cache_clear()
                patches = [mock.patch.object(shutil, "which", return_value=mocks.get("which"))]
                if "run" in mocks:
                    patches.append(mock.patch.object(subprocess, "run", **mocks["run"]))
                with contextlib.ExitStack() as stack:
                    for p in patches:
                        stack.enter_context(p)
                    self.assertFalse(core.process._has_gpu())


class ApplicationDiscoveryTests(unittest.TestCase):
    """Test discovery of applications beside the examples collection."""

    def setUp(self) -> None:
        """Create a source tree with an examples collection and an applications directory."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        # Discovery reports resolved paths and rejects symlinked parents; the platform temporary directory may be
        # a symlink or a Windows 8.3 short name.
        root = Path(self.temporary_directory.name).resolve()
        source = root / "source"
        self.examples_dir = source / "examples"
        self.applications_dir = source / "applications" / "apps"
        self.library_catalog = root / "libraries.json"
        self.library_catalog.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "release_version": "7.0.0.dev0",
                    "distributions": [
                        {"name": "isaacsim_common", "complete": True, "modules": [{"name": "isaacsim.common.logging"}]}
                    ],
                }
            ),
            encoding="utf-8",
        )
        self._write(self.examples_dir / "libraries" / "demo", "demo", owner="isaacsim.common.logging")

    def tearDown(self) -> None:
        """Remove the source tree."""
        self.temporary_directory.cleanup()

    def _write(
        self, root: Path, example_id: str, *, owner: str = "isaacsim.apps.viewer", published: bool = True
    ) -> Path:
        """Write one minimal Python example or application.

        Args:
            root: Directory to create for the fixture.
            example_id: Identifier declared by the example manifest.
            owner: Owning module identifier.
            published: Whether the fixture is included in published examples.

        Returns:
            The created source directory.
        """
        root.mkdir(parents=True)
        root.joinpath("README.md").write_text(f"# {example_id}\n", encoding="utf-8")
        root.joinpath("main.py").write_text("print('ok')\n", encoding="utf-8")
        root.joinpath("isaacsim.toml").write_text(
            f"""id = "{example_id}"
title = "{example_id}"
summary = "Discovery fixture."
owners = ["{owner}"]
published = {str(published).lower()}

[build]
adapter = "none"

[run]
adapter = "python"
path = "main.py"

[requirements]
system = ["python"]
modules = [{{ name = "isaacsim_common", surfaces = ["python"] }}]
""",
            encoding="utf-8",
        )
        return root

    def _ids(self, **options: object) -> list[str]:
        examples, _ = core.manifest._load_collection(self.examples_dir, validate_package_union=False, **options)
        return sorted(example.id for example in examples)

    def test_applications_are_discovered_and_listed_relative_to_the_examples(self) -> None:
        """An application beside the examples loads with them and lists by its relative path."""
        self._write(self.applications_dir / "viewer", "applications.viewer")
        self.assertEqual(self._ids(), ["applications.viewer", "demo"])
        listing = core.catalog._serialize_listing(self.examples_dir)
        paths = {entry["id"]: entry["path"] for entry in listing["examples"]}
        self.assertEqual(paths["applications.viewer"], "../applications/apps/viewer")
        self.assertEqual({entry["description"] for entry in listing["examples"]}, {""})
        self.assertEqual(paths["demo"], "libraries/demo")
        examples, _ = core.manifest._load_collection(self.examples_dir, validate_package_union=False)
        for suffix in ("", "/main.py"):
            selected = core.catalog._select_run_example(
                examples, paths["applications.viewer"] + suffix, self.examples_dir
            )
            self.assertEqual(selected.id, "applications.viewer")
        with self.assertRaises(core.models.ExampleError):
            core.catalog._select_run_example(examples, "../applications/apps/unknown", self.examples_dir)

    def test_listing_description_is_the_readme_below_its_title(self) -> None:
        """The CLI description matches the README body that the documentation page includes."""
        root = self.examples_dir / "libraries" / "demo"
        root.joinpath("README.md").write_text("<!-- notice -->\n\n# Demo\n\nIntro `code`.\n\n## Options\n\nMore.\n")
        listing = core.catalog._serialize_listing(self.examples_dir)
        self.assertEqual(listing["examples"][0]["description"], "Intro `code`.\n\n## Options\n\nMore.")

    def test_unpublished_and_missing_applications_are_skipped(self) -> None:
        """No applications directory, or an unpublished application, leaves only the examples."""
        self.assertEqual(self._ids(), ["demo"])
        self._write(self.applications_dir / "draft", "applications.draft", published=False)
        self.assertEqual(self._ids(), ["demo"])

    def test_workspaces_packaging_and_documentation_include_applications(self) -> None:
        """Use the same published applications in workspaces, exports, and documentation."""
        app = self._write(self.applications_dir / "viewer", "applications.viewer", owner="isaacsim.common.logging")
        manifest = app / "isaacsim.toml"
        original = manifest.read_text(encoding="utf-8")
        manifest.write_text(original.replace("[build]", 'references = ["demo"]\n\n[build]'), encoding="utf-8")
        self.assertEqual(self._ids(allow_partial_series=True), ["applications.viewer", "demo"])
        self.assertEqual(self._ids(packaging=True), ["applications.viewer", "demo"])
        catalog = core.catalog._build_catalog(self.examples_dir, self.library_catalog)
        application = catalog["examples"][0]
        self.assertEqual([entry["id"] for entry in catalog["examples"]], ["applications.viewer", "demo"])
        self.assertEqual(application["group"], "application")
        self.assertEqual(application["source_path"], "../applications/apps/viewer")
        self.assertEqual(application["references"], [{"id": "demo", "title": "demo"}])
        benchmark = self._write(
            self.examples_dir.parent / "benchmarks" / "probe", "benchmarks.probe", owner="isaacsim.common.logging"
        )
        for workload in (self.examples_dir / "libraries" / "demo", benchmark):
            path = workload / "isaacsim.toml"
            path.write_text(
                path.read_text(encoding="utf-8").replace("[build]", 'references = ["applications.viewer"]\n\n[build]'),
                encoding="utf-8",
            )
        catalog = core.catalog._build_catalog(self.examples_dir, self.library_catalog)
        for entry in catalog["examples"][1:]:
            self.assertEqual(entry["references"], [{"id": "applications.viewer", "title": "applications.viewer"}])
        for target in ("missing", "hidden"):
            if target == "hidden":
                self._write(self.applications_dir / "hidden", "hidden", published=False)
            manifest.write_text(original.replace("[build]", f'references = ["{target}"]\n\n[build]'), encoding="utf-8")
            with (
                self.subTest(target=target),
                self.assertRaisesRegex(core.models.ExampleError, f"references unknown published examples: {target}"),
            ):
                core.catalog._build_catalog(self.examples_dir, self.library_catalog)
        manifest.write_text(original.replace("isaacsim.common.logging", "isaacsim.unknown.owner"), encoding="utf-8")
        with self.assertRaisesRegex(core.models.ExampleError, "unknown public API owners"):
            core.catalog._build_catalog(self.examples_dir, self.library_catalog)

    def test_catalog_resolves_tool_references_without_running_tools(self) -> None:
        tools = self.examples_dir.parent / "tools"
        tools.mkdir()
        (tools / "audit.py").write_text('"""Audit tool."""\nraise RuntimeError()\n', encoding="utf-8")
        (tools / "tools.toml").write_text(
            '[[tool]]\nid = "tools.audit"\ntitle = "Audit"\npath = "audit.py"\nreferences = ["demo"]\n',
            encoding="utf-8",
        )
        manifest = self.examples_dir / "libraries" / "demo" / "isaacsim.toml"
        original = manifest.read_text(encoding="utf-8")
        manifest.write_text(original.replace("[build]", 'references = ["tools.audit"]\n\n[build]'), encoding="utf-8")
        catalog = core.catalog._build_catalog(self.examples_dir, self.library_catalog)
        self.assertEqual(catalog["examples"][0]["references"], [{"id": "tools.audit", "title": "Audit"}])
        (tools / "tools.toml").unlink()
        with self.assertRaisesRegex(core.models.ExampleError, "unknown published examples"):
            core.catalog._build_catalog(self.examples_dir, self.library_catalog)

    @unittest.skipIf(os.name == "nt" or os.geteuid() == 0, "Directory permissions do not restrict this user")
    def test_unreadable_directories_fail_discovery_instead_of_hiding_examples(self) -> None:
        """An unreadable example, benchmark or application directory never yields a partial collection."""
        self._write(self.applications_dir / "viewer", "applications.viewer")
        benchmarks_dir = self.examples_dir.parent / "benchmarks"
        for directory, options in (
            (self.examples_dir / "libraries" / "hidden", ({}, {"packaging": True})),
            (benchmarks_dir / "hidden", ({}, {"packaging": True})),
            (self.applications_dir, ({},)),
            (self.applications_dir / "viewer" / "client", ({},)),
        ):
            directory.mkdir(parents=True, exist_ok=True)
            mode = stat.S_IMODE(directory.stat().st_mode)
            directory.chmod(0)
            try:
                for option in options:
                    with self.subTest(directory=directory, **option), self.assertRaises(PermissionError):
                        self._ids(**option)
            finally:
                directory.chmod(mode)

    def test_development_output_in_an_application_is_ignored(self) -> None:
        """A stray __pycache__ or node_modules never breaks discovery."""
        root = self._write(self.applications_dir / "viewer", "applications.viewer")
        (root / "host" / "__pycache__").mkdir(parents=True)
        (root / "host" / "__pycache__" / "module.cpython-312.pyc").write_bytes(b"")
        (root / "client" / "node_modules" / "dist").mkdir(parents=True)
        self.assertEqual(self._ids(), ["applications.viewer", "demo"])

    def test_python_caches_do_not_block_example_discovery(self) -> None:
        """Ignore existing bytecode at the collection root and inside examples."""
        root = self.examples_dir / "libraries" / "demo"
        for parent in (self.examples_dir, root):
            cache = parent / "__pycache__"
            cache.mkdir()
            (cache / "module.cpython-312.pyc").write_bytes(b"")
            # Ignored caches must not introduce manifests during discovery either.
            for name in ("isaacsim.toml", "series.toml"):
                (cache / name).write_text("Invalid cached manifest", encoding="utf-8")
        self.assertEqual(self._ids(), ["demo"])
        self.assertEqual(self._ids(packaging=True), ["demo"])
        self.assertEqual(
            core.catalog._source_files(root),
            {root / "main.py", root / "isaacsim.toml", root / "README.md"},
        )

    def test_example_build_output_is_still_rejected(self) -> None:
        """Keep actual builds out of source trees while tolerating Python caches."""
        root = self.examples_dir / "libraries" / "demo"
        for name in ("build", "module.so", "module.pyc"):
            with self.subTest(name=name):
                path = root / name
                if name == "build":
                    path.mkdir()
                else:
                    path.touch()
                try:
                    with self.assertRaisesRegex(core.models.ExampleError, "generated output"):
                        self._ids()
                finally:
                    if path.is_dir():
                        path.rmdir()
                    else:
                        path.unlink()

    def test_application_symlinks_are_rejected(self) -> None:
        """Reject application symlinks when the platform permits creating the fixture."""
        root = self._write(self.applications_dir / "viewer", "applications.viewer")
        try:
            os.symlink(root / "main.py", root / "alias.py")
        except OSError as error:
            if getattr(error, "winerror", None) == 1314:
                self.skipTest(f"Creating symlinks requires Windows privileges: {error}")
            raise
        with self.assertRaises(core.models.ExampleError):
            self._ids()


class DocumentationCatalogTests(unittest.TestCase):
    """Test documentation catalog generation through the real examples parser."""

    def test_motion_examples_use_native_api_without_compatibility_dependency(self) -> None:
        """Keep motion examples and benchmarks runnable without compatibility packages."""
        examples, _ = core.manifest._load_collection(EXAMPLES_DIR)
        native_module = "isaacsim.robot_motion.motion_generation"
        checked = []
        for example in examples:
            if not example.id.startswith(("motion_generation.", "benchmarks.robot_motion.")):
                continue
            imports = []
            for source in example.root.rglob("*.py"):
                for node in ast.walk(ast.parse(source.read_text(encoding="utf-8"))):
                    if isinstance(node, ast.Import):
                        imports.extend(alias.name for alias in node.names)
                    elif isinstance(node, ast.ImportFrom):
                        imports.append(node.module or "")
            with self.subTest(example=example.id):
                self.assertTrue(any(name.startswith(native_module) for name in imports))
                self.assertFalse(any(name.startswith("isaacsim.core.experimental") for name in imports))
                self.assertFalse(
                    any(name.startswith("isaacsim.robot_motion.experimental.motion_generation") for name in imports)
                )
                self.assertNotIn("isaacsim_deprecated", [item.name for item in example.requirements.modules])
                self.assertIn(native_module, example.owners)
            checked.append(example.id)
        self.assertTrue(checked, "No native motion-generation examples were exercised")

    def setUp(self) -> None:
        """Handle setUp."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name) / "examples"
        self.root.mkdir()
        self.library_catalog = self.root / "libraries.json"
        self.library_catalog.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "release_version": "7.0.0.dev0",
                    "distributions": [
                        {
                            "name": "isaacsim_common",
                            "complete": True,
                            "modules": [{"name": "isaacsim.common.logging"}],
                        }
                    ],
                }
            ),
            encoding="utf-8",
        )

    def tearDown(self) -> None:
        """Handle tearDown."""
        self.temporary_directory.cleanup()

    def _write_example(
        self,
        relative_path: str,
        example_id: str,
        *,
        published: bool = True,
        run_path: str = "main.py",
    ) -> None:
        example_root = self.root / relative_path
        example_root.mkdir(parents=True)
        example_root.joinpath("README.md").write_text(f"# {example_id}\n", encoding="utf-8")
        entry_point = example_root / run_path
        entry_point.parent.mkdir(parents=True, exist_ok=True)
        entry_point.write_text("print('ok')\n", encoding="utf-8")
        example_root.joinpath("isaacsim.toml").write_text(
            f"""id = "{example_id}"
title = "{example_id}"
summary = "Catalog fixture."
owners = ["isaacsim.common.logging"]
topics = ["python"]
published = {str(published).lower()}

[build]
adapter = "none"

[run]
adapter = "python"
path = "{run_path}"

[requirements]
system = ["python"]

[[requirements.modules]]
name = "isaacsim_common"
surfaces = ["python"]
""",
            encoding="utf-8",
        )

    def _write_minimal_series(self, kind: str | None) -> None:
        """Write one valid series example with an optional series kind.

        Args:
            kind: Series category, or None to omit it.
        """
        self._write_example("series/learn/first", "learn.first")
        series_root = self.root / "series" / "learn"
        series_root.joinpath("README.md").write_text("# Learn\n", encoding="utf-8")
        kind_field = f'kind = "{kind}"\n' if kind is not None else ""
        series_root.joinpath("series.toml").write_text(
            f"""id = "learn"
title = "Learn"
summary = "Series fixture."
{kind_field}
[[step]]
example = "learn.first"
level = "beginner"
""",
            encoding="utf-8",
        )

    def test_catalog_is_deterministic_and_filters_unpublished_examples(self) -> None:
        """Test catalog is deterministic and filters unpublished examples."""
        self._write_example("libraries/demo/zeta", "zeta")
        self._write_example("libraries/demo/alpha", "alpha")
        self._write_example("libraries/demo/hidden", "hidden", published=False)

        first = core.catalog._build_catalog(self.root, self.library_catalog)
        second = core.catalog._build_catalog(self.root / ".." / self.root.name, self.library_catalog)

        self.assertEqual(first, second)
        self.assertEqual(first["release_version"], "7.0.0.dev0")
        self.assertEqual([entry["id"] for entry in first["examples"]], ["alpha", "zeta"])
        self.assertEqual(first["examples"][0]["languages"], ["python"])

    def test_catalog_resolves_references_by_id_without_adding_dependencies(self) -> None:
        """Resolve author-ordered links independently of source paths and selection."""
        self._write_example("libraries/demo/alpha", "alpha")
        self._write_example("libraries/moved/zeta", "zeta")
        self._write_example("libraries/elsewhere/beta", "beta")
        manifest = self.root / "libraries/demo/alpha/isaacsim.toml"
        manifest.write_text('references = ["zeta", "beta"]\n' + manifest.read_text(encoding="utf-8"), encoding="utf-8")
        target = self.root / "libraries/moved/zeta/isaacsim.toml"
        target.write_text(
            target.read_text(encoding="utf-8").replace('title = "zeta"', 'title = "Zeta demo"'), encoding="utf-8"
        )

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)
        self.assertEqual(
            catalog["examples"][0]["references"],
            [{"id": "zeta", "title": "Zeta demo"}, {"id": "beta", "title": "beta"}],
        )
        self.assertEqual(catalog["examples"][1]["references"], [])
        examples, _ = core.manifest._load_collection(self.root)
        self.assertEqual([item.id for item in core.catalog._select_examples(examples, ["alpha"])], ["alpha"])
        target.unlink()
        target.with_name("README.md").unlink()
        target.with_name("main.py").unlink()
        examples, _ = core.manifest._load_collection(self.root, allow_partial_series=True)
        self.assertEqual(next(item for item in examples if item.id == "alpha").references, ("zeta", "beta"))

    def test_catalog_rejects_unknown_or_unpublished_references(self) -> None:
        """Validate links against the full published catalog, not private manifests."""
        self._write_example("libraries/demo/alpha", "alpha")
        self._write_example("libraries/demo/hidden", "hidden", published=False)
        manifest = self.root / "libraries/demo/alpha/isaacsim.toml"
        original = manifest.read_text(encoding="utf-8")
        for reference in ("missing", "hidden"):
            with self.subTest(reference=reference):
                manifest.write_text(f'references = ["{reference}"]\n' + original, encoding="utf-8")
                with self.assertRaisesRegex(
                    core.models.ExampleError, f"alpha references unknown published examples: {reference}"
                ):
                    core.catalog._build_catalog(self.root, self.library_catalog)

    def test_reference_metadata_uses_unique_example_ids(self) -> None:
        """Reject malformed links while allowing absent and empty optional metadata."""
        self._write_example("libraries/demo/alpha", "alpha")
        root = self.root / "libraries/demo/alpha"
        manifest = root / "isaacsim.toml"
        original = manifest.read_text(encoding="utf-8")
        for value in ('"alpha"', "[1]", '[""]', '["bad/id"]', '["alpha", "alpha"]', '["alpha"]'):
            with self.subTest(value=value):
                manifest.write_text(f"references = {value}\n" + original, encoding="utf-8")
                with self.assertRaisesRegex(core.models.ExampleError, "references"):
                    core.manifest._load_example(root)
        manifest.write_text("references = []\n" + original, encoding="utf-8")
        self.assertEqual(core.manifest._load_example(root).references, ())

    def test_catalog_resolves_collection_directory_alias(self) -> None:
        """Keep catalog paths relative when the collection uses a filesystem alias."""
        self._write_minimal_series("collection")
        with tempfile.TemporaryDirectory() as directory:
            alias = Path(directory) / "examples-alias"
            try:
                alias.symlink_to(self.root, target_is_directory=True)
            except OSError as error:
                self.skipTest(f"Directory symlinks are unavailable: {error}")
            self.assertEqual(
                core.catalog._build_catalog(alias, self.library_catalog),
                core.catalog._build_catalog(self.root, self.library_catalog),
            )

    def test_catalog_discovers_benchmarks(self) -> None:
        """Discover nested benchmark workloads beside the examples without a teaching series."""
        self.root = self.root / "source"
        (self.root / "examples").mkdir(parents=True)
        self._write_example("benchmarks/physics/manager/cube", "benchmarks.physics.manager.cube")
        self._write_example("examples/libraries/demo/alpha", "alpha")
        manifest = self.root / "benchmarks/physics/manager/cube/isaacsim.toml"
        manifest.write_text('references = ["alpha"]\n' + manifest.read_text(encoding="utf-8"), encoding="utf-8")
        catalog = core.catalog._build_catalog(self.root / "examples", self.library_catalog)
        entry = catalog["examples"][1]
        self.assertEqual(entry["group"], "benchmark")
        self.assertIsNone(entry["series_id"])
        self.assertEqual(entry["source_path"], "../benchmarks/physics/manager/cube")
        self.assertEqual(entry["references"], [{"id": "alpha", "title": "alpha"}])

    def test_catalog_discovers_demos_without_a_series(self) -> None:
        """Discover demos with stable IDs independent of their source directories."""
        self._write_example("demos/microduck", "demo.microduck.navigation")
        catalog = core.catalog._build_catalog(self.root, self.library_catalog)
        entry = catalog["examples"][0]
        self.assertEqual(entry["id"], "demo.microduck.navigation")
        self.assertEqual(entry["group"], "demo")
        self.assertIsNone(entry["series_id"])
        self.assertEqual(entry["source_path"], "demos/microduck")
        self.assertEqual(catalog["series"], [])

    def test_catalog_rejects_the_old_manifest_name(self) -> None:
        """Explain how to update a manifest that still uses the old file name."""
        self._write_example("libraries/demo/old", "old")
        manifest = self.root / "libraries" / "demo" / "old" / "isaacsim.toml"
        manifest.rename(manifest.with_name("example.toml"))
        with self.assertRaisesRegex(core.models.ExampleError, "Rename .*example.toml to isaacsim.toml"):
            core.catalog._build_catalog(self.root, self.library_catalog)

    def test_catalog_exposes_external_python_packages(self) -> None:
        """Publish normalized external package requirements for inspection."""
        self._write_example("libraries/demo/packages", "packages")
        manifest = self.root / "libraries" / "demo" / "packages" / "isaacsim.toml"
        manifest.write_text(
            manifest.read_text(encoding="utf-8").replace(
                'system = ["python"]', 'system = ["python"]\npython_packages = ["Typing_Extensions==4.15.0"]'
            ),
            encoding="utf-8",
        )

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["schema_version"], 6)
        self.assertEqual(catalog["examples"][0]["requirements"]["python_packages"], ["typing-extensions==4.15.0"])

    def test_catalog_exposes_external_cpp_packages(self) -> None:
        """Publish external C++ package pins for installers and documentation."""
        self._write_example("libraries/demo/packages", "packages")
        example_root = self.root / "libraries" / "demo" / "packages"
        manifest = example_root / "isaacsim.toml"
        manifest.write_text(
            manifest.read_text(encoding="utf-8")
            .replace('adapter = "none"', 'adapter = "cmake"\ntargets = ["demo"]')
            .replace('adapter = "python"\npath = "main.py"', 'adapter = "executable"\ntarget = "demo"')
            .replace('system = ["python"]', 'system = ["cmake", "cpp"]\ncpp_packages = ["fmt==7.0.3"]')
            .replace('surfaces = ["python"]', 'surfaces = ["native_sdk"]'),
            encoding="utf-8",
        )
        example_root.joinpath("CMakeLists.txt").write_text("cmake_minimum_required(VERSION 3.26)\n", encoding="utf-8")

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["schema_version"], 6)
        self.assertEqual(catalog["examples"][0]["requirements"]["cpp_packages"], ["fmt==7.0.3"])

    def test_catalog_publishes_the_run_command(self) -> None:
        """Publish the run metadata used by documentation."""
        self._write_example("libraries/demo/named", "named", run_path="scripts/main.py")
        catalog = core.catalog._build_catalog(self.root, self.library_catalog)
        self.assertEqual(catalog["schema_version"], 6)
        self.assertEqual(catalog["examples"][0]["entry_point"], "scripts/main.py")
        self.assertEqual(catalog["examples"][0]["build_adapter"], "none")
        self.assertEqual(
            catalog["examples"][0]["runs"],
            {
                "": {"adapter": "python", "path": "scripts/main.py", "target": None, "arguments": []},
            },
        )

    def test_catalog_preserves_series_order_and_level(self) -> None:
        """Test catalog preserves series order and level."""
        self._write_example("series/learn/first", "learn.first")
        self._write_example("series/learn/second", "learn.second")
        series_root = self.root / "series" / "learn"
        series_root.joinpath("README.md").write_text("# Learn\n", encoding="utf-8")
        series_root.joinpath("series.toml").write_text(
            """id = "learn"
title = "Learn"
summary = "Ordered learning."
kind = "sequence"

[[step]]
example = "learn.second"
level = "intermediate"

[[step]]
example = "learn.first"
level = "beginner"
""",
            encoding="utf-8",
        )

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["series"][0]["steps"], ["learn.second", "learn.first"])
        self.assertEqual(catalog["series"][0]["kind"], "sequence")
        examples = {entry["id"]: entry for entry in catalog["examples"]}
        self.assertEqual(examples["learn.second"]["series_position"], 1)
        self.assertEqual(examples["learn.second"]["level"], "intermediate")

    def test_catalog_serializes_collection_kind(self) -> None:
        """Preserve collection semantics in the generated catalog."""
        self._write_minimal_series("collection")

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["series"][0]["kind"], "collection")

    def test_catalog_validates_series_kind(self) -> None:
        """Require sequence or collection; reject missing and unsupported kinds."""
        cases = [(None, "missing fields: kind"), ("tutorial", r"\.kind is unsupported: tutorial")]
        for kind, error_pattern in cases:
            with self.subTest(kind=kind):
                self.tearDown()
                self.setUp()
                self._write_minimal_series(kind)
                with self.assertRaisesRegex(core.models.ExampleError, error_pattern):
                    core.catalog._build_catalog(self.root, self.library_catalog)

    def test_catalog_rejects_conflicting_series_python_packages(self) -> None:
        """Reject incompatible direct pins before preparing a series workspace."""
        self._write_example("series/learn/first", "learn.first")
        self._write_example("series/learn/second", "learn.second")
        series_root = self.root / "series" / "learn"
        series_root.joinpath("README.md").write_text("# Learn\n", encoding="utf-8")
        series_root.joinpath("series.toml").write_text(
            """id = "learn"
title = "Learn"
summary = "Ordered learning."
kind = "sequence"

[[step]]
example = "learn.first"
level = "beginner"

[[step]]
example = "learn.second"
level = "intermediate"
""",
            encoding="utf-8",
        )
        for step, version in (("first", "1.0"), ("second", "2.0")):
            manifest = series_root / step / "isaacsim.toml"
            manifest.write_text(
                manifest.read_text(encoding="utf-8").replace(
                    'system = ["python"]', f'system = ["python"]\npython_packages = ["demo=={version}"]'
                ),
                encoding="utf-8",
            )

        with self.assertRaisesRegex(core.models.ExampleError, "conflicting Python package requirements"):
            core.catalog._build_catalog(self.root, self.library_catalog)

    def test_workspace_requirements_and_partial_series_contract(self) -> None:
        """A downloaded step works alone; complete series preserve authored selection order."""
        self._write_minimal_series("sequence")
        path = self.root / "series/learn/series.toml"
        path.write_text(path.read_text() + '\n[[step]]\nexample="learn.second"\nlevel="beginner"\n')
        with self.assertRaises(core.models.ExampleError):
            core.catalog._serialize_listing(self.root)
        self.assertEqual(core.catalog._serialize_listing(self.root, allow_partial_series=True)["series"], [])
        self.assertEqual(
            core.catalog._serialize_requirements(self.root, ["learn.first"], allow_partial_series=True)["examples"],
            ["learn.first"],
        )
        self._write_example("series/learn/a_second", "learn.second")
        self.assertEqual(
            core.catalog._serialize_requirements(self.root, ["learn", "learn.first"])["examples"],
            ["learn.first", "learn.second"],
        )
        manifest = self.root / "series/learn/first/isaacsim.toml"
        manifest.write_text(manifest.read_text() + '\n[[test]]\nname="smoke"\n')
        for action, selector in (("build", "learn"), ("run", "learn.first"), ("test", "learn.first:smoke")):
            self.assertTrue(core.catalog._serialize_requirements(self.root, [selector], action=action)["examples"])
        for action, selector in (("run", "learn"), ("run", "learn.first:server"), ("test", "learn.first:absent")):
            with self.assertRaises(core.models.ExampleError):
                core.catalog._serialize_requirements(self.root, [selector], action=action)

    def test_catalog_groups_a_benchmark_example(self) -> None:
        """Assign the benchmark group to an example in the benchmarks collection beside the examples."""
        self._write_example("../benchmarks/sensors/camera", "benchmarks.sensors.camera")

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["examples"][0]["group"], "benchmark")

    def test_catalog_rejects_a_benchmark_under_the_examples(self) -> None:
        """Reject the old nested benchmark layout instead of publishing it."""
        self._write_example("benchmarks/sensors/camera", "benchmarks.sensors.camera")

        with self.assertRaisesRegex(core.models.ExampleError, "Move benchmark .* beside the examples collection"):
            core.catalog._build_catalog(self.root, self.library_catalog)

    def test_catalog_reports_a_gpu_capability(self) -> None:
        """Carry a declared GPU requirement through to the catalog's capabilities."""
        self._write_example("../benchmarks/sensors/camera", "benchmarks.sensors.camera")
        manifest = self.root.parent / "benchmarks" / "sensors" / "camera" / "isaacsim.toml"
        manifest.write_text(
            manifest.read_text(encoding="utf-8").replace('system = ["python"]', 'system = ["gpu", "python"]'),
            encoding="utf-8",
        )

        catalog = core.catalog._build_catalog(self.root, self.library_catalog)

        self.assertEqual(catalog["examples"][0]["requirements"]["capabilities"], ["gpu", "python"])

    def test_catalog_rejects_invalid_library_references(self) -> None:
        """Reject unknown distributions, owners, incomplete distributions, and unsupported schemas."""
        cases = [
            ("unknown_distribution", "manifest", ("isaacsim_common", "missing_distribution"), "unknown distributions"),
            (
                "unknown_owner",
                "manifest",
                ("isaacsim.common.logging", "isaacsim.missing.module"),
                "unknown public API owners",
            ),
            ("incomplete_distribution", "catalog", ("complete", False), "unknown distributions"),
            (
                "unsupported_schema",
                "catalog",
                ("schema_version", 2),
                "Unsupported library documentation catalog schema",
            ),
        ]
        for label, target, modification, error_pattern in cases:
            with self.subTest(case=label):
                self.tearDown()
                self.setUp()
                self._write_example("libraries/demo/invalid", "invalid")
                if target == "manifest":
                    manifest = self.root / "libraries" / "demo" / "invalid" / "isaacsim.toml"
                    manifest.write_text(
                        manifest.read_text(encoding="utf-8").replace(modification[0], modification[1]),
                        encoding="utf-8",
                    )
                else:
                    catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
                    if modification[0] == "complete":
                        catalog["distributions"][0]["complete"] = modification[1]
                    else:
                        catalog[modification[0]] = modification[1]
                    self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")
                with self.assertRaisesRegex(core.models.ExampleError, error_pattern):
                    core.catalog._build_catalog(self.root, self.library_catalog)


class NsysTests(unittest.TestCase):
    """Check profiling through the existing run action without Nsight or a GPU."""

    def setUp(self) -> None:
        """Use the Nsight command helper of the execution module."""
        self.nsys = core.execution

    def test_profile_mode_preserves_cli_and_workload_options(self) -> None:
        """Keep profiler options separate from CLI settings and workload arguments."""
        parser = core.arguments.create_parser("test")
        for selector, separator, environment in (
            ("demo", ["--"], "--installed"),
            ("demo:server", [], "--dev"),
        ):
            with self.subTest(selector=selector):
                common = ["run", "--config", "Debug", environment, "--no-build"]
                workload_arguments = [
                    "--output",
                    "result with spaces.json",
                    "--scope",
                    "literal",
                    "--help",
                    "--nsys",
                    "--sample=workload",
                ]
                workload = [selector, *separator, *workload_arguments]
                options = [
                    "--future-option=value",
                    "--scope",
                    "full",
                    "--output",
                    "profile with spaces",
                    "--sample=none",
                    "--session-new=a=b c",
                ]
                profiled = core.arguments.parse_arguments(parser, [*common, "nsys", *options, *workload])
                self.assertEqual(profiled.command, "run")
                self.assertEqual(profiled.selectors, [selector])
                self.assertEqual(profiled.arguments, workload_arguments)
                self.assertEqual(profiled.config, "Debug")
                self.assertEqual(profiled.environment, environment.removeprefix("--"))
                self.assertTrue(profiled.no_build)
                self.assertEqual(profiled.nsys_scope, "full")
                self.assertEqual(profiled.nsys_output, Path("profile with spaces"))
                self.assertEqual(profiled.nsys_options, ["future-option=value", "sample=none", "session-new=a=b c"])
        ordinary = core.arguments.parse_arguments(parser, ["run", "demo", "--", "nsys", "--output", "literal"])
        self.assertIsNone(getattr(ordinary, "nsys_scope", None))
        self.assertEqual(ordinary.arguments, ["--", "nsys", "--output", "literal"])
        escaped = core.arguments.parse_arguments(parser, ["run", "./nsys", "--", "--help"])
        self.assertIsNone(getattr(escaped, "nsys_scope", None))
        self.assertEqual(escaped.selectors, ["./nsys"])

    def test_profile_equals_options_preserve_order_and_explicit_selector_boundary(self) -> None:
        """Accept wrapper equals forms and stop forwarding at the explicit selector boundary."""
        arguments = core.arguments.parse_arguments(
            core.arguments.create_parser("test"),
            [
                "run",
                "nsys",
                "--session-new=first",
                "--scope=full",
                "--session-new=",
                "--output=report with spaces",
                "--session-new=last value",
                "--",
                "demo",
                "--sample=workload",
            ],
        )
        self.assertEqual(arguments.selectors, ["demo"])
        self.assertEqual(arguments.arguments, ["--sample=workload"])
        self.assertEqual(arguments.nsys_scope, "full")
        self.assertEqual(arguments.nsys_output, Path("report with spaces"))
        self.assertEqual(arguments.nsys_options, ["session-new=first", "session-new=", "session-new=last value"])

    def test_invalid_profile_options_fail_while_parsing(self) -> None:
        """Reject malformed and removed options before any request exists."""
        invalid_options = (
            ["sample"],
            ["=none"],
            ["--sample=none"],
            ["sample mode=none"],
            ["force-overwrite=true"],
            ["capture-range=none"],
            ["capture-range-end=repeat"],
            ["nvtx-capture=other"],
            ["o=other"],
            ["trace=cuda"],
            ["trace=nvtx", "trace=nvtx,cuda"],
        )
        cases = [["run", "nsys", *[f"--{option}" for option in options], "demo"] for options in invalid_options]
        cases.extend(
            [
                ["run", "--nsys", "demo"],
                ["run", "--nsys-scope", "full", "demo"],
                ["run", "--nsys-option", "sample=none", "demo"],
                ["run", "--nsys-output", "report", "demo"],
                ["run", "nsys", "--scope"],
                ["run", "nsys", "--output"],
                ["run", "nsys", "--scope=invalid", "demo"],
                ["run", "nsys", "--help=true", "demo"],
                ["run", "nsys", "--sample", "none", "demo"],
                ["run", "nsys", "-t=cuda", "demo"],
                ["run", "nsys", "--option", "sample=none", "demo"],
                ["run", "nsys", "--no-build", "demo"],
                ["run", "nsys", "--installed", "demo"],
                ["run", "nsys"],
            ]
        )
        for arguments in cases:
            with (
                self.subTest(arguments=arguments),
                contextlib.redirect_stderr(io.StringIO()),
                self.assertRaises(SystemExit) as exited,
            ):
                example_request(arguments)
            self.assertEqual(exited.exception.code, 2)

    def test_profile_mode_uses_existing_build_and_run_dispatch(self) -> None:
        """Preserve build/no-build behavior, scope checks, passthrough, and child status."""
        example = SimpleNamespace(
            id="demo",
            root=EXAMPLES_DIR / "libraries/demo",
            requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=()),
            build=SimpleNamespace(adapter="none"),
        )
        for no_build, scope, expected_status in ((False, "full", 7), (True, "full", 7), (False, "benchmark", 1)):
            argv = [
                "run",
                "--installed",
                *(["--no-build"] if no_build else []),
                "nsys",
                "--scope",
                scope,
                "demo",
                "--",
                "--output",
                "workload.json",
            ]
            with (
                self.subTest(no_build=no_build, scope=scope),
                patch_core("_load_collection", return_value=((example,), ())),
                patch_core("_load_system_requirements"),
                patch_core("_validate_python_version"),
                patch_core("_collect_python_packages", return_value=()),
                patch_core("_require_python_dependencies", return_value=None),
                patch_core("_build_example") as build,
                patch_core("_find_runnable_examples", return_value=["demo"]) as find,
                patch_core("_run_example", return_value=7) as run,
                contextlib.redirect_stderr(io.StringIO()),
            ):
                self.assertEqual(execute(example_request(argv)), expected_status)
            self.assertEqual(build.call_count, int(not no_build and scope == "full"))
            self.assertEqual(find.call_count, int(no_build and scope == "full"))
            if scope == "full":
                self.assertEqual(run.call_args.args[2], ("--output", "workload.json"))
                self.assertEqual(run.call_args.kwargs["nsys_scope"], "full")
            else:
                run.assert_not_called()

    def test_scopes_preserve_arguments_and_prepared_environment(self) -> None:
        """Capture the measured range only when requested, keeping workload arguments verbatim."""
        with tempfile.TemporaryDirectory() as directory:
            for scope in ("benchmark", "full"):
                with self.subTest(scope=scope):
                    environment = {"PATH": directory, "PYTHONPATH": "prepared dependencies"}
                    command = ["python", "a benchmark.py", "--output", "result with spaces.json"]
                    profiler_options = (
                        "sample=none",
                        "session-new=a=b c",
                        "env-var=FIRST=one",
                        "env-var=SECOND=two",
                        "unknown-option=",
                        "sample=-value",
                    )
                    core.arguments._validate_nsys_options(list(profiler_options), scope)
                    with mock.patch.object(self.nsys.shutil, "which", return_value="/tools/nsys") as which:
                        launched, report = self.nsys.prepare_nsys_command(
                            command,
                            environment,
                            scope=scope,
                            output=Path(directory) / "profile.v1",
                            options=profiler_options,
                        )
                    which.assert_called_once_with("nsys", path=directory)
                    expected_tail = [*(f"--{option}" for option in profiler_options), *command]
                    self.assertEqual(launched[-len(expected_tail) :], expected_tail)
                    self.assertEqual(report, Path(directory).resolve() / "profile.v1.nsys-rep")
                    self.assertEqual(environment["PYTHONPATH"], "prepared dependencies")
                    self.assertEqual("--capture-range=nvtx" in launched, scope == "benchmark")
                    if scope == "benchmark":
                        self.assertIn("--nvtx-capture=MEASURE@isaacsim.performance.benchmarking", launched)
                        self.assertEqual(environment["NSYS_NVTX_PROFILER_REGISTER_ONLY"], "0")
                    else:
                        self.assertNotIn("NSYS_NVTX_PROFILER_REGISTER_ONLY", environment)

    def test_custom_trace_replaces_default(self) -> None:
        """Emit exactly one trace option so Nsight accepts custom trace selection."""
        with tempfile.TemporaryDirectory() as directory:
            for options, expected in (
                ((), "--trace=nvtx,cuda"),
                (("trace=nvtx,cuda,vulkan",), "--trace=nvtx,cuda,vulkan"),
            ):
                with (
                    self.subTest(options=options),
                    mock.patch.object(self.nsys.shutil, "which", return_value="/tools/nsys"),
                ):
                    command, _ = self.nsys.prepare_nsys_command(
                        ["workload"], {}, scope="full", output=Path(directory) / "report", options=options
                    )
                self.assertEqual([arg for arg in command if arg.startswith("--trace=")], [expected])

    def test_missing_profiler_and_existing_report_fail_before_launch(self) -> None:
        """Give actionable failures and preserve an existing report."""
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory) / "capture.nsys-rep"
            with mock.patch.object(self.nsys.shutil, "which", return_value=None):
                with self.assertRaises(FileNotFoundError):
                    self.nsys.prepare_nsys_command(["workload"], {}, scope="full", output=report)
            report.write_text("previous report", encoding="utf-8")
            with mock.patch.object(self.nsys.shutil, "which", return_value="/tools/nsys"):
                with self.assertRaises(FileExistsError):
                    self.nsys.prepare_nsys_command(["workload"], {}, scope="full", output=report)
            self.assertEqual(report.read_text(encoding="utf-8"), "previous report")

    def test_runner_profiles_inside_pixi_and_preserves_exit_status(self) -> None:
        """Use the existing child process, working directory, dependency wrapper, and exit handling."""
        cases = (
            ("python", 0, True, False),
            ("executable", 0, True, False),
            ("executable", 0, True, True),
            ("python", 7, False, False),
            ("executable", 7, False, False),
            ("python", 0, False, False),
            ("python", 130, False, False),
        )
        for adapter, returncode, produces_report, default_output in cases:
            with (
                self.subTest(
                    adapter=adapter, returncode=returncode, report=produces_report, default_output=default_output
                ),
                tempfile.TemporaryDirectory() as directory,
            ):
                root = Path(directory)
                output = None if default_output else root / "profile"
                build_dir = root / "build"
                executable = build_dir / "bin" / ("workload.exe" if os.name == "nt" else "workload")
                executable.parent.mkdir(parents=True)
                executable.touch()
                script = root / "workload.py"
                workload = [sys.executable, str(script)] if adapter == "python" else [str(executable)]
                example = SimpleNamespace(
                    id="demo",
                    root=root,
                    run=core.manifest._RunConfiguration(
                        adapter, path=script, target="workload", arguments=("two words",)
                    ),
                    requirements=SimpleNamespace(
                        platforms=(), depends=(), cpp_packages=("dependency",) if adapter == "executable" else ()
                    ),
                )
                dependencies = (
                    SimpleNamespace(pixi=Path("/tools/pixi"), manifest=root / "pixi.toml")
                    if adapter == "executable"
                    else None
                )
                environment = {"PATH": directory, "PYTHONPATH": "prepared dependencies"}
                process = mock.Mock()
                process.wait.return_value = returncode
                if returncode == 130:
                    process.wait.side_effect = [KeyboardInterrupt, 0]

                def launch(command: list[str], **kwargs: object) -> mock.Mock:
                    if produces_report:
                        report = Path(
                            next(value.removeprefix("--output=") for value in command if value.startswith("--output="))
                        )
                        report.write_text("recorded timeline", encoding="utf-8")
                    return process

                expected_outcome = (
                    self.assertRaises(core.models.ExampleError)
                    if returncode == 0 and not produces_report
                    else contextlib.nullcontext()
                )
                with (
                    patch_core("_create_runtime_environment", return_value=environment),
                    mock.patch.object(self.nsys.shutil, "which", return_value="/tools/nsys"),
                    mock.patch.object(subprocess, "Popen", side_effect=launch) as popen,
                    expected_outcome,
                ):
                    self.assertEqual(
                        core.execution._run_example(
                            example,
                            build_dir,
                            (),
                            core.models._RuntimeContext({}, dependencies),
                            nsys_scope="benchmark",
                            nsys_output=output,
                            nsys_options=("sample=none", "cpuctxsw=none"),
                        ),
                        returncode,
                    )
                popen.assert_called_once()
                launched = popen.call_args.args[0]
                if dependencies is not None:
                    self.assertEqual(launched[0], str(dependencies.pixi))
                    self.assertEqual(launched[launched.index("--") + 1], str(Path("/tools/nsys").absolute()))
                else:
                    self.assertEqual(launched[0], str(Path("/tools/nsys").absolute()))
                expected_tail = ["--sample=none", "--cpuctxsw=none", *workload, "two words"]
                self.assertEqual(launched[-len(expected_tail) :], expected_tail)
                self.assertEqual(popen.call_args.kwargs["cwd"], root)
                self.assertEqual(popen.call_args.kwargs["env"]["PYTHONPATH"], "prepared dependencies")
                if returncode == 130:
                    self.assertEqual(process.wait.call_args_list, [mock.call(), mock.call(timeout=5)])
                    process.terminate.assert_not_called()
                else:
                    process.wait.assert_called_once_with()


class ParallelExampleBuildTests(unittest.TestCase):
    """Preserve results and failures while overlapping isolated builds."""

    def test_parallel_builds_overlap_and_report_every_case(self) -> None:
        """Overlap builds while retaining a result for every example."""
        barrier = threading.Barrier(2, timeout=5)
        examples = tuple(
            SimpleNamespace(
                id=f"example{i}", requirements=SimpleNamespace(depends=()), build=SimpleNamespace(adapter="none")
            )
            for i in range(4)
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "results.xml"
            report = core.output._JUnitReport(path)

            def build(example: SimpleNamespace) -> Path:
                barrier.wait()
                return Path(example.id)

            result = core.build._build_examples(examples, build, 2, report)
            self.assertEqual(result, {example.id: Path(example.id) for example in examples})
            root = ET.parse(path).getroot()
            self.assertEqual(root.get("tests"), "4")
            self.assertEqual(root.get("errors"), "0")
            self.assertEqual(root.get("failures"), "0")
            self.assertEqual({case.get("classname") for case in root}, set(result))

    def test_parallel_builds_share_command_metadata_and_invalidation(self) -> None:
        """Reuse parent metadata and share a fresh scan after one worker invalidates it."""
        barrier = threading.Barrier(2, timeout=5)
        examples = tuple(
            SimpleNamespace(id=name, requirements=SimpleNamespace(depends=()), build=SimpleNamespace(adapter="none"))
            for name in ("a", "b")
        )
        token = core.dependencies._PACKAGE_VERSIONS.set({})
        try:
            with mock.patch.object(
                importlib.metadata,
                "distributions",
                side_effect=[
                    [mock.Mock(metadata={"Name": "Demo", "Version": "1.0"})],
                    [mock.Mock(metadata={"Name": "Demo", "Version": "2.0"})],
                ],
            ) as discover:
                self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "1.0"})

                def build(example: SimpleNamespace) -> Path:
                    self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "1.0"})
                    barrier.wait()
                    if example.id == "a":
                        core.dependencies._invalidate_package_versions()
                    barrier.wait()
                    self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "2.0"})
                    return Path(example.id)

                result = core.build._build_examples(examples, build, 2)
                self.assertEqual(result, {example.id: Path(example.id) for example in examples})
                self.assertEqual(core.dependencies._package_versions(["/runtime"]), {"demo": "2.0"})
                self.assertEqual(discover.call_count, 2)
        finally:
            core.dependencies._PACKAGE_VERSIONS.reset(token)

    def test_failed_build_cancels_queued_examples(self) -> None:
        """Report an early failure after active workers finish, without starting the whole queue."""
        release = threading.Event()
        started = []
        examples = tuple(
            SimpleNamespace(
                id=str(index), requirements=SimpleNamespace(depends=()), build=SimpleNamespace(adapter="none")
            )
            for index in range(8)
        )

        class Executor(ThreadPoolExecutor):
            def shutdown(self, wait: bool = True, *, cancel_futures: bool = False) -> None:
                # Keep successful workers occupied until result collection has ended.
                release.set()
                super().shutdown(wait=wait, cancel_futures=cancel_futures)

        def build(example: SimpleNamespace) -> Path:
            started.append(example.id)
            if example.id == "0":
                raise core.models.ExampleError("build failed")
            self.assertTrue(release.wait(timeout=5))
            return Path(example.id)

        with (
            mock.patch.object(concurrent.futures, "ThreadPoolExecutor", Executor),
            self.assertRaisesRegex(core.models.ExampleError, "build failed"),
        ):
            core.build._build_examples(examples, build, 2)
        self.assertIn("0", started)
        self.assertLessEqual(len(started), 3, "Only the failed example and two active workers may have started")

    def test_native_toolchain_is_initialized_once_before_build_workers(self) -> None:
        """Prepare the process environment before any worker copies it."""
        for jobs in (1, 2):
            with self.subTest(jobs=jobs), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                examples = []
                for name in ("first", "second"):
                    source = root / name
                    source.mkdir()
                    examples.append(
                        SimpleNamespace(
                            id=name,
                            root=source,
                            build=core.manifest._BuildConfiguration(adapter="cmake", targets=("demo",)),
                            requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=(), system=()),
                        )
                    )
                requirements = SimpleNamespace(cmake_minimum_version="3.26", cmake_policy_maximum_version="4.3")
                barrier = threading.Barrier(jobs, timeout=5)

                def initialize(repository_root: Path | None = None) -> None:
                    self.assertIs(threading.current_thread(), threading.main_thread())
                    os.environ["ISAACSIM_TEST_COMPILER_READY"] = "ready"

                def run(command: list[str], cwd: Path, environment: dict[str, str]) -> None:
                    self.assertEqual(environment["ISAACSIM_TEST_COMPILER_READY"], "ready")
                    if "-S" in command:
                        barrier.wait()

                def build(example: SimpleNamespace) -> Path:
                    return core.build._build_example(
                        example,
                        core.models._RuntimeContext({}, None),
                        requirements,
                        root / "build",
                        "cmake",
                        "Release",
                        None,
                        None,
                        None,
                        None,
                        compile_jobs=1,
                    )

                with (
                    mock.patch.dict(os.environ, {"ISAACSIM_TEST_COMPILER_READY": "uninitialized"}),
                    patch_core("_initialize_windows_native_toolchain", side_effect=initialize) as init,
                    patch_core("_run_checked", side_effect=run),
                ):
                    result = core.build._build_examples(tuple(examples), build, jobs)
                init.assert_called_once_with(None)
                self.assertEqual(set(result), {"first", "second"})

    def test_parallel_builds_retain_separate_logs_and_report_failed_log_path(self) -> None:
        """Retain both command streams for successful and failed concurrent builds."""
        barrier = threading.Barrier(2, timeout=5)
        examples = tuple(
            SimpleNamespace(id=name, requirements=SimpleNamespace(depends=()), build=SimpleNamespace(adapter="none"))
            for name in ("bad", "good")
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            report = core.output._JUnitReport(root / "results.xml")
            stdout, stderr = io.StringIO(), io.StringIO()

            def build(example: SimpleNamespace) -> Path:
                barrier.wait()
                for phase in ("configure", "compile"):
                    script = (
                        f"import sys; print('{example.id}-{phase}-stdout'); "
                        f"print('{example.id}-{phase}-stderr', file=sys.stderr); "
                        f"sys.exit({3 if example.id == 'bad' and phase == 'compile' else 0})"
                    )
                    core.process._run_checked([sys.executable, "-c", script], root, os.environ.copy())
                return root / example.id

            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                with core.output.BuildOutput(root / "logs", "plain") as output:
                    token = core.output._BUILD_OUTPUT.set(output)
                    try:
                        with self.assertRaisesRegex(core.models.ExampleError, "exit code 3"):
                            core.build._build_examples(examples, build, 2, report)
                        self.assertIs(core.output._BUILD_OUTPUT.get(), output)
                    finally:
                        core.output._BUILD_OUTPUT.reset(token)
            for name, other in (("bad", "good"), ("good", "bad")):
                logs = list((root / "logs" / name).glob("setup-*.log"))
                self.assertEqual(len(logs), 1)
                content = logs[0].read_text()
                for phase in ("configure", "compile"):
                    for stream in ("stdout", "stderr"):
                        self.assertIn(f"{name}-{phase}-{stream}", content)
                        self.assertNotIn(f"{other}-{phase}-{stream}", content)
                if name == "bad":
                    self.assertIn(str(logs[0]), stderr.getvalue())
            results = ET.parse(root / "results.xml").getroot()
            self.assertEqual(results.get("tests"), "2")
            self.assertEqual(results.get("failures"), "1")
            self.assertEqual(results.get("errors"), "0")
            failed = {case.get("classname") for case in results.iter("testcase") if case.find("failure") is not None}
            self.assertEqual(failed, {"bad"})


class ExamplesReportingTests(unittest.TestCase):
    """Exercise durable JUnit results and visible integration progress."""

    @unittest.skipIf(examples_integration is None, "Requires Python 3.11 or newer")
    def test_integration_reports_survive_cleanup_and_remove_stale_cases(self) -> None:
        """Keep reports outside the disposable workspace and restore reporting context."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            workspace = root / "workspace"
            workspace.mkdir()
            output = root / "phases.xml"
            stale_cases = root / "source-libraries-examples-cases.xml"
            stale_cases.write_text("Previous run")
            stale_preparation = root / "source-libraries-examples-cases-preparation.xml"
            stale_preparation.write_text("Previous build")
            arguments = SimpleNamespace(test_root=workspace, junit_output=output, examples_dir=EXAMPLES_DIR)

            def run_integration(_: SimpleNamespace) -> None:
                examples_integration._run_checked("Smoke", [sys.executable, "-c", "print('ok')"])

            with (
                mock.patch.object(examples_integration, "_parse_arguments", return_value=arguments),
                mock.patch.object(examples_integration, "_run_full_integration", side_effect=run_integration),
            ):
                self.assertEqual(examples_integration.main(), 0)
            self.assertFalse(workspace.exists())
            self.assertFalse(stale_cases.exists())
            self.assertFalse(stale_preparation.exists())
            self.assertIsNone(examples_integration._PHASE_REPORT.get())
            self.assertEqual(
                [case.get("name") for case in ET.parse(output).getroot()],
                ["Smoke", "Clean successful integration workspace"],
            )

    def test_report_preserves_completed_results_and_marks_running_case(self) -> None:
        """Publish failures and skips without losing results if the next case is interrupted."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "results.xml"
            report = core.output._JUnitReport(path)
            with mock.patch.object(time, "perf_counter", side_effect=[10, 12.5]):
                with report.case("demo", "pass"):
                    pending = ET.parse(path).getroot()
                    self.assertIsNotNone(pending[0].find("error"))
            with self.assertRaisesRegex(RuntimeError, "failure"):
                with report.case("demo", "fail"):
                    raise RuntimeError("failure <details>\x00")
            report.skip("demo", "gpu", "Requires a GPU")
            with report.case("demo", "next"):
                partial = ET.parse(path).getroot()
                self.assertEqual(partial.attrib["tests"], "4")
                self.assertEqual(partial.attrib["failures"], "1")
                self.assertEqual(partial.attrib["errors"], "1")
                self.assertEqual(partial.attrib["skipped"], "1")
                self.assertEqual(partial[0].attrib["time"], "2.500000")
                self.assertEqual(partial[1].find("failure").text, "failure <details>")
            self.assertEqual(ET.parse(path).getroot().attrib["errors"], "0")

    def test_prepare_only_builds_selected_tests_without_executing_them(self) -> None:
        """Retain test selection and GPU skips while separating preparation from execution."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            runnable = SimpleNamespace(
                id="demo",
                tests=(SimpleNamespace(name="smoke", arguments=()),),
                requirements=SimpleNamespace(platforms=(), depends=(), system=()),
            )
            gpu = SimpleNamespace(
                id="gpu",
                tests=(SimpleNamespace(name="smoke", arguments=()),),
                requirements=SimpleNamespace(platforms=(), depends=(), system=("gpu",)),
            )
            request = example_request(["test", "--build-root", str(root / "build"), "--installed", "--prepare-only"])
            with (
                patch_core("_load_collection", return_value=((runnable, gpu), ())),
                patch_core("_collect_python_packages", return_value=()),
                patch_core("_collect_cpp_packages", return_value=()),
                patch_core("_prepare_python_dependencies", return_value=None) as prepare,
                patch_core("_prepare_cpp_dependencies", return_value=None),
                patch_core("_has_gpu", return_value=False),
                patch_core("_build_examples", return_value={"demo": root / "build/demo"}) as build,
                patch_core("_test_example") as test_example,
            ):
                self.assertEqual(execute(request), 0)
            prepare.assert_called_once()
            self.assertEqual(build.call_args.args[0], (runnable,))
            test_example.assert_not_called()

    def test_prepare_only_and_no_build_are_mutually_exclusive(self) -> None:
        """Reject contradictory phase selections before starting any work."""
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            example_request(["test", "--prepare-only", "--no-build"])
        self.assertEqual(error.exception.code, 2)

    def test_cli_reports_each_named_test_and_continues_after_failure(self) -> None:
        """Keep separate failed and successful cases and a nonzero CLI exit status."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "results.xml"
            tests = (SimpleNamespace(name="first", arguments=()), SimpleNamespace(name="second", arguments=()))
            example = SimpleNamespace(
                id="demo", tests=tests, requirements=SimpleNamespace(platforms=(), depends=(), system=())
            )
            request = example_request(["test", "--installed", "--no-build", "--junit-output", str(path)])
            with (
                patch_core("_load_collection", return_value=((example,), ())),
                patch_core("_collect_python_packages", return_value=()),
                patch_core("_collect_cpp_packages", return_value=()),
                patch_core("_require_python_dependencies", return_value=None),
                patch_core("_require_cpp_dependencies", return_value=None),
                patch_core("_find_runnable_examples", return_value=["demo"]),
                patch_core("_test_example", side_effect=[core.models.ExampleError("bad result"), None]),
            ):
                self.assertEqual(execute(request), 1)
            suite = ET.parse(path).getroot()
            self.assertEqual(
                [(case.get("classname"), case.get("name")) for case in suite], [("demo", "first"), ("demo", "second")]
            )
            self.assertIsNotNone(suite[0].find("failure"))
            self.assertIsNone(suite[1].find("failure"))

    @staticmethod
    def _example(
        name: str,
        tests: tuple[str, ...] = ("first",),
        *,
        ovrtx: bool = False,
        extras: tuple[str, ...] = (),
        arguments: dict[str, tuple[str, ...]] | None = None,
    ) -> SimpleNamespace:
        """Create a minimal example that may depend on the ovrtx package or on module extras."""
        arguments = arguments or {}
        return SimpleNamespace(
            id=name,
            tests=tuple(SimpleNamespace(name=test, arguments=arguments.get(test)) for test in tests),
            run=SimpleNamespace(arguments=()),
            requirements=SimpleNamespace(
                platforms=(),
                depends=(),
                system=(),
                python_packages=(SimpleNamespace(name="ovrtx"),) if ovrtx else (),
                modules=(SimpleNamespace(name="isaacsim_rendering", extras=extras),) if extras else (),
            ),
        )

    def _run_test_command(
        self, examples: tuple[SimpleNamespace, ...], test_example: object, *options: str
    ) -> tuple[int, ET.Element, str, str]:
        """Run the test command over fake examples and return its status, JUnit suite, stdout, and stderr."""
        stdout, stderr = io.StringIO(), io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "results.xml"
            request = example_request(["test", "--installed", "--no-build", *options, "--junit-output", str(path)])
            with (
                patch_core("_load_collection", return_value=(examples, ())),
                patch_core("_collect_python_packages", return_value=()),
                patch_core("_collect_cpp_packages", return_value=()),
                patch_core("_require_python_dependencies", return_value=None),
                patch_core("_require_cpp_dependencies", return_value=None),
                patch_core("_has_gpu", return_value=True),
                patch_core("_find_runnable_examples", return_value=[example.id for example in examples]),
                patch_core("_test_example", side_effect=test_example),
                contextlib.redirect_stdout(stdout),
                contextlib.redirect_stderr(stderr),
            ):
                status = execute(request)
            return status, ET.parse(path).getroot(), stdout.getvalue(), stderr.getvalue()

    @unittest.skipIf(os.name == "nt", "POSIX signal and process group regression")
    def test_serial_interrupt_reaps_descendant_when_leader_exits(self) -> None:
        """Keep cleanup ownership when Ctrl-C arrives as a leader exits."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            ready, leaked = directory / "ready", directory / "leaked"
            descendant = (
                "import pathlib, signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
                f"pathlib.Path({str(ready)!r}).touch(); time.sleep(3); pathlib.Path({str(leaked)!r}).touch()"
            )
            leader = (
                "import subprocess, sys, time; "
                f"subprocess.Popen([sys.executable, '-c', {descendant!r}]); time.sleep(0.12)"
            )
            script = f"""
import os, sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
{CLI_PACKAGE_SETUP}from cli_under_test.core import execution
example = SimpleNamespace(id='demo')
test = SimpleNamespace(name='first')
def run(*args):
    execution._run_captured([sys.executable, '-c', {leader!r}], Path.cwd(), dict(os.environ), 30)
execution._test_example = run
try:
    execution._run_tests(((example, test),), {{'demo': Path.cwd()}}, execution._JUnitReport(None), None, 1)
except KeyboardInterrupt:
    print('interrupted', flush=True)
"""
            process = subprocess.Popen(
                [sys.executable, "-c", script], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
            )
            try:
                self._wait_for_file(ready)
                started = time.monotonic()
                process.send_signal(signal.SIGINT)
                stdout, stderr = process.communicate(timeout=8)
                self.assertEqual(process.returncode, 0, stderr)
                self.assertIn("interrupted", stdout)
                self.assertLess(time.monotonic() - started, 2.5)
                time.sleep(3)
                self.assertFalse(leaked.exists())
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()

    @unittest.skipIf(os.name == "nt", "POSIX signal and process group regression")
    def test_serial_repeated_interrupt_waits_for_descendant_cleanup(self) -> None:
        """Defer a second interrupt until the owner has ended and reaped its process tree.

        The first interrupt arrives either in the main wait or as the worker submission returns, before its future
        is recorded.
        """
        submit_interrupts = {
            "while waiting": "",
            "as submission returns": """
import concurrent.futures, time
real_submit = concurrent.futures.ThreadPoolExecutor.submit
def submit(self, *args):
    future = real_submit(self, *args)
    while not Path({ready!r}).exists():
        time.sleep(0.01)
    raise KeyboardInterrupt
concurrent.futures.ThreadPoolExecutor.submit = submit
""",
        }
        for name, submit_interrupt in submit_interrupts.items():
            with self.subTest(first_interrupt=name), tempfile.TemporaryDirectory() as temporary_directory:
                directory = Path(temporary_directory)
                ready, leaked = directory / "ready", directory / "leaked"
                descendant = (
                    "import pathlib, signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
                    f"pathlib.Path({str(ready)!r}).touch(); time.sleep(3); pathlib.Path({str(leaked)!r}).touch()"
                )
                leader = (
                    "import signal, subprocess, sys, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
                    f"subprocess.Popen([sys.executable, '-c', {descendant!r}]); time.sleep(1)"
                )
                script = f"""
import os, sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
{CLI_PACKAGE_SETUP}from cli_under_test.core import execution
example = SimpleNamespace(id='demo')
test = SimpleNamespace(name='first')
def run(*args):
    execution._run_captured([sys.executable, '-c', {leader!r}], Path.cwd(), dict(os.environ), 30)
execution._test_example = run
{submit_interrupt.format(ready=str(ready))}
try:
    execution._run_tests(((example, test),), {{'demo': Path.cwd()}}, execution._JUnitReport(None), None, 1)
except KeyboardInterrupt:
    print('interrupted', flush=True)
"""
                process = subprocess.Popen(
                    [sys.executable, "-c", script], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
                )
                try:
                    self._wait_for_file(ready)
                    started = time.monotonic()
                    if not submit_interrupt:
                        process.send_signal(signal.SIGINT)
                    time.sleep(0.3)
                    process.send_signal(signal.SIGINT)
                    stdout, stderr = process.communicate(timeout=8)
                    self.assertEqual(process.returncode, 0, stderr)
                    self.assertIn("interrupted", stdout)
                    self.assertLess(time.monotonic() - started, 2.5)
                    time.sleep(3)
                    self.assertFalse(leaked.exists())
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.communicate()

    @unittest.skipIf(os.name == "nt", "POSIX signal regression")
    def test_late_worker_does_not_start_after_repeated_interrupt(self) -> None:
        """Keep cancellation visible to a worker delayed before registration."""
        script = f"""
import concurrent.futures, os, signal, subprocess, sys, threading, time
from pathlib import Path
from types import ModuleType, SimpleNamespace
{CLI_PACKAGE_SETUP}from cli_under_test.core import execution
parked, release, finished = threading.Event(), threading.Event(), threading.Event()
def trace(frame, event, arg):
    if frame.f_code.co_name == 'run_group' and event == 'call':
        parked.set()
        release.wait(5)
        finished.set()
    return trace
threading.settrace(trace)
real_submit = concurrent.futures.ThreadPoolExecutor.submit
def submit(self, *args):
    future = real_submit(self, *args)
    assert parked.wait(5)
    threading.Timer(0.2, lambda: os.kill(os.getpid(), signal.SIGINT)).start()
    os.kill(os.getpid(), signal.SIGINT)
    return future
concurrent.futures.ThreadPoolExecutor.submit = submit
execution._run_test = lambda *args: subprocess.run([sys.executable, '-c', "print('STARTED', flush=True)"])
example, test = SimpleNamespace(id='demo'), SimpleNamespace(name='first')
try:
    execution._run_tests(((example, test),), {{'demo': Path.cwd()}}, execution._JUnitReport(None), None, 1)
except KeyboardInterrupt:
    release.set()
    assert finished.wait(5)
    time.sleep(0.2)
    print('interrupted', flush=True)
"""
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("interrupted", result.stdout)
        self.assertNotIn("STARTED", result.stdout)

    @unittest.skipIf(os.name == "nt", "POSIX signal regression")
    def test_repeated_interrupt_before_cancellation_still_stops_child(self) -> None:
        """Retry cancellation when another interrupt arrives before the cancellation event is set."""
        for jobs in (1, 2):
            with self.subTest(jobs=jobs), tempfile.TemporaryDirectory() as temporary_directory:
                directory = Path(temporary_directory)
                ready, completed = directory / "ready", directory / "completed"
                child = (
                    "import pathlib, time; "
                    f"pathlib.Path({str(ready)!r}).touch(); time.sleep(2); "
                    f"pathlib.Path({str(completed)!r}).touch()"
                )
                script = f"""
import linecache, os, signal, sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
{CLI_PACKAGE_SETUP}from cli_under_test.core import execution
example = SimpleNamespace(id='demo')
test = SimpleNamespace(name='first')
def run(*args):
    execution._run_captured([sys.executable, '-c', {child!r}], Path.cwd(), dict(os.environ), 30)
execution._test_example = run
execution._uses_full_rtx = lambda *args: False
def trace(frame, event, arg):
    if (event == 'line' and frame.f_code.co_name == '_run_tests'
            and '_TESTS_CANCELLED.set()' in linecache.getline(frame.f_code.co_filename, frame.f_lineno)):
        sys.settrace(None)
        print('second interrupt', flush=True)
        os.kill(os.getpid(), signal.SIGINT)
    return trace
sys.settrace(trace)
try:
    execution._run_tests(((example, test),), {{'demo': Path.cwd()}}, execution._JUnitReport(None), None, {jobs})
except KeyboardInterrupt:
    print('interrupted', flush=True)
"""
                process = subprocess.Popen(
                    [sys.executable, "-c", script], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
                )
                try:
                    self._wait_for_file(ready)
                    started = time.monotonic()
                    process.send_signal(signal.SIGINT)
                    stdout, stderr = process.communicate(timeout=5)
                    self.assertEqual(process.returncode, 0, stderr)
                    self.assertIn("second interrupt", stdout)
                    self.assertIn("interrupted", stdout)
                    self.assertLess(time.monotonic() - started, 1.5)
                    self.assertFalse(completed.exists())
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.communicate()

    def test_serial_interleaved_tests_keep_failure_order_and_immediate_output(self) -> None:
        """Do not regroup interleaved selectors or buffer serial output."""
        a, b = self._example("a", ("one", "two")), self._example("b")
        tests = ((a, a.tests[0]), (b, b.tests[0]), (a, a.tests[1]))
        seen = []
        stdout = io.StringIO()

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object) -> None:
            seen.append(f"{example.id}:{test.name}")
            self.assertIn(f"Starting {example.id}:{test.name}", stdout.getvalue())
            print(f"output {example.id}:{test.name}")
            raise core.models.ExampleError("failure")

        with patch_core("_test_example", side_effect=execute), contextlib.redirect_stdout(stdout):
            with contextlib.redirect_stderr(io.StringIO()):
                failed = core.execution._run_tests(
                    tests, {"a": Path(), "b": Path()}, core.output._JUnitReport(None), None, 1
                )
        self.assertEqual(seen, ["a:one", "b:first", "a:two"])
        self.assertEqual(failed, seen)
        self.assertLess(stdout.getvalue().index("output a:one"), stdout.getvalue().index("Starting b:first"))

    def test_test_jobs_default_runs_every_test_in_order(self) -> None:
        """Keep the historical order and never overlap tests unless asked."""
        examples = (
            self._example("a", ("one", "two")),
            self._example("full_rtx", ovrtx=True),
            self._example("b"),
        )
        active, peak, order = 0, 0, []
        lock = threading.Lock()

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object, **__: object) -> None:
            """Record the run and apply the scenario of this test."""
            nonlocal active, peak
            with lock:
                active += 1
                peak = max(peak, active)
                order.append(f"{example.id}:{test.name}")
            time.sleep(0.01)
            with lock:
                active -= 1

        status, suite, *_ = self._run_test_command(examples, execute)
        self.assertEqual(status, 0)
        self.assertEqual(peak, 1)
        self.assertEqual(order, ["a:one", "a:two", "full_rtx:first", "b:first"])
        self.assertEqual(len(suite), 4)

    def test_test_jobs_overlap_cpu_examples_but_not_the_tests_of_one_example(self) -> None:
        """Overlap different CPU-only examples while a single example's tests still run one after another."""
        examples = (self._example("a", ("one", "two")), self._example("b", ("one", "two")))
        barrier = threading.Barrier(2, timeout=5)
        running: set[str] = set()
        overlapping_example = []
        lock = threading.Lock()

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object, **__: object) -> None:
            """Record the run and apply the scenario of this test."""
            with lock:
                if example.id in running:
                    overlapping_example.append(example.id)
                running.add(example.id)
            if test.name == "one":
                # Both examples must be inside their first test at once, or the barrier times out and fails.
                barrier.wait()
            with lock:
                running.discard(example.id)

        status, suite, *_ = self._run_test_command(examples, execute, "--test-jobs", "2")
        self.assertEqual(status, 0)
        self.assertEqual(overlapping_example, [])
        self.assertEqual(
            sorted((case.get("classname"), case.get("name")) for case in suite),
            [
                ("a", "one"),
                ("a", "two"),
                ("b", "one"),
                ("b", "two"),
            ],
        )

    def test_test_jobs_run_full_rtx_tests_one_at_a_time_alongside_other_examples(self) -> None:
        """Give OVRTX tests their own lane: serial among themselves, concurrent with every other test."""
        examples = (
            self._example("full_rtx_one", ovrtx=True),
            self._example("full_rtx_two", ovrtx=True),
            self._example("cpu_one"),
            self._example("cpu_two"),
        )
        overlap = threading.Barrier(2, timeout=5)
        active_full_rtx, peak_full_rtx = 0, 0
        lock = threading.Lock()

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object, **__: object) -> None:
            """Record the run and apply the scenario of this test."""
            nonlocal active_full_rtx, peak_full_rtx
            if example.id.startswith("full_rtx"):
                with lock:
                    active_full_rtx += 1
                    peak_full_rtx = max(peak_full_rtx, active_full_rtx)
                if example.id == "full_rtx_one":
                    # An OVRTX test and another test must be running together, or the barrier times out and fails.
                    overlap.wait()
                time.sleep(0.02)
                with lock:
                    active_full_rtx -= 1
            elif example.id == "cpu_one":
                overlap.wait()

        status, suite, *_ = self._run_test_command(examples, execute, "--test-jobs", "4")
        self.assertEqual(status, 0)
        self.assertEqual(peak_full_rtx, 1)
        self.assertEqual(len(suite), 4)

    def test_test_jobs_overlap_lite_gl_tests_even_when_the_example_depends_on_full_rtx(self) -> None:
        """Let tests that select the lite.gl renderer run side by side, unlike the full.rtx tests of those examples."""
        examples = (
            self._example(
                "first", ("lite_gl",), extras=("lite-gl", "full-rtx"), arguments={"lite_gl": ("--backend", "lite.gl")}
            ),
            self._example(
                "second", ("lite_gl",), extras=("lite-gl", "full-rtx"), arguments={"lite_gl": ("--renderer", "lite.gl")}
            ),
        )
        barrier = threading.Barrier(2, timeout=5)

        def execute(*_: object, **__: object) -> None:
            """Wait until every participating test is running."""
            # Both lite.gl tests must be running at once, or the barrier times out and the test fails.
            barrier.wait()

        status, suite, *_ = self._run_test_command(examples, execute, "--test-jobs", "2")
        self.assertEqual(status, 0)
        self.assertEqual(len(suite), 2)

    def test_test_jobs_never_overlap_the_tests_of_one_example_across_lanes(self) -> None:
        """Serialize an example whose full.rtx and lite.gl tests run in different lanes."""
        example = self._example(
            "mixed",
            ("lite_gl_one", "full_rtx_one", "lite_gl_two", "full_rtx_two"),
            extras=("lite-gl", "full-rtx"),
            arguments={
                "lite_gl_one": ("--backend", "lite.gl"),
                "lite_gl_two": ("--backend", "lite.gl"),
                "full_rtx_one": ("--backend", "full.rtx"),
                "full_rtx_two": ("--backend", "full.rtx"),
            },
        )
        active, peak = 0, 0
        lock = threading.Lock()

        def execute(*_: object, **__: object) -> None:
            """Wait until every participating test is running."""
            nonlocal active, peak
            with lock:
                active += 1
                peak = max(peak, active)
            time.sleep(0.02)
            with lock:
                active -= 1

        status, suite, *_ = self._run_test_command((example,), execute, "--test-jobs", "4")
        self.assertEqual(status, 0)
        self.assertEqual(peak, 1)
        self.assertEqual(len(suite), 4)

    def test_test_jobs_drop_a_test_that_waited_for_its_example_while_the_run_was_cancelled(self) -> None:
        """Do not start a queued test of the same example in the other lane after the run was cancelled."""
        example = self._example(
            "mixed",
            ("lite_gl_one", "full_rtx_one"),
            extras=("lite-gl", "full-rtx"),
            arguments={"lite_gl_one": ("--backend", "lite.gl"), "full_rtx_one": ("--backend", "full.rtx")},
        )
        tests = tuple((example, test) for test in example.tests)
        started: list[str] = []

        def execute(_: SimpleNamespace, test: SimpleNamespace, *__: object, **___: object) -> None:
            """Cancel the run while the other lane's test waits for the example lock."""
            started.append(test.name)
            time.sleep(0.3)
            core.process._TESTS_CANCELLED.set()

        self.addCleanup(core.process._TESTS_CANCELLED.clear)
        with patch_core("_test_example", side_effect=execute):
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                core.execution._run_tests(tests, {"mixed": Path()}, core.output._JUnitReport(None), None, 2)
        self.assertEqual(len(started), 1)

    def test_full_rtx_tests_are_recognized_from_declared_dependencies_and_arguments(self) -> None:
        """Classify a test by what its example can import and which renderer its arguments select."""

        def example(
            *,
            packages: tuple[str, ...] = (),
            extras: tuple[str, ...] = (),
            system: tuple[str, ...] = (),
            module: str = "isaacsim_rendering",
            run=(),
        ):
            """Create a fake example with the given dependencies and requirements."""
            return SimpleNamespace(
                run=SimpleNamespace(arguments=run),
                requirements=SimpleNamespace(
                    platforms=(),
                    depends=(),
                    python_packages=tuple(SimpleNamespace(name=name) for name in packages),
                    modules=(SimpleNamespace(name=module, extras=extras),),
                    system=system,
                ),
            )

        def test(arguments: tuple[str, ...] | None = None) -> SimpleNamespace:
            """Create a fake test configuration with the given arguments."""
            return SimpleNamespace(arguments=arguments)

        cases = (
            ("depends on the ovrtx package", example(packages=("ovrtx",)), test(), True),
            (
                "package wins over a lite.gl selection",
                example(packages=("ovrtx",)),
                test(("--backend", "lite.gl")),
                True,
            ),
            ("selects full.rtx", example(extras=("full-rtx",)), test(("--backend", "full.rtx")), True),
            ("selects full.rtx with an equals sign", example(extras=("lite-gl",)), test(("--backend=full.rtx",)), True),
            ("names full.rtx directly", example(extras=("lite-gl",)), test(("full.rtx",)), True),
            (
                "selects lite.gl despite the extra",
                example(extras=("lite-gl", "full-rtx")),
                test(("--backend", "lite.gl")),
                False,
            ),
            (
                "selects lite.gl with an equals sign",
                example(extras=("full-rtx",)),
                test(("--renderer=lite.gl",)),
                False,
            ),
            (
                "last renderer selection wins",
                example(extras=("full-rtx",)),
                test(("--backend", "lite.gl", "--renderer", "full.rtx")),
                True,
            ),
            (
                "mentioning lite.gl is not selecting it",
                example(extras=("full-rtx",)),
                test(("--compare", "lite.gl")),
                True,
            ),
            ("default backend of a full-rtx extra", example(extras=("full-rtx",)), test(), True),
            ("default backend of the full.rtx wheel", example(module="isaacsim_rendering_full_rtx"), test(), True),
            ("lite.gl wheel only", example(module="isaacsim_rendering_lite_gl"), test(), False),
            (
                "lite.gl selection overrides the declared full.rtx wheel",
                example(module="isaacsim_rendering_full_rtx"),
                test(("--backend", "lite.gl")),
                False,
            ),
            ("declared GPU with no renderer choice", example(system=("gpu",)), test(), True),
            ("inherits the run arguments", example(extras=("full-rtx",), run=("--backend", "lite.gl")), test(), False),
            ("lite-gl extra only", example(extras=("lite-gl",)), test(), False),
            ("no rendering at all", example(), test(), False),
        )
        for label, owner, configuration, expected in cases:
            with self.subTest(label):
                self.assertEqual(core.execution._uses_full_rtx(owner, configuration), expected)

    def _abort_with(self, error: BaseException) -> tuple[list[str], threading.Event]:
        """Raise ``error`` from one example while another is mid-test and check that the run stops.

        Args:
            error: Exception that the failing test raises.

        Returns:
            Tests that started, and an event that is set if the running test was told to stop.
        """
        examples = (self._example("blocked", ("one", "two")), self._example("failing", ("one", "two")))
        tests = tuple((example, test) for example in examples for test in example.tests)
        started: list[str] = []
        stopped = threading.Event()
        both_running = threading.Barrier(2, timeout=5)

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object, **__: object) -> None:
            """Block one test until the run is cancelled and make another one fail."""
            started.append(f"{example.id}:{test.name}")
            both_running.wait()
            if example.id == "failing":
                raise error
            if core.process._TESTS_CANCELLED.wait(10):
                stopped.set()

        with patch_core("_test_example", side_effect=execute):
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(type(error)):
                    core.execution._run_tests(
                        tests, {"blocked": Path(), "failing": Path()}, core.output._JUnitReport(None), None, 2
                    )
        return started, stopped

    def test_test_jobs_stop_the_run_when_a_test_raises_an_unexpected_error(self) -> None:
        """Abort promptly, as the serial run does: stop the running test, drop the queued ones, and re-raise."""
        started, stopped = self._abort_with(RuntimeError("unexpected"))
        self.assertTrue(stopped.is_set())
        self.assertEqual(sorted(started), ["blocked:one", "failing:one"])
        self.assertFalse(core.process._TESTS_CANCELLED.is_set())

    def test_test_jobs_stop_the_run_when_interrupted(self) -> None:
        """Treat an interruption like any other abort, so Ctrl-C does not wait for every queued test."""
        started, stopped = self._abort_with(KeyboardInterrupt())
        self.assertTrue(stopped.is_set())
        self.assertEqual(sorted(started), ["blocked:one", "failing:one"])

    def _marked_child_command(self, directory: Path, tail: str = "time.sleep(60)") -> list[str]:
        """Build a command whose child touches ``ready`` in ``directory``, then runs ``tail``.

        Args:
            directory: Directory that receives the ``ready`` marker.
            tail: Python statement that the child runs after it is ready.

        Returns:
            Command to pass to ``_run_captured``.
        """
        source = f"import pathlib, time; pathlib.Path({str(directory / 'ready')!r}).touch(); {tail}"
        return [sys.executable, "-c", source]

    def _run_captured_in_thread(self, command: list[str], timeout_seconds: int = 120) -> tuple[threading.Thread, list]:
        """Run ``_run_captured`` on its own thread, as a concurrent test lane does.

        Args:
            command: Command to run.
            timeout_seconds: Test timeout.

        Returns:
            The started thread, and a list that receives the command result.
        """
        self.addCleanup(core.process._TESTS_CANCELLED.clear)
        results: list = []
        worker = threading.Thread(
            target=lambda: results.append(
                core.process._run_captured(command, Path.cwd(), dict(os.environ), timeout_seconds)
            )
        )
        worker.start()
        return worker, results

    def _wait_for_file(self, path: Path) -> None:
        """Wait until ``path`` exists."""
        deadline = time.monotonic() + 10
        while not path.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertTrue(path.exists())

    @contextlib.contextmanager
    def _record_group_signals(self) -> Iterator[list[signal.Signals]]:
        """Record real group signals and require each one to precede the leader's reap.

        Yields:
            The signals sent, in order.
        """
        real_killpg = os.killpg
        sent: list[signal.Signals] = []

        def checked_signal(pid: int, sig: signal.Signals) -> None:
            """Fail if the leader was already released, then signal its group."""
            status = os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            self.assertTrue(status is None or status.si_pid == pid)
            sent.append(sig)
            real_killpg(pid, sig)

        with mock.patch.object(core.process.os, "killpg", side_effect=checked_signal):
            yield sent

    def test_cancelling_the_run_ends_a_running_child(self) -> None:
        """End a test process that runs in its own session, which a terminal interrupt never reaches."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            worker, results = self._run_captured_in_thread(
                self._marked_child_command(
                    directory, f"time.sleep(3); pathlib.Path({str(directory / 'leaked')!r}).touch()"
                )
            )
            self._wait_for_file(directory / "ready")
            core.process._TESTS_CANCELLED.set()
            worker.join(20)
            self.assertFalse(worker.is_alive())
            self.assertNotEqual(results[0].returncode, 0)
            self.assertFalse(results[0].timed_out)
            self.assertFalse((directory / "leaked").exists())

    @unittest.skipIf(os.name == "nt", "Process groups are POSIX only")
    def test_timeout_signals_the_group_of_a_leader_that_exited_before_its_descendant(self) -> None:
        """Kill a descendant that holds the output pipes after its leader exited, without a late unowned signal."""
        self.addCleanup(core.process._TESTS_CANCELLED.clear)
        descendant = "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(5)"
        leader = f"import subprocess, sys; subprocess.Popen([sys.executable, '-c', {descendant!r}])"
        with self._record_group_signals() as sent:
            result = core.process._run_captured([sys.executable, "-c", leader], Path.cwd(), dict(os.environ), 1)
        self.assertTrue(result.timed_out)
        self.assertEqual(sent, [signal.SIGTERM, signal.SIGKILL])
        self.assertNotIn("did not close their output streams", result.stderr)

    @unittest.skipIf(os.name == "nt", "Process groups are POSIX only")
    def test_terminating_a_reaped_process_sends_no_group_signal(self) -> None:
        """Never signal a group ID after its leader was released, however often cleanup runs."""
        process = subprocess.Popen([sys.executable, "-c", "pass"], start_new_session=True)
        process.wait()
        with mock.patch.object(core.process.os, "killpg") as killpg:
            core.process._terminate_process_tree(process)
            core.process._terminate_process_tree(process)
        killpg.assert_not_called()
        with (
            mock.patch.object(core.process.os, "waitid", return_value=None) as waitid,
            mock.patch.object(core.process.os, "killpg") as killpg,
        ):
            core.process._terminate_process_tree(process)
            core.process._terminate_process_tree(process)
        waitid.assert_not_called()
        killpg.assert_not_called()

    @unittest.skipIf(os.name == "nt", "Process groups are POSIX only")
    def test_captured_test_refuses_to_start_when_the_leader_exit_cannot_be_retained(self) -> None:
        """Start no child when an ignored SIGCHLD or missing waitid support would reap it silently."""
        for name, patch in (
            ("ignored SIGCHLD", mock.patch.object(signal, "getsignal", return_value=signal.SIG_IGN)),
            ("no waitid", mock.patch.object(core.process, "os", SimpleNamespace(name="posix"))),
        ):
            with (
                self.subTest(name),
                patch,
                mock.patch.object(subprocess, "Popen") as popen,
                self.assertRaisesRegex(core.models.ExampleError, "requires waitid"),
            ):
                core.process._run_captured([sys.executable, "-c", "pass"], Path.cwd(), dict(os.environ), 1)
            popen.assert_not_called()

    @unittest.skipIf(os.name == "nt", "Process groups are POSIX only")
    def test_timeout_and_cancellation_together_end_the_child_once_and_report_the_cancel(self) -> None:
        """Resolve a simultaneous timeout and cancellation with one cleanup."""
        self.addCleanup(core.process._TESTS_CANCELLED.clear)
        core.process._TESTS_CANCELLED.set()
        with (
            self._record_group_signals() as sent,
            mock.patch.object(
                core.process, "_terminate_process_tree", wraps=core.process._terminate_process_tree
            ) as terminate,
        ):
            result = core.process._run_captured(
                [sys.executable, "-c", "import time; time.sleep(60)"], Path.cwd(), dict(os.environ), 0
            )
        terminate.assert_called_once()
        self.assertEqual(sent, [signal.SIGTERM, signal.SIGKILL])
        self.assertFalse(result.timed_out)
        self.assertNotEqual(result.returncode, 0)

    @unittest.skipIf(os.name == "nt", "Process groups are POSIX only")
    def test_interrupt_after_cleanup_repeats_it_without_another_group_signal(self) -> None:
        """Clean up again when an interrupt arrives during capture, without signaling a released group."""
        self.addCleanup(core.process._TESTS_CANCELLED.clear)
        with (
            self._record_group_signals() as sent,
            mock.patch.object(subprocess.Popen, "communicate", side_effect=KeyboardInterrupt),
            self.assertRaises(KeyboardInterrupt),
        ):
            core.process._run_captured(
                [sys.executable, "-c", "import time; time.sleep(60)"], Path.cwd(), dict(os.environ), 0
            )
        self.assertEqual(sent, [signal.SIGTERM, signal.SIGKILL])

    def test_test_jobs_abort_ends_a_running_captured_child(self) -> None:
        """Stop a concurrent run by having each running test's owner thread end its own child."""
        examples = (self._example("blocked"), self._example("failing"))
        tests = tuple((example, example.tests[0]) for example in examples)
        results: list = []
        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)

            def execute(example: SimpleNamespace, *_: object, **__: object) -> None:
                """Run a long child in one test and fail the other once that child is up."""
                if example.id == "failing":
                    self._wait_for_file(directory / "ready")
                    raise RuntimeError("unexpected")
                results.append(
                    core.process._run_captured(self._marked_child_command(directory), Path.cwd(), dict(os.environ), 120)
                )

            with patch_core("_test_example", side_effect=execute):
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(RuntimeError):
                        core.execution._run_tests(
                            tests, {"blocked": Path(), "failing": Path()}, core.output._JUnitReport(None), None, 2
                        )
        self.assertNotEqual(results[0].returncode, 0)
        self.assertFalse(results[0].timed_out)
        self.assertFalse(core.process._TESTS_CANCELLED.is_set())

    def test_test_jobs_print_each_tests_output_as_one_block_after_its_starting_line(self) -> None:
        """Keep a test's command, output, and result together while other tests run."""
        examples = (self._example("a"), self._example("b"))
        barrier = threading.Barrier(2, timeout=5)

        def execute(
            example: SimpleNamespace, test: SimpleNamespace, build: object, runtime: object, output: object
        ) -> None:
            """Wait for the other test to start, then write several lines of output."""
            barrier.wait()
            for line in range(3):
                output.print(f"{example.id} output {line}")

        status, _, stdout, _ = self._run_test_command(examples, execute, "--test-jobs", "2")
        self.assertEqual(status, 0)
        lines = stdout.splitlines()
        for name in ("a", "b"):
            self.assertIn(f"Starting {name}:first", lines)
            first = lines.index(f"{name} output 0")
            self.assertEqual(lines[first : first + 3], [f"{name} output {line}" for line in range(3)])
            self.assertTrue(lines[first + 3].startswith(f"Finished {name}:first: passed"))
            self.assertLess(lines.index(f"Starting {name}:first"), first)

    def test_test_jobs_report_every_failure_in_discovery_order(self) -> None:
        """Keep running after a failure and name the failed tests in discovery order, whatever finishes first."""
        examples = tuple(self._example(name, ("first", "second")) for name in ("a", "b", "c"))
        failing = {("c", "first"), ("a", "second")}

        def execute(example: SimpleNamespace, test: SimpleNamespace, *_: object, **__: object) -> None:
            """Record the run and apply the scenario of this test."""
            if example.id == "a":
                time.sleep(0.05)  # Let the later examples finish first.
            if (example.id, test.name) in failing:
                raise core.models.ExampleError(f"{example.id}:{test.name} broke")

        status, suite, stdout, stderr = self._run_test_command(examples, execute, "--test-jobs", "3")
        self.assertEqual(status, 1)
        self.assertEqual(len(suite), 6)
        self.assertEqual(suite.get("failures"), "2")
        self.assertIn("2 of 6 tests failed: a:second, c:first", stdout)
        self.assertIn("Error: a:second broke", stderr)
        self.assertIn("Error: c:first broke", stderr)

    def test_test_jobs_buffer_each_tests_output_as_one_block(self) -> None:
        """Print a concurrent test's output only when it finishes, in order, and route errors to stderr."""
        stdout, stderr = io.StringIO(), io.StringIO()
        first, second = core.output._BufferedOutput(), core.output._BufferedOutput()
        first.print("first start")
        second.print("second start")
        first.print("first warning", file=stderr)
        first.print("first end", end="")
        with mock.patch.object(sys, "stdout", stdout), mock.patch.object(sys, "stderr", stderr):
            self.assertEqual(stdout.getvalue(), "")
            second.flush()
            first.flush()
            first.flush()  # A second flush has nothing left to write.
        self.assertEqual(stdout.getvalue(), "second start\nfirst start\nfirst end")
        self.assertEqual(stderr.getvalue(), "first warning\n")

    def test_job_limits_must_be_positive(self) -> None:
        """Reject zero, negative, and non-numeric build, compile, and test job counts before any work."""
        self.assertEqual(example_request(["test"]).test_jobs, 1)
        self.assertEqual(example_request(["test", "--test-jobs", "4"]).test_jobs, 4)
        for option in ("--build-jobs", "--compile-jobs", "--test-jobs"):
            for value in ("0", "-1"):
                with self.subTest(option=option, value=value):
                    with self.assertRaisesRegex(ValueError, "Job limits must be positive integers"):
                        example_request(["test", option, value])
            with self.subTest(option=option, value="many"), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    example_request(["test", option, "many"])
                self.assertEqual(error.exception.code, 2)

    def test_test_no_build_rejects_examples_without_current_builds(self) -> None:
        """Fail each test of a stale or missing build instead of running old outputs."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "results.xml"
            tests = (SimpleNamespace(name="first", arguments=()),)
            examples = tuple(
                SimpleNamespace(id=name, tests=tests, requirements=SimpleNamespace(platforms=(), depends=(), system=()))
                for name in ("current", "stale")
            )
            stderr = io.StringIO()
            request = example_request(["test", "--installed", "--no-build", "--junit-output", str(path)])
            with (
                mock.patch.object(sys, "stderr", stderr),
                patch_core("_load_collection", return_value=(examples, ())),
                patch_core("_collect_python_packages", return_value=()),
                patch_core("_collect_cpp_packages", return_value=()),
                patch_core("_require_python_dependencies", return_value=None),
                patch_core("_require_cpp_dependencies", return_value=None),
                patch_core("_find_runnable_examples", return_value=["current"]) as find,
                patch_core("_test_example") as run,
                contextlib.redirect_stdout(io.StringIO()),
            ):
                self.assertEqual(execute(request), 1)
            find.assert_called_once()
            self.assertEqual(find.call_args.kwargs["selected_examples"], examples)
            self.assertEqual([call.args[0].id for call in run.call_args_list], ["current"])
            self.assertIn("Example stale has no current successful build", stderr.getvalue())
            suite = ET.parse(path).getroot()
            self.assertIsNone(suite[0].find("failure"))
            self.assertIsNotNone(suite[1].find("failure"))

    @unittest.skipIf(examples_integration is None, "Requires Python 3.11 or newer")
    def test_integration_streams_output_and_reports_expected_failures_as_passes(self) -> None:
        """Keep output available for assertions while showing phase progress in CI."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phases.xml"
            report = core.output._JUnitReport(path, "examples.integration")
            token = examples_integration._PHASE_REPORT.set(report)
            output = io.StringIO()
            try:
                with contextlib.redirect_stdout(output):
                    result = examples_integration._run_checked("Smoke", [sys.executable, "-c", "print('hello')"])
                    examples_integration._run_expect_failure(
                        "Rejection",
                        [sys.executable, "-c", "raise SystemExit('expected diagnostic')"],
                        "expected diagnostic",
                    )
                    with self.assertRaises(RuntimeError):
                        examples_integration._run_checked("Smoke", [sys.executable, "-c", "raise SystemExit(2)"])
            finally:
                examples_integration._PHASE_REPORT.reset(token)
            self.assertIn("hello", result)
            self.assertIn("Starting examples.integration:Smoke", output.getvalue())
            self.assertIn("hello", output.getvalue())
            self.assertIn("Finished examples.integration:Rejection: passed", output.getvalue())
            suite = ET.parse(path).getroot()
            self.assertEqual([case.get("name") for case in suite], ["Smoke", "Rejection", "Smoke (2)"])
            self.assertEqual(suite.get("failures"), "1")
            self.assertEqual(suite[-1].get("process_exit_code"), "2")


class DependencyRecoveryCommandTests(unittest.TestCase):
    """Keep dependency failures actionable without changing runtime arguments."""

    def test_invalid_build_root_does_not_create_a_setup_log(self) -> None:
        """Leave a rejected source directory unchanged when reporting validation errors."""
        with tempfile.TemporaryDirectory() as directory:
            examples_dir = Path(directory) / "source" / "examples"
            examples_dir.mkdir(parents=True)
            stderr = io.StringIO()
            request = example_request(
                ["build", "--installed", "--plain", "--build-root", str(examples_dir)], source_root=Path(directory)
            )
            with (
                mock.patch.object(sys, "stderr", stderr),
                patch_core("_load_collection", return_value=((), ())),
                patch_core("_load_system_requirements"),
                patch_core("_validate_python_version"),
            ):
                self.assertEqual(execute(request), 1)
            self.assertIn("Error: Build root must remain outside source/examples", stderr.getvalue())
            self.assertEqual(list(examples_dir.iterdir()), [])

    def test_setup_validation_failure_reports_and_records_retained_log(self) -> None:
        """Expose setup details when a successful installer produces an invalid target."""
        with tempfile.TemporaryDirectory() as directory:
            build_root = Path(directory).resolve() / "build"
            example = SimpleNamespace(
                id="demo",
                requirements=SimpleNamespace(
                    platforms=(),
                    depends=(),
                    python_packages=(core.manifest._PythonPackageRequirement("absent-fixture-package", "1.0"),),
                    cpp_packages=(),
                ),
            )

            def install_without_packages(
                requirements: object,
                destination: Path,
                working_directory: Path,
                environment: dict[str, str],
                config: object,
                *,
                no_deps: bool = False,
            ) -> None:
                """Run an installer that succeeds without populating its target.

                Args:
                    requirements: Dependency declarations supplied to the installer.
                    destination: Installer target directory.
                    working_directory: Directory in which to run the command.
                    environment: Process environment.
                    config: Unused dependency settings.
                    no_deps: Whether to skip resolving transitive dependencies.
                """
                core.process._run_checked(
                    [sys.executable, "-c", "print('Would install absent-fixture-package-1.0')"],
                    working_directory,
                    environment,
                )

            stderr = io.StringIO()
            request = example_request(["build", "--installed", "--plain", "--build-root", str(build_root), "demo"])
            with (
                mock.patch.object(sys, "stderr", stderr),
                patch_core("_load_collection", return_value=((example,), ())),
                patch_core("_load_system_requirements"),
                patch_core("_validate_python_version"),
                mock.patch.object(importlib.util, "find_spec", return_value=object()),
                patch_core("_install_python_dependencies", side_effect=install_without_packages),
                patch_core("_build_example") as build,
            ):
                self.assertEqual(execute(request), 1)
            build.assert_not_called()
            logs = list((build_root / "logs").glob("setup-*.log"))
            self.assertEqual(len(logs), 1)
            diagnostic = stderr.getvalue()
            self.assertIn(f"Full setup log: {logs[0].resolve()}", diagnostic)
            self.assertIn("Would install absent-fixture-package-1.0", diagnostic)
            error = "Error: Python dependency installation did not produce absent-fixture-package==1.0"
            self.assertEqual(diagnostic.count(error), 1)
            self.assertIn(error, logs[0].read_text(encoding="utf-8"))

    def test_verbose_alias_placement_and_runtime_passthrough(self) -> None:
        """Accept the short option before the example selector and pass later options to the example."""
        for option in ("-v", "--verbose"):
            with self.subTest(option=option):
                request = example_request(["run", option, "demo", "--", "--", "-v", "--verbose"])
                self.assertEqual(request.output_mode, "verbose")
                self.assertEqual(request.arguments, ("--", "-v", "--verbose"))
        for command in ("build", "test"):
            self.assertEqual(example_request([command, "-v", "demo"]).output_mode, "verbose")

    def test_recovery_command_preserves_configuration_and_quotes_paths(self) -> None:
        """Reuse the selected checkout, mode, overrides, and native toolchain in a canonical build command."""
        parser = core.arguments.create_parser("test")
        request = example_request(
            [
                "run",
                "--build-root",
                str(Path("build with spaces").resolve()),
                "--source-root",
                "/sources with spaces/checkout",
                "--config",
                "Debug",
                "--cmake",
                "/tools with spaces/cmake",
                "--generator",
                "Visual Studio 17 2022",
                "--generator-platform",
                "x64",
                "--generator-toolset",
                "host=x64",
                "--make-program",
                "/tools with spaces/ninja",
                "--python-override",
                "pkg==2",
                "--allow-incompatible-dependencies",
                "--installed",
                "demo",
            ]
        )
        command = core.dependencies._dependency_build_command(request, "installed", (SimpleNamespace(id="demo"),))
        self.assertEqual(command[:2], ["isaacsim-cli", "build"])
        self.assertEqual(command[-1], "demo")
        recovered = parser.parse_args(command[1:])
        self.assertEqual(recovered.source_root, Path(request.source_root))
        self.assertEqual(recovered.build_root, Path(request.build_root))
        self.assertEqual(recovered.environment, "installed")
        self.assertEqual(recovered.python_overrides, ["pkg==2"])
        self.assertTrue(recovered.allow_incompatible_dependencies)
        for option in ("config", "cmake", "generator", "generator_platform", "generator_toolset", "make_program"):
            self.assertEqual(str(getattr(recovered, option)), getattr(request, option))
        with patch_core("os", SimpleNamespace(name="posix")):
            self.assertEqual(shlex.split(core.dependencies._render_dependency_build_command(command)), command)
        windows_command = [r"C:\Isaac Sim\isaacsim-cli.bat", r"C:\O'Brien & $cache; files", "build", "demo"]
        with patch_core("os", SimpleNamespace(name="nt")):
            self.assertEqual(
                core.dependencies._render_dependency_build_command(windows_command),
                "& 'C:\\Isaac Sim\\isaacsim-cli.bat' 'C:\\O''Brien & $cache; files' 'build' 'demo'",
            )

        request = example_request(
            ["run", "--build-root", "build", "--active-python-dependencies", "--installed", "demo"]
        )
        command = core.dependencies._dependency_build_command(request, "installed", (SimpleNamespace(id="demo"),))
        self.assertNotIn("--workspace", command)
        self.assertTrue(parser.parse_args(command[1:]).active_python_dependencies)

        # Named tests recover through their examples' build selectors, with the launcher of a developer checkout.
        request = example_request(["test", "--build-root", "build", "--no-build", "demo:one", "demo:two", "other:one"])
        command = core.dependencies._dependency_build_command(request, "dev", ())
        launcher = "isaacsim-cli.bat" if os.name == "nt" else "isaacsim-cli.sh"
        self.assertEqual(command[0], str(REPOSITORY_ROOT / launcher))
        recovered = parser.parse_args(command[1:])
        self.assertEqual(recovered.selectors, ["demo", "other"])
        self.assertIsNone(recovered.environment)

    def test_real_dependency_failures_print_recovery_without_launching_tools(self) -> None:
        """Missing or incomplete targets report a command for the current build root."""
        for kind in ("python-missing", "python-invalid", "cpp-missing"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as directory:
                build_root = Path(directory) / "build with spaces"
                python_packages = (
                    ()
                    if kind == "cpp-missing"
                    else (core.manifest._PythonPackageRequirement("absent-fixture-package", "1.0"),)
                )
                cpp_packages = (("fmt", "7.0.3"),) if not python_packages else ()
                example = SimpleNamespace(
                    id="demo",
                    requirements=SimpleNamespace(
                        platforms=(),
                        depends=(),
                        python_packages=python_packages,
                        cpp_packages=cpp_packages,
                    ),
                )
                if kind == "python-invalid":
                    dependency_dir = build_root / core.models.PYTHON_DEPENDENCY_DIRECTORY
                    dependency_dir.mkdir(parents=True)
                    (dependency_dir / core.models.DEPENDENCY_STATE_FILE).write_text(
                        json.dumps(core.dependencies._python_dependency_state(python_packages)), encoding="utf-8"
                    )
                stderr = io.StringIO()
                request = example_request(
                    ["run", "--installed", "--build-root", str(build_root), "--config", "Debug", "demo"]
                )
                with (
                    mock.patch.object(sys, "stderr", stderr),
                    patch_core("_load_collection", return_value=((example,), ())),
                    patch_core("_load_system_requirements"),
                    patch_core("_validate_python_version"),
                    patch_core("_run_checked") as build,
                    patch_core("_run_example") as run,
                ):
                    self.assertEqual(execute(request), 1)
                build.assert_not_called()
                run.assert_not_called()
                diagnostic = stderr.getvalue()
                self.assertIn(
                    "dependencies are invalid" if kind == "python-invalid" else "dependencies are not built", diagnostic
                )
                prompt = "Run in PowerShell: " if os.name == "nt" else "Run: "
                hint = next(line.removeprefix(prompt) for line in diagnostic.splitlines() if line.startswith(prompt))
                if os.name != "nt":
                    command = shlex.split(hint)
                    recovered = core.arguments.create_parser("test").parse_args(command[1:])
                    self.assertEqual(recovered.command, "build")
                    self.assertEqual(recovered.selectors, ["demo"])
                    self.assertEqual(recovered.build_root, build_root.resolve())
                    self.assertEqual(recovered.config, "Debug")
                    self.assertEqual(recovered.environment, "installed")


class CoreHelperTests(unittest.TestCase):
    """Cover shared manifest and developer-environment helpers."""

    def test_policy_example_asset_files_are_in_the_package_inventory(self) -> None:
        """Keep the complete local deployment in the materialized example."""
        example = REPOSITORY_ROOT / "source/examples/series/robot_policy/locomotion"
        files = core.catalog._source_files(example)
        assets = tuple((example / "assets").iterdir())
        for asset in assets:
            with self.subTest(asset=asset.name):
                self.assertIn(asset, files)
        self.assertFalse(any(asset.suffix in {".usd", ".usda", ".usdc", ".usdz"} for asset in assets))

    def _check_example_relative_paths(self, paths: set[str], prefix: Path, collection_files: set[str]) -> set[str]:
        """Validate shared metadata and return example-owned relative paths.

        Args:
            paths: All files in the example's package inventory.
            prefix: Repository-relative example directory.
            collection_files: Expected metadata from the example's enclosing collections.

        Returns:
            Paths owned by the example, relative to its directory.
        """
        owned = {path for path in paths if Path(path).is_relative_to(prefix)}
        self.assertSetEqual(paths - owned, collection_files, "Unexpected or missing collection metadata")
        return {Path(path).relative_to(prefix).as_posix() for path in owned}

    def test_example_relative_paths_accepts_collection_metadata(self) -> None:
        prefix = Path("source/examples/series/robot_policy/locomotion")
        shared = {"source/examples/series/robot_policy/README.md", "source/examples/series/robot_policy/series.toml"}
        paths = {f"{prefix}/main.py", f"{prefix}/assets/policy.onnx"} | shared
        self.assertEqual(self._check_example_relative_paths(paths, prefix, shared), {"main.py", "assets/policy.onnx"})

    def test_example_relative_paths_rejects_unexpected_or_missing_shared_files(self) -> None:
        prefix = Path("source/examples/series/robot_policy/locomotion")
        shared = {"source/examples/series/robot_policy/README.md", "source/examples/series/robot_policy/series.toml"}
        owned = {f"{prefix}/main.py", f"{prefix}/assets/policy.onnx"}
        for paths in (owned, owned | shared | {"source/examples/unrelated/main.py"}):
            with self.subTest(paths=paths), self.assertRaises(AssertionError):
                self._check_example_relative_paths(paths, prefix, shared)

    def test_policy_distribution_contains_each_examples_local_resources(self) -> None:
        """A selected example must carry its code, manifest, and exact bundled bytes."""
        root = REPOSITORY_ROOT
        inventory = core.catalog._serialize_listing(EXAMPLES_DIR, packaging=True)
        examples, collections = core.manifest._load_collection(EXAMPLES_DIR, validate_package_union=False)
        self.assertEqual({entry["id"] for entry in inventory["examples"]}, {example.id for example in examples})
        self.assertFalse(any("robot_policy" in path or "policy_observer" in path for path in inventory["common_files"]))
        entry = next(entry for entry in inventory["examples"] if entry["id"] == "robot_policy.locomotion")
        prefix = Path("source/examples/series/robot_policy/locomotion")
        paths = set(entry["files"])
        self.assertNotIn((prefix / "example_setup.py").as_posix(), paths)
        for relative in (
            "main.py",
            "test.py",
            "unit_tests.py",
            "assets/physx_env.yaml",
            "assets/h1_physx_IO_descriptors.yaml",
            "assets/provenance.json",
            "tests/test_example_setup.py",
            "tests/data/h1_physx_reference.npz",
        ):
            self.assertIn((prefix / relative).as_posix(), paths)
        provenance = json.loads((root / prefix / "assets/provenance.json").read_text(encoding="utf-8"))
        model = provenance["models"]["h1_physx"]
        path = prefix / "assets" / model["model"]
        self.assertIn(path.as_posix(), paths)
        self.assertEqual(hashlib.sha256((root / path).read_bytes()).hexdigest(), model["model-sha256"])
        self.assertNotIn((prefix / "assets/inputs.json").as_posix(), paths)
        # Compare paths relative to the example, so a reintroduced helper package or a non-ONNX model is caught.
        collection_files = {
            (collection.root / name).relative_to(root).as_posix()
            for collection in collections
            if (root / prefix).is_relative_to(collection.root)
            for name in ("README.md", "series.toml")
        }
        relative_paths = self._check_example_relative_paths(paths, prefix, collection_files)
        self.assertFalse(
            any(part.startswith("robot_policy/") for part in relative_paths),
            f"The example must not ship a helper package: {sorted(relative_paths)}",
        )
        self.assertFalse(any(path.endswith(".pt") for path in relative_paths))
        self.assertFalse(any("newton" in path for path in relative_paths))
        self.assertIn("assets/policy.onnx", relative_paths)

    def test_execute_request_builds_with_the_selected_toolchain(self) -> None:
        """Pass the selected toolchain and effective compile jobs to the example builder."""
        example = SimpleNamespace(id="demo", requirements=SimpleNamespace(platforms=(), depends=()))
        runtime = core.models._RuntimeContext({"demo": Path("python")}, None)
        for options, cmake, compile_jobs in (
            (["--cmake", "cmake-tool", "--build-jobs", "2"], "cmake-tool", 1),
            (["--build-jobs", "2", "--compile-jobs", "3"], "environment-cmake", 3),
            ([], "environment-cmake", None),
        ):
            with self.subTest(options=options), tempfile.TemporaryDirectory() as directory:
                build_root = Path(directory).resolve() / "build"
                request = example_request(
                    ["build", "--installed", "--config", "Debug", "--build-root", str(build_root), *options]
                )
                with (
                    mock.patch.dict(os.environ, {"CMAKE_COMMAND": "environment-cmake"}),
                    patch_core("_load_collection", return_value=((example,), ())),
                    patch_core("_load_system_requirements", return_value="requirements"),
                    patch_core("_validate_python_version"),
                    patch_core("_prepare_dependencies", return_value=runtime),
                    patch_core(
                        "_build_examples", side_effect=lambda selected, build, *args, **kwargs: build(selected[0])
                    ),
                    patch_core("_build_example", return_value=Path("out")) as build_example,
                ):
                    self.assertEqual(execute(request), 0)
                build_example.assert_called_once_with(
                    example,
                    runtime=core.models._RuntimeContext({"demo": Path("python")}, None, (example,)),
                    system_requirements="requirements",
                    build_root=build_root,
                    cmake=cmake,
                    config="Debug",
                    generator=None,
                    generator_platform=None,
                    generator_toolset=None,
                    make_program=None,
                    developer_build=None,
                    compile_jobs=compile_jobs,
                )

    def test_published_flag_must_be_boolean(self) -> None:
        """Default to published and reject other types with the manifest location."""
        self.assertTrue(core.manifest._read_published({}, "context"))
        self.assertFalse(core.manifest._read_published({"published": False}, "context"))
        with self.assertRaisesRegex(core.models.ExampleError, r"context\.published must be a boolean"):
            core.manifest._read_published({"published": "no"}, "context")

    def test_developer_environment_is_active_needs_marker_and_interpreter(self) -> None:
        """Require both the environment marker and the developer interpreter."""
        with tempfile.TemporaryDirectory() as directory:
            library_build_dir = Path(directory)
            build = SimpleNamespace(library_build_dir=library_build_dir, python=Path(sys.executable))
            marker = core.models.DEVELOPER_ENVIRONMENT_VARIABLE
            with mock.patch.dict(os.environ, {marker: str(library_build_dir.resolve())}):
                self.assertTrue(core.build._developer_environment_is_active(build))
                other = SimpleNamespace(library_build_dir=library_build_dir, python=library_build_dir / "python")
                self.assertFalse(core.build._developer_environment_is_active(other))
            with mock.patch.dict(os.environ, {marker: "elsewhere"}):
                self.assertFalse(core.build._developer_environment_is_active(build))


@unittest.skipIf(examples_integration is None, "Requires Python 3.11 or newer")
class ExampleTestGroupTests(unittest.TestCase):
    """Keep the split experiment exhaustive and reject accidental empty selections."""

    def test_published_examples_belong_to_exactly_one_group(self) -> None:
        root = EXAMPLES_DIR
        expected = {
            core.manifest._read_toml(path / "isaacsim.toml")["id"]
            for path in core.manifest._discover_published_example_roots(root)
        }
        selected = []
        for group in ("asset", "simulation", "robot_motion", "rendering", "other"):
            selected.extend(examples_integration._select_test_group(root, group))
        self.assertEqual(set(selected), expected)
        self.assertEqual(len(selected), len(expected))
        self.assertEqual(examples_integration._select_test_group(root, "integration"), [])

    def test_simulation_owned_examples_remain_in_simulation_group(self) -> None:
        """Keep the simulation module's examples in their CI partition after a namespace change."""
        selected = set(examples_integration._select_test_group(EXAMPLES_DIR, "simulation"))
        expected = {
            "simulation.multirate.cpp",
            "simulation.multirate.python",
            "simulation.multiprocess.cpp",
            "simulation.multiprocess.python",
            "simulation.remote_physics.python",
        }
        self.assertTrue(expected <= selected, expected - selected)
        self.assertTrue(expected.isdisjoint(examples_integration._select_test_group(EXAMPLES_DIR, "other")))

    def test_shard_requirements_exclude_unselected_examples(self) -> None:
        root = EXAMPLES_DIR
        selected = examples_integration._select_test_group(root, "asset")
        requirements = examples_integration._read_required_surfaces(root, selected)
        self.assertIn("isaacsim_asset", requirements)
        self.assertNotIn("isaacsim_rendering", requirements)
        self.assertIn("isaacsim_physics_engines_physx", requirements)  # Asset examples simulate imported assets.
        self.assertGreater(len(examples_integration._read_required_surfaces(root)), len(requirements))

    def test_unknown_or_empty_groups_fail(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            for group in ("typo", "asset"):
                with self.assertRaises(ValueError):
                    examples_integration._select_test_group(Path(directory), group)


class NpmApplicationBuildTests(unittest.TestCase):
    """Require application compilation before launching generated clients."""

    def test_build_installs_generated_manifest_and_runs_build_script(self) -> None:
        """Generate package.json from the dependencies, install them, and run build.mjs."""
        npm = shutil.which("npm.cmd" if sys.platform == "win32" else "npm")
        if npm is None:
            self.skipTest("npm is required for the npm adapter regression test")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / "client"
            tool = root / "tool"
            package.mkdir()
            tool.mkdir()
            (tool / "package.json").write_text('{"name": "fixture-tool", "version": "1.0.0"}', encoding="utf-8")
            (package / "build.mjs").write_text(
                "import fs from 'node:fs'; fs.copyFileSync('node_modules/fixture-tool/package.json', 'built.txt');",
                encoding="utf-8",
            )
            pixi = core.models._CppDependencyEnvironment(pixi=root / "pixi", manifest=root / "pixi.toml")
            example = SimpleNamespace(
                build=SimpleNamespace(path=package),
                requirements=SimpleNamespace(cpp_packages=(("nodejs", "26.12.1"),)),
            )

            def run_node(command: list[str], cwd: Path, environment: dict[str, str]) -> None:
                # Exercise real offline npm/Node; the separate wrapping test checks the Pixi prefix.
                command = command[command.index("--") + 1 :]
                if command[0] == "npm":
                    command[0] = npm
                subprocess.run(command, cwd=cwd, env=environment, check=True)

            with (
                mock.patch.dict(os.environ, {"npm_config_offline": "true", "npm_config_cache": str(root / "cache")}),
                patch_core("_run_checked", side_effect=run_node),
            ):
                core.build._build_npm_example(example, pixi, {"fixture-tool": "file:../tool"})
            self.assertEqual(
                json.loads((package / "package.json").read_text(encoding="utf-8")),
                {"type": "module", "dependencies": {"fixture-tool": "file:../tool"}},
            )
            self.assertTrue((package / "built.txt").is_file())

    def test_build_uses_pixi_node_without_system_tools(self) -> None:
        """Run npm and Node inside the prepared environment without searching the host PATH."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pixi = core.models._CppDependencyEnvironment(pixi=root / "pixi", manifest=root / "pixi.toml")
            example = SimpleNamespace(
                build=SimpleNamespace(path=root),
                requirements=SimpleNamespace(cpp_packages=(("nodejs", "26.12.1"),)),
            )
            with (
                patch_core("_run_checked") as run,
                mock.patch.object(shutil, "which", side_effect=AssertionError("Host tool lookup")),
                mock.patch.dict(os.environ, {"PIXI_FROZEN": "1", "pixi_locked": "1"}),
            ):
                core.build._build_npm_example(example, pixi, {"typescript": "5.9.3"})
            prefix = [
                str(pixi.pixi),
                "run",
                "--manifest-path",
                str(pixi.manifest),
                "--no-config",
                "--no-install",
                "--locked",
                "--",
            ]
            self.assertEqual(
                [call.args[0] for call in run.call_args_list],
                [[*prefix, "npm", "install", "--no-audit", "--no-fund"], [*prefix, "node", "build.mjs"]],
            )
            for call in run.call_args_list:
                self.assertNotIn("PIXI_FROZEN", call.args[2])
                self.assertNotIn("pixi_locked", call.args[2])

    def test_build_rejects_missing_pixi_environment(self) -> None:
        """Reject missing prepared dependencies before writing a manifest or launching tools."""
        with tempfile.TemporaryDirectory() as directory:
            package = Path(directory)
            example = SimpleNamespace(
                id="applications.test",
                build=SimpleNamespace(path=package),
                requirements=SimpleNamespace(cpp_packages=(("nodejs", "26.12.1"),)),
            )
            with patch_core("_run_checked") as run:
                with self.assertRaisesRegex(core.models.ExampleError, "unavailable C\\+\\+ dependency environment"):
                    core.build._build_npm_example(example, None, {})
            run.assert_not_called()
            self.assertFalse((package / "package.json").exists())

    def test_adapter_rejects_paths_outside_application(self) -> None:
        """Keep the npm package inside its owning application directory."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaises(core.models.ExampleError):
                core.manifest._load_build_configuration({"adapter": "npm", "path": "../client"}, root, "build")
            package = root / "client"
            package.mkdir()
            with self.assertRaisesRegex(core.models.ExampleError, "build.mjs"):
                core.manifest._load_build_configuration({"adapter": "npm", "path": "client"}, root, "build")
            (package / "build.mjs").write_text("", encoding="utf-8")
            build = core.manifest._load_build_configuration({"adapter": "npm", "path": "client"}, root, "build")
            self.assertEqual(build.path, package.resolve())

    def test_npm_failure_stops_application_build(self) -> None:
        """Propagate the npm adapter's failure before an application can launch."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / "client"
            manifest = root / "sdk" / "package.json"
            manifest.parent.mkdir()
            manifest.write_text('{"name": "@isaacsim/application"}', encoding="utf-8")
            example = SimpleNamespace(
                id="applications.test",
                root=root,
                build=core.manifest._BuildConfiguration(adapter="npm", path=package),
                requirements=SimpleNamespace(
                    platforms=(),
                    depends=(),
                    npm_packages=(("typescript", "5.9.3"),),
                    modules=(core.models.ModuleRequirement("isaacsim_application", ("npm", "python")),),
                ),
            )
            with (
                mock.patch.object(
                    importlib.metadata,
                    "files",
                    return_value=[SimpleNamespace(name="package.json", locate=lambda: manifest)],
                ) as files,
                patch_core("_build_npm_example", side_effect=core.models.ExampleError("type error")) as build,
            ):
                with self.assertRaisesRegex(core.models.ExampleError, "type error"):
                    core.build._build_example(
                        example,
                        runtime=core.models._RuntimeContext({}, None),
                        system_requirements=None,
                        build_root=root,
                        cmake="cmake",
                        config="Release",
                        generator=None,
                        generator_platform=None,
                        generator_toolset=None,
                        make_program=None,
                    )
            files.assert_called_once_with("isaacsim_application")
            build.assert_called_once_with(
                example,
                None,
                {"typescript": "5.9.3", "@isaacsim/application": f"file:{manifest.parent}"},
            )


@unittest.skipIf(examples_integration is None, "Examples integration tests require Python 3.11 or newer")
class PolicyProviderIntegrationTests(unittest.TestCase):
    """Keep optional policy environments separate from the default example overlay."""

    def test_provider_checks_overlap_the_example_run(self) -> None:
        """Start the background operation before the foreground one finishes, and wait for both."""
        started = threading.Event()
        finished = []

        def background() -> None:
            started.set()
            finished.append("background")

        def foreground() -> None:
            self.assertTrue(started.wait(timeout=30), "The background operation did not start")
            finished.append("foreground")

        examples_integration._run_alongside(background, foreground)
        self.assertCountEqual(finished, ["background", "foreground"])

    def test_overlapped_failures_are_raised_after_both_finish(self) -> None:
        """Raise a background failure after a passing foreground, and prefer the foreground failure."""
        calls = []

        def fail(name: str) -> None:
            calls.append(name)
            raise RuntimeError(name)

        with self.assertRaisesRegex(RuntimeError, "background"):
            examples_integration._run_alongside(lambda: fail("background"), lambda: calls.append("foreground"))
        self.assertCountEqual(calls, ["background", "foreground"])
        calls.clear()
        with self.assertRaisesRegex(RuntimeError, "foreground"):
            examples_integration._run_alongside(lambda: fail("background"), lambda: fail("foreground"))
        self.assertCountEqual(calls, ["background", "foreground"])

    def _sleep_in_background(self, groups: list[object]) -> None:
        """Run a long child, exposing this background's child group to the test."""
        groups.append(examples_integration._CHILD_GROUP.get())
        examples_integration._run_checked("Sleep", [sys.executable, "-c", "import time; time.sleep(60)"])

    def _wait_for_child(self, groups: list[object]) -> object:
        """Return the background's child group once its child is running."""
        deadline = time.monotonic() + 30
        while not (groups and groups[0].children) and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertTrue(groups and groups[0].children, "The background child did not start")
        return groups[0]

    def test_interrupt_while_waiting_stops_the_background_children(self) -> None:
        """Stop the background's child when the interrupt arrives after the foreground has succeeded."""
        groups: list[object] = []

        def foreground() -> None:
            self._wait_for_child(groups)
            threading.Timer(0.5, _thread.interrupt_main).start()

        begin = time.monotonic()
        with self.assertRaises(KeyboardInterrupt):
            examples_integration._run_alongside(lambda: self._sleep_in_background(groups), foreground)
        self.assertLess(time.monotonic() - begin, 30)
        self.assertFalse(groups[0].children)

    def test_interrupt_after_a_foreground_failure_stops_the_background_children(self) -> None:
        """Stop the background's child when the interrupt arrives while waiting after the foreground failed."""
        groups: list[object] = []

        def foreground() -> None:
            self._wait_for_child(groups)
            threading.Timer(0.5, _thread.interrupt_main).start()
            raise RuntimeError("foreground")

        begin = time.monotonic()
        with self.assertRaises(KeyboardInterrupt):
            examples_integration._run_alongside(lambda: self._sleep_in_background(groups), foreground)
        self.assertLess(time.monotonic() - begin, 30)
        self.assertFalse(groups[0].children)

    def test_background_failure_is_noted_when_both_fail(self) -> None:
        """Keep the background failure visible when the foreground failure is the one raised."""

        def fail(message: str) -> None:
            raise RuntimeError(message)

        with self.assertRaisesRegex(RuntimeError, "foreground") as raised:
            examples_integration._run_alongside(lambda: fail("provider broke"), lambda: fail("foreground"))
        self.assertIn("provider broke", "".join(raised.exception.__notes__))

    def test_interrupt_stops_the_background_children(self) -> None:
        """Kill the background's streamed child on an interrupt instead of waiting for it to finish."""
        groups: list[object] = []

        def interrupt() -> None:
            self._wait_for_child(groups)
            raise KeyboardInterrupt

        begin = time.monotonic()
        with self.assertRaises(KeyboardInterrupt):
            examples_integration._run_alongside(lambda: self._sleep_in_background(groups), interrupt)
        self.assertLess(time.monotonic() - begin, 30)
        self.assertFalse(groups[0].children)

    def test_interrupt_stops_children_that_start_afterwards(self) -> None:
        """Kill a background child that starts only after the interrupt was handled, and only that one."""
        groups: list[object] = []

        def background() -> None:
            group = examples_integration._CHILD_GROUP.get()
            # Start the child only once the interrupt has been handled, so only the start-time check can stop it.
            deadline = time.monotonic() + 30
            while not group.stopping and time.monotonic() < deadline:
                time.sleep(0.01)
            self._sleep_in_background(groups)

        def interrupt() -> None:
            raise KeyboardInterrupt

        begin = time.monotonic()
        with self.assertRaises(KeyboardInterrupt) as raised:
            examples_integration._run_alongside(background, interrupt)
        self.assertLess(time.monotonic() - begin, 30)
        self.assertIn("Sleep failed", "".join(raised.exception.__notes__))
        # Stopping is scoped to that background, so later children in this process still run.
        self.assertIsNone(examples_integration._CHILD_GROUP.get())
        examples_integration._run_checked("Unrelated", [sys.executable, "-c", "pass"])

    def test_full_integration_schedules_providers_by_owning_group_not_example_id(self) -> None:
        """Run providers once in robot_motion, including after H1 is renamed or omitted."""
        for group, selectors, expected in (
            ("robot_motion", ["robot_policy.locomotion"], {"providers", "examples"}),
            ("robot_motion", ["robot_policy.renamed"], {"providers", "examples"}),
            ("robot_motion", ["demo.microduck.navigation"], {"providers", "examples"}),
            *(
                (group, ["robot_policy.locomotion"], {"examples"})
                for group in ("asset", "simulation", "rendering", "other")
            ),
        ):
            with (
                self.subTest(group=group, selectors=selectors),
                tempfile.TemporaryDirectory() as directory,
                mock.patch.dict(os.environ, {"ISAACSIM_EXAMPLES_TEST_GROUP": group}),
            ):
                root = Path(directory)
                requirements = root / "requirements.toml"
                requirements.write_text("")
                arguments = SimpleNamespace(
                    examples_dir=root / "source/examples",
                    test_root=root / "tests",
                    python=Path(sys.executable),
                    system_requirements_file=requirements,
                    metrics_output=None,
                )
                calls = []
                # Both sides must be running at once to pass the barrier; a serial order times out instead.
                both_running = threading.Barrier(2, timeout=10)

                def providers(*_: object, **options: object) -> None:
                    self.assertEqual(options, {"selectors": selectors})
                    calls.append("providers")
                    both_running.wait()

                def examples(*_: object) -> None:
                    calls.append("examples")
                    if "providers" in expected:
                        both_running.wait()

                with (
                    mock.patch.object(examples_integration, "_read_example_parallelism", return_value=(1, 1)),
                    mock.patch.object(examples_integration, "_select_test_group", return_value=selectors),
                    mock.patch.object(examples_integration, "_install_declared_requirements"),
                    mock.patch.object(examples_integration, "_reject_installed_build_paths"),
                    mock.patch.object(examples_integration, "_runtime_environment", return_value={}),
                    mock.patch.object(
                        examples_integration,
                        "_copy_authored_tree",
                        side_effect=lambda _, destination: destination.mkdir(parents=True, exist_ok=True),
                    ),
                    mock.patch.object(examples_integration, "_run_policy_provider_tests", side_effect=providers),
                    mock.patch.object(examples_integration, "_run_checked", side_effect=examples),
                    mock.patch.object(examples_integration, "_cli_command", return_value=[]),
                    mock.patch.object(examples_integration, "_build_options", return_value=[]),
                    mock.patch.object(
                        examples_integration,
                        "_validate_materialized_roots",
                        side_effect=lambda _: calls.append("validate"),
                    ),
                ):
                    examples_integration._run_full_integration(arguments)
                self.assertEqual(set(calls[:-1]), expected)
                self.assertEqual(len(calls), len(expected) + 1)
                self.assertEqual(calls[-1], "validate")

    def test_overlapped_phases_reach_the_caller_report(self) -> None:
        """Copy context variables so phases measured in the thread join the integration report."""
        report = object()
        seen = []
        token = examples_integration._PHASE_REPORT.set(report)
        try:
            examples_integration._run_alongside(
                lambda: seen.append(examples_integration._PHASE_REPORT.get()), lambda: None
            )
        finally:
            examples_integration._PHASE_REPORT.reset(token)
        self.assertEqual(seen, [report])

    def test_policy_provider_checks_isolate_environment(self) -> None:
        """Exclude example overlays without changing the asset configuration."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build_root = root / "build"
            overlay = build_root / "python-dependencies"
            sdk = root / "sdk"
            arguments = SimpleNamespace(
                examples_dir=root / "source/examples",
                test_root=root / "tests",
                python=Path(sys.executable),
                junit_output=root / "examples.xml",
            )
            # Keep publicly exported fixtures independent of internal storage endpoints.
            # Provider isolation depends on the URI scheme, not the address.
            asset_roots = (
                (None, None),
                ("", ""),
                ("  ", "  "),
                ("ovstorage://fixture/assets", "ovstorage://fixture/assets"),
                ("  OVSTORAGE://mirror/assets  ", "  OVSTORAGE://mirror/assets  "),
                (str(root / "mirror"), str(root / "mirror")),
                ("relative/mirror", "relative/mirror"),
                (r"C:\assets\mirror", r"C:\assets\mirror"),
                ((root / "mirror").as_uri(), (root / "mirror").as_uri()),
                ("http://mirror/assets", "http://mirror/assets"),
                ("https://mirror/assets", "https://mirror/assets"),
                ("s3://unsupported/assets", "s3://unsupported/assets"),
            )
            for asset_root, expected_root in asset_roots:
                with self.subTest(asset_root=asset_root):
                    environment = {"PYTHONPATH": os.pathsep.join((str(sdk), str(overlay))), "OTHER": "preserve"}
                    if asset_root is not None:
                        environment["ISAACSIM_ASSET_ROOT"] = asset_root
                    original = environment.copy()

                    def check_parent_environment(*_: object) -> None:
                        """Keep the shared input and process environment unchanged during launch."""
                        self.assertEqual(environment, original)
                        self.assertEqual(dict(os.environ), original)

                    with (
                        mock.patch.dict(os.environ, original, clear=True),
                        mock.patch.object(
                            examples_integration, "_run_checked", side_effect=check_parent_environment
                        ) as run,
                    ):
                        examples_integration._run_policy_provider_tests(
                            arguments, environment, root / "materialized", build_root
                        )
                        self.assertEqual(dict(os.environ), original)
                    _, command, isolated, cwd = run.call_args.args
                    expected = {**original, "PYTHONPATH": str(sdk)}
                    if expected_root is None:
                        expected.pop("ISAACSIM_ASSET_ROOT", None)
                    else:
                        expected["ISAACSIM_ASSET_ROOT"] = expected_root
                    self.assertEqual(isolated, expected)
                    self.assertIsNot(isolated, environment)
                    self.assertEqual(environment, original)
                    self.assertNotIn("--h1-rollout", command)
                    self.assertNotIn("--examples-root", command)
                    self.assertNotIn(str(root / "materialized/series/robot_policy"), command)
                    self.assertEqual(cwd, root / "materialized")

    def test_policy_provider_checks_do_not_run_unpublished_h1(self) -> None:
        """The full-suite workspace contains authored files for unpublished examples too."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            examples = root / "materialized"
            rollout = examples / "series/robot_policy/locomotion/test.py"
            rollout.parent.mkdir(parents=True)
            rollout.touch()
            rollout.with_name("isaacsim.toml").write_text(
                'id = "robot_policy.locomotion"\npublished = false\n', encoding="utf-8"
            )
            arguments = SimpleNamespace(
                examples_dir=root / "source/examples",
                test_root=root / "tests",
                python=Path(sys.executable),
                junit_output=None,
            )
            with mock.patch.object(examples_integration, "_run_checked") as run:
                examples_integration._run_policy_provider_tests(
                    arguments, {"PYTHONPATH": str(root / "sdk")}, examples, root / "build"
                )
            self.assertNotIn("--h1-rollout", run.call_args.args[1])

    def test_policy_provider_checks_use_materialized_h1_rollout_only_when_selected(self) -> None:
        """A copied rollout is not evidence that its example was selected."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            examples = root / "materialized"
            rollout = examples / "series/robot_policy/locomotion/test.py"
            rollout.parent.mkdir(parents=True)
            rollout.touch()
            rollout.with_name("isaacsim.toml").write_text('id = "robot_policy.h1"\n', encoding="utf-8")
            arguments = SimpleNamespace(
                examples_dir=root / "source/examples",
                test_root=root / "tests",
                python=Path(sys.executable),
                junit_output=None,
            )
            args = (arguments, {"PYTHONPATH": str(root / "sdk")}, examples, root / "build")
            for selectors, expected in ((None, True), (["robot_policy.h1"], True), (["demo.other"], False)):
                with self.subTest(selectors=selectors), mock.patch.object(examples_integration, "_run_checked") as run:
                    examples_integration._run_policy_provider_tests(*args, selectors=selectors)
                    command = run.call_args.args[1]
                    if expected:
                        self.assertEqual(command[command.index("--h1-rollout") + 1], str(rollout.resolve()))
                    else:
                        self.assertNotIn("--h1-rollout", command)
            rollout.unlink()
            with self.assertRaisesRegex(FileNotFoundError, "Selected H1 example"):
                examples_integration._run_policy_provider_tests(*args, selectors=["robot_policy.h1"])

    def test_policy_provider_checks_pass_the_selected_h1_benchmark_rollout(self) -> None:
        """Use the materialized benchmark only when it belongs to the test shard."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            examples = root / "source/examples"
            rollout = root / "source/benchmarks/robot_motion/policy/h1/test.py"
            rollout.parent.mkdir(parents=True)
            rollout.touch()
            rollout.with_name("isaacsim.toml").write_text(
                'id = "benchmarks.robot_motion.policy.h1"\n', encoding="utf-8"
            )
            arguments = SimpleNamespace(
                examples_dir=root / "source/examples",
                test_root=root / "tests",
                python=Path(sys.executable),
                junit_output=None,
            )
            args = (arguments, {"PYTHONPATH": str(root / "sdk")}, examples, root / "build")
            for selectors, expected in (
                (None, True),
                (["benchmarks.robot_motion.policy.h1"], True),
                (["demo.other"], False),
            ):
                with self.subTest(selectors=selectors), mock.patch.object(examples_integration, "_run_checked") as run:
                    examples_integration._run_policy_provider_tests(*args, selectors=selectors)
                    command = run.call_args.args[1]
                    if expected:
                        self.assertEqual(command[command.index("--h1-benchmark-rollout") + 1], str(rollout.resolve()))
                    else:
                        self.assertNotIn("--h1-benchmark-rollout", command)
            rollout.unlink()
            with self.assertRaisesRegex(FileNotFoundError, "Selected H1 benchmark"):
                examples_integration._run_policy_provider_tests(*args, selectors=["benchmarks.robot_motion.policy.h1"])

    def test_policy_provider_checks_find_both_h1_rollouts_in_this_repository(self) -> None:
        """A missing manifest only skips a rollout, so pin the paths the provider checks look under."""
        examples = REPOSITORY_ROOT / "source/examples"
        arguments = SimpleNamespace(
            examples_dir=examples,
            test_root=REPOSITORY_ROOT / "tests",
            python=Path(sys.executable),
            junit_output=None,
        )
        with mock.patch.object(examples_integration, "_run_checked") as run:
            examples_integration._run_policy_provider_tests(
                arguments, {"PYTHONPATH": str(REPOSITORY_ROOT / "sdk")}, examples, REPOSITORY_ROOT / "build"
            )
        command = run.call_args.args[1]
        for flag, rollout in (
            ("--h1-rollout", "source/examples/series/robot_policy/locomotion/test.py"),
            ("--h1-benchmark-rollout", "source/benchmarks/robot_motion/policy/h1/test.py"),
        ):
            with self.subTest(flag=flag):
                self.assertIn(flag, command)
                self.assertEqual(command[command.index(flag) + 1], str((REPOSITORY_ROOT / rollout).resolve()))


if __name__ == "__main__":
    unittest.main()
