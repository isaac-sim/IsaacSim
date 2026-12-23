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

"""Tests for Isaac Sim 7.0 library page generation."""

from __future__ import annotations

import importlib.metadata
import json
import os
import shlex
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1]))

import isaacsim_libraries  # noqa: E402
from isaacsim_libraries import (  # noqa: E402
    GenerationError,
    generate_site,
)
from isaacsim_libraries_native_api import (  # noqa: E402
    GENERATED_SUFFIX,
    _collect_api_tree,
    localize_native_api_pages,
)


class ToolCatalogTests(unittest.TestCase):
    def test_static_discovery_and_invalid_entries(self) -> None:
        from source.cli.core.catalog import _load_tools
        from source.cli.core.models import ExampleError

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            root.joinpath("audit.py").write_text('"""Summary.\n\nDetails."""\nraise RuntimeError()\n', encoding="utf-8")
            registry = root / "tools.toml"
            entry = '[[tool]]\nid = "tools.audit"\ntitle = "Audit"\npath = "audit.py"\n'
            registry.write_text(entry + 'references = ["demo"]\n', encoding="utf-8")
            tools = _load_tools(root, {"demo": "Demo"})
            self.assertEqual(tools["tools.audit"]["summary"], "Summary.")
            self.assertEqual(tools["tools.audit"]["body"], "Details.")
            self.assertEqual(tools["tools.audit"]["references"], ["demo"])
            invalid = (
                entry + 'extra = "x"\n',
                entry.replace('title = "Audit"\n', ""),
                entry.replace("tools.audit", "Invalid"),
                entry + entry,
                entry.replace("tools.audit", "demo"),
                entry.replace("audit.py", "../outside.py"),
                entry.replace("audit.py", "missing.py"),
                entry.replace("audit.py", "audit.txt"),
                entry + 'references = ["unknown"]\n',
                entry + 'references = ["tools.audit"]\n',
                entry + 'references = ["demo", "demo"]\n',
            )
            for text in invalid:
                with self.subTest(text=text), self.assertRaises(ExampleError):
                    registry.write_text(text, encoding="utf-8")
                    _load_tools(root, {"demo": "Demo"})
            registry.write_text(entry, encoding="utf-8")
            for content in ("pass\n", "def invalid(:\n"):
                root.joinpath("audit.py").write_text(content, encoding="utf-8")
                with self.subTest(content=content), self.assertRaises(ExampleError):
                    _load_tools(root, {"demo": "Demo"})
            outside = root.parent / f"{root.name}-outside.py"
            outside.write_text('"""Outside."""\n', encoding="utf-8")
            try:
                root.joinpath("escape.py").symlink_to(outside)
                registry.write_text(entry.replace("audit.py", "escape.py"), encoding="utf-8")
                with self.assertRaises(ExampleError):
                    _load_tools(root, {"demo": "Demo"})
            finally:
                outside.unlink()


class ExampleCommandTests(unittest.TestCase):
    """Keep generated commands on the public CLI without preparing a native environment."""

    def test_installed_commands_use_the_public_grammar(self) -> None:
        """Render both installed operations as validated public requests."""
        from source.cli.core.arguments import create_parser, example_request, parse_arguments

        rendered = isaacsim_libraries._example_command_tabs(
            {
                "id": "demo",
                "source_path": "libraries/demo",
                "build_adapter": "none",
                "runs": {"": {"adapter": "command"}},
                "requirements": {},
            },
            {},
        )
        commands = [line for line in rendered if line.startswith("python -m isaacsim_cli ")]
        self.assertEqual(len(commands), 2)
        for operation, command in zip(("build", "run"), commands, strict=True):
            with self.subTest(operation=operation):
                self.assertEqual(
                    command,
                    f"python -m isaacsim_cli {operation} --source-root . "
                    "--installed --active-python-dependencies demo",
                )
                options = parse_arguments(create_parser("test"), shlex.split(command)[3:])
                request = example_request(options, Path.cwd())
                self.assertEqual(request.operation, operation)
                self.assertEqual(request.environment, "installed")
                self.assertTrue(request.active_python_dependencies)
                self.assertEqual(request.selectors, ("demo",))

    def test_prepare_catalog_uses_arguments_accepted_by_the_public_cli(self) -> None:
        """Validate catalog arguments and the default root library-build command."""
        from source.cli.core.arguments import create_parser, parse_arguments

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            catalog = root / "libraries.json"
            catalog.write_text(json.dumps({"schema_version": 1, "release_version": "7.0.0", "distributions": []}))
            output = root / "examples.json"
            command = []
            with (
                mock.patch.object(isaacsim_libraries, "LIBRARY_CATALOG", catalog),
                mock.patch.object(isaacsim_libraries, "EXAMPLE_CATALOG", output),
                mock.patch.object(isaacsim_libraries, "STAGING_PREFIX", root / "staging"),
                mock.patch.object(isaacsim_libraries, "WHEELHOUSE", root / "wheels"),
                mock.patch.object(isaacsim_libraries, "MODULE_PYTHON", Path(sys.executable)),
                mock.patch.object(isaacsim_libraries, "_stage_doxygen_input"),
                mock.patch.object(isaacsim_libraries, "_install_library_components"),
                mock.patch.object(isaacsim_libraries, "_install_python_wheels"),
                mock.patch.object(isaacsim_libraries, "_stage_python_dependencies"),
                mock.patch.object(isaacsim_libraries, "generate_site"),
                mock.patch.object(isaacsim_libraries, "_run", side_effect=command.extend),
            ):
                isaacsim_libraries.prepare(build_libraries=False)
                catalog_command = command.copy()
                command.clear()
                isaacsim_libraries.prepare()
                self.assertEqual(
                    command,
                    [
                        str(isaacsim_libraries.REPOSITORY_ROOT / "build.sh"),
                        "libraries",
                        "--release",
                        "--profile",
                        "standard",
                        "--wheel",
                        "--output-dir",
                        str(root / "wheels"),
                        *catalog_command,
                    ],
                )
                command = catalog_command
            self.assertEqual(
                command[:3], [sys.executable, str(isaacsim_libraries.REPOSITORY_ROOT / "source/cli/_run.py"), "catalog"]
            )
            self.assertEqual(command[3:], ["--output", str(output), "--library-catalog", str(catalog)])
            options = parse_arguments(create_parser("test"), command[2:])
            self.assertEqual(
                (options.command, options.catalog_output, options.library_catalog), ("catalog", output, catalog)
            )


class NativeApiPathTests(unittest.TestCase):
    """Keep native API output inside its generated library tree."""

    @unittest.skipIf(os.name == "nt", "Symlink creation requires Windows developer privileges")
    def test_localize_linked_native_output_preserves_containment(self) -> None:
        """Support the Repo Docs output link without allowing source or destination escapes."""
        for escape in (None, "source", "destination"):
            with (
                self.subTest(escape=escape),
                tempfile.TemporaryDirectory() as temporary,
            ):
                root = Path(temporary)
                source = root / "source"
                libraries = source / "libraries"
                libraries.mkdir(parents=True)
                generated = root / "build" / "native-api"
                generated.mkdir(parents=True)
                (source / "native-api").symlink_to(generated, target_is_directory=True)
                outside = root / "outside"
                outside.mkdir()
                sentinel = outside / "keep.txt"
                sentinel.write_text("unchanged", encoding="utf-8")
                docname = "namespace_isaacsim__common__demo"
                page = generated / f"{docname}{GENERATED_SUFFIX}"
                if escape == "source":
                    page.symlink_to(sentinel)
                else:
                    page.write_text(
                        "Fully qualified name: ``isaacsim::common::demo``\n",
                        encoding="utf-8",
                    )
                if escape == "destination":
                    (libraries / "demo").symlink_to(outside, target_is_directory=True)
                catalog = source / "_native_api_pages.json"
                catalog.write_text(
                    json.dumps(
                        {
                            "schema_version": 1,
                            "modules": [
                                {
                                    "module": "isaacsim.common.demo",
                                    "cpp": {
                                        "source": f"native-api/{docname}",
                                        "destination": "libraries/demo/cpp_api",
                                        "headers": [],
                                    },
                                }
                            ],
                        }
                    ),
                    encoding="utf-8",
                )

                if escape:
                    with self.assertRaisesRegex(RuntimeError, "escapes|must be below libraries"):
                        localize_native_api_pages(source, catalog)
                    self.assertTrue(page.exists())
                    self.assertFalse((libraries / "demo" / "cpp_api").exists())
                else:
                    localize_native_api_pages(source, catalog)
                    destination = libraries / "demo" / "cpp_api"
                    self.assertTrue((destination / f"index{GENERATED_SUFFIX}").is_file())
                    self.assertIn(
                        "Fully qualified namespace:",
                        (destination / "_reference.txt").read_text(),
                    )
                    self.assertFalse(page.exists())
                self.assertTrue((source / "native-api").is_symlink())
                self.assertEqual(sentinel.read_text(encoding="utf-8"), "unchanged")

    @unittest.skipIf(os.name == "nt", "Symlink creation requires Windows developer privileges")
    def test_localize_rejects_destination_symlink_escape(self) -> None:
        """Reject escaped destinations before creating or replacing their contents."""
        for outside_source in (False, True):
            for destination_exists in (False, True):
                with self.subTest(outside_source=outside_source, destination_exists=destination_exists):
                    with tempfile.TemporaryDirectory() as temporary:
                        root = Path(temporary)
                        source = root / "source"
                        libraries = source / "libraries"
                        libraries.mkdir(parents=True)
                        outside = (root if outside_source else source) / "outside"
                        outside.mkdir()
                        (libraries / "redirect").symlink_to(outside, target_is_directory=True)
                        destination = outside / "c_api"
                        if destination_exists:
                            destination.mkdir()
                            (destination / "keep.txt").write_text("unchanged", encoding="utf-8")
                        catalog = source / "_native_api_pages.json"
                        catalog.write_text(
                            json.dumps(
                                {
                                    "schema_version": 1,
                                    "modules": [
                                        {
                                            "module": "demo",
                                            "c": {
                                                "headers": [],
                                                "destination": "libraries/redirect/c_api",
                                            },
                                        }
                                    ],
                                }
                            ),
                            encoding="utf-8",
                        )

                        with self.assertRaisesRegex(RuntimeError, "escapes|must be below libraries"):
                            localize_native_api_pages(source, catalog)

                        self.assertFalse((destination / f"index{GENERATED_SUFFIX}").exists())
                        if destination_exists:
                            self.assertEqual(
                                (destination / "keep.txt").read_text(encoding="utf-8"),
                                "unchanged",
                            )
                        else:
                            self.assertFalse(destination.exists())

    @unittest.skipIf(os.name == "nt", "Symlink creation requires Windows developer privileges")
    def test_localize_allows_destination_symlink_inside_libraries(self) -> None:
        """Preserve links whose generated output stays inside the library tree."""
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary)
            target = source / "libraries" / "demo"
            target.mkdir(parents=True)
            (source / "libraries" / "alias").symlink_to(target, target_is_directory=True)
            catalog = source / "_native_api_pages.json"
            catalog.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "modules": [
                            {
                                "module": "demo",
                                "c": {
                                    "headers": [],
                                    "destination": "libraries/alias/c_api",
                                },
                            }
                        ],
                    }
                ),
                encoding="utf-8",
            )

            localize_native_api_pages(source, catalog)

            self.assertTrue((target / "c_api" / f"index{GENERATED_SUFFIX}").is_file())


class DocumentationDependencyTests(unittest.TestCase):
    """Test dependency staging for standalone documentation builds."""

    @unittest.skipIf(os.name == "nt", "Unix Pixi environment layout")
    def test_pixi_site_packages_deduplicates_compatibility_symlink(self) -> None:
        """Check pixi site packages deduplicates compatibility symlink."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            environments = Path(temporary_directory)
            python_library = environments / "runtime" / "lib"
            site_packages = python_library / "python3.12" / "site-packages"
            site_packages.mkdir(parents=True)
            python_library.joinpath("python3.1").symlink_to("python3.12")

            with mock.patch.object(isaacsim_libraries, "PIXI_ENVIRONMENTS", environments):
                self.assertEqual(isaacsim_libraries._pixi_site_packages("runtime"), site_packages)

    @unittest.skipIf(os.name == "nt", "Unix documentation staging uses directory links")
    def test_stage_python_dependencies_links_external_runtime_packages(self) -> None:
        """Check stage python dependencies links external runtime packages."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_root = Path(temporary_directory)
            environments = temporary_root / "envs"
            runtime = environments / "runtime" / "lib" / "python3.12" / "site-packages"
            native_runtime = environments / "native-runtime" / "lib" / "python3.12" / "site-packages"
            for package_name in (
                "pxr",
                "usd_exchange.libs",
                "newton",
                "numpy",
                "numpy.libs",
                "PIL",
                "pillow.libs",
                "warp",
                "ovstage",
                "ovphysx",
                "ovnewton",
                "ovrtx",
                "ovsensors",
                "ovperf_collector",
            ):
                runtime.joinpath(package_name).mkdir(parents=True)
            for package_name in ("newton_usd_schemas", "physx_usd_schemas"):
                native_runtime.joinpath(package_name).mkdir(parents=True)
            for site_packages, distribution_name, version in (
                (native_runtime, "newton-usd-schemas", "0.5.0"),
                (native_runtime, "physx-usd-schemas", "25.11.1"),
            ):
                metadata = site_packages / f"{distribution_name.replace('-', '_')}-{version}.dist-info"
                metadata.mkdir()
                metadata.joinpath("METADATA").write_text(
                    f"Metadata-Version: 2.4\nName: {distribution_name}\nVersion: {version}\n",
                    encoding="utf-8",
                )

            staging_prefix = temporary_root / "stage"
            with (
                mock.patch.object(isaacsim_libraries, "PIXI_ENVIRONMENTS", environments),
                mock.patch.object(isaacsim_libraries, "STAGING_PREFIX", staging_prefix),
                mock.patch.object(isaacsim_libraries, "_stage_distribution_dependencies") as stage_solver,
            ):
                isaacsim_libraries._stage_python_dependencies()

            stage_solver.assert_called_once_with(
                runtime, staging_prefix / "dependencies/python", ("pin-pink", "pin", "osqp", "typing-extensions")
            )
            dependencies = staging_prefix / "dependencies" / "python"
            for package_name in ("ovstage", "ovphysx", "ovnewton", "ovrtx", "ovsensors", "ovperf_collector"):
                staged_package = dependencies / package_name
                self.assertTrue(staged_package.is_symlink())
                self.assertEqual(staged_package.resolve(), (runtime / package_name).resolve())

            distributions = {
                distribution.metadata["Name"]: distribution.version
                for distribution in importlib.metadata.distributions(path=[str(dependencies)])
            }
            self.assertEqual(distributions["newton-usd-schemas"], "0.5.0")
            self.assertEqual(distributions["physx-usd-schemas"], "25.11.1")


class ParentFacadeTests(unittest.TestCase):
    """Link a parent package's API page to the child modules that document its re-exports."""

    @staticmethod
    def _module(name: str, languages: tuple[str, ...] = ("python",)) -> dict[str, object]:
        return {"name": name, "python_imports": [name], "api_languages": list(languages)}

    def test_child_python_modules_require_a_dotted_boundary_and_a_python_api(self) -> None:
        """Select only Python children below the package, not siblings that share its name prefix."""
        modules = [
            self._module("isaacsim.viewports"),
            self._module("isaacsim.viewports.adapters"),
            self._module("isaacsim.viewports.native", ("cpp",)),
            self._module("isaacsim.viewportsx"),
        ]
        self.assertEqual(
            isaacsim_libraries._child_python_modules(["isaacsim.viewports"], modules), ["isaacsim.viewports.adapters"]
        )
        self.assertEqual(isaacsim_libraries._child_python_modules(["isaacsim.viewports.adapters"], modules), [])

    def test_child_python_modules_match_any_import_and_keep_catalog_order(self) -> None:
        """Match children through any of either module's imports, and list several in catalog order."""
        modules = [
            {"name": "acme.compat", "python_imports": ["acme.other", "acme.legacy.tools"], "api_languages": ["python"]},
            self._module("acme.robotics.arms"),
            self._module("acme.robotics.arms.grippers"),
        ]
        self.assertEqual(
            isaacsim_libraries._child_python_modules(["acme.robotics", "acme.legacy"], modules),
            ["acme.compat", "acme.robotics.arms", "acme.robotics.arms.grippers"],
        )

    def test_parent_page_links_children_instead_of_documenting_members(self) -> None:
        """Write links to the child pages, so re-exported types are not described twice."""
        with tempfile.TemporaryDirectory() as directory:
            module_directory = Path(directory)
            isaacsim_libraries._generate_missing_api_page(
                module_directory,
                "isaacsim.viewports",
                "python",
                ["isaacsim.viewports"],
                child_modules=["isaacsim.viewports.adapters"],
            )
            page = (module_directory / "api_python.rst").read_text(encoding="utf-8")
        self.assertIn(".. automodule:: isaacsim.viewports\n", page)
        self.assertNotIn(":members:", page)
        self.assertIn(":doc:`isaacsim.viewports.adapters <../isaacsim-viewports-adapters/api_python>`", page)

    def test_deprecated_parent_page_omits_index_entries(self) -> None:
        """Keep a deprecated parent package out of the index, like every other deprecated page."""
        with tempfile.TemporaryDirectory() as directory:
            module_directory = Path(directory)
            isaacsim_libraries._generate_missing_api_page(
                module_directory,
                "isaacsim.core.legacy",
                "python",
                ["isaacsim.core.legacy"],
                no_index=True,
                child_modules=["isaacsim.core.legacy.prims"],
            )
            page = (module_directory / "api_python.rst").read_text(encoding="utf-8")
        self.assertIn(".. automodule:: isaacsim.core.legacy\n   :no-index:", page)


# Public package facade that re-exports the implementation package's __all__.
PUBLIC_FACADE = "from .impl import *\nfrom .impl import __all__ as __all__\n"


class IsaacSimLibrariesGenerationTests(unittest.TestCase):
    """Exercise representative C, C++, Python, and series pages."""

    def setUp(self) -> None:
        """Create temporary authored and generated documentation trees."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        self.authored = self.root / "authored"
        self.output = self.root / "output"
        self.authored.mkdir()
        self.authored.joinpath("index.rst").write_text(
            "Isaac Sim libraries\n===================\n\nRelease 1.0.0.\n\n"
            ".. toctree::\n   :hidden:\n   :maxdepth: 3\n\n"
            "   installation\n   tutorials/index\n   libraries/index\n   catalog/index\n",
            encoding="utf-8",
        )
        self.authored.joinpath("installation.rst").write_text(
            "Install and run\n===============\n\n.. include:: _system_requirements.txt\n",
            encoding="utf-8",
        )
        tutorials = self.authored / "tutorials"
        tutorials.mkdir()
        tutorials.joinpath("index.rst").write_text(
            "Tutorials\n=========\n\n.. include:: _index.txt\n",
            encoding="utf-8",
        )
        tutorials.joinpath("demo-tutorial.rst").write_text(
            "Demo tutorial\n=============\n\nExamples used\n=============\n\n"
            ".. include:: _examples/demo-tutorial.txt\n",
            encoding="utf-8",
        )
        tutorials.joinpath("tutorials.toml").write_text(
            "schema_version = 1\n\n"
            '[[section]]\n\nid = "start"\ntitle = "Start"\nsummary = "Start here."\n\n'
            '[[tutorial]]\n\nid = "demo-tutorial"\ndoc = "demo-tutorial"\n'
            'title = "Demo tutorial"\nsummary = "Learn the demo."\nsection = "start"\n'
            'examples = [{ id = "demo", role = "Provides the runnable workflow." }]\n',
            encoding="utf-8",
        )
        system_requirements = self.root / "source" / "libraries" / "system_requirements.toml"
        system_requirements.parent.mkdir(parents=True)
        system_requirements.write_text(
            'cmake_minimum_version = "3.26"\n'
            'cmake_policy_maximum_version = "4.3"\n'
            "c_standard = 11\n"
            "cpp_standard = 17\n"
            'python_version = "3.12"\n',
            encoding="utf-8",
        )
        module_root = self.root / "source" / "libraries" / "module"
        module_root.joinpath("docs").mkdir(parents=True)
        module_root.joinpath("docs", "index.rst").write_text(
            ".. _module:\n\nisaacsim.common.demo\n====================\n\nAuthoritative overview content.\n\n"
            ".. toctree::\n\n   api_c\n   api_cpp\n   concepts\n",
            encoding="utf-8",
        )
        module_root.joinpath("docs", "api_cpp.rst").write_text(
            "C++ guide\n=========\n\n.. isaacsim-libraries-api-guide-start\n",
            encoding="utf-8",
        )
        module_root.joinpath("docs", "api_c.rst").write_text(
            "C guide\n=======\n\n.. isaacsim-libraries-api-guide-start\n",
            encoding="utf-8",
        )
        module_root.joinpath("docs", "concepts.rst").write_text(
            "Concepts\n========\n\nAdditional authored content.\n",
            encoding="utf-8",
        )
        distribution_root = self.root / "source" / "libraries" / "distribution" / "docs"
        distribution_root.mkdir(parents=True)
        distribution_root.joinpath("index.rst").write_text(
            "isaacsim_common\n===============\n\nAuthoritative distribution overview.\n",
            encoding="utf-8",
        )
        distribution_root.parent.joinpath("pyproject.toml").write_text(
            '[project]\nname = "isaacsim_common"\ndescription = "Common library infrastructure"\n',
            encoding="utf-8",
        )
        schema_distribution_root = self.root / "source" / "libraries" / "schema-distribution" / "docs"
        schema_distribution_root.mkdir(parents=True)
        schema_distribution_root.joinpath("index.rst").write_text(
            "isaacsim_robot_schema\n=====================\n\nRobot schema overview.\n",
            encoding="utf-8",
        )
        schema_distribution_root.parent.joinpath("pyproject.toml").write_text(
            '[project]\nname = "isaacsim-robot-schema"\ndescription = "Robot schema helpers"\n',
            encoding="utf-8",
        )
        deprecated_distribution_root = self.root / "source" / "libraries" / "deprecated-distribution" / "docs"
        deprecated_distribution_root.mkdir(parents=True)
        deprecated_distribution_root.joinpath("index.rst").write_text(
            "isaacsim_deprecated\n===================\n\nDeprecated compatibility APIs.\n",
            encoding="utf-8",
        )
        deprecated_distribution_root.parent.joinpath("pyproject.toml").write_text(
            '[project]\nname = "isaacsim-deprecated"\ndescription = "Deprecated compatibility APIs"\n',
            encoding="utf-8",
        )
        example_root = self.root / "source" / "examples" / "demo"
        example_root.mkdir(parents=True)
        example_root.joinpath("README.md").write_text("# Demo\n", encoding="utf-8")
        example_root.joinpath("main.py").write_text("print('demo')\n", encoding="utf-8")
        example_root.joinpath("settings.toml").write_text("enabled = true\n", encoding="utf-8")
        example_root.joinpath("texture.png").write_bytes(b"\x89PNG\r\n")

        self.library_catalog = self.root / "libraries.json"
        self.library_catalog.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "release_version": "1.0.0",
                    "distributions": [
                        {
                            "name": "isaacsim_common",
                            "complete": True,
                            "dependencies": [],
                            "documentation_root": "source/libraries/distribution/docs",
                            "modules": [
                                {
                                    "name": "isaacsim.common.demo",
                                    "documentation_root": "source/libraries/module/docs",
                                    "public_headers": {
                                        "c": ["source/libraries/module/include/isaacsim/demo.h"],
                                        "cpp": ["source/libraries/module/include/isaacsim/demo.hpp"],
                                    },
                                    "python_imports": ["isaacsim.common.demo"],
                                    "api_languages": ["c", "cpp", "python"],
                                },
                                {
                                    "name": "isaacsim.common.schema",
                                    "documentation_root": "",
                                    "public_headers": {"c": [], "cpp": []},
                                    "python_imports": [],
                                    "api_languages": [],
                                },
                                {
                                    "name": "isaacsim.common.facade",
                                    "documentation_root": "",
                                    "public_headers": {"c": [], "cpp": []},
                                    "python_imports": ["isaacsim.common.facade"],
                                    "api_languages": ["python"],
                                },
                                {
                                    "name": "isaacsim.common.facade.child",
                                    "documentation_root": "",
                                    "public_headers": {"c": [], "cpp": []},
                                    "python_imports": ["isaacsim.common.facade.child"],
                                    "api_languages": ["python"],
                                },
                            ],
                        },
                        {
                            "name": "isaacsim_robot_schema",
                            "complete": True,
                            "dependencies": [],
                            "documentation_root": "source/libraries/schema-distribution/docs",
                            "modules": [
                                {
                                    "name": "usd.schema.isaac",
                                    "documentation_root": "",
                                    "public_headers": {
                                        "c": [],
                                        "cpp": ["source/libraries/schema/include/isaacsim/robot/schema.hpp"],
                                    },
                                    "python_imports": ["usd.schema.isaac"],
                                    "api_languages": ["cpp", "python"],
                                }
                            ],
                        },
                        {
                            "name": "isaacsim_deprecated",
                            "complete": True,
                            "dependencies": ["isaacsim_common"],
                            "documentation_root": "source/libraries/deprecated-distribution/docs",
                            "modules": [
                                {
                                    "name": "isaacsim.deprecated.demo",
                                    "documentation_root": "",
                                    "public_headers": {"c": [], "cpp": []},
                                    "python_imports": ["isaacsim.core.demo"],
                                    "api_languages": ["python"],
                                }
                            ],
                        },
                        {
                            "name": "isaacsim_internal",
                            "complete": False,
                            "dependencies": [],
                            "documentation_root": "",
                            "modules": [
                                {
                                    "name": "isaacsim.internal.demo",
                                    "documentation_root": "",
                                    "public_headers": {"c": [], "cpp": []},
                                    "python_imports": ["isaacsim.internal.demo"],
                                    "api_languages": ["python"],
                                }
                            ],
                        },
                    ],
                }
            ),
            encoding="utf-8",
        )
        self.example_catalog = self.root / "examples.json"
        self.example_catalog.write_text(
            json.dumps(
                {
                    "schema_version": 6,
                    "release_version": "1.0.0",
                    "examples": [
                        {
                            "id": "demo",
                            "title": "Demo",
                            "summary": "A mixed API example.",
                            "source_path": "demo",
                            "readme_path": "demo/README.md",
                            "owners": ["isaacsim.common.demo"],
                            "topics": ["logging"],
                            "categories": ["getting_started"],
                            "group": "series",
                            "requirements": {
                                "distributions": ["isaacsim_common"],
                                "python_packages": ["transitions==0.9.3"],
                                "cpp_packages": ["fmt==7.0.3"],
                                "capabilities": ["cpu"],
                            },
                            "entry_point": "main.py",
                            "build_adapter": "none",
                            "runs": {
                                "": {
                                    "adapter": "python",
                                    "path": "main.py",
                                    "arguments": [],
                                }
                            },
                            "languages": ["cpp", "python"],
                            "series_id": "learn",
                            "series_position": 1,
                            "level": "beginner",
                        }
                    ],
                    "series": [
                        {
                            "id": "learn",
                            "title": "Learn",
                            "summary": "Learn in order.",
                            "kind": "sequence",
                            "readme_path": "demo/README.md",
                            "steps": ["demo"],
                        }
                    ],
                }
            ),
            encoding="utf-8",
        )

    def tearDown(self) -> None:
        """Remove the temporary documentation tree."""
        self.temporary_directory.cleanup()

    def test_example_commands_use_cli(self) -> None:
        """Generated commands offer CLI workspaces and source-checkout launchers."""
        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )
        page = (self.output / "examples" / "items" / "demo.md").read_text(encoding="utf-8")
        self.assertIn("isaacsim-cli run demo", page)
        self.assertIn("./isaacsim-cli.sh run demo", page)
        self.assertIn(r".\isaacsim-cli.bat run demo", page)
        self.assertLess(page.index("Isaac Sim CLI"), page.index("Source checkout"))
        self.assertIn("Your Python environment", page)
        self.assertLess(page.index("Source checkout"), page.index("## Metadata"))
        self.assertNotIn("python source/examples/examples.py", page)

    def test_root_module_distribution_keeps_authored_api_guides(self) -> None:
        """Combine root-module guides with generated APIs without duplicating the distribution overview."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        distribution = catalog["distributions"][0]
        distribution["modules"] = distribution["modules"][:1]
        module = distribution["modules"][0]
        module["source_root"] = "source/libraries/distribution"
        module["documentation_root"] = ""
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")
        docs = self.root / distribution["documentation_root"]
        module_docs = self.root / "source/libraries/module/docs"
        for path in module_docs.iterdir():
            docs.joinpath(path.name).write_text(path.read_text(encoding="utf-8"), encoding="utf-8")

        generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

        destination = self.output / "libraries/isaacsim-common"
        module_directory = destination / "isaacsim-common-demo"
        self.assertTrue(module_directory.is_dir())
        self.assertFalse((destination / "api_c.rst").exists())
        self.assertFalse((destination / "api_cpp.rst").exists())
        self.assertTrue((destination / "concepts.rst").is_file())
        self.assertTrue((module_directory / "api_python.rst").is_file())
        self.assertFalse((module_directory / "_api_cpp_guide.txt").exists())
        self.assertIn("C++ guide", (destination / "_api_cpp_guide.txt").read_text(encoding="utf-8"))
        index = (destination / "index.rst").read_text(encoding="utf-8")
        self.assertIn("Authoritative overview content.", index)
        self.assertIn("   isaacsim-common-demo/c_api/index", index)
        self.assertIn("   isaacsim-common-demo/cpp_api/index", index)
        self.assertIn("   concepts", index)
        self.assertIn("isaacsim-common-demo/index", index)
        module_index = (module_directory / "index.rst").read_text(encoding="utf-8")
        self.assertNotIn("Authoritative overview content.", module_index)
        self.assertNotIn("cpp_api/index", module_index)
        self.assertNotIn("c_api/index", module_index)
        self.assertIn("   api_python", module_index)
        self.assertNotIn("   api_cpp\n", index)
        native_catalog = json.loads((self.output / "_native_api_pages.json").read_text(encoding="utf-8"))
        self.assertEqual(
            native_catalog["modules"][0]["cpp"]["destination"],
            "libraries/isaacsim-common/isaacsim-common-demo/cpp_api",
        )
        self.assertEqual(native_catalog["modules"][0]["cpp"]["guide"], "libraries/isaacsim-common/_api_cpp_guide.txt")
        python_index = (self.output / "api/python.rst").read_text(encoding="utf-8")
        self.assertIn("../libraries/isaacsim-common/isaacsim-common-demo/api_python", python_index)

    def test_root_module_rejects_authored_python_api_page(self) -> None:
        """Reject a root module's authored Python API page instead of generating a second copy."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        distribution = catalog["distributions"][0]
        distribution["modules"] = distribution["modules"][:1]
        module = distribution["modules"][0]
        module["source_root"] = "source/libraries/distribution"
        module["documentation_root"] = ""
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")
        docs = self.root / distribution["documentation_root"]
        docs.joinpath("api_python.rst").write_text("Python API\n==========\n", encoding="utf-8")

        with self.assertRaisesRegex(GenerationError, "cannot author api_python.rst.*document the API in docstrings"):
            generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

    def test_generated_python_page_leaves_reexports_to_their_owner(self) -> None:
        """A generated page names, but does not document again, objects that their owners' pages document."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        common = catalog["distributions"][0]
        common["modules"][0]["source_root"] = "source/libraries/module"
        common["modules"] += [
            {
                "name": "isaacsim.common.authored",
                "source_root": "source/libraries/authored",
                "documentation_root": "source/libraries/authored/docs",
                "public_headers": {"c": [], "cpp": []},
                "python_imports": ["isaacsim.common.authored"],
                "api_languages": ["python"],
            },
            {
                "name": "isaacsim.common.host",
                "source_root": "source/libraries/host",
                "documentation_root": "",
                "public_headers": {"c": [], "cpp": []},
                "python_imports": ["isaacsim.common.host"],
                "api_languages": ["python"],
            },
        ]
        # The deprecated module exports Legacy, but its unindexed page cannot hold Legacy's documentation.
        deprecated = catalog["distributions"][2]["modules"][0]
        deprecated["source_root"] = "source/libraries/deprecated"
        deprecated["python_imports"] = ["isaacsim.deprecated.demo"]
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")
        files = {
            # A generated owner page documents its literal __all__.
            "module/python/__init__.py": PUBLIC_FACADE,
            "module/python/impl/__init__.py": (
                "from isaacsim.common.demo.bindings._bindings import Rate, Step\n__all__: list[str] = ['Rate', 'Step']\n"
            ),
            # An authored owner page documents only the names its autodoc directives name.
            "authored/python/__init__.py": PUBLIC_FACADE,
            "authored/python/impl/__init__.py": "from .impl import Error, Code, Hidden\n__all__ = ['Code', 'Error', 'Hidden']\n",
            "authored/docs/index.rst": "Authored\n========\n",
            "deprecated/python/__init__.py": PUBLIC_FACADE,
            "deprecated/python/impl/__init__.py": "from .legacy import Legacy\n__all__ = ['Legacy']\n",
            "authored/docs/api_python.rst": (
                "Authored\n========\n\n.. autoclass:: isaacsim.common.authored.Error\n\n"
                ".. autoclass:: isaacsim.common.authored.Code\n    :members:\n"
            ),
            "host/python/__init__.py": PUBLIC_FACADE,
            "host/python/impl/__init__.py": (
                "from isaacsim.common.authored import Code, Error, Hidden\n"
                "from isaacsim.common.demo import Rate as Pace, Step, Unlisted\n"
                "from isaacsim.common.undocumented import Other\n"
                "from isaacsim.deprecated.demo import Legacy\n"
                "from .owned import Owned\n"
                "class Step(Step):\n    pass\n"
                "__all__ = ['Code', 'Error', 'Hidden', 'Legacy', 'Other', 'Owned', 'Pace', 'Step', 'Unlisted']\n"
            ),
        }
        for relative_path, content in files.items():
            path = self.root / "source/libraries" / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")

        generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

        libraries = self.output / "libraries"
        host_api = (libraries / "isaacsim-common/isaacsim-common-host/api_python.rst").read_text(encoding="utf-8")
        # The aliased Rate is excluded under its exported name; the rebound Step, the name the owner does not export,
        # the name the authored page omits, and the undocumented and deprecated owners' names stay on this page.
        self.assertIn("   :exclude-members: Code, Error, Pace\n", host_api)
        self.assertIn(
            "``isaacsim.common.host`` also re-exports names that their owning modules document: ``Code`` and ``Error`` "
            "from ``isaacsim.common.authored``; ``Pace`` from ``isaacsim.common.demo``.",
            host_api,
        )
        owner_api = (libraries / "isaacsim-common/isaacsim-common-demo/api_python.rst").read_text(encoding="utf-8")
        self.assertNotIn(":exclude-members:", owner_api)
        deprecated_api = (libraries / "isaacsim-deprecated/isaacsim-deprecated-demo/api_python.rst").read_text(
            encoding="utf-8"
        )
        self.assertNotIn(":exclude-members:", deprecated_api)
        self.assertNotIn("also re-exports", deprecated_api)

    def test_autodoc_targets_count_only_indexed_per_object_directives(self) -> None:
        """Only indexed per-object directives at the start of a line document an owner's names."""

        def documented(page: str) -> set[str]:
            return isaacsim_libraries._autodoc_targets(page, "pkg.o")

        self.assertEqual(documented(".. automodule:: pkg.o\n   :members: A\n   :undoc-members:\n"), set())
        self.assertEqual(documented("..\n   .. autoclass:: pkg.o.B\n"), set())
        self.assertEqual(documented(".. autoclass:: pkg.o.B\n   :members:\n   :no-index:\n"), set())
        self.assertEqual(documented(".. autoclass:: pkg.o.B\n   :members:\n\n   Text.\n   :noindex:\n"), set())
        self.assertEqual(documented(".. autoclass:: pkg.o.B.Inner\n"), set())
        self.assertEqual(documented(".. autoclass:: pkg.o.B\n   :no-index-entry:\n"), set())
        self.assertEqual(
            documented(".. autoexception:: pkg.o.E\n\n.. autodata:: pkg.o.D\n\n.. autoattribute:: pkg.o.T\n"),
            {"D", "E", "T"},
        )
        self.assertEqual(
            documented(
                ".. autoclass:: pkg.o.B\n    :members:\n\n.. autofunction:: pkg.o.f\n\n.. autofunction:: pkg.other.C\n"
            ),
            {"B", "f"},
        )

    def test_reexport_guards_follow_the_module_import_name(self) -> None:
        """Pages that do not automodule the module's own package neither exclude nor own re-exports."""
        exports = {
            "pkg.owner": (["A"], {}),
            "pkg.host": (["A"], {"A": ("pkg.owner", "A")}),
        }
        owner = {"name": "pkg.owner", "documentation_root": "", "python_imports": ["pkg.other"]}
        self.assertEqual(isaacsim_libraries._documented_python_names(owner, self.root, exports), set())
        owner["python_imports"] = ["pkg.owner"]
        documented = {"pkg.owner": isaacsim_libraries._documented_python_names(owner, self.root, exports)}
        self.assertEqual(documented, {"pkg.owner": {"A"}})
        self.assertEqual(
            isaacsim_libraries._python_reexports("pkg.host", exports["pkg.host"], documented), {"pkg.owner": ["A"]}
        )
        module_directory = self.root / "generated"
        module_directory.mkdir()
        isaacsim_libraries._generate_missing_api_page(
            module_directory, "pkg.host", "python", ["pkg.host_alias"], reexports={"pkg.owner": ["A"]}
        )
        page = (module_directory / "api_python.rst").read_text(encoding="utf-8")
        self.assertNotIn(":exclude-members:", page)
        self.assertNotIn("also re-exports", page)

    def test_python_exports_treat_any_later_binding_as_owned(self) -> None:
        """Any later binding of an imported name, in any scope or form, makes the name the module's own."""
        implementation = self.root / "source/libraries/scopes/python/impl"
        implementation.mkdir(parents=True)
        implementation.parent.joinpath("__init__.py").write_text(PUBLIC_FACADE, encoding="utf-8")
        implementation.joinpath("__init__.py").write_text(
            "from isaacsim.common.demo import A, B, C, D, E, F, G, H, I, J, K2, L\n"
            "def f():\n    A = 1\n"
            "class K:\n    B = 1\n"
            "values = [C for C in range(2)]\n"
            "try:\n    pass\nexcept ValueError as D:\n    pass\n"
            "match 1:\n    case E:\n        pass\n"
            "def g():\n    global F\n"
            "values = [(H := item) for item in range(2)]\n"
            "def h():\n    I = 0\n    def inner():\n        nonlocal I\n"
            "match [1]:\n    case [*J]:\n        pass\n"
            "match {}:\n    case {**K2}:\n        pass\n"
            "import L.sub\n"
            "__all__ = ['A', 'B', 'C', 'D', 'E', 'F', 'G']\n",
            encoding="utf-8",
        )
        exported, owners = isaacsim_libraries._python_exports(self.root / "source/libraries/scopes")
        self.assertEqual(exported, ["A", "B", "C", "D", "E", "F", "G"])
        self.assertEqual(owners, {"G": ("isaacsim.common.demo", "G")})

    def test_python_exports_star_import_ends_earlier_attribution(self) -> None:
        """A star import may rebind any earlier import, so only imports after it are re-exports."""
        implementation = self.root / "source/libraries/star/python/impl"
        implementation.mkdir(parents=True)
        implementation.parent.joinpath("__init__.py").write_text(PUBLIC_FACADE, encoding="utf-8")
        implementation.joinpath("__init__.py").write_text(
            "from isaacsim.common.demo import A\ntry:\n    from .other import *\nexcept ImportError:\n    pass\n"
            "from isaacsim.common.demo import B\n__all__ = ['A', 'B']\n",
            encoding="utf-8",
        )
        self.assertEqual(
            isaacsim_libraries._python_exports(self.root / "source/libraries/star"),
            (["A", "B"], {"B": ("isaacsim.common.demo", "B")}),
        )

    def test_python_exports_require_safe_sources(self) -> None:
        """Re-exports are read only from an unchanged ``__all__`` that the public package re-exports."""
        implementation = self.root / "source/libraries/sources/python/impl"
        implementation.mkdir(parents=True)
        public = implementation.parent / "__init__.py"
        module_init = implementation / "__init__.py"
        source_root = self.root / "source/libraries/sources"
        module_init.write_text("from isaacsim.common.demo import A\n__all__ = ['A']\n", encoding="utf-8")
        public.write_text("from .impl import A\n__all__ = ['A', 'extra']\n", encoding="utf-8")
        self.assertEqual(isaacsim_libraries._python_exports(source_root), ([], {}))
        public.write_text(PUBLIC_FACADE, encoding="utf-8")
        self.assertEqual(isaacsim_libraries._python_exports(source_root), (["A"], {"A": ("isaacsim.common.demo", "A")}))
        for change in ("__all__.remove('A')\n", "__all__ += ['B']\n", "__all__[:] = []\n"):
            module_init.write_text("from isaacsim.common.demo import A\n__all__ = ['A']\n" + change, encoding="utf-8")
            self.assertEqual(isaacsim_libraries._python_exports(source_root), ([], {}))

    def test_parent_package_is_not_an_owner_of_reexports(self) -> None:
        """A parent package's page lists no members, so a re-export from it stays documented."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        common = catalog["distributions"][0]
        common["modules"][0]["source_root"] = "source/libraries/module"
        common["modules"] += [
            {
                "name": "isaacsim.common.demo.child",
                "documentation_root": "",
                "public_headers": {"c": [], "cpp": []},
                "python_imports": ["isaacsim.common.demo.child"],
                "api_languages": ["python"],
            },
            {
                "name": "isaacsim.common.host",
                "source_root": "source/libraries/host",
                "documentation_root": "",
                "public_headers": {"c": [], "cpp": []},
                "python_imports": ["isaacsim.common.host"],
                "api_languages": ["python"],
            },
        ]
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")
        files = {
            "module/python/__init__.py": PUBLIC_FACADE,
            "module/python/impl/__init__.py": "from .rate import Rate\n__all__ = ['Rate']\n",
            "host/python/__init__.py": PUBLIC_FACADE,
            "host/python/impl/__init__.py": "from isaacsim.common.demo import Rate\n__all__ = ['Rate']\n",
        }
        for relative_path, content in files.items():
            path = self.root / "source/libraries" / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")

        generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

        libraries = self.output / "libraries/isaacsim-common"
        self.assertNotIn(":members:", (libraries / "isaacsim-common-demo/api_python.rst").read_text(encoding="utf-8"))
        host_api = (libraries / "isaacsim-common-host/api_python.rst").read_text(encoding="utf-8")
        self.assertNotIn(":exclude-members:", host_api)
        self.assertNotIn("also re-exports", host_api)

    def test_join_words_lists_names_in_english(self) -> None:
        """Re-export notes read as an English list."""
        self.assertEqual(isaacsim_libraries._join_words(["a"]), "a")
        self.assertEqual(isaacsim_libraries._join_words(["a", "b"]), "a and b")
        self.assertEqual(isaacsim_libraries._join_words(["a", "b", "c"]), "a, b, and c")

    def test_python_exports_ignores_unreadable_modules(self) -> None:
        """A computed ``__all__`` or an unparsable module yields no re-exports instead of failing generation."""
        implementation = self.root / "source/libraries/computed/python/impl"
        implementation.mkdir(parents=True)
        implementation.parent.joinpath("__init__.py").write_text(PUBLIC_FACADE, encoding="utf-8")
        for content in (
            "from isaacsim.common.demo import Rate\n__all__ = [name for name in ('Rate',)]\n",
            "from isaacsim.common.demo import Rate\n__all__ = None\n",
            "from isaacsim.common.demo import (\n",
            "from isaacsim.common.demo import Rate\n__all__ = 'Rate'\n",
            "from isaacsim.common.demo import Rate\n__all__ = {'Rate': 1}\n",
        ):
            implementation.joinpath("__init__.py").write_text(content, encoding="utf-8")
            self.assertEqual(isaacsim_libraries._python_exports(self.root / "source/libraries/computed"), ([], {}))

    def test_python_exports_treats_conditionally_bound_names_as_owned(self) -> None:
        """A name bound again inside a top-level ``try`` block is the module's own, not a re-export."""
        implementation = self.root / "source/libraries/fallback/python/impl"
        implementation.mkdir(parents=True)
        implementation.parent.joinpath("__init__.py").write_text(PUBLIC_FACADE, encoding="utf-8")
        implementation.joinpath("__init__.py").write_text(
            "from isaacsim.common.demo import Rate, Step\n"
            "try:\n    from isaacsim.common.fast import Rate\nexcept ImportError:\n    pass\n"
            "__all__ = ['Rate', 'Step']\n",
            encoding="utf-8",
        )
        self.assertEqual(
            isaacsim_libraries._python_exports(self.root / "source/libraries/fallback"),
            (["Rate", "Step"], {"Step": ("isaacsim.common.demo", "Step")}),
        )

    def test_single_module_group_keeps_separate_module_documentation(self) -> None:
        """A group's module count does not make its distinct source directory a distribution root."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        distribution = catalog["distributions"][0]
        distribution["modules"] = distribution["modules"][:1]
        distribution["modules"][0]["source_root"] = "source/libraries/module"
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

        destination = self.output / "libraries/isaacsim-common"
        self.assertIn("Authoritative distribution overview.", (destination / "index.rst").read_text(encoding="utf-8"))
        module = destination / "isaacsim-common-demo"
        self.assertIn("C++ guide", (module / "_api_cpp_guide.txt").read_text(encoding="utf-8"))
        self.assertIn("isaacsim-common-demo/index", (destination / "index.rst").read_text(encoding="utf-8"))

    def test_generate_site_creates_native_python_and_example_pages(self) -> None:
        """Check generate site creates native python and example pages."""
        application_docs = self.root / "source/applications/apps/viewer/docs"
        application_docs.mkdir(parents=True)
        application_docs.joinpath("index.rst").write_text("Viewer\n======\n", encoding="utf-8")
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["examples"].append(
            {
                **catalog["examples"][0],
                "id": "applications.viewer",
                "title": "Viewer",
                "group": "application",
                "source_path": "../applications/apps/viewer",
                "series_id": None,
                "references": [{"id": "demo", "title": "Demo"}],
            }
        )
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")
        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )
        self.assertTrue((self.output / "applications/viewer/docs/index.rst").is_file())
        app_page = (self.output / "examples/items/applications.viewer.md").read_text(encoding="utf-8")
        self.assertIn("../../applications/viewer/docs/index.rst", app_page)
        self.assertLess(app_page.index("../../applications/viewer/docs/index.rst"), app_page.index("Isaac Sim CLI"))
        self.assertIn("```{toctree}\n:hidden:\n\n../../applications/viewer/docs/index\n", app_page)
        self.assertIn("{doc}`Demo </examples/items/demo>`", app_page)
        self.assertNotIn("{include}", app_page)
        self.assertIn(
            "/examples/items/applications.viewer", (self.output / "applications/index.rst").read_text(encoding="utf-8")
        )
        self.assertFalse((self.output / "api" / "native.rst").exists())
        self.assertFalse((self.output / "api" / "index.rst").exists())
        module_directory = self.output / "libraries" / "isaacsim-common" / "isaacsim-common-demo"
        self.assertFalse((module_directory / "api_c.rst").exists())
        self.assertFalse((module_directory / "api_cpp.rst").exists())
        self.assertTrue((module_directory / "api_python.rst").is_file())
        self.assertTrue((module_directory / "_api_c_guide.txt").is_file())
        self.assertTrue((module_directory / "_api_cpp_guide.txt").is_file())
        self.assertFalse((module_directory / "reference_cpp.rst").exists())
        self.assertIn(
            "C++ guide",
            (module_directory / "_api_cpp_guide.txt").read_text(encoding="utf-8"),
        )
        module_index = (module_directory / "index.rst").read_text(encoding="utf-8")
        self.assertIn("isaacsim.common.demo\n====================", module_index)
        self.assertIn(".. _module:", module_index)
        self.assertIn("Authoritative overview content.", module_index)
        self.assertFalse((module_directory / "_overview.txt").exists())
        self.assertFalse((module_directory / "overview.rst").exists())
        self.assertNotIn("\nAPI reference\n", module_index)
        self.assertIn("api_python", module_index)
        self.assertIn("c_api/index", module_index)
        self.assertIn("cpp_api/index", module_index)
        self.assertIn("concepts", module_index)
        native_api_catalog = json.loads((self.output / "_native_api_pages.json").read_text(encoding="utf-8"))
        self.assertEqual(
            native_api_catalog["modules"][0],
            {
                "c": {
                    "destination": "libraries/isaacsim-common/isaacsim-common-demo/c_api",
                    "guide": "libraries/isaacsim-common/isaacsim-common-demo/_api_c_guide.txt",
                    "headers": ["isaacsim/demo.h"],
                },
                "cpp": {
                    "destination": "libraries/isaacsim-common/isaacsim-common-demo/cpp_api",
                    "guide": "libraries/isaacsim-common/isaacsim-common-demo/_api_cpp_guide.txt",
                    "headers": ["isaacsim/demo.hpp"],
                    "namespace": "isaacsim::common::demo",
                    "source": "native-api/namespace_isaacsim__common__demo",
                },
                "module": "isaacsim.common.demo",
            },
        )
        example_page = (self.output / "examples" / "items" / "demo.md").read_text(encoding="utf-8")
        self.assertNotIn("{literalinclude}", example_page)
        self.assertNotIn("CMakeLists.txt", example_page)
        self.assertNotIn("## Source:", example_page)
        self.assertNotIn("cmake --build build", example_page)
        self.assertNotIn("### Build", example_page)
        self.assertNotIn("### Test", example_page)
        self.assertIn("## Run the example", example_page)
        self.assertIn("run demo", example_page)
        self.assertIn(':start-after: "# Demo"', example_page)
        self.assertIn(":heading-offset: 1", example_page)
        self.assertIn("Entry point: `main.py`", example_page)
        self.assertIn("Source directory: `source/examples/demo`", example_page)
        self.assertIn("Example type: Sequence step", example_page)
        self.assertIn("Languages: C++, Python.", example_page)
        self.assertIn("Categories: getting started.", example_page)
        self.assertIn("APIs: `isaacsim.common.demo`.", example_page)
        self.assertIn("Topics: logging.", example_page)
        self.assertIn("Required external Python packages: `transitions==0.9.3`", example_page)
        self.assertIn("Required external C++ packages: `fmt==7.0.3`", example_page)
        self.assertIn("Series: [Learn](../series/learn.md) (Sequence).", example_page)
        self.assertIn("Level: `beginner`.", example_page)
        self.assertIn("Series position: 1.", example_page)
        self.assertIn("## About this example", example_page)
        self.assertIn("## Related tutorial", example_page)
        self.assertIn("[Demo tutorial](../../tutorials/demo-tutorial.rst)", example_page)
        series_page = (self.output / "examples" / "series" / "learn.md").read_text(encoding="utf-8")
        self.assertIn("## Overview", series_page)
        self.assertIn("Series type: Sequence", series_page)
        self.assertIn("## Steps", series_page)
        examples_index = (self.output / "examples" / "index.rst").read_text(encoding="utf-8")
        self.assertIn("Examples\n========", examples_index)
        self.assertIn("Browse runnable library examples.", examples_index)
        for index in ("language", "api", "topic"):
            self.assertIn(f"<isaacsim-libraries-examples-by-{index}>`", examples_index)
        self.assertNotIn("_examples_runner.txt", examples_index)
        self.assertIn("Standalone examples <groups/focused>", examples_index)
        self.assertIn("Example series <groups/learning>", examples_index)
        catalog_index = (self.output / "catalog/index.rst").read_text(encoding="utf-8")
        self.assertIn("Catalog\n=======", catalog_index)
        self.assertIn("Examples <../examples/index>", catalog_index)
        self.assertIn("Benchmarks <../benchmarks>", catalog_index)
        self.assertIn("Applications <../applications/index>", catalog_index)
        self.assertIn("By API <../examples/indexes/api>", catalog_index)
        self.assertEqual(
            {path.name for path in (self.output / "examples" / "groups").glob("*.rst")},
            {"focused.rst", "demos.rst", "learning.rst"},
        )
        self.assertEqual(
            {path.name for path in (self.output / "examples" / "indexes").glob("*.rst")},
            {"api.rst", "language.rst", "topic.rst"},
        )
        api_index = (self.output / "examples" / "indexes" / "api.rst").read_text(encoding="utf-8")
        self.assertIn(".. _isaacsim-libraries-examples-by-api:", api_index)
        self.assertIn("Catalog by API", api_index)
        # A parent package's page links its child instead of describing the child's re-exported types again.
        common_pages = self.output / "libraries" / "isaacsim-common"
        facade_api = (common_pages / "isaacsim-common-facade" / "api_python.rst").read_text(encoding="utf-8")
        self.assertIn(".. automodule:: isaacsim.common.facade\n", facade_api)
        self.assertNotIn(":members:", facade_api)
        self.assertIn(":doc:`isaacsim.common.facade.child <../isaacsim-common-facade-child/api_python>`", facade_api)
        child_api = (common_pages / "isaacsim-common-facade-child" / "api_python.rst").read_text(encoding="utf-8")
        self.assertIn(".. automodule:: isaacsim.common.facade.child\n   :members:", child_api)
        schema_page = self.output / "libraries" / "isaacsim-common" / "isaacsim-common-schema" / "index.rst"
        self.assertTrue(schema_page.is_file())
        distribution_page = (self.output / "libraries" / "isaacsim-common" / "index.rst").read_text(encoding="utf-8")
        self.assertIn("Authoritative distribution overview.", distribution_page)
        self.assertIn("Release: ``1.0.0``.", distribution_page)
        self.assertFalse((self.output / "libraries" / "isaacsim-common" / "overview").exists())
        self.assertEqual(distribution_page.count("isaacsim.common.schema"), 1)

        site_index = (self.output / "index.rst").read_text(encoding="utf-8")
        self.assertIn("Release 1.0.0.", site_index)
        self.assertNotIn(":caption: Examples", site_index)
        self.assertIn("   :hidden:", site_index)
        self.assertIn("   installation", site_index)
        self.assertIn("   tutorials/index", site_index)
        tutorial_index = (self.output / "tutorials" / "_index.txt").read_text(encoding="utf-8")
        self.assertIn("Start\n=====", tutorial_index)
        self.assertIn(":doc:`Demo tutorial <demo-tutorial>`", tutorial_index)
        tutorial_examples = (self.output / "tutorials" / "_examples" / "demo-tutorial.txt").read_text(encoding="utf-8")
        self.assertIn(":ref:`Demo <isaacsim-libraries-example-demo>`", tutorial_examples)
        self.assertIn("Provides the runnable workflow.", tutorial_examples)
        system_requirements = (self.output / "_system_requirements.txt").read_text(encoding="utf-8")
        self.assertIn("- ``3.12``", system_requirements)
        self.assertIn("- ``3.26`` or newer", system_requirements)
        self.assertIn("- Through ``4.3``", system_requirements)
        self.assertIn("- C11", system_requirements)
        self.assertIn("- C++17", system_requirements)
        self.assertNotIn("   requirements", site_index)
        self.assertTrue((self.output / "installation.rst").is_file())
        self.assertFalse((self.output / "requirements.rst").exists())
        libraries_index = (self.output / "libraries" / "index.rst").read_text(encoding="utf-8")
        self.assertIn("Library inventory", libraries_index)
        self.assertIn("Schema inventory", libraries_index)
        self.assertEqual(libraries_index.count(".. list-table::"), 2)
        self.assertIn("Common library infrastructure.", libraries_index)
        self.assertIn(":doc:`isaacsim-common <isaacsim-common/index>`", libraries_index)
        self.assertIn("isaacsim_usd_schemas <isaacsim-usd-schemas/index>", libraries_index)
        self.assertNotIn("isaacsim_robot_schema <isaacsim-robot-schema/index>", libraries_index)
        self.assertIn(
            "All C and C++ symbols <../native-api/isaacsim-libraries_api>",
            libraries_index,
        )
        self.assertIn("All Python APIs <../api/python>", libraries_index)
        self.assertLess(libraries_index.index("All Python APIs"), libraries_index.index("Library inventory"))
        self.assertIn(".. toctree::\n   :hidden:", libraries_index)
        self.assertNotIn("API by library", libraries_index)
        inventory = (self.output / "_library_inventory.txt").read_text(encoding="utf-8")
        self.assertIn("Current libraries", inventory)
        self.assertIn("Libraries\n---------", inventory)
        self.assertIn("Schemas\n-------", inventory)
        self.assertEqual(inventory.count(".. list-table::"), 2)
        self.assertNotIn(".. mermaid::", inventory)
        self.assertNotIn("-->|depends on|", inventory)
        self.assertIn(":doc:`isaacsim-common <libraries/isaacsim-common/index>`", inventory)
        schema_family = (self.output / "libraries" / "isaacsim-usd-schemas" / "index.rst").read_text(encoding="utf-8")
        self.assertIn("isaacsim_robot_schema <../isaacsim-robot-schema/index>", schema_family)
        self.assertFalse((self.output / "api" / "libraries").exists())
        self.assertFalse((self.output / "libraries" / "isaacsim-internal").exists())
        deprecated_api = (
            self.output / "libraries" / "isaacsim-deprecated" / "isaacsim-deprecated-demo" / "api_python.rst"
        ).read_text(encoding="utf-8")
        self.assertIn(".. automodule:: isaacsim.core.demo", deprecated_api)
        self.assertIn("   :no-index:", deprecated_api)
        self.assertNotIn(
            "isaacsim.internal.demo",
            (self.output / "api" / "python.rst").read_text(encoding="utf-8"),
        )

    def test_display_metadata_values_uses_user_facing_labels(self) -> None:
        """Check display metadata values uses user facing labels."""
        self.assertEqual(
            isaacsim_libraries._display_metadata_values(
                [
                    "c",
                    "cpp",
                    "python",
                    "grpc",
                    "rmpflow",
                    "cumotion",
                    "usd",
                    "json",
                    "imu",
                    "lite_vk",
                ]
            ),
            "C, C++, Python, gRPC, RMPflow, cuMotion, USD, JSON, IMU, lite.vk.",
        )
        self.assertEqual(
            isaacsim_libraries._display_metadata_values(["state_machine"]),
            "state machine.",
        )
        self.assertEqual(
            isaacsim_libraries._display_metadata_heading("state_machine"),
            "State machine",
        )
        self.assertEqual(isaacsim_libraries._display_metadata_heading("grpc"), "gRPC")

    def test_generate_site_links_related_examples_by_stable_id(self) -> None:
        """Generate optional links using resolved titles, independent of source directories."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        example = catalog["examples"][0]
        example["references"] = [{"id": "zeta", "title": "Zeta demo"}, {"id": "beta", "title": "Beta demo"}]
        for reference in example["references"]:
            catalog["examples"].append({**example, **reference, "series_id": None, "references": []})
        for group in ("library", "demo", "series", "benchmark"):
            with self.subTest(group=group):
                example["group"] = group
                self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")
                generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)
                page = (self.output / "examples/items/demo.md").read_text(encoding="utf-8")
                self.assertIn(
                    "## Related examples\n\n- {doc}`Zeta demo </examples/items/zeta>`\n"
                    "- {doc}`Beta demo </examples/items/beta>`",
                    page,
                )
                for target_id in ("zeta", "beta"):
                    target = (self.output / f"examples/items/{target_id}.md").read_text(encoding="utf-8")
                    self.assertNotIn("## Related examples", target)

    def test_generate_site_omits_empty_optional_example_metadata(self) -> None:
        """Check generate site omits empty optional example metadata."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        example = catalog["examples"][0]
        example["categories"] = []
        example["topics"] = []
        example["requirements"]["python_packages"] = []
        example["requirements"]["cpp_packages"] = []
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        example_page = (self.output / "examples" / "items" / "demo.md").read_text(encoding="utf-8")
        self.assertNotIn("## Related examples", example_page)
        self.assertNotIn("- Categories:", example_page)
        self.assertNotIn("- Required external Python packages:", example_page)
        self.assertNotIn("- Required external C++ packages:", example_page)
        examples_index = (self.output / "examples/index.rst").read_text(encoding="utf-8")
        self.assertNotIn("isaacsim-libraries-examples-by-topic", examples_index)
        self.assertIn("isaacsim-libraries-examples-by-language", examples_index)

    def test_generate_site_uses_plural_heading_for_multiple_related_tutorials(
        self,
    ) -> None:
        """Check generate site uses plural heading for multiple related tutorials."""
        tutorials = self.authored / "tutorials"
        tutorials.joinpath("advanced-demo.rst").write_text(
            "Advanced demo\n=============\n\nExamples used\n=============\n\n"
            ".. include:: _examples/advanced-demo.txt\n",
            encoding="utf-8",
        )
        registry = tutorials / "tutorials.toml"
        registry.write_text(
            registry.read_text(encoding="utf-8") + '\n[[tutorial]]\n\nid = "advanced-demo"\ndoc = "advanced-demo"\n'
            'title = "Advanced demo"\nsummary = "Extend the demo."\nsection = "start"\n'
            'examples = [{ id = "demo", role = "Extends the runnable workflow." }]\n',
            encoding="utf-8",
        )

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        example_page = (self.output / "examples" / "items" / "demo.md").read_text(encoding="utf-8")
        self.assertIn("## Related tutorials\n", example_page)

    def test_generate_site_disambiguates_duplicate_titles_in_indexes(self) -> None:
        """Check generate site disambiguates duplicate titles in indexes."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        duplicate = catalog["examples"][0].copy()
        duplicate.update(
            {
                "id": "demo-copy",
                "series_id": "learn-more",
            }
        )
        catalog["examples"].append(duplicate)
        catalog["series"].append(
            {
                "id": "learn-more",
                "title": "Learn More",
                "summary": "Learn another workflow.",
                "kind": "sequence",
                "readme_path": "demo/README.md",
                "steps": ["demo-copy"],
            }
        )
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        language_index = (self.output / "examples" / "indexes" / "language.rst").read_text(encoding="utf-8")
        self.assertIn(":doc:`Demo — Learn <../items/demo>`", language_index)
        self.assertIn(":doc:`Demo — Learn More <../items/demo-copy>`", language_index)

    def test_generate_site_copies_example_documentation_assets_beside_the_item_page(
        self,
    ) -> None:
        """Check generate site copies example documentation assets beside the item page."""
        screenshot = self.root / "source" / "examples" / "demo" / "docs" / "screenshot.png"
        screenshot.parent.mkdir()
        screenshot.write_bytes(b"\x89PNG\r\nviewer")

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        self.assertEqual(
            (self.output / "examples" / "items" / "docs" / "screenshot.png").read_bytes(),
            b"\x89PNG\r\nviewer",
        )

    def test_generate_site_lists_a_demo_without_series_membership(self) -> None:
        """List demos separately from focused examples and series."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["examples"][0]["group"] = "demo"
        catalog["examples"][0]["series_id"] = None
        catalog["series"] = []
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(self.root, self.authored, self.output, self.library_catalog, self.example_catalog)

        self.assertIn("Demos <groups/demos>", (self.output / "examples/index.rst").read_text(encoding="utf-8"))
        self.assertIn("/examples/items/demo", (self.output / "examples/groups/demos.rst").read_text(encoding="utf-8"))
        self.assertNotIn(
            "/examples/items/demo", (self.output / "examples/groups/focused.rst").read_text(encoding="utf-8")
        )
        self.assertIn("Example type: Demo", (self.output / "examples/items/demo.md").read_text(encoding="utf-8"))

    def test_generate_site_lists_a_benchmark_example_on_the_benchmarks_page(
        self,
    ) -> None:
        """Check generate site lists a benchmark example on the benchmarks page."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["examples"][0]["group"] = "benchmark"
        catalog["examples"][0]["series_id"] = None
        catalog["series"] = []
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        self.assertIn(
            "Demo",
            (self.output / "benchmarks" / "_catalog.txt").read_text(encoding="utf-8"),
        )
        self.assertFalse((self.output / "examples" / "groups" / "benchmarks.rst").exists())
        self.assertNotIn(
            "groups/benchmarks",
            (self.output / "examples" / "index.rst").read_text(encoding="utf-8"),
        )

        benchmark_catalog = (self.output / "benchmarks" / "_catalog.txt").read_text(encoding="utf-8")
        self.assertIn("isaacsim-libraries-benchmarking-entries", benchmark_catalog)
        self.assertIn(":doc:`Demo </examples/items/demo>`", benchmark_catalog)
        self.assertIn("   /examples/items/demo", benchmark_catalog)
        for index in (self.output / "examples" / "indexes").glob("*.rst"):
            self.assertIn("../items/demo", index.read_text(encoding="utf-8"))

    def test_generate_site_rejects_a_distribution_without_documentation(self) -> None:
        """Check generate site rejects a distribution without documentation."""
        catalog = json.loads(self.library_catalog.read_text(encoding="utf-8"))
        catalog["distributions"][0]["documentation_root"] = ""
        self.library_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        with self.assertRaisesRegex(GenerationError, "Distribution documentation is missing for isaacsim_common"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_mismatched_package_metadata(self) -> None:
        """Check generate site rejects mismatched package metadata."""
        pyproject = self.root / "source" / "libraries" / "distribution" / "pyproject.toml"
        pyproject.write_text(
            '[project]\nname = "wrong-package"\ndescription = "Common library infrastructure"\n',
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "does not match project.name"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_mismatched_catalog_versions(self) -> None:
        """Check generate site rejects mismatched catalog versions."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["release_version"] = "2.0.0"
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        with self.assertRaisesRegex(GenerationError, "catalog versions differ"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_legacy_example_catalog(self) -> None:
        """Check generate site rejects legacy example catalog."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["schema_version"] = 1
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        with self.assertRaisesRegex(GenerationError, "Unsupported catalog schema"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_renders_collection_examples_without_sequence_navigation(
        self,
    ) -> None:
        """Check generate site renders collection examples without sequence navigation."""
        catalog = json.loads(self.example_catalog.read_text(encoding="utf-8"))
        catalog["series"][0]["kind"] = "collection"
        self.example_catalog.write_text(json.dumps(catalog), encoding="utf-8")

        generate_site(
            self.root,
            self.authored,
            self.output,
            self.library_catalog,
            self.example_catalog,
        )

        example_page = (self.output / "examples" / "items" / "demo.md").read_text(encoding="utf-8")
        self.assertIn("Example type: Collection example", example_page)
        self.assertNotIn("Series position", example_page)
        self.assertNotIn("More in this sequence", example_page)
        series_page = (self.output / "examples" / "series" / "learn.md").read_text(encoding="utf-8")
        self.assertIn("Series type: Collection", series_page)
        self.assertIn("## Examples", series_page)
        self.assertIn("- [Demo](../items/demo.md)", series_page)
        self.assertNotIn("1. [Demo]", series_page)

    def test_generate_site_rejects_an_unknown_tutorial_example(self) -> None:
        """Check generate site rejects an unknown tutorial example."""
        registry = self.authored / "tutorials" / "tutorials.toml"
        registry.write_text(
            registry.read_text(encoding="utf-8").replace(
                '{ id = "demo", role =',
                '{ id = "missing", role =',
            ),
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "is not an example in the catalog: missing"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_a_missing_tutorial_document(self) -> None:
        """Check generate site rejects a missing tutorial document."""
        registry = self.authored / "tutorials" / "tutorials.toml"
        registry.write_text(
            registry.read_text(encoding="utf-8").replace(
                'doc = "demo-tutorial"',
                'doc = "missing-tutorial"',
            ),
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "Tutorial document does not exist"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_an_empty_tutorial_section(self) -> None:
        """Check generate site rejects an empty tutorial section."""
        registry = self.authored / "tutorials" / "tutorials.toml"
        registry.write_text(
            registry.read_text(encoding="utf-8")
            + '\n[[section]]\nid = "empty"\ntitle = "Empty"\nsummary = "No tutorials."\n',
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "sections without tutorials: empty"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_a_tutorial_prerequisite_cycle(self) -> None:
        """Check generate site rejects a tutorial prerequisite cycle."""
        registry = self.authored / "tutorials" / "tutorials.toml"
        registry.write_text(
            registry.read_text(encoding="utf-8").replace(
                'section = "start"',
                'section = "start"\nprerequisites = ["demo-tutorial"]',
            ),
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "Tutorial prerequisite cycle"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_an_unregistered_tutorial_document(self) -> None:
        """Check generate site rejects an unregistered tutorial document."""
        self.authored.joinpath("tutorials", "forgotten.rst").write_text(
            "Forgotten\n=========\n",
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "Tutorial document is not registered"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_rejects_tutorial_metadata_that_can_drift(self) -> None:
        """Check generate site rejects tutorial metadata that can drift."""
        tutorial = self.authored / "tutorials" / "demo-tutorial.rst"
        tutorial.write_text(
            tutorial.read_text(encoding="utf-8") + "\n* **Estimated time:** Five minutes.\n",
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "contains an estimated time"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_generate_site_requires_the_generated_tutorial_example_table(self) -> None:
        """Check generate site requires the generated tutorial example table."""
        tutorial = self.authored / "tutorials" / "demo-tutorial.rst"
        tutorial.write_text(
            tutorial.read_text(encoding="utf-8").replace(
                ".. include:: _examples/demo-tutorial.txt",
                "Examples are listed manually.",
            ),
            encoding="utf-8",
        )

        with self.assertRaisesRegex(GenerationError, "does not include its generated example table"):
            generate_site(
                self.root,
                self.authored,
                self.output,
                self.library_catalog,
                self.example_catalog,
            )

    def test_collect_api_tree_skips_a_missing_child_but_requires_the_root(self) -> None:
        """Check collect api tree skips a missing child but requires the root."""
        native_directory = self.root / "native-api"
        native_directory.mkdir()
        native_directory.joinpath(f"root{GENERATED_SUFFIX}").write_text(
            "Root\n====\n\n.. toctree::\n\n   missing-child\n",
            encoding="utf-8",
        )

        with self.assertWarnsRegex(RuntimeWarning, "child page does not exist"):
            self.assertEqual(_collect_api_tree(native_directory, "root"), {"root"})
        with self.assertRaisesRegex(RuntimeError, "API page does not exist"):
            _collect_api_tree(native_directory, "missing-root")

    def test_localize_native_api_pages_moves_complete_tree_and_rewrites_toctrees(
        self,
    ) -> None:
        """Check localize native api pages moves complete tree and rewrites toctrees."""
        source_root = self.root / "localized"
        native_directory = source_root / "native-api"
        native_directory.mkdir(parents=True)
        root_docname = "namespace_isaacsim__common__demo"
        child_docname = "classisaacsim_1_1common_1_1demo_1_1Widget"
        header_owned_docname = "classisaacsim_1_1shared_1_1HeaderOwned"
        c_function_docname = "function_demo"
        native_directory.joinpath(f"{root_docname}{GENERATED_SUFFIX}").write_text(
            ".. WARNING: generated\n\ndemo\n====\nFully qualified name: ``isaacsim::common::demo``\n\n"
            ".. toctree::\n   :hidden:\n\n   " + child_docname + "\n",
            encoding="utf-8",
        )
        native_directory.joinpath(f"{child_docname}{GENERATED_SUFFIX}").write_text(
            "Widget\n======\n",
            encoding="utf-8",
        )
        native_directory.joinpath(f"{header_owned_docname}{GENERATED_SUFFIX}").write_text(
            "HeaderOwned\n===========\n",
            encoding="utf-8",
        )
        native_directory.joinpath(f"{c_function_docname}{GENERATED_SUFFIX}").write_text(
            "isaacsimDemo\n============\n",
            encoding="utf-8",
        )
        native_directory.joinpath(f"classes{GENERATED_SUFFIX}").write_text(
            "Classes\n=======\n\n.. toctree::\n   :hidden:\n\n   " + child_docname + "\n",
            encoding="utf-8",
        )
        native_directory.joinpath(f"functions{GENERATED_SUFFIX}").write_text(
            "Functions\n=========\n\n.. toctree::\n   :hidden:\n\n   " + c_function_docname + "\n",
            encoding="utf-8",
        )
        guide_directory = source_root / "libraries" / "isaacsim-common" / "isaacsim-common-demo"
        guide_directory.mkdir(parents=True)
        guide_directory.joinpath("_api_c_guide.txt").write_text(
            ".. _demo-c-guide:\n\nC guide\n=======\n\n.. isaacsim-libraries-api-guide-start\n\nUse the C API.\n",
            encoding="utf-8",
        )
        guide_directory.joinpath("_api_cpp_guide.txt").write_text(
            ".. _demo-cpp-guide:\n\nC++ guide\n=========\n\n.. isaacsim-libraries-api-guide-start\n\nUse the C++ API.\n",
            encoding="utf-8",
        )
        catalog_path = source_root / "_native_api_pages.json"
        catalog = {
            "schema_version": 1,
            "modules": [
                {
                    "c": {
                        "destination": "libraries/isaacsim-common/isaacsim-common-demo/c_api",
                        "guide": "libraries/isaacsim-common/isaacsim-common-demo/_api_c_guide.txt",
                        "headers": ["isaacsim/common/demo.h"],
                    },
                    "cpp": {
                        "destination": "libraries/isaacsim-common/isaacsim-common-demo/cpp_api",
                        "guide": "libraries/isaacsim-common/isaacsim-common-demo/_api_cpp_guide.txt",
                        "headers": ["isaacsim/common/demo/HeaderOwned.hpp"],
                        "namespace": "isaacsim::common::demo",
                        "source": f"native-api/{root_docname}",
                    },
                    "module": "isaacsim.common.demo",
                },
            ],
        }
        catalog_path.write_text(json.dumps(catalog), encoding="utf-8")
        doxygen_xml = source_root / "xml"
        doxygen_xml.mkdir()
        doxygen_xml.joinpath(f"{header_owned_docname}.xml").write_text(
            '<?xml version="1.0"?><doxygen><compounddef kind="class" id="'
            + header_owned_docname
            + '"><location file="isaacsim/common/demo/HeaderOwned.hpp"/></compounddef></doxygen>',
            encoding="utf-8",
        )
        doxygen_xml.joinpath("demo_8h.xml").write_text(
            '<?xml version="1.0"?><doxygen><compounddef kind="file" id="demo_8h">'
            '<memberdef kind="function" id="function_demo"><name>isaacsimDemo</name>'
            '<location file="isaacsim/common/demo.h"/>'
            "</memberdef></compounddef></doxygen>",
            encoding="utf-8",
        )

        catalog["modules"][0]["cpp"]["destination"] = "../escaped"
        catalog_path.write_text(json.dumps(catalog), encoding="utf-8")
        with self.assertRaisesRegex(RuntimeError, "escapes the generated source tree"):
            localize_native_api_pages(source_root, catalog_path, doxygen_xml)
        catalog["modules"][0]["cpp"]["destination"] = "libraries/isaacsim-common/isaacsim-common-demo/cpp_api"
        catalog_path.write_text(json.dumps(catalog), encoding="utf-8")
        stale_page = guide_directory / "cpp_api" / f"stale{GENERATED_SUFFIX}"
        stale_page.parent.mkdir()
        stale_page.write_text("Stale\n=====\n", encoding="utf-8")

        localize_native_api_pages(source_root, catalog_path, doxygen_xml)

        destination = source_root / "libraries" / "isaacsim-common" / "isaacsim-common-demo" / "cpp_api"
        c_destination = source_root / "libraries" / "isaacsim-common" / "isaacsim-common-demo" / "c_api"
        self.assertFalse(stale_page.exists())
        self.assertTrue((destination / f"index{GENERATED_SUFFIX}").is_file())
        self.assertTrue((destination / "_reference.txt").is_file())
        self.assertTrue((destination / f"{child_docname}{GENERATED_SUFFIX}").is_file())
        self.assertTrue((destination / f"{header_owned_docname}{GENERATED_SUFFIX}").is_file())
        self.assertFalse((native_directory / f"{root_docname}{GENERATED_SUFFIX}").exists())
        self.assertFalse((native_directory / f"{c_function_docname}{GENERATED_SUFFIX}").exists())
        self.assertTrue((c_destination / f"{c_function_docname}{GENERATED_SUFFIX}").is_file())
        self.assertIn(
            "C guide and API reference",
            (c_destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(
            ".. include:: /libraries/isaacsim-common/isaacsim-common-demo/_api_c_guide.txt",
            (c_destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(
            "isaacsimDemo",
            (c_destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(
            "C++ guide and API reference",
            (destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(
            ".. include:: /libraries/isaacsim-common/isaacsim-common-demo/_api_cpp_guide.txt",
            (destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(
            "Fully qualified namespace: ``isaacsim::common::demo``",
            (destination / "_reference.txt").read_text(encoding="utf-8"),
        )
        self.assertNotIn(
            child_docname,
            (native_directory / f"classes{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertNotIn(
            c_function_docname,
            (native_directory / f"functions{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )
        self.assertIn(child_docname, (destination / "_reference.txt").read_text(encoding="utf-8"))
        self.assertIn(
            f"/libraries/isaacsim-common/isaacsim-common-demo/cpp_api/{header_owned_docname}",
            (destination / f"index{GENERATED_SUFFIX}").read_text(encoding="utf-8"),
        )


if __name__ == "__main__":
    unittest.main()
