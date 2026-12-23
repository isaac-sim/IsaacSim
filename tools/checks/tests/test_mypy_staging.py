# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test staging library packages under their import names for mypy."""

import configparser
import os
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mypy_staging as staging
import run_python_linting as lint


class MypyStagingTests(unittest.TestCase):
    """Package discovery, staging, and diagnostic path mapping."""

    def setUp(self) -> None:
        """Create a library tree with regular, compatibility, and schema packages."""
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name).resolve()
        self.libraries = self.root / "libraries"
        self.exceptions = self._library(
            "isaacsim/common/exceptions", "isaacsim_add_python_module(NAME isaacsim.common.exceptions)\n"
        )
        self.compat = self._library(
            "isaacsim_deprecated/core/utils",
            "isaacsim_add_compat_python_module(NAME isaacsim.deprecated.core.utils IMPORT_NAME isaacsim.core.utils)\n",
        )
        (self.exceptions / "impl" / "errors.py").write_text("value: int = 1\n")
        (self.exceptions / "py.typed").touch()
        (self.exceptions / "notes.txt").write_text("not staged\n")
        # Native binding sources and tests are never packages.
        (self.exceptions.parent / "bindings" / "python").mkdir(parents=True)
        (self.exceptions.parent / "bindings" / "python" / "__init__.py").touch()
        schema = self.libraries / "isaacsim_usd_schemas" / "robot" / "usd" / "schema" / "isaac"
        (schema / "robot_schema").mkdir(parents=True)
        (schema / "__init__.py").touch()
        (schema / "robot_schema" / "__init__.py").write_text("class Classes: ...\n")
        self.schema = schema
        self.stubs = self.root / "build" / "python"
        bindings = self.stubs / "isaacsim" / "common" / "exceptions" / "bindings"
        bindings.mkdir(parents=True)
        (bindings / "__init__.py").touch()
        (bindings / "_bindings.pyi").write_text("class StatusCode: ...\n")
        (bindings / "_bindings.so").write_bytes(b"\0")

    def _library(self, relative: str, cmake: str) -> Path:
        library = self.libraries / relative
        (library / "python" / "impl").mkdir(parents=True)
        (library / "CMakeLists.txt").write_text(cmake)
        (library / "python" / "__init__.py").write_text("from .impl import *\n")
        (library / "python" / "impl" / "__init__.py").write_text("__all__ = []\n")
        return library / "python"

    def _stage(self, base_config: Path | None = None) -> staging.StagedTree:
        packages = staging.discover_packages(self.libraries)
        return staging.stage(packages, base_config, self.root / "staged", [self.stubs], working_dir=self.root)

    def test_discovers_packages_under_import_names(self) -> None:
        """Map path-derived, declared, and schema packages, skipping bindings and caches."""
        cache = self.libraries / ".mypy_cache" / "x" / "python"
        cache.mkdir(parents=True)
        (cache / "__init__.py").touch()
        found = {package.import_name: package.source for package in staging.discover_packages(self.libraries)}
        self.assertEqual(
            found,
            {
                "isaacsim.common.exceptions": self.exceptions,
                "isaacsim.core.utils": self.compat,
                "usd.schema.isaac": self.schema,
            },
        )

    def test_import_name_requires_a_library_package(self) -> None:
        """Reject directories without a CMake library or a package initializer."""
        (self.exceptions.parent / "CMakeLists.txt").unlink()
        self.assertIsNone(staging.import_name_for(self.exceptions, self.libraries))
        self.assertEqual(staging.import_name_for(self.compat, self.libraries), "isaacsim.core.utils")

    def test_stages_sources_and_binding_stubs(self) -> None:
        """Copy Python sources with timestamps and overlay stubs that are not mapped back."""
        os.utime(self.exceptions / "impl" / "errors.py", (1_000_000, 1_000_000))
        tree = self._stage()
        staged = tree.root / "isaacsim/common/exceptions/impl/errors.py"
        self.assertEqual(staged.read_text(), "value: int = 1\n")
        self.assertEqual(staged.stat().st_mtime, 1_000_000)
        self.assertTrue((tree.root / "isaacsim/common/exceptions/py.typed").is_file())
        self.assertFalse((tree.root / "isaacsim/common/exceptions/notes.txt").exists())
        self.assertTrue((tree.root / "isaacsim/common/exceptions/bindings/_bindings.pyi").is_file())
        self.assertFalse((tree.root / "isaacsim/common/exceptions/bindings/_bindings.so").exists())
        self.assertTrue((tree.root / "usd/schema/isaac/robot_schema/__init__.py").is_file())
        self.assertEqual(tree.sources["isaacsim/common/exceptions/impl/errors.py"], self.exceptions / "impl/errors.py")
        self.assertNotIn("isaacsim/common/exceptions/bindings/_bindings.pyi", tree.sources)

    def test_restaging_removes_deleted_sources(self) -> None:
        """Replace the previous staged tree so deleted sources are not checked."""
        self._stage()
        (self.exceptions / "impl" / "errors.py").unlink()
        tree = self._stage()
        self.assertFalse((tree.root / "isaacsim/common/exceptions/impl/errors.py").exists())

    def test_config_extends_base_and_silences_stubs(self) -> None:
        """Keep repository settings, resolve imports from the stage, and ignore stub errors."""
        base = self.root / "mypy.ini"
        base.write_text("[mypy]\nstrict_optional = True\nexclude = (?x)( /tests/ )\n")
        tree = self._stage(base)
        parser = configparser.RawConfigParser()
        parser.read(tree.config)
        self.assertEqual(parser.get("mypy", "strict_optional"), "True")
        self.assertEqual(parser.get("mypy", "exclude"), "(?x)( /tests/ )")
        # Paths are relative to the generated file, so no drive letter reaches mypy's path splitting.
        self.assertEqual(parser.get("mypy", "mypy_path"), "$MYPY_CONFIG_FILE_DIR/packages")
        self.assertEqual(parser.get("mypy", "cache_dir"), "$MYPY_CONFIG_FILE_DIR/.mypy_cache")
        self.assertEqual(tree.config.parent / "packages", tree.root)
        self.assertEqual(parser.get("mypy-isaacsim.common.exceptions.bindings.*", "ignore_errors"), "True")
        self.assertFalse(parser.has_section("mypy-isaacsim.core.utils.bindings.*"))

    def test_config_keeps_existing_paths_and_sections(self) -> None:
        """Extend a configured mypy_path and reuse an existing bindings section."""
        base = self.root / "mypy.ini"
        base.write_text(
            "[mypy]\nmypy_path = stubs\n[mypy-isaacsim.common.exceptions.bindings.*]\nignore_errors = False\n"
        )
        parser = configparser.RawConfigParser()
        parser.read(self._stage(base).config)
        self.assertEqual(
            parser.get("mypy", "mypy_path"), "$MYPY_CONFIG_FILE_DIR/packages,$MYPY_CONFIG_FILE_DIR/../stubs"
        )
        self.assertEqual(parser.get("mypy-isaacsim.common.exceptions.bindings.*", "ignore_errors"), "True")

    def test_config_paths_keep_their_original_base(self) -> None:
        """Resolve inherited paths against the base configuration and the original directory."""
        base = self.root / "config" / "mypy.ini"
        base.parent.mkdir()
        base.write_text(
            "[mypy]\nmypy_path = $MYPY_CONFIG_FILE_DIR/stubs:typings\n"
            "custom_typeshed_dir = $MYPY_CONFIG_FILE_DIR/typeshed\nplugins = checks.py:entry, pydantic.mypy\n"
        )
        parser = configparser.RawConfigParser()
        parser.read(self._stage(base).config)
        self.assertEqual(
            parser.get("mypy", "mypy_path"),
            "$MYPY_CONFIG_FILE_DIR/packages,$MYPY_CONFIG_FILE_DIR/../config/stubs,$MYPY_CONFIG_FILE_DIR/../typings",
        )
        config_dir = base.parent.resolve()
        self.assertEqual(parser.get("mypy", "custom_typeshed_dir"), str(config_dir / "typeshed"))
        self.assertEqual(parser.get("mypy", "plugins"), f"{config_dir / 'checks.py'}:entry,pydantic.mypy")

    def test_toml_config_is_translated(self) -> None:
        """Translate ``[tool.mypy]`` settings and overrides from a pyproject file."""
        base = self.root / "pyproject.toml"
        base.write_text(
            "[project]\nname = 'demo'\n[tool.mypy]\ndisallow_untyped_defs = true\n"
            "disable_error_code = ['var-annotated', 'misc']\nexclude = ['(?x) /tests/ ', '/_vendor/']\n"
            "mypy_path = ['stubs']\n"
            "[[tool.mypy.overrides]]\nmodule = ['numpy.*', 'warp']\nignore_missing_imports = true\n"
        )
        parser = configparser.RawConfigParser()
        parser.read(self._stage(base).config)
        self.assertEqual(parser.get("mypy", "disallow_untyped_defs"), "True")
        self.assertEqual(parser.get("mypy", "disable_error_code"), "var-annotated,misc")
        self.assertEqual(parser.get("mypy", "exclude"), "(?x: /tests/\n)|(?:/_vendor/)")
        self.assertEqual(
            parser.get("mypy", "mypy_path"), "$MYPY_CONFIG_FILE_DIR/packages,$MYPY_CONFIG_FILE_DIR/../stubs"
        )
        self.assertEqual(parser.get("mypy-numpy.*", "ignore_missing_imports"), "True")
        self.assertEqual(parser.get("mypy-warp", "ignore_missing_imports"), "True")
        self.assertFalse(parser.has_section("project"))

    def test_toml_exclude_forms_match_mypy(self) -> None:
        """Drop empty excludes and keep verbose patterns that end in a comment valid."""
        base = self.root / "pyproject.toml"
        base.write_text("[tool.mypy]\nexclude = []\n")
        self.assertFalse(staging.read_config(base).has_option("mypy", "exclude"))
        base.write_text("[tool.mypy]\nexclude = '/tests/'\n")
        self.assertEqual(staging.read_config(base).get("mypy", "exclude"), "(?:/tests/)")
        base.write_text("[tool.mypy]\nexclude = ['''(?x)\n ^a\\.py$  # comment''', 'b']\n")
        pattern = re.compile(staging.read_config(base).get("mypy", "exclude"))
        self.assertTrue(pattern.search("a.py"))
        self.assertTrue(pattern.search("xb"))
        self.assertFalse(pattern.search("c.py"))

    def test_toml_plugins_and_tables(self) -> None:
        """Join plugin lists and skip unknown nested tables."""
        base = self.root / "pyproject.toml"
        base.write_text("[tool.mypy]\nplugins = ['checks.py', 'pydantic.mypy']\n[tool.mypy.extra]\nvalue = 1\n")
        parser = configparser.RawConfigParser()
        parser.read(self._stage(base).config)
        self.assertEqual(parser.get("mypy", "plugins"), f"{self.root.resolve() / 'checks.py'},pydantic.mypy")
        self.assertFalse(parser.has_option("mypy", "extra"))

    def test_braced_variables_and_absolute_paths_are_resolved(self) -> None:
        """Expand ``${...}`` and ``~`` like mypy, and keep absolute paths in place."""
        typeshed = self.root / "typeshed"
        base = self.root / "mypy.ini"
        base.write_text(
            f"[mypy]\nmypy_path = ${{MYPY_CONFIG_FILE_DIR}}/stubs,${{STUB_ROOT}}/more\n"
            f"custom_typeshed_dir = {typeshed}\n"
        )
        with mock.patch.dict(os.environ, {"STUB_ROOT": str(self.root / "env")}):
            parser = configparser.RawConfigParser()
            parser.read(self._stage(base).config)
        self.assertEqual(
            parser.get("mypy", "mypy_path"),
            "$MYPY_CONFIG_FILE_DIR/packages,$MYPY_CONFIG_FILE_DIR/../stubs,$MYPY_CONFIG_FILE_DIR/../env/more",
        )
        self.assertEqual(parser.get("mypy", "custom_typeshed_dir"), str(typeshed.resolve()))
        with mock.patch.dict(os.environ, {"HOME": str(self.root)}):
            self.assertEqual(staging._resolve_path("~/stubs", self.root, Path("/elsewhere")), self.root / "stubs")

    def test_paths_without_relative_form_stay_absolute(self) -> None:
        """Fall back to an absolute path when no relative path exists, as across Windows drives."""
        with mock.patch.object(staging.os.path, "relpath", side_effect=ValueError("different drives")):
            self.assertEqual(
                staging._relative_to_config(self.root / "stubs", self.root), (self.root / "stubs").as_posix()
            )

    def test_toml_without_mypy_settings_is_empty(self) -> None:
        """Read nothing from a pyproject file that does not configure mypy."""
        base = self.root / "pyproject.toml"
        base.write_text("[project]\nname = 'demo'\n")
        self.assertEqual(staging.read_config(base).sections(), [])

    def test_malformed_toml_config_is_rejected(self) -> None:
        """Report invalid TOML and overrides without a module as configuration errors."""
        base = self.root / "pyproject.toml"
        base.write_text("[tool.mypy\n")
        with self.assertRaises(ValueError):
            staging.read_config(base)
        base.write_text("[[tool.mypy.overrides]]\nignore_errors = true\n")
        with self.assertRaises(ValueError):
            staging.read_config(base)
        base.write_text("[[tool.mypy.overrides]]\nmodule = 1\n")
        with self.assertRaises(ValueError):
            staging.read_config(base)
        base.write_text("[tool.mypy.overrides]\nmodule = 'a'\n")
        with self.assertRaises(ValueError):
            staging.read_config(base)
        base.write_text(
            "[[tool.mypy.overrides]]\nmodule = 'a'\nstrict = true\n[[tool.mypy.overrides]]\nmodule = 'a'\nstrict = false\n"
        )
        with self.assertRaises(ValueError):
            staging.read_config(base)

    def test_malformed_ini_config_is_rejected(self) -> None:
        """Report a malformed INI configuration as a configuration error."""
        base = self.root / "mypy.ini"
        base.write_text("[mypy]\n[mypy]\n")
        with self.assertRaises(ValueError):
            staging.read_config(base)

    def test_restaging_keeps_unchanged_files_and_drops_stale_ones(self) -> None:
        """Copy only changed sources and remove files that no longer exist."""
        tree = self._stage()
        staged = tree.root / "isaacsim/common/exceptions/impl/__init__.py"
        stray = tree.root / "isaacsim/stale/old.py"
        stray.parent.mkdir(parents=True)
        stray.touch()
        with mock.patch.object(staging.shutil, "copy2", wraps=staging.shutil.copy2) as copy:
            self._stage()
        copy.assert_not_called()
        self.assertTrue(staged.is_file())
        self.assertFalse(stray.parent.exists())
        (self.exceptions / "impl" / "__init__.py").write_text("__all__: list[str] = []\n")
        self._stage()
        self.assertEqual(staged.read_text(), "__all__: list[str] = []\n")

    def test_import_name_uses_declared_module_name(self) -> None:
        """Prefer the CMake NAME over the directory path and ignore commented-out arguments."""
        library = self._library(
            "isaacsim_deprecated/core/prims",
            "# isaacsim_add_python_module(NAME isaacsim.wrong IMPORT_NAME isaacsim.wrong)\n"
            "isaacsim_add_module(\n    NAME isaacsim.deprecated.core.prims  # IMPORT_NAME isaacsim.no\n    SOURCES a.cpp\n)\n",
        )
        self.assertEqual(staging.import_name_for(library, self.libraries), "isaacsim.deprecated.core.prims")

    def test_newest_bindings_are_chosen_per_package(self) -> None:
        """Take each package's stubs from the build that generated them last."""
        older = self.root / "older" / "python"
        bindings = older / "isaacsim" / "common" / "exceptions" / "bindings"
        bindings.mkdir(parents=True)
        (bindings / "_bindings.pyi").write_text("class Old: ...\n")
        os.utime(bindings / "_bindings.pyi", (1, 1))
        import_path = Path("isaacsim/common/exceptions")
        self.assertEqual(
            staging.newest_bindings(import_path, [older, self.stubs]), self.stubs / import_path / "bindings"
        )
        self.assertIsNone(staging.newest_bindings(Path("isaacsim/missing"), [older, self.stubs]))

    def test_default_stub_roots_lists_build_python_trees(self) -> None:
        """Find every library build's Python tree and ignore other build outputs."""
        for name in ("isaacsim-libraries-release", "isaacsim-libraries-debug", "examples"):
            (self.root / "_build" / name / "python").mkdir(parents=True)
        (self.root / "_build" / "isaacsim-libraries-no-python").mkdir()
        self.assertEqual(
            staging.default_stub_roots(self.root),
            [
                self.root / "_build" / name / "python"
                for name in ("isaacsim-libraries-debug", "isaacsim-libraries-release")
            ],
        )

    def test_duplicate_import_names_are_rejected(self) -> None:
        """Fail instead of silently overwriting a package with the same import name."""
        packages = staging.discover_packages(self.libraries)
        with self.assertRaisesRegex(ValueError, "isaacsim.core.utils"):
            staging.stage(packages + [packages[1]], None, self.root / "staged", [])

    def test_remap_restores_source_paths(self) -> None:
        """Rewrite staged diagnostic paths relative to the target and leave others alone."""
        tree = self._stage()
        line = "  isaacsim/common/exceptions/impl/errors.py:1: error: bad  [misc]"
        self.assertEqual(
            tree.remap(line, self.libraries),
            "  isaacsim/common/exceptions/python/impl/errors.py:1: error: bad  [misc]",
        )
        self.assertEqual(tree.remap("Found 1 error in 1 file", self.libraries), "Found 1 error in 1 file")
        self.assertEqual(tree.remap("other.py:1: error: bad", self.libraries), "other.py:1: error: bad")
        outside = self.root / "elsewhere"
        self.assertEqual(
            tree.remap("isaacsim/common/exceptions/impl/errors.py:1: note: x", outside),
            f"{(self.exceptions / 'impl/errors.py').as_posix()}:1: note: x",
        )


class LibraryMypyTests(unittest.TestCase):
    """Routing of library targets through the staged tree."""

    def setUp(self) -> None:
        """Create a library package and a loose script under a temporary library root."""
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.libraries = Path(self.directory.name).resolve() / "libraries"
        self.package = self.libraries / "isaacsim" / "demo" / "python"
        (self.package / "impl").mkdir(parents=True)
        (self.package.parent / "CMakeLists.txt").write_text("isaacsim_add_python_module(NAME isaacsim.demo)\n")
        (self.package / "__init__.py").touch()
        (self.package / "impl" / "__init__.py").touch()
        (self.libraries / "tools").mkdir()
        self.script = self.libraries / "tools" / "build.py"
        self.script.touch()
        (self.package.parent / "tests" / "python").mkdir(parents=True)
        (self.package.parent / "tests" / "python" / "test_demo.py").touch()
        self.config = self.libraries / "mypy.ini"
        self.config.write_text("[mypy]\nexclude = (?x)( /tests/ )\n")
        self.tool = lint.ToolInfo("mypy", "mypy", True)
        packages = staging.discover_packages(self.libraries)
        for name, value in (
            ("discover_packages", mock.Mock(return_value=packages)),
            ("STAGING_DIR", Path(self.directory.name) / "staged"),
            ("default_stub_roots", mock.Mock(return_value=[])),
        ):
            patcher = mock.patch.object(lint.mypy_staging, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def _fake_mypy(self, cwd_outputs: dict[Path, str]) -> mock.Mock:
        def run(
            python_dir: Path,
            python_files: list[Path],
            config: Path | None,
            exclude: list[str],
            tool: lint.ToolInfo,
            cwd: Path,
            explicit_package_bases: bool = False,
        ) -> lint.ToolResult:
            result = lint.ToolResult("mypy")
            output = cwd_outputs.get(cwd, "")
            result.messages = output.splitlines()
            result.errors = output.count(": error:")
            return result

        return mock.Mock(side_effect=run)

    def test_directory_checks_packages_staged_and_scripts_in_place(self) -> None:
        """Check packages by import path, scripts from their directory, and merge the results."""
        staged_root = Path(self.directory.name) / "staged" / "packages"
        fake = self._fake_mypy(
            {
                staged_root: "isaacsim/demo/impl/__init__.py:1: error: staged  [misc]",
                self.libraries: "tools/build.py:2: error: script  [misc]",
            }
        )
        with mock.patch.object(lint, "run_mypy", fake):
            result = lint.run_library_mypy(self.libraries, self.config, [], self.tool)
        staged_call, script_call = fake.call_args_list
        self.assertEqual(staged_call.args[1], [Path("isaacsim/demo")])
        self.assertEqual(staged_call.args[5], staged_root)
        self.assertEqual(script_call.args[1], [self.script])
        self.assertEqual(result.errors, 2)
        self.assertEqual(
            result.messages,
            [
                "isaacsim/demo/python/impl/__init__.py:1: error: staged  [misc]",
                "tools/build.py:2: error: script  [misc]",
            ],
        )

    def test_file_inside_package_is_checked_alone(self) -> None:
        """Check only the staged counterpart of a single package file."""
        fake = self._fake_mypy({})
        with mock.patch.object(lint, "run_mypy", fake):
            lint.run_library_mypy(self.package / "impl" / "__init__.py", self.config, [], self.tool)
        fake.assert_called_once()
        self.assertEqual(fake.call_args.args[1], [Path("isaacsim/demo/impl/__init__.py")])

    def test_staging_failure_is_reported_as_an_error(self) -> None:
        """Report a staging failure for the target instead of aborting the lint run."""
        with (
            mock.patch.object(lint.mypy_staging, "stage", side_effect=ValueError("duplicate")),
            mock.patch.object(lint, "run_mypy") as run,
        ):
            result = lint.run_library_mypy(self.libraries, self.config, [], self.tool)
        run.assert_not_called()
        self.assertEqual(result.errors, 1)
        self.assertIn("duplicate", result.messages[0])

    def test_invalid_exclude_is_reported_as_an_error(self) -> None:
        """Report an exclude pattern that does not compile instead of aborting the lint run."""
        with (
            mock.patch.object(lint.mypy_staging, "stage"),
            mock.patch.object(lint, "_read_mypy_exclude", return_value="(unclosed"),
            mock.patch.object(lint, "run_mypy") as run,
        ):
            result = lint.run_library_mypy(self.libraries, self.config, [], self.tool)
        run.assert_not_called()
        self.assertEqual(result.errors, 1)

    def test_library_targets_are_routed_to_staging(self) -> None:
        """Stage targets under the library root and leave other targets to the regular runner."""
        tools = {"mypy": self.tool}
        outside = Path(self.directory.name) / "tools"
        outside.mkdir()
        (outside / "tool.py").touch()
        staged_result = lint.ToolResult("mypy")
        for target, library_result, expect_staged in (
            (self.libraries, staged_result, True),
            (self.script, None, True),
            (outside, None, False),
        ):
            with (
                self.subTest(target=target),
                mock.patch.object(lint, "LIBRARIES_DIR", self.libraries),
                mock.patch.object(lint, "run_library_mypy", return_value=library_result) as staged,
                mock.patch.object(lint, "run_mypy", return_value=lint.ToolResult("mypy")) as regular,
            ):
                result = lint.run_tools_on_directory(target, tools, {"mypy"}, self.config, [])
            self.assertEqual(staged.called, expect_staged)
            # The regular runner handles everything the staged runner does not.
            self.assertEqual(regular.called, library_result is None)
            if library_result is not None:
                self.assertIs(result.tool_results["mypy"], staged_result)

    def test_target_without_packages_is_not_staged(self) -> None:
        """Leave targets that contain no library package to the regular runner."""
        with mock.patch.object(lint, "run_mypy") as run:
            self.assertIsNone(lint.run_library_mypy(self.script, self.config, [], self.tool))
        run.assert_not_called()


class WarpAnnotationTests(unittest.TestCase):
    """Filtering of Warp kernel annotation errors."""

    def _run(self, output: str, returncode: int) -> lint.ToolResult:
        process = mock.Mock(returncode=returncode, stdout=output, stderr="")
        with mock.patch.object(lint.subprocess, "run", return_value=process):
            return lint.run_mypy(Path("."), None, None, [], lint.ToolInfo("mypy", "mypy", True), Path("."))

    def test_run_with_only_warp_errors_succeeds(self) -> None:
        """Treat mypy's failing exit code as success when every error was a Warp annotation."""
        result = self._run(
            "k.py:1: error: Invalid type comment or annotation  [valid-type]\n"
            "k.py:1: note: Suggestion: use wp.array[...] instead of wp.array(...)\n"
            "Found 1 error in 1 file (checked 1 source file)\n",
            1,
        )
        self.assertEqual((result.errors, result.messages), (0, []))

    def test_summary_is_dropped_and_real_errors_counted(self) -> None:
        """Count remaining errors without the stale mypy summary line."""
        result = self._run(
            "k.py:1: error: Invalid type comment or annotation  [valid-type]\n"
            "k.py:1: note: Suggestion: use wp.indexedarray[...] instead of wp.indexedarray(...)\n"
            "k.py:2: error: Incompatible types  [assignment]\n"
            "Found 2 errors in 1 file (checked 1 source file)\n",
            1,
        )
        self.assertEqual(result.errors, 1)
        self.assertEqual(result.messages, ["k.py:2: error: Incompatible types  [assignment]"])

    def test_unexpected_exit_is_still_a_failure(self) -> None:
        """Report a crash even when mypy printed no errors."""
        self.assertGreater(self._run("internal error\n", 2).errors, 0)

    def test_only_warp_suggestions_are_dropped(self) -> None:
        """Drop errors paired with a Warp array suggestion and keep every other line."""
        lines = [
            "k.py:1: error: Invalid type comment or annotation  [valid-type]",
            "k.py:1: note: Suggestion: use wp.array[...] instead of wp.array(...)",
            "k.py:2: error: Invalid type comment or annotation  [valid-type]",
            "k.py:2: note: Suggestion: use wp.array2d[...] instead of wp.array2d(...)",
            'k.py:3: error: Function "numpy.array" is not valid as a type  [valid-type]',
            'k.py:3: note: Perhaps you need "Callable[...]" or a callback protocol?',
            "k.py:4: error: Incompatible types  [assignment]",
        ]
        self.assertEqual(lint._drop_warp_annotation_errors(lines), lines[4:])


if __name__ == "__main__":
    unittest.main()
