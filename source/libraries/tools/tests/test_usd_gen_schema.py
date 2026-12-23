# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the isolated OpenUSD schema-generation launcher."""

from __future__ import annotations

import importlib.util
import io
import os
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

LAUNCHER_PATH = Path(__file__).resolve().parents[2] / "cmake" / "run_usd_gen_schema.py"
LAUNCHER_SPEC = importlib.util.spec_from_file_location("isaacsim_usd_gen_schema", LAUNCHER_PATH)
if LAUNCHER_SPEC is None or LAUNCHER_SPEC.loader is None:
    raise RuntimeError(f"Cannot load schema launcher from {LAUNCHER_PATH}")
launcher = importlib.util.module_from_spec(LAUNCHER_SPEC)
LAUNCHER_SPEC.loader.exec_module(launcher)


class UsdGenSchemaTests(unittest.TestCase):
    """Check DLL search isolation before OpenUSD initializes its native modules."""

    def test_is_codeless_requires_explicit_schema_metadata(self) -> None:
        """Missing or false metadata must retain native scaffold diagnostics."""
        schema = Path("schema.usda")
        for metadata, expected in (
            ({"skipCodeGeneration": True}, True),
            ({"skipCodeGeneration": False}, False),
            ({}, False),
            (None, False),
        ):
            with self.subTest(metadata=metadata):
                prim = types.SimpleNamespace(customData=metadata) if metadata is not None else None
                layer = mock.Mock()
                layer.GetPrimAtPath.return_value = prim
                find_or_open = mock.Mock(return_value=layer)
                pxr = types.ModuleType("pxr")
                pxr.Sdf = types.SimpleNamespace(Layer=types.SimpleNamespace(FindOrOpen=find_or_open))
                with mock.patch.dict(sys.modules, {"pxr": pxr}):
                    self.assertEqual(launcher._is_codeless(schema), expected)
                find_or_open.assert_called_once_with(str(schema))
                layer.GetPrimAtPath.assert_called_once_with("/GLOBAL")

        pxr.Sdf.Layer.FindOrOpen = mock.Mock(return_value=None)
        with mock.patch.dict(sys.modules, {"pxr": pxr}):
            self.assertFalse(launcher._is_codeless(schema))

    def test_codeless_output_streams_partial_writes_and_preserves_order(self) -> None:
        """Unrelated stdout must be visible before the next stderr write."""
        combined = io.StringIO()
        warning = "WARNING: File module.cpp is missing. Run usdInitSchema to set up build necessities"

        def generate(*args: object, **kwargs: object) -> None:
            for part in (warning[:12], warning[12:], "\r", "\n"):
                sys.stdout.write(part)
            self.assertEqual(combined.getvalue(), "")
            sys.stdout.write("Processing")
            self.assertEqual(combined.getvalue(), "Processing")
            sys.stderr.write(" stderr\n")
            sys.stdout.write(" complete\n")
            sys.stdout.write("WARNING: File different.cpp is missing\n")
            sys.stdout.write("WARN")
            sys.stdout.flush()
            self.assertTrue(combined.getvalue().endswith("WARN"))
            sys.stdout.write("ING: File module.cpp is missing\n")
            sys.stdout.write("WAR")
            raise SystemExit(1)

        with (
            mock.patch.object(launcher.sys, "stdout", combined),
            mock.patch.object(launcher.sys, "stderr", combined),
            mock.patch.object(launcher.runpy, "run_path", side_effect=generate),
        ):
            with self.assertRaises(SystemExit):
                launcher._run_generator(Path("usdGenSchema.py"), codeless=True)

        self.assertEqual(
            combined.getvalue(),
            "Processing stderr\n complete\n"
            "WARNING: File different.cpp is missing\n"
            "WARNING: File module.cpp is missing\nWAR",
        )

    def test_codeless_output_survives_abrupt_generator_exit(self) -> None:
        """A native failure must not discard already-written real diagnostics."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            generator = Path(temporary_directory) / "generator.py"
            generator.write_text(
                "import os, sys\n"
                "print('WARNING: File module.cpp is missing. Run usdInitSchema to set up build necessities')\n"
                "sys.stdout.write('Progress before failure')\n"
                "sys.stderr.write(' stderr\\n')\n"
                "sys.stderr.flush()\n"
                "os._exit(7)\n",
                encoding="utf-8",
            )
            result = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    "import runpy, sys; from pathlib import Path; "
                    "runpy.run_path(sys.argv[1])['_run_generator'](Path(sys.argv[2]), codeless=True)",
                    str(LAUNCHER_PATH),
                    str(generator),
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 7)
            self.assertEqual(result.stdout, "Progress before failure stderr\n")

    def test_codeless_generation_preserves_other_diagnostics_and_failures(self) -> None:
        """Only native scaffolding warnings are irrelevant to a codeless schema."""
        scaffold_warnings = "".join(
            f"WARNING: File {name} is missing. Run usdInitSchema to set up build necessities\n"
            for name in ("__init__.py", "CMakeLists.txt", "module.cpp")
        )
        other_diagnostics = (
            "Processing schema classes:\n"
            "WARNING: File schema.usda is missing. Run usdInitSchema to set up build necessities\n"
            "WARNING: Schema contains an invalid property\n"
        )

        for codeless in (False, True):
            for failure in (False, True):
                with self.subTest(codeless=codeless, failure=failure):
                    output = io.StringIO()
                    errors = io.StringIO()

                    def generate(*args: object, **kwargs: object) -> None:
                        sys.stdout.write(scaffold_warnings + other_diagnostics)
                        sys.stderr.write("Schema diagnostic on stderr\n")
                        if failure:
                            raise SystemExit(1)

                    with (
                        mock.patch.object(launcher.sys, "stdout", output),
                        mock.patch.object(launcher.sys, "stderr", errors),
                        mock.patch.object(launcher.runpy, "run_path", side_effect=generate),
                    ):
                        if failure:
                            with self.assertRaises(SystemExit) as raised:
                                launcher._run_generator(Path("usdGenSchema.py"), codeless=codeless)
                            self.assertEqual(raised.exception.code, 1)
                        else:
                            launcher._run_generator(Path("usdGenSchema.py"), codeless=codeless)

                    expected = other_diagnostics if codeless else scaffold_warnings + other_diagnostics
                    self.assertEqual(output.getvalue(), expected)
                    self.assertEqual(errors.getvalue(), "Schema diagnostic on stderr\n")

    @unittest.skipUnless(sys.platform == "win32", "Windows DLL initialization recovery")
    def test_windows_invalid_handle_recovers_in_a_fresh_process(self) -> None:
        """A failed native import must not poison the next generation attempt."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            usd_root = root / "usd"
            build_deps = root / "build-deps"
            pxr = usd_root / "lib" / "python" / "pxr"
            generator = pxr / "Usd" / "usdGenSchema.py"
            schema = root / "schema.usda"
            marker = root / "import-attempts"
            build_deps.mkdir()
            generator.parent.mkdir(parents=True)
            schema.touch()
            (pxr / "__init__.py").write_text(
                "from pathlib import Path\n"
                f"marker = Path({str(marker)!r})\n"
                "attempts = marker.read_text() if marker.exists() else ''\n"
                "marker.write_text(attempts + 'x')\n"
                "if not attempts:\n"
                "    raise ImportError('DLL load failed while importing _tf: The handle is invalid.')\n",
                encoding="utf-8",
            )
            (generator.parent / "__init__.py").write_text("def GetVersion(): return (0, 26, 8)\n", encoding="utf-8")
            (pxr / "Sdf.py").write_text(
                "class Layer:\n    @staticmethod\n    def FindOrOpen(path): return None\n", encoding="utf-8"
            )
            generator.write_text(
                "import sys\nfrom pathlib import Path\n"
                "Path(sys.argv[2], 'generatedSchema.usda').write_text('generated')\n",
                encoding="utf-8",
            )
            command = [
                sys.executable,
                "-s",
                str(LAUNCHER_PATH),
                f"--build-deps={build_deps}",
                f"--usd-root={usd_root}",
                "--expected-usd-version=0.26.8",
                f"--schema={schema}",
                f"--output={root / 'output'}",
            ]
            recovered = subprocess.run(command, capture_output=True, text=True, check=False)
            self.assertEqual(recovered.returncode, 0, recovered.stderr)
            self.assertEqual(marker.read_text(), "xx")
            self.assertEqual((root / "output" / "generatedSchema.usda").read_text(), "generated")
            self.assertIn("retry 1/2", recovered.stderr)

            # A persistently broken DLL must terminate after three imports.
            (pxr / "__init__.py").write_text(
                f"from pathlib import Path\nmarker = Path({str(marker)!r})\n"
                "marker.write_text(marker.read_text() + 'x')\n"
                "raise ImportError('DLL load failed while importing _tf: The handle is invalid.')\n",
                encoding="utf-8",
            )
            failed = subprocess.run(command, capture_output=True, text=True, check=False)
            self.assertNotEqual(failed.returncode, 0)
            self.assertEqual(marker.read_text(), "xxxxx")
            self.assertIn("retry 2/2", failed.stderr)

            # Missing dependencies are deterministic and must fail immediately.
            (pxr / "__init__.py").write_text(
                f"from pathlib import Path\nmarker = Path({str(marker)!r})\n"
                "marker.write_text(marker.read_text() + 'x')\n"
                "raise ImportError('DLL load failed while importing _tf: The specified module could not be found.')\n",
                encoding="utf-8",
            )
            missing = subprocess.run(command, capture_output=True, text=True, check=False)
            self.assertNotEqual(missing.returncode, 0)
            self.assertEqual(marker.read_text(), "xxxxxx")
            self.assertNotIn("Retrying", missing.stderr)

    def test_windows_import_ignores_unrelated_dll_directories(self) -> None:
        """Override inherited USD paths and prevent fallback to the runner's PATH."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            usd_root = root / "usd"
            build_deps = root / "build-deps"
            library_dir = root / "runtime-libs"
            generator = usd_root / "lib" / "python" / "pxr" / "Usd" / "usdGenSchema.py"
            schema = root / "schema.usda"
            for directory in (
                usd_root / "bin",
                generator.parent,
                build_deps,
                library_dir,
            ):
                directory.mkdir(parents=True)
            generator.touch()
            schema.touch()
            runtime_directories = [usd_root / "bin", usd_root / "lib", library_dir]
            expected_path = os.pathsep.join(str(directory.resolve()) for directory in runtime_directories)

            def get_version() -> tuple[int, int, int]:
                # `GetVersion` runs only after the native USD modules import.
                self.assertEqual(os.environ["PXR_USD_WINDOWS_DLL_PATH"], expected_path)
                return (0, 25, 5)

            pxr = types.ModuleType("pxr")
            pxr.Usd = types.SimpleNamespace(GetVersion=get_version)
            pxr.Sdf = types.SimpleNamespace(Layer=types.SimpleNamespace(FindOrOpen=lambda path: None))
            with (
                mock.patch.object(launcher.sys, "platform", "win32"),
                mock.patch.object(launcher.sys, "path", []),
                mock.patch.object(
                    launcher.sys,
                    "argv",
                    [
                        "launcher",
                        f"--build-deps={build_deps}",
                        f"--usd-root={usd_root}",
                        "--expected-usd-version=0.25.5",
                        f"--schema={schema}",
                        f"--output={root / 'output'}",
                        f"--library-dir={library_dir}",
                    ],
                ),
                mock.patch.dict(launcher.sys.modules, {"pxr": pxr}),
                mock.patch.dict(os.environ, {"PXR_USD_WINDOWS_DLL_PATH": "unrelated-runtime"}),
                mock.patch.object(launcher.os, "add_dll_directory", create=True) as add_directory,
                mock.patch.object(launcher.runpy, "run_path") as run_path,
            ):
                launcher._main()

            self.assertEqual(
                [call.args[0] for call in add_directory.call_args_list],
                [directory.resolve() for directory in runtime_directories],
            )
            run_path.assert_called_once_with(str(generator), run_name="__main__")


if __name__ == "__main__":
    unittest.main()
