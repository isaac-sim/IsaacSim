#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run OpenUSD's schema generator with isolated CMake build dependencies."""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import runpy
import subprocess
import sys
from pathlib import Path
from typing import TextIO, cast


class _SchemaOutput:
    """Stream generator output, holding only possible scaffold-warning prefixes.

    Args:
        output: Destination stream for diagnostics that are not filtered out.
    """

    def __init__(self, output: TextIO) -> None:
        self._output: TextIO = output
        self._warnings: set[str] = {
            f"WARNING: File {name} is missing. Run usdInitSchema to set up build necessities"
            for name in ("__init__.py", "CMakeLists.txt", "module.cpp")
        }
        self._pending: str = ""
        self._passthrough: bool = False

    def write(self, text: str) -> int:
        """Forward unrelated text immediately, even without a trailing newline.

        Args:
            text: Generator output to filter and forward.

        Returns:
            Number of input characters consumed, including filtered characters.
        """
        parts = text.split("\n")
        for index, part in enumerate(parts):
            newline = index < len(parts) - 1
            chunk = part + ("\n" if newline else "")
            if self._passthrough:
                self._output.write(chunk)
            else:
                self._pending += chunk
                if newline:
                    if self._pending.removesuffix("\n").removesuffix("\r") not in self._warnings:
                        self._output.write(self._pending)
                    self._pending = ""
                elif not any(
                    warning.startswith(self._pending) or self._pending == warning + "\r" for warning in self._warnings
                ):
                    self._output.write(self._pending)
                    self._pending = ""
                    self._passthrough = True
            if newline:
                self._passthrough = False
        # Keep visible diagnostics available if a native module exits without
        # returning to Python, and preserve their order relative to stderr.
        self._output.flush()
        return len(text)

    def flush(self) -> None:
        """Honor explicit flushes and release an incomplete diagnostic on exit."""
        if self._pending:
            self._output.write(self._pending)
            self._pending = ""
            self._passthrough = True
        self._output.flush()


def _is_codeless(schema: Path) -> bool:
    """Identify schemas explicitly opting out of native code generation.

    Args:
        schema: Path to the schema layer containing generation metadata.

    Returns:
        True when the layer's /GLOBAL prim explicitly enables skipCodeGeneration.
    """
    from pxr import Sdf

    layer = Sdf.Layer.FindOrOpen(str(schema))
    global_prim = layer.GetPrimAtPath("/GLOBAL") if layer else None
    return bool(global_prim and global_prim.customData.get("skipCodeGeneration") is True)


def _run_generator(generator: Path, *, codeless: bool) -> None:
    """Keep schema diagnostics while omitting inapplicable native scaffold checks.

    Args:
        generator: Path to OpenUSD's schema-generator script.
        codeless: Whether to filter native scaffold warnings for a codeless schema.
    """
    if not codeless:
        runpy.run_path(str(generator), run_name="__main__")
        return

    # OpenUSD 26.08 checks for native project scaffolding before it reads
    # `skipCodeGeneration`. These files are unnecessary for codeless schemas.
    output = _SchemaOutput(sys.stdout)
    try:
        with contextlib.redirect_stdout(cast(TextIO, output)):
            runpy.run_path(str(generator), run_name="__main__")
    finally:
        output.flush()


def _prepare_schema_dependencies(schema: Path, plugins: list[Path]) -> list:
    """Restore source inheritance from codeless plugin resources for generation.

    Args:
        schema: Local schema source to augment in memory.
        plugins: Dependency directories with plugin manifests and flattened schemas.

    Returns:
        Layers kept alive until generation completes; no source files are modified.

    Raises:
        RuntimeError: A dependency schema is missing a declared type or references an unknown base type.
    """
    if not plugins:
        return []

    from pxr import Plug, Sdf, Tf, Usd

    # Generated resources omit source inheritance and /GLOBAL metadata. Reconstruct
    # them in anonymous layers, using the manifest's exact Tf names. Do not register
    # dependency plugins here: runtime fallbacks interfere with source generation.
    registry = Plug.Registry()
    manifests = []
    dependency_types = {}
    for plugin in plugins:
        manifest = json.loads(
            "\n".join(
                line
                for line in (plugin / "plugInfo.json").read_text().splitlines()
                if not line.lstrip().startswith("#")
            )
        )
        metadata = manifest["Plugins"][0]
        manifests.append(metadata)
        dependency_types.update(
            {
                name: info.get("schemaIdentifier") or info["alias"]["UsdSchemaBase"]
                for name, info in metadata["Info"]["Types"].items()
            }
        )
    root = Sdf.Layer.FindOrOpen(str(schema))
    layers = [root]
    for plugin, metadata in zip(plugins, manifests, strict=True):
        layer = Sdf.Layer.CreateAnonymous("dependency.usda")
        layer.TransferContent(Sdf.Layer.FindOrOpen(str(plugin / "generatedSchema.usda")))
        global_prim = Sdf.CreatePrimInLayer(layer, "/GLOBAL")
        global_prim.customData = {
            "libraryName": metadata["Name"],
            "libraryPrefix": "",
            "skipCodeGeneration": True,
        }
        for type_name, info in metadata["Info"]["Types"].items():
            identifier = info.get("schemaIdentifier") or info["alias"]["UsdSchemaBase"]
            prim = layer.GetPrimAtPath("/" + identifier)
            if prim is None:
                raise RuntimeError(f"Schema dependency is missing {identifier}: {plugin}")
            prim.customData = {**prim.customData, "className": type_name}
            for base_name in info["bases"]:
                base = Tf.Type.FindByName(base_name)
                base_identifier = dependency_types.get(base_name) or Usd.SchemaRegistry.GetSchemaTypeName(base)
                if not base_identifier:
                    raise RuntimeError(f"Schema dependency has an unknown base {base_name}: {plugin}")
                prim.inheritPathList.prependedItems = [Sdf.Path("/" + base_identifier)]
                if base_name in dependency_types:
                    continue
                base_plugin = registry.GetPluginForType(base)
                source = Path(base_plugin.resourcePath) / base_plugin.name / "schema.usda"
                if source.is_file() and str(source) not in layer.subLayerPaths:
                    layer.subLayerPaths.append(str(source))
        root.subLayerPaths.append(layer.identifier)
        layers.append(layer)
    return layers


def _main() -> None:
    """Prepend generator dependencies and execute usdGenSchema.

    Raises:
        RuntimeError: A required schema generation path is missing, the USD version does not match the expected
            version, or a dependency schema has a missing type or unknown base type.
        ImportError: ``pxr`` cannot be imported and the failure is not a retryable Windows DLL initialization error.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-deps", type=Path, required=True)
    parser.add_argument("--usd-root", type=Path, required=True)
    parser.add_argument("--expected-usd-version", required=True)
    parser.add_argument("--schema", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--library-dir", type=Path, action="append", default=[])
    parser.add_argument("--schema-plugin", type=Path, action="append", default=[])
    parser.add_argument("--dll-load-attempt", type=int, default=0, help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    usd_python = arguments.usd_root / "lib" / "python"
    generator = usd_python / "pxr" / "Usd" / "usdGenSchema.py"
    for path in (arguments.build_deps, usd_python, generator, arguments.schema):
        if not path.exists():
            raise RuntimeError(f"Required schema generation path is missing: {path}")
    dll_directory_handles = []
    if sys.platform == "win32":
        # OpenUSD otherwise adds every PATH entry to its DLL search path,
        # including unrelated runtimes and inaccessible runner directories.
        runtime_directories = []
        for directory in (
            arguments.usd_root / "bin",
            arguments.usd_root / "lib",
            *arguments.library_dir,
        ):
            if directory.is_dir():
                directory = directory.resolve()
                runtime_directories.append(str(directory))
                dll_directory_handles.append(os.add_dll_directory(directory))
        os.environ["PXR_USD_WINDOWS_DLL_PATH"] = os.pathsep.join(runtime_directories)
    arguments.output.mkdir(parents=True, exist_ok=True)
    sys.path[:0] = [str(arguments.build_deps), str(usd_python)]

    try:
        from pxr import Usd
    except ImportError as error:
        # Windows can intermittently reject OpenUSD's DLL initialization during
        # parallel builds. Retry only ERROR_INVALID_HANDLE, in a fresh process:
        # a failed native import can leave this process partially initialized.
        if (
            sys.platform != "win32"
            or "DLL load failed while importing" not in str(error)
            or "The handle is invalid" not in str(error)
            or arguments.dll_load_attempt >= 2
        ):
            raise
        attempt = arguments.dll_load_attempt + 1
        print(
            f"Retrying OpenUSD DLL initialization after an invalid handle (retry {attempt}/2).",
            file=sys.stderr,
        )
        command = [
            sys.executable,
            "-s",
            str(Path(__file__).resolve()),
            *sys.argv[1:],
            "--dll-load-attempt",
            str(attempt),
        ]
        sys.exit(subprocess.run(command, check=False).returncode)

    actual_version = ".".join(str(part) for part in Usd.GetVersion())
    if actual_version != arguments.expected_usd_version:
        raise RuntimeError(
            f"USD schema generator version {actual_version} does not match "
            f"the requested version {arguments.expected_usd_version}"
        )
    sys.argv = [str(generator), str(arguments.schema), str(arguments.output)]
    dependency_layers = _prepare_schema_dependencies(arguments.schema, arguments.schema_plugin)
    _run_generator(generator, codeless=_is_codeless(arguments.schema))
    del dependency_layers


if __name__ == "__main__":
    _main()
