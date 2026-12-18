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

"""Verify that the URDF exporter implementation loads from this extension's own source tree."""

import ast
import importlib
import os
from pathlib import Path

import omni.kit.app
import omni.kit.test

_EXTENSION = "isaacsim.asset.exporter.urdf"
_PACKAGE = "isaacsim.asset.exporter.urdf"
# Every implementation module this extension owns; the lifecycle adapter and tests are not listed.
_MODULES = (
    "isaacsim.asset.exporter.urdf",
    "isaacsim.asset.exporter.urdf.converter",
    "isaacsim.asset.exporter.urdf.converter.geometry_reader",
    "isaacsim.asset.exporter.urdf.converter.inertia_utils",
    "isaacsim.asset.exporter.urdf.converter.joint_reader",
    "isaacsim.asset.exporter.urdf.converter.link_reader",
    "isaacsim.asset.exporter.urdf.converter.material_reader",
    "isaacsim.asset.exporter.urdf.converter.mesh_exporter",
    "isaacsim.asset.exporter.urdf.converter.robot_finder",
    "isaacsim.asset.exporter.urdf.converter.transform_utils",
    "isaacsim.asset.exporter.urdf.converter.urdf_frames",
    "isaacsim.asset.exporter.urdf.converter.urdf_writer",
    "isaacsim.asset.exporter.urdf.converter.usd_to_urdf",
)
# Package data that must ship next to the modules.
_DATA_FILES = ("isaacsim/asset/exporter/urdf/py.typed",)
_FORBIDDEN_IMPORTS = ("isaacsim.common", "ovperf_collector")


def _imported_modules(path: str) -> set[str]:
    """Return the absolute module names a Python source file imports.

    Args:
        path: Python source file to parse.

    Returns:
        Module names from ``import`` and absolute ``from ... import`` statements.
    """
    names: set[str] = set()
    for node in ast.walk(ast.parse(Path(path).read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            names.add(node.module)
    return names


class TestModuleLayout(omni.kit.test.AsyncTestCase):
    """Check where the extension's implementation modules come from."""

    async def setUp(self) -> None:
        """Locate the installed extension."""
        manager = omni.kit.app.get_app().get_extension_manager()
        self._extension_path = Path(manager.get_extension_path(manager.get_enabled_extension_id(_EXTENSION)))

    async def test_modules_load_from_the_extension_tree(self) -> None:
        """Import every module and check it is this extension's copy, not a wheel prebundle."""
        for name in _MODULES:
            with self.subTest(module=name):
                module = importlib.import_module(name)
                relative = Path(*name.split("."))
                relative = (
                    relative / "__init__.py"
                    if Path(module.__file__).name == "__init__.py"
                    else relative.with_suffix(".py")
                )
                loaded = Path(module.__file__)
                self.assertNotIn("pip_prebundle", loaded.parts)
                self.assertEqual(loaded.parts[-len(relative.parts) :], relative.parts)
                # Dev builds link the source tree, so compare files rather than resolved paths.
                self.assertTrue(os.path.samefile(loaded, self._extension_path / relative), loaded)
                forbidden = [
                    imported
                    for imported in _imported_modules(module.__file__)
                    if any(imported == root or imported.startswith(root + ".") for root in _FORBIDDEN_IMPORTS)
                ]
                self.assertEqual(forbidden, [])

    async def test_package_data_is_installed(self) -> None:
        """Check the typing marker and the package data files exist in the extension tree."""
        for relative in _DATA_FILES:
            with self.subTest(path=relative):
                self.assertTrue((self._extension_path / relative).is_file(), relative)
