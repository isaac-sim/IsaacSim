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

"""Test the standalone boundary and host-supplied asset services."""

import ast
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

from isaacsim.asset.transformer import RuleProfile, RuleRegistry
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH, register_all_rules, utils
from isaacsim.asset.transformer.rules.perf.materials import MaterialsRoutingRule
from isaacsim.asset.transformer.rules.services import RemoteAssetClient, set_remote_asset_client
from pxr import Usd


class TestHostServices(unittest.IsolatedAsyncioTestCase):
    """Exercise service behavior without loading a Kit module."""

    def tearDown(self) -> None:
        """Release the fake host after each test."""
        set_remote_asset_client(None)

    async def test_material_discovery_uses_supplied_callback(self) -> None:
        """Merge built-ins while excluding custom material paths and retaining fallback names."""
        query = AsyncMock(return_value=["${kit}/mdl/Example.mdl", "/custom/User.mdl"])
        with (
            patch.object(utils, "_BUILTIN_MDL_BASENAMES", utils._FALLBACK_BUILTIN_MDL_BASENAMES),
            patch.object(utils, "_BUILTIN_MDL_SUFFIXES", utils._FALLBACK_BUILTIN_MDL_SUFFIXES),
        ):
            self.assertTrue(await utils.refresh_builtin_mdl_cache_async(query))
            self.assertTrue(utils.is_builtin_mdl("Example.mdl"))
            self.assertTrue(utils.is_builtin_mdl("OmniPBR.mdl"))
            self.assertFalse(utils.is_builtin_mdl("User.mdl"))
            query.assert_awaited_once_with(use_hidden=True, wait_for_ready=True, get_private=True, expand_paths=False)
            query.side_effect = OSError("Unavailable")
            self.assertFalse(await utils.refresh_builtin_mdl_cache_async(query))
            self.assertTrue(utils.is_builtin_mdl("Example.mdl"))

    def test_remote_assets_and_udim_tiles_use_host_client(self) -> None:
        """Read bytes and enumerate tiles through the Python-only host contract."""
        client = Mock(spec=RemoteAssetClient)
        client.exists.return_value = True
        client.read_file.return_value = b"material content"
        client.list_directory.return_value = ["tile.1002.png", "other.png", "tile.1001.png"]
        set_remote_asset_client(client)
        url = "omniverse://host/assets/material.mdl"
        self.assertTrue(utils.asset_exists(url))
        rule = MaterialsRoutingRule(Usd.Stage.CreateInMemory(), "", "", {})
        self.assertEqual(rule._read_remote_text(url), "material content")
        self.assertEqual(
            rule._expand_remote_udim_tiles("omniverse://host/assets/tile.<UDIM>.png"),
            ["omniverse://host/assets/tile.1001.png", "omniverse://host/assets/tile.1002.png"],
        )
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "material.mdl"
            self.assertTrue(rule._download_remote_asset(url, str(destination)))
            self.assertEqual(destination.read_bytes(), b"material content")
            self.assertIn(f"Downloaded asset: {url} -> {destination}", rule.get_operation_log())
            client.read_file.side_effect = OSError("Unavailable")
            failed = Path(directory) / "failed.mdl"
            self.assertFalse(rule._download_remote_asset(url, str(failed)))
            self.assertIn(f"Failed to download remote file {url}: Unavailable", rule.get_operation_log())
            self.assertEqual(list(Path(directory).iterdir()), [destination])
            set_remote_asset_client(None)
            self.assertFalse(rule._download_remote_asset(url, str(failed)))
            self.assertFalse(failed.exists())
        self.assertFalse(utils.asset_exists(url))
        self.assertEqual(rule._read_remote_text(url), "")
        self.assertEqual(rule._expand_remote_udim_tiles("omniverse://host/tile.<UDIM>.png"), [])
        log = rule.get_operation_log()
        self.assertIn("No remote asset client configured, cannot read remote text", log)
        self.assertIn("No remote asset client configured, cannot expand remote UDIM tiles", log)
        self.assertIn(f"No remote asset client configured; cannot download {url}", log)

    def test_download_remote_file_without_log_callback(self) -> None:
        """Download through the shared helper with no log sink and leave no partial file on failure."""
        client = Mock(spec=RemoteAssetClient)
        client.read_file.return_value = b"bytes"
        set_remote_asset_client(client)
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "asset.bin"
            self.assertTrue(utils.download_remote_file("omniverse://host/asset.bin", str(destination)))
            self.assertEqual(destination.read_bytes(), b"bytes")
            client.read_file.side_effect = OSError("Unavailable")
            self.assertFalse(utils.download_remote_file("omniverse://host/asset.bin", str(destination)))
            self.assertEqual(destination.read_bytes(), b"bytes")
            self.assertEqual(list(Path(directory).iterdir()), [destination])

    def test_all_packaged_profiles_resolve_registered_rules(self) -> None:
        """Every shipped profile resolves its rule classes from the installed package."""
        import json

        register_all_rules()
        registry = RuleRegistry().list_rules()
        profiles = sorted(Path(DEFAULT_PROFILE_PATH).parent.glob("*.json"))
        self.assertEqual(len(profiles), 5)
        for path in profiles:
            with self.subTest(profile=path.name):
                profile = RuleProfile.from_dict(json.loads(path.read_text()))
                for rule in profile.rules:
                    self.assertIn(rule.type, registry)

    def test_library_contains_no_kit_imports(self) -> None:
        """Reject even delayed or optional Kit/Carbonite imports in shipped rules."""
        for path in Path(DEFAULT_PROFILE_PATH).parents[1].rglob("*.py"):
            tree = ast.parse(path.read_text())
            for node in ast.walk(tree):
                names = []
                if isinstance(node, ast.Import):
                    names = [alias.name for alias in node.names]
                elif isinstance(node, ast.ImportFrom) and node.module:
                    names = [node.module]
                for name in names:
                    self.assertNotIn(name.split(".")[0], {"omni", "carb"}, f"{path}: {name}")
