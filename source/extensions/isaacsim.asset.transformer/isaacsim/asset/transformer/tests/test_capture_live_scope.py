# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Regression test for NVBUG 7099201: live baselines read only the stage's layers."""

import tempfile
from pathlib import Path
from unittest.mock import patch

import omni.kit.test
from isaacsim.asset.transformer.authoring.targeted_save import AuthoringBaseline
from pxr import Sdf, Usd


class TestCaptureLiveScope(omni.kit.test.AsyncTestCase):
    """Verify the live baseline layer scope."""

    def test_unrelated_loaded_layer_is_not_captured(self) -> None:
        """A layer loaded elsewhere in the process stays out of the baseline."""
        with tempfile.TemporaryDirectory() as tmp:
            asset = Sdf.Layer.CreateNew(str(Path(tmp) / "asset.usda"))
            unrelated = Sdf.Layer.CreateNew(str(Path(tmp) / "unrelated.usda"))
            stage = Usd.Stage.Open(asset)

            captured = dict(AuthoringBaseline.capture_live(stage).layer_text)

            self.assertIn(asset.identifier, captured)
            self.assertNotIn(unrelated.identifier, captured)

    def test_declared_payload_is_captured_only_when_already_loaded(self) -> None:
        """Leave unloaded payloads unopened while retaining loaded inactive destinations."""
        with tempfile.TemporaryDirectory() as tmp:
            payload_path = Path(tmp) / "payload.usda"
            payload_path.write_text('#usda 1.0\n(defaultPrim = "Child")\ndef Xform "Child" {}\n')
            root_path = Path(tmp) / "root.usda"
            root_path.write_text(
                '#usda 1.0\n(defaultPrim = "Root")\ndef Xform "Root" (prepend payload = @payload.usda@) {}\n'
            )
            stage = Usd.Stage.Open(str(root_path), load=Usd.Stage.LoadNone)
            self.assertIsNone(Sdf.Layer.Find(str(payload_path)))

            with patch.object(
                Sdf.Layer, "FindOrOpenRelativeToLayer", wraps=Sdf.Layer.FindOrOpenRelativeToLayer
            ) as opener:
                AuthoringBaseline.capture_live(stage)
                opener.assert_not_called()

            payload = Sdf.Layer.FindOrOpen(str(payload_path))
            self.assertNotIn(payload, stage.GetUsedLayers())
            self.assertIn(payload.identifier, dict(AuthoringBaseline.capture_live(stage).layer_text))
