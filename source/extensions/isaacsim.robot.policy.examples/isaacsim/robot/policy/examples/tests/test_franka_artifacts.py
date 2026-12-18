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

"""Check Franka artifact routing independently of network access."""

from pathlib import Path
from unittest.mock import patch

import omni.kit.test
from isaacsim.robot.policy.examples.bundled.franka import _get_default_franka_spec


class TestFrankaHostedArtifacts(omni.kit.test.AsyncTestCase):
    """Require both engines to use the configured asset collection."""

    def test_franka_artifacts_follow_asset_root(self) -> None:
        """Resolve every artifact below its configured root without probing remote files."""
        for root in ("https://assets.example.test/Assets/Isaac/version", Path(__file__).resolve().parent.as_posix()):
            with (
                self.subTest(root=root),
                patch("isaacsim.storage.native.get_assets_root_path", return_value=root),
                patch("isaacsim.robot.policy.examples.spec._entry_exists") as probe,
            ):
                _get_default_franka_spec.cache_clear()
                try:
                    spec = _get_default_franka_spec()
                    directory = f"{root}/Isaac/Samples/Policies/Franka_Policies/Open_Drawer_Policy"
                    for engine in ("physx", "newton"):
                        artifact = spec.engines[engine]
                        self.assertEqual(artifact.model_path, f"{directory}/{engine}_policy.onnx")
                        self.assertEqual(artifact.env_config_path, f"{directory}/{engine}_env.yaml")
                        self.assertEqual(artifact.descriptor_path, f"{directory}/{engine}_IO_descriptors.yaml")
                        self.assertEqual(artifact.backend, "onnx")
                        # The loader checks the hosted bytes against this digest; the Franka
                        # deployment tests therefore fail when the hosted model is replaced.
                        self.assertIsNotNone(artifact.model_sha256)
                    probe.assert_not_called()
                finally:
                    _get_default_franka_spec.cache_clear()
