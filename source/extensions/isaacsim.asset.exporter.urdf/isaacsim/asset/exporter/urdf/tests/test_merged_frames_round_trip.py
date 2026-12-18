# SPDX-FileCopyrightText: Copyright (c) 2023-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify merged URDF frames survive URDF export and reimport."""

from __future__ import annotations

import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import omni.kit.test
from isaacsim.asset.exporter.urdf import UsdToUrdfConverter

# The importer suite owns the merged-frame fixture and checks; this suite's tests load that extension.
from isaacsim.asset.importer.urdf.tests.test_merged_frames import (
    FRAMES_URDF,
    assert_frame_poses,
    assert_merged_physics,
    import_urdf,
)


class TestMergedFramesRoundTrip(omni.kit.test.AsyncTestCase):
    """Export merged frames to URDF and import them again."""

    async def test_merged_frames_survive_export_and_reimport(self) -> None:
        """Retain translated and rotated chain frames without duplicating geometry or mass."""
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
            directory = Path(temporary)
            source = directory / "frames.urdf"
            source.write_text(FRAMES_URDF.format(flag=""))
            reference = import_urdf(self, source, directory / "reference", merge=False)
            merged = import_urdf(self, source, directory / "merged", merge=True)
            assert_frame_poses(self, merged, reference)
            assert_merged_physics(self, merged)
            exported_path = directory / "exported.urdf"
            UsdToUrdfConverter(merged).convert(str(exported_path))
            exported = ET.parse(exported_path).getroot()
            for name in ("camera_link", "tool0"):
                link = exported.find(f"link[@name='{name}']")
                self.assertIsNotNone(link)
                self.assertEqual(len(link), 0)
                joint = next(joint for joint in exported.findall("joint") if joint.find("child").get("link") == name)
                self.assertEqual(joint.get("type"), "fixed")
                self.assertEqual(joint.find("parent").get("link"), "arm")
            reimported = import_urdf(self, exported_path, directory / "reimported", merge=True)
            assert_frame_poses(self, reimported, reference)
            assert_merged_physics(self, reimported)
