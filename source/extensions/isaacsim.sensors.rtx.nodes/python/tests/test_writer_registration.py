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

"""Verify writer and annotator unregistration on re-registration and extension reload."""

from __future__ import annotations

from unittest import mock

import carb
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.kit.test
from isaacsim.sensors.rtx.nodes import register_scalar_colored_point_cloud_writer
from isaacsim.sensors.rtx.nodes.impl.extension import ANNOTATOR_NAME, CATEGORY, WRITER_NAME
from omni.replicator.core import AnnotatorRegistry, WriterRegistry
from omni.syntheticdata import SyntheticData

EXTENSION_NAME = "isaacsim.sensors.rtx.nodes"
UNREGISTER_FAILURE_MESSAGE = "failed to unregister nodes"
DISTANCE_WRITER_NAME = "RtxSensorDebugDrawPointCloudColoredByDistance"
DISTANCE_ANNOTATOR_NAME = "IsaacRtxSensorDistanceToColors"


class TestWriterRegistration(omni.kit.test.AsyncTestCase):
    """Test that the extension's Replicator writers and annotators unregister cleanly."""

    async def test_scalar_colored_writer_reregistration(self) -> None:
        """Test registering the same scalar-colored writer twice replaces the first registration."""
        try:
            first_writer_name = register_scalar_colored_point_cloud_writer(scalar="distance")
            second_writer_name = register_scalar_colored_point_cloud_writer(scalar="distance")

            self.assertEqual(first_writer_name, DISTANCE_WRITER_NAME)
            self.assertEqual(second_writer_name, DISTANCE_WRITER_NAME)
            self.assertIn(DISTANCE_WRITER_NAME, WriterRegistry.get_writers(category=CATEGORY))
            self.assertEqual(AnnotatorRegistry.get_registered_annotators().count(DISTANCE_ANNOTATOR_NAME), 1)

            # One unregister removes a single category entry; a duplicate left by the second
            # registration would keep the writer listed in its category.
            WriterRegistry.unregister(DISTANCE_WRITER_NAME)
            AnnotatorRegistry.unregister_annotator(DISTANCE_ANNOTATOR_NAME)
            self.assertNotIn(DISTANCE_WRITER_NAME, WriterRegistry.get_writers())
            self.assertNotIn(DISTANCE_WRITER_NAME, WriterRegistry.get_writers(category=CATEGORY))
            self.assertNotIn(DISTANCE_ANNOTATOR_NAME, AnnotatorRegistry.get_registered_annotators())
        finally:
            if DISTANCE_WRITER_NAME in WriterRegistry.get_writers():
                WriterRegistry.unregister(DISTANCE_WRITER_NAME)
            if DISTANCE_ANNOTATOR_NAME in AnnotatorRegistry.get_registered_annotators():
                AnnotatorRegistry.unregister_annotator(DISTANCE_ANNOTATOR_NAME)

    async def test_extension_reload_unregisters_and_restores_nodes(self) -> None:
        """Test disabling the extension removes its writer and annotator and re-enabling restores them."""
        await stage_utils.create_new_stage_async()
        ext_manager = omni.kit.app.get_app().get_extension_manager()
        self.assertTrue(ext_manager.is_extension_enabled(EXTENSION_NAME))
        self.assertIn(WRITER_NAME, WriterRegistry.get_writers(category=CATEGORY))
        self.assertTrue(SyntheticData.is_node_template_registered(ANNOTATOR_NAME))

        try:
            with mock.patch.object(carb, "log_warn", wraps=carb.log_warn) as log_warn:
                ext_manager.set_extension_enabled_immediate(EXTENSION_NAME, False)
            await omni.kit.app.get_app().next_update_async()

            self.assertFalse(
                ext_manager.is_extension_enabled(EXTENSION_NAME),
                f"{EXTENSION_NAME} should be disabled; check for enabled dependents blocking the disable",
            )
            unregister_failures = [
                str(call.args[0])
                for call in log_warn.call_args_list
                if call.args and UNREGISTER_FAILURE_MESSAGE in str(call.args[0])
            ]
            self.assertEqual(unregister_failures, [], "on_shutdown failed to unregister writers or annotators")
            self.assertNotIn(WRITER_NAME, WriterRegistry.get_writers())
            self.assertNotIn(WRITER_NAME, WriterRegistry.get_writers(category=CATEGORY))
            self.assertFalse(SyntheticData.is_node_template_registered(ANNOTATOR_NAME))
        finally:
            ext_manager.set_extension_enabled_immediate(EXTENSION_NAME, True)
            await omni.kit.app.get_app().next_update_async()

        self.assertTrue(ext_manager.is_extension_enabled(EXTENSION_NAME))
        self.assertIn(WRITER_NAME, WriterRegistry.get_writers(category=CATEGORY))
        self.assertTrue(SyntheticData.is_node_template_registered(ANNOTATOR_NAME))
