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

"""UI tests for importing URDF from a ROS 2 node."""

import asyncio
import os
import shutil
import tempfile
import threading
import time
from unittest import mock

import omni.kit.actions.core
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.usd
from isaacsim.asset.importer.urdf import URDFImporterConfig
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase
from isaacsim.ros2.urdf.robot_definition_reader import RobotDefinitionReader
from isaacsim.ros2.urdf.robot_description import RobotDescription
from isaacsim.test.utils import find_widget_with_retry
from pxr import Sdf


class TestRobotDescriptionStagePreservation(omni.kit.test.AsyncTestCase):
    """Test stage preservation without requiring a live ROS 2 graph."""

    async def test_failed_conversion_preserves_current_stage(self) -> None:
        """Keep the current stage open when URDF conversion fails."""
        temp_dir = tempfile.mkdtemp(prefix="ros2_urdf_failure_test_")
        try:
            stage_utils.create_new_stage()
            stage_utils.define_prim("/World/UnsavedEdit", type_name="Xform")
            stage_id = omni.usd.get_context().get_stage_id()

            urdf_path = os.path.join(temp_dir, "malformed.urdf")
            with open(urdf_path, "w", encoding="utf-8") as urdf_file:
                urdf_file.write("<robot>")

            robot_description = RobotDescription.__new__(RobotDescription)
            robot_description._models = {}
            robot_description._config = URDFImporterConfig()
            robot_description._last_urdf_path = urdf_path
            robot_description.urdf_importer = mock.Mock()
            robot_description.urdf_importer.import_urdf.return_value = None

            with mock.patch("carb.log_error") as log_error:
                robot_description._on_import_clicked()

            log_error.assert_called_once()
            self.assertEqual(omni.usd.get_context().get_stage_id(), stage_id)
            self.assertTrue(stage_utils.get_current_stage().GetPrimAtPath("/World/UnsavedEdit").IsValid())
            self.assertTrue(os.path.isfile(urdf_path))
        finally:
            shutil.rmtree(temp_dir, ignore_errors=True)


class TestRos2UrdfNodeImporter(ROS2TestCase):
    """Test importing a URDF from a ROS 2 node via the UI."""

    async def setUp(self) -> None:
        """Prepare the UI test fixture."""
        await super().setUp()
        ext_manager = omni.kit.app.get_app().get_extension_manager()
        self._ros2_urdf_ext_id = ext_manager.get_enabled_extension_id("isaacsim.ros2.urdf")
        ext_id = ext_manager.get_enabled_extension_id("isaacsim.asset.importer.urdf")
        self._extension_path = ext_manager.get_extension_path(ext_id)
        self._urdf_path = os.path.normpath(
            os.path.join(
                self._extension_path,
                "data",
                "urdf",
                "tests",
                "test_basic.urdf",
            )
        )
        self._tmpdir = tempfile.mkdtemp(prefix="ros2_urdf_test_")
        self._prev_tempdir = tempfile.tempdir
        tempfile.tempdir = self._tmpdir
        self._success = False
        stage_utils.create_new_stage()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Clean up after the test."""
        import rclpy

        RobotDefinitionReader().cancel()
        if hasattr(self, "_server_stop_event"):
            self._server_stop_event.set()
        if hasattr(self, "_server_thread") and self._server_thread.is_alive():
            self._server_thread.join(timeout=2.0)
        if hasattr(self, "_executor") and hasattr(self, "_server_node"):
            try:
                self._executor.remove_node(self._server_node)
            except Exception:
                pass
        if hasattr(self, "_server_node"):
            try:
                self._server_node.destroy_node()
            except Exception:
                pass
        if hasattr(self, "_server_context"):
            try:
                rclpy.shutdown(context=self._server_context)
            except Exception:
                pass
        tempfile.tempdir = self._prev_tempdir
        if self._success:
            shutil.rmtree(self._tmpdir, ignore_errors=True)
        await super().tearDown()

    async def test_import_basic_urdf_from_ros2_node(self) -> None:
        """Import a URDF description from ROS 2 and validate the stage."""
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor

        with open(self._urdf_path, encoding="utf-8") as file:
            self._urdf_text = file.read()

        self._node_name = "robot_state_publisher"
        self._server_ready_event = threading.Event()
        self._server_stop_event = threading.Event()

        def _run_service() -> None:
            self._server_context = Context()
            rclpy.init(context=self._server_context)
            self._server_node = rclpy.create_node(self._node_name, context=self._server_context)
            self._server_node.declare_parameter("robot_description", self._urdf_text)
            self._executor = MultiThreadedExecutor(context=self._server_context)
            self._executor.add_node(self._server_node)
            self._server_ready_event.set()

            while not self._server_stop_event.is_set():
                self._executor.spin_once(timeout_sec=0.02)

        self._server_thread = threading.Thread(target=_run_service, daemon=True)
        self._server_thread.start()

        server_started = await asyncio.to_thread(self._server_ready_event.wait, 5.0)
        self.assertTrue(server_started, f"ROS 2 node '{self._node_name}' failed to start within 5 seconds")

        await omni.kit.app.get_app().next_update_async()

        omni.kit.actions.core.execute_action(self._ros2_urdf_ext_id, "import_from_ros2_urdf")
        await omni.kit.app.get_app().next_update_async()

        add_reference_checkbox = await find_widget_with_retry(
            "Import from ROS2 URDF Node//Frame/**/CheckBox[*].identifier=='urdf_add_reference_to_stage'"
        )
        self.assertFalse(add_reference_checkbox.model.get_value_as_bool())

        decimate_meshes_checkbox = await find_widget_with_retry(
            "Import from ROS2 URDF Node//Frame/**/CheckBox[*].identifier=='urdf_decimate_meshes'"
        )
        self.assertFalse(decimate_meshes_checkbox.model.get_value_as_bool())

        string_field = await find_widget_with_retry(
            "Import from ROS2 URDF Node//Frame/**/StringField[*].identifier=='ros2_urdf_node_name'"
        )
        string_field.model.set_value(self._node_name)
        self.assertEqual(string_field.model.get_value_as_string(), self._node_name)

        find_node_button = await find_widget_with_retry(
            "Import from ROS2 URDF Node//Frame/**/Button[*].identifier=='ros2_urdf_find_node'"
        )
        # Invoke the registered callback directly because pointer-based clicks and
        # edit-end events depend on layout geometry unavailable in `--no-window` tests.
        find_node_button.widget.call_clicked_fn()

        import_button = await find_widget_with_retry(
            "Import from ROS2 URDF Node//Frame/**/Button[*].identifier=='ros2_urdf_import'",
            max_frames=300,
        )
        deadline = time.monotonic() + 10.0
        while not import_button.widget.enabled and time.monotonic() < deadline:
            await omni.kit.app.get_app().next_update_async()
        self.assertTrue(
            import_button.widget.enabled,
            "Import button was found but did not become enabled after fetching the ROS 2 robot_description.",
        )
        self.assertTrue(rclpy.ok(), "Robot-description retrieval shut down the shared default ROS 2 context")

        # Invoke the button's registered UI callback directly because pointer-based
        # clicks depend on layout geometry that headless extension tests do not have.
        import_button.widget.call_clicked_fn()
        await ui_test.human_delay()

        # Wait for the USD stage to finish loading after the import (up to ~3 seconds).
        for _ in range(60):
            await omni.kit.app.get_app().next_update_async()
            if omni.usd.get_context().get_stage_loading_status()[2] == 0:
                break

        stage = stage_utils.get_current_stage()
        self.assertIsNotNone(stage, "No USD stage is open after the URDF import")

        prim = stage.GetDefaultPrim()
        self.assertTrue(
            prim.IsValid(),
            f"Stage has no valid default prim after importing URDF from '{self._node_name}'. "
            "The URDF importer may have failed or the resulting stage was not opened.",
        )
        self.assertNotEqual(
            prim.GetPath(),
            Sdf.Path.emptyPath,
            f"Default prim path is empty after importing URDF from '{self._node_name}'.",
        )
        self._success = True
