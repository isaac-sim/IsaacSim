# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Tests for the deprecated URDFImportFromROS2Node command."""

import asyncio
import shutil
import tempfile
import threading

import omni.kit.commands
import omni.kit.test
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase
from isaacsim.ros2.urdf.robot_definition_reader import RobotDefinitionReader
from omni.client import Result


class TestURDFImportFromROS2NodeCommand(ROS2TestCase):
    """Test the deprecated URDFImportFromROS2Node omni.kit.commands command."""

    async def setUp(self) -> None:
        """Prepare the test fixture."""
        await super().setUp()
        self._tmpdir = tempfile.mkdtemp(prefix="ros2_urdf_cmd_test_")
        self._prev_tempdir = tempfile.tempdir
        tempfile.tempdir = self._tmpdir
        self._success = False
        stage_utils.create_new_stage()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Clean up ROS 2 resources."""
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

    async def test_command_returns_ok(self) -> None:
        """Test that executing the deprecated command returns Result.OK."""
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.utilities import get_default_context

        self._server_stop_event = threading.Event()
        server_ready = threading.Event()

        def _run_service() -> None:
            self._server_context = Context()
            rclpy.init(context=self._server_context)
            self._server_node = rclpy.create_node("robot_state_publisher", context=self._server_context)
            self._expected_urdf = "<robot name='test'><link name='base_link'/></robot>"
            self._server_node.declare_parameter("robot_description", self._expected_urdf)
            self._executor = MultiThreadedExecutor(context=self._server_context)
            self._executor.add_node(self._server_node)
            server_ready.set()
            while not self._server_stop_event.is_set():
                self._executor.spin_once(timeout_sec=0.02)

        self._server_thread = threading.Thread(target=_run_service, daemon=True)
        self._server_thread.start()
        self.assertTrue(server_ready.wait(timeout=5.0), "ROS 2 node failed to start")
        await omni.kit.app.get_app().next_update_async()

        default_context = get_default_context()
        self.assertTrue(default_context.ok(), "Shared default ROS 2 context was not initialized")

        reader = RobotDefinitionReader()
        reader.start_get_robot_description("isaacsim_missing_robot_description_server")
        missing_request_thread = reader._request_thread
        private_context = reader._request_context
        self.assertIsNotNone(missing_request_thread, "Missing-node robot description request did not start")
        self.assertTrue(missing_request_thread.is_alive(), "Missing-node request stopped before it could be cancelled")
        self.assertIsNotNone(private_context, "Robot description request did not create a private ROS 2 context")
        self.assertIsNot(
            private_context, default_context, "Robot description request reused the shared default context"
        )
        self.assertIs(reader.node.context, private_context, "Robot description node did not use its private context")

        reader.cancel()
        self.assertFalse(missing_request_thread.is_alive(), "Cancelled robot description request did not stop")
        self.assertFalse(private_context.ok(), "Cancelled request left its private ROS 2 context initialized")
        self.assertIsNone(reader._request_thread, "Cancelled request retained its worker thread")
        self.assertIsNone(reader._request_context, "Cancelled request retained its private context")
        self.assertIsNone(reader.node, "Cancelled request retained its ROS 2 node")
        self.assertIsNone(reader.future, "Cancelled request retained its service future")
        self.assertIs(get_default_context(), default_context, "Cancelling replaced the shared default ROS 2 context")
        self.assertTrue(default_context.ok(), "Cancelling a robot-description request shut down the shared context")

        reader.urdf_doc = ""
        status, result = omni.kit.commands.execute(
            "URDFImportFromROS2Node",
            ros2_node_name="robot_state_publisher",
        )
        self.assertTrue(status)
        self.assertEqual(result, Result.OK)

        # `execute()` returns before the asynchronous parameter request completes.
        # Let the client receive the response before teardown destroys it; otherwise
        # the service logs a failed-to-send-response error that fails the test process.
        request_thread = reader._request_thread
        if request_thread is not None:
            await asyncio.to_thread(request_thread.join, 5.0)
            self.assertFalse(request_thread.is_alive(), "Robot description request did not finish")
        await omni.kit.app.get_app().next_update_async()

        self.assertEqual(reader.urdf_doc, self._expected_urdf, "Robot description was not retrieved")
        self.assertIsNone(reader._request_thread, "Completed request retained its worker thread")
        self.assertIsNone(reader._request_context, "Completed request retained its private context")
        self.assertIsNone(reader.node, "Completed request retained its ROS 2 node")
        self.assertIsNone(reader.future, "Completed request retained its service future")
        self.assertIs(get_default_context(), default_context, "Retrieval replaced the shared default ROS 2 context")
        self.assertTrue(default_context.ok(), "Robot-description retrieval shut down the shared default context")
        self.assertTrue(rclpy.ok(), "Robot-description retrieval shut down rclpy")

        reader.cancel()
        self.assertIs(get_default_context(), default_context, "Cancelling replaced the shared default ROS 2 context")
        self.assertTrue(default_context.ok(), "Cancelling a completed request shut down the shared context")
        self._success = True
