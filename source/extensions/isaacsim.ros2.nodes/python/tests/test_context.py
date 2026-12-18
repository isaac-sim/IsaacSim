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

"""Exercise context domains and borrowed-context lifetime through ROS 2 publishers."""

import ctypes
import os
from pathlib import Path

import omni.graph.core as og
import omni.kit.app
import omni.usd
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase


class TestRos2Context(ROS2TestCase):
    """Verify context selection without interpreting opaque output handles."""

    async def setUp(self) -> None:
        """Prepare independently owned domain monitors."""
        await super().setUp()
        import rclpy

        self._global_domain = rclpy.get_default_context().get_domain_id()
        self._private_domain = 1 if self._global_domain != 1 else 2
        self._contexts = []
        self._executors = []
        self._stamp = 0
        extension_manager = omni.kit.app.get_app().get_extension_manager()
        extension_id = extension_manager.get_enabled_extension_id("isaacsim.ros2.nodes")
        extension_bin = Path(extension_manager.get_extension_path(extension_id)) / "bin"
        library_name = "isaacsim.ros2.nodes.tests.dll" if os.name == "nt" else "libisaacsim.ros2.nodes.tests.so"
        test_library = extension_bin / library_name
        self._context_identity = ctypes.CDLL(str(test_library)).getRos2ContextIdentity
        self._context_identity.argtypes = [ctypes.c_uint64]
        self._context_identity.restype = ctypes.c_uint64

    async def tearDown(self) -> None:
        """Destroy monitors before shutting down their contexts."""
        for executor in self._executors:
            executor.shutdown()
        try:
            await super().tearDown()
        finally:
            for context in self._contexts:
                context.try_shutdown()

    def _create_monitor(self, domain: int, topics: list[str]) -> tuple[object, dict[str, int]]:
        """Subscribe in an explicit domain with a context-specific executor.

        Args:
            domain: ROS domain to monitor.
            topics: Clock topics to subscribe to.

        Returns:
            Monitor node and latest timestamps by topic.
        """
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rosgraph_msgs.msg import Clock

        context = Context()
        rclpy.init(context=context, domain_id=domain)
        self._contexts.append(context)
        node = rclpy.create_node(f"context_monitor_{domain}", context=context)
        self._ros2_nodes.append(node)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        self._executors.append(executor)
        received = {}
        for topic in topics:
            self.create_subscription(
                node, Clock, topic, lambda message, topic=topic: received.update({topic: message.clock.sec}), 10
            )
        return node, received

    def _create_graph(self, path: str, domain: int | None = None) -> None:
        """Create a clock publisher, optionally driven by an explicit context.

        Args:
            path: Graph path and clock topic.
            domain: Explicit context domain, or None for the global context.
        """
        keys = og.Controller.Keys
        nodes = [("Tick", "omni.graph.action.OnPlaybackTick"), ("Publisher", "isaacsim.ros2.bridge.ROS2PublishClock")]
        connections = [("Tick.outputs:tick", "Publisher.inputs:execIn")]
        values = [("Publisher.inputs:topicName", path.lstrip("/"))]
        if domain is not None:
            nodes.append(("Context", "isaacsim.ros2.bridge.ROS2Context"))
            connections.append(("Context.outputs:context", "Publisher.inputs:context"))
            values.extend([("Context.inputs:domain_id", domain), ("Context.inputs:useDomainIDEnvVar", False)])
        og.Controller.edit(
            {"graph_path": path, "evaluator_name": "execution"},
            {keys.CREATE_NODES: nodes, keys.CONNECT: connections, keys.SET_VALUES: values},
        )

    async def _assert_publishing(self, path: str, monitor: tuple[object, dict[str, int]]) -> None:
        """Require a newly selected timestamp, not queued pre-reset messages.

        Args:
            path: Publisher graph path and clock topic.
            monitor: Monitor node and received timestamps.
        """
        node, received = monitor
        self._stamp += 1
        stamp = self._stamp
        og.Controller.set(og.Controller.attribute(f"{path}/Publisher.inputs:timeStamp"), float(stamp))

        def spin() -> None:
            for executor in self._executors:
                executor.spin_once(timeout_sec=0.01)

        await self.wait_for_publishers_on_topic(node, path, per_frame_callback=spin)
        self.assertTrue(
            await self.simulate_until_condition(
                lambda: received.get(path) == stamp, max_frames=180, per_frame_callback=spin
            ),
            f"No fresh message on {path} in domain {node.context.get_domain_id()}",
        )

    async def test_context_borrowed_deletion_preserves_publishers(self) -> None:
        """Deleting one matching context must preserve global and peer publishers."""
        self._create_graph("/global")
        self._create_graph("/borrower", self._global_domain)
        self._create_graph("/peer", self._global_domain)
        use_global = og.Controller.attribute("/borrower/Context.inputs:useGlobalContext")
        self.assertIs(og.Controller.get(use_global), True)
        monitor = self._create_monitor(self._global_domain, ["/global", "/borrower", "/peer"])
        self._timeline.play()
        for path in ("/global", "/borrower", "/peer"):
            await self._assert_publishing(path, monitor)
        global_identity = self._context_identity(0)
        self.assertNotEqual(global_identity, 0)
        borrower_handle = og.Controller.get(og.Controller.attribute("/borrower/Context.outputs:context"))
        peer_handle = og.Controller.get(og.Controller.attribute("/peer/Context.outputs:context"))
        for handle in (borrower_handle, peer_handle):
            self.assertNotEqual(handle, 0)
            self.assertEqual(self._context_identity(handle), global_identity)
        self.assertTrue(omni.usd.get_context().get_stage().RemovePrim("/borrower"))
        await omni.kit.app.get_app().next_update_async()
        for path in ("/global", "/peer"):
            await self._assert_publishing(path, monitor)
        self.assertEqual(self._context_identity(0), global_identity)
        self.assertEqual(self._context_identity(peer_handle), global_identity)

    async def test_context_effective_domain_stop_play(self) -> None:
        """Honor startup env precedence, then transition explicit domains and context modes."""
        self._create_graph("/global")
        self._create_graph("/selected", self._private_domain)
        global_monitor = self._create_monitor(self._global_domain, ["/global", "/selected"])
        private_monitor = self._create_monitor(self._private_domain, ["/selected"])
        for domain, use_env, use_global in (
            (self._private_domain, True, True),
            (self._private_domain, False, True),
            (self._global_domain, False, True),
            (self._global_domain, False, False),
            (self._private_domain, False, False),
            (self._global_domain, False, False),
            (self._global_domain, False, True),
        ):
            with self.subTest(domain=domain, use_env=use_env, use_global=use_global):
                og.Controller.set(og.Controller.attribute("/selected/Context.inputs:domain_id"), domain)
                og.Controller.set(og.Controller.attribute("/selected/Context.inputs:useDomainIDEnvVar"), use_env)
                og.Controller.set(og.Controller.attribute("/selected/Context.inputs:useGlobalContext"), use_global)
                self._timeline.play()
                monitor = (
                    global_monitor
                    if (use_env and "ROS_DOMAIN_ID" in os.environ) or domain == self._global_domain
                    else private_monitor
                )
                await self._assert_publishing("/selected", monitor)
                other_monitor = private_monitor if monitor is global_monitor else global_monitor
                self.assertNotEqual(other_monitor[1].get("/selected"), self._stamp)
                await self._assert_publishing("/global", global_monitor)
                global_identity = self._context_identity(0)
                self.assertNotEqual(global_identity, 0)
                selected_handle = og.Controller.get(og.Controller.attribute("/selected/Context.outputs:context"))
                self.assertNotEqual(selected_handle, 0)
                selected_identity = self._context_identity(selected_handle)
                self.assertNotEqual(selected_identity, 0)
                self.assertEqual(selected_identity == global_identity, monitor is global_monitor and use_global)
                self._timeline.stop()
                await omni.kit.app.get_app().next_update_async()
