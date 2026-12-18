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

"""Verifies the effort field of ROS 2 joint state messages published on the Newton backend.

The joint force solver output is either set or left at its default.
"""

import copy

import isaacsim.core.experimental.utils.prim as prim_utils
import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import usdrt.Sdf
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase
from pxr import UsdPhysics

from .common import get_qos_profile

SIMPLE_ARTICULATION_USD = "/Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd"
ROBOT_PATH = "/Articulation"


class _NewtonJointStatePublisherTestBase(ROS2TestCase):
    """Shared Newton configuration and graph setup for published joint state effort tests.

    Subclasses choose the Newton ``link_incoming_joint_force`` solver output through ``joint_force_output`` (``True``
    computes it from the first step, ``False`` leaves it to the graph's first query). Tests skip on other physics
    engines because that output exists only on Newton.
    """

    joint_force_output: bool = True

    async def setUp(self) -> None:
        """Select the solver output, open the simple articulation, and build the sensor-fed publish graph."""
        await super().setUp()
        self._configure_newton = None
        self._saved_newton_config = None
        if SimulationManager.get_active_physics_engine() != "newton":
            self.skipTest("The joint force solver output is a Newton backend option")

        # Imported here because the Newton extension is only loaded in the Newton test configuration.
        from isaacsim.physics.newton import NewtonConfig, configure_newton, get_newton_config

        self._configure_newton = configure_newton
        self._saved_newton_config = copy.deepcopy(get_newton_config()) or NewtonConfig()
        config = copy.deepcopy(self._saved_newton_config)
        config.solver_outputs.link_incoming_joint_force = self.joint_force_output
        configure_newton(config)

        result, _ = await stage_utils.open_stage_async(self._assets_root_path + SIMPLE_ARTICULATION_USD)
        self.assertTrue(result)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        stage_utils.set_stage_units(meters_per_unit=1.0)
        UsdPhysics.RevoluteJoint(prim_utils.get_prim_at_path(f"{ROBOT_PATH}/Arm/RevoluteJoint")).CreateAxisAttr("Y")
        await omni.kit.app.get_app().next_update_async()

        og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
                    ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(ROBOT_PATH)]),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
                    ("ReadJointState.outputs:execOut", "PublishJointState.inputs:execIn"),
                    ("ReadJointState.outputs:jointNames", "PublishJointState.inputs:jointNames"),
                    ("ReadJointState.outputs:jointPositions", "PublishJointState.inputs:jointPositions"),
                    ("ReadJointState.outputs:jointVelocities", "PublishJointState.inputs:jointVelocities"),
                    ("ReadJointState.outputs:jointEfforts", "PublishJointState.inputs:jointEfforts"),
                    ("ReadJointState.outputs:jointDofTypes", "PublishJointState.inputs:jointDofTypes"),
                    ("ReadJointState.outputs:stageMetersPerUnit", "PublishJointState.inputs:stageMetersPerUnit"),
                    ("ReadJointState.outputs:sensorTime", "PublishJointState.inputs:sensorTime"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                ],
            },
        )
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Stop playback and restore the previous Newton configuration."""
        if self._configure_newton is not None and self._saved_newton_config is not None:
            self._timeline.stop()
            await omni.kit.app.get_app().next_update_async()
            self._configure_newton(self._saved_newton_config)
        await super().tearDown()

    async def receive_joint_state(self, name: str, settle_frames: int = 30) -> object:
        """Play the simulation and return the latest joint state message after the arm settles.

        Args:
            name: Unique name for the ROS 2 subscriber node.
            settle_frames: Extra frames to simulate after the first message so the reading reflects steady state.

        Returns:
            The most recent ``sensor_msgs/JointState`` message received on ``joint_states``.
        """
        import rclpy
        from sensor_msgs.msg import JointState

        latest = {}

        def callback(msg: JointState) -> None:
            latest["msg"] = msg

        node = self.create_node(name)
        subscription = self.create_subscription(node, JointState, "joint_states", callback, get_qos_profile())

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, "joint_states", timeout_sec=10.0, per_frame_callback=spin)
        received = await self.simulate_until_condition(
            lambda: "msg" in latest and len(latest["msg"].position) > 0, max_frames=120, per_frame_callback=spin
        )
        self.assertTrue(received, "Timed out waiting for a joint_states message")
        for _ in range(settle_frames):
            await omni.kit.app.get_app().next_update_async()
            spin()

        message = latest["msg"]
        self._timeline.stop()
        spin()
        node.destroy_subscription(subscription)
        node.destroy_node()
        return message


class TestRos2JointStatePublisherNewtonEfforts(_NewtonJointStatePublisherTestBase):
    """Published joint state efforts with the Newton joint force solver output enabled."""

    joint_force_output = True

    async def test_published_efforts_are_nonzero(self) -> None:
        """Gravity loads the arm joint, so the effort published on joint_states must be finite and non-zero."""
        message = await self.receive_joint_state("isaac_sim_test_joint_state_newton_effort")

        efforts = np.asarray(message.effort, dtype=np.float32)
        self.assertEqual(len(efforts), len(message.position))
        self.assertTrue(np.isfinite(efforts).all(), "Published efforts must be finite")
        self.assertGreater(float(np.abs(efforts).max()), 1e-3, "Expected non-zero published effort under gravity load")


class TestRos2JointStatePublisherNewtonEffortsDefault(TestRos2JointStatePublisherNewtonEfforts):
    """Published joint state efforts with the joint force solver output left at its default.

    The Isaac Read Joint State node's first query enables the output, so a graph built the way the ROS 2 OmniGraphs
    menu builds it publishes efforts without any Newton configuration.
    """

    joint_force_output = False
