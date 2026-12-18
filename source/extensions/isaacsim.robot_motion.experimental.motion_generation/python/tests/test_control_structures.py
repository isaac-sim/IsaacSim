# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify motion-generation controller orchestration.

The tests exercise controller selection, reset timing, passthrough keyword
arguments, combined state merging, chained state transforms, and failure
propagation from child controllers.
"""

from enum import Enum
from typing import Any, Optional

# Import extension python module we are testing with absolute import path, as if we are an external user (i.e. a different extension)
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.kit.test
import warp as wp

SPEC = mg.RobotSpec(joint_space=["default", "other"], site_space=["base", "link_a", "site_a"])


# creating two dummy controller classes.
# we can control whether or not they throw errors.
# we can also see whether or not they were reset.
class DefaultController(mg.BaseController):
    """A test controller implementation that extends BaseController for motion generation testing.

    This controller provides basic functionality for testing robot motion generation workflows. It maintains
    internal state to track reset calls and can be configured to simulate error conditions for testing
    failure scenarios.

    The controller generates simple robot states with default joint configurations, returning zero values
    for positions, velocities, and efforts. It includes flags to control whether reset and forward
    operations should succeed or fail, making it useful for unit testing and validation of selectable controller
    behavior.

    Key features:
    - Tracks whether the controller has been reset via the ``was_reset`` attribute
    - Can simulate error conditions when ``should_error`` is set to True
    - Returns consistent default joint state with "default" joint name
    - Supports standard BaseController interface for reset and forward operations
    """

    def __init__(self) -> None:
        self._robot_spec: mg.RobotSpec = SPEC
        if not isinstance(self._robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        self.was_reset = False
        self.should_error = False

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> bool:
        """Resets the controller state and marks it as having been reset.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Desired target state for the robot.
            t: Current simulation time in seconds.
            **kwargs: Additional keyword arguments passed to the reset method.

        Returns:
            True if reset was successful, False if the controller is configured to error.
        """
        self.was_reset = True
        return not self.should_error

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> Optional[mg.RobotState]:
        """Computes the next robot state with default joint configurations.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Desired target state for the robot.
            t: Current simulation time in seconds.
            **kwargs: Additional keyword arguments passed to the forward method.

        Returns:
            Robot state with default joint positions, velocities, and efforts set to zero.
            Returns None if the controller is configured to error.
        """
        if self.should_error:
            return None
        return mg.RobotState(
            robot_spec=SPEC,
            joints=mg.JointState.from_name(
                robot_joint_space=["default", "other"],
                positions=(["default"], wp.array([0.0])),
                velocities=(["default"], wp.array([0.0])),
                efforts=(["default"], wp.array([0.0])),
            ),
        )


class OtherController(mg.BaseController):
    """A test controller that generates robot state outputs for the "other" joint space.

    This controller inherits from BaseController and provides a simple implementation for testing purposes.
    It maintains internal state to track reset status and error conditions, and generates robot states with
    specific joint values for the "other" joint in a dual-joint robot configuration.

    The controller outputs joint positions, velocities, and efforts all set to 1.0 for the "other" joint,
    while operating within a robot joint space containing both "default" and "other" joints. It can be
    configured to simulate error conditions for testing controller failure scenarios.
    """

    def __init__(self) -> None:
        self._robot_spec: mg.RobotSpec = SPEC
        if not isinstance(self._robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        self.was_reset = False
        self.should_error = False

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> bool:
        """Resets the controller to its initial state.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Desired target state for the robot.
            t: Current simulation time.
            **kwargs: Additional keyword arguments.

        Returns:
            True if reset was successful, False otherwise.
        """
        self.was_reset = True
        return not self.should_error

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> Optional[mg.RobotState]:
        """Computes the next control action for the robot.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Desired target state for the robot.
            t: Current simulation time.
            **kwargs: Additional keyword arguments.

        Returns:
            The computed robot state with joint positions, velocities, and efforts set to 1.0 for the "other" joint,
            or None if an error occurs.
        """
        if self.should_error:
            return None
        return mg.RobotState(
            robot_spec=SPEC,
            joints=mg.JointState.from_name(
                robot_joint_space=["default", "other"],
                positions=(["other"], wp.array([1.0])),
                velocities=(["other"], wp.array([1.0])),
                efforts=(["other"], wp.array([1.0])),
            ),
        )


class AddOneController(mg.BaseController):
    """A test controller that adds one to all joint state values from the setpoint state.

    This controller is designed for testing purposes and takes the setpoint robot state,
    adds 1.0 to all joint positions, velocities, and efforts, and returns the modified state.
    If no setpoint state is provided, it returns None.

    Args:
        robot_spec: Shared robot interface.

    Raises:
        ValueError: If robot_spec is not a RobotSpec.
    """

    def __init__(self, robot_spec: mg.RobotSpec) -> None:
        self._robot_spec: mg.RobotSpec = robot_spec
        if not isinstance(robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> bool:
        """Reset the controller.

        Args:
            estimated_state: The current estimated robot state.
            setpoint_state: The desired robot state target.
            t: Current time.
            **kwargs: Additional keyword arguments passed to the controller.

        Returns:
            True indicating successful reset.
        """
        return True

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> Optional[mg.RobotState]:
        """Generate control commands by adding one to all setpoint values.

        Args:
            estimated_state: The current estimated robot state.
            setpoint_state: The desired robot state target to modify.
            t: Current time.
            **kwargs: Additional keyword arguments passed to the controller.

        Returns:
            Modified robot state with all joint positions, velocities, and efforts increased by 1.0,
            or None if no setpoint state is provided.
        """
        if setpoint_state is None:
            return None
        return mg.RobotState(
            robot_spec=SPEC,
            joints=mg.JointState.from_name(
                robot_joint_space=setpoint_state.joints.robot_joint_space,
                positions=(
                    setpoint_state.joints.position_names,
                    wp.array(setpoint_state.joints.positions.numpy() + 1.0),
                ),
                velocities=(
                    setpoint_state.joints.velocity_names,
                    wp.array(setpoint_state.joints.velocities.numpy() + 1.0),
                ),
                efforts=(setpoint_state.joints.effort_names, wp.array(setpoint_state.joints.efforts.numpy() + 1.0)),
            ),
        )


class AlwaysFailsController(mg.BaseController):
    """A test controller that always fails during both reset and forward operations.

    This controller is designed for testing error handling and failure scenarios in motion generation
    systems. It consistently returns failure states to verify that parent controllers and control
    structures handle failures correctly.

    Args:
        robot_spec: Shared robot interface.

    Raises:
        ValueError: If robot_spec is not a RobotSpec.
    """

    def __init__(self, robot_spec: mg.RobotSpec) -> None:
        self._robot_spec: mg.RobotSpec = robot_spec
        if not isinstance(robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> bool:
        """Resets the controller and always returns failure status.

        Args:
            estimated_state: Current estimated robot state.
            setpoint_state: Target setpoint state for the robot.
            t: Current time in seconds.
            **kwargs: Additional keyword arguments passed to the controller.

        Returns:
            Always returns False to indicate reset failure.
        """
        return False

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> Optional[mg.RobotState]:
        """Computes the control output and always returns None to indicate failure.

        Args:
            estimated_state: Current estimated robot state.
            setpoint_state: Target setpoint state for the robot.
            t: Current time in seconds.
            **kwargs: Additional keyword arguments passed to the controller.

        Returns:
            Always returns None to indicate control computation failure.
        """
        return None


class SiteController(mg.BaseController):
    """Provide a fixed site position for controller composition tests.

    Args:
        site_name: Site receiving the position command.
    """

    def __init__(self, site_name: str) -> None:
        self._robot_spec: mg.RobotSpec = SPEC
        if not isinstance(self._robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        self.site_name: str = site_name

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Accept reset without changing the fixed command."""
        return True

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> mg.RobotState:
        """Return the fixed position for the configured site."""
        return mg.RobotState(
            robot_spec=self.robot_spec,
            sites=mg.SpatialState.from_name(
                spatial_space=SPEC.site_space,
                positions=([self.site_name], wp.array([[1.0, 2.0, 3.0]], dtype=wp.float32)),
            ),
        )


# Having a test class dervived from omni.kit.test.AsyncTestCase declared on the root of the module will make it auto-discoverable by omni.kit.test
class TestControlStructures(omni.kit.test.AsyncTestCase):
    """Test class for validating control structure implementations in the motion generation framework.

    This class contains comprehensive test cases for the core control structures including SelectableController,
    CombinedController, and ChainedController. It verifies controller switching mechanisms, error handling,
    state management, and proper composition of multiple controllers.

    The tests use dummy controller implementations to validate:

    - Selectable controller functionality with enum-based controller selection
    - Parallel execution of multiple controllers with state merging
    - Chained controller with output propagation
    - Error propagation and failure handling across control structures
    - Reset behavior and state management
    - Proper handling of robot state components (joints, sites)
    """

    # Before running each test
    async def setUp(self) -> None:
        """Set up test fixtures before each test method is run."""

    # After running each test
    async def tearDown(self) -> None:
        """Clean up after each test method has run."""

    async def test_selectable_controller(self) -> None:
        """Test SelectableController functionality including creation, controller switching, and error handling."""

        # creating a controller selection enum:
        class ControllerSelection(Enum):
            DEFAULT = 0
            OTHER = 1
            DOES_NOT_EXIST = 2

        # selectable controller must have at least one controller.
        self.assertRaises(
            ValueError,
            mg.SelectableController,
            controller_options={},
            initial_controller_selection=ControllerSelection.DEFAULT,
        )

        # create a selectable controller:
        selectable_controller = mg.SelectableController(
            controller_options={
                ControllerSelection.DEFAULT: DefaultController(),
                ControllerSelection.OTHER: OtherController(),
            },
            initial_controller_selection=ControllerSelection.DEFAULT,
        )

        # before running either controller, we should get that they have
        # not been reset:
        self.assertFalse(selectable_controller.get_controller(ControllerSelection.DEFAULT).was_reset)
        self.assertFalse(selectable_controller.get_controller(ControllerSelection.OTHER).was_reset)

        # create a robot state:
        robot_state = mg.RobotState(robot_spec=SPEC)

        # create a time:
        t = 0.0

        # reset the selectable controller:
        success = selectable_controller.reset(estimated_state=robot_state, setpoint_state=None, t=t)
        self.assertTrue(success)

        # now, the default controller (DEFAULT) should have been reset,
        # but the OTHER controller should not have been reset:
        self.assertTrue(selectable_controller.get_controller(ControllerSelection.DEFAULT).was_reset)
        self.assertFalse(selectable_controller.get_controller(ControllerSelection.OTHER).was_reset)
        self.assertEqual(selectable_controller.get_active_controller_enum(), ControllerSelection.DEFAULT)

        # forward the selectable controller, confirming that the default is running.
        action = selectable_controller.forward(estimated_state=robot_state, setpoint_state=None, t=t)
        self.assertIsNotNone(action)
        self.assertEqual(action.joints.position_names, ["default"])
        self.assertEqual(action.joints.velocity_names, ["default"])
        self.assertEqual(action.joints.effort_names, ["default"])
        self.assertTrue(np.allclose(action.joints.position_indices.numpy(), [0]))
        self.assertTrue(np.allclose(action.joints.velocity_indices.numpy(), [0]))
        self.assertTrue(np.allclose(action.joints.effort_indices.numpy(), [0]))
        self.assertTrue(np.allclose(action.joints.positions.numpy(), np.array([0.0])))
        self.assertTrue(np.allclose(action.joints.velocities.numpy(), np.array([0.0])))
        self.assertTrue(np.allclose(action.joints.efforts.numpy(), np.array([0.0])))

        # if the active controller fails without switching, forward returns None.
        selectable_controller.get_controller(ControllerSelection.DEFAULT).should_error = True
        action = selectable_controller.forward(estimated_state=robot_state, setpoint_state=None, t=t)
        self.assertIsNone(action)
        selectable_controller.get_controller(ControllerSelection.DEFAULT).should_error = False

        # The controller resets should still not have changed:
        self.assertTrue(selectable_controller.get_controller(ControllerSelection.DEFAULT).was_reset)
        self.assertFalse(selectable_controller.get_controller(ControllerSelection.OTHER).was_reset)

        # change the controller to be the OTHER controller:
        selectable_controller.set_next_controller(ControllerSelection.OTHER)

        # The controller resets should still not have changed,
        # since the next controller will be reset on the next forward call:
        self.assertTrue(selectable_controller.get_controller(ControllerSelection.DEFAULT).was_reset)
        self.assertFalse(selectable_controller.get_controller(ControllerSelection.OTHER).was_reset)

        # the active controller enum should still not have changed, since we haven't called forward yet:
        self.assertEqual(selectable_controller.get_active_controller_enum(), ControllerSelection.DEFAULT)

        # forward the selectable controller:
        action = selectable_controller.forward(estimated_state=robot_state, setpoint_state=None, t=t)

        # the active controller enum should have changed to the OTHER controller:
        self.assertEqual(selectable_controller.get_active_controller_enum(), ControllerSelection.OTHER)

        # Now both controllers would have had reset called on them:
        self.assertTrue(selectable_controller.get_controller(ControllerSelection.DEFAULT).was_reset)
        self.assertTrue(selectable_controller.get_controller(ControllerSelection.OTHER).was_reset)

        # confirming that the OTHER controller is running, and that it did not throw an error.
        self.assertIsNotNone(action)
        self.assertEqual(action.joints.position_names, ["other"])
        self.assertEqual(action.joints.velocity_names, ["other"])
        self.assertEqual(action.joints.effort_names, ["other"])
        self.assertTrue(np.allclose(action.joints.position_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.velocity_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.effort_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.positions.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(action.joints.velocities.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(action.joints.efforts.numpy(), np.array([1.0])))

        # arbitrary kwargs can be passed to the forward and reset calls:
        success = selectable_controller.reset(
            estimated_state=robot_state, setpoint_state=None, t=t, first_kwarg="string", second_kwarg=None
        )
        self.assertTrue(success)
        selectable_controller.set_next_controller(ControllerSelection.OTHER)
        action = selectable_controller.forward(
            estimated_state=robot_state, setpoint_state=None, t=t, first_kwarg="string", second_kwarg=None
        )
        self.assertIsNotNone(action)
        self.assertEqual(action.joints.position_names, ["other"])
        self.assertEqual(action.joints.velocity_names, ["other"])
        self.assertEqual(action.joints.effort_names, ["other"])
        self.assertTrue(np.allclose(action.joints.position_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.velocity_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.effort_indices.numpy(), [1]))
        self.assertTrue(np.allclose(action.joints.positions.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(action.joints.velocities.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(action.joints.efforts.numpy(), np.array([1.0])))

        # now, say that we should throw an error on the default controller,
        # set the desired controller to be the default controller again,
        # and then call forward again:
        selectable_controller.get_controller(ControllerSelection.DEFAULT).should_error = True
        selectable_controller.set_next_controller(ControllerSelection.DEFAULT)

        # attempting to call forward, but having an error while resetting the controller
        # causes an exception to be raised.
        self.assertRaises(
            RuntimeError, selectable_controller.forward, estimated_state=robot_state, setpoint_state=None, t=t
        )

        # attempts to set the next enum, where the enum has not associated controller:
        self.assertRaises(LookupError, selectable_controller.set_next_controller, ControllerSelection.DOES_NOT_EXIST)

        # attempts to get the controller associated with the non-existant controller:
        self.assertRaises(LookupError, selectable_controller.get_controller, ControllerSelection.DOES_NOT_EXIST)

        # assert that we can get the controller for controllers that do exist:
        self.assertIsNotNone(selectable_controller.get_controller(ControllerSelection.DEFAULT))
        self.assertIsNotNone(selectable_controller.get_controller(ControllerSelection.OTHER))

    async def test_combined_controller(self) -> None:
        """Test CombinedController functionality including output combination and error propagation."""
        # combined controller must have at least two controllers.
        self.assertRaises(ValueError, mg.CombinedController, controllers=[])
        self.assertRaises(ValueError, mg.CombinedController, controllers=[DefaultController()])

        # create our combined controller with two different controllers:
        combined_controller = mg.CombinedController(
            controllers=[DefaultController(), OtherController()],
        )

        empty_robot_state = mg.RobotState(robot_spec=SPEC)

        # reset the combined controller:
        success = combined_controller.reset(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertTrue(success)

        # forward the combined controller:
        desired_state = combined_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNotNone(desired_state)
        self.assertEqual(desired_state.joints.position_names, ["default", "other"])
        self.assertEqual(desired_state.joints.velocity_names, ["default", "other"])
        self.assertEqual(desired_state.joints.effort_names, ["default", "other"])
        self.assertTrue(np.allclose(desired_state.joints.position_indices.numpy(), [0, 1]))
        self.assertTrue(np.allclose(desired_state.joints.velocity_indices.numpy(), [0, 1]))
        self.assertTrue(np.allclose(desired_state.joints.effort_indices.numpy(), [0, 1]))
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([0.0, 1.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([0.0, 1.0])))
        self.assertTrue(np.allclose(desired_state.joints.efforts.numpy(), np.array([0.0, 1.0])))

        # trying to run with two identical controllers will be invalid:
        combined_controller = mg.CombinedController(
            controllers=[DefaultController(), DefaultController()],
        )
        desired_state = combined_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNone(desired_state)

        # if any controller fails, the whole combined controller will fail:
        combined_controller = mg.CombinedController(
            controllers=[DefaultController(), AlwaysFailsController(SPEC)],
        )
        desired_state = combined_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNone(desired_state)

        success = combined_controller.reset(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertFalse(success)

        combined_controller = mg.CombinedController(
            controllers=[SiteController("base"), SiteController("link_a"), SiteController("site_a")],
        )
        desired_state = combined_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIs(desired_state.robot_spec, SPEC)
        self.assertEqual(desired_state.sites.position_names, SPEC.site_space)
        np.testing.assert_allclose(desired_state.sites.positions.numpy(), [[1.0, 2.0, 3.0]] * 3)

    async def test_robot_spec_property_is_required(self) -> None:
        """Require a spec property without adding storage or initialization to the base."""

        class MissingSpecController(mg.BaseController):
            """Incomplete implementation of the abstract controller interface."""

            reset = AlwaysFailsController.reset
            forward = AlwaysFailsController.forward

        self.assertEqual(mg.BaseController.__abstractmethods__, {"reset", "forward", "robot_spec"})
        self.assertNotIn("__init__", mg.BaseController.__dict__)
        self.assertNotIn("_check_states", mg.BaseController.__dict__)
        self.assertRaisesRegex(TypeError, "robot_spec", MissingSpecController)
        self.assertIs(AlwaysFailsController(SPEC).robot_spec, SPEC)

    async def test_equivalent_specs_can_compose(self) -> None:
        """Accept independently constructed interfaces with identical layouts."""
        other_spec = mg.RobotSpec(joint_space=SPEC.joint_space, site_space=SPEC.site_space)
        first, second = AddOneController(SPEC), AddOneController(other_spec)
        for controller in (
            mg.CombinedController([first, second]),
            mg.ChainedController([first, second]),
            mg.SelectableController({0: first, 1: second}, 0),
        ):
            self.assertTrue(controller.reset(estimated_state=mg.RobotState(other_spec), setpoint_state=None, t=0.0))
        self.assertTrue(mg.check_robot_state_specs(SPEC, mg.RobotState(other_spec), mg.RobotState(other_spec)))

    async def test_spec_compatibility(self) -> None:
        """Reject controller composition and states with different spec layouts."""
        other_spec = mg.RobotSpec(joint_space=SPEC.joint_space, site_space=SPEC.site_space + ["extra"])
        a, b = AlwaysFailsController(SPEC), AlwaysFailsController(other_spec)
        for factory in (mg.CombinedController, mg.ChainedController):
            self.assertRaises(ValueError, factory, [a, b])
        self.assertRaises(ValueError, mg.SelectableController, {0: a, 1: b}, 0)
        state = mg.RobotState(other_spec)
        for controller in (
            mg.CombinedController([a, a]),
            mg.ChainedController([a, a]),
            mg.SelectableController({0: a}, 0),
        ):
            self.assertFalse(controller.reset(estimated_state=state, setpoint_state=None, t=0.0))
            self.assertIsNone(controller.forward(estimated_state=state, setpoint_state=None, t=0.0))

    async def test_chained_controller(self) -> None:
        """Test ChainedController functionality including chaining controllers and error propagation."""
        # chained controller must have at least two controllers.
        self.assertRaises(ValueError, mg.ChainedController, controllers=[])
        self.assertRaises(ValueError, mg.ChainedController, controllers=[DefaultController()])

        # create our chained controller with the add one controller being the final controller.
        chained_controller = mg.ChainedController(
            controllers=[DefaultController(), AddOneController(SPEC)],
        )

        empty_robot_state = mg.RobotState(robot_spec=SPEC)

        # reset the chained controller:
        success = chained_controller.reset(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertTrue(success)

        # forward the chained controller, all outputs have one added to them.
        desired_state = chained_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNotNone(desired_state)
        self.assertEqual(desired_state.joints.position_names, ["default"])
        self.assertEqual(desired_state.joints.velocity_names, ["default"])
        self.assertEqual(desired_state.joints.effort_names, ["default"])
        self.assertTrue(np.allclose(desired_state.joints.position_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.velocity_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.effort_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([1.0])))
        self.assertTrue(np.allclose(desired_state.joints.efforts.numpy(), np.array([1.0])))

        # create our chained controller with several add one controllers.
        chained_controller = mg.ChainedController(
            controllers=[
                DefaultController(),
                AddOneController(SPEC),
                AddOneController(SPEC),
                AddOneController(SPEC),
            ],
        )

        empty_robot_state = mg.RobotState(robot_spec=SPEC)

        # reset the chained controller:
        success = chained_controller.reset(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertTrue(success)

        # forward the chained controller, all outputs have 3 added to them (from 3 AddOneControllers).
        desired_state = chained_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNotNone(desired_state)
        self.assertEqual(desired_state.joints.position_names, ["default"])
        self.assertEqual(desired_state.joints.velocity_names, ["default"])
        self.assertEqual(desired_state.joints.effort_names, ["default"])
        self.assertTrue(np.allclose(desired_state.joints.position_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.velocity_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.effort_indices.numpy(), [0]))
        self.assertTrue(np.allclose(desired_state.joints.positions.numpy(), np.array([3.0])))
        self.assertTrue(np.allclose(desired_state.joints.velocities.numpy(), np.array([3.0])))
        self.assertTrue(np.allclose(desired_state.joints.efforts.numpy(), np.array([3.0])))

        # if any controller fails, the whole chained controller will fail:
        chained_controller = mg.ChainedController(
            controllers=[DefaultController(), AlwaysFailsController(SPEC), AddOneController(SPEC)],
        )
        desired_state = chained_controller.forward(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertIsNone(desired_state)

        success = chained_controller.reset(estimated_state=empty_robot_state, setpoint_state=None, t=0.0)
        self.assertFalse(success)
