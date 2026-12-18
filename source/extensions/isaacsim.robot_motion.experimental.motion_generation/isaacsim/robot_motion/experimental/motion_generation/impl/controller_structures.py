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

"""Controller structures for composing and organizing multiple robot motion controllers."""

from enum import Enum

import carb
import numpy as np
import warp as wp

from .base_controller import BaseController
from .types import RobotSpec, RobotState, SignalKey, check_robot_state_specs, combine_robot_states


# Class to contain any number of controllers. Because they all have the same API,
# we can swap any two controllers at run-time.
class SelectableController(BaseController):
    """Controller class which contains any number of controllers.

    Can switch between controllers at run-time using a selection key.

    Args:
        controller_options: Mapping of selection keys to controllers.
        initial_controller_selection: Selection key for the initial controller.
        selection_signal: Optional scalar int32 signal declared in the shared RobotSpec.
            When supplied, forward reads selection from setpoint_state.signals. Options must use
            int or IntEnum keys. An absent signal keeps the current selection.

    Raises:
        TypeError: If signal-based controller option keys are not integers or IntEnum members.
        ValueError: If no controllers are provided, specs differ, the selection signal is invalid,
            or integer keys do not fit in int32.

    Example:

    .. code-block:: python

        >>> selectable_controller = SelectableController(
        ...     controller_options=controller_options,
        ...     initial_controller_selection=initial_selection,
        ...     selection_signal=spec.signals["controller_selection"],
        ... )
        >>> selectable_controller.get_active_controller_enum() == initial_selection
        True
    """

    def __init__(
        self,
        controller_options: dict[Enum | int, BaseController],
        initial_controller_selection: Enum | int,
        *,
        selection_signal: SignalKey | None = None,
    ) -> None:
        self._controller_options = dict(controller_options)
        if len(controller_options) == 0:
            raise ValueError("SelectableController must have at least one controller.")
        self._robot_spec: RobotSpec = controller_options[initial_controller_selection].robot_spec
        if not isinstance(self._robot_spec, RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        if any(c.robot_spec != self.robot_spec for c in controller_options.values()):
            raise ValueError("All controllers must have equal RobotSpecs.")
        if selection_signal is not None:
            if (
                not isinstance(selection_signal, SignalKey)
                or selection_signal.dtype is not wp.int32
                or selection_signal.shape != ()
                or self.robot_spec.signals.get(selection_signal.name) != selection_signal
            ):
                raise ValueError("selection_signal must be a scalar int32 signal declared in robot_spec.")
            limits = np.iinfo(np.int32)
            for key in controller_options:
                if not isinstance(key, int) or isinstance(key, bool):
                    raise TypeError("Controller option keys must be integers or IntEnum members.")
                if not limits.min <= key <= limits.max:
                    raise ValueError("Controller option keys must fit in int32.")
        self._selection_signal: SignalKey | None = selection_signal
        self._active_controller = controller_options[initial_controller_selection]

        # storing the initial, active, and next controller:
        self._initial_controller_selection = initial_controller_selection
        self._active_controller_selection = initial_controller_selection
        self._next_controller_selection = initial_controller_selection

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> from unittest.mock import Mock
                >>> from isaacsim.robot_motion.experimental import motion_generation as mg

                >>> spec = mg.RobotSpec(joint_space=["elbow"])
                >>> child = Mock(spec=mg.BaseController, robot_spec=spec)
                >>> controller = mg.SelectableController({0: child}, 0)
                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Set the initial controller to be active again and call reset on it.

        A setpoint selection signal takes effect on the next forward call.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments.

        Returns:
            True if reset succeeded, False otherwise.

        Example:

        .. code-block:: python

            >>> ok = selectable_controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if not ok:
            ...     raise RuntimeError("Controller reset failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        self._active_controller_selection = self._initial_controller_selection
        self._next_controller_selection = self._initial_controller_selection
        self._active_controller = self._controller_options[self._initial_controller_selection]
        return self._active_controller.reset(
            estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs
        )

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Run the active controller.

        If the active controller has changed since the last forward call, the controller is
        switched to the next controller, and then the reset function is called on the new
        controller. A supplied selection signal takes effect on this call. Repeating the active
        selection does not reset it. Missing signals keep the current selection; unknown values
        return None without switching. CUDA selection values are read back for Python dispatch.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments.

        Returns:
            Desired robot state for the robot to track, or None if the active controller fails
            to produce a valid output.

        Raises:
            RuntimeError: If resetting the new controller fails during the switch.

        Example:

        .. code-block:: python

            >>> desired = selectable_controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if desired is None:
            ...     print("Controller failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if self._selection_signal is not None and setpoint_state is not None:
            selection = setpoint_state.signals.get(self._selection_signal)
            if selection is not None:
                requested = int(selection.numpy()[0])
                if requested not in self._controller_options:
                    carb.log_warn(f"SelectableController: unknown selection {requested}.")
                    return None
                self._next_controller_selection = requested
        if self._next_controller_selection != self._active_controller_selection:
            self._active_controller = self._controller_options[self._next_controller_selection]

            # save which controller is active.
            self._active_controller_selection = self._next_controller_selection

            if not self._active_controller.reset(
                estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs
            ):
                raise RuntimeError(
                    f"Error resetting controller {self._next_controller_selection} during call to forward."
                )

        # run the controller and return its result.
        return self._active_controller.forward(
            estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs
        )

    def set_next_controller(self, next_controller_selection: Enum) -> None:
        """Set the controller which will be running starting at the next time-step.

        This function is typically called by a higher-level behavior control scheme,
        such as a state-machine or a behavior tree.

        Args:
            next_controller_selection: Selection key for the controller to switch to.

        Raises:
            LookupError: If the requested enum does not correspond to any controller.
            ValueError: If this selector is configured to read a selection signal.

        Example:

        .. code-block:: python

            >>> selectable_controller.set_next_controller(next_controller_selection)
        """
        if self._selection_signal is not None:
            raise ValueError("Supply controller selection through setpoint_state.signals.")
        if next_controller_selection not in self._controller_options:
            raise LookupError("There is no controller which corresponds to the requested enum.")
        self._next_controller_selection = next_controller_selection

    def get_active_controller_enum(self) -> Enum | int:
        """Get the enum of the currently active controller.

        This function is typically called by a higher-level behavior control scheme,
        such as a state-machine or a behavior tree.

        Returns:
            Selection key for the currently active controller.

        Example:

        .. code-block:: python

            >>> active = selectable_controller.get_active_controller_enum()
        """
        return self._active_controller_selection

    def get_controller(self, controller_selection: Enum | int) -> BaseController:
        """Get a controller object.

        This is useful to call custom methods on a controller which are not part of the BaseController interface.
        For example, many controllers may require long-term goals (setpoints). These types
        of functions are not part of the BaseController interface, and must be called on
        the controller object directly.

        Args:
            controller_selection: Selection key for the controller to get.

        Returns:
            The controller instance.

        Raises:
            LookupError: If the selected controller is not part of the available options.

        Example:

        .. code-block:: python

            >>> controller = selectable_controller.get_controller(controller_selection)
        """
        if controller_selection not in self._controller_options:
            raise LookupError("The selected controller is not a part of the available options.")
        return self._controller_options[controller_selection]


class CombinedController(BaseController):
    """Controller class which runs multiple controllers in parallel.

    This controller runs each controller in parallel, and returns the desired state of the robot
    as a combination of the desired states of the individual controllers.

    Args:
        controllers: Controllers to run in parallel.

    Raises:
        ValueError: If fewer than two controllers are provided.

    Example:

    .. code-block:: python

        >>> combined_controller = CombinedController(controllers)
    """

    def __init__(self, controllers: list[BaseController]) -> None:
        if len(controllers) < 2:
            raise ValueError("CombinedController must have at least two controllers.")
        self._robot_spec: RobotSpec = controllers[0].robot_spec
        if not isinstance(self._robot_spec, RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        if any(c.robot_spec != self.robot_spec for c in controllers):
            raise ValueError("All controllers must have equal RobotSpecs.")
        self._controllers = list(controllers)

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> from unittest.mock import Mock
                >>> from isaacsim.robot_motion.experimental import motion_generation as mg

                >>> spec = mg.RobotSpec(joint_space=["elbow"])
                >>> child = Mock(spec=mg.BaseController, robot_spec=spec)
                >>> controller = mg.CombinedController([child, child])
                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Reset all contained controllers.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controllers.

        Returns:
            True if all resets succeed, False otherwise.

        Example:

        .. code-block:: python

            >>> ok = combined_controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if not ok:
            ...     raise RuntimeError("Parallel reset failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        for controller in self._controllers:
            if not controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs):
                return False
        return True

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Run all controllers and combine their outputs.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controllers.

        Returns:
            Combined robot state, or None if any controller fails to produce an output
            that can be combined (for example, multiple controllers writing to the same part
            of the state, or a controller failing to produce a valid output).

        Example:

        .. code-block:: python

            >>> desired = combined_controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if desired is None:
            ...     print("Parallel controller failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        out_state = RobotState(robot_spec=self.robot_spec)
        for controller_index, controller in enumerate(self._controllers):
            out_state = combine_robot_states(
                out_state,
                controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs),
            )
            if out_state is None:
                carb.log_warn(
                    f"CombinedController: failed to combine output from controller at index {controller_index} "
                    "(child returned None or state conflict).",
                )
                return None
        return out_state


class ChainedController(BaseController):
    """Controller class which runs multiple controllers in a chained-sequence.

    This controller runs each controller in sequence, chaining the desired state of the previous controller
    as the setpoint to the next controller. The output of the final controller is returned.

    Args:
        controllers: Controllers to run in sequence.

    Raises:
        ValueError: If fewer than two controllers are provided.

    Example:

    .. code-block:: python

        >>> chained_controller = ChainedController(controllers)
    """

    def __init__(self, controllers: list[BaseController]) -> None:
        if len(controllers) < 2:
            raise ValueError("ChainedController must have at least two controllers.")
        self._robot_spec: RobotSpec = controllers[0].robot_spec
        if not isinstance(self._robot_spec, RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        if any(c.robot_spec != self.robot_spec for c in controllers):
            raise ValueError("All controllers must have equal RobotSpecs.")
        self._controllers = list(controllers)

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface.

        Returns:
            The spec supplied when constructing this controller.

        Example:

            .. code-block:: python

                >>> from unittest.mock import Mock
                >>> from isaacsim.robot_motion.experimental import motion_generation as mg

                >>> spec = mg.RobotSpec(joint_space=["elbow"])
                >>> child = Mock(spec=mg.BaseController, robot_spec=spec)
                >>> controller = mg.ChainedController([child, child])
                >>> controller.robot_spec is spec
                True
        """
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Reset all contained controllers.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controllers.

        Returns:
            True if all resets succeed, False otherwise.

        Example:

        .. code-block:: python

            >>> ok = chained_controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if not ok:
            ...     raise RuntimeError("Chained reset failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        for controller in self._controllers:
            if not controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs):
                return False
        return True

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Run controllers sequentially, passing outputs as setpoints.

        Args:
            estimated_state: Optional estimated state of the robot.
            setpoint_state: Initial setpoint state for the sequence.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controllers.

        Returns:
            Robot state produced by the final controller, or None if any controller fails.

        Example:

        .. code-block:: python

            >>> desired = chained_controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if desired is None:
            ...     print("Chained controller failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        for controller in self._controllers:
            # Every controller gets access to the estimated state, time and kwargs.
            # The output of one controller is treated as the setpoint to the next controller.
            setpoint_state = controller.forward(
                estimated_state=estimated_state, setpoint_state=setpoint_state, t=t, **kwargs
            )
            if setpoint_state is None:
                return None
        return setpoint_state
