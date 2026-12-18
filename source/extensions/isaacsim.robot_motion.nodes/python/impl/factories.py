# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Construct controllers through explicitly registered Python factories."""

from __future__ import annotations

from collections.abc import Callable

from isaacsim.robot_motion.experimental.motion_generation import BaseController, CombinedController, RobotSpec

_FACTORIES: dict[str, Callable[..., BaseController]] = {}
_BUILTINS = {
    "differential_drive": "DifferentialDriveController",
    "holonomic": "HolonomicController",
    "ackermann": "AckermannController",
}
_STRUCTURES = {"combined": CombinedController}


def register_controller_factory(name: str, factory: Callable[..., BaseController]) -> None:
    """Register a trusted constructor receiving robot_spec and keyword parameters.

    Factories may capture world bindings, models, solver objects, or other dependencies
    that cannot be represented as graph pins or JSON. Registration does not run code
    loaded from a graph. Keep the factory registered while its graphs are in use.

    Args:
        name: Unique factory name, excluding built-in names.
        factory: Callable returning a fresh controller for each construction.

    Raises:
        ValueError: If the name is empty, already registered, or the factory is not callable.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_motion.controllers import AckermannController
        >>> from isaacsim.robot_motion.nodes import register_controller_factory, unregister_controller_factory

        >>> register_controller_factory("example_ackermann", AckermannController)
        >>> # While registered, set the Create Controller node's Factory to "example_ackermann".
        >>> unregister_controller_factory("example_ackermann")
    """
    if not name or name in _FACTORIES or name in _BUILTINS or name in _STRUCTURES or not callable(factory):
        raise ValueError("Factory name must be unique and nonempty, and factory must be callable.")
    _FACTORIES[name] = factory


def unregister_controller_factory(name: str) -> None:
    """Remove a custom factory without affecting already constructed controllers.

    Args:
        name: Custom factory name to remove.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_motion.controllers import AckermannController
        >>> from isaacsim.robot_motion.nodes import register_controller_factory, unregister_controller_factory

        >>> register_controller_factory("example_ackermann", AckermannController)
        >>> unregister_controller_factory("example_ackermann")
    """
    _FACTORIES.pop(name, None)


def construct_controller(name: str, spec: RobotSpec, parameters: dict) -> BaseController:
    """Create a controller with the shared robot interface.

    Args:
        name: Built-in or registered factory name.
        spec: Shared robot interface.
        parameters: Construction keyword parameters, excluding robot_spec. The combined
            factory accepts a controllers list of child factory/parameters objects.

    Returns:
        Newly constructed compatible controller.
    """
    if not isinstance(parameters, dict):
        raise ValueError("Controller parameters must be a JSON object.")
    if "robot_spec" in parameters:
        raise ValueError("Supply robot_spec through the dedicated RobotSpec input.")
    if name in _STRUCTURES:
        if set(parameters) != {"controllers"} or not isinstance(parameters["controllers"], list):
            raise ValueError("Combined controller parameters must contain only a controllers list.")
        children = []
        for recipe in parameters["controllers"]:
            if (
                not isinstance(recipe, dict)
                or not {"factory"}.issubset(recipe)
                or not set(recipe).issubset({"factory", "parameters"})
                or not isinstance(recipe["factory"], str)
                or not recipe["factory"]
            ):
                raise ValueError("Each child must specify a factory name and optional parameters object.")
            children.append(construct_controller(recipe["factory"], spec, recipe.get("parameters", {})))
        controller = _STRUCTURES[name](children)
    else:
        factory = _FACTORIES.get(name)
        if name in _BUILTINS:
            from isaacsim.robot_motion import controllers

            factory = getattr(controllers, _BUILTINS[name])
        if factory is None:
            raise ValueError(f"Unknown controller factory {name!r}.")
        controller = factory(robot_spec=spec, **parameters)
    if not isinstance(controller, BaseController) or controller.robot_spec != spec:
        raise ValueError("Factory must return a BaseController with the supplied RobotSpec.")
    return controller
