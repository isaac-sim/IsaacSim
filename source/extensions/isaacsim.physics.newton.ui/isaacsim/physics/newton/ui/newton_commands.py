# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Commands that are related newton simulations."""

import inspect
from collections.abc import Sequence
from copy import deepcopy
from typing import Any

import omni.usd
from omni.kit.commands import Command, execute, register_all_commands_in_module
from pxr import Sdf, Usd


class CreateNewtonActuatorCommand(Command):
    """Create a configured ``NewtonActuator`` under an articulation.

    Args:
        stage: USD stage receiving the new prim.
        parent_path: Articulation root owning the actuator.
        target_path: Supported joint belonging to that articulation.
        configuration: Controller and optional component schemas with their attribute values.
        actuator_name: Prim name under the articulation's Actuators scope.
    """

    def __init__(
        self,
        stage: Usd.Stage,
        parent_path: str,
        target_path: str,
        configuration: dict,
        actuator_name: str = "newton_actuator",
    ) -> None:
        self._stage = stage
        self._parent = parent_path
        self._target = target_path
        self._name = actuator_name
        self._configuration = deepcopy(configuration)
        self._edit_target = stage.GetEditTarget()
        self._undo = None

    def do(self) -> Usd.Prim:
        """Validate before writing and roll back any incomplete creation."""
        from isaacsim.core.experimental.utils import app as app_utils
        from isaacsim.physics.newton.ui.actuator_authoring import (
            author_actuator,
            validate_configuration,
            validate_destination,
        )
        from omni.kit.usd_undo import UsdEditTargetUndo

        if not app_utils.is_stopped() or omni.usd.get_context().get_stage() != self._stage:
            raise ValueError("Stop the simulation and reopen the dialog on the current stage.")
        with Usd.EditContext(self._stage, self._edit_target):
            path = validate_destination(self._stage, self._parent, self._target, self._name)
            validate_configuration(self._configuration)
            self._undo = UsdEditTargetUndo(self._edit_target)
            # Include newly authored ancestor opinions so undo also removes new scopes/overs.
            reserve_path = next(
                (
                    p
                    for p in path.GetPrefixes()
                    if not self._edit_target.GetLayer().GetPrimAtPath(self._edit_target.MapToSpecPath(p))
                ),
                path,
            )
            self._undo.reserve(reserve_path)
            try:
                if not self._stage.GetPrimAtPath(path.GetParentPath()):
                    self._stage.DefinePrim(path.GetParentPath(), "Scope")
                return author_actuator(self._stage, path, self._target, self._configuration)
            except Exception:
                self._undo.undo()
                self._undo = None
                raise

    def undo(self) -> None:
        """Restore the original edit layer, including newly created ancestor opinions."""
        if self._undo is not None:
            self._undo.undo()
            self._undo = None


class CreateMujocoPrimCommand(Command):
    """Create a concrete MuJoCo typed prim (e.g. MjcActuator, MjcKeyframe, MjcTendon).

    Unlike applied API schemas, these MuJoCo schemas are standalone prim types and must be
    instantiated as their own prims rather than layered onto an existing prim.

    Args:
        stage: USD stage receiving the new prim.
        parent_path: Path of the prim the new prim is created under.
        type_name: Concrete MuJoCo schema type to instantiate.
        base_name: Base prim name, made unique when the path is already taken.
    """

    @classmethod
    def execute(cls, *args: Any, **kwargs: Any) -> Any:
        """Bind the constructor signature and dispatch through the command registry.

        Args:
            *args: Positional arguments forwarded to the constructor.
            **kwargs: Keyword arguments forwarded to the constructor.

        Returns:
            The result of the registered command execution.
        """
        sig = inspect.signature(cls.__init__)
        bound = sig.bind(0, *args, **kwargs)
        bound.arguments.pop("self")
        return execute(cls.__name__, **bound.kwargs)

    def __init__(self, stage: Usd.Stage, parent_path: str, type_name: str, base_name: str) -> None:
        self._parent_path = parent_path
        self._type_name = type_name
        self._base_name = base_name
        self._prim_path = ""
        self._stage = stage

    def do(self) -> Usd.Prim | None:
        """Create the typed MuJoCo prim.

        Returns:
            The created prim, or ``None`` when creation failed.
        """
        parent = Sdf.Path(self._parent_path)
        # Ensure a unique, unused path so repeated creations don't collide.
        path = omni.usd.get_stage_next_free_path(self._stage, parent.AppendChild(self._base_name).pathString, False)
        prim = self._stage.DefinePrim(path, self._type_name)
        if prim and prim.IsValid():
            self._prim_path = prim.GetPath().pathString
            return prim
        return None

    def undo(self) -> None:
        """Delete the prim the command created."""
        # Reverse the creation on the same stage the prim was authored on. Using the stage
        # directly (rather than DeletePrimsCommand) keeps undo independent of the USD context.
        if self._prim_path and self._stage:
            self._stage.RemovePrim(self._prim_path)
            self._prim_path = ""


class _SchemaEditUndo:
    """Undo for an edit of a prim's API list and of named attributes in one edit target.

    Only those opinions are captured, so edits made afterwards to other opinions of the prim
    and to its children stay in place when the edit is undone.

    Args:
        prim: Prim about to be edited.
        edit_target: Edit target that receives the edit.
        attributes: Names of the attributes the edit authors.
    """

    def __init__(self, prim: Usd.Prim, edit_target: Usd.EditTarget, attributes: Sequence[str] = ()) -> None:
        from omni.kit.usd_undo import UsdEditTargetUndo

        self._layer = edit_target.GetLayer()
        self._path = edit_target.MapToSpecPath(prim.GetPath())
        # Prim specs the edit creates, leaf first, when the prim has no opinion in the edit layer yet.
        self._created_paths = []
        path = self._path
        while path.IsPrimPath() and not self._layer.GetPrimAtPath(path):
            self._created_paths.append(path)
            path = path.GetParentPath()
        self._undo = UsdEditTargetUndo(edit_target)
        self._undo.reserve(prim.GetPath(), info="apiSchemas")
        for name in attributes:
            self._undo.reserve(prim.GetPath().AppendProperty(name))

    def undo(self) -> None:
        """Restore the captured opinions and drop the prim specs that hold nothing but the edit."""
        if not self._layer or not self._layer.GetObjectAtPath(self._path):
            # The prim's opinions were deleted after the edit, so there is nothing to restore them on.
            return
        self._undo.undo()
        for path in self._created_paths:
            spec = self._layer.GetPrimAtPath(path)
            if not spec or not spec.IsInert():
                break
            edit = Sdf.BatchNamespaceEdit()
            edit.Add(Sdf.NamespaceEdit.Remove(path))
            self._layer.Apply(edit)


class RemoveNewtonSchemaCommand(Command):
    """Remove an API and its derived providers while retaining the exact API list opinion for undo.

    Args:
        prim: Prim whose API schemas are modified.
        api: API schema to remove, including its derived providers.
    """

    def __init__(self, prim: Usd.Prim, api: str) -> None:
        self._prim = prim
        self._api = api
        self._edit_target = prim.GetStage().GetEditTarget()
        self._undo = None

    def do(self) -> None:
        """Remove providers before the requested API in the captured edit target."""
        from isaacsim.core.simulation_manager.impl.newton_solver import remove_api_with_dependents

        self._undo = None
        if not self._prim.HasAPI(self._api):
            return
        with Usd.EditContext(self._prim.GetStage(), self._edit_target):
            self._undo = _SchemaEditUndo(self._prim, self._edit_target)
            remove_api_with_dependents(self._prim, self._api)

    def undo(self) -> None:
        """Restore the API list opinion, leaving later edits to the prim and its children in place."""
        if self._undo is not None:
            self._undo.undo()


class SwitchNewtonSolverCommand(Command):
    """Switch solver APIs and the selector token without discarding scene settings.

    Args:
        prim: Physics scene to edit.
        solver: Newton solver identifier.
        dynamics_solver: Optional Kamino dynamics solver selection.
    """

    def __init__(self, prim: Usd.Prim, solver: str, dynamics_solver: str | None = None) -> None:
        self._prim = prim
        self._solver = solver
        self._dynamics_solver = dynamics_solver
        self._edit_target = prim.GetStage().GetEditTarget()
        self._undo = None

    def do(self) -> bool:
        """Capture the opinions the switch authors so undo restores them exactly.

        Returns:
            Whether the requested solver selection succeeded.
        """
        from isaacsim.core.simulation_manager.impl.newton_solver import (
            switch_newton_solver,
            switch_newton_solver_attributes,
        )

        with Usd.EditContext(self._prim.GetStage(), self._edit_target):
            self._undo = _SchemaEditUndo(self._prim, self._edit_target, switch_newton_solver_attributes)
            return switch_newton_solver(self._solver, self._prim, dynamics_solver=self._dynamics_solver)

    def undo(self) -> None:
        """Restore the solver selection and schema list, leaving later edits to the scene in place."""
        if self._undo is not None:
            self._undo.undo()


class CreateNewtonMPMDomainCommand(Command):
    """Create an MPM domain in the active stage, with undo for all authored prims.

    Args:
         path: Unused domain path with an existing parent.
         shape: Box or sphere sampling volume.
         size: Three dimensions in stage units.
         spacing: Particle spacing in stage units.
         material: Sand, snow or jelly preset.
         ground: Whether to create a static floor.
    """

    def __init__(
        self,
        path: str,
        shape: str = "box",
        size: tuple = (0.4, 0.4, 0.4),
        spacing: float = 0.01,
        material: str = "sand",
        ground: bool = True,
    ) -> None:
        self._stage = omni.usd.get_context().get_stage()
        self._path = path
        self._options = {"shape": shape, "size": size, "spacing": spacing, "material": material, "ground": ground}
        self._undo = None

    def do(self) -> Usd.Prim:
        """Author the complete region as one undoable edit.

        Returns:
            Prim representing the created MPM domain.

        Raises:
            RuntimeError: The active stage changed after the command was created.
        """
        from isaacsim.physics.newton import create_mpm_domain
        from omni.kit.usd_undo import UsdEditTargetUndo

        if omni.usd.get_context().get_stage() is not self._stage:
            raise RuntimeError("The stage changed before creating the MPM domain")
        self._undo = UsdEditTargetUndo(self._stage.GetEditTarget())
        self._undo.reserve(self._path)
        return create_mpm_domain(self._path, **self._options)

    def undo(self) -> None:
        """Restore the edited layer without deleting weaker-layer opinions."""
        if self._undo is not None:
            self._undo.undo()


register_all_commands_in_module(__name__)
