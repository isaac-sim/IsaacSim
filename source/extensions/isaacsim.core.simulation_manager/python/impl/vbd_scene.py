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

"""vbd scene module."""

from __future__ import annotations

from pxr import Usd

from .newton_solver import switch_newton_solver
from .physics_scene import PhysicsScene


class NewtonVbdScene(PhysicsScene):
    """Newton VBD solver-specific wrapper for manipulating a USD Physics Scene prim.

    This class extends PhysicsScene to provide VBD solver-specific functionality including
    relaxation parameters, compliance settings, and damping configuration.

    Args:
        prim: USD Physics Scene prim path or prim instance.
            If the input is a path, a new USD Physics Scene prim is created if it does not exist.

    Raises:
        ValueError: If the input prim exists and is not a USD Physics Scene prim.
    """

    def __init__(self, prim: str | Usd.Prim) -> None:
        super().__init__(prim)
        switch_newton_solver("vbd", self._prim)

    def get_rigid_contact_history(self) -> bool:
        """Get the rigid contact history parameter.

        Returns:
            If the solver uses the contact history for warm start
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:contactHistory")
        return attr.Get() if attr else False

    def set_rigid_contact_history(self, history: bool) -> None:
        """Set the rigid contact history parameter.

        Args:
            history: If the solver uses the contact history for warm start
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:contactHistory")
        if attr:
            attr.Set(bool(history))

    def get_rigid_joint_linear_stiffness(self) -> float:
        """Get the material stiffness for non-rod structural linear joint constraints.

        Returns:
            Linear joint stiffness
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointLinearStiffness")
        return attr.Get() if attr else 1e5

    def set_rigid_joint_linear_stiffness(self, stiffness: float) -> None:
        """Set the material stiffness for non-rod structural linear joint constraints.

        Args:
            stiffness: Linear joint stiffness in range [0, inf)
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointLinearStiffness")
        if attr:
            attr.Set(float(stiffness))

    def get_rigid_joint_angular_stiffness(self) -> float:
        """Get the material stiffness for non-rod structural angular joint constraints.

        Returns:
            Angular joint stiffness
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointAngularStiffness")
        return attr.Get() if attr else 1e5

    def set_rigid_joint_angular_stiffness(self, stiffness: float) -> None:
        """Set the material stiffness for non-rod structural angular joint constraints.

        Args:
            stiffness: Angular joint stiffness in range [0, inf)
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointAngularStiffness")
        if attr:
            attr.Set(float(stiffness))

    def get_rigid_joint_linear_damping(self) -> float:
        """Get the material damping for non-rod structural linear joint constraints.

        Returns:
            Linear joint damping
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointLinearDamping")
        return attr.Get() if attr else 0.0

    def set_rigid_joint_linear_damping(self, damping: float) -> None:
        """Set the material damping for non-rod structural linear joint constraints.

        Args:
            damping: Linear joint damping in range [0, inf)
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointLinearDamping")
        if attr:
            attr.Set(float(damping))

    def get_rigid_joint_angular_damping(self) -> float:
        """Get the material damping for non-rod structural angular joint constraints.

        Returns:
            Angular joint damping
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointAngularDamping")
        return attr.Get() if attr else 0

    def set_rigid_joint_angular_damping(self, damping: float) -> None:
        """Set the material damping for non-rod structural angular joint constraints.

        Args:
            damping: Angular joint damping in range [0, inf)
        """
        attr = self._prim.GetAttribute("newton:vbd:rigid:jointAngularDamping")
        if attr:
            attr.Set(float(damping))

    def get_newton_solver_type(self) -> str:
        """Return the solver identifier.

        Returns:
            The solver identifier.
        """
        return "vbd"
