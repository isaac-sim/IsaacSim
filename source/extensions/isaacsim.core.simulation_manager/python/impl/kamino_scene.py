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

"""USD scene configuration for Newton's Kamino solver."""

from __future__ import annotations

import math

from pxr import Usd

from .newton_solver import switch_newton_solver
from .physics_scene import PhysicsScene


class NewtonKaminoScene(PhysicsScene):
    """Configure Kamino's PADMM or SCC dynamics and constraint stabilization on a physics scene.

    Args:
        prim: USD physics scene prim or path. A missing scene is created.

    Raises:
        ValueError: The existing prim is not a physics scene.

    Example:

        .. code-block:: python

            scene = NewtonKaminoScene("/World/PhysicsScene")
            scene.set_max_solver_iterations(100)
    """

    def __init__(self, prim: str | Usd.Prim) -> None:
        super().__init__(prim)
        switch_newton_solver("kamino", self._prim)

    def get_newton_solver_type(self) -> str:
        """Return the Newton solver identifier.

        Returns:
            The identifier ``kamino``.

        Example:

            .. code-block:: python

                solver_type = scene.get_newton_solver_type()
        """
        return "kamino"

    def get_dynamics_solver(self) -> str:
        """Return the authored Kamino dynamics solver or its schema default.

        Returns:
            The dynamics solver identifier, ``padmm`` or ``scc``.

        Example:

            .. code-block:: python

                dynamics_solver = scene.get_dynamics_solver()
                print(dynamics_solver)
        """
        return self._prim.GetAttribute("newton:kamino:dynamicsSolver").Get()

    def set_dynamics_solver(self, solver: str) -> None:
        """Select PADMM or SCC and reconcile the SCC tuning schema.

        Args:
            solver: Dynamics solver identifier, ``padmm`` or ``scc``.

        Raises:
            ValueError: The identifier is not allowed by the Kamino schema.

        Example:

            .. code-block:: python

                scene.set_dynamics_solver("scc")
        """
        if not isinstance(solver, str) or not switch_newton_solver("kamino", self._prim, dynamics_solver=solver):
            raise ValueError(f"Unsupported Kamino dynamics solver: {solver}. Choose 'padmm' or 'scc'.")

    def get_padmm_tolerances(self) -> tuple[float, float, float]:
        """Return the primal, dual, and complementarity tolerances.

        Returns:
            PADMM tolerances in primal, dual, complementarity order.

        Example:

            .. code-block:: python

                primal, dual, complementarity = scene.get_padmm_tolerances()
        """
        return tuple(
            self._prim.GetAttribute(f"newton:kamino:padmm:{name}Tolerance").Get()
            for name in ("primal", "dual", "complementarity")
        )

    def set_padmm_tolerances(self, primal: float, dual: float, complementarity: float) -> None:
        """Set positive, finite primal, dual, and complementarity tolerances.

        Args:
            primal: Primal convergence tolerance.
            dual: Dual convergence tolerance.
            complementarity: Complementarity convergence tolerance.

        Raises:
            ValueError: A tolerance is nonpositive or nonfinite.

        Example:

            .. code-block:: python

                scene.set_padmm_tolerances(1e-6, 1e-6, 1e-6)
        """
        values = (primal, dual, complementarity)
        if any(not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError("PADMM tolerances must be positive and finite")
        for name, value in zip(("primal", "dual", "complementarity"), values):
            self._prim.GetAttribute(f"newton:kamino:padmm:{name}Tolerance").Set(float(value))

    def get_constraint_stabilization(self) -> tuple[float, float, float]:
        """Return the bilateral, joint-limit, and contact stabilization coefficients.

        Returns:
            Stabilization coefficients in alpha, beta, gamma order.

        Example:

            .. code-block:: python

                alpha, beta, gamma = scene.get_constraint_stabilization()
        """
        return tuple(
            self._prim.GetAttribute(f"newton:kamino:constraints:{name}").Get() for name in ("alpha", "beta", "gamma")
        )

    def set_constraint_stabilization(self, alpha: float, beta: float, gamma: float) -> None:
        """Set stabilization coefficients in the interval [0, 1].

        Args:
            alpha: Bilateral constraint stabilization.
            beta: Joint-limit constraint stabilization.
            gamma: Contact constraint stabilization.

        Raises:
            ValueError: A coefficient is nonfinite or outside [0, 1].

        Example:

            .. code-block:: python

                scene.set_constraint_stabilization(0.1, 0.1, 0.1)
        """
        values = (alpha, beta, gamma)
        if any(not math.isfinite(value) or not 0 <= value <= 1 for value in values):
            raise ValueError("Constraint stabilization coefficients must be finite and in [0, 1]")
        for name, value in zip(("alpha", "beta", "gamma"), values):
            self._prim.GetAttribute(f"newton:kamino:constraints:{name}").Set(float(value))

    def get_warmstarting(self) -> str:
        """Return the PADMM warmstarting mode.

        Returns:
            The authored mode or the schema default.

        Example:

            .. code-block:: python

                mode = scene.get_warmstarting()
        """
        return self._prim.GetAttribute("newton:kamino:padmm:warmstarting").Get()

    def set_warmstarting(self, mode: str) -> None:
        """Set the PADMM warmstarting mode to none, internal, or containers.

        Args:
            mode: Warmstarting mode allowed by the Kamino schema.

        Raises:
            ValueError: The mode is not an allowed token.

        Example:

            .. code-block:: python

                scene.set_warmstarting("internal")
        """
        attr = self._prim.GetAttribute("newton:kamino:padmm:warmstarting")
        if mode not in attr.GetMetadata("allowedTokens"):
            raise ValueError(f"Unsupported PADMM warmstarting mode: {mode}")
        attr.Set(mode)

    def get_joint_correction(self) -> str:
        """Return the rotational coordinate correction mode.

        Returns:
            The authored mode or the schema default.

        Example:

            .. code-block:: python

                mode = scene.get_joint_correction()
        """
        return self._prim.GetAttribute("newton:kamino:jointCorrection").Get()

    def set_joint_correction(self, mode: str) -> None:
        """Set the rotational coordinate correction mode using the schema's allowed tokens.

        Args:
            mode: Rotational correction mode allowed by the Kamino schema.

        Raises:
            ValueError: The mode is not an allowed token.

        Example:

            .. code-block:: python

                scene.set_joint_correction(scene.get_joint_correction())
        """
        attr = self._prim.GetAttribute("newton:kamino:jointCorrection")
        if mode not in attr.GetMetadata("allowedTokens"):
            raise ValueError(f"Unsupported joint correction mode: {mode}")
        attr.Set(mode)

    def get_enabled_acceleration(self) -> bool:
        """Return whether PADMM uses Nesterov acceleration.

        Returns:
            Whether acceleration is enabled.

        Example:

            .. code-block:: python

                enabled = scene.get_enabled_acceleration()
        """
        return self._prim.GetAttribute("newton:kamino:padmm:useAcceleration").Get()

    def set_enabled_acceleration(self, enabled: bool) -> None:
        """Enable or disable PADMM Nesterov acceleration.

        Args:
            enabled: Whether to enable acceleration.

        Example:

            .. code-block:: python

                scene.set_enabled_acceleration(True)
        """
        self._prim.GetAttribute("newton:kamino:padmm:useAcceleration").Set(bool(enabled))

    def get_enabled_preconditioning(self) -> bool:
        """Return whether constrained dynamics uses preconditioning.

        Returns:
            Whether preconditioning is enabled.

        Example:

            .. code-block:: python

                enabled = scene.get_enabled_preconditioning()
        """
        return self._prim.GetAttribute("newton:kamino:constraints:usePreconditioning").Get()

    def set_enabled_preconditioning(self, enabled: bool) -> None:
        """Enable or disable constrained dynamics preconditioning.

        Args:
            enabled: Whether to enable preconditioning.

        Example:

            .. code-block:: python

                scene.set_enabled_preconditioning(True)
        """
        self._prim.GetAttribute("newton:kamino:constraints:usePreconditioning").Set(bool(enabled))
