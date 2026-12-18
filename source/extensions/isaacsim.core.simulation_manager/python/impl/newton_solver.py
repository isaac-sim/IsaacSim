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

"""Schema-only Newton solver selection, usable without the Newton runtime."""

from pxr import Sdf, Usd

newton_solver_to_api_schema = {
    "mujoco": "MjcSceneAPI",
    "xpbd": "NewtonXpbdSceneAPI",
    "vbd": "NewtonVbdSceneAPI",
    "kamino": "NewtonKaminoSceneAPI",
    "mpm": "NewtonMPMSceneAPI",
}

# Attributes that `switch_newton_solver` authors besides the applied API list; an undo of the switch restores them.
switch_newton_solver_attributes = ("newton:solver", "newton:kamino:dynamicsSolver")


def remove_api_with_dependents(prim: Usd.Prim, api: str) -> None:
    """Remove an applied API schema together with every applied schema that includes it.

    A schema that includes ``api`` keeps it applied, so removing ``api`` alone has no effect.
    A prim without ``api`` is left unchanged.

    Args:
        prim: Prim whose API schemas are edited.
        api: API schema to remove.

    Example:

        .. code-block:: python

            remove_api_with_dependents(prim, "NewtonKaminoSceneAPI")
    """
    if not prim.HasAPI(api):
        return
    registry = Usd.SchemaRegistry()
    for applied in prim.GetAppliedSchemas():
        definition = registry.FindAppliedAPIPrimDefinition(applied)
        if applied != api and definition and api in definition.GetAppliedAPISchemas():
            prim.RemoveAPI(applied)
    prim.RemoveAPI(api)


def switch_newton_solver(newton_solver: str, prim: Usd.Prim, dynamics_solver: str | None = None) -> bool:
    """Select a Newton solver and optional Kamino dynamics without discarding tuning values.

    Args:
        newton_solver: Newton solver identifier.
        prim: Physics scene prim to configure.
        dynamics_solver: Optional Kamino method, ``padmm`` or ``scc``. Other solvers reject this option.

    Returns:
        Whether the selection succeeded. Invalid selections leave the prim unchanged.
    """
    if newton_solver not in newton_solver_to_api_schema:
        return False
    if dynamics_solver is not None:
        # SCC overrides the fallback without repeating the base allowed-token metadata.
        definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition("NewtonKaminoSceneAPI")
        allowed = definition.GetSchemaPropertySpec("newton:kamino:dynamicsSolver").GetInfo("allowedTokens")
        if newton_solver != "kamino" or dynamics_solver not in allowed:
            return False

    # Remove before testing the bases: a schema that goes away can be the only one supplying a base that stays,
    # as on an SCC-only scene switching to PADMM.
    for solver, api in newton_solver_to_api_schema.items():
        if solver != newton_solver:
            remove_api_with_dependents(prim, api)
    if dynamics_solver == "padmm" and prim.HasAPI("NewtonKaminoSccSceneAPI"):
        prim.RemoveAPI("NewtonKaminoSccSceneAPI")

    # Reconcile the token and the requested APIs even when the requested API is already present.
    if not prim.HasAPI("NewtonSceneAPI"):
        prim.ApplyAPI("NewtonSceneAPI")
    prim.CreateAttribute("newton:solver", Sdf.ValueTypeNames.Token, custom=False).Set(newton_solver)
    api = newton_solver_to_api_schema[newton_solver]
    if not prim.HasAPI(api):
        prim.ApplyAPI(api)
    if dynamics_solver is not None:
        if dynamics_solver == "scc":
            prim.ApplyAPI("NewtonKaminoSccSceneAPI")
        prim.GetAttribute("newton:kamino:dynamicsSolver").Set(dynamics_solver)
    return True
