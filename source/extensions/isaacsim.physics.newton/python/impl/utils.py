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

"""Resolve Newton solvers, configuration types, scene wrappers, and stage adapters."""

from isaacsim.core.simulation_manager.impl.newton_solver import (
    newton_solver_to_api_schema,
)
from isaacsim.core.simulation_manager.impl.newton_solver import switch_newton_solver as switch_newton_solver


# This is only called from simulation manager.
# However, I still want to leave it here, so that all solver related dictionaries to be at the same place
def get_newton_solver_to_physics_scene_object() -> dict:
    """Resolve physics-scene wrapper classes without eagerly importing them.

    Returns:
        Mapping from Newton solver identifiers to their scene wrapper classes.
    """
    # import inside to lazy import
    from isaacsim.core.simulation_manager import (
        NewtonKaminoScene,
        NewtonMjcScene,
        NewtonMPMScene,
        NewtonVbdScene,
        NewtonXpbdScene,
    )

    newton_solver_to_physics_scene_object = {
        "mujoco": NewtonMjcScene,
        "xpbd": NewtonXpbdScene,
        "vbd": NewtonVbdScene,
        "kamino": NewtonKaminoScene,
        "mpm": NewtonMPMScene,
    }
    return newton_solver_to_physics_scene_object


from .solver_config import (
    KaminoSolverConfig,
    MPMSolverConfig,
    MuJoCoSolverConfig,
)
from .solver_config import NewtonSolverConfig as NewtonSolverConfig
from .solver_config import (
    VBDSolverConfig,
    XPBDSolverConfig,
)

newton_solver_to_solver_config = {
    "mujoco": MuJoCoSolverConfig,
    "xpbd": XPBDSolverConfig,
    "vbd": VBDSolverConfig,
    "kamino": KaminoSolverConfig,
    "mpm": MPMSolverConfig,
}

from newton.solvers import SolverImplicitMPM, SolverKamino, SolverMuJoCo, SolverVBD, SolverXPBD

newton_solver_to_solver_object = {
    "mujoco": SolverMuJoCo,
    "xpbd": SolverXPBD,
    "vbd": SolverVBD,
    "kamino": SolverKamino,
    "mpm": SolverImplicitMPM,
}

from .solvers import (
    KaminoSolverAdapter,
    MPMSolverAdapter,
    MuJoCoSolverAdapter,
    SolverAdapter,
    VBDSolverAdapter,
    XPBDSolverAdapter,
)

newton_solver_to_solver_adapter: dict[str, type[SolverAdapter]] = {
    "mujoco": MuJoCoSolverAdapter,
    "xpbd": XPBDSolverAdapter,
    "vbd": VBDSolverAdapter,
    "kamino": KaminoSolverAdapter,
    "mpm": MPMSolverAdapter,
}


def get_solver_adapter_type(solver_type: str) -> type[SolverAdapter]:
    """Resolve a solver's stage adapter or reject an unknown solver identifier.

    Args:
        solver_type: Newton solver identifier.

    Returns:
        Adapter class registered for the solver identifier.

    Raises:
        ValueError: No adapter is registered for the solver identifier.
    """
    try:
        return newton_solver_to_solver_adapter[solver_type]
    except KeyError as error:
        raise ValueError(f"Invalid solver type: {solver_type}") from error


from .newton_config import NewtonConfig


def create_solver_adapter(config: NewtonConfig) -> SolverAdapter:
    """Create the stage integration adapter for a selected Newton solver configuration.

    Args:
        config: Simulation configuration selecting the solver and requested outputs.

    Returns:
        New adapter instance for the selected solver configuration.
    """
    return get_solver_adapter_type(config.solver_cfg.solver_type)(config)


def get_newton_solver_from_api_schema(api: str) -> str | None:
    """Return the Newton solver identifier associated with an API schema.

    Args:
        api: Applied API schema name to resolve.

    Returns:
        Matching Newton solver identifier, or None when the API is not a solver scene schema.
    """
    return next((name for name, schema in newton_solver_to_api_schema.items() if schema == api), None)


from pxr import Usd


def get_newton_solver(prim: Usd.Prim) -> str:
    """Get the solver name based on the applied schema on a physics scene prim.

    Args:
        prim: USD prim to inspect.

    Returns:
        Unambiguous applied solver identifier, then an authored selector, or the MuJoCo fallback.

    Raises:
        ValueError: More than one Newton solver API is applied to the prim.
    """
    # Imported scenes need not carry the UI-only solver token. Applied schemas
    # are authoritative, including when an old UI token is still authored.
    solvers = [solver for solver, api in newton_solver_to_api_schema.items() if prim.HasAPI(api)]
    if len(solvers) == 1:
        return solvers[0]
    if len(solvers) > 1:
        raise ValueError(f"Multiple Newton solver APIs on {prim.GetPath()}: {solvers}")
    attr = prim.GetAttribute("newton:solver")
    # return the default solver, if attribute does not exist.
    # old name was mjcwarp. adding it for backward compatibility
    if not attr or not attr.Get() or attr.Get() == "mjcwarp":
        return "mujoco"
    return attr.Get()
