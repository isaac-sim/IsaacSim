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

"""Kit application, stage, and physics services used by SysID."""

from __future__ import annotations

import importlib.util
from collections.abc import Callable
from typing import Any

from ..contracts.log import set_log_functions
from ..contracts.scheduling import set_default_yield


async def _update_kit_app() -> None:
    """Advance the Kit application by one update."""
    from isaacsim.core.experimental.utils import app as app_utils

    await app_utils.update_app_async()


def _carb_log_info(message: str) -> None:
    """Log an info message through carb."""
    import carb

    carb.log_info(message)


def _carb_log_warn(message: str) -> None:
    """Log a warning message through carb."""
    import carb

    carb.log_warn(message)


def install_kit_hooks() -> bool:
    """Route SysID yielding and diagnostic logging to Kit when running inside it.

    Long-running loops then yield by advancing the Kit application, and host-independent
    code logs to Carbonite. Outside Kit the asyncio and ``logging`` defaults stay in place.

    Returns:
        Whether the Kit hooks were installed.
    """
    if importlib.util.find_spec("carb") is None:
        return False
    set_default_yield(_update_kit_app)
    set_log_functions(info=_carb_log_info, warn=_carb_log_warn)
    return True


install_kit_hooks()


def ensure_required_runtime_extensions(simulation: Any) -> list[str]:
    """Enable optional Kit extensions required by a simulation selection.

    Isaac-hosted Newton must be registered before preflight can validate or
    switch to it. The direct Newton bridges use the bundled Newton packages
    and do not require the Isaac-hosted physics extensions.

    Args:
        simulation: Simulation run-spec section to resolve.

    Returns:
        Extension identifiers enabled by this call. Already-enabled extensions
        are not included.

    Raises:
        RuntimeError: If a required optional extension cannot be enabled.
    """
    from ..contracts.actuator_compatibility import PHYSICS_BACKEND_NEWTON, resolve_simulation_compatibility

    compatibility = resolve_simulation_compatibility(simulation)
    engine = str(getattr(simulation, "engine", "") or "").strip().lower()
    required = []
    if engine == "isaac_sim" and compatibility.physics_backend == PHYSICS_BACKEND_NEWTON:
        required.extend(("isaacsim.physics.newton", "isaacsim.physics.newton.tensors"))

    if not required:
        return []

    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    enabled: list[str] = []
    for extension_id in required:
        if manager.is_extension_enabled(extension_id):
            continue
        result = manager.set_extension_enabled_immediate(extension_id, True)
        if result is False or not manager.is_extension_enabled(extension_id):
            raise RuntimeError(
                f"Required extension '{extension_id}' could not be enabled for the selected simulation backend."
            )
        enabled.append(extension_id)
    return enabled


async def ensure_required_runtime_extensions_async(simulation: Any) -> list[str]:
    """Enable optional simulation extensions and wait for their registration.

    Args:
        simulation: Simulation run-spec section to resolve.

    Returns:
        Extension identifiers enabled by this call.
    """
    enabled = ensure_required_runtime_extensions(simulation)
    if not enabled:
        return []
    import omni.kit.app

    await omni.kit.app.get_app().next_update_async()
    return enabled


def get_current_stage() -> Any | None:
    """Return the active Kit stage without importing Kit at module load time.

    Returns:
        Active USD stage from the Core Experimental facade.
    """
    from isaacsim.core.experimental.utils import stage as stage_utils

    return stage_utils.get_current_stage()


async def open_stage_async(path: str) -> Any:
    """Open a USD stage through the Core Experimental stage facade.

    Args:
        path: USD stage path or URL.

    Returns:
        Newly opened USD stage.
    """
    from isaacsim.core.experimental.utils import stage as stage_utils

    success, stage = await stage_utils.open_stage_async(path)
    if not success or stage is None:
        raise RuntimeError(f"Failed to open USD stage: {path}")
    return stage


def setup_simulation(*, dt: float | None = None, device: str | None = None) -> None:
    """Configure and initialize physics through ``SimulationManager``.

    Args:
        dt: Optional physics timestep in seconds.
        device: Optional physics device identifier.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    kwargs: dict[str, Any] = {}
    if dt is not None:
        kwargs["dt"] = float(dt)
    if device is not None:
        kwargs["device"] = device
    SimulationManager.setup_simulation(**kwargs)


def initialize_physics() -> None:
    """Initialize physics through ``SimulationManager``."""
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.initialize_physics()


def get_physics_dt() -> float:
    """Return the active physics step through ``SimulationManager``.

    Returns:
        Physics timestep in seconds.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    physics_scenes = SimulationManager.get_physics_scenes()
    if physics_scenes:
        return float(physics_scenes[0].get_dt())
    # Preserve the historical behavior before SimulationManager has populated
    # its scene registry. The compatibility fallback can create the default
    # scene; normal initialized rollouts use PhysicsScene.get_dt() above.
    return float(SimulationManager.get_physics_dt())


def get_physics_sim_view_warp() -> Any:
    """Return the Warp physics view required by Fabric clone binding.

    ``SimulationManager`` does not expose this clone-specific view publicly, so
    the private access is isolated here until a supported API is available.

    Returns:
        Warp physics simulation view.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    return SimulationManager._physics_sim_view__warp


def step_simulation(*, steps: int = 1, update_fabric: bool = True) -> None:
    """Advance physics through ``SimulationManager``.

    Args:
        steps: Number of physics steps to execute.
        update_fabric: Whether to synchronize Fabric after stepping.
    """
    step_count = int(steps)
    if step_count < 0:
        raise ValueError("steps must be non-negative.")
    if step_count == 0:
        return
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.step(steps=step_count, update_fabric=bool(update_fabric))


def flush_physics_changes() -> None:
    """Flush pending physics changes through the Kit simulation interface."""
    import omni.physics.core

    omni.physics.core.get_physics_simulation_interface().flush_changes()


def enable_fabric(enabled: bool) -> None:
    """Enable or disable Fabric through ``SimulationManager``.

    Args:
        enabled: Whether Fabric updates are enabled.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.enable_fabric(bool(enabled))


def register_physics_post_step_callback(callback: Callable[..., Any]) -> int:
    """Register a post-physics-step callback without leaking event enums.

    Args:
        callback: Callback invoked after each physics step.

    Returns:
        Callback registration identifier.
    """
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    return SimulationManager.register_callback(callback, SimulationEvent.PHYSICS_POST_STEP)


def deregister_physics_callback(callback_id: int) -> bool:
    """Remove a callback previously registered through ``SimulationManager``.

    Args:
        callback_id: Identifier returned when the callback was registered.

    Returns:
        Whether the callback was removed.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    return bool(SimulationManager.deregister_callback(callback_id))
