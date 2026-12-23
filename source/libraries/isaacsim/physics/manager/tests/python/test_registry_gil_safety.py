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

"""Verify that Python callbacks held by the simulation registry are released only with the GIL.

Each scenario runs in a subprocess because a regression crashes the interpreter.
"""

from __future__ import annotations

import os
import subprocess
import sys
import textwrap

import pytest

_EXIT_SCRIPT = textwrap.dedent("""
    import isaacsim.physics.registration as registration
    from isaacsim.physics.registration import SimulationBackend

    simulation = SimulationBackend()
    {assignment}
    registration.register_simulation(simulation, "RegisteredAtExit")
    del simulation
    print("done", flush=True)
    """)

# Unregistering from inside the backend's unsubscribe callback leaves the manager's snapshot, taken after
# Subscription.unsubscribe released the GIL, holding the last reference to the capability callback. The snapshot is
# then destroyed without the GIL; the callback's __del__ must still run, under the GIL.
_SNAPSHOT_LAST_REFERENCE_SCRIPT = textwrap.dedent("""
    import isaacsim.physics.manager as physics_manager
    import isaacsim.physics.registration as registration
    from isaacsim.physics.registration import SimulationBackend

    finalized = []


    class Capability:
        def __call__(self, schema_names):
            return True, [True] * len(schema_names)

        def __del__(self):
            finalized.append(True)


    state = {}


    def unsubscribe(subscription_id):
        registration.unregister_simulation(state["id"])


    simulation = SimulationBackend()
    simulation.simulation_functions.is_capable_of_simulating = Capability()
    simulation.simulation_functions.subscribe_physics_on_step_events = lambda pre_step, order, on_update: 1
    simulation.simulation_functions.unsubscribe_physics_on_step_events = unsubscribe
    state["id"] = registration.register_simulation(simulation, "LastReferenceInSnapshot")
    del simulation
    subscription = physics_manager.subscribe_physics_on_step_events(True, 0, lambda elapsed, ctx: None)
    assert finalized == []
    subscription.unsubscribe()
    assert finalized == [True], finalized
    print("done", flush=True)
    """)


def _run(script: str) -> subprocess.CompletedProcess:
    """Run ``script`` in a fresh interpreter that sees this process's import path.

    Args:
        script: Python source to execute.

    Returns:
        The completed process.

    """
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    return subprocess.run(
        [sys.executable, "-c", script], capture_output=True, text=True, env=env, timeout=120, check=False
    )


@pytest.mark.parametrize(
    "assignment",
    [
        pytest.param(
            "simulation.simulation_functions.is_capable_of_simulating = lambda names: (True, [True] * len(names))",
            id="gil_safe_property",
        ),
        pytest.param("simulation.simulation_functions.get_simulation_step_count = lambda: 0", id="def_rw_function"),
    ],
)
def test_exit_with_registered_python_callback_succeeds(assignment: str) -> None:
    """Verify that the interpreter exits with status 0 while a Python callback is still registered.

    Args:
        assignment: Statement that stores a Python callback on the simulation before it is registered.

    """
    completed = _run(_EXIT_SCRIPT.format(assignment=assignment))
    assert "done" in completed.stdout, completed.stderr
    assert completed.returncode == 0, completed.stderr


def test_snapshot_releases_last_callback_reference_with_gil() -> None:
    """Verify that a Python callback whose last reference is a GIL-free snapshot is finalized safely."""
    completed = _run(_SNAPSHOT_LAST_REFERENCE_SCRIPT)
    assert "done" in completed.stdout, completed.stderr
    assert completed.returncode == 0, completed.stderr


@pytest.mark.parametrize("event", ["PHYSICS_INITIALIZED", "PHYSICS_INVALIDATED"])
def test_exit_with_registered_lifecycle_callback_succeeds(event: str) -> None:
    """Verify that the interpreter exits with status 0 while the static manager holds a lifecycle callback.

    The manager is destroyed after the interpreter has finalized, so it must release the callback
    without the GIL.

    Args:
        event: Name of the lifecycle event the callback is registered for.

    """
    completed = _run(textwrap.dedent(f"""
        from isaacsim.physics.manager import PhysicsEvent, PhysicsManager

        PhysicsManager.get_instance().register_callback(lambda payload: None, PhysicsEvent.{event})
        print("done", flush=True)
        """))
    assert "done" in completed.stdout, completed.stderr
    assert completed.returncode == 0, completed.stderr
