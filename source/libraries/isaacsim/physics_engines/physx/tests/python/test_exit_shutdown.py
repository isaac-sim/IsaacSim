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

"""Verify that a process exiting normally shuts OvPhysX down without an explicit ``shutdown()``.

On Linux, OvPhysX keeps a private cache under ``TMPDIR`` while its runtime is live and removes it
only when the runtime shuts down. Each child first checks that the cache exists, so a cache that is
gone after the child exits shows that the runtime was shut down.
"""

from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

# OvPhysX keeps the cache under TMPDIR, and removes it at shutdown, only on Linux.
pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="The cache signal exists only on Linux.")

# Bounds each child; a normal run takes a few seconds.
_CHILD_TIMEOUT_S = 120

# Printed by a child that saw the live runtime's cache, so the parent knows the cache existed.
_CACHE_MARKER = "OVPHYSX_CACHE_PRESENT"

_IMPORT = """
    import isaacsim.physics_engines.physx as physx
    """

# Runs a few physics steps; leaves the context and simulation open for ``stack.close()``.
_SIMULATE = """
    from contextlib import ExitStack

    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from isaacsim.simulation import FrameClock, RationalRate, make_simulation

    rate = RationalRate(60)
    config = PhysicsConfig()
    config.rate = rate
    stack = ExitStack()
    context = make_local_context()
    context.create()
    stack.callback(context.close)
    Stage(context).define_prim("/World")
    Cube.define(context, "/World/Cube", sizes=1.0)
    PhysxScene.define(context, "/World/PhysicsScene").set_enabled_gpu_dynamics(False)
    ColliderBody.apply(context, "/World/Cube")
    RigidBody.apply(context, "/World/Cube")
    context.finalize()
    simulation = make_simulation(context.stage_id)
    stack.enter_context(simulation)
    simulation.create()
    simulation.attach_participant("physics", make_physics(config), position=1)
    clock = FrameClock(rate)
    for _ in range(5):
        simulation.step(clock.next_interval_ns())
    """

_CLOSE = """
    stack.close()
    """

_REACTIVATE = """
    physx.shutdown()
    if not physx.activate():
        raise RuntimeError("Reactivation failed.")
    """

# The physics manager keeps these Python callables in static storage until the process exits.
_REGISTER_CALLBACKS = """
    from isaacsim.physics.manager import PhysicsEvent, PhysicsManager

    manager = PhysicsManager.get_instance()
    manager.register_callback(lambda payload: None, PhysicsEvent.PHYSICS_INVALIDATED)
    manager.register_callback(lambda payload: None, PhysicsEvent.PHYSICS_INITIALIZED)
    """

# Defines _check_cache() in every child script.
_PRELUDE = f"""
    import glob
    import os
    import sys


    def _check_cache():
        if not glob.glob(os.path.join(os.environ["TMPDIR"], "ovphysx-cache-*")):
            raise RuntimeError("OvPhysX did not create its cache in TMPDIR.")
        print("{_CACHE_MARKER}", flush=True)
    """

_CHECK_CACHE = """
    _check_cache()
    """

# The manager import fails after native activation succeeded; the finder checks that the runtime's cache exists then. The failed import must leave the backend unregistered, and
# the exit hook must not import the manager again.
_FAIL_MANAGER_IMPORT = """
    class _FailManagerImport:
        def find_spec(self, name, path=None, target=None):
            if name == "isaacsim.physics.manager":
                _check_cache()
                raise ImportError("Simulated physics manager import failure.")
            return None


    sys.meta_path.insert(0, _FailManagerImport())
    try:
        import isaacsim.physics_engines.physx
    except ImportError:
        pass
    else:
        raise RuntimeError("The import did not fail.")

    from isaacsim.physics.registration import get_simulation_ids, get_simulation_name

    if "physx" in {get_simulation_name(simulation_id) for simulation_id in get_simulation_ids()}:
        raise RuntimeError("The failed import left the backend registered.")
    """

# A forked child inherits the exit hook but not the engine's worker threads; it must exit without shutting down.
_FORK = """
    import time

    child = os.fork()
    if child == 0:
        sys.exit(0)
    deadline = time.monotonic() + 60.0
    while (reaped := os.waitpid(child, os.WNOHANG))[0] == 0:
        if time.monotonic() > deadline:
            os.kill(child, 9)
            raise RuntimeError("The forked child did not exit.")
        time.sleep(0.05)
    if os.waitstatus_to_exitcode(reaped[1]) != 0:
        raise RuntimeError(f"The forked child exited with {os.waitstatus_to_exitcode(reaped[1])}.")
    """

# Child scripts by scenario: snippets and the exit status the child passes to sys.exit(). Each checks that the cache
# exists while the runtime is live; none calls shutdown() last.
_SCRIPTS = {
    "import": ((_IMPORT, _CHECK_CACHE), 0),
    "closed_simulation": ((_IMPORT, _SIMULATE, _CLOSE, _CHECK_CACHE), 0),
    "open_simulation": ((_IMPORT, _SIMULATE, _CHECK_CACHE), 0),
    "reactivated": ((_IMPORT, _REACTIVATE, _CHECK_CACHE), 0),
    "reactivated_simulation": ((_IMPORT, _REACTIVATE, _SIMULATE, _CLOSE, _CHECK_CACHE), 0),
    "lifecycle_callbacks": ((_IMPORT, _REGISTER_CALLBACKS, _CHECK_CACHE), 0),
    "lifecycle_callbacks_closed_simulation": ((_IMPORT, _SIMULATE, _REGISTER_CALLBACKS, _CLOSE, _CHECK_CACHE), 0),
    "lifecycle_callbacks_open_simulation": ((_IMPORT, _SIMULATE, _REGISTER_CALLBACKS, _CHECK_CACHE), 0),
    "forked_child": ((_IMPORT, _FORK, _CHECK_CACHE), 0),
    "exit_code": ((_IMPORT, _CHECK_CACHE), 3),
    "manager_import_failure": ((_FAIL_MANAGER_IMPORT,), 0),
}


@pytest.mark.parametrize("scenario", sorted(_SCRIPTS))
def test_normal_exit_shuts_ovphysx_down(scenario: str, tmp_path: Path) -> None:
    """Leave no OvPhysX runtime cache behind after a normal exit without ``shutdown()``.

    Args:
        scenario: Key of the child script in ``_SCRIPTS``.
        tmp_path: Per-test directory used as the child's ``TMPDIR``.

    """
    snippets, exit_code = _SCRIPTS[scenario]
    script = "".join(textwrap.dedent(snippet) for snippet in (_PRELUDE, *snippets))
    if exit_code:
        script += f"sys.exit({exit_code})\n"
    child_temp = tmp_path / "tmp"
    child_temp.mkdir()
    # An empty ISAACSIM_PHYSX_CACHE_DIR keeps OvPhysX on its private cache, whose removal shows the shutdown.
    environment = dict(os.environ, TMPDIR=str(child_temp), ISAACSIM_PHYSX_CACHE_DIR="")
    result = subprocess.run(
        [sys.executable, "-c", script],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
        timeout=_CHILD_TIMEOUT_S,
    )
    output = f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    assert result.returncode == exit_code, f"Child exited with {result.returncode}.\n{output}"
    assert _CACHE_MARKER in result.stdout, f"Child did not see the OvPhysX cache.\n{output}"
    assert "Exception ignored in atexit" not in result.stderr, f"An exit handler failed.\n{output}"
    leftovers = sorted(path.name for path in child_temp.glob("ovphysx-cache-*"))
    assert not leftovers, f"OvPhysX was not shut down at exit; it left {leftovers}.\n{output}"
