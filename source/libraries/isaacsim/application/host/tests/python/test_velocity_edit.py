# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Editing engine data the timed read leaves out: a rigid body's velocity, through the shipped JS client."""

from __future__ import annotations

import os
import shutil
import subprocess
import time
from collections.abc import Callable
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401 - register physics schemas before the stage populates
import numpy as np
import pytest
from isaacsim.application.client import renderer_directory
from isaacsim.application.host.impl.service import AppHost
from isaacsim.application.host.impl.world import NativeParticipant, World
from isaacsim.simulation import RationalRate
from isaacsim.viewports.authoring import AuthoringSession
from test_worldstate_served import set_run_state

RESOURCE_ROOT = Path(os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", Path(__file__).resolve().parents[2]))
SCENE = RESOURCE_ROOT / "resources/tests/falling_cube.usda"

SCRIPT = """
import assert from 'node:assert/strict';
const api = await import(process.env.OV_SIM_CLIENT_MODULE);
api.configure(process.env.OV_SIM_HOST_URL, process.env.OV_SIM_HOST_TOKEN);
await api.connect();
const velocity = (prim) => prim.attributes.find((row) => row.name === 'physics:velocity');
const row = velocity(await api.properties.inspect(['/World/Cube']));
assert.deepEqual([row.readable, row.writable, row.omitted, row.value, row.kind], [true, true, true, null, 'packed_float3']);
await api.writeProperties(['/World/Cube'], 'physics:velocity', { kind: 'set_component', component: 0, value: 9 });
await api.writeProperties(['/World/Twin'], 'physics:velocity', { kind: 'set', value: [4, 5, 6] });
await api.writeProperties(['/World/Cube', '/World/Twin'], 'physics:velocity', { kind: 'set_component', component: 1, value: 7 });
const mixed = velocity(await api.properties.inspect(['/World/Cube', '/World/Other']));
assert.deepEqual([mixed.compatible, mixed.writable], [false, false]);
assert.equal((await api.properties.inspect(['/World/Cube', '/World/Missing'])).valid, false);
await assert.rejects(api.writeProperties(['/World/Cube', '/World/Other'], 'physics:velocity', { kind: 'set', value: [1, 1, 1] }));
"""


def body_scene(tmp_path: Path) -> Path:
    """Write the falling cube with a seeded velocity, a twin body, and a prim storing the name with another type."""
    text = SCENE.read_text()
    cube = text[text.index('    def Cube "Cube"') :]
    cube = cube[: cube.index("\n    }\n") + 7]
    seeded = cube.replace("double size = 1\n", "double size = 1\n        vector3f physics:velocity = (1, 2, 3)\n")
    twin = seeded.replace('def Cube "Cube"', 'def Cube "Twin"').replace("(0, 0, 3)", "(3, 0, 3)")
    other = '    def Xform "Other"\n    {\n        custom double3 physics:velocity = (1, 2, 3)\n    }\n'
    scene = tmp_path / "bodies.usda"
    scene.write_text(text.replace(cube, seeded + twin + other))
    return scene


@pytest.mark.parametrize("mode", ["stopped", "paused"])
def test_an_omitted_velocity_takes_typed_edits_from_the_client(tmp_path: Path, mode: str) -> None:
    """The pane's read leaves the velocity out, yet a lane edit publishes, keeping the stored input's other lanes.

    The metadata's packed kind types the edit. A whole-value edit publishes, a multi-selection edits both bodies, a
    selection with a missing prim is invalid, and one with a target storing another type is not writable.
    """
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node is required for the browser client integration test")
    from isaacsim.physics.manager import make_physics

    scene = body_scene(tmp_path)
    authoring = AuthoringSession(str(scene))

    def open_world(scene: str, wake: Callable[[], None]) -> World:
        world = World.open(
            authoring.compose(Path(scene).read_text()),
            scene=scene,
            rate=RationalRate(60),
            on_capture_submit=wake,
            participants=lambda: [NativeParticipant("physics", make_physics(), 70, simulation=True)],
        )
        world.authoring = authoring
        world.authoring_revision = authoring.revision
        return world

    with AppHost(open_world=open_world, scene=str(scene)) as host:
        if mode == "paused":
            set_run_state(host, "playing")
            deadline = time.monotonic() + 10
            while host.simulation.progress.sim_time_ns < 200_000_000 and time.monotonic() < deadline:
                time.sleep(0.01)
            set_run_state(host, "paused")
            with host.simulation.data_access() as world:
                live = np.asarray(world.local_context.read(["/World/Cube"], "physics:velocity").numpy())
            # The run moved the engine's velocity away from the stored one.
            assert not np.allclose(live, [[1, 2, 3]]), live
        completed = subprocess.run(
            [node, "--input-type=module", "-e", SCRIPT],
            capture_output=True,
            text=True,
            timeout=60,
            env={
                **os.environ,
                "OV_SIM_CLIENT_MODULE": (renderer_directory() / "api.js").as_uri(),
                "OV_SIM_HOST_URL": host.url,
                "OV_SIM_HOST_TOKEN": host.token,
            },
        )
        assert completed.returncode == 0, completed.stdout + completed.stderr
        with host.simulation.data_access() as world:
            stored = world.published.read(["/World/Cube", "/World/Twin"], "physics:velocity")
    np.testing.assert_allclose(np.asarray(stored.numpy()), [[9, 7, 3], [4, 7, 6]])
