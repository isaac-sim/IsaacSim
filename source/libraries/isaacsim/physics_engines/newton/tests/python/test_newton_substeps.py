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

"""Substep state-buffer handling and CUDA graph replay of ``NewtonStage``.

Port of the Kit ``test_newton_substeps`` cases. ``simulate_asynchronously`` ping-pongs ``state_0`` and
``state_1`` across substeps. A captured CUDA graph replays the buffers that were live at capture,
and the rigid-body view reads ``state_0``. Both stay correct only when ``state_0`` names the same
buffer at the end of every frame, for every substep count and both graph modes. The captured graph
also bakes in the substep count, so a live ``num_substeps`` change must discard it.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager

import numpy as np
import pytest
import warp as wp
from _legacy_runner import gpu_only
from isaacsim.physics_engines.newton import NewtonConfig, NewtonStage
from isaacsim.physics_engines.newton.impl.solver_config import SolverConfig
from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView
from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _WarpFrontendShim
from isaacsim.physics_engines.newton.impl.tensors.rigid_body_view import NewtonRigidBodyView
from isaacsim_test import SIMULATION_STAGE_HEADER

_GRAVITY = 9.81
_DT = 1.0 / 60.0
_BODY_LABEL = "/World/Cube"
_DEVICE = "cuda:0"


@contextmanager
def _make_stage_with_falling_cube(
    substeps: int, use_cuda_graph: bool, solver_config: SolverConfig
) -> Iterator[tuple[NewtonStage, int]]:
    """Build a stage with a contact-free unit-mass cube under gravity.

    The cube and gravity are authored on an ovstage. ``NewtonStage.initialize`` imports that stage,
    which is where MuJoCo copies gravity into the solver.

    Args:
        substeps: Solver steps per physics callback.
        use_cuda_graph: Whether the physics step is captured in a CUDA graph.
        solver_config: Solver settings for this stage.

    Yields:
        Initialized stage and the falling body's model index.
    """
    from isaacsim.physics_engines.runtime import setup

    # `setup` loads the ovstage and ovphysx libraries and registers the physics USD schemas which
    # is needed when populating the stage from the scene string.
    setup()

    import ovnewton
    import ovstage

    stage = NewtonStage(
        NewtonConfig(
            num_substeps=substeps,
            use_cuda_graph=use_cuda_graph,
            solver=solver_config,
            device=_DEVICE,
        )
    )

    scene = SIMULATION_STAGE_HEADER + f"""def PhysicsScene "physicsScene" {{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = {_GRAVITY}
}}
def Xform "World" {{
    def Cube "Cube" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
    ) {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 50)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
"""

    with ovstage.Stage("newton-substeps-falling-cube") as native:
        ovstage.population.open_usd_from_string_with_desc(
            native, scene, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        assert stage.initialize(native, input_ordinal=1)
        yield stage, stage._body_index[_BODY_LABEL]


def _step(stage: NewtonStage, time: float) -> float:
    """Advance one physics frame.

    Args:
        stage: Stage to step.
        time: Simulation time at the start of the frame, in seconds.

    Returns:
        Simulation time at the end of the frame, in seconds.
    """
    stage.simulate_asynchronously(_DT, time)
    assert not stage.last_step_failed
    return time + _DT


def _warmup(stage: NewtonStage, *, expect_graph: bool) -> float:
    """Step past eager compilation and, when capture is enabled, the capture step.

    Args:
        stage: Stage to step. Its graph must be empty.
        expect_graph: Whether a graph must exist after the warmup.

    Returns:
        Simulation time at the end of the warmup, in seconds.
    """
    assert stage._graph is None, "graph was present before the capture step"

    time = 0.0
    for _ in range(3):
        time = _step(stage, time)

    if expect_graph:
        assert stage._graph is not None, "graph was not captured"
    else:
        assert stage._graph is None, "graph was captured unexpectedly"

    return time


def _vertical_speed(stage: NewtonStage, body: int) -> float:
    """Read the falling body's world-Z linear velocity.

    Gravity pulls toward negative Z, so a fall makes this value more negative.

    Args:
        stage: Stage that owns the body.
        body: Model body index.

    Returns:
        Linear velocity along world Z, in meters per second.
    """
    return float(stage.state_0.body_qd.numpy()[body][2])


@contextmanager
def _count_solver_steps(stage: NewtonStage) -> Iterator[list[float]]:
    """Count Python ``solver.step`` calls and restore the original method.

    Eager execution and graph capture call this method. ``wp.capture_launch`` does not.

    Args:
        stage: Stage whose solver is wrapped.

    Yields:
        Timesteps from each Python call, in call order, in seconds.
    """
    recorded_dts: list[float] = []
    original_step = stage._solver.step

    def counting_step(*args: object, **kwargs: object) -> None:
        """Record one solver timestep and forward the call.

        Args:
            *args: Positional arguments of ``Solver.step``. The timestep is last.
            **kwargs: Keyword arguments of ``Solver.step``.
        """
        recorded_dts.append(float(args[-1]))  # type: ignore[arg-type]
        original_step(*args, **kwargs)

    stage._solver.step = counting_step
    try:
        yield recorded_dts
    finally:
        stage._solver.step = original_step


def _check_substeps(newton_solver: SolverConfig, num_substeps: int, *, use_cuda_graph: bool) -> None:
    """Check falling-cube speed, buffer identity, and a rigid-body teleport.

    With capture enabled, the measured frames replay the graph and do not call ``solver.step``. Without
    capture, each frame calls it once per substep.

    Args:
        newton_solver: Solver configuration for this run.
        num_substeps: Solver steps per physics callback.
        use_cuda_graph: Whether the physics step is captured in a CUDA graph.
    """
    with _make_stage_with_falling_cube(num_substeps, use_cuda_graph, newton_solver) as (stage, body):
        time = _warmup(stage, expect_graph=use_cuda_graph)

        pinned_state = stage.state_0
        vz0 = _vertical_speed(stage, body)
        frames = 30
        # Replay launches the captured graph and makes no Python call. An uncaptured frame calls once per substep.
        calls_per_frame = 0 if use_cuda_graph else num_substeps

        with _count_solver_steps(stage) as substep_dts:
            for frame in range(frames):
                before = len(substep_dts)
                time = _step(stage, time)
                assert stage.state_0 is pinned_state, f"state_0 changed buffer on frame {frame + 1}"
                assert (
                    len(substep_dts) - before == calls_per_frame
                ), f"frame {frame + 1} called solver.step {len(substep_dts) - before} times"

            vz1 = _vertical_speed(stage, body)

            # A free body gains g*dt of downward speed per frame. One fewer solver step in that frame,
            # from a short substep loop or from a graph captured with that shorter loop, shows up as
            # (N-1)/N of that (0.75 at N=4).
            advanced = (vz0 - vz1) / (_GRAVITY * _DT * frames)
            assert abs(advanced - 1.0) <= 0.01, f"physics ran at {advanced:.3f}x"

            view = NewtonRigidBodyView(
                NewtonSimView(stage).create_rigid_body_view(_BODY_LABEL), _WarpFrontendShim(_DEVICE)
            )
            assert view.count == 1, f"rigid-body view did not match {_BODY_LABEL}"

            indices = wp.array([0], dtype=wp.int32, device=_DEVICE)
            target = [1.0, 2.0, 30.0, 0.0, 0.0, 0.0, 1.0]
            view.set_transforms(wp.array([target], dtype=wp.float32, device=_DEVICE), indices)
            view.set_velocities(wp.zeros((1, 6), dtype=wp.float32, device=_DEVICE), indices)

            for frame in range(4):
                before = len(substep_dts)
                time = _step(stage, time)
                assert (
                    len(substep_dts) - before == calls_per_frame
                ), f"fall frame {frame + 1} called solver.step {len(substep_dts) - before} times"
                state_z = float(stage.state_0.body_q.numpy()[body][2])
                view_z = float(view.get_transforms().numpy().reshape(-1, 7)[0][2])
                fall = 0.5 * _GRAVITY * ((frame + 1) * _DT) ** 2
                assert abs(state_z - (target[2] - fall)) <= 0.01, f"teleport lost after frame {frame + 1}"
                assert abs(view_z - state_z) <= 1e-4, "view reads a stale buffer"

            np.testing.assert_allclose(stage.state_0.body_q.numpy()[body][:2], target[:2], atol=1e-4)


@gpu_only
class TestNewtonSubsteps:
    """Check each substep count with and without a CUDA graph, and recapture after ``num_substeps`` changes.

    The graph tests skip MuJoCo CPU, which cannot capture a CUDA graph.
    """

    @pytest.mark.parametrize("num_substeps", [1, 2, 3, 4], ids=lambda n: f"{n}substeps")
    def test_substeps_without_cuda_graph_newton_gg(self, newton_solver: SolverConfig, num_substeps: int) -> None:
        """Test one substep count when the physics step is not captured.

        Each measured frame calls ``solver.step`` once per substep.

        Args:
            newton_solver: Solver configuration for this run.
            num_substeps: Solver steps per physics callback.
        """
        _check_substeps(newton_solver, num_substeps, use_cuda_graph=False)

    @pytest.mark.skip_newton_solver("mujoco-cpu", reason="MuJoCo CPU cannot capture a CUDA graph.")
    @pytest.mark.parametrize("num_substeps", [1, 2, 3, 4], ids=lambda n: f"{n}substeps")
    def test_substeps_with_cuda_graph_newton_gg(self, newton_solver: SolverConfig, num_substeps: int) -> None:
        """Test one substep count when the physics step is captured in a CUDA graph.

        The measured frames replay the graph and do not call ``solver.step``.

        Args:
            newton_solver: Solver configuration for this run.
            num_substeps: Solver steps per physics callback.
        """
        _check_substeps(newton_solver, num_substeps, use_cuda_graph=True)

    @pytest.mark.skip_newton_solver("mujoco-cpu", reason="MuJoCo CPU cannot capture a CUDA graph.")
    def test_recapture_graph_newton_gg(self, newton_solver: SolverConfig) -> None:
        """Test a live ``num_substeps`` change recaptures the graph instead of replaying the old count.

        Invalidating the graph also clears the compiled-kernel flag, so the first step after the change runs the
        solver eagerly and the next step records the new graph. The step after that replays the new graph without
        calling ``solver.step`` and adds one frame of free-fall speed.

        Args:
            newton_solver: Solver configuration for this run.
        """
        with _make_stage_with_falling_cube(1, True, newton_solver) as (stage, body):
            time = _warmup(stage, expect_graph=True)

            captured_graph = stage._graph

            with _count_solver_steps(stage) as substep_dts:
                stage.config.num_substeps = 3

                time = _step(stage, time)

                assert (
                    len(substep_dts) == 3
                ), f"first step after num_substeps=3 called solver.step {len(substep_dts)} times"
                np.testing.assert_allclose(substep_dts, [_DT / 3.0] * 3, rtol=1e-6)
                assert stage._graph is None, "first step after num_substeps=3 captured a graph"

                time = _step(stage, time)

                assert (
                    len(substep_dts) == 6
                ), f"second step after num_substeps=3 called solver.step {len(substep_dts)} times"
                np.testing.assert_allclose(substep_dts, [_DT / 3.0] * 6, rtol=1e-6)
                assert stage._graph is not None, "second step after num_substeps=3 did not capture a graph"
                assert stage._graph is not captured_graph, "second step after num_substeps=3 kept the old graph"

                # The second step recorded `solver.step` inside `wp.ScopedCapture`. This step only
                # calls `wp.capture_launch`, which replays those recorded substeps without entering
                # the Python method, so the call count stays at 6. The replayed frame still adds
                # one frame of free-fall speed.
                vz_before = _vertical_speed(stage, body)
                time = _step(stage, time)

                assert (
                    len(substep_dts) == 6
                ), f"third step after num_substeps=3 called solver.step {len(substep_dts)} times"
                speed_gain = (vz_before - _vertical_speed(stage, body)) / (_GRAVITY * _DT)
                assert abs(speed_gain - 1.0) <= 0.01, f"replayed graph ran at {speed_gain:.3f}x"
