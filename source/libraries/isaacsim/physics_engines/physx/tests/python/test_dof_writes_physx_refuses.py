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

"""Write DOF values that PhysX refuses while it simulates an articulation, and values at the edge of what it takes.

PhysX checks some DOF values only as it commits them, after it may have applied the write's other DOFs, so the session
refuses them before it commits anything. Which values PhysX takes depends on the joint: its type, and whether the axis
is free or limited. Each of two articulations has a limited prismatic joint, a limited and a free revolute joint, and a
spherical joint whose twist is free and whose swings are limited.

The writes are made while the run is paused, so each is a command that physics applies before its next step: a refused
one fails there and writes nothing, and the run's command statistics count it as failed. The run logs the first such
failure of each attribute and status code, with the session's refusal, which names the DOF, its articulation and joint;
each test has a run of its own, so its refused write is logged. The call that filed the write has already returned.
"""

from __future__ import annotations

import os
import sys
from collections.abc import Callable, Iterator

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.common import logging
from isaacsim.context.local import LocalContext, run_command_statistics
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import Simulation, SimulationState, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER
from pxr import Gf

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import cpu_device, run_scenario  # noqa: E402
from _scenario import GridParams, GridTestBase, SimParams, Transform, get_asset_root  # noqa: E402

_PATHS = ["/RobotA", "/RobotB"]
_JOINTS = ["slide", "limited", "free", "ball", "ball", "ball"]
SLIDE, LIMITED, FREE, TWIST, SWING1, SWING2 = range(6)
_LARGEST = float(np.finfo(np.float32).max)
# The largest float PhysX takes as a spherical limit, and the next one, which it refuses.
_PI = np.float32(np.pi)
_ABOVE_PI = np.nextafter(_PI, np.float32(np.inf))


def _link(name: str, x: float) -> str:
    return f"""
    def Cube "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}"""


def _joint(root: str, kind: str, name: str, parent: str, child: str, schemas: str, body: str) -> str:
    return f"""
    def {kind} "{name}" (prepend apiSchemas = [{schemas}])
    {{
        rel physics:body0 = </{root}/{parent}>
        rel physics:body1 = </{root}/{child}>
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0){body}
    }}"""


def _robot(root: str, y: float) -> str:
    links = "".join(_link(name, 0.5 * index) for index, name in enumerate(["base", "l1", "l2", "l3", "l4"]))
    # The ball's twist has no limit, so it is free; its swings are limited and its translations locked.
    ball_limits = "".join(
        f"""
        float limit:{axis}:physics:low = {low}
        float limit:{axis}:physics:high = {high}"""
        for axis, low, high in [
            ("rotY", -45, 45),
            ("rotZ", -45, 45),
            ("transX", 1, -1),
            ("transY", 1, -1),
            ("transZ", 1, -1),
        ]
    )
    ball_schemas = ", ".join(f'"PhysicsLimitAPI:{axis}"' for axis in ["rotY", "rotZ", "transX", "transY", "transZ"])
    return (
        f"""
def Xform "{root}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{{
    double3 xformOp:translate = (0, {y}, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]{links}
    def PhysicsFixedJoint "root"
    {{
        rel physics:body1 = </{root}/base>
    }}"""
        + _joint(
            root,
            "PhysicsPrismaticJoint",
            "slide",
            "base",
            "l1",
            '"PhysicsDriveAPI:linear"',
            """
        uniform token physics:axis = "X"
        float physics:lowerLimit = -0.1
        float physics:upperLimit = 0.1""",
        )
        + _joint(
            root,
            "PhysicsRevoluteJoint",
            "limited",
            "l1",
            "l2",
            '"PhysicsDriveAPI:angular"',
            """
        uniform token physics:axis = "Z"
        float physics:lowerLimit = -90
        float physics:upperLimit = 90""",
        )
        + _joint(
            root,
            "PhysicsRevoluteJoint",
            "free",
            "l2",
            "l3",
            '"PhysicsDriveAPI:angular"',
            """
        uniform token physics:axis = "Z\"""",
        )
        + _joint(root, "PhysicsJoint", "ball", "l3", "l4", ball_schemas, ball_limits)
        + "\n}\n"
    )


_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
""" + _robot("RobotA", 0.0) + _robot("RobotB", 3.0)


def _f32(values: object) -> np.ndarray:
    return np.array(values, np.float32)


@pytest.fixture
def paused() -> Iterator[tuple[LocalContext, Simulation]]:
    """Pause a PhysX run of the scene after its first steps.

    Yields:
        The context over the scene's stage and its simulation, paused.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(50_000_000)
            assert simulation.state == SimulationState.PAUSED
            names = list(context.read("/RobotA", "articulation:dof-names")[0])
            assert names == ["slide", "limited", "free", "ball:0", "ball:1", "ball:2"], names
            yield context, simulation
            simulation.stop()
    finally:
        context.close()


def _read(context: LocalContext, attribute: str) -> np.ndarray:
    return context.read(_PATHS, attribute).numpy().copy()


def _apply(paused: tuple[LocalContext, Simulation]) -> int:
    """Take one step, before which physics applies the writes filed while paused.

    Args:
        paused: The context and its simulation, paused.

    Returns:
        How many of the writes failed.
    """
    context, simulation = paused
    failed = run_command_statistics(context.stage_id)["failed"]
    simulation.step_to(simulation.current_time + 20_000_000)
    return run_command_statistics(context.stage_id)["failed"] - failed


def _flush_standard_stream(flush: bool) -> None:
    """Flush stdout after every log record, or stop, as stdout is buffered in full when it is not a terminal.

    Args:
        flush: Whether to flush after every record; the process default is not to.
    """
    config = logging.GlobalLoggingConfig()
    config.standard_stream_flush = flush
    assert logging.configure_global(config) is logging.ConfigureResult.SUCCESS


def _refusal(paused: tuple[LocalContext, Simulation], capfd: pytest.CaptureFixture[str]) -> str:
    """Apply the writes filed while paused, of which one is refused, and give the refusal the run logged.

    Args:
        paused: The context and its simulation, paused.
        capfd: The test's captured output, which holds the log.

    Returns:
        The logged line.
    """
    _flush_standard_stream(True)
    try:
        capfd.readouterr()
        assert _apply(paused) == 1
        logging.flush()
        output = capfd.readouterr()
    finally:
        _flush_standard_stream(False)
    logged = [line for line in (output.out + output.err).splitlines() if "failed when physics applied it" in line]
    assert len(logged) == 1, logged
    return logged[0]


# A valid change of each field, written to DOFs the refusal does not name, so a refusal that wrote nothing leaves it out.
_VALID: dict[str, tuple[object, object]] = {
    "articulation:dof-limits": ([-0.05, 0.05], [-0.25, 0.25]),
    "articulation:dof-max-forces": (2.0, 3.0),
    "articulation:dof-drive-model-properties": ([0.75, 0.5, 0.25], [0.5, 0.25, 0.125]),
    "articulation:dof-friction-properties": ([0.75, 0.5, 0.25], [0.5, 0.25, 0.125]),
}

# Each refused value goes to one DOF of /RobotB: (attribute, DOF, value or lanes to set).
_REFUSED: dict[str, tuple[str, int, Callable[[np.ndarray], None]]] = {
    "a free revolute axis bounded": ("articulation:dof-limits", FREE, lambda v: v.__setitem__(slice(None), [-1, 1])),
    "one bound on a free revolute axis": ("articulation:dof-limits", FREE, lambda v: v.__setitem__(0, -1.0)),
    "NaN on a free axis": ("articulation:dof-limits", FREE, lambda v: v.__setitem__(slice(None), np.nan)),
    "a free spherical axis bounded": (
        "articulation:dof-limits",
        TWIST,
        lambda v: v.__setitem__(slice(None), [-0.5, 0.5]),
    ),
    "a limited revolute axis unbounded": ("articulation:dof-limits", LIMITED, lambda v: v.__setitem__(1, np.inf)),
    "a NaN limit": ("articulation:dof-limits", LIMITED, lambda v: v.__setitem__(0, np.nan)),
    "crossed limits": ("articulation:dof-limits", LIMITED, lambda v: v.__setitem__(slice(None), [0.5, -0.5])),
    "a limited prismatic axis unbounded": (
        "articulation:dof-limits",
        SLIDE,
        lambda v: v.__setitem__(slice(None), [-np.inf, np.inf]),
    ),
    "a spherical limit beyond pi": ("articulation:dof-limits", SWING1, lambda v: v.__setitem__(slice(None), [-4, 4])),
    "an upper spherical limit one float above pi": (
        "articulation:dof-limits",
        SWING1,
        lambda v: v.__setitem__(slice(None), [-0.5, _ABOVE_PI]),
    ),
    "a lower spherical limit one float below -pi": (
        "articulation:dof-limits",
        SWING2,
        lambda v: v.__setitem__(slice(None), [-_ABOVE_PI, 0.5]),
    ),
    "a negative max force": ("articulation:dof-max-forces", FREE, lambda v: v.fill(-1.0)),
    "a NaN max force": ("articulation:dof-max-forces", SLIDE, lambda v: v.fill(np.nan)),
    "a negative speed-effort gradient": (
        "articulation:dof-drive-model-properties",
        LIMITED,
        lambda v: v.__setitem__(0, -1),
    ),
    "a negative max actuator velocity": (
        "articulation:dof-drive-model-properties",
        SWING2,
        lambda v: v.__setitem__(1, -1),
    ),
    "a negative velocity-dependent resistance": (
        "articulation:dof-drive-model-properties",
        SLIDE,
        lambda v: v.__setitem__(2, -np.inf),
    ),
    "static friction below dynamic": (
        "articulation:dof-friction-properties",
        SWING1,
        lambda v: v.__setitem__(slice(None), [0.1, 0.5, 0.0]),
    ),
}


@pytest.mark.parametrize("cached", [False, True], ids=["first write", "cached write"])
@pytest.mark.parametrize("case", list(_REFUSED))
def test_a_write_physx_refuses_fails_before_writing(
    paused: tuple[LocalContext, Simulation], capfd: pytest.CaptureFixture[str], case: str, cached: bool
) -> None:
    """Write a value PhysX refuses, which fails as physics applies it, names the DOF and writes nothing.

    The write also changes other DOFs of both articulations validly, so a write that applied part of it shows.

    Args:
        paused: The context and its simulation, paused.
        capfd: The test's captured output, which holds the log.
        case: Which refused value to write.
        cached: Whether the same selection was written in full before, so the write takes the cached path.
    """
    context, _ = paused
    attribute, dof, refuse = _REFUSED[case]
    before = _read(context, attribute)
    if cached:
        for _ in range(2):
            context.write(_PATHS, attribute, before)
            assert _apply(paused) == 0
    values = before.copy()
    first, second = _VALID[attribute]
    witness = LIMITED if dof == SLIDE else SLIDE
    values[0, witness] = first
    values[1, witness] = second
    refuse(values[1, dof : dof + 1].reshape(-1) if values.ndim == 2 else values[1, dof])
    context.write(_PATHS, attribute, values)
    message = _refusal(paused, capfd)
    assert f"DOF {dof} of '/RobotB'" in message and f"/RobotB/{_JOINTS[dof]}" in message, message
    np.testing.assert_array_equal(_read(context, attribute), before)
    # The refusal leaves the cache able to write the valid change alone.
    values[1, dof] = before[1, dof]
    context.write(_PATHS, attribute, values)
    assert _apply(paused) == 0
    np.testing.assert_allclose(_read(context, attribute)[:, witness], values[:, witness], rtol=1e-5)


# Each accepted value goes to one DOF of /RobotB: (attribute, DOF, value written, value read back).
_ACCEPTED: dict[str, tuple[str, int, object, object]] = {
    "a free revolute axis unbounded": ("articulation:dof-limits", FREE, [-np.inf, np.inf], None),
    "a free spherical axis at the largest float": ("articulation:dof-limits", TWIST, [-_LARGEST, _LARGEST], None),
    "a limited prismatic axis at the largest float": (
        "articulation:dof-limits",
        SLIDE,
        [-_LARGEST, _LARGEST],
        [-_LARGEST, _LARGEST],
    ),
    "a limited revolute axis beyond 2 pi": ("articulation:dof-limits", LIMITED, [-7.0, 7.0], [-7.0, 7.0]),
    "equal limits": ("articulation:dof-limits", LIMITED, [0.25, 0.25], [0.25, 0.25]),
    "a spherical limit at pi": ("articulation:dof-limits", SWING1, [-_PI, _PI], [-_PI, _PI]),
    "a zero max force": ("articulation:dof-max-forces", LIMITED, 0.0, 0.0),
    "an unbounded max force": ("articulation:dof-max-forces", FREE, np.inf, np.inf),
    "zero drive-model properties": ("articulation:dof-drive-model-properties", SWING2, [0.0] * 3, [0.0] * 3),
    "equal static and dynamic friction": (
        "articulation:dof-friction-properties",
        TWIST,
        [0.5, 0.5, 0.0],
        [0.5, 0.5, 0.0],
    ),
}


@pytest.mark.parametrize("cached", [False, True], ids=["first write", "cached write"])
@pytest.mark.parametrize("case", list(_ACCEPTED))
def test_a_value_at_the_edge_of_what_physx_takes_is_written(
    paused: tuple[LocalContext, Simulation], case: str, cached: bool
) -> None:
    """Write a value at the edge of what PhysX takes, which the check before a write lets through.

    Args:
        paused: The context and its simulation, paused.
        case: Which accepted value to write.
        cached: Whether the same selection was written in full before, so the write takes the cached path.
    """
    context, _ = paused
    attribute, dof, value, expected = _ACCEPTED[case]
    values = _read(context, attribute)
    if cached:
        for _ in range(2):
            context.write(_PATHS, attribute, values)
            assert _apply(paused) == 0
    # A free axis keeps its limits, which read as before.
    expected = values[1, dof].copy() if expected is None else _f32(expected)
    values[1, dof] = value
    context.write(_PATHS, attribute, values)
    assert _apply(paused) == 0
    np.testing.assert_allclose(_read(context, attribute)[1, dof], expected, rtol=1e-5)


def test_a_limited_prismatic_axis_stays_limited_after_the_largest_bounds(
    paused: tuple[LocalContext, Simulation], capfd: pytest.CaptureFixture[str]
) -> None:
    """Give a limited prismatic axis the largest bounds, then narrower ones and unbounded ones, through fresh writes.

    The largest bounds read like a free axis's, but the axis stays limited: it takes narrower bounds again, and refuses
    unbounded ones without writing the other articulation's change.

    Args:
        paused: The context and its simulation, paused.
        capfd: The test's captured output, which holds the log.
    """
    context, _ = paused
    attribute = "articulation:dof-limits"
    robots = Articulation(context, _PATHS)
    robots.set_dof_limits(_f32([[-_LARGEST]] * 2), _f32([[_LARGEST]] * 2), dof_indices=[SLIDE])
    assert _apply(paused) == 0
    # A write of other paths, then a write of some DOFs, each misses the cached layout.
    context.write("/RobotA", attribute, context.read("/RobotA", attribute).numpy())
    assert _apply(paused) == 0
    robots.set_dof_limits(_f32([[-0.05]] * 2), _f32([[0.05]] * 2), dof_indices=[SLIDE])
    assert _apply(paused) == 0
    np.testing.assert_allclose(_read(context, attribute)[:, SLIDE], [[-0.05, 0.05]] * 2, rtol=1e-5)
    before = _read(context, attribute)
    values = before.copy()
    values[0, LIMITED] = [-0.25, 0.25]
    values[1, SLIDE] = [-np.inf, np.inf]
    context.write(_PATHS, attribute, values)
    message = _refusal(paused, capfd)
    assert f"DOF {SLIDE} of '/RobotB'" in message, message
    np.testing.assert_array_equal(_read(context, attribute), before)


def test_a_refusal_names_the_first_bad_dof_of_an_indexed_write(
    paused: tuple[LocalContext, Simulation], capfd: pytest.CaptureFixture[str]
) -> None:
    """Write max forces of both articulations in reverse order, with bad values in both, which names the first DOF.

    Args:
        paused: The context and its simulation, paused.
        capfd: The test's captured output, which holds the log.
    """
    context, _ = paused
    before = _read(context, "articulation:dof-max-forces")
    robots = Articulation(context, _PATHS)
    values = _f32([[3.0, 3.0, 3.0, 3.0, -1.0, 3.0], [3.0, -1.0, 3.0, 3.0, 3.0, 3.0]])
    robots.set_dof_max_efforts(values, indices=[1, 0])
    message = _refusal(paused, capfd)
    assert "DOF 4 of '/RobotB'" in message, message
    np.testing.assert_array_equal(_read(context, "articulation:dof-max-forces"), before)


def test_a_value_physx_refuses_as_it_commits_it_fails_with_its_reason(
    paused: tuple[LocalContext, Simulation], capfd: pytest.CaptureFixture[str]
) -> None:
    """Write a position target beyond 2 pi to a free revolute axis, which PhysX refuses with its reason.

    The session does not check position targets, so PhysX refuses this one as it commits it; the failure carries the
    reason PhysX gives.

    Args:
        paused: The context and its simulation, paused.
        capfd: The test's captured output, which holds the log.
    """
    context, _ = paused
    values = _read(context, "articulation:dof-position-targets")
    values[1, FREE] = 10.0
    context.write(_PATHS, "articulation:dof-position-targets", values)
    message = _refusal(paused, capfd)
    assert "setDriveTarget" in message and "2Pi" in message, message


_FRICTION_CHANGES: dict[str, tuple[list[tuple[float, float]], list[int] | None, list[int] | None]] = {
    # (static, dynamic) written in turn to every selected DOF of the selected articulations.
    "lower both": ([(0.5, 0.4), (0.1, 0.05)], None, None),
    "raise, then lower through the cache": ([(0.5, 0.4), (0.9, 0.8), (0.1, 0.05)], None, None),
    "lower one articulation": ([(0.5, 0.4), (0.1, 0.05)], [1], None),
    "lower some DOFs": ([(0.5, 0.4), (0.1, 0.05)], None, [FREE, SWING1]),
}


@pytest.mark.parametrize("change", list(_FRICTION_CHANGES))
def test_lowering_static_friction_below_the_current_dynamic_friction_succeeds(
    paused: tuple[LocalContext, Simulation], change: str
) -> None:
    """Write valid frictions whose static friction is below the current dynamic friction of the DOF.

    Args:
        paused: The context and its simulation, paused.
        change: Which frictions to write, in turn.
    """
    context, _ = paused
    robots = Articulation(context, _PATHS)
    pairs, indices, dofs = _FRICTION_CHANGES[change]
    rows = 2 if indices is None else len(indices)
    columns = 6 if dofs is None else len(dofs)
    for static, dynamic in pairs:
        robots.set_dof_friction_properties(
            np.full((rows, columns), static, np.float32),
            np.full((rows, columns), dynamic, np.float32),
            indices=indices,
            dof_indices=dofs,
        )
        assert _apply(paused) == 0
        statics, dynamics, _ = robots.get_dof_friction_properties(indices=indices, dof_indices=dofs)
        np.testing.assert_allclose(statics.numpy(), static, rtol=1e-6)
        np.testing.assert_allclose(dynamics.numpy(), dynamic, rtol=1e-6)


class _ShorterFrictionWrite(GridTestBase):
    """Write friction through an articulation view: in full, then DOF 0 alone, then in full again, lowering DOF 0."""

    result: dict[str, object] = {}

    def __init__(self, test_case: object, device_params: object) -> None:
        grid_params = GridParams(num_envs=2)
        grid_params.num_rows = 1
        grid_params.row_spacing = 2
        grid_params.col_spacing = 6.5
        sim_params = SimParams()
        sim_params.gravity_dir = Gf.Vec3f(0, 0, 0)
        sim_params.gravity_mag = 0.0
        super().__init__(test_case, grid_params, sim_params, device_params)
        self.create_actor_from_asset(
            self.env_template_path.AppendChild("cartpole"),
            Transform((0.0, 0.0, 1.0)),
            os.path.join(get_asset_root(), "CartPole.usda"),
        )

    def on_start(self, sim: object) -> None:
        """Make the three writes and keep what the view reads after the last one.

        Args:
            sim: The simulation view.
        """
        attribute = "dof-friction-properties"
        view = sim.create_articulation_view("/envs/*/cartpole")
        full = view.get_data(attribute).numpy().copy()
        indices = wp.from_numpy(np.arange(full.shape[0], dtype=np.int32), device=self.wp_device)
        full[..., :2] = [0.5, 0.4]
        for _ in range(2):
            view.set_data(attribute, wp.from_numpy(full, device=self.wp_device), indices)
        # A view takes a tensor with fewer DOF columns: this one writes DOF 0 alone, past the cached full write.
        shorter = full[:, :1].copy()
        shorter[..., :2] = [0.9, 0.8]
        view.set_data(attribute, wp.from_numpy(shorter, device=self.wp_device), indices)
        full[:, 0, :2] = [0.6, 0.1]
        try:
            view.set_data(attribute, wp.from_numpy(full, device=self.wp_device), indices)
            _ShorterFrictionWrite.result.update(expected=full, read=view.get_data(attribute).numpy())
        except Exception as error:  # noqa: BLE001 - reported by the test
            _ShorterFrictionWrite.result.update(error=error)
        self.finish()

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """End the scenario at its first step.

        Args:
            sim: The simulation view.
            stepno: The step number.
            dt: The step length.
        """
        self.finish()


class TestShorterFrictionWrite:
    """Lower friction in full after a view write of fewer DOFs, which the cached full write did not make."""

    def test_a_full_friction_write_after_a_shorter_one_reads_the_current_friction(self) -> None:
        """The last write's static friction is above the friction cached before but below the current dynamic one."""
        _ShorterFrictionWrite.result.clear()
        run_scenario(self, _ShorterFrictionWrite, "physx", cpu_device())
        result = _ShorterFrictionWrite.result
        assert "error" not in result, result.get("error")
        np.testing.assert_allclose(result["read"], result["expected"], rtol=1e-6)
