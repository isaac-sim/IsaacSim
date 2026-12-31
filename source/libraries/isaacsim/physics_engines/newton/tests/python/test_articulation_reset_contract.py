# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check native Newton reset coherence and live MuJoCo options without policy code."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import replace

import mujoco
import numpy as np
import pytest
import warp as wp
from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig, NewtonStage, XPBDSolverConfig
from isaacsim.physics_engines.newton.impl.solver_config import SolverConfig
from isaacsim.physics_engines.newton.impl.tensors.articulation_view import NewtonArticulationView
from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView
from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _NewtonSimulationContext, _WarpFrontendShim
from isaacsim.physics_engines.newton.impl.tensors.rigid_body_view import NewtonRigidBodyView
from isaacsim.physics_engines.runtime import setup
from isaacsim_test import SIMULATION_STAGE_HEADER


@contextmanager
def _articulations(
    solver: SolverConfig, *, fixed: bool = False
) -> Iterator[tuple[NewtonStage, NewtonArticulationView]]:
    """Create two contact-free chains so indexed resets cannot hide changes to other rows.

    Args:
        solver: Settings selected by the shared Newton solver matrix.
        fixed: Whether to anchor each root to the world.

    Yields:
        Live Newton stage and raw engine tensor view.
    """
    setup()
    import ovnewton
    import ovstage

    robots = []
    for index in range(2):
        x = 10 * index
        anchor = f'def PhysicsFixedJoint "Anchor" {{\n rel physics:body1 = </R{index}/Base>\n }}' if fixed else ""
        robots.append(f"""
        def Xform "R{index}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {{
            def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
                float physics:mass = 1
                float3 physics:diagonalInertia = (0.1, 0.1, 0.1)
                double3 xformOp:translate = ({x}, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
            def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
                float physics:mass = 1
                float3 physics:diagonalInertia = (0.1, 0.1, 0.1)
                double3 xformOp:translate = ({x}, 1, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
            {anchor}
            def PhysicsPrismaticJoint "Slide" {{
                rel physics:body0 = </R{index}/Base>
                rel physics:body1 = </R{index}/Link>
                point3f physics:localPos0 = (0, 1, 0)
                uniform token physics:axis = "X"
                float physics:lowerLimit = -2
                float physics:upperLimit = 2
            }}
        }}""")
    scene = (
        SIMULATION_STAGE_HEADER
        + 'def PhysicsScene "Scene" {\n float physics:gravityMagnitude = 0\n}\n'
        + "\n".join(robots)
    )
    if isinstance(solver, MuJoCoSolverConfig):
        solver = replace(solver, use_mujoco_contacts=True)
    stage = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False, solver=solver))
    with ovstage.Stage("newton-reset-contract") as native:
        try:
            ovstage.population.open_usd_from_string_with_desc(
                native, scene, ordinal=1, descs=ovnewton.population_desc(), time=0.0
            )
            assert stage.initialize(native, input_ordinal=1)
            view = NewtonArticulationView(
                NewtonSimView(stage).create_articulation_view("/R*"), _WarpFrontendShim("cpu")
            )
            assert view.count == 2 and view.max_dofs == 1
            if isinstance(solver, MuJoCoSolverConfig):
                assert stage.solver.use_mujoco_cpu == solver.use_mujoco_cpu
            yield stage, view
        finally:
            stage.close()


def test_resolved_paths_identify_tensor_rows() -> None:
    """Check reversed selections against distinct positions in the Newton tensor rows."""
    with _articulations(XPBDSolverConfig()) as (stage, _):
        context = _NewtonSimulationContext(stage)
        for create, requested, operation in (
            (context.create_articulation_view, ["/R1", "/R0"], "root-transforms"),
            (context.create_rigid_body_view, ["/R1/Base", "/R0/Base"], "transforms"),
        ):
            view = create(requested)
            assert view.paths == requested
            resolved = view.resolved_prim_paths
            assert resolved == requested
            xs = view.get_data(operation).numpy()[:, 0]
            np.testing.assert_allclose(xs, [10.0 if path.startswith("/R1") else 0.0 for path in resolved])
            missed = create(["/no_match"])
            assert missed.paths == ["/no_match"]
            assert missed.resolved_prim_paths == []
        overlaps = context.create_articulation_view(["/R1", "/R*"])
        assert overlaps.paths == ["/R1", "/R*"]
        assert overlaps.resolved_prim_paths == ["/R1", "/R0"]
        np.testing.assert_allclose(overlaps.get_data("root-transforms").numpy()[:, 0], [10.0, 0.0])


def _write_rows(selection: str) -> tuple[wp.array, wp.array | None]:
    """Select articulation row one or no rows through the supported setter forms.

    Args:
        selection: Indexed, masked, reordered, or empty row selection.

    Returns:
        Indices and optional row mask.
    """
    if selection == "indexed":
        return wp.array([1], dtype=wp.int32, device="cpu"), None
    if selection == "reordered-mask":
        rows, mask = [1, 0], [1, 0]
    else:
        rows, mask = [0, 1], [0, 0] if selection == "empty-mask" else [0, 1]
    return wp.array(rows, dtype=wp.int32, device="cpu"), wp.array(mask, dtype=wp.int32, device="cpu")


@pytest.mark.parametrize("fixed", [False, True], ids=["floating", "fixed"])
@pytest.mark.parametrize("selection", ["indexed", "masked", "reordered-mask", "empty-mask"])
@pytest.mark.parametrize("state", ["positions", "velocities"])
def test_joint_reset_refreshes_selected_link_state(
    newton_solver: SolverConfig, fixed: bool, selection: str, state: str
) -> None:
    """Joint setters synchronously refresh only selected link poses and velocities.

    Args:
        newton_solver: Shared solver matrix, including MuJoCo Warp on the shipped CPU device.
        fixed: Anchor the articulation roots.
        selection: Indexed, masked, reordered, or empty row selection.
        state: Joint quantity whose corresponding link state must refresh immediately.
    """
    with _articulations(newton_solver, fixed=fixed) as (stage, view):
        indices, mask = _write_rows(selection)
        link = view.link_names[1].index("Link")
        getter = view.get_link_transforms if state == "positions" else view.get_link_velocities
        # Maximal body state need not equal generalized FK state (e.g. after a
        # solver step). Make an excluded link observably different so an extra
        # FK pass cannot hide behind idempotence.
        bodies = stage.state_0.body_q if state == "positions" else stage.state_0.body_qd
        sentinel = bodies.numpy().copy()
        excluded = view._backend.link_indices.numpy()[0, link]
        sentinel[excluded, 0] += 0.125
        wp.copy(bodies, wp.array(sentinel, dtype=bodies.dtype, device=bodies.device))
        before = getter().numpy().copy()
        value = 0.3 if state == "positions" else 0.4
        getattr(view, f"set_dof_{state}")(wp.array([[0.7], [value]], dtype=wp.float32, device="cpu"), indices, mask)
        actual = getter().numpy()
        if selection == "empty-mask":
            np.testing.assert_array_equal(actual, before)
        elif state == "positions":
            np.testing.assert_allclose(actual[1, link, :3], [10.3, 1, 0], atol=2e-6)
        else:
            np.testing.assert_allclose(actual[1, link], [0.4, 0, 0, 0, 0, 0], atol=2e-6)
        np.testing.assert_allclose(actual[0], before[0], atol=0, rtol=0)


@pytest.mark.parametrize("selection", ["indexed", "masked", "reordered-mask", "empty-mask"])
def test_root_velocity_refreshes_selected_link_twists(newton_solver: SolverConfig, selection: str) -> None:
    """Propagate the root twist to children without replacing their relative joint velocity.

    Args:
        newton_solver: Shared Newton solver matrix.
        selection: Indexed, masked, reordered, or empty row selection.
    """
    with _articulations(newton_solver) as (stage, view):
        selected = wp.array([1], dtype=wp.int32, device="cpu")
        view.set_dof_positions(wp.array([[0], [0.3]], dtype=wp.float32, device="cpu"), selected)
        view.set_dof_velocities(wp.array([[0], [0.4]], dtype=wp.float32, device="cpu"), selected)
        # An unwanted FK pass must be observable even when excluded rows would
        # otherwise already agree with generalized coordinates.
        sentinel = stage.state_0.body_qd.numpy().copy()
        excluded = view._backend.link_indices.numpy()[0]
        sentinel[excluded, 0] += 0.125
        wp.copy(stage.state_0.body_qd, wp.array(sentinel, dtype=wp.spatial_vector, device="cpu"))
        before = view.get_link_velocities().numpy().copy()
        poses = view.get_link_transforms().numpy().copy()
        joints = view.get_dof_velocities().numpy().copy()
        indices, mask = _write_rows(selection)
        twist = np.array([1.2, -0.4, 0.2, 0, 0, 0.6], dtype=np.float32)
        view.set_root_velocities(wp.array(np.stack((twist * 2, twist)), dtype=wp.float32, device="cpu"), indices, mask)
        actual = view.get_link_velocities().numpy()
        expected = before.copy()
        if selection != "empty-mask":
            root = view.link_names[1].index("Base")
            link = view.link_names[1].index("Link")
            offset = poses[1, link, :3] - poses[1, root, :3]
            expected[1, root] = twist
            expected[1, link, :3] = twist[:3] + np.cross(twist[3:], offset) + [0.4, 0, 0]
            expected[1, link, 3:] = twist[3:]
        np.testing.assert_allclose(actual, expected, atol=2e-6)
        np.testing.assert_array_equal(actual[0], before[0])
        np.testing.assert_array_equal(view.get_dof_velocities().numpy(), joints)


def test_root_velocity_survives_joint_resets_and_next_step(newton_solver: SolverConfig) -> None:
    """A free-root velocity reaches dynamics and remains coherent through joint setters.

    Args:
        newton_solver: Shared Newton solver matrix.
    """
    with _articulations(newton_solver) as (stage, view):
        indices = wp.array([1], dtype=wp.int32, device="cpu")
        velocity = wp.array([[0, 0, 0, 0, 0, 0], [1.2, 0, 0, 0, 0, 0]], dtype=wp.float32, device="cpu")
        origin = view.get_link_transforms().numpy().copy()
        view.set_root_velocities(velocity, indices)
        stage.step(0.005)
        moved = view.get_link_transforms().numpy()
        np.testing.assert_allclose(moved[1, :, :3] - origin[1, :, :3], [[0.006, 0, 0]] * 2, atol=2e-6)
        np.testing.assert_allclose(moved[0], origin[0], atol=0, rtol=0)
        np.testing.assert_allclose(view.get_link_velocities().numpy()[1], [[1.2, 0, 0, 0, 0, 0]] * 2, atol=2e-6)
        zero = wp.zeros((2, 1), dtype=wp.float32, device="cpu")
        view.set_dof_positions(zero, indices)
        view.set_dof_velocities(zero, indices)
        np.testing.assert_allclose(view.get_root_velocities().numpy()[1], [1.2, 0, 0, 0, 0, 0], atol=2e-6)
        stage.step(0.005)
        np.testing.assert_allclose(
            view.get_link_transforms().numpy()[1, :, :3] - origin[1, :, :3], [[0.012, 0, 0]] * 2, atol=3e-6
        )


def test_solver_config_reaches_live_mujoco_options(newton_solver: SolverConfig) -> None:
    """All six overrides reach the real solver rather than just the config dataclass.

    Args:
        newton_solver: Shared Newton solver matrix.
    """
    if not isinstance(newton_solver, MuJoCoSolverConfig):
        pytest.skip("MuJoCo constructor options are not applicable to other solver families.")
    config = replace(
        newton_solver, iterations=73, ls_iterations=9, solver="cg", integrator="implicit", cone="elliptic", impratio=1.5
    )
    with _articulations(config) as (stage, _):
        options = stage.solver.mj_model.opt
        assert options.iterations == 73
        assert options.ls_iterations == 9
        assert options.solver == mujoco.mjtSolver.mjSOL_CG
        assert options.integrator == mujoco.mjtIntegrator.mjINT_IMPLICIT
        assert options.cone == mujoco.mjtCone.mjCONE_ELLIPTIC
        assert options.impratio == 1.5
        stage.step(0.005)


@pytest.mark.parametrize(
    "setter", ["set_root_transforms", "set_root_velocities", "set_dof_positions", "set_dof_velocities"]
)
@pytest.mark.parametrize("enabled", [False, True])
def test_masked_subset_view_preserves_other_model_articulations(
    newton_solver: SolverConfig, setter: str, enabled: bool
) -> None:
    """Map subset-view masks to model articulations without touching excluded bodies.

    Args:
        newton_solver: Shared Newton solver matrix.
        setter: Setter that invokes the common FK refresh.
        enabled: Whether the only subset-view entry is selected.
    """
    with _articulations(newton_solver) as (stage, full):
        subset = NewtonArticulationView(NewtonSimView(stage).create_articulation_view("/R1"), _WarpFrontendShim("cpu"))
        assert subset.count == 1
        # Make both maximal quantities observably different from generalized FK.
        for field in (stage.state_0.body_q, stage.state_0.body_qd):
            values = field.numpy().copy()
            values[:, 0] += 0.125
            wp.copy(field, wp.array(values, dtype=field.dtype, device=field.device))
        before_q = stage.state_0.body_q.numpy().copy()
        before_qd = stage.state_0.body_qd.numpy().copy()
        if setter == "set_root_transforms":
            data = subset.get_root_transforms().numpy().copy()
            data[:, 0] += 0.3
        elif setter == "set_root_velocities":
            data = np.array([[0.3, 0, 0, 0, 0, 0]], dtype=np.float32)
        else:
            data = np.array([[0.3]], dtype=np.float32)
        getattr(subset, setter)(
            wp.array(data, dtype=wp.float32, device="cpu"),
            wp.array([0], dtype=wp.int32, device="cpu"),
            wp.array([int(enabled)], dtype=wp.int32, device="cpu"),
        )
        excluded = full._backend.link_indices.numpy()[0] if enabled else np.arange(stage.model.body_count)
        np.testing.assert_array_equal(stage.state_0.body_q.numpy()[excluded], before_q[excluded])
        np.testing.assert_array_equal(stage.state_0.body_qd.numpy()[excluded], before_qd[excluded])
        if enabled:
            assert not np.array_equal(stage.state_0.body_q.numpy(), before_q) or not np.array_equal(
                stage.state_0.body_qd.numpy(), before_qd
            )


@pytest.mark.parametrize("kind", ["articulation", "rigid-body"])
@pytest.mark.parametrize("name", ["masses", "inertias", "coms"])
def test_inertial_property_write_changes_dynamics(newton_solver: SolverConfig, name: str, kind: str) -> None:
    """A mass, inertia or center-of-mass write changes the motion of the next step.

    Args:
        newton_solver: Shared Newton solver matrix.
        name: Inertial property to write.
        kind: Tensor view used for the write.
    """
    with _articulations(newton_solver) as (stage, articulations):
        bodies = NewtonRigidBodyView(
            NewtonSimView(stage).create_rigid_body_view(["/R1/Base", "/R1/Link"]), _WarpFrontendShim("cpu")
        )
        view, rows = (articulations, [1]) if kind == "articulation" else (bodies, [0, 1])
        values = getattr(view, f"get_{name}")().numpy().copy()
        mass, inertia, com_z = 1.0, 0.1, 0.0
        if name == "masses":
            values[:] = mass = 2.0
        elif name == "inertias":
            inertia = 0.4
            values[:] = (np.eye(3) * inertia).ravel()
        else:
            values[..., 2] = com_z = 0.5
        getattr(view, f"set_{name}")(
            wp.array(values, dtype=wp.float32, device="cpu"), wp.array(rows, dtype=wp.int32, device="cpu")
        )

        # Both links get the same load, so they move together without joint forces.
        origins = bodies.get_transforms().numpy()[:, :3]
        loads = ([[1.0, 0.0, 0.0]] * 2, [[0.0, 1.0, 0.0]] * 2, origins)
        bodies.apply_forces_and_torques_at_position(
            *(wp.array(load, dtype=wp.float32, device="cpu") for load in loads),
            wp.array([0, 1], dtype=wp.int32, device="cpu"),
        )
        dt = 0.01
        stage.step(dt)

        expected = [dt / mass, 0, 0, 0, dt * (1.0 - com_z) / inertia, 0]
        np.testing.assert_allclose(bodies.get_velocities().numpy(), [expected, expected], rtol=1e-2, atol=1e-4)
