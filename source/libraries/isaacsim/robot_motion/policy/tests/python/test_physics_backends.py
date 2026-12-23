# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise the public policy adapter against live CPU PhysX and Newton."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack, closing, contextmanager

import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.physics import make_physics_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsManager
from isaacsim.physics_engines import physx
from isaacsim.robot_motion.motion_generation import JointState, RobotState
from isaacsim.robot_motion.policy import (
    ArticulationPolicyAdapter,
    BatchedArticulationPolicyAdapter,
    IsaacLabPolicyController,
    PolicyBinding,
    PolicyEnvConfig,
    Term,
    bind_policy,
    configure_articulation,
    reset_articulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER
from test_policy import Model

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Physics" (prepend apiSchemas = ["PhysxSceneAPI"]) {
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
}
def Xform "Parent" {
    double3 xformOp:translate = (0.3, -0.2, 0.5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
        def Cube "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            double size = 0.1
            float physics:mass = 1
        }
        def Cube "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            double size = 0.1
            float physics:mass = 1
            def Xform "Visual" {
                double3 xformOp:translate = (0.05, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }
        }
        def PhysicsFixedJoint "Anchor" {
            rel physics:body1 = </Parent/Robot/Base>
        }
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {
            rel physics:body0 = </Parent/Robot/Base>
            rel physics:body1 = </Parent/Robot/Link>
            uniform token physics:axis = "X"
            float physics:lowerLimit = -1
            float physics:upperLimit = 1
            float drive:linear:physics:stiffness = 100
            float drive:linear:physics:damping = 20
            float drive:linear:physics:maxForce = 100
        }
    }
}
"""


def _slide(name: str, y: float) -> str:
    """Author one driven X-axis link of the sparse-command scene.

    Args:
        name: Joint and link suffix.
        y: Lateral link offset that keeps the links apart.

    Returns:
        USDA text for the link and its prismatic joint.
    """
    return f"""
        def Cube "Link{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
            double size = 0.1
            float physics:mass = 1
            double3 xformOp:translate = (0, {y}, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
        def PhysicsPrismaticJoint "Slide{name}" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {{
            rel physics:body0 = </Parent/Robot/Base>
            rel physics:body1 = </Parent/Robot/Link{name}>
            point3f physics:localPos0 = (0, {y}, 0)
            uniform token physics:axis = "X"
            float physics:lowerLimit = -1
            float physics:upperLimit = 1
            float drive:linear:physics:stiffness = 100
            float drive:linear:physics:damping = 20
            float drive:linear:physics:maxForce = 100
        }}"""


# Three driven joints, so a policy can command a subset in non-articulation order.
_SPARSE_SCENE = (
    _SCENE.split('        def Cube "Link"')[0]
    + "".join(_slide(name, y) for name, y in (("A", 0.3), ("B", 0.0), ("C", -0.3)))
    + "\n    }\n}\n"
)


def _robots_scene(offsets: dict[str, float]) -> str:
    """Author copies of the fixture robot side by side under ``/Parent``.

    Args:
        offsets: Robot prim names and the lateral offset that identifies each one in a read.

    Returns:
        USDA text with one single-joint robot per name.
    """
    head, robot = _SCENE.split('    def Xform "Robot"')
    robot = '    def Xform "Robot"' + robot.removesuffix("}\n")
    opening = 'def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {'
    assert opening in robot
    return (
        head
        + "".join(
            robot.replace(
                opening,
                opening.replace('"Robot"', f'"{name}"')
                + f"\n        double3 xformOp:translate = (0, {offset}, 0)"
                + '\n        uniform token[] xformOpOrder = ["xformOp:translate"]',
            ).replace("/Parent/Robot/", f"/Parent/{name}/")
            for name, offset in offsets.items()
        )
        + "}\n"
    )


@contextmanager
def _simulation(
    engine: str, *, floating: bool = False, scene: str = _SCENE, direct_gpu: bool = False
) -> Iterator[tuple[LocalContext, Articulation, PhysicsManager, PolicyEnvConfig]]:
    """Own a local scene and tear down physics before its stage/provider.

    Args:
        engine: Physics provider under test.
        floating: Omit the world anchor to exercise free-root state.
        scene: USDA scene whose driven joints are all named ``Slide*``.
        direct_gpu: Simulate on PhysX DirectGPU with tensors on the first CUDA device.

    Yields:
        Live context, articulation, physics manager, parsed configuration.
    """
    if direct_gpu:
        assert engine == "physx"
        cpu_scene = 'bool physxScene:enableGPUDynamics = false\n    token physxScene:broadphaseType = "MBP"'
        assert cpu_scene in scene
        scene = scene.replace(
            cpu_scene, 'bool physxScene:enableGPUDynamics = true\n    token physxScene:broadphaseType = "GPU"'
        )
    if floating:
        scene = scene.replace(
            '\n        def PhysicsFixedJoint "Anchor" {\n            rel physics:body1 = </Parent/Robot/Base>\n        }',
            "",
        )
    configuration = PolicyEnvConfig(
        {
            "sim": {"dt": 0.005},
            "decimation": 4,
            "scene": {
                "robot": {
                    "actuators": {
                        "slide": {
                            "class_type": "ImplicitActuator",
                            "joint_names_expr": ["Slide.*"],
                            "stiffness": 100.0,
                            "damping": 20.0,
                            "effort_limit": 100.0,
                        }
                    }
                }
            },
        }
    )
    with ExitStack() as cleanup:
        if engine == "newton":
            from isaacsim.physics_engines import newton

            simulation_id = newton.register(
                newton.NewtonConfig(
                    device="cpu",
                    use_cuda_graph=False,
                    solver=newton.MuJoCoSolverConfig(use_mujoco_cpu=False, use_mujoco_contacts=True),
                )
            )
            cleanup.callback(newton.unregister, simulation_id)
            name = newton.get_registry(simulation_id).simulation_name
        context = make_local_context()
        cleanup.callback(context.close)
        context.create_from_string(scene)
        authored = Articulation(context, "/Parent/Robot")
        configure_articulation(authored, configuration)
        root = authored.root_paths[0]
        context.finalize()
        if engine == "physx":
            # Both settings are process-wide; restore them for later tests in this process.
            cleanup.callback(physx.set_suppress_readback, physx.get_suppress_readback())
            physx.set_suppress_readback(direct_gpu)
            cleanup.callback(physx.set_tensor_device_ordinal, physx.get_tensor_device_ordinal())
            physx.set_tensor_device_ordinal(0 if direct_gpu else -1)
            name = "physx"
        manager = PhysicsManager.get_instance()
        assert manager.switch_physics_engine(name)
        manager.setup(delta_time=configuration.timing.physics_dt)
        cleanup.callback(manager.invalidate)
        assert manager.initialize(context.stage_pointer, context.stage_id)
        assert manager.step() == 1  # Exercise reset after the first integrated CPU step.
        yield context, Articulation(make_physics_context(), root), manager, configuration


def _drive_override(**properties: float) -> PolicyEnvConfig:
    """Build a configuration with gains and an effort limit distinct from the fixture's."""
    return PolicyEnvConfig(
        {
            "scene": {
                "robot": {
                    "actuators": {
                        "slide": {
                            "joint_names_expr": ["Slide"],
                            "stiffness": 77.0,
                            "damping": 9.0,
                            "joint_effort_limit": 123.0,
                            **properties,
                        }
                    }
                }
            }
        }
    )


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_configure_stage_applies_drive_overrides(backend: Backend) -> None:
    """A stage takes armature and velocity-limit overrides in the attributes the physics parsers read."""
    assert physx.activate()
    with closing(make_usd_context(backend)) as context:
        # Legacy joint attributes: the parsers ignore the armature, and read the velocity limit only as a fallback.
        scene = _SCENE.replace(
            '"PhysicsDriveAPI:linear"',
            '"PhysicsDriveAPI:linear", "PhysxJointAPI"',
        ).replace(
            "uniform token physics:axis",
            "float physxJoint:armature = 1\n"
            "            float physxJoint:maxJointVelocity = 6\n"
            "            uniform token physics:axis",
        )
        context.create_from_string(scene)
        robot = Articulation(context, "/Parent/Robot")
        np.testing.assert_allclose(robot.get_dof_armatures().numpy(), [[0.0]])
        np.testing.assert_allclose(robot.get_dof_max_velocities().numpy(), [[6.0]])
        configure_articulation(robot, _drive_override(armature=0.25, joint_velocity_limit=3.0))
        np.testing.assert_allclose(robot.get_dof_armatures().numpy(), [[0.25]])
        np.testing.assert_allclose(robot.get_dof_max_velocities().numpy(), [[3.0]])
        joint = "/Parent/Robot/Slide"
        np.testing.assert_allclose(context.read(joint, "newton:armature").numpy().reshape(-1), [0.25])
        np.testing.assert_allclose(context.read(joint, "newton:velocityLimit").numpy().reshape(-1), [3.0])
        # The finite Newton limit wins over the legacy limit, which keeps its value.
        np.testing.assert_allclose(context.read(joint, "physxJoint:maxJointVelocity").numpy().reshape(-1), [6.0])
        np.testing.assert_allclose(context.read(joint, "physxJoint:armature").numpy().reshape(-1), [1.0])
        stiffness, damping = robot.get_dof_gains()
        np.testing.assert_allclose(stiffness.numpy(), [[77.0]])
        np.testing.assert_allclose(damping.numpy(), [[9.0]])
        np.testing.assert_allclose(robot.get_dof_max_efforts().numpy(), [[123.0]])


# An OVStage stage does not serve the attributes of an API schema that is applied after import, so the Client gain
# getter fails on the joint without a drive.
_PARTLY_DRIVEN_ROBOT = (
    SIMULATION_STAGE_HEADER + """def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsPrismaticJoint "Driven" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {
        rel physics:body0 = </Robot/Base>
        rel physics:body1 = </Robot/Link>
        float drive:linear:physics:stiffness = 100
        float drive:linear:physics:damping = 20
    }
    def PhysicsPrismaticJoint "Undriven" {
        rel physics:body0 = </Robot/Link>
        rel physics:body1 = </Robot/End>
    }
}
"""
)


def test_configure_stage_reads_gains_before_writing_them() -> None:
    """Setting gains records the gains of every joint, so a joint that cannot report them must fail the call first."""
    actuators = {
        "driven": {"joint_names_expr": ["Driven"], "stiffness": 7.0, "damping": 3.0},
        "undriven": {"joint_names_expr": ["Undriven"], "stiffness": None, "damping": None},
    }
    assert physx.activate()
    with closing(make_usd_context(Backend.OVSTAGE)) as context:
        context.create_from_string(_PARTLY_DRIVEN_ROBOT)
        robot = Articulation(context, "/Robot")
        driven = Prim(context, "/Robot/Driven")
        with pytest.raises(StatusError, match="Attribute not found"):
            configure_articulation(robot, PolicyEnvConfig({"scene": {"robot": {"actuators": actuators}}}))
        for name, expected in (("stiffness", 100.0), ("damping", 20.0)):
            value = driven.get_attribute_values(f"drive:linear:physics:{name}").numpy()
            np.testing.assert_allclose(value, [[expected]], err_msg=name)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_configure_live_armature_reaches_the_solver(engine: str) -> None:
    """Apply armature on both solvers and velocity limits on the solver that supports them."""
    with _simulation(engine) as (_, robot, _, _):
        limit = {"joint_velocity_limit": 2.0} if engine == "physx" else {}
        configure_articulation(robot, _drive_override(armature=0.4, **limit))
        np.testing.assert_allclose(robot.get_dof_armatures().numpy(), [[0.4]])
        if limit:
            np.testing.assert_allclose(robot.get_dof_max_velocities().numpy(), [[2.0]])


def test_configure_live_newton_rejects_unsupported_limits_before_writing() -> None:
    """An unavailable velocity-limit column must not leave earlier joint properties changed."""
    with _simulation("newton") as (_, robot, _, _):

        def read_properties() -> tuple:
            return (*robot.get_dof_gains(), robot.get_dof_armatures(), robot.get_dof_max_efforts())

        before = [value.numpy().copy() for value in read_properties()]
        with pytest.raises(StatusError, match="dof-max-velocities"):
            configure_articulation(robot, _drive_override(armature=0.4, joint_velocity_limit=2.0))
        for expected, current in zip(before, read_properties(), strict=True):
            np.testing.assert_array_equal(current.numpy(), expected)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_decimated_control_reset_and_transform_publication(engine: str) -> None:
    """Exercise real drives/efforts, held targets, fresh CPU state, and published reset poses.

    Args:
        engine: Physics provider under test.
    """
    with (
        _simulation(engine) as (context, robot, manager, configuration),
        ExitStack() as cleanup,
    ):
        adapter = ArticulationPolicyAdapter(robot)
        binding = bind_policy(
            PolicyBinding((Term("joint_pos", 1, ("Slide",)),), (Term("joint_position", 1, ("Slide",)),)),
            robot_joint_space=adapter.joint_names,
        )
        model = Model([0.3])
        controller = IsaacLabPolicyController(model, binding, robot_spec=adapter.robot_spec)
        cleanup.callback(controller.close)
        controller.reset(estimated_state=adapter.read(), t=0.0)
        timing = configuration.timing
        for tick in range(200):
            state = adapter.read()
            if tick % timing.decimation == 0:
                desired = controller.forward(estimated_state=state, setpoint_state=None, t=tick * timing.physics_dt)
                assert desired is not None
            adapter.apply(desired)
            assert manager.step() == 1
        assert model.calls == 50
        assert controller.fault.numpy()[0] == 0
        np.testing.assert_allclose(adapter.read().joints.positions.numpy(), [0.3], atol=0.01)

        for position in (0.1, -0.2, 0.1):
            robot.set_attribute_values(
                "dof-positions",
                wp.array([[position]], dtype=wp.float32, device="cpu"),
            )
            wp.synchronize()
            # No step between reset and publication: stale FK must not pass by
            # comparing two stale representations of the same state.
            if engine == "physx":
                assert manager.publish_transforms_to_stage()
            np.testing.assert_allclose(adapter.read().joints.positions.numpy(), [position], atol=1e-6)
            poses = robot.get_attribute_values("link-transforms").numpy()[0]
            np.testing.assert_allclose(
                poses[robot.link_names.index("Link"), :3], [0.3 + position, -0.2, 0.5], atol=2e-6
            )

        for velocity in (0.2, -0.4, 0.0):
            robot.set_dof_velocities(wp.array([[velocity]], dtype=wp.float32, device="cpu"))
            velocities = robot.get_attribute_values("link-velocities").numpy()
            index = robot.link_names.index("Link")
            np.testing.assert_allclose(velocities[0, index, :3], [velocity, 0, 0], atol=2e-6)
            np.testing.assert_allclose(velocities[0, index, 3:], [0, 0, 0], atol=2e-6)


@pytest.mark.parametrize("engine", ["physx"])
def test_immediate_reset_pose_publication(engine: str) -> None:
    """Direct-manager publication is a PhysX capability; Newton uses scheduled publication.

    Args:
        engine: Physics provider with a direct publication callback.
    """
    with _simulation(engine) as (context, robot, manager, _):
        for position in (0.1, -0.2, 0.1):
            robot.set_dof_positions(wp.array([[position]], dtype=wp.float32, device="cpu"))
            assert manager.publish_transforms_to_stage()
            poses = robot.get_attribute_values("link-transforms").numpy()[0]
            matrices = (
                Xform(context, [f"/Parent/Robot/{name}" for name in robot.link_names])
                .get_attribute_values("omni:fabric:worldMatrix")
                .numpy()
                .reshape((-1, 4, 4))
            )
            np.testing.assert_allclose(matrices[:, 3, :3], poses[:, :3], atol=2e-6)
            np.testing.assert_allclose(
                poses[robot.link_names.index("Link"), :3], [0.3 + position, -0.2, 0.5], atol=2e-6
            )
            visual = Xform(context, "/Parent/Robot/Link/Visual").get_attribute_values("omni:fabric:worldMatrix")
            np.testing.assert_allclose(visual.numpy().reshape(4, 4)[3, :3], [0.35 + position, -0.2, 0.5], atol=2e-6)
            for matrix, pose in zip(matrices, poses, strict=True):
                rotation = np.asarray(wp.quat_to_matrix(wp.quat(*pose[3:]))).reshape(3, 3)
                np.testing.assert_allclose(matrix[:3, :3], rotation.T, atol=2e-6)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_root_velocity_reset_is_respected_by_next_step(engine: str) -> None:
    """Moving and stopping a floating root must affect the next integrated pose.

    Args:
        engine: Physics provider under test.
    """
    with _simulation(engine, floating=True) as (_, robot, manager, _):
        zero = wp.zeros((1, 6), dtype=wp.float32, device="cpu")

        def position() -> np.ndarray:
            return robot.get_attribute_values("root-transforms").numpy()[0, :3].copy()

        configuration = PolicyEnvConfig({"scene": {"robot": {"init_state": {"lin_vel": [1.2, 0, 0]}}}})
        # Missing root pose preserves application placement; nonzero exported
        # velocity must survive reset and reach the next physics integration.
        placed = position()
        reset_articulation(robot, configuration)
        wp.synchronize()
        origin = position()
        np.testing.assert_allclose(origin, placed, atol=2e-6)
        assert manager.step(steps=5) == 5
        np.testing.assert_allclose(position() - origin, [0.03, 0, 0], atol=2e-5)
        robot.set_attribute_values("root-velocities", zero)
        stopped = position()
        assert manager.step(steps=5) == 5
        np.testing.assert_allclose(position(), stopped, atol=2e-5)


@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_exported_reset_restores_live_state_and_clears_drive_commands(engine: str) -> None:
    """Exercise every shared reset write against both CPU backends, including stale commands.

    Args:
        engine: Physics provider under test.
    """
    with _simulation(engine, floating=True, scene=_SPARSE_SCENE) as (_, robot, manager, _):
        names = tuple(robot.dof_names)
        positions = [0.1 * (index + 1) for index in range(len(names))]
        velocities = [-0.2 * (index + 1) for index in range(len(names))]
        initial = {
            "pos": [0.4, -0.6, 0.8],
            "rot": [0.0, 0.0, np.sin(0.15), np.cos(0.15)],
            "lin_vel": [0.1, -0.2, 0.3],
            "ang_vel": [0.4, -0.5, 0.6],
            "joint_pos": dict(zip(names, positions, strict=True)),
            "joint_vel": dict(zip(names, velocities, strict=True)),
        }
        configuration = PolicyEnvConfig({"scene": {"humanoid": {"init_state": initial}}}, quaternion_order="xyzw")

        def array(values: list[float]) -> wp.array:
            return wp.array([values], dtype=wp.float32, device="cpu")

        robot.set_dof_positions(array([-0.5] * len(names)))
        robot.set_dof_velocities(array([0.7] * len(names)))
        robot.set_dof_position_targets(array([-0.4] * len(names)))
        robot.set_dof_velocity_targets(array([0.8] * len(names)))
        robot.set_dof_efforts(array([3.0] * len(names)))
        robot.set_world_poses(positions=array([2.0, 3.0, 4.0]))
        robot.set_velocities(linear_velocities=array([-0.7] * 3), angular_velocities=array([-0.9] * 3))

        reset_articulation(robot, configuration, entity_name="humanoid", reset_root_pose=True)

        for actual, expected in (
            (robot.get_dof_positions(), [positions]),
            (robot.get_dof_velocities(), [velocities]),
            (robot.get_dof_position_targets(), [positions]),
            (robot.get_dof_velocity_targets(), [[0.0] * len(names)]),
            (robot.get_dof_efforts(), [[0.0] * len(names)]),
        ):
            np.testing.assert_allclose(actual.numpy(), expected, atol=2e-6)
        root_position, root_orientation = robot.get_world_poses(rotation_format="xyzw")
        linear, angular = robot.get_velocities()
        for actual, key in (
            (root_position, "pos"),
            (root_orientation, "rot"),
            (linear, "lin_vel"),
            (angular, "ang_vel"),
        ):
            np.testing.assert_allclose(actual.numpy(), [initial[key]], atol=2e-6)
        assert manager.step() == 1
        assert np.isfinite(ArticulationPolicyAdapter(robot).read().joints.data_array.numpy()).all()
        np.testing.assert_allclose(robot.get_dof_velocity_targets().numpy(), 0.0, atol=1e-7)
        np.testing.assert_allclose(robot.get_dof_efforts().numpy(), 0.0, atol=1e-7)


@pytest.mark.parametrize("engine", ["physx", "newton"])
@pytest.mark.parametrize(
    "field,invalid",
    [
        ("joint_pos", 1e100),
        ("joint_vel", {".*": -1e100}),
        ("pos", [0, 1e100, 0]),
        ("lin_vel", [1e100, 0, 0]),
        ("ang_vel", [0, 0, -1e100]),
    ],
)
def test_reset_rejects_float32_overflow_before_writing_state(engine: str, field: str, invalid: object) -> None:
    """A bad reset buffer must not change joints, drives, or root state in either solver."""
    with _simulation(engine, floating=True) as (_, robot, _, _):
        getters = (
            robot.get_dof_positions,
            robot.get_dof_velocities,
            robot.get_dof_position_targets,
            robot.get_dof_velocity_targets,
            robot.get_dof_efforts,
            lambda: robot.get_attribute_values("root-transforms"),
            lambda: robot.get_attribute_values("root-velocities"),
        )
        before = [getter().numpy().copy() for getter in getters]
        initial = {"joint_pos": 0.125, "lin_vel": [0.1, 0.2, 0.3], field: invalid}
        configuration = PolicyEnvConfig({"scene": {"robot": {"init_state": initial}}})
        with pytest.raises(ValueError, match=rf"{field}.*finite float32"):
            reset_articulation(robot, configuration, reset_root_pose=True)
        for getter, expected in zip(getters, before, strict=True):
            np.testing.assert_array_equal(getter().numpy(), expected)


@pytest.mark.parametrize("reset_root_pose", [False, True])
def test_reset_requires_named_entity_without_changing_legacy_accessors(reset_root_pose: bool) -> None:
    """Reset rejects a misspelled entity even when the optional pose accessor does not."""
    with _simulation("physx", floating=True) as (_, robot, _, cfg):
        with pytest.raises(ValueError, match=r"scene\.robto"):
            reset_articulation(robot, cfg, entity_name="robto", reset_root_pose=reset_root_pose)


@pytest.mark.parametrize("engine", ["physx", "newton"])
@pytest.mark.parametrize("floating", [False, True])
@pytest.mark.parametrize("exported_pose", [False, True])
def test_reset_preserves_application_placement_by_default(engine: str, floating: bool, exported_pose: bool) -> None:
    """Keep fixed anchors and floating roots at application placement, even with an exported pose."""
    with _simulation(engine, floating=floating) as (_, robot, manager, _):
        initial = {"pos": [0, 0, 0], "rot": [0, 0, 1, 0]} if exported_pose else {}
        configuration = PolicyEnvConfig({"scene": {"robot": {"init_state": initial}}}, quaternion_order="xyzw")
        robot.set_world_poses(
            orientations=wp.array([[0, 0, np.sin(0.2), np.cos(0.2)]], dtype=wp.float32, device="cpu"),
            rotation_format="xyzw",
        )
        before = tuple(value.numpy().copy() for value in robot.get_world_poses(rotation_format="xyzw"))
        np.testing.assert_allclose(before[0], [[0.3, -0.2, 0.5]], atol=2e-6)
        reset_articulation(robot, configuration)
        for stepped in (False, True):
            if stepped:
                assert manager.step() == 1
            for actual, expected in zip(robot.get_world_poses(rotation_format="xyzw"), before, strict=True):
                np.testing.assert_allclose(actual.numpy(), expected, atol=2e-6)


@pytest.mark.parametrize("engine", ["physx", "newton"])
@pytest.mark.parametrize("floating", [False, True])
@pytest.mark.parametrize("configured", [(), ("pos",), ("rot",), ("pos", "rot")])
def test_explicit_root_pose_reset_preserves_unconfigured_components(
    engine: str, floating: bool, configured: tuple[str, ...]
) -> None:
    """Apply only explicitly exported world-pose components, including fixed-base anchors."""
    with _simulation(engine, floating=floating) as (_, robot, manager, _):
        initial = {
            key: value
            for key, value in {"pos": [0.4, -0.6, 0.8], "rot": [0, 0, np.sin(0.15), np.cos(0.15)]}.items()
            if key in configured
        }
        configuration = PolicyEnvConfig({"scene": {"robot": {"init_state": initial}}}, quaternion_order="xyzw")
        robot.set_world_poses(
            orientations=wp.array([[0, 0, np.sin(0.2), np.cos(0.2)]], dtype=wp.float32, device="cpu"),
            rotation_format="xyzw",
        )
        before = tuple(value.numpy().copy() for value in robot.get_world_poses(rotation_format="xyzw"))
        expected = tuple(
            [initial[key]] if key in initial else value for key, value in zip(("pos", "rot"), before, strict=True)
        )
        reset_articulation(robot, configuration, reset_root_pose=True)
        for stepped in (False, True):
            if stepped:
                assert manager.step() == 1
            for actual, value in zip(robot.get_world_poses(rotation_format="xyzw"), expected, strict=True):
                np.testing.assert_allclose(actual.numpy(), value, atol=2e-6)


@pytest.mark.parametrize(
    ("engine", "device"),
    [
        ("physx", "cpu"),
        ("newton", "cpu"),
        pytest.param(
            "physx", "cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
        ),
    ],
)
def test_sparse_unordered_commands_preserve_uncommanded_targets(engine: str, device: str) -> None:
    """Command joints C and A, in that order, while B keeps the target the application authored.

    Args:
        engine: Physics provider under test.
        device: Device of the adapter, policy, and physics tensors; CUDA uses PhysX DirectGPU.
    """
    with (
        _simulation(engine, scene=_SPARSE_SCENE, direct_gpu=device != "cpu") as (_, robot, manager, configuration),
        ExitStack() as cleanup,
    ):
        adapter = ArticulationPolicyAdapter(robot, device=device)
        names = adapter.joint_names
        assert sorted(names) == ["SlideA", "SlideB", "SlideC"]
        held = np.zeros((1, len(names)), dtype=np.float32)
        held[0, names.index("SlideB")] = 0.2
        robot.set_dof_position_targets(wp.array(held, dtype=wp.float32, device=device))
        binding = bind_policy(
            PolicyBinding((Term("joint_pos", 3, names),), (Term("joint_position", 2, ("SlideC", "SlideA")),)),
            robot_joint_space=names,
            device=device,
        )
        controller = IsaacLabPolicyController(Model([0.3, -0.1], device), binding, robot_spec=adapter.robot_spec)
        cleanup.callback(controller.close)
        controller.reset(estimated_state=adapter.read(), t=0.0)
        timing = configuration.timing
        for tick in range(200):
            state = adapter.read()
            if tick % timing.decimation == 0:
                desired = controller.forward(estimated_state=state, setpoint_state=None, t=tick * timing.physics_dt)
                assert desired is not None
            adapter.apply(desired)
            assert manager.step() == 1
        positions = dict(zip(names, adapter.read().joints.positions.numpy(), strict=True))
        np.testing.assert_allclose(
            [positions["SlideA"], positions["SlideB"], positions["SlideC"]], [-0.1, 0.2, 0.3], atol=0.01
        )


@pytest.mark.parametrize(
    ("engine", "device"),
    [
        ("physx", "cpu"),
        ("newton", "cpu"),
        pytest.param(
            "physx", "cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
        ),
    ],
)
def test_batched_adapter_keeps_input_order_for_robots_with_their_own_context_handles(engine: str, device: str) -> None:
    """Read and command live robots whose input order differs from their path order.

    Args:
        engine: Physics provider under test.
        device: Device of the adapter's state and commands. A CUDA device simulates on PhysX DirectGPU.
    """
    offsets = {"Robot": 0.0, "Alpha": 1.0, "Zulu": 2.0}
    # Neither the order the scene authors the robots in nor the order of their paths.
    order = ("Zulu", "Robot", "Alpha")
    with _simulation(engine, scene=_robots_scene(offsets), direct_gpu=device != "cpu") as (
        _,
        robot,
        manager,
        configuration,
    ):
        root = robot.paths[0]
        # Each articulation holds its own handle to the simulation, as the single-robot fixture does.
        robots = [
            Articulation(make_physics_context(), root.replace("/Parent/Robot", f"/Parent/{name}")) for name in order
        ]
        for index, single in enumerate(robots):
            single.set_dof_positions(wp.array([[0.1 * (index + 1)]], dtype=wp.float32, device=device))
        adapter = BatchedArticulationPolicyAdapter(robots, device=device)
        states = adapter.read()
        np.testing.assert_allclose([state.joints.positions.numpy()[0] for state in states], [0.1, 0.2, 0.3], atol=1e-6)
        # The fixture's parent sits at y = -0.2, so the lateral position names the robot behind each row.
        np.testing.assert_allclose(
            [state.sites.position_data.numpy()[0, 1] for state in states],
            [offsets[name] - 0.2 for name in order],
            atol=1e-5,
        )

        targets = (-0.3, 0.05, 0.3)
        mask = wp.array([[True], [False], [False]], dtype=wp.bool, device="cpu")
        adapter.apply(
            [
                RobotState(
                    robot_spec=adapter.robot_spec,
                    joints=JointState(
                        list(adapter.joint_names), wp.array([[target], [0], [0]], dtype=wp.float32, device=device), mask
                    ),
                )
                for target in targets
            ]
        )
        for single, target in zip(robots, targets, strict=True):
            np.testing.assert_allclose(single.get_dof_position_targets().numpy(), [[target]], atol=1e-6)
        for _ in range(200):
            assert manager.step() == 1
        for single, target in zip(robots, targets, strict=True):
            np.testing.assert_allclose(single.get_dof_positions().numpy(), [[target]], atol=0.01)
        # Snapshots taken before the writes and steps are unchanged.
        np.testing.assert_allclose([state.joints.positions.numpy()[0] for state in states], [0.1, 0.2, 0.3], atol=1e-6)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_policy_loop_drives_directgpu_robots_through_both_adapters() -> None:
    """Keep the loop on one CUDA device: DirectGPU state in, policy targets out, for one robot and for a group."""
    offsets = {"Robot": 0.0, "Alpha": 1.0, "Zulu": 2.0}
    targets = {"Zulu": 0.3, "Robot": -0.2, "Alpha": 0.1}
    with (
        _simulation("physx", scene=_robots_scene(offsets), direct_gpu=True) as (_, robot, manager, configuration),
        ExitStack() as cleanup,
    ):
        root = robot.paths[0]
        robots = {
            name: Articulation(make_physics_context(), root.replace("/Parent/Robot", f"/Parent/{name}"))
            for name in targets
        }
        # One robot uses the single-robot adapter; the other two share a grouped read and write.
        single = ArticulationPolicyAdapter(robots["Zulu"], device="cuda:0")
        group = BatchedArticulationPolicyAdapter([robots["Robot"], robots["Alpha"]], device="cuda:0")
        names = single.joint_names
        binding = bind_policy(
            PolicyBinding((Term("joint_pos", 1, names),), (Term("joint_position", 1, names),)),
            robot_joint_space=names,
            device="cuda:0",
        )
        controllers = {}
        for name, target in targets.items():
            controllers[name] = IsaacLabPolicyController(
                Model([target], "cuda:0"), binding, robot_spec=single.robot_spec
            )
            cleanup.callback(controllers[name].close)
        controllers["Zulu"].reset(estimated_state=single.read(), setpoint_state=None, t=0.0)
        for name, state in zip(("Robot", "Alpha"), group.read(), strict=True):
            controllers[name].reset(estimated_state=state, setpoint_state=None, t=0.0)
        timing = configuration.timing
        for tick in range(200):
            if tick % timing.decimation == 0:
                time = tick * timing.physics_dt
                state = single.read()
                assert state.joints.data_array.device.is_cuda and state.sites.position_data.device.is_cuda
                single.apply(controllers["Zulu"].forward(estimated_state=state, setpoint_state=None, t=time))
                states = group.read()
                group.apply(
                    [
                        controllers[name].forward(estimated_state=state, setpoint_state=None, t=time)
                        for name, state in zip(("Robot", "Alpha"), states, strict=True)
                    ]
                )
            assert manager.step() == 1
        np.testing.assert_allclose(single.read().joints.positions.numpy(), [targets["Zulu"]], atol=0.01)
        np.testing.assert_allclose(
            [state.joints.positions.numpy()[0] for state in group.read()],
            [targets["Robot"], targets["Alpha"]],
            atol=0.01,
        )
        # The lateral position names the robot behind each row: the parent sits at y = -0.2.
        np.testing.assert_allclose(
            [state.sites.position_data.numpy()[0, 1] for state in group.read()],
            [offsets["Robot"] - 0.2, offsets["Alpha"] - 0.2],
            atol=1e-4,
        )


def test_simulation_restores_the_tensor_device_ordinal_and_readback_suppression() -> None:
    """The CPU tensor declaration and readback are scoped to the PhysX simulation that needs them."""
    original_ordinal = physx.get_tensor_device_ordinal()
    original_readback = physx.get_suppress_readback()
    physx.set_tensor_device_ordinal(0)
    physx.set_suppress_readback(True)
    try:
        with _simulation("physx"):
            assert physx.get_tensor_device_ordinal() == -1
            assert not physx.get_suppress_readback()
        assert physx.get_tensor_device_ordinal() == 0
        assert physx.get_suppress_readback()
    finally:
        physx.set_tensor_device_ordinal(original_ordinal)
        physx.set_suppress_readback(original_readback)
