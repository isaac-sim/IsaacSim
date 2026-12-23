# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise non-destructive joint-axis friction authoring."""

from __future__ import annotations

import math
from contextlib import ExitStack, closing

import numpy as np
import pytest
from isaacsim.client.prims import Prim
from isaacsim.client.prims.physics import Articulation
from isaacsim.context.local import make_local_context
from isaacsim.context.physics import make_physics_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsManager
from isaacsim.physics_engines import physx
from isaacsim_test import SIMULATION_STAGE_HEADER

_HEADER = SIMULATION_STAGE_HEADER
_ROBOT = _HEADER + """def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsRevoluteJoint "Hinge" (
        prepend apiSchemas = ["PhysxJointAPI"]
    ) {
        rel physics:body0 = </Robot/Base>
        rel physics:body1 = </Robot/Link>
        float physxJoint:armature = 7
        float physxJoint:maxJointVelocity = 50
    }
    def PhysicsPrismaticJoint "Slide" (
        prepend apiSchemas = ["PhysxJointAPI"]
    ) {
        rel physics:body0 = </Robot/Link>
        rel physics:body1 = </Robot/End>
        float physxJoint:armature = 8
        float physxJoint:maxJointVelocity = 60
    }
}
"""


def _by_joint(robot: Articulation, per_joint: dict[str, float]) -> list[float]:
    """Order per-joint expectations by the articulation's reported DOF order.

    Args:
        robot: Stage-only articulation over the fixture.
        per_joint: Expected value keyed by joint prim name.

    Returns:
        One value per DOF, in the articulation's DOF order.
    """
    return [per_joint[name] for name in robot.dof_names]


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
@pytest.mark.parametrize("operation", ["read", "write"])
def test_axis_friction_preserves_legacy_joint_tuning(backend: Backend, operation: str) -> None:
    assert physx.activate()
    with closing(make_usd_context(backend)) as context:
        context.create_from_string(_ROBOT)
        robot = Articulation(context, "/Robot")
        joints = Prim(context, ["/Robot/Hinge", "/Robot/Slide"])
        # The physics parsers ignore the legacy armature and read the legacy velocity limit as a fallback.
        expected_armatures = [_by_joint(robot, {"Hinge": 0, "Slide": 0})]
        expected_velocities = [_by_joint(robot, {"Hinge": math.radians(50), "Slide": 60})]
        if operation == "read":
            for friction in robot.get_dof_friction_properties():
                np.testing.assert_array_equal(friction.numpy(), [[0, 0]])
            for axis in ("angular", "linear"):
                assert not joints.has_api("PhysxJointAxisAPI", instance_name=axis).numpy().any()
        else:
            frictions = [_by_joint(robot, {"Hinge": 1, "Slide": 2})]
            robot.set_dof_friction_properties(static_frictions=frictions)
            static, dynamic, viscous = robot.get_dof_friction_properties()
            np.testing.assert_array_equal(static.numpy(), frictions)
            np.testing.assert_array_equal(dynamic.numpy(), [[0.0, 0.0]])
            np.testing.assert_array_equal(viscous.numpy(), [[0.0, 0.0]])
        np.testing.assert_allclose(robot.get_dof_armatures().numpy(), expected_armatures)
        np.testing.assert_allclose(robot.get_dof_max_velocities().numpy(), expected_velocities)


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_friction_updates_mixed_axis_rows_without_overwriting_existing_tuning(backend: Backend) -> None:
    assert physx.activate()
    legacy = _ROBOT.replace("        float physxJoint:maxJointVelocity = 50\n", "")
    axis = _ROBOT.replace("/Robot/", "/AxisRobot/").replace('"Robot"', '"AxisRobot"')
    axis = axis.replace(
        'prepend apiSchemas = ["PhysxJointAPI"]',
        'prepend apiSchemas = ["PhysxJointAPI", "PhysxJointAxisAPI:angular"]',
        1,
    )
    axis = axis.replace(
        "        float physxJoint:armature = 7",
        "        float physxJoint:armature = 7\n"
        "        float physxJointAxis:angular:armature = 0\n"
        "        float physxJointAxis:angular:maxJointVelocity = 30\n"
        "        float physxJointAxis:angular:staticFrictionEffort = 3",
    )
    with closing(make_usd_context(backend)) as context:
        context.create_from_string(legacy + axis.removeprefix(_HEADER))
        robot = Articulation(context, ["/Robot", "/AxisRobot"])
        hinge = list(robot.dof_names).index("Hinge")
        static, _, _ = robot.get_dof_friction_properties(dof_indices=[hinge])
        np.testing.assert_array_equal(static.numpy(), [[0], [3]])
        robot.set_dof_friction_properties(dynamic_frictions=[[0], [1]], dof_indices=[hinge])
        static, dynamic, _ = robot.get_dof_friction_properties(dof_indices=[hinge])
        np.testing.assert_array_equal(static.numpy(), [[0], [3]])
        np.testing.assert_array_equal(dynamic.numpy(), [[0], [1]])
        second = Prim(context, "/AxisRobot/Hinge")
        if backend == Backend.OPENUSD:
            authored = context.export_to_string()
            assert authored.count("physxJointAxis:angular:armature") == 1
            assert authored.count("physxJointAxis:angular:maxJointVelocity") == 1
        assert second.get_attribute_values("physxJointAxis:angular:armature").numpy().item() == 0
        assert second.get_attribute_values("physxJointAxis:angular:maxJointVelocity").numpy().item() == 30
        assert (
            not Prim(context, ["/Robot/Slide", "/AxisRobot/Slide"])
            .has_api("PhysxJointAxisAPI", instance_name="linear")
            .numpy()
            .any()
        )


@pytest.mark.parametrize("set_friction", [False, True], ids=["baseline", "friction-edit"])
@pytest.mark.parametrize("canonical", [False, True], ids=["legacy", "canonical"])
def test_friction_preserves_effective_tuning_in_the_physx_solver(set_friction: bool, canonical: bool) -> None:
    # The stale legacy opinions differ from the canonical values on both angular and linear joints.
    scene = (
        _ROBOT.replace(
            'prepend apiSchemas = ["PhysxJointAPI"]',
            'prepend apiSchemas = ["PhysxJointAPI", "NewtonJointAPI"]',
        )
        .replace(
            "        float physxJoint:armature = 7",
            "        float physxJoint:armature = 7\n"
            "        float newton:armature = 0.4\n"
            "        float newton:velocityLimit = 30",
        )
        .replace(
            "        float physxJoint:armature = 8",
            "        float physxJoint:armature = 8\n"
            "        float newton:armature = 0.2\n"
            "        float newton:velocityLimit = 1.5",
        )
        if canonical
        else _ROBOT
    )
    scene += """
def PhysicsScene "Physics" (prepend apiSchemas = ["PhysxSceneAPI"]) {
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""
    assert physx.activate()
    with ExitStack() as cleanup:
        context = cleanup.enter_context(closing(make_local_context()))
        context.create_from_string(scene)
        if set_friction:
            Articulation(context, "/Robot").set_dof_friction_properties(static_frictions=1.0)
        context.finalize()
        physx.set_suppress_readback(False)
        cleanup.callback(physx.set_tensor_device_ordinal, physx.get_tensor_device_ordinal())
        physx.set_tensor_device_ordinal(-1)
        manager = PhysicsManager.get_instance()
        assert manager.switch_physics_engine("physx")
        manager.setup(delta_time=1 / 60)
        cleanup.callback(manager.invalidate)
        assert manager.initialize(context.stage_pointer, context.stage_id)
        robot = Articulation(make_physics_context(), "/Robot")
        armatures = {"Hinge": 0.4, "Slide": 0.2} if canonical else {"Hinge": 0.0, "Slide": 0.0}
        velocities = (
            {"Hinge": math.radians(30), "Slide": 1.5} if canonical else {"Hinge": math.radians(50), "Slide": 60.0}
        )
        np.testing.assert_allclose(robot.get_dof_armatures().numpy(), [_by_joint(robot, armatures)])
        np.testing.assert_allclose(robot.get_dof_max_velocities().numpy(), [_by_joint(robot, velocities)])
        np.testing.assert_array_equal(robot.get_dof_friction_properties()[0].numpy(), [[float(set_friction)] * 2])
