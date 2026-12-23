# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Demonstrate a policy control step with a generated model and a live articulation."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import hashlib
import tempfile
from contextlib import ExitStack
from pathlib import Path

import numpy as np
import onnx
from isaacsim.client.prims.physics import Articulation
from isaacsim.context.local import make_local_context
from isaacsim.context.physics import make_physics_context
from isaacsim.physics.manager import PhysicsManager
from isaacsim.physics_engines import physx

# A two-joint slider robot on CPU PhysX stands in for a robot asset that a real deployment downloads.
SCENE = (
    """#usda 1.0
(metersPerUnit = 1; upAxis = "Z")
def PhysicsScene "Physics" (prepend apiSchemas = ["PhysxSceneAPI"]) {
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
    float physics:gravityMagnitude = 0
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def Cube "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
        double size = 0.1
        float physics:mass = 1
    }
    def PhysicsFixedJoint "Anchor" {
        rel physics:body1 = </Robot/Base>
    }
"""
    + "".join(f"""
    def Cube "Link_{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
        double size = 0.1
        float physics:mass = 1
        double3 xformOp:translate = (0, {y}, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def PhysicsPrismaticJoint "joint_{name}" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {{
        rel physics:body0 = </Robot/Base>
        rel physics:body1 = </Robot/Link_{name}>
        point3f physics:localPos0 = (0, {y}, 0)
        uniform token physics:axis = "X"
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
        float drive:linear:physics:stiffness = 100
        float drive:linear:physics:damping = 20
        float drive:linear:physics:maxForce = 100
    }}""" for name, y in (("a", 0.3), ("b", -0.3)))
    + "\n}\n"
)

# The exported IO descriptor: velocity command, relative joint positions, and last action in; joint positions out.
DESCRIPTOR = """
observations:
  policy:
  - {name: generated_commands, full_path: isaaclab.envs.mdp.observations.generated_commands, shape: [3]}
  - {name: joint_pos_rel, full_path: isaaclab.envs.mdp.observations.joint_pos_rel, shape: [2],
     joint_names: [joint_a, joint_b], joint_pos_offsets: [0.0, 0.0]}
  - {name: last_action, full_path: isaaclab.envs.mdp.observations.last_action, shape: [2]}
actions:
- {name: joint_position_action, full_path: isaaclab.envs.mdp.actions.joint_actions.JointPositionAction,
   shape: [2], joint_names: [joint_a, joint_b], scale: 0.5, offset: [0.0, 0.0]}
"""
ENV = "sim: {dt: 0.005}\ndecimation: 4\n"


def write_model(path: Path) -> None:
    """Write model actions ``tanh(vx)`` and ``tanh(-vx)`` before descriptor scaling."""
    helper = onnx.helper
    weights = np.zeros((7, 2), dtype=np.float32)
    weights[0] = [1.0, -1.0]
    graph = helper.make_graph(
        [
            helper.make_node("MatMul", ["observations", "weight"], ["product"]),
            helper.make_node("Tanh", ["product"], ["actions"]),
        ],
        "policy",
        [helper.make_tensor_value_info("observations", onnx.TensorProto.FLOAT, [1, 7])],
        [helper.make_tensor_value_info("actions", onnx.TensorProto.FLOAT, [1, 2])],
        initializer=[onnx.numpy_helper.from_array(weights, "weight")],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], ir_version=9)
    path.write_bytes(model.SerializeToString())


with ExitStack() as cleanup:
    directory = Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
    model_path = directory / "policy.onnx"
    write_model(model_path)
    env_path = directory / "env.yaml"
    env_path.write_text(ENV, encoding="utf-8")
    descriptor_path = directory / "IO_descriptors.yaml"
    descriptor_path.write_text(DESCRIPTOR, encoding="utf-8")
    trusted_digest = hashlib.sha256(model_path.read_bytes()).hexdigest()

    stage = make_local_context()
    cleanup.callback(stage.close)
    stage.create_from_string(SCENE)
    stage.finalize()
    physx.set_suppress_readback(False)
    physx.set_tensor_device_ordinal(-1)
    manager = PhysicsManager.get_instance()
    assert manager.switch_physics_engine("physx")
    manager.setup(delta_time=0.005)
    cleanup.callback(manager.invalidate)
    assert manager.initialize(stage.stage_pointer, stage.stage_id)
    assert manager.step() == 1
    live_robot = Articulation(make_physics_context(), "/Robot")

    # [start-deploy]
    import warp as wp
    from isaacsim.robot_motion.policy import (
        ArticulationPolicyAdapter,
        IsaacLabPolicyController,
        PolicyArtifact,
        bind_policy,
        derive_binding,
        load_policy_model,
    )

    artifact = PolicyArtifact.from_files(
        model_path,
        env_path,
        descriptor_path,
        model_sha256=trusted_digest,
    )
    io = ArticulationPolicyAdapter(live_robot, device="cpu")
    binding = bind_policy(
        derive_binding(artifact.load_descriptor()),
        robot_joint_space=io.joint_names,
        device="cpu",
    )
    model = load_policy_model(artifact, binding, runtime="warp-nn")
    controller = IsaacLabPolicyController(model, binding, robot_spec=io.robot_spec)
    controller.reset(t=0.0)
    command = io.robot_spec.spatial_state(
        linear_velocities=wp.array([[0.5, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        angular_velocities=wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
        as_robot_state=True,
    )
    desired = controller.forward(estimated_state=io.read(), setpoint_state=command, t=0.0)
    if desired is not None:
        io.apply(desired)
    # [end-deploy]
    cleanup.callback(controller.close)
    assert desired is not None

    # Hold the targets while the drives settle, then check the joints reached 0.5 * tanh(+-0.5).
    for _ in range(200):
        io.apply(desired)
        assert manager.step() == 1
    expected = 0.5 * np.tanh([0.5, -0.5])
    np.testing.assert_allclose(io.read().joints.positions.numpy(), expected, atol=0.01)
