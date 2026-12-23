# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate Featherstone dynamics when body discovery and joint orders differ."""

from __future__ import annotations

import weakref
from pathlib import Path

import newton
import numpy as np
import pytest
import warp as wp
from isaacsim.physics_engines.newton.impl.featherstone import order_bodies_by_joint


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_featherstone_body_order(device: str) -> None:
    """Keep replicated accelerations independent of discovery order and translation."""
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA device unavailable")
    builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
    builder.add_custom_attribute(
        newton.ModelBuilder.CustomAttribute(
            name="test_body_identity", dtype=wp.int32, frequency=newton.Model.AttributeFrequency.BODY, default=-1
        )
    )
    bodies = {}
    # Deliberately interleave the two articulations and discover children first.
    for label, position, mass in (
        ("child1", (10.5, 0.0, 0.0), 2.0),
        ("root0", (0.0, 0.0, 0.0), 1.0),
        ("child0", (0.5, 0.0, 0.0), 2.0),
        ("root1", (10.0, 0.0, 0.0), 1.0),
    ):
        bodies[label] = builder.add_link(
            xform=wp.transform(position, wp.quat_identity()),
            mass=mass,
            inertia=wp.mat33(np.eye(3) / 3.0),
            label=label,
            custom_attributes={"test_body_identity": len(bodies)},
        )
    for index in range(2):
        root = bodies[f"root{index}"]
        child = bodies[f"child{index}"]
        fixed = builder.add_joint_fixed(-1, root, parent_xform=builder.body_q[root])
        revolute = builder.add_joint_revolute(
            root, child, axis=(0.0, 1.0, 0.0), child_xform=wp.transform((-0.5, 0.0, 0.0), wp.quat_identity())
        )
        builder.add_articulation([fixed, revolute])
    shape = builder.add_shape_sphere(bodies["child0"], radius=0.1, cfg=builder.ShapeConfig(density=0.0))
    builder.add_shape_sphere(-1, radius=0.1, cfg=builder.ShapeConfig(density=0.0))
    builder.add_custom_attribute(
        newton.ModelBuilder.CustomAttribute(
            name="test_body_reference",
            dtype=wp.int32,
            frequency=newton.Model.AttributeFrequency.SHAPE,
            references="body",
            default=-1,
            values={shape: bodies["child0"]},
        )
    )
    order_bodies_by_joint(builder)
    model = builder.finalize(device=device)
    solver = newton.solvers.SolverFeatherstone(model)
    state = model.state()
    next_state = model.state()
    control = model.control()
    control.joint_f.fill_(1.0)
    for _ in range(2):
        solver.step(state, next_state, control, None, 0.001)
        state, next_state = next_state, state
    # I = 1/3 + m r^2 = 5/6; alpha = torque/I = 1.2 rad/s^2.
    np.testing.assert_allclose(state.joint_qd.numpy(), [0.0024, 0.0024], rtol=1.0e-4)
    assert model.body_label == ["root0", "child0", "root1", "child1"]
    assert model.shape_body.numpy().tolist() == [1, -1]
    assert model.test_body_identity.numpy().tolist() == [1, 2, 3, 0]
    assert model.test_body_reference.numpy().tolist() == [1, -1]


def test_featherstone_releases_builder(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Release host builder storage before allocating runtime state buffers."""
    from common.usd_fixtures import populate_ovstage_from_usd_path
    from isaacsim.physics_engines.newton import FeatherstoneSolverConfig, NewtonConfig, register, unregister
    from isaacsim.physics_engines.newton.impl.newton_stage import NewtonStage
    from pxr import Usd, UsdGeom, UsdPhysics

    usd_stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(usd_stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(usd_stage, 1.0)
    body = UsdGeom.Cube.Define(usd_stage, "/body")
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    usd_path = tmp_path / "builder_lifetime.usda"
    usd_stage.GetRootLayer().Export(str(usd_path))
    config = NewtonConfig(device="cpu", solver=FeatherstoneSolverConfig())
    simulation_id = register(config, simulation_name="newton_builder_lifetime")
    try:
        ovstage, _ = populate_ovstage_from_usd_path(str(usd_path))
    finally:
        unregister(simulation_id)
    builder_refs: list[weakref.ReferenceType[newton.ModelBuilder]] = []
    original_init = newton.ModelBuilder.__init__
    original_state = newton.Model.state
    state_calls = []

    def record_builder(self: newton.ModelBuilder, *args: object, **kwargs: object) -> None:
        original_init(self, *args, **kwargs)
        builder_refs.append(weakref.ref(self))

    def check_state(self: newton.Model, *args: object, **kwargs: object) -> newton.State:
        assert builder_refs[-1]() is None, "host builder must be released before runtime allocation"
        state_calls.append(True)
        return original_state(self, *args, **kwargs)

    monkeypatch.setattr(newton.ModelBuilder, "__init__", record_builder)
    monkeypatch.setattr(newton.Model, "state", check_state)
    driver = NewtonStage(config)
    try:
        assert driver.initialize(ovstage)
        assert len(state_calls) == 2
    finally:
        driver.close()
        ovstage.destroy()
