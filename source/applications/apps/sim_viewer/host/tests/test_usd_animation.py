# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Authored USD timing and the native USD animation participant through the real simulation scheduler."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from isaacsim.application.host import NativeParticipant, PipelinePositions, World
from isaacsim.simulation import RationalRate
from isaacsim.usd.ovstage import UsdAnimation, UsdAnimationConfig, make_usd_animation
from pxr import Gf, Sdf, Usd, UsdGeom
from sim_viewer.scene import dynamic_viewport_spec, read_scene_metadata, root_layer

TIMING_FIELDS = ("startTimeCode", "endTimeCode", "timeCodesPerSecond", "framesPerSecond")
POSITIONS = PipelinePositions()


def make_animation(rate: RationalRate, start_time_seconds: float | None = None) -> UsdAnimation:
    """Create a USD animation participant.

    Args:
        rate: Sampling rate.
        start_time_seconds: Explicit start, or None for the stage's authored start.

    Returns:
        The participant.
    """
    config = UsdAnimationConfig()
    config.rate = rate
    config.start_time_seconds = start_time_seconds
    return make_usd_animation(config)


def simulation_stage() -> Usd.Stage:
    """Create an in-memory stage that a simulation accepts: Z-up, in meters and kilograms.

    Returns:
        The stage.
    """
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    return stage


@pytest.mark.parametrize("tcps,start", [(24, 0), (60, 120)])
@pytest.mark.parametrize("precision", [UsdGeom.XformOp.PrecisionFloat, UsdGeom.XformOp.PrecisionDouble])
def test_usd_animation_pause_resume_and_reset(tcps: int, start: int, precision: object) -> None:
    """Samples follow simulation seconds, including pauses, endpoint holds and fresh worlds."""
    stage = simulation_stage()
    stage.SetTimeCodesPerSecond(tcps)
    stage.SetStartTimeCode(start)
    stage.SetEndTimeCode(start + tcps)
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    translation = parent.AddTranslateOp(precision)
    translation.Set((-3, 0, 0), start)
    translation.Set((3, 0, 0), start + tcps)
    child = UsdGeom.Cube.Define(stage, "/Parent/Cube")
    rotation = child.AddRotateZOp(precision)
    rotation.Set(0, start)
    rotation.Set(90, start + tcps)
    scale = child.AddScaleOp(precision)
    scale.Set((1, 1, 1), start)
    scale.Set((2, 3, 4), start + tcps)
    orient = UsdGeom.Xform.Define(stage, "/Oriented").AddOrientOp(precision)
    quaternion = Gf.Quatf if precision == UsdGeom.XformOp.PrecisionFloat else Gf.Quatd
    orient.Set(quaternion(1, 0, 0, 0), start)
    orient.Set(quaternion(0, 0, 0, 1), start + tcps)
    text = stage.GetRootLayer().ExportToString()
    for _ in range(2):
        # The participant reads the authored start from the stage.
        usd_animation = make_animation(RationalRate(10))
        world = World.open(
            text,
            scene="animated",
            rate=RationalRate(10),
            participants=lambda: [
                NativeParticipant("usd_animation", usd_animation, POSITIONS.animation, simulation=True)
            ],
        )
        try:
            world.step_frame()
            assert np.asarray(world.published.read(["/Parent"], "xformOp:translate"))[0, 0] == pytest.approx(-3)
            # The first activation samples time zero; five more reach 0.5 s.
            for _ in range(6):
                world.step_simulation_frame()
            assert world.sim_time_ns == 600_000_000
            assert np.asarray(world.published.read(["/Parent"], "xformOp:translate"))[0, 0] == pytest.approx(0)
            assert np.asarray(world.published.read(["/Parent/Cube"], "xformOp:rotateZ")).item() == pytest.approx(45)
            expected = np.asarray(UsdGeom.Xformable(child).GetLocalTransformation(start + tcps / 2))
            np.testing.assert_allclose(
                np.asarray(world.published.read(["/Parent/Cube"], "omni:xform")).reshape(4, 4), expected, atol=1e-6
            )
            expected_orientation = np.asarray(
                UsdGeom.Xformable(stage.GetPrimAtPath("/Oriented")).GetLocalTransformation(start + tcps / 2)
            )
            np.testing.assert_allclose(
                np.asarray(world.published.read(["/Oriented"], "omni:xform")).reshape(4, 4),
                expected_orientation,
                atol=1e-6,
            )
            world.set_running(False)
            for _ in range(5):
                world.step_frame()
            assert world.sim_time_ns == 600_000_000
            assert np.asarray(world.published.read(["/Parent"], "xformOp:translate"))[0, 0] == pytest.approx(0)
            for _ in range(10):
                world.step_simulation_frame()
            assert np.asarray(world.published.read(["/Parent"], "xformOp:translate"))[0, 0] == pytest.approx(3)
        finally:
            world.close()


def test_unsimulated_dynamic_body_follows_animation() -> None:
    """A RigidBodyAPI without physics output does not freeze the authored animation."""
    from pxr import UsdPhysics

    stage = simulation_stage()
    cube = UsdGeom.Cube.Define(stage, "/Body")
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    op = cube.AddTranslateOp()
    op.Set((7, 0, 0))
    op.Set((-3, 0, 0), 0)
    op.Set((3, 0, 0), 24)
    usd_animation = make_animation(RationalRate(10))
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="dynamic",
        rate=RationalRate(10),
        participants=lambda: [NativeParticipant("usd_animation", usd_animation, POSITIONS.animation, simulation=True)],
    )
    try:
        world.step_frame()
        for _ in range(11):
            world.step_simulation_frame()
        assert np.asarray(world.published.read(["/Body"], "xformOp:translate"))[0, 0] == pytest.approx(3)
        matrix = np.eye(4)
        matrix[3, 0] = 3
        for attribute in ("omni:xform", "omni:fabric:worldMatrix"):
            np.testing.assert_allclose(np.asarray(world.published.read(["/Body"], attribute)).reshape(4, 4), matrix)
    finally:
        world.close()


@pytest.mark.parametrize("nested", [False, True])
@pytest.mark.parametrize("body_kind", [None, "dynamic", "kinematic", "disabled"])
def test_usd_animation_inside_shared_instances(tmp_path: Path, nested: bool, body_kind: str | None) -> None:
    """Sample shared prototype children, including rigid bodies that have no physics owner."""
    from pxr import UsdPhysics

    asset = Usd.Stage.CreateNew(str(tmp_path / "animated.usda"))
    UsdGeom.Xform.Define(asset, "/Model")
    cube = UsdGeom.Cube.Define(asset, "/Model/Cube")
    op = cube.AddTranslateOp()
    op.Set((7, 0, 0))
    op.Set((-3, 0, 0), 0)
    op.Set((3, 0, 0), 24)
    if body_kind is not None:
        body = UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        body.CreateKinematicEnabledAttr(body_kind == "kinematic")
        body.CreateRigidBodyEnabledAttr(body_kind != "disabled")
    asset.GetRootLayer().Save()
    reference = asset.GetRootLayer().identifier
    if nested:
        outer = Usd.Stage.CreateNew(str(tmp_path / "outer.usda"))
        UsdGeom.Xform.Define(outer, "/Model")
        inner = UsdGeom.Xform.Define(outer, "/Model/Nested")
        inner.GetPrim().GetReferences().AddReference(reference, "/Model")
        inner.GetPrim().SetInstanceable(True)
        rotation = inner.AddRotateZOp()
        rotation.Set(0, 0)
        rotation.Set(90, 24)
        outer.GetRootLayer().Save()
        reference = outer.GetRootLayer().identifier
    stage = simulation_stage()
    for name in ("A", "B"):
        instance = stage.DefinePrim(f"/{name}")
        instance.GetReferences().AddReference(reference, "/Model")
        instance.SetInstanceable(True)
    assert stage.GetPrimAtPath("/A").GetPrototype() == stage.GetPrimAtPath("/B").GetPrototype()
    usd_animation = make_animation(RationalRate(10))
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="instanced-animation",
        rate=RationalRate(10),
        participants=lambda: [NativeParticipant("usd_animation", usd_animation, POSITIONS.animation, simulation=True)],
    )
    try:
        prototype = world.local_context.read(["/A"], "_protoPath")[0]
        assert prototype == world.local_context.read(["/B"], "_protoPath")[0]
        if nested:
            inner_path = f"{prototype}/Nested"
            prototype = world.local_context.read([inner_path], "_protoPath")[0]
        path = f"{prototype}/Cube"
        world.step_frame()
        assert np.asarray(world.published.read([path], "xformOp:translate"))[0, 0] == pytest.approx(-3)
        for _ in range(6):
            world.step_simulation_frame()
        assert np.asarray(world.published.read([path], "xformOp:translate"))[0, 0] == pytest.approx(0)
        np.testing.assert_allclose(
            np.asarray(world.published.read([path], "omni:xform")).reshape(4, 4),
            np.asarray(cube.GetLocalTransformation(12)),
        )
        if nested:
            assert np.asarray(world.published.read([inner_path], "xformOp:rotateZ")).item() == pytest.approx(45)
            np.testing.assert_allclose(
                np.asarray(world.published.read([inner_path], "omni:xform")).reshape(4, 4),
                np.asarray(inner.GetLocalTransformation(12)),
                atol=1e-6,
            )
    finally:
        world.close()


@pytest.mark.parametrize("extension", ["usda", "usdc"])
@pytest.mark.parametrize("tcps,fps", [(120, 30), (60, None), (None, 48), (None, None)])
@pytest.mark.parametrize("reset", [False, True])
def test_wrapper_preserves_timing_and_sampled_poses(tmp_path: Path, extension, tcps, fps, reset) -> None:
    """Opening and rebuilding a wrapper retain authored timing and sample coordinates."""
    path = tmp_path / f"animated.{extension}"
    source = Usd.Stage.CreateNew(str(path))
    source.SetStartTimeCode(-12.5)
    source.SetEndTimeCode(107.5)
    if tcps is not None:
        source.SetTimeCodesPerSecond(tcps)
    if fps is not None:
        source.SetFramesPerSecond(fps)
    cube = UsdGeom.Cube.Define(source, "/Cube")
    op = cube.AddTranslateOp()
    op.Set((-3, 0, 0), -12.5)
    op.Set((3, 0, 0), 107.5)
    source.GetRootLayer().Save()
    original = path.read_bytes()
    specs = [dynamic_viewport_spec(7, (320, 240))] if reset else []
    wrapper = Sdf.Layer.CreateAnonymous("viewer.usda")
    assert wrapper.ImportFromString(root_layer(path, specs, read_scene_metadata(path)))
    composed = Usd.Stage.Open(wrapper)
    assert composed.GetStartTimeCode() == source.GetStartTimeCode()
    assert composed.GetEndTimeCode() == source.GetEndTimeCode()
    assert composed.GetTimeCodesPerSecond() == source.GetTimeCodesPerSecond()
    assert composed.GetFramesPerSecond() == source.GetFramesPerSecond()
    authored = {field for field in TIMING_FIELDS if source.GetRootLayer().pseudoRoot.HasInfo(field)}
    if "framesPerSecond" in authored:
        # USD animation reads the authored rate, so the wrapper authors the rate OpenUSD resolves from the FPS.
        authored.add("timeCodesPerSecond")
    assert {field for field in TIMING_FIELDS if wrapper.pseudoRoot.HasInfo(field)} == authored
    actual = composed.GetPrimAtPath("/Cube").GetAttribute("xformOp:translate")
    assert actual.GetTimeSamples() == op.GetAttr().GetTimeSamples()
    for time_code in (-12.5, 47.5, 107.5):
        assert actual.Get(time_code) == op.Get(time_code)
    assert path.read_bytes() == original


def test_wrapper_does_not_author_absent_timing(tmp_path: Path) -> None:
    """A static source retains unauthored timing metadata and USD fallback values."""
    path = tmp_path / "static.usda"
    source = Usd.Stage.CreateNew(str(path))
    UsdGeom.Cube.Define(source, "/Cube")
    source.GetRootLayer().Save()
    wrapper = Sdf.Layer.CreateAnonymous("viewer.usda")
    assert wrapper.ImportFromString(root_layer(path, [], read_scene_metadata(path)))
    assert all(not wrapper.pseudoRoot.HasInfo(field) for field in TIMING_FIELDS)


def test_usd_animation_samples_mesh_light_and_visibility() -> None:
    """Native population updates attributes beyond transforms at the authored time."""
    from pxr import UsdLux

    stage = simulation_stage()
    stage.SetTimeCodesPerSecond(48)
    stage.SetStartTimeCode(96)
    mesh = UsdGeom.Mesh.Define(stage, "/Mesh")
    mesh.CreateFaceVertexCountsAttr([3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
    points = mesh.CreatePointsAttr()
    points.Set([(0, 0, 0), (1, 0, 0), (0, 1, 0)], 96)
    points.Set([(0, 0, 2), (1, 0, 2), (0, 1, 2)], 144)
    visibility = mesh.CreateVisibilityAttr()
    visibility.Set("inherited", 96)
    visibility.Set("invisible", 120)
    light = UsdLux.SphereLight.Define(stage, "/Light")
    light.CreateIntensityAttr().Set(100, 96)
    light.GetIntensityAttr().Set(300, 144)
    # startTimeCode 96 at 48 time codes per second starts at 2 s.
    usd_animation = make_animation(RationalRate(10))
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="animated-properties",
        rate=RationalRate(10),
        participants=lambda: [NativeParticipant("usd_animation", usd_animation, POSITIONS.animation, simulation=True)],
    )
    try:
        world.step_frame()
        assert np.asarray(world.published.read(["/Light"], "inputs:intensity")).item() == pytest.approx(100)
        for _ in range(6):
            world.step_simulation_frame()
        np.testing.assert_allclose(
            np.asarray(world.published.read(["/Mesh"], "points")).reshape(-1, 3),
            [(0, 0, 1), (1, 0, 1), (0, 1, 1)],
        )
        assert world.published.read(["/Mesh"], "visibility") == ["invisible"]
        assert np.asarray(world.published.read(["/Light"], "inputs:intensity")).item() == pytest.approx(200)
    finally:
        world.close()


@pytest.mark.parametrize("animation", ["static", "body", "parent"])
@pytest.mark.parametrize("velocity", [0, 2])
def test_usd_animation_preserves_physx_motion(animation: str, velocity: int) -> None:
    """Publish physical body and descendant poses in the same frame despite authored animation."""
    import isaacsim.physics_engines.physx  # noqa: F401 - register the native backend
    from isaacsim.common.frames import frame_attribute
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from isaacsim.rendering import manager
    from isaacsim.rendering.lite import gl
    from pxr import UsdPhysics, UsdRender

    stage = simulation_stage()
    physics_scene = UsdPhysics.Scene.Define(stage, "/Physics")
    physics_scene.CreateGravityMagnitudeAttr(0)
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    body = UsdGeom.Cube.Define(stage, "/Parent/Body")
    child = UsdGeom.Cube.Define(stage, "/Parent/Body/Child")
    child.AddTranslateOp().Set((0, 3, 0))
    rigid = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    rigid.CreateVelocityAttr((velocity, 0, 0))
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1)
    translate = body.AddTranslateOp()
    translate.Set((0, 0, 0))
    if animation == "parent":
        translate = parent.AddTranslateOp()
    if animation != "static":
        translate.Set((0, 0, 0), 0)
        translate.Set((100, 0, 0), 24)
    color = body.CreateDisplayColorAttr()
    color.Set([(1, 0, 0)], 0)
    color.Set([(0, 0, 1)], 24)
    config = PhysicsConfig()
    config.engine = "physx"
    config.rate = RationalRate(10)
    usd_animation = make_animation(config.rate)
    camera = UsdGeom.Camera.Define(stage, "/Camera")
    camera.AddTranslateOp().Set((velocity * 0.4, 3, 10))
    variable = UsdRender.Var.Define(stage, "/Color")
    variable.CreateSourceNameAttr("LdrColor")
    product = UsdRender.Product.Define(stage, "/Product")
    product.CreateCameraRel().SetTargets([camera.GetPath()])
    depth = UsdRender.Var.Define(stage, "/Depth")
    depth.CreateSourceNameAttr("DistanceToImagePlaneSD")
    product.CreateOrderedVarsRel().SetTargets([variable.GetPath(), depth.GetPath()])
    product.CreateResolutionAttr(Gf.Vec2i(64, 48))
    renderer_config = manager.RendererConfig()
    renderer_config.provider_config = gl.GlConfig()
    renderer_config.render_products = ["/Product"]
    renderer_config.rate = config.rate
    renderer = manager.make_renderer(renderer_config)
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="physics-ownership",
        rate=config.rate,
        participants=lambda: [
            NativeParticipant("usd_animation", usd_animation, POSITIONS.animation, simulation=True),
            NativeParticipant("physics", make_physics(config), POSITIONS.physics, simulation=True),
            NativeParticipant("renderer", renderer, POSITIONS.renderer),
        ],
    )
    try:
        world.step_frame()
        for step in range(5):
            if step == 4:
                # The final simulation frame also resolves the pick at the depth image's center pixel.
                manager.request_pick(
                    world.local_context, "/Product", manager.PickRequest(1, 32 / 64, 24 / 48, 33 / 64, 25 / 48)
                )
            world.step_simulation_frame()
            matrices = np.asarray(
                world.published.read(["/Parent/Body", "/Parent/Body/Child"], "omni:fabric:worldMatrix")
            ).reshape(2, 4, 4)
            # Animation and physics use the same time, including the non-integrating time-zero activation.
            color = np.asarray(world.published.read(["/Parent/Body"], "primvars:displayColor")).reshape(-1)
            np.testing.assert_allclose(color, [1 - step / 10, 0, step / 10], atol=1e-6)
            if animation != "static":
                sampled_path = "/Parent" if animation == "parent" else "/Parent/Body"
                assert np.asarray(world.published.read([sampled_path], "xformOp:translate"))[0, 0] == pytest.approx(
                    step * 10
                )
            np.testing.assert_allclose(matrices[:, 3, 0], velocity * step / 10, atol=1e-4)
            np.testing.assert_allclose(matrices[:, 3, 1], [0, 3], atol=1e-4)
        assert manager.read_pick(world.local_context, "/Product").paths == ["/Parent/Body/Child"]
        depth_frame = world.published.read(["/Depth"], frame_attribute("/Product"))[1].numpy()[0]
        assert depth_frame[24, 32, 0] == pytest.approx(9, abs=0.02)
        world.set_running(False)
        for _ in range(3):
            world.step_frame()
        np.testing.assert_allclose(
            np.asarray(world.published.read(["/Parent/Body", "/Parent/Body/Child"], "omni:fabric:worldMatrix")).reshape(
                2, 4, 4
            ),
            matrices,
        )
        world.step_simulation_frame()
        resumed = np.asarray(
            world.published.read(["/Parent/Body", "/Parent/Body/Child"], "omni:fabric:worldMatrix")
        ).reshape(2, 4, 4)
        np.testing.assert_allclose(resumed[:, 3, 0], velocity * 0.5, atol=1e-4)
    finally:
        world.close()


@pytest.mark.parametrize("inherited", [False, True])
def test_kinematic_animation_drives_physics_contacts(inherited: bool) -> None:
    """Drive kinematic poses and contact velocities from animation, including animated ancestors and reset."""
    import isaacsim.physics_engines.physx  # noqa: F401 - register the native backend
    from isaacsim.client.prims.physics import RigidBody
    from isaacsim.context.physics import make_physics_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from pxr import UsdPhysics

    stage = simulation_stage()
    stage.SetTimeCodesPerSecond(60)
    UsdPhysics.Scene.Define(stage, "/Physics").CreateGravityMagnitudeAttr(0)
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    pusher = UsdGeom.Cube.Define(stage, "/Parent/Pusher")
    pusher.CreateSizeAttr(1)
    UsdPhysics.RigidBodyAPI.Apply(pusher.GetPrim()).CreateKinematicEnabledAttr(True)
    UsdPhysics.CollisionAPI.Apply(pusher.GetPrim())
    animated = parent if inherited else pusher
    translation = animated.AddTranslateOp()
    translation.Set((-3, 0, 0), 0)
    translation.Set((3, 0, 0), 120)
    rotation = animated.AddRotateZOp()
    rotation.Set(0, 0)
    rotation.Set(30, 120)
    child = UsdGeom.Xform.Define(stage, "/Parent/Pusher/Child")
    child.AddTranslateOp().Set((0, 2, 0))
    target = UsdGeom.Cube.Define(stage, "/Target")
    target.CreateSizeAttr(1)
    UsdPhysics.RigidBodyAPI.Apply(target.GetPrim())
    UsdPhysics.CollisionAPI.Apply(target.GetPrim())
    UsdPhysics.MassAPI.Apply(target.GetPrim()).CreateMassAttr(1)
    config = PhysicsConfig()
    config.engine = "physx"
    config.rate = RationalRate(60)
    paths = ["/Parent/Pusher", "/Parent/Pusher/Child", "/Target"]
    # Reopening the scene is the viewer's reset path. Neither targets nor the prior engine's actors may survive it.
    for _ in range(2):
        world = World.open(
            stage.GetRootLayer().ExportToString(),
            scene="kinematic-animation",
            rate=config.rate,
            participants=lambda: [
                NativeParticipant("usd_animation", make_animation(config.rate), POSITIONS.animation, simulation=True),
                NativeParticipant("physics", make_physics(config), POSITIONS.physics, simulation=True),
            ],
        )
        try:
            world.step_frame()
            initial = np.asarray(world.published.read(paths, "omni:fabric:worldMatrix")).reshape(3, 4, 4)
            np.testing.assert_allclose(initial[:, 3, 0], [-3, -3, 0], atol=1e-4)
            for frame in range(121):
                world.step_simulation_frame()
                if frame == 59:
                    paused = np.asarray(world.published.read(paths, "omni:fabric:worldMatrix")).reshape(3, 4, 4)
                    world.set_running(False)
                    for _ in range(3):
                        world.step_frame()
                    np.testing.assert_allclose(
                        np.asarray(world.published.read(paths, "omni:fabric:worldMatrix")).reshape(3, 4, 4), paused
                    )
            matrices = np.asarray(world.published.read(paths, "omni:fabric:worldMatrix")).reshape(3, 4, 4)
            np.testing.assert_allclose(matrices[0, 3, :3], [3, 0, 0], atol=1e-4)
            np.testing.assert_allclose(matrices[0, 0, :3], [np.cos(np.pi / 6), np.sin(np.pi / 6), 0], atol=1e-4)
            local = np.eye(4)
            local[3, 1] = 2
            np.testing.assert_allclose(matrices[1], local @ matrices[0], atol=1e-4)
            # The dynamic target has no authored motion: it must have been pushed by the moving collider.
            assert matrices[2, 3, 0] > 3.5
            pusher_view = RigidBody(make_physics_context(), "/Parent/Pusher")
            linear, angular = pusher_view.get_velocities()
            # A teleport produces no kinematic contact velocity; a target supplies translation and rotation rates.
            np.testing.assert_allclose(np.asarray(linear).reshape(3), [3, 0, 0], atol=1e-3)
            np.testing.assert_allclose(np.asarray(angular).reshape(3), [0, 0, np.pi / 12], atol=1e-3)
        finally:
            world.close()


@pytest.mark.parametrize("inherited", [False, True])
def test_kinematic_animation_resumes_after_disabled_endpoint(inherited: bool) -> None:
    """Apply the held animation endpoint when a kinematic body is re-enabled."""
    import isaacsim.physics_engines.physx  # noqa: F401 - register the native backend
    from isaacsim.client.prims.physics import RigidBody
    from isaacsim.context.physics import make_physics_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from pxr import UsdPhysics

    stage = simulation_stage()
    stage.SetTimeCodesPerSecond(60)
    UsdPhysics.Scene.Define(stage, "/Physics").CreateGravityMagnitudeAttr(0)
    parent = UsdGeom.Xform.Define(stage, "/Parent")
    cube = UsdGeom.Cube.Define(stage, "/Parent/Body")
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim()).CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1)
    animated = parent if inherited else cube
    translation = animated.AddTranslateOp()
    translation.Set((0, 0, 0), 0)
    translation.Set((6, 0, 0), 60)
    config = PhysicsConfig()
    config.engine = "physx"
    config.rate = RationalRate(10)
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="disabled-kinematic-animation",
        rate=config.rate,
        participants=lambda: [
            NativeParticipant("usd_animation", make_animation(config.rate), POSITIONS.animation, simulation=True),
            NativeParticipant("physics", make_physics(config), POSITIONS.physics, simulation=True),
        ],
    )
    try:
        world.step_frame()
        for _ in range(2):
            world.step_simulation_frame()
        body = RigidBody(make_physics_context(), "/Parent/Body")
        np.testing.assert_allclose(np.asarray(body.get_world_poses()[0]), [[0.6, 0, 0]], atol=1e-5)
        body.set_enabled_rigid_bodies(np.array([[False]], dtype=np.bool_))
        assert not np.asarray(body.get_enabled_rigid_bodies()).item()
        for _ in range(12):
            world.step_simulation_frame()
        np.testing.assert_allclose(np.asarray(body.get_world_poses()[0]), [[0.6, 0, 0]], atol=1e-5)
        sampled = np.asarray(world.published.read([str(animated.GetPath())], "xformOp:translate"))
        np.testing.assert_allclose(sampled, [[6, 0, 0]], atol=1e-5)
        # The endpoint no longer changes; re-enabling must still apply the input missed while disabled.
        body.set_enabled_rigid_bodies(np.array([[True]], dtype=np.bool_))
        assert np.asarray(body.get_enabled_rigid_bodies()).item()
        for _ in range(3):
            world.step_simulation_frame()
            np.testing.assert_allclose(np.asarray(body.get_world_poses()[0]), [[6, 0, 0]], atol=1e-5)
    finally:
        world.close()


@pytest.mark.parametrize("animation_mode", ["none", "static", "unrelated"])
def test_kinematic_entity_pose_survives_without_scene_input(animation_mode: str) -> None:
    """Keep program-authored physics poses when no new scene transform controls that body.

    Args:
        animation_mode: Attach no animation participant, sample a static stage, or animate an unrelated prim.
    """
    import isaacsim.physics_engines.physx  # noqa: F401
    from isaacsim.client.prims.physics import RigidBody
    from isaacsim.context.physics import make_physics_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from pxr import UsdPhysics

    stage = simulation_stage()
    stage.SetTimeCodesPerSecond(60)
    UsdPhysics.Scene.Define(stage, "/Physics").CreateGravityMagnitudeAttr(0)
    cube = UsdGeom.Cube.Define(stage, "/Controlled")
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim()).CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1)
    cube.AddTranslateOp().Set((0, 0, 0))
    if animation_mode == "unrelated":
        other = UsdGeom.Cube.Define(stage, "/Animated")
        op = other.AddTranslateOp()
        op.Set((0, 0, 0), 0)
        op.Set((0, 5, 0), 60)
    config = PhysicsConfig()
    config.engine = "physx"
    config.rate = RationalRate(60)
    world = World.open(
        stage.GetRootLayer().ExportToString(),
        scene="kinematic-controller",
        rate=config.rate,
        participants=lambda: (
            [NativeParticipant("usd_animation", make_animation(config.rate), POSITIONS.animation, simulation=True)]
            if animation_mode != "none"
            else []
        )
        + [NativeParticipant("physics", make_physics(config), POSITIONS.physics, simulation=True)],
    )
    try:
        world.step_frame()
        world.step_simulation_frame()
        body = RigidBody(make_physics_context(), "/Controlled")
        for x in (3, 4, 5):
            body.set_world_poses(positions=np.array([[x, 0, 0]], dtype=np.float32))
            for _ in range(2):
                world.step_simulation_frame()
                np.testing.assert_allclose(np.asarray(body.get_world_poses()[0]), [[x, 0, 0]], atol=1e-5)
    finally:
        world.close()
