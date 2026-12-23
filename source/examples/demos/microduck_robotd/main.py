# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Simulate the MicroDuck body on Newton for Pollen's daemons, which run the robot's own policies."""

from __future__ import annotations

import argparse
import math
import posixpath
import time
import urllib.parse
import urllib.request
from collections.abc import Iterator
from contextlib import ExitStack, closing
from pathlib import Path

import numpy as np
import ovnewton
import warp as wp
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.stage import Stage
from isaacsim.client.utils.prim import find_matching_prim_paths
from isaacsim.common.frames import frame_attribute
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig
from isaacsim.rendering.full.rtx import RtxConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.usd.ovstage import borrow_stage
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport
from ovstage import instancing, population
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
from robot_io import FRAME_HEIGHT, FRAME_RATE, FRAME_WIDTH, SERVOS, FrameServer, RobotIoServer

# Pollen's walk policy needs the robot with joint backlash; its passive play joints have no drive.
_ROBOT_ASSET = "Isaac/IsaacLab/Robots/PollenRobotics/MicroDuck/microduck_allcollisions_backlash.usd"
_ROBOT_PATH = "/World/Robot"
_SPAWN_HEIGHT = 0.12  # m
# Standing pose, as robotd's home pose; other joints are at 0, in radians.
_STAND = {
    "left_hip_roll": -0.0873,
    "left_hip_pitch": -0.4579,
    "left_knee": -0.0049,
    "left_ankle": 0.453,
    "neck_pitch": 0.3491,
    "head_pitch": 0.3491,
    "right_hip_roll": 0.0873,
    "right_hip_pitch": 0.4579,
    "right_knee": 0.0049,
    "right_ankle": -0.453,
}
# Servo PD drive at Dynamixel gain 200. Training used BAM servo models; their friction adds damping that a PD
# drive lacks.
_STIFFNESS, _DAMPING, _MAX_EFFORT = 0.55, 0.07, 0.96  # N m/rad, N m s/rad, N m
_PHYSICS_HZ = 200
_CONTROL_HZ = 50  # robotd's loop rate.
_CAMERA = "/Viewer/Camera"
_PRODUCT = f"{_CAMERA}/RenderProduct"
_HEAD_PRODUCT = "/Render/HeadCamera"
_HEAD_MOUNT = _ROBOT_PATH + "/Geometry/trunk_base/neck/neck_pitch_1/yaw_roll_motion/jaw_soft/head_camera"
_HEAD_CAMERA = _HEAD_MOUNT + "/HeadCamera"
# Training solver and contact settings of the MicroDuck walking policies.
_SOLVER = {"iterations": 100, "ls_iterations": 50, "integrator": "implicitfast", "cone": "pyramidal", "impratio": 1.0}
_CONTACT = {"ke": 2500.0, "kd": 100.0, "mu": 1.0, "margin": 0.0, "gap": 0.01}
_ARMATURE = {"servo": 0.0018, "passive": 0.001}  # Rotor inertia of the servos and of the backlash joints, kg m^2.
_EXPORTED_KP = 200  # Dynamixel position gain at which _STIFFNESS applies.
_CAMERA_FOVY = 45.0  # Vertical field of view of Pollen's simulated head camera, degrees.
# VL53L5CX time-of-flight sensor: 8x8 zones over 45 degrees, up to 4 m. Rays in the sensor frame (x forward,
# y left, z up), row 0 at the top and column 0 at the left, as Pollen's simulator casts them.
_TOF_ROWS, _TOF_RANGE = 8, 4.0
_angles = (np.arange(_TOF_ROWS) + 0.5 - _TOF_ROWS / 2) * math.radians(45.0) / _TOF_ROWS
_elevation, _azimuth = np.meshgrid(-_angles, -_angles, indexing="ij")
_TOF_RAYS = np.stack(
    [np.cos(_elevation) * np.cos(_azimuth), np.cos(_elevation) * np.sin(_azimuth), np.sin(_elevation)], axis=-1
).reshape(-1, 3)


def parse_arguments(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the inputs needed for this example.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Returns:
        Ports, duration, display, and camera settings.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=7801, help="Body port for `robotd --sim 127.0.0.1:PORT`.")
    parser.add_argument("--duration", type=float, default=math.inf, help="Simulated seconds to run.")
    parser.add_argument("--headless", action="store_true", help="Run without the desktop viewer.")
    parser.add_argument(
        "--camera", action="store_true", help="Render the head camera for `mediad --sim-camera 127.0.0.1:FRAME_PORT`."
    )
    parser.add_argument("--frame-port", type=int, default=7901, help="Head-camera frame port.")
    return parser.parse_args(argv)


def _robot_usd(root: str) -> str:
    """Resolve local roots while preserving remote storage URLs.

    Args:
        root: Configured Isaac Sim asset root.

    Returns:
        Robot asset path or URL.
    """
    parsed = urllib.parse.urlsplit(root)
    if parsed.scheme == "file":
        path = f"//{parsed.netloc}{parsed.path}" if parsed.netloc not in {"", "localhost"} else parsed.path
        root = urllib.request.url2pathname(path)
    if parsed.scheme in {"", "file"} or Path(root).drive:
        return str(Path(root).expanduser().resolve() / _ROBOT_ASSET)
    return posixpath.join(root, _ROBOT_ASSET)


def _floor_scene(render_camera: bool) -> str:
    """Author the floor, light, training solver, and optional camera as USD text."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
    scene.AddAppliedSchema("MjcSceneAPI")
    for name, value in _SOLVER.items():
        kind = {int: Sdf.ValueTypeNames.Int, str: Sdf.ValueTypeNames.Token, float: Sdf.ValueTypeNames.Float}[
            type(value)
        ]
        scene.CreateAttribute(f"mjc:option:{name}", kind).Set(value)
    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.CreateSizeAttr(1.0)
    ground.CreateDisplayColorAttr([Gf.Vec3f(0.31, 0.29, 0.26)])
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.05))
    ground.AddScaleOp().Set(Gf.Vec3f(20.0, 20.0, 0.1))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    # A visual-only grid of concrete slabs gives the camera a sense of scale.
    count, size, gap = 12, 0.5, 0.005
    tiles = UsdGeom.Mesh.Define(stage, "/World/ConcreteSlabs")
    points, colors = [], []
    shades = np.random.default_rng(7).uniform(0.38, 0.45, count * count)
    for index, shade in enumerate(shades):
        x = (index % count - count / 2) * size + gap / 2
        y = (index // count - count / 2) * size + gap / 2
        edge = size - gap
        points.extend(Gf.Vec3f(a, b, 0.0005) for a, b in ((x, y), (x + edge, y), (x + edge, y + edge), (x, y + edge)))
        colors.append(Gf.Vec3f(shade, shade * 0.96, shade * 0.89))
    tiles.CreatePointsAttr(points)
    tiles.CreateFaceVertexCountsAttr([4] * len(colors))
    tiles.CreateFaceVertexIndicesAttr(list(range(len(points))))
    tiles.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    tiles.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform).Set(colors)
    material = UsdShade.Material.Define(stage, "/World/Concrete")
    surface = UsdShade.Shader.Define(stage, "/World/Concrete/Surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.92)
    reader = UsdShade.Shader.Define(stage, "/World/Concrete/Color")
    reader.CreateIdAttr("UsdPrimvarReader_float3")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float3)
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(reader.ConnectableAPI(), "result")
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(tiles.GetPrim()).Bind(material)
    UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)
    if render_camera:
        stage.OverridePrim(_HEAD_MOUNT)
        camera = UsdGeom.Camera.Define(stage, _HEAD_CAMERA)
        # Cancel the mount's +90° Y rotation and keep Pollen's image orientation.
        mount_inverse = Gf.Rotation(Gf.Vec3d(0, 1, 0), -90)
        image_rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), 180)
        camera.AddOrientOp().Set(Gf.Quatf((image_rotation * mount_inverse).GetQuat()))
        camera.CreateFocalLengthAttr(10.0)
        aperture = 20.0 * math.tan(math.radians(_CAMERA_FOVY / 2))
        camera.CreateVerticalApertureAttr(aperture)
        camera.CreateHorizontalApertureAttr(aperture * FRAME_WIDTH / FRAME_HEIGHT)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    return stage.GetRootLayer().ExportToString()


def _uninstance_robot(context: UsdContext) -> None:
    """Expand the composed robot instances before Newton and RTX read the stage."""
    overrides = Usd.Stage.CreateInMemory()
    root = overrides.OverridePrim("/Uninstanced")
    root.SetInstanceable(False)
    overrides.SetDefaultPrim(root)
    text = overrides.GetRootLayer().ExportToString()
    with borrow_stage(context.stage_pointer) as stage:
        paths = sorted(
            {
                path
                for prototype in instancing.get_prototype_roots(stage)
                for path in instancing.get_instance_roots(stage, prototype)
                if path == _ROBOT_PATH or path.startswith(_ROBOT_PATH + "/")
            }
        )
        if not paths:
            return
        for path in paths:
            population.add_usd_reference_from_string(stage, text, path)
        with stage.get_attribute_write_floor() as query:
            ordinal = query.fetch() + 1
        population.apply_usd_changes(stage, ordinal)
        population.repopulate_usd_with_desc(
            stage,
            ordinal + 1,
            0.0,
            [
                population.Desc(
                    domains=population.PopulationDomain.RENDERING,
                    selectors=[
                        population.Selector(
                            prim_predicate=population.PrimPredicate.all(),
                            property_predicate=population.PropertyPredicate.is_authored(),
                            prim_metadata_paths=["typeName", "apiSchemas"],
                        )
                    ],
                ),
                ovnewton.population_desc(),
            ],
        )
        stage.advance_write_floor(ordinal + 1).wait()


def _author_float(prim: Prim, name: str, value: float) -> None:
    """Set a float attribute in the populated stage."""
    prim.create_attribute(name, "float")
    prim.set_attribute_values(name, value)


def _set_contacts(context: UsdContext) -> None:
    """Set the training contact material and joint inertia on the composed robot and floor."""
    material = RigidBodyMaterial.define(context, "/World/Contact")
    material.apply_api("NewtonMaterialAPI")
    for name, value in (
        ("physics:staticFriction", _CONTACT["mu"]),
        ("physics:dynamicFriction", _CONTACT["mu"]),
        ("physics:restitution", 0.0),
        ("newton:contactStiffness", _CONTACT["ke"]),
        ("newton:contactDamping", _CONTACT["kd"]),
    ):
        _author_float(material, name, value)
    prims = Prim(context, find_matching_prim_paths(context, "/World", traverse=True))
    for path, collision, revolute in zip(
        prims.paths,
        prims.has_api("PhysicsCollisionAPI").numpy().flat,
        prims.is_a("PhysicsRevoluteJoint").numpy().flat,
        strict=True,
    ):
        if collision:
            collider = Prim(context, [path])
            collider.apply_api("NewtonCollisionAPI")
            _author_float(collider, "newton:contactMargin", _CONTACT["margin"])
            _author_float(collider, "newton:contactGap", _CONTACT["gap"])
            Xform(context, path).bind_materials(material, purpose="physics", weaker_than_descendants=[False])
        if revolute:
            joint = Prim(context, [path])
            passive = path.rsplit("/", 1)[-1].startswith("passive_")
            joint.apply_api("NewtonJointAPI")
            _author_float(joint, "newton:armature", _ARMATURE["passive" if passive else "servo"])
            # Native Newton import requires explicit schema defaults on these joints.
            _author_float(joint, "newton:friction", 0.0)
            _author_float(joint, "newton:velocityLimit", math.inf)
            _author_float(joint, "newton:limitStiffness", -math.inf)
            _author_float(joint, "newton:limitDamping", -math.inf)
            # Newton damping is per degree on revolute joints; MuJoCo damping is per radian.
            damping = joint.get_attribute_values("mjc:damping").numpy().item()
            _author_float(joint, "newton:damping", damping * math.pi / 180.0)


def _configure_robot(context: UsdContext) -> tuple[str, str, np.ndarray]:
    """Set up the robotd servos and sensor mounts on the populated stage.

    Args:
        context: Populated USD context of the finalized stage.

    Returns:
        The articulation root path, the head link name, and the ToF sensor pose in the head frame.

    Raises:
        RuntimeError: The composed robot has no head camera mount.
    """
    paths = find_matching_prim_paths(context, _ROBOT_PATH, traverse=True)
    if _HEAD_MOUNT not in paths:
        raise RuntimeError(f"Cannot find the MicroDuck head camera mount at {_HEAD_MOUNT}")
    head = _HEAD_MOUNT.rsplit("/", 1)[0]
    stage = Stage(context)
    robot = Prim(context, paths)
    for path, type_name in zip(robot.paths, robot.get_type_name(), strict=True):
        # Newton has no drive for the servo actuator models; PD drives replace them.
        if type_name == "NewtonActuator":
            stage.remove_prim(path)
    _set_contacts(context)
    articulation = Articulation(context, _ROBOT_PATH)
    joints = Prim(context, [path for paths in articulation.dof_paths for path in paths])
    joints.apply_api("PhysicsDriveAPI", instance_name="angular")
    for field, value in (("stiffness", 0.0), ("damping", 0.0), ("maxForce", math.inf)):
        _author_float(joints, f"drive:angular:physics:{field}", value)
    servo = np.array([not name.startswith("passive_") for name in articulation.dof_names])
    articulation.set_dof_gains(stiffnesses=[servo * _STIFFNESS], dampings=[servo * _DAMPING])
    servos = np.flatnonzero(servo).tolist()
    articulation.set_dof_max_efforts([[_MAX_EFFORT] * len(servos)], dof_indices=servos)

    position, orientation = Xform(context, head + "/tof").get_local_poses()
    x, y, z, w = map(float, orientation.numpy().reshape(4))
    tof = Gf.Matrix4d(Gf.Rotation(Gf.Quatd(w, x, y, z)), Gf.Vec3d(*map(float, position.numpy().reshape(3))))
    return articulation.root_paths[0], head.rsplit("/", 1)[-1], np.array(tof)


def reset_articulation(robot: Articulation) -> None:
    """Restore the standing pose.

    Args:
        robot: Simulated robot.
    """
    positions = [_STAND.get(name, 0.0) for name in robot.dof_names]

    def array(value: object) -> wp.array:
        return wp.array([value], dtype=wp.float32, device="cpu")

    robot.set_dof_positions(array(positions))
    robot.set_dof_velocities(array([0.0] * len(positions)))
    robot.set_dof_position_targets(array(positions))
    robot.set_world_poses(positions=array([0.0, 0.0, _SPAWN_HEIGHT]), orientations=array([0.0, 0.0, 0.0, 1.0]))
    robot.set_velocities(linear_velocities=array([0.0] * 3), angular_velocities=array([0.0] * 3))


def read_tof(robot: Articulation, head: int, tof: np.ndarray) -> dict:
    """Return the ``tof`` answer: distances to the floor, the only surface in this scene.

    Args:
        robot: Simulated robot.
        head: Link index of the head.
        tof: ToF pose in the head frame, as a row-vector transform.

    Returns:
        The 8x8 distances in millimeters, and a status per zone: 5 for a target, 255 for none.
    """
    position, orientation = (values.numpy()[0, head] for values in robot.get_link_world_poses())
    up = np.array(wp.quat_to_matrix(wp.quat(*orientation))).reshape(3, 3)[2]
    distances = (position[2] + tof[3, :3] @ up) / np.maximum(-(_TOF_RAYS @ tof[:3, :3]) @ up, 1e-9)
    found = distances <= _TOF_RANGE
    return {
        "rows": _TOF_ROWS,
        "cols": _TOF_ROWS,
        "distance_mm": np.where(found, distances * 1000, 0).astype(int).tolist(),
        "status": np.where(found, 5, 255).tolist(),
    }


def read_sensors(robot: Articulation, wire: np.ndarray, sim_time: float) -> tuple[dict, np.ndarray]:
    """Return robotd's ``read`` answer and the joint positions with a zero mouth slot appended.

    Args:
        robot: Simulated robot.
        wire: Joint index of each servo in wire order.
        sim_time: Simulated time in seconds.

    Returns:
        The ``read`` answer and the padded joint positions.
    """
    positions = np.append(robot.get_dof_positions().numpy()[0], 0.0)
    velocities = np.append(robot.get_dof_velocities().numpy()[0], 0.0)
    trunk, orientation = (values.numpy()[0] for values in robot.get_world_poses())
    rotation = np.array(wp.quat_to_matrix(wp.quat(*orientation))).reshape(3, 3)
    angular_velocity = robot.get_velocities()[1].numpy()[0]
    # Pollen's tools read the extra trunk position and simulated time; robotd ignores them.
    sensors = {
        "positions": positions[wire].tolist(),
        "velocities": velocities[wire].tolist(),
        "imu": {
            "gyro": (rotation.T @ angular_velocity).tolist(),
            "gravity": (-rotation[2]).tolist(),
            "quat": np.roll(orientation, 1).tolist(),
        },
        "trunk_z": float(trunk[2]),
        "trunk": trunk.tolist(),
        "sim_time": sim_time,
    }
    return sensors, positions


def main(argv: list[str] | None = None) -> None:
    """Serve the body protocol and drive the joints to robotd's targets in real time.

    Like Pollen's MuJoCo body, hold the robot in its standing pose until robotd turns the torque on.

    Args:
        argv: Command-line arguments, or None for the process arguments.
    """
    args = parse_arguments(argv)
    physics_dt = 1 / _PHYSICS_HZ
    decimation = _PHYSICS_HZ // _CONTROL_HZ

    def control(context: LocalContext) -> Iterator[None]:
        """Exchange sensors and commands with robotd at the control rate.

        Args:
            context: Finalized simulation context.

        Yields:
            Once per physics step.
        """
        robot = Articulation(context, root_path)
        reset_articulation(robot)
        joint_names = tuple(robot.dof_names)
        head = robot.link_names.index(head_name)
        # The public robot has no mouth servo. Its wire slot maps past the last joint: it reads 0, and its
        # targets are ignored.
        wire = np.array([joint_names.index(name) if name in joint_names else len(joint_names) for name in SERVOS])
        commanded = np.array([_STAND.get(name, 0.0) for name in joint_names] + [0.0])
        stiffness = robot.get_dof_gains()[0].numpy()
        kp, torque_on, held, scale = _EXPORTED_KP, True, True, 1.0
        sensors, positions = read_sensors(robot, wire, 0.0)
        server = RobotIoServer(("127.0.0.1", args.port), sensors, read_tof(robot, head, tof))
        cleanup.callback(server.server_close)
        cleanup.callback(server.shutdown)
        print(f"Serving the MicroDuck body; run `robotd --sim 127.0.0.1:{args.port}`.")
        yield
        tick = 0
        while tick * physics_dt < args.duration:
            # Publish the state just before the period's last physics step: robotd reads it while the owner sleeps.
            if tick % decimation == decimation - 1:
                if held:
                    reset_articulation(robot)
                server.sensors, positions = read_sensors(robot, wire, tick * physics_dt)
                server.tof = read_tof(robot, head, tof)
            # Apply what robotd wrote during the sleep at the start of the next period.
            if tick % decimation == 0:
                for command in server.requests():
                    if command["op"] == "write":
                        commanded[wire] = command["targets"]
                    elif command["op"] == "gain":
                        kp = command["kp"]
                    else:
                        torque_on = command["on"]
                        if torque_on:
                            # Start from the current pose so that a stale target does not fling the robot.
                            held = False
                            commanded[:] = positions
                # Torque off removes the stiffness.
                requested = kp / _EXPORTED_KP if torque_on else 0.0
                if requested != scale:
                    scale = requested
                    robot.set_dof_gains(stiffnesses=wp.array(scale * stiffness, dtype=wp.float32, device="cpu"))
                if not held:
                    robot.set_dof_position_targets(wp.array([commanded[:-1]], dtype=wp.float32, device="cpu"))
            tick += 1
            yield

    def watch(view: ISimulationView) -> Iterator[None]:
        """Hand each rendered head-camera image to the frame server.

        Args:
            view: Activation-scoped view used to read the rendered pixels.

        Yields:
            Once per rendered frame.

        Raises:
            RuntimeError: Rendering fails.
        """
        yield
        while True:
            _, pixels, error, _ = view.read(f"{_HEAD_PRODUCT}/LdrColor", frame_attribute(_HEAD_PRODUCT))
            message = error.numpy().tobytes().decode("utf-8").rstrip("\x00")
            if message:
                raise RuntimeError(f"Rendering failed: {message}")
            frames.image = pixels.numpy()[0, :, :, :3].copy()
            yield

    # robotd runs its 50 Hz loop on the wall clock, so the owner steps one control period per frame.
    physics_rate, frame_rate = RationalRate(_PHYSICS_HZ), RationalRate(_CONTROL_HZ)
    physics_config = PhysicsConfig()
    physics_config.engine = "newton"
    physics_config.rate = physics_rate
    physics_config.engine_config = NewtonConfig(device="cpu", solver=MuJoCoSolverConfig(njmax=512, nconmax=96))
    with ExitStack() as cleanup:
        physics = cleanup.enter_context(closing(make_physics(physics_config)))
        PhysicsManager.get_instance().switch_physics_engine("newton")
        context = cleanup.enter_context(closing(make_local_context()))
        # Register Isaac Sim schemas before pxr creates the authoring stage.
        with closing(make_local_context()) as schema_context:
            schema_context.create()
        context.create_from_string(_floor_scene(args.camera))
        # Finalization preserves the reference arc and lets OVStage resolve local or remote assets.
        Stage(context).add_reference(_robot_usd(get_asset_root_path()), _ROBOT_PATH)
        if not args.headless:
            CameraSensor.define(context, _CAMERA).get_render_products().set_resolutions([1280, 720])
        if args.camera:
            product = RenderProduct.define(context, _HEAD_PRODUCT, source_names=["LdrColor"])
            product.set_resolutions([FRAME_WIDTH, FRAME_HEIGHT])
            product.set_camera_paths(_HEAD_CAMERA)
            RenderVar(context, f"{_HEAD_PRODUCT}/LdrColor").set_data_types("color4f")
        context.finalize()
        with closing(make_usd_context(Backend.OVSTAGE)) as populated:
            populated.attach(context.stage_id)
            _uninstance_robot(populated)
            root_path, head_name, tof = _configure_robot(populated)
        # First-use shader compilation can take minutes.
        simulation = cleanup.enter_context(
            make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000)
        )
        simulation.create()
        participant = PythonParticipant(lambda _: control(context), rate=physics_rate)
        simulation.attach_participant("control", participant, position=2)
        simulation.attach_participant("physics", physics, position=3)
        viewer = None
        # Render only what someone reads: frames nobody reads would slow physics below real time.
        products = ([] if args.headless else [_PRODUCT]) + ([_HEAD_PRODUCT] if args.camera else [])
        if products:
            renderer_config = RendererConfig()
            renderer_config.provider_config = RtxConfig()
            renderer_config.render_products = products
            renderer_config.rate = RationalRate(FRAME_RATE) if args.headless else frame_rate
            renderer = cleanup.enter_context(closing(make_renderer(renderer_config)))
            simulation.attach_participant("renderer", renderer, position=4)
        if args.camera:
            frames = FrameServer(("127.0.0.1", args.frame_port))
            cleanup.callback(frames.server_close)
            cleanup.callback(frames.shutdown)
            simulation.attach_participant(
                "head_camera", PythonParticipant(watch), position=5, reactive=True, trigger_producers=["renderer"]
            )
        if not args.headless:
            viewport = cleanup.enter_context(
                Viewport(
                    RenderProductSource(context, _PRODUCT),
                    navigation=CameraNavigation(path=_CAMERA, eye=(0.9, -0.9, 0.5), target=(0.0, 0.0, 0.1)),
                )
            )
            viewer = cleanup.enter_context(
                Viewer(viewport, ViewerConfig(title="MicroDuck body for Pollen robotd", rate=frame_rate))
            )
            simulation.attach_participant("viewer_control", viewer.control, position=1)
        period = Period(frame_rate)
        frame = 0
        started = time.monotonic()
        while (viewer is None or viewer.alive) and not participant.done:
            simulation.step(1 if frame == 0 else period.time_at(frame) - period.time_at(frame - 1))
            frame += 1
            # Like Pollen's simulator, drop a lag above 0.25 s instead of running fast to catch up.
            lag = time.monotonic() - started - period.time_at(frame) / 1e9
            if lag > 0.25:
                started += lag
            time.sleep(max(0.0, -lag))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
