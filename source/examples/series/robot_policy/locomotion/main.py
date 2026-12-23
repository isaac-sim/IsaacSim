# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Walk H1 using CPU physics and a CPU locomotion policy."""

from __future__ import annotations

import argparse
import json
import math
import ntpath
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing, contextmanager
from fractions import Fraction
from pathlib import Path, PureWindowsPath

import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.exceptions import StatusError
from isaacsim.common.interfaces import Query
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.robot_motion.policy import (
    ArticulationPolicyAdapter,
    IsaacLabPolicyController,
    PolicyArtifact,
    PolicyEnvConfig,
    bind_policy,
    configure_articulation,
    derive_binding,
    load_policy_model,
    reset_articulation,
)
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

_ASSETS = Path(__file__).resolve().with_name("assets")
_ROBOT_PATH = "/World/Robot"
_LEGACY_ARMATURE = "physxJoint:armature"
_USE_LEGACY_ARMATURE = "robotPolicy:useLegacyArmature"

#: Viewer camera and its render product.
CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"


def _author_stage(context: LocalContext, robot_usd: str, configuration: PolicyEnvConfig) -> None:
    """Author the robot reference, ground, materials, light, camera, and CPU scene through the Client API.

    Args:
        context: Simulation context in its authoring phase.
        robot_usd: Robot USD location resolved by the stage backend.
        configuration: Parsed environment containing simulation properties.

    Raises:
        RuntimeError: The stage rejected the H1 reference or the robot material binding.
    """
    from isaacsim.client.prims import Xform
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.lights import DistantLight
    from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.prims.sensors.rendered import CameraSensor
    from isaacsim.client.stage import Stage

    stage = Stage(context)
    stage.define_prim("/World")
    stage.set_up_axis("Z")
    stage.set_units(meters_per_unit=1.0)
    stage.define_prim("/World/PolicyMaterials", "Scope")
    materials = {}
    for name, spec in (
        ("Ground", configuration.contact_materials.ground),
        ("Robot", configuration.contact_materials.robot),
    ):
        material = RigidBodyMaterial.define(context, f"/World/PolicyMaterials/{name}")
        material.set_friction_coefficients(
            static_frictions=spec.static_friction, dynamic_frictions=spec.dynamic_friction
        )
        material.set_restitution_coefficients(spec.restitution)
        material.set_combine_modes(frictions=spec.friction_combine_mode, restitutions=spec.restitution_combine_mode)
        materials[name] = material
    ground = GroundPlane.define(context, "/World/Ground", sizes=100.0, colors=[[0.12, 0.17, 0.23]])
    ground.bind_materials(materials["Ground"], purpose="physics", weaker_than_descendants=[False])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")
    scene.set_solver_types("TGS")
    try:
        stage.add_reference(robot_usd, _ROBOT_PATH)
        robot = Xform(context, _ROBOT_PATH)
        robot.bind_materials(materials["Robot"], purpose="physics", weaker_than_descendants=[False])
    except StatusError as error:
        raise RuntimeError(f"Could not reference H1 asset {robot_usd!r}: {error}") from error
    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3000.0]])
    camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([1280, 720])
    # A wide field of view, so the scene fits in view from the navigation eye.
    camera.get_cameras().set_fields_of_view([60.0])


def _require_h1_geometry(editor: UsdContext, robot: Articulation, robot_usd: str) -> None:
    """Reject a composed H1 that is missing visual or collision meshes.

    Args:
        editor: USD context attached to the finalized stage.
        robot: Articulation on the USD context, before physics initialization.
        robot_usd: Referenced robot location for the diagnostic.

    Raises:
        RuntimeError: Required H1 geometry did not compose.
    """
    mesh_query = Query().prefix("usd-path", f"{_ROBOT_PATH}/").in_("usd-prim-type", ["Mesh", "MeshInstance"])
    meshes = editor.read(mesh_query, "usd-path")
    # OVStage can omit the instance root prims. Check the composed mesh descendants,
    # including H1's ground-contact meshes on both feet and its torso collision mesh.
    required = [f"{link}/visuals" for link in robot.link_paths[0]] + [
        f"{_ROBOT_PATH}/{link}/collisions" for link in ("left_ankle_link", "right_ankle_link", "torso_link")
    ]
    missing = [path for path in required if not any(mesh.startswith(f"{path}/") for mesh in meshes)]
    if missing:
        raise RuntimeError(f"H1 asset {robot_usd!r} is missing required geometry: {', '.join(missing)}.")


@contextmanager
def _capture_authored_armatures() -> Iterator[None]:
    """Mark legacy fallbacks during USD import, before schema defaults are copied into OVStage.

    The marker belongs to the simulation stage, not the referenced USD. It keeps an
    authored modern opinion (including an explicit zero) ahead of the authored legacy
    value without treating defaults introduced by a schema as modern opinions.

    Yields:
        Control while the example's population selector is registered.
    """
    from isaacsim.usd.ovstage import register_population, unregister_population
    from ovstage.population import DerivedProperty, Desc, Expression, PrimPredicate, PropertyPredicate, Selector

    def authored(*names: str) -> PrimPredicate:
        return PrimPredicate.has_property(
            PropertyPredicate.and_(PropertyPredicate.has_name(*names), PropertyPredicate.is_authored())
        )

    eligible_axes = [
        PrimPredicate.and_(
            PrimPredicate.has_type(joint_type),
            PrimPredicate.not_(authored("newton:armature", f"physxJointAxis:{axis}:armature")),
        )
        for joint_type, axis in (("PhysicsRevoluteJoint", "angular"), ("PhysicsPrismaticJoint", "linear"))
    ]
    selector = Selector(
        prim_predicate=PrimPredicate.and_(
            PrimPredicate.is_under_path(_ROBOT_PATH),
            authored(_LEGACY_ARMATURE),
            PrimPredicate.or_(*eligible_axes),
        ),
        property_predicate=PropertyPredicate.none(),
        derived_properties=(DerivedProperty(_USE_LEGACY_ARMATURE, Expression.bool_(True)),),
    )
    registration = "robot_policy.h1_armature"
    register_population(registration, Desc(selectors=(selector,)))
    try:
        yield
    finally:
        unregister_population(registration)


def _legacy_armatures(editor: UsdContext, robot: Articulation) -> dict[str, float]:
    """Read legacy armatures selected from authored USD opinions during population.

    Args:
        editor: USD context attached to the finalized stage.
        robot: Articulation on the USD context, before physics initialization.

    Returns:
        Legacy armatures keyed by DOF name, independent of the solver's DOF order.
    """
    paths = list(robot.dof_paths[0])
    marked = set(editor.read(Query().in_("usd-path", paths).has(_USE_LEGACY_ARMATURE), "usd-path"))
    selected = [(name, path) for name, path in zip(robot.dof_names, paths, strict=True) if path in marked]
    if not selected:
        return {}
    values = editor.read([path for _, path in selected], _LEGACY_ARMATURE).numpy().reshape(-1).tolist()
    return {name: value for (name, _), value in zip(selected, values, strict=True)}


def configure_example_robot(editor: UsdContext, articulation: Articulation, configuration: PolicyEnvConfig) -> None:
    """Apply spawn-time PhysX settings before physics initializes.

    Unspecified properties retain their USD values.

    Args:
        editor: USD context attached to the finalized stage.
        articulation: Robot on the USD authoring context.
        configuration: Exported environment settings for the deployment.

    Example:

    .. code-block:: python

        from isaacsim.client.prims.physics import Articulation
        from main import configure_example_robot

        # Use a USD context attached to the scene that references the robot at /World/Robot.
        articulation = Articulation(editor, "/World/Robot")
        configure_example_robot(editor, articulation, configuration)
    """
    from isaacsim.client.prims import Prim

    rigid = configuration.spawn.rigid_body_props
    if rigid.get("disable_gravity") is not None:
        articulation.set_link_enabled_gravities(not rigid["disable_gravity"])

    overrides = {
        name: rigid[key]
        for key, name in (
            ("linear_damping", "linearDamping"),
            ("angular_damping", "angularDamping"),
            ("max_linear_velocity", "maxLinearVelocity"),
            ("max_angular_velocity", "maxAngularVelocity"),
            ("max_depenetration_velocity", "maxDepenetrationVelocity"),
            ("retain_accelerations", "retainAccelerations"),
        )
        if rigid.get(key) is not None
    }
    if overrides:
        links = Prim(editor, articulation.link_paths[0])
        links.apply_api("PhysxRigidBodyAPI")
        for name, value in overrides.items():
            links.set_attribute_values(f"physxRigidBody:{name}", value)

    spawn = configuration.spawn.articulation_props
    collisions = spawn.get("enabled_self_collisions")
    position_count = spawn.get("solver_position_iteration_count")
    velocity_count = spawn.get("solver_velocity_iteration_count")
    if any(value is not None for value in (collisions, position_count, velocity_count)):
        Prim(editor, list(articulation.root_paths)).apply_api("PhysxArticulationAPI")
        if collisions is not None:
            articulation.set_enabled_self_collisions(bool(collisions))
        if position_count is not None or velocity_count is not None:
            articulation.set_solver_iteration_counts(
                position_counts=None if position_count is None else int(position_count),
                velocity_counts=None if velocity_count is None else int(velocity_count),
            )


@contextmanager
def cpu_physics_tensors() -> Iterator[None]:
    """Expose PhysX state as host tensors for the CPU policy controller.

    The previous tensor-device declaration and readback-suppression setting
    are restored on exit. Both are process-wide.

    Yields:
        Control while PhysX tensors are declared on the host.

    Example:

    .. code-block:: python

        from isaacsim.physics_engines import physx
        from main import cpu_physics_tensors

        with cpu_physics_tensors():
            print(physx.get_tensor_device_ordinal())  # -1
    """
    from isaacsim.physics_engines import physx

    previous_ordinal = physx.get_tensor_device_ordinal()
    previous_readback = physx.get_suppress_readback()
    physx.set_suppress_readback(False)
    physx.set_tensor_device_ordinal(-1)
    try:
        yield
    finally:
        physx.set_tensor_device_ordinal(previous_ordinal)
        physx.set_suppress_readback(previous_readback)


def parse_arguments(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the inputs needed for this example.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Returns:
        Rollout and display settings.

    Example:

    .. code-block:: python

        from main import parse_arguments

        args = parse_arguments(["--duration", "2", "--velocity", "0", "--headless"])
        print(args.duration, args.velocity, args.headless)  # 2.0 0.0 True
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=10.0, help="Simulated seconds.")
    parser.add_argument("--velocity", type=float, default=0.5, help="Forward speed command in m/s.")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("Duration must be finite and positive.")
    if not math.isfinite(args.velocity):
        parser.error("Velocity must be finite.")
    return args


def _run(
    context: LocalContext,
    root_path: str,
    legacy_armatures: dict[str, float],
    artifact: PolicyArtifact,
    configuration: PolicyEnvConfig,
    args: argparse.Namespace,
) -> Iterator[None]:
    """Reset H1 and update its policy at the exported control decimation.

    Args:
        context: Finalized local context with initialized physics.
        root_path: Articulation root in the authored scene.
        legacy_armatures: Fallback armatures from the composed asset, keyed by DOF name.
        artifact: Verified model and environment files.
        configuration: Exported initial state and policy timing.
        args: Duration and velocity command.

    Yields:
        Control to the scheduled physics and rendering participants.
    """
    robot = Articulation(context, root_path)
    if legacy_armatures:
        names = list(legacy_armatures)
        robot.set_dof_armatures([[legacy_armatures[name] for name in names]], dof_indices=robot.get_dof_indices(names))
    configure_articulation(robot, configuration)
    reset_articulation(robot, configuration, reset_root_pose=True)
    binding = derive_binding(artifact.load_descriptor())
    io = ArticulationPolicyAdapter(robot)
    bound = bind_policy(binding, robot_joint_space=tuple(robot.dof_names))
    model = load_policy_model(artifact, bound, runtime="warp-nn")
    try:
        controller = IsaacLabPolicyController(model, bound, robot_spec=io.robot_spec)
    except Exception:
        model.close()
        raise
    with closing(controller):
        controller.reset(t=0.0)
        command = controller.robot_spec.spatial_state(
            linear_velocities=wp.array([args.velocity, 0.0, 0.0], dtype=wp.float32, device="cpu").reshape((1, 3)),
            angular_velocities=wp.zeros(3, dtype=wp.float32, device="cpu").reshape((1, 3)),
            as_robot_state=True,
        )
        # The time-zero activation publishes the reset pose without integrating.
        yield
        for tick in range(math.ceil(args.duration / configuration.timing.physics_dt)):
            # Implicit drives hold their targets between policy updates.
            if tick % configuration.timing.decimation == 0:
                state = io.read()
                action = controller.forward(
                    estimated_state=state, setpoint_state=command, t=tick * configuration.timing.physics_dt
                )
                if action is not None:
                    io.apply(action)
            yield


def main(argv: list[str] | None = None) -> None:
    """Schedule H1 control, physics, and OpenGL using the standard simulation lifecycle.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Raises:
        RuntimeError: The PhysX physics engine is unavailable or the H1 asset cannot be composed.
        OSError: A bundled deployment file cannot be read.
        ValueError: The provenance JSON or model digest is invalid, or the robot USD path is missing.
        KeyError: A required provenance entry is missing.

    Example:

    .. code-block:: python

        from main import main

        main(["--duration", "2", "--velocity", "0", "--headless"])
    """
    args = parse_arguments(argv)
    with ExitStack() as cleanup:
        provenance = json.loads((_ASSETS / "provenance.json").read_bytes())
        digest = provenance["models"]["h1_physx"]["model-sha256"]
        if not isinstance(digest, str):
            raise ValueError("Bundled policy provenance must specify a model SHA-256 digest.")
        artifact = PolicyArtifact.from_files(
            str(_ASSETS / "policy.onnx"),
            str(_ASSETS / "physx_env.yaml"),
            str(_ASSETS / "h1_physx_IO_descriptors.yaml"),
            model_sha256=digest,
        )
        configuration = PolicyEnvConfig.from_file(artifact.env_config_path)
        timing = configuration.timing
        frequency = 1 / Fraction(str(timing.physics_dt))
        rate = RationalRate(frequency.numerator, frequency.denominator)
        # Headless validation samples images at 2 Hz, as in the other controller examples.
        render_rate = (
            RationalRate(2)
            if args.headless
            else RationalRate(frequency.numerator, frequency.denominator * timing.render_interval)
        )
        physics_config = PhysicsConfig()
        physics_config.rate = rate
        physics_config.engine = "physx"
        physics_config.hierarchy_computation_model = "cpu"
        render_config = RendererConfig()
        render_config.provider_config = GlConfig()
        render_config.render_products = [PRODUCT_PATH]
        render_config.rate = render_rate
        render_config.gpu_presentation = not args.headless
        render_config.cpu_readback = args.headless

        cleanup.enter_context(cpu_physics_tensors())
        # The participant owns backend registration, before the context and simulation.
        # Closing order is `simulation` -> `context` -> physics registration.
        physics = make_physics(physics_config)
        cleanup.callback(physics.close)
        if not PhysicsManager.get_instance().switch_physics_engine("physx"):
            raise RuntimeError("The PhysX physics engine is unavailable.")
        if configuration.spawn.usd_path is None:
            raise ValueError("The H1 environment must specify scene.robot.spawn.usd_path.")
        root = get_asset_root_path()
        if "://" not in root:
            drive, _ = ntpath.splitdrive(root)
            if drive and ntpath.isabs(root):
                root = PureWindowsPath(root).as_posix()
            elif not ntpath.isabs(root):
                root = Path(root).absolute().as_posix()
        robot_usd = posixpath.join(root, configuration.spawn.usd_path)
        context = make_local_context()
        cleanup.callback(context.close)
        context.create()
        _author_stage(context, robot_usd, configuration)
        try:
            with _capture_authored_armatures():
                context.finalize()
        except StatusError as error:
            raise RuntimeError(f"Could not compose H1 asset {robot_usd!r}: {error}") from error

        with closing(make_usd_context(Backend.OVSTAGE)) as editor:
            editor.attach(context.stage_id)
            try:
                articulation = Articulation(editor, _ROBOT_PATH)
            except (RuntimeError, StatusError) as error:
                raise RuntimeError(
                    f"Could not find the H1 articulation in {robot_usd!r}. Check ISAACSIM_ASSET_ROOT: {error}"
                ) from error
            _require_h1_geometry(editor, articulation, robot_usd)
            root_path = articulation.root_paths[0]
            legacy_armatures = _legacy_armatures(editor, articulation)
            configure_example_robot(editor, articulation, configuration)
        renderer = make_renderer(render_config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(
            lambda _: _run(context, root_path, legacy_armatures, artifact, configuration, args), rate=rate
        )
        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(4.7, -2.8, 2.45), target=(1, 0, 0.6)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport, ViewerConfig(title="H1 locomotion policy", desktop=not args.headless, rate=render_rate)
        )
        cleanup.enter_context(viewer)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("control", control, position=2)
        # The viewer and renderer read transforms at the render rate, and the policy reads live engine state.
        simulation.attach_participant("physics", physics, position=3, output_rate=render_rate)
        simulation.attach_participant("renderer", renderer, position=4)

        if not args.headless:
            viewer.wait_until_ready(simulation, suspend=("control", "physics"))

        clock = FrameClock(rate, realtime=not args.headless)
        for _ in range(math.ceil(args.duration / timing.physics_dt) + 1):
            if not viewer.alive:
                break
            simulation.step(clock.next_interval_ns())

    print("Policy simulation completed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
