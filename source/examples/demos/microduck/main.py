# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Walk the Pollen Robotics MicroDuck to goals around SimReady props with a velocity policy on Newton."""

from __future__ import annotations

import argparse
import math
import urllib.parse
import urllib.request
from collections.abc import Iterator
from contextlib import ExitStack, closing
from fractions import Fraction
from http import HTTPStatus
from pathlib import Path
from queue import Full, Queue
from threading import Lock
from typing import Any

import numpy as np
import warp as wp
import yaml
from isaacsim.application.host import Access, Request, Router, ServiceError
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.stage import Stage
from isaacsim.client.utils.prim import find_matching_prim_paths
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig
from isaacsim.rendering.full.rtx import RtxConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.robot_motion.policy import (
    ArticulationPolicyAdapter,
    ContactMaterial,
    IsaacLabPolicyController,
    PolicyArtifact,
    PolicyEnvConfig,
    bind_policy,
    configure_articulation,
    derive_binding,
    load_policy_model,
)
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, SimulationView, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport
from navigation import Footprint, GoalNavigator, NavigationMode

GOALS = {
    "Home": (-1.5, -1.5),
    "Behind wall": (0.0, 1.1),
    "Table front": (0.0, 1.65),
    "East bay": (1.25, -0.1),
    "North-east": (1.0, 1.5),
}
ROUTE = ("Behind wall", "East bay", "North-east", "Table front", "Home")
BOUNDS: Footprint = (-2.2, -2.2, 2.2, 2.2)
"""Region the robot may walk in and goals may be placed in."""
_SIMREADY = "Isaac/SimReady"
_WAREHOUSE = f"{_SIMREADY}/Industrial/Warehouse"
_CONTAINERS = f"{_WAREHOUSE}/Containers"

# Use the published SimReady layer versions so the scene retains its prop geometry and colliders.
_PLYWOOD_CRATE = f"{_CONTAINERS}/Sm_Crate_Plywood_B01_01/2026.10.09/sm_crate_plywood_b01_01.usd"
_BLACK_CRATE = f"{_CONTAINERS}/Sm_Crate_Black_A02_01/2026.10.09/sm_crate_black_a02_01.usd"
_BLUE_CRATE = f"{_CONTAINERS}/Sm_Crate_Blue_A01_01/2026.10.09/sm_crate_blue_a01_01.usd"
_TOWER_BOX = f"{_CONTAINERS}/Sm_Box_Cardboard_B02_01/2026.10.09/sm_box_cardboard_b02_01.usd"
PROPS = (
    # (name, asset path relative to the asset pack, (x, y, z, yaw in degrees))
    ("CrateWest", _PLYWOOD_CRATE, (-1.45, 2.5, 0.0, 0.0)),
    ("CrateEast", _PLYWOOD_CRATE, (1.45, 2.5, 0.0, 90.0)),
    (
        "Table",
        f"{_WAREHOUSE}/Equipment/Tables/Sm_Table_Metal_Stainless_A03_01/2026.10.09/sm_table_metal_stainless_a03_01.usd",
        (0.0, 2.35, 0.795, 0.0),
    ),
    ("Microphone", "Isaac/Environments/Office/Props/SM_Microphone.usd", (0.45, 2.45, 0.855, 200.0)),
    (
        "Extinguisher",
        f"{_SIMREADY}/Industrial/Safety/Sm_FireExtinguisher_Abc_A03_01/2026.10.09/sm_fireExtinguisher_abc_a03_01.usd",
        (1.65, 1.65, 0.0, 30.0),
    ),
    (
        "WetFloorSign",
        f"{_WAREHOUSE}/Signs/Safety/Sm_Sign_WetFloor_B02_01/2026.10.09/sm_sign_wetFloor_b02_01.usd",
        (2.0, -1.65, 0.0, -120.0),
    ),
    ("CaseEast", _BLACK_CRATE, (1.95, 0.9, 0.0, 80.0)),
    ("CaseSouth", _BLACK_CRATE, (0.9, -0.8, 0.0, 25.0)),
    ("WallWest", _BLUE_CRATE, (-0.35, 0.3, 0.0, 0.0)),
    ("WallEast", _BLUE_CRATE, (0.27, 0.3, 0.0, 0.0)),
    ("BoxTowerBase", _TOWER_BOX, (-2.0, 0.6, 0.0, 10.0)),
    ("BoxTowerTop", _TOWER_BOX, (-2.0, 0.6, 0.52, -5.0)),
    (
        "BoxLarge",
        f"{_CONTAINERS}/Sm_Box_Cardboard_A01_01/2026.10.08/sm_box_cardboard_a01_01.usd",
        (-2.0, -0.2, 0.0, 90.0),
    ),
    (
        "BoxSmall",
        f"{_CONTAINERS}/Sm_Box_Cardboard_D01_01/2026.10.09/sm_box_cardboard_d01_01.usd",
        (-0.9, -0.9, 0.0, 15.0),
    ),
    (
        "Bucket",
        f"{_SIMREADY}/Residential/Kitchen/Cleaning_Supplies/Sm_Bucket_Utility_Red_A02_01"
        "/2026.10.08/sm_bucket_utility_red_a02_01.usd",
        (2.0, 0.2, 0.0, 0.0),
    ),
)
_NEWTON_VARIANTS = (("Newton", "Enabled"), ("PhysX", "Disabled"), ("MuJoCo", "Disabled"))
_CONCRETE = "Isaac/Materials/Base/Masonry/Concrete_Polished/Concrete_Polished"
_ROBOT_PATH = "/World/Robot"
_OBSTACLE_HEIGHT = 0.3  # Geometry entirely above this height, such as the table top, does not block the robot.
_GOAL_PATH = "/World/Goal"
_GOAL_RING = "/World/GoalRing"
# The click ripple: three white rings, each over a dark shadow, as (path, ring index, extra width, height, color).
_RIPPLE = [
    (f"/World/Ripple/{name}{i}", i, extra, height, color)
    for i in range(3)
    for name, extra, height, color in (
        ("Shadow", 0.015, 0.012, (0.145, 0.165, 0.188)),
        ("Ring", 0.0, 0.014, (0.957, 0.945, 0.91)),
    )
]
_PULSE_PERIOD = 2.5  # Simulated seconds between goal ripples until the robot holds at the goal.
_RING_ANGLES = np.linspace(0.0, 2 * np.pi, 64, endpoint=False)
_CAMERA = "/Viewer/Camera"
_PRODUCT = f"{_CAMERA}/RenderProduct"
_ARMATURE = 0.0018  # Servo rotor inertia, kg m^2.
_GOAL_TIMEOUT = 45.0  # Simulated seconds allowed per goal.
_HOLD_BEFORE_NEXT_GOAL = 1.5  # Simulated seconds the robot holds at a goal before it gets the next one.


class Dashboard:
    """Queue navigation panel requests for the example loop and publish the navigation state.

    Args:
        goals: Named goal positions shown as buttons.
    """

    def __init__(self, goals: dict[str, tuple[float, float]]) -> None:
        self._requests: Queue[dict[str, Any]] = Queue(maxsize=64)
        self._lock = Lock()
        self._state: dict[str, Any] = {"goals": goals}

    def register_routes(self, router: Router) -> None:
        """Register session-scoped routes before the viewer starts.

        Args:
            router: HTTP router of the viewer.
        """

        def submit(request: Request) -> dict[str, bool]:
            body = request.json()
            valid = body.get("goal") in tuple(self._state["goals"]) or body.get("action") == "restart"
            if len(body) != 1 or not valid:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "invalid_request", "Unknown navigation request")
            try:
                self.request(body)
            except Full as error:
                raise ServiceError(HTTPStatus.TOO_MANY_REQUESTS, "busy", "Request queue is full") from error
            return {"queued": True}

        router.add("GET", "/navigation/state", lambda request: self.snapshot(), access=Access.SESSION)
        router.add("POST", "/navigation/request", submit, access=Access.COMMAND)

    def snapshot(self) -> dict[str, Any]:
        """Return a consistent copy of the state for panel polling.

        Returns:
            A copy of the published state.
        """
        with self._lock:
            return dict(self._state)

    def publish(self, **state: Any) -> None:
        """Replace the published state entries named by the keywords.

        Args:
            **state: State entries to replace.
        """
        with self._lock:
            self._state.update(state)

    def request(self, body: dict[str, Any]) -> None:
        """Queue a request for the example loop, such as a clicked ``point``.

        Args:
            body: Request body.
        """
        self._requests.put_nowait(body)

    def requests(self) -> list[dict[str, Any]]:
        """Return and clear the queued panel requests.

        Returns:
            The queued requests, oldest first.
        """
        return [self._requests.get_nowait() for _ in range(self._requests.qsize())]


def parse_arguments(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the inputs needed for this example.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Returns:
        Goal route and display settings.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goals", nargs="+", choices=GOALS, default=list(ROUTE), help="Goals to visit in order.")
    parser.add_argument("--headless", action="store_true", help="Run the route without the desktop viewer, then exit.")
    parser.add_argument("--duration", type=float, default=math.inf, help="Simulated seconds to run at most.")
    return parser.parse_args(argv)


def _asset_root() -> str:
    """Normalize local asset roots while preserving remote URLs.

    Returns:
        Absolute filesystem path or the configured remote asset URL.
    """
    root = get_asset_root_path()
    parsed = urllib.parse.urlsplit(root)
    if parsed.scheme == "file":
        root = urllib.request.url2pathname(
            f"//{parsed.netloc}{parsed.path}" if parsed.netloc not in {"", "localhost"} else parsed.path
        )
    if not parsed.scheme or parsed.scheme == "file" or Path(root).drive:
        root = str(Path(root).expanduser().resolve())
    return root


def _author(prim: Prim, name: str, type_name: str, value: Any) -> None:
    """Create and set a USD attribute through the Client API.

    Args:
        prim: Prims to edit.
        name: Attribute name.
        type_name: USD value type.
        value: Value to broadcast to the prims.
    """
    prim.create_attribute(name, type_name)
    prim.set_attribute_values(name, value)


def _author_scene(context: LocalContext, assets: str) -> None:
    """Author scene references and visuals before OVStage population.

    Args:
        context: Simulation context in its authoring phase.
        assets: Root directory or URL for scene assets.
    """
    from isaacsim.client.prims.lights import DistantLight, DomeLight
    from isaacsim.client.prims.shapes import Cube, Sphere

    stage = Stage(context)
    stage.define_prim("/World")
    stage.set_up_axis("Z")
    stage.set_units(meters_per_unit=1.0)
    stage.define_prim("/World/PhysicsScene", "PhysicsScene")
    ground = Cube.define(context, "/World/Ground", sizes=1.0)
    ground.set_visibilities([False])
    ground.set_local_poses(translations=[[0.0, 0.0, -0.05]])
    ground.set_local_scales([[20.0, 20.0, 0.1]])
    ground.apply_api("PhysicsCollisionAPI")
    _build_floor(context, assets)
    stage.add_reference(
        assets.rstrip("/\\") + "/Isaac/IsaacLab/Robots/PollenRobotics/MicroDuck/microduck_allcollisions.usd",
        _ROBOT_PATH,
    )
    for name, path, (x, y, z, yaw) in PROPS:
        prop_path = f"/World/Props/{name}"
        # The SimReady props have physics variants; the office microphone has none.
        variants = dict(_NEWTON_VARIANTS) if path.startswith(f"{_SIMREADY}/") else None
        stage.add_reference(assets.rstrip("/\\") + "/" + path, prop_path, variants=variants)
        prop = Xform(context, prop_path)
        prop.reset_xform_op_properties()
        angle = math.radians(yaw) / 2
        prop.set_local_poses(
            translations=[[x, y, z]],
            orientations=[[0.0, 0.0, math.sin(angle), math.cos(angle)]],
            rotation_format="xyzw",
        )
    dome = DomeLight.define(context, "/World/Dome")
    dome.set_intensities([[1000.0]])
    _author(
        dome,
        "inputs:texture:file",
        "asset",
        assets.rstrip("/\\") + "/Isaac/Environments/Skies/Cloudy/abandoned_parking_4k.hdr",
    )
    key = DistantLight.define(context, "/World/KeyLight")
    key.set_intensities([[1250.0]])
    _author(key, "inputs:angle", "float", 6.0)
    key.set_local_poses(orientations=[list(wp.quat_rpy(*map(math.radians, (-35.0, -25.0, -20.0))))])
    marker = Sphere.define(context, _GOAL_PATH, radii=0.025)
    marker.set_display_colors([[1.0, 0.7, 0.05]])
    marker.set_local_poses(translations=[[0.0, 0.0, -1.0]])
    _define_ring(context, _GOAL_RING, (1.0, 0.65, 0.08))
    for path, _, _, _, color in _RIPPLE:
        _define_ring(context, path, color)
    CameraSensor.define(context, _CAMERA).get_render_products().set_resolutions([1280, 720])


def _uninstance_scene(context: LocalContext) -> None:
    """Disable robot and prop instanceability in OVStage's retained USD composition.

    OVStage resolves the asset references first. These OpenUSD overrides preserve their composed
    properties while expanding instances that the native Newton importer cannot consume.
    Apply them before any native scene configuration or physics attachment.

    Args:
        context: Finalized simulation context.
    """
    import ovnewton
    from isaacsim.usd.ovstage import borrow_stage
    from ovstage import instancing, population
    from pxr import Usd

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
                if path.startswith((_ROBOT_PATH + "/", "/World/Props/"))
            }
        )
        for path in paths:
            population.add_usd_reference_from_string(stage, text, path)
        with stage.get_attribute_write_floor() as query:
            ordinal = query.fetch() + 1
        population.apply_usd_changes(stage, ordinal)
        # Refresh rendering data as well as physics after structural instance changes.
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


def _configure_scene(
    stage_id: int, configuration: PolicyEnvConfig, physics: dict[str, Any]
) -> tuple[str, list[Footprint]]:
    """Configure the populated OVStage before physics parses it.

    Args:
        stage_id: Finalized simulation stage.
        configuration: Exported implicit-drive configuration.
        physics: Exported contact settings.

    Returns:
        Articulation root path and prop footprints below the robot's height.
    """
    with closing(make_usd_context(Backend.OVSTAGE)) as context:
        context.attach(stage_id)
        stage = Stage(context)
        robot = Prim(context, find_matching_prim_paths(context, _ROBOT_PATH, traverse=True))
        for path, type_name in zip(robot.paths, robot.get_type_name(), strict=True):
            # Newton has no drive for the servo models; the policy's implicit PD gains replace them.
            if type_name == "NewtonActuator":
                stage.remove_prim(path)
        props = Prim(context, find_matching_prim_paths(context, "/World/Props", traverse=True))
        for path, joint, rigid in zip(
            props.paths,
            props.is_a("PhysicsJoint").numpy().flat,
            props.has_api("PhysicsRigidBodyAPI").numpy().flat,
            strict=True,
        ):
            if joint:
                stage.remove_prim(path)
            elif rigid:
                Prim(context, [path]).remove_api("PhysicsRigidBodyAPI")
        _set_contacts(context, physics["default_shape_cfg"], configuration.contact_materials.ground)
        articulation = Articulation(context, _ROBOT_PATH)
        # All MicroDuck joints are revolute; the policy replaces every gain and effort limit.
        joints = Prim(context, [path for paths in articulation.dof_paths for path in paths])
        joints.apply_api("PhysicsDriveAPI", instance_name="angular")
        for field in ("stiffness", "damping", "maxForce"):
            _author(joints, f"drive:angular:physics:{field}", "float", 0.0)
        configure_articulation(articulation, configuration)
        return articulation.root_paths[0], _prop_footprints(context)


def _prop_footprints(context: Any) -> list[Footprint]:
    """Bound the demo's prop colliders below the robot's height using their authored extents.

    Args:
        context: Populated scene context.

    Returns:
        World-space horizontal bounds of the scene props.
    """
    footprints = []
    props = Prim(context, find_matching_prim_paths(context, "/World/Props", traverse=True))
    for path, collision in zip(props.paths, props.has_api("PhysicsCollisionAPI").numpy().flat, strict=True):
        if not collision:
            continue
        prim = Prim(context, [path])
        extent = prim.get_attribute_values("extent").numpy().reshape(2, 3)
        corners = np.array([[x, y, z, 1.0] for x in extent[:, 0] for y in extent[:, 1] for z in extent[:, 2]])
        world = context.read([path], "omni:fabric:worldMatrix").numpy().reshape(4, 4)
        points = (corners @ world)[:, :3]
        low, high = points.min(axis=0), points.max(axis=0)
        if low[2] <= _OBSTACLE_HEIGHT:
            footprints.append((low[0], low[1], high[0], high[1]))
    return footprints


def _set_contacts(context: Any, shape: dict[str, float], surface: ContactMaterial) -> None:
    """Apply training contacts and servo rotor inertia to the populated scene.

    Args:
        context: OVStage authoring context.
        shape: Exported contact stiffness, damping, margin, and gap.
        surface: Exported friction and restitution.
    """
    from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial

    material = RigidBodyMaterial.define(context, "/World/Contact")
    for name, value in (
        ("staticFriction", surface.static_friction),
        ("dynamicFriction", surface.dynamic_friction),
        ("restitution", surface.restitution),
    ):
        _author(material, f"physics:{name}", "float", value)
    material.apply_api("NewtonMaterialAPI")
    _author(material, "newton:contactStiffness", "float", shape["ke"])
    _author(material, "newton:contactDamping", "float", shape["kd"])
    prims = Prim(context, find_matching_prim_paths(context, "/World", traverse=True))
    for path, collision, revolute in zip(
        prims.paths,
        prims.has_api("PhysicsCollisionAPI").numpy().flat,
        prims.is_a("PhysicsRevoluteJoint").numpy().flat,
        strict=True,
    ):
        prim = Prim(context, [path])
        if collision:
            prim.apply_api("NewtonCollisionAPI")
            _author(prim, "newton:contactMargin", "float", shape["margin"])
            _author(prim, "newton:contactGap", "float", shape["gap"])
            Xform(context, path).bind_materials(material, purpose="physics", weaker_than_descendants=[False])
        if revolute:
            prim.apply_api("NewtonJointAPI")
            _author(prim, "newton:armature", "float", _ARMATURE)
            # Native import needs explicit defaults: unlimited velocity and engine-default limit gains.
            for name, value in (
                ("velocityLimit", math.inf),
                ("limitStiffness", -math.inf),
                ("limitDamping", -math.inf),
            ):
                _author(prim, f"newton:{name}", "float", value)
            # MuJoCo damping is per radian; Newton's revolute joint damping is per degree.
            damping = prim.get_attribute_values("mjc:damping").numpy().item()
            _author(prim, "newton:damping", "float", damping * math.pi / 180.0)


def _ring_points(center: tuple[float, float], radius: float, width: float, height: float) -> np.ndarray:
    """Return the inner and outer vertices of a flat 64-segment annulus around a floor point.

    Args:
        center: Floor point ``(x, y)`` in meters.
        radius: Ring radius in meters.
        width: Ring width in meters.
        height: Ring height above the floor in meters.

    Returns:
        The ring vertices as float32 ``(x, y, z)`` rows.
    """
    radii = np.array([max(0.0, radius - width / 2), radius + width / 2])
    x = center[0] + np.cos(_RING_ANGLES)[:, None] * radii
    y = center[1] + np.sin(_RING_ANGLES)[:, None] * radii
    return np.stack([x, y, np.full_like(x, height)], axis=-1).reshape(-1, 3).astype(np.float32)


def _define_ring(context: LocalContext, path: str, color: tuple[float, float, float]) -> None:
    """Author an annulus below the floor; the control loop writes its points.

    Args:
        context: Scene authoring context.
        path: Mesh prim path.
        color: Ring color.
    """
    from isaacsim.client.prims.materials.visual_materials import PreviewSurfaceMaterial
    from isaacsim.client.prims.meshes import Mesh

    mesh = Mesh.define(context, path)
    mesh.set_points(_ring_points((0.0, 0.0), 0.0, 0.0, -1.0)[None])
    mesh.set_face_specifications(
        vertex_counts=[[4] * 64],
        vertex_indices=[[k for j in range(64) for k in (2 * j, 2 * j + 1, 2 * (j + 1) % 128 + 1, 2 * (j + 1) % 128)]],
    )
    mesh.set_subdivision_specifications(subdivision_schemes=["none"])
    _author(mesh, "doubleSided", "bool", True)
    # The points move at runtime, so the extent covers the whole floor.
    _author(mesh, "extent", "float3[]", [[[-2.6, -2.6, -1.0], [2.6, 2.6, 0.02]]])
    material = PreviewSurfaceMaterial.define(context, f"/World/Looks{path}")
    material.set_input_values("diffuseColor", [color])
    mesh.bind_materials(material)


def _build_floor(context: LocalContext, assets: str) -> None:
    """Author a 5.2 m polished concrete floor over the invisible ground collider.

    Args:
        context: Scene authoring context.
        assets: Asset root containing the floor textures.
    """
    from isaacsim.client.prims.materials.visual_materials import PreviewSurfaceMaterial
    from isaacsim.client.prims.meshes import Mesh

    floor = Mesh.define(context, "/World/Floor")
    floor.set_points([[[x, y, 0.0] for x, y in ((-2.6, -2.6), (2.6, -2.6), (2.6, 2.6), (-2.6, 2.6))]])
    floor.set_face_specifications(vertex_counts=[[4]], vertex_indices=[[0, 1, 2, 3]])
    floor.set_subdivision_specifications(subdivision_schemes=["none"])
    _author(floor, "primvars:st", "texCoord2f[]", [[[0.0, 0.0], [2.6, 0.0], [2.6, 2.6], [0.0, 2.6]]])
    floor.set_property_metadata("primvars:st", "interpolation", "vertex")
    material = PreviewSurfaceMaterial.define(context, "/World/Looks/Concrete")
    # The material's shader path is part of the Client material layout.
    surface = material.shaders
    stage = Stage(context)
    reader_path = "/World/Looks/Concrete/St"
    stage.define_prim(reader_path, "Shader")
    reader = Prim(context, [reader_path])
    _author(reader, "info:id", "token", "UsdPrimvarReader_float2")
    _author(reader, "inputs:varname", "token", "st")
    _author(reader, "outputs:result", "float2", [[0.0, 0.0]])
    for name, output, target, type_name, color_space in (
        ("BaseColor", "rgb", "diffuseColor", "color3f", "sRGB"),
        ("ORM", "g", "roughness", "float", "raw"),
        ("Normal", "rgb", "normal", "normal3f", "raw"),
    ):
        texture_path = f"/World/Looks/Concrete/{name}"
        stage.define_prim(texture_path, "Shader")
        texture = Prim(context, [texture_path])
        _author(texture, "info:id", "token", "UsdUVTexture")
        _author(texture, "inputs:file", "asset", assets.rstrip("/\\") + f"/{_CONCRETE}_{name}.png")
        for field, value in (("sourceColorSpace", color_space), ("wrapS", "repeat"), ("wrapT", "repeat")):
            _author(texture, f"inputs:{field}", "token", value)
        texture.create_attribute("inputs:st", "float2")
        context.set_prim_attribute_connections([texture_path], "inputs:st", [[reader_path + ".outputs:result"]])
        if name == "Normal":
            _author(texture, "inputs:scale", "float4", [[2.0, 2.0, 2.0, 1.0]])
            _author(texture, "inputs:bias", "float4", [[-1.0, -1.0, -1.0, 0.0]])
        texture.create_attribute(f"outputs:{output}", "float3" if output == "rgb" else "float")
        surface.create_attribute(f"inputs:{target}", type_name)
        context.set_prim_attribute_connections(
            surface.paths, f"inputs:{target}", [[texture_path + f".outputs:{output}"]]
        )
    floor.bind_materials(material)


def reset_articulation(robot: Articulation, configuration: PolicyEnvConfig) -> None:
    """Restore the exported joint state and root pose.

    Args:
        robot: Simulated robot.
        configuration: Exported environment configuration.
    """
    positions, velocities = configuration.scene_entity_joint_default_state("robot", robot.dof_names)

    def array(value: object) -> wp.array:
        return wp.array([value], dtype=wp.float32, device="cpu")

    robot.set_dof_positions(array(positions))
    robot.set_dof_velocities(array(velocities))
    robot.set_dof_position_targets(array(positions))
    robot.set_dof_velocity_targets(array([0.0] * len(positions)))
    robot.set_dof_efforts(array([0.0] * len(positions)))
    initial = configuration.scene_entity_initial_state("robot")
    robot.set_world_poses(
        positions=array(initial.position), orientations=array(initial.orientation), rotation_format="xyzw"
    )
    robot.set_velocities(linear_velocities=array([0.0] * 3), angular_velocities=array([0.0] * 3))


def main(argv: list[str] | None = None) -> int:
    """Create the scene, walk the robot to its goals, and close simulation resources.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Returns:
        Number of goals reached.
    """
    args = parse_arguments(argv)
    assets = _asset_root()
    bundled = Path(__file__).parent / "robot_policy" / "bundled"
    artifact = PolicyArtifact.from_files(
        bundled / "onnx/microduck/newton/policy.onnx",
        bundled / "microduck/env.yaml",
        bundled / "microduck/IO_descriptors.yaml",
    )
    configuration = PolicyEnvConfig.from_file(artifact.env_config_path)
    timing = configuration.timing
    physics_settings = yaml.safe_load(Path(artifact.env_config_path).read_text())["sim"]["physics"]
    dashboard = Dashboard(GOALS)
    goals = [(name, GOALS[name]) for name in args.goals]
    total_goals = len(goals)
    reached = 0

    def control(context: LocalContext, view: SimulationView) -> Iterator[None]:
        """Run the policy at the physics rate and the navigator at the policy rate.

        Args:
            context: Finalized local context.
            view: Simulation view for scene writes.

        Yields:
            Once per physics step.
        """
        nonlocal goals, total_goals, reached
        robot = Articulation(context, root_path)
        reset_articulation(robot, configuration)
        io = ArticulationPolicyAdapter(robot)
        bound = bind_policy(derive_binding(artifact.load_descriptor()), robot_joint_space=tuple(robot.dof_names))
        model = load_policy_model(artifact, bound, runtime="warp-nn")
        try:
            controller = IsaacLabPolicyController(model, bound, robot_spec=io.robot_spec)
        except Exception:
            model.close()
            raise
        cleanup.callback(controller.close)
        controller.reset(t=0.0)
        marker = np.eye(4)
        ripple_start, ripple_point = -np.inf, None
        ripple_paths = [path for path, _, _, _, _ in _RIPPLE]

        def animate(t: float) -> None:
            """Grow the ripple rings from the goal; repeat until the robot holds at the goal.

            Args:
                t: Simulation time in seconds.
            """
            nonlocal ripple_start, ripple_point
            goal = navigator.goal
            if goal != ripple_point:
                ripple_start, ripple_point = t, goal
                if goal is None:
                    paths = [_GOAL_PATH, _GOAL_RING, *ripple_paths]
                    view.write(paths, "visibility", ["invisible"] * len(paths))
                    return
                marker[3, :3] = (*goal, 0.025)
                view.write(_GOAL_PATH, "omni:xform", marker.reshape(1, 16))
                view.write(_GOAL_RING, "points", _ring_points(goal, 0.12, 0.012, 0.007)[None])
                view.write([_GOAL_PATH, _GOAL_RING], "visibility", ["inherited", "inherited"])
            elif t - ripple_start > _PULSE_PERIOD and navigator.mode != NavigationMode.HOLD:
                ripple_start = t
            if goal is None or t - ripple_start > 1.5:
                return
            points, visibility = [], []
            for _, i, extra, height, _ in _RIPPLE:
                u = min(max(t - ripple_start - 0.14 * i, 0.0), 1.0)
                radius = 0.48 * (0.06 + 0.94 * (1.0 - (1.0 - u) ** 3))
                points.append(_ring_points(goal, radius, 0.018 - 0.009 * u + extra, height))
                visibility.append("inherited" if 0.0 < u < 1.0 else "invisible")
            view.write(ripple_paths, "points", np.array(points))
            view.write(ripple_paths, "visibility", visibility)

        # The time-zero activation publishes the reset pose without integrating.
        yield
        goal = goal_name = None
        goal_started = 0.0
        next_goal_at = 0.0  # Simulated time at which the next queued goal starts; None while one is active.
        tick = 0
        while True:
            t = tick * timing.physics_dt
            # Implicit drives hold their targets between policy updates.
            if tick % timing.decimation == 0:
                state = io.read()
                x, y, _ = state.sites.positions.numpy()[0]
                qx, qy, qz, w = state.sites.orientations.numpy()[0]
                if t >= args.duration:
                    return
                restart = False
                for request in dashboard.requests():
                    if "action" in request:
                        restart = True
                    else:
                        total_goals += 1  # Count submissions even if superseded or rejected.
                        name = request.get("goal", "Clicked point")
                        goals, next_goal_at = [(name, request.get("point") or GOALS[name])], t
                if goals and next_goal_at is not None and t >= next_goal_at:
                    goal_name, goal = goals.pop(0)
                    navigator.set_goal(goal)
                    goal_started, next_goal_at = t, None
                    print(f"Goal {goal_name!r} at {goal}")
                elif not goals and next_goal_at is not None and args.headless:
                    return
                yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                up = 1 - 2 * (qx * qx + qy * qy)
                velocity, fallen = navigator.update(t, (x, y), yaw, up)
                resetting = restart or fallen
                desired = None
                if resetting:
                    # Physics applies the reset before its next step, so this tick keeps the reset targets and the
                    # next control tick reads the reset state.
                    reset_articulation(robot, configuration)
                    controller.reset(t=t)
                    navigator.reset(t)
                    x, y = configuration.scene_entity_initial_state("robot").position[:2]
                else:
                    # Build a fresh command state each control step.
                    command = controller.robot_spec.spatial_state(
                        linear_velocities=wp.array(
                            [velocity[0], velocity[1], 0.0], dtype=wp.float32, device="cpu"
                        ).reshape((1, 3)),
                        angular_velocities=wp.array([0.0, 0.0, velocity[2]], dtype=wp.float32, device="cpu").reshape(
                            (1, 3)
                        ),
                        as_robot_state=True,
                    )
                    desired = controller.forward(estimated_state=state, setpoint_state=command, t=t)
                if next_goal_at is None and navigator.goal is None:
                    next_goal_at = t  # The navigator rejected the goal.
                elif next_goal_at is None:
                    distance = math.dist(goal, (x, y))
                    if navigator.mode == NavigationMode.HOLD and distance < navigator.config.arrive_radius:
                        reached += 1
                        next_goal_at = t + _HOLD_BEFORE_NEXT_GOAL
                        print(f"  reached in {t - goal_started:.1f} s (error {distance:.3f} m)")
                    elif t - goal_started > _GOAL_TIMEOUT:
                        next_goal_at = t + _HOLD_BEFORE_NEXT_GOAL
                        print(
                            f"  timed out at {distance:.2f} m (mode {navigator.mode.name}, notice {navigator.notice!r})"
                        )
                dashboard.publish(
                    goal_name=goal_name if navigator.goal is not None else None,
                    mode=navigator.mode.name.replace("_", " ").title(),
                    notice=navigator.notice,
                    reached=reached,
                    restarts=navigator.restarts,
                )
                if desired is not None:
                    io.apply(desired)
            tick += 1
            if tick % timing.render_interval == 0:
                animate(t)
            yield

    physics_hz = Fraction(1) / Fraction(str(timing.physics_dt))
    physics_rate = RationalRate(physics_hz.numerator, physics_hz.denominator)
    frame_rate = RationalRate(physics_hz.numerator, physics_hz.denominator * timing.render_interval)
    physics_config = PhysicsConfig()
    physics_config.engine = "newton"
    physics_config.rate = physics_rate
    solver = physics_settings["solver_cfg"]
    # The articulation reset setters accept only CPU arrays.
    physics_config.engine_config = NewtonConfig(
        device="cpu",
        solver=MuJoCoSolverConfig(
            njmax=solver["njmax"],
            nconmax=solver["nconmax"],
            iterations=solver["iterations"],
            ls_iterations=solver["ls_iterations"],
            integrator=solver["integrator"],
            cone=solver["cone"],
            impratio=solver["impratio"],
        ),
    )
    renderer_config = RendererConfig()
    renderer_config.provider_config = RtxConfig()
    renderer_config.render_products = [_PRODUCT]
    renderer_config.rate = frame_rate
    with ExitStack() as cleanup:
        physics = make_physics(physics_config)
        cleanup.callback(physics.close)
        PhysicsManager.get_instance().switch_physics_engine("newton")
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_scene(context, assets)
        context.finalize()
        _uninstance_scene(context)
        root_path, obstacles = _configure_scene(context.stage_id, configuration, physics_settings)
        navigator = GoalNavigator(obstacles, BOUNDS)
        # First-use shader compilation can take minutes.
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        cleanup.enter_context(simulation)
        simulation.create()

        def click(origin: np.ndarray, direction: np.ndarray) -> None:
            if origin[2] > 0 > direction[2]:
                dashboard.request({"point": (origin - origin[2] / direction[2] * direction)[:2].tolist()})

        viewport = Viewport(
            RenderProductSource(context, _PRODUCT),
            navigation=CameraNavigation(path=_CAMERA, eye=(3.6, -4.8, 3.4), target=(0.0, 0.3, 0.0)),
            on_click=click,
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="MicroDuck navigation",
                application_id="robot-policy-navigation",
                panels=["viewports", "navigation"],
                layout={
                    "type": "split",
                    "direction": "horizontal",
                    "children": [{"panel": "viewport:0", "size": 0.72}, {"panel": "navigation", "size": 0.28}],
                },
                renderer=Path(__file__).with_name("dashboard"),
                desktop=not args.headless,
                rate=frame_rate,
            ),
        )
        dashboard.register_routes(viewer.router)
        cleanup.enter_context(viewer)
        participant = PythonParticipant(lambda view: control(context, view), rate=physics_rate)
        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("control", participant, position=2)
        simulation.attach_participant("physics", physics, position=3, output_rate=frame_rate)
        if not args.headless:  # Headless runs check physics and the policy, not images.
            renderer = make_renderer(renderer_config)
            cleanup.callback(renderer.close)
            simulation.attach_participant("renderer", renderer, position=4)
            viewer.wait_until_ready(simulation, suspend=("control", "physics"))
        clock = FrameClock(frame_rate, realtime=not args.headless)
        while viewer.alive and not participant.done:
            simulation.step(clock.next_interval_ns())

    print(f"Reached {reached} of {total_goals} goals; restarts {navigator.restarts}.")
    return reached


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
