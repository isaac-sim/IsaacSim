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

"""Corner scene for the MicroDuck navigation example, built from public SimReady props."""

from __future__ import annotations

import math
from collections.abc import Sequence

import isaacsim.core.experimental.utils.stage as stage_utils
import omni.usd
from isaacsim.robot.policy.examples.utils.navigation import Footprint
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

ROBOT_PATH = "/World/MicroDuck"
GOAL_PATH = "/World/Goal"
_GOAL_RADIUS = 0.025
_PROPS_PATH = "/World/Props"
OVERVIEW_EYE = (3.6, -4.8, 3.4)
OVERVIEW_TARGET = (0.0, 0.3, 0.0)

SPAWN_POSITION = (-1.5, -1.5, 0.12)
SPAWN_YAW = math.radians(45.0)
WALKABLE_BOUNDS: Footprint = (-2.2, -2.2, 2.2, 2.2)
"""Region the robot may walk in and goals may be placed in, inside the 5.2 m floor."""
_OBSTACLE_HEIGHT = 0.3  # Geometry entirely above this height (the table top) does not block the robot.

GOAL_PRESETS = {
    "Home": (-1.5, -1.5),
    "Behind wall": (0.0, 1.1),
    "Table front": (0.0, 1.65),
    "East bay": (1.25, -0.1),
    "North-east": (1.0, 1.5),
}

_WAREHOUSE = "Isaac/SimReady/Industrial/Warehouse"
_PROPS = (
    # (name, asset key relative to the assets root, (x, y, z, yaw in degrees))
    (
        "CrateWest",
        f"{_WAREHOUSE}/Containers/Sm_Crate_Plywood_B02_01/2026.10.09/sm_crate_plywood_b02_01.usd",
        (-1.45, 2.5, 0.0, 0.0),
    ),
    (
        "CrateEast",
        f"{_WAREHOUSE}/Containers/Sm_Crate_Plywood_B02_01/2026.10.09/sm_crate_plywood_b02_01.usd",
        (1.45, 2.5, 0.0, 90.0),
    ),
    (
        "Table",
        f"{_WAREHOUSE}/Equipment/Tables/Sm_Table_Metal_Stainless_A03_01/2026.10.09/sm_table_metal_stainless_a03_01.usd",
        (0.0, 2.35, 0.795, 0.0),
    ),
    ("Microphone", "Isaac/Environments/Office/Props/SM_Microphone.usd", (0.45, 2.45, 0.855, 200.0)),
    (
        "Extinguisher",
        "Isaac/SimReady/Industrial/Safety/Sm_FireExtinguisher_Abc_A03_01/2026.10.09/sm_fireExtinguisher_abc_a03_01.usd",
        (1.65, 1.65, 0.0, 30.0),
    ),
    (
        "WetFloorSign",
        f"{_WAREHOUSE}/Signs/Safety/Sm_Sign_WetFloor_B02_01/2026.10.09/sm_sign_wetFloor_b02_01.usd",
        (2.0, -1.65, 0.0, -120.0),
    ),
    ("CaseEast", f"{_WAREHOUSE}/Containers/Sm_Case_A01_01/2026.10.08/sm_case_a01_01.usd", (1.95, 0.9, 0.0, 80.0)),
    ("CaseSouth", f"{_WAREHOUSE}/Containers/Sm_Case_A01_01/2026.10.08/sm_case_a01_01.usd", (0.9, -0.8, 0.0, 25.0)),
    (
        "WallWest",
        f"{_WAREHOUSE}/Containers/Sm_Crate_Blue_A01_01/2026.10.09/sm_crate_blue_a01_01.usd",
        (-0.35, 0.3, 0.0, 0.0),
    ),
    (
        "WallEast",
        f"{_WAREHOUSE}/Containers/Sm_Crate_Blue_A01_01/2026.10.09/sm_crate_blue_a01_01.usd",
        (0.27, 0.3, 0.0, 0.0),
    ),
    (
        "BoxTowerBase",
        f"{_WAREHOUSE}/Containers/Sm_Box_Cardboard_B02_01/2026.10.09/sm_box_cardboard_b02_01.usd",
        (-2.0, 0.6, 0.0, 10.0),
    ),
    (
        "BoxTowerTop",
        f"{_WAREHOUSE}/Containers/Sm_Box_Cardboard_B02_01/2026.10.09/sm_box_cardboard_b02_01.usd",
        (-2.0, 0.6, 0.52, -5.0),
    ),
    (
        "BoxLarge",
        f"{_WAREHOUSE}/Containers/Sm_Box_Cardboard_A01_01/2026.10.08/sm_box_cardboard_a01_01.usd",
        (-2.0, -0.2, 0.0, 90.0),
    ),
    (
        "BoxSmall",
        f"{_WAREHOUSE}/Containers/Sm_Box_Cardboard_D01_01/2026.10.09/sm_box_cardboard_d01_01.usd",
        (-0.9, -0.9, 0.0, 15.0),
    ),
    (
        "Bucket",
        "Isaac/SimReady/Residential/Kitchen/Cleaning_Supplies/Sm_Bucket_Utility_Red_A02_01/2026.10.08/sm_bucket_utility_red_a02_01.usd",
        (2.0, 0.2, 0.0, 0.0),
    ),
)
_NEWTON_VARIANTS = (("Newton", "Enabled"), ("PhysX", "Disabled"), ("MuJoCo", "Disabled"))
RIPPLE_PATH = "/World/GoalRipple"
_RING_DIRECTIONS = [(math.cos(i * math.pi / 32), math.sin(i * math.pi / 32)) for i in range(64)]


def build_scene(assets_root: str) -> list[Footprint]:
    """Author the floor, lights, props, and goal marker.

    Props are static colliders: their rigid body APIs are removed after referencing.

    Args:
        assets_root: Isaac Sim assets root path.

    Returns:
        Obstacle footprints of the prop geometry that reaches below 0.3 m.
    """
    stage = omni.usd.get_context().get_stage()
    _build_floor(stage, assets_root)
    _build_lights(stage, assets_root)
    for name, key, (x, y, z, yaw) in _PROPS:
        prim = stage_utils.add_reference_to_stage(f"{assets_root}/{key}", f"{_PROPS_PATH}/{name}")
        variant_sets = prim.GetVariantSets()
        for variant_set, selection in _NEWTON_VARIANTS:
            if variant_sets.HasVariantSet(variant_set):
                variant_sets.GetVariantSet(variant_set).SetVariantSelection(selection)
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        xform.AddRotateZOp().Set(yaw)
        # Static colliders: Newton places shapes of disabled rigid bodies at the origin, so remove the API.
        for descendant in Usd.PrimRange(prim):
            if descendant.HasAPI(UsdPhysics.RigidBodyAPI):
                descendant.RemoveAPI(UsdPhysics.RigidBodyAPI)
    _build_goal_marker(stage)
    # One footprint per prop mesh, so the table top above the robot does not block the floor under it.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    footprints = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(_PROPS_PATH), Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        low, high = bounds.GetMin(), bounds.GetMax()
        if low[2] <= _OBSTACLE_HEIGHT:
            footprints.append((low[0], low[1], high[0], high[1]))
    return footprints


def _build_floor(stage: Usd.Stage, assets_root: str) -> None:
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(5.2, 5.2, 0.1))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    binding = UsdShade.MaterialBindingAPI.Apply(floor.GetPrim())

    physics_material = UsdShade.Material.Define(stage, "/World/Looks/FloorPhysics")
    material_api = UsdPhysics.MaterialAPI.Apply(physics_material.GetPrim())
    material_api.CreateStaticFrictionAttr(1.0)
    material_api.CreateDynamicFrictionAttr(1.0)
    # Match the training contact stiffness; Newton's stiffer default sometimes makes the solver diverge.
    physics_material.GetPrim().ApplyAPI("NewtonMaterialAPI")
    physics_material.GetPrim().GetAttribute("newton:contactStiffness").Set(2500.0)
    binding.Bind(physics_material, materialPurpose="physics")

    looks = UsdShade.Material.Define(stage, "/World/Looks/Concrete")
    shader = UsdShade.Shader.Define(stage, "/World/Looks/Concrete/Shader")
    shader.SetSourceAsset(f"{assets_root}/Isaac/Materials/Base/Masonry/Concrete_Polished.mdl", "mdl")
    shader.SetSourceAssetSubIdentifier("Concrete_Polished", "mdl")
    shader.CreateInput("project_uvw", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(0.5, 0.5))
    looks.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    binding.Bind(looks)


def _build_lights(stage: Usd.Stage, assets_root: str) -> None:
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(1000.0)
    dome.CreateTextureFileAttr(f"{assets_root}/Isaac/Environments/Skies/Studio/photo_studio_01_4k.hdr")
    key = UsdLux.DistantLight.Define(stage, "/World/Lights/Key")
    key.CreateAngleAttr(6.0)
    key.CreateIntensityAttr(1250.0)
    key.AddRotateXYZOp().Set(Gf.Vec3f(-35.0, -25.0, -20.0))


def _build_goal_marker(stage: Usd.Stage) -> None:
    # A small sphere and an orange floor ring without collision.
    marker = UsdGeom.Sphere.Define(stage, GOAL_PATH)
    marker.CreateRadiusAttr(_GOAL_RADIUS)
    marker.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.7, 0.05)])
    home = GOAL_PRESETS["Home"]
    marker.AddTranslateOp().Set(Gf.Vec3d(home[0], home[1], _GOAL_RADIUS))
    ring = UsdGeom.BasisCurves.Define(stage, f"{GOAL_PATH}/Ring")
    ring.CreateTypeAttr("linear")
    ring.CreateWrapAttr("periodic")
    ring.CreateCurveVertexCountsAttr([len(_RING_DIRECTIONS)])
    ring.CreatePointsAttr([Gf.Vec3f(0.12 * x, 0.12 * y, -0.018) for x, y in _RING_DIRECTIONS])
    ring.CreateWidthsAttr([0.012])
    ring.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    ring.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.65, 0.08)])


def ring_points(radius: float, width: float, height: float) -> list[Gf.Vec3f]:
    """Return the inner and outer vertices of a flat annulus with 64 segments.

    Args:
        radius: Center-line radius in meters.
        width: Band width in meters.
        height: Height above the floor in meters.
    """
    inner, outer = max(0.0, radius - width / 2), radius + width / 2
    return [Gf.Vec3f(x * r, y * r, height) for x, y in _RING_DIRECTIONS for r in (inner, outer)]


def create_ripple(stage: Usd.Stage) -> tuple[UsdGeom.Xform, list[tuple]]:
    """Author the hidden click ripple: three white floor rings, each over a dark shadow.

    Args:
        stage: Stage to author on.

    Returns:
        The ripple root and, per mesh, ``(ring index, mesh, opacity input, extra width, height, alpha scale)``.
    """
    root = UsdGeom.Xform.Define(stage, RIPPLE_PATH)
    indices = [k for j in range(64) for k in (2 * j, 2 * j + 1, 2 * ((j + 1) % 64) + 1, 2 * ((j + 1) % 64))]
    parts = []
    for i in range(3):
        for name, color, extra, height, alpha in (
            ("Shadow", (0.145, 0.165, 0.188), 0.015, 0.012, 0.25),
            ("Ring", (0.957, 0.945, 0.91), 0.0, 0.014, 1.0),
        ):
            mesh = UsdGeom.Mesh.Define(stage, f"{RIPPLE_PATH}/{name}{i}")
            mesh.MakeInvisible()
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreateDoubleSidedAttr(True)
            mesh.CreateFaceVertexCountsAttr([4] * 64)
            mesh.CreateFaceVertexIndicesAttr(indices)
            mesh.CreatePointsAttr(ring_points(0.0, 0.0, height))
            mesh.CreateExtentAttr([Gf.Vec3f(-0.52, -0.52, height), Gf.Vec3f(0.52, 0.52, height)])
            material = UsdShade.Material.Define(stage, f"{RIPPLE_PATH}/Looks/{name}{i}")
            shader = UsdShade.Shader.Define(stage, f"{material.GetPath()}/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            # No emission: RTX real-time does not attenuate emission by opacity, so emissive rings never fade.
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            opacity = shader.CreateInput("opacity", Sdf.ValueTypeNames.Float)
            opacity.Set(0.0)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
            parts.append((i, mesh, opacity, extra, height, alpha))
    return root, parts


def get_goal_marker_position(stage: Usd.Stage) -> tuple[float, float] | None:
    """Return the goal marker's world XY position, or ``None`` if the marker is missing.

    Args:
        stage: Stage holding the marker.
    """
    translate = stage.GetAttributeAtPath(f"{GOAL_PATH}.xformOp:translate")
    return tuple(translate.Get())[:2] if translate else None


def set_goal_marker_position(stage: Usd.Stage, position: Sequence[float]) -> None:
    """Move the goal marker to a world XY position on the floor.

    Args:
        stage: Stage holding the marker.
        position: Target ``(x, y)`` in meters.
    """
    translate = stage.GetAttributeAtPath(f"{GOAL_PATH}.xformOp:translate")
    if translate:
        translate.Set(Gf.Vec3d(position[0], position[1], _GOAL_RADIUS))
