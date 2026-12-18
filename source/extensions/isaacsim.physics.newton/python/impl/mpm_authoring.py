# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""MPM authoring in the active Kit stage."""

from __future__ import annotations

import math

import isaacsim.core.experimental
import numpy as np
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from .utils import switch_newton_solver


def create_mpm_domain(
    path: str,
    *,
    shape: str = "box",
    size: tuple[float, float, float] = (0.4, 0.4, 0.4),
    spacing: float = 0.01,
    center: tuple[float, float, float] | None = None,
    material: str = "sand",
    ground: bool = True,
) -> Usd.Prim:
    """Create a sampled MPM region and material in the current, stopped Kit stage.

    Reuse the stage's MPM scene, or create one beneath the new domain if none
    exists. Existing scenes using another solver must be switched explicitly.
    The domain contains editable Points, a physics material and an optional
    static floor. Its size is an initial sampling volume, not a simulation bound.

    Args:
        path: Unused absolute prim path with an existing parent.
        shape: ``box`` or ``sphere`` (an ellipsoid when size differs by axis).
        size: Sampling volume dimensions in stage units.
        spacing: Particle spacing and width in stage units.
        center: Initial particle center in stage units; defaults to one unit up.
        material: Constitutive preset: ``sand``, ``snow`` or ``jelly``.
        ground: Create a static floor at the domain's origin.

    Returns:
        The domain Xform prim. Material parameters are editable under Material.

    Raises:
        ValueError: Invalid sampling parameters, occupied path or incompatible scene.
        RuntimeError: No active stage, playback is active, or required schemas are missing.
    """
    stage = omni.usd.get_context().get_stage()
    if stage is None or not isaacsim.core.experimental.utils.app.is_stopped():
        raise RuntimeError("Create MPM domains in an open, stopped stage")
    domain_path = Sdf.Path(path)
    if not domain_path.IsAbsolutePath() or not domain_path.IsPrimPath() or domain_path == Sdf.Path.absoluteRootPath:
        raise ValueError("MPM domain path must be an absolute prim path")
    existing = stage.GetPrimAtPath(domain_path)
    occupied = bool(existing) and existing.IsDefined()
    if occupied or not stage.GetPrimAtPath(domain_path.GetParentPath()):
        raise ValueError("MPM domain path must be unused and its parent must exist")
    presets = {
        # young, poisson, friction, pressure, tension, hardening, dilatancy, color
        "sand": (1.0e15, 0.3, 0.68, 1.0e12, 0.0, 0.0, 0.0, (0.76, 0.55, 0.25)),
        "snow": (1.4e6, 0.3, 0.5, 1.4e6, 0.2, 10.0, 1.0, (0.85, 0.92, 1.0)),
        "jelly": (5.0e4, 0.45, 0.5, 1.0e15, 1.0, 0.0, 1.0, (0.3, 0.65, 0.9)),
    }
    if shape not in ("box", "sphere") or material not in presets:
        raise ValueError("Choose box or sphere and a sand, snow or jelly material")
    dimensions = np.asarray(size, dtype=np.float64)
    if dimensions.shape != (3,) or not np.isfinite(dimensions).all() or (dimensions <= 0).any():
        raise ValueError("size must contain three finite positive dimensions")
    if not math.isfinite(spacing) or spacing <= 0 or (dimensions < spacing).any():
        raise ValueError("spacing must be finite, positive and no larger than any dimension")
    # Check in floating point before converting to int to reject even extremely
    # small spacing without overflowing the sample count.
    ratios = dimensions / spacing
    if not np.isfinite(ratios).all() or np.prod(np.floor(ratios + 1e-10)) > 1_000_000:
        raise ValueError("Sampling exceeds one million particles; increase spacing or reduce the domain size")
    counts = np.floor(ratios + 1e-10).astype(np.int64)
    up = 2 if UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z else 1
    origin = np.zeros(3) if center is None else np.asarray(center, dtype=np.float64)
    if center is None:
        origin[up] = 1.0
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError("center must contain three finite coordinates")
    scenes = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    if len(scenes) > 1 or (scenes and not scenes[0].HasAPI("NewtonMPMSceneAPI")):
        raise ValueError("MPM requires a single PhysicsScene with NewtonMPMSceneAPI; select the MPM solver first")
    registry = Usd.SchemaRegistry()
    for schema in (
        "NewtonMPMSceneAPI",
        "NewtonMPMMaterialAPI",
        "NewtonPointsDeformableSimAPI",
        "OmniPhysicsDeformableBodyAPI",
    ):
        if not registry.FindAppliedAPIPrimDefinition(schema):
            raise RuntimeError(f"Required MPM schema is not registered: {schema}")

    axes = [(np.arange(int(n)) - (int(n) - 1) / 2) * spacing for n in counts]
    positions = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    if shape == "sphere":
        positions = positions[np.sum((positions / (dimensions * 0.5)) ** 2, axis=1) <= 1.0]
    if not len(positions):
        raise ValueError("Sampling produced no particles; reduce spacing")
    positions = np.asarray(positions + origin, dtype=np.float32)
    length_unit = UsdGeom.GetStageMetersPerUnit(stage) if stage.HasAuthoredMetadata("metersPerUnit") else 1.0
    mass_unit = UsdPhysics.GetStageKilogramsPerUnit(stage) if stage.HasAuthoredMetadata("kilogramsPerUnit") else 1.0
    young, poisson, friction, pressure, tension, hardening, dilatancy, color = presets[material]

    try:
        domain = UsdGeom.Xform.Define(stage, domain_path).GetPrim()
        if scenes:
            scene = scenes[0]
            switch_newton_solver("mpm", scene)
        else:
            # Apply the solver before defining the typed scene: Kit's scene
            # discovery callback would otherwise first attach its default solver.
            scene_path = domain_path.AppendChild("PhysicsScene")
            scene = stage.DefinePrim(scene_path)
            switch_newton_solver("mpm", scene)
            scene = UsdPhysics.Scene.Define(stage, scene_path).GetPrim()
            scene.GetAttribute("newton:mpm:voxelSize").Set(spacing * 2)
            scene.GetAttribute("newton:timeStepsPerSecond").Set(120)
        physics_material = UsdShade.Material.Define(stage, domain_path.AppendChild("Material"))
        mat = physics_material.GetPrim()
        mat.ApplyAPI("NewtonMPMMaterialAPI")
        UsdPhysics.MaterialAPI.Apply(mat).CreateDensityAttr(1000.0 * length_unit**3 / mass_unit)
        for name, value in {
            "youngsModulus": young * length_unit / mass_unit,
            "poissonsRatio": poisson,
            "internalFriction": friction,
            "yieldPressure": pressure * length_unit / mass_unit,
            "tensileYieldRatio": tension,
            "hardening": hardening,
            "dilatancy": dilatancy,
        }.items():
            mat.GetAttribute(f"newton:mpm:{name}").Set(value)
        points = UsdGeom.Points.Define(stage, domain_path.AppendChild("Particles"))
        prim = points.GetPrim()
        prim.ApplyAPI("NewtonPointsDeformableSimAPI")
        prim.ApplyAPI("OmniPhysicsDeformableBodyAPI")
        prim.CreateRelationship("omniphysics:simulationOwner", custom=False).SetTargets([scene.GetPath()])
        points.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(positions))
        points.CreateVelocitiesAttr(Vt.Vec3fArray.FromNumpy(np.zeros_like(positions)))
        points.CreateWidthsAttr([spacing])
        points.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        points.CreateIdsAttr(Vt.Int64Array.FromNumpy(np.arange(len(positions), dtype=np.int64)))
        points.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        points.CreateExtentAttr(
            UsdGeom.Points.ComputeExtent(points.GetPointsAttr().Get(), points.GetWidthsAttr().Get())
        )
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(physics_material, materialPurpose="physics")
        if ground:
            floor = UsdGeom.Cube.Define(stage, domain_path.AppendChild("Ground"))
            scale = [2.0, 2.0, 2.0]
            scale[up] = 0.05
            translation = [0.0, 0.0, 0.0]
            translation[up] = -0.05
            floor.AddTranslateOp().Set(Gf.Vec3d(*translation))
            floor.AddScaleOp().Set(Gf.Vec3f(*scale))
            floor.CreateDisplayColorAttr([Gf.Vec3f(0.25)])
            UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
        return domain
    except Exception:
        stage.RemovePrim(domain_path)
        raise
