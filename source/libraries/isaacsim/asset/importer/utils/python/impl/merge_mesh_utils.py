# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Mesh optimization operations for asset importers."""

from __future__ import annotations

import math

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from pxr import Usd, UsdGeom, UsdPhysics

from . import importer_utils

_logger = Logger(__name__)

__all__ = [
    "clean_mesh_operation",
    "decimate_meshes_operation",
    "decimate_visual_meshes_operation",
    "generate_mesh_uv_normals_operation",
    "merge_meshes_operation",
    "merge_mesh",
    "validate_mesh_decimation_max_mean_error_mm",
]

try:
    from usd_optimize.core import ExecutionContext, UsdOptimizeCore

    _HAS_USD_OPTIMIZE = True
except ImportError:
    _HAS_USD_OPTIMIZE = False


def validate_mesh_decimation_max_mean_error_mm(value: object) -> float:
    """Validate and normalize a mesh decimation maximum mean error.

    Args:
        value: Maximum mean error in millimeters.

    Returns:
        Valid maximum mean error in millimeters.

    Raises:
        ValueError: If the value is not a finite number from 0.01 through 10 millimeters.
    """
    if isinstance(value, bool):
        raise ValueError(f"mesh_decimation_max_mean_error_mm must be a number, got {value!r}")

    try:
        max_mean_error_mm = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"mesh_decimation_max_mean_error_mm must be a number, got {value!r}") from exc

    if not math.isfinite(max_mean_error_mm) or not 0.01 <= max_mean_error_mm <= 10.0:
        raise ValueError(
            "mesh_decimation_max_mean_error_mm must be finite and between 0.01 and 10 millimeters, "
            f"got {max_mean_error_mm}"
        )
    return max_mean_error_mm


def _create_optimizer_context(stage: Usd.Stage) -> tuple:
    """Create a USD Optimize execution context bound to *stage*.

    Args:
        stage: USD stage to operate on.

    Returns:
        Tuple of ``(UsdOptimizeCore, ExecutionContext)``.

    Raises:
        RuntimeError: If ``usd_optimize`` is not available.
    """
    if not _HAS_USD_OPTIMIZE:
        raise RuntimeError("usd_optimize is not installed")

    context = ExecutionContext()
    context.set_stage(stage)
    context.generateReport = 0
    context.captureStats = 0

    core = UsdOptimizeCore.getInstance()
    return core, context


def _execute_optimizer_operation(
    core: UsdOptimizeCore, context: ExecutionContext, operation: str, config: dict[str, object]
) -> None:
    """Execute an optimizer operation and propagate its failure details.

    Args:
        core: USD Optimize core that runs the operation.
        context: Execution context bound to the stage.
        operation: Name of the USD Optimize operation.
        config: Operation configuration.

    Raises:
        RuntimeError: If the operation reports failure.
    """
    ok, message, _ = core.executeOperation(operation, context, config)
    if not ok:
        raise RuntimeError(f"USD Optimize operation '{operation}' failed: {message}")
    _logger.info(f"USD Optimize operation '{operation}': {message}")


@ovpc.profile(
    name="merge_mesh_utils.clean_mesh_operation",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def clean_mesh_operation(stage: Usd.Stage) -> None:
    """Clean mesh prims.

    Args:
        stage: USD stage for executing clean operations.

    Raises:
        RuntimeError: If USD Optimize is unavailable or mesh cleanup fails.
    """
    core, context = _create_optimizer_context(stage)

    clean_config = {
        "paths": [],
        "mergeVertices": True,
        "tolerance": 0.0,
        "mergeBoundaries": True,
        "mergeNeighbors": True,
        "contractDegenerateEdges": True,
        "removeDegenerateFaces": True,
        "removeIsolatedVertices": True,
        "removeDuplicateFaces": True,
        "makeManifold": True,
    }

    _execute_optimizer_operation(core, context, "meshCleanup", clean_config)


def decimate_meshes_operation(stage: Usd.Stage, max_mean_error_mm: float, mesh_paths: list[str] | None = None) -> None:
    """Decimate mesh prims within a maximum mean geometric error.

    Args:
        stage: USD stage containing the meshes to decimate.
        max_mean_error_mm: Maximum mean geometric error in millimeters.
        mesh_paths: Mesh prim paths to decimate, or None to decimate all meshes.

    Raises:
        ValueError: If the error is outside the supported range or cannot be represented in stage units.
        RuntimeError: If USD Optimize is unavailable or mesh decimation fails.

    Example:

    .. code-block:: python

        >>> from pxr import Usd
        >>> from isaacsim.asset.importer.utils import decimate_meshes_operation
        >>>
        >>> stage = Usd.Stage.CreateInMemory()
        >>> decimate_meshes_operation(stage, 1.0)  # doctest: +SKIP
    """
    max_mean_error_mm = validate_mesh_decimation_max_mean_error_mm(max_mean_error_mm)
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    if meters_per_unit <= 0.0:
        raise ValueError(f"Stage metersPerUnit must be greater than 0, got {meters_per_unit}")
    max_mean_error = (max_mean_error_mm / 1000.0) / meters_per_unit
    if max_mean_error > 10.0:
        raise ValueError(
            f"{max_mean_error_mm} mm converts to {max_mean_error} stage units; USD Optimize supports at most 10"
        )

    if mesh_paths is not None and not mesh_paths:
        return

    target = "all mesh prims" if mesh_paths is None else f"{len(mesh_paths)} mesh prim(s)"
    _logger.info(
        f"Mesh decimation modifies authored mesh geometry for {target}; maximum mean error is {max_mean_error_mm} mm"
    )

    core, context = _create_optimizer_context(stage)
    decimation_config = {
        "paths": list(mesh_paths) if mesh_paths is not None else [],
        "reductionFactor": 0.0,
        "maxMeanError": float(max_mean_error),
        "pinBoundaries": True,
        "guideDecimation": 0,
        "allowCutAndGlue": False,
    }

    _execute_optimizer_operation(core, context, "decimateMeshes", decimation_config)


def decimate_visual_meshes_operation(stage: Usd.Stage, max_mean_error_mm: float) -> None:
    """Decimate visual mesh prims while leaving collision and proxy meshes unchanged.

    Args:
        stage: USD stage containing the meshes to decimate.
        max_mean_error_mm: Maximum mean geometric error in millimeters.

    Raises:
        ValueError: If the maximum mean error is outside the supported range.
        RuntimeError: If USD Optimize is unavailable or mesh decimation fails.

    Example:

    .. code-block:: python

        >>> from pxr import Usd
        >>> from isaacsim.asset.importer.utils import decimate_visual_meshes_operation
        >>>
        >>> stage = Usd.Stage.CreateInMemory()
        >>> decimate_visual_meshes_operation(stage, 1.0)  # doctest: +SKIP
    """
    visual_mesh_paths = [
        prim.GetPath().pathString
        for prim in stage.Traverse()
        if prim.IsA(UsdGeom.Mesh)
        and UsdGeom.Imageable(prim).ComputePurpose() in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render)
        and not _is_collision_enabled(prim)
    ]
    decimate_meshes_operation(stage, max_mean_error_mm, visual_mesh_paths)


def _is_collision_enabled(prim: Usd.Prim) -> bool:
    """Check whether a prim has enabled collision behavior.

    Args:
        prim: USD prim to inspect.

    Returns:
        True when CollisionAPI is applied and collision is not explicitly disabled.
    """
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        return False
    enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
    return enabled is None or bool(enabled)


@ovpc.profile(
    name="merge_mesh_utils.generate_mesh_uv_normals_operation",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def generate_mesh_uv_normals_operation(stage: Usd.Stage) -> None:
    """Generate mesh UV normals.

    Args:
        stage: USD stage for executing generate operations.

    Raises:
        RuntimeError: If USD Optimize is unavailable or normal or UV generation fails.
    """
    core, context = _create_optimizer_context(stage)

    generate_normal_config = {
        "paths": [],
        "binding": 0,
        "sharpnessAngle": 60.0,
        "gpuThreshold": 500000,
    }

    generate_uv_config = {
        "paths": [],
        "projectionType": 4,
        "useWorldSpaceScales": True,
        "scaleFactor": 0.01,
        "overwriteExisting": True,
    }

    _execute_optimizer_operation(core, context, "generateNormals", generate_normal_config)
    _execute_optimizer_operation(core, context, "generateProjectionUVs", generate_uv_config)


@ovpc.profile(
    name="merge_mesh_utils.merge_meshes_operation",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def merge_meshes_operation(stage: Usd.Stage) -> int:
    """Merge mesh prims grouped under rigid bodies.

    Args:
        stage: USD stage for executing merge operations.

    Returns:
        Number of mesh groups merged.

    Raises:
        RuntimeError: If USD Optimize is unavailable or merging a mesh group fails.

    Example:

    .. code-block:: python

        >>> from isaacsim.asset.importer.utils import merge_meshes_operation
        >>> from pxr import Usd, UsdGeom, UsdPhysics
        >>>
        >>> stage = Usd.Stage.CreateInMemory()
        >>> body = UsdGeom.Xform.Define(stage, "/World/Body")
        >>> _ = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        >>> for i in range(2):
        ...     mesh = UsdGeom.Mesh.Define(stage, f"/World/Body/Mesh{i}")
        ...     _ = mesh.CreatePointsAttr([(i, 0, 0), (i + 1, 0, 0), (i, 1, 0)])
        ...     _ = mesh.CreateFaceVertexCountsAttr([3])
        ...     _ = mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
        >>> merge_meshes_operation(stage)
        1
    """
    # generate_mesh_uv_normals_operation(stage)

    rigid_bodies = [
        prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.HasAPI("PhysicsRigidBodyAPI")
    ]
    mesh_groups = []

    for rigid_body in rigid_bodies:
        if not rigid_body or not rigid_body.IsValid():
            continue

        group = []
        prim_stack = list(rigid_body.GetChildren())
        while prim_stack:
            child = prim_stack.pop()
            if child.HasAPI(UsdPhysics.RigidBodyAPI) or child.HasAPI("PhysicsRigidBodyAPI"):
                continue

            if child.GetTypeName() in importer_utils.USD_GEOMETRY_TYPES:
                imageable = UsdGeom.Imageable(child)
                purpose = imageable.ComputePurpose()
                if purpose in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
                    group.append(child.GetPath().pathString)
            prim_stack.extend(child.GetChildren())

        if group:
            mesh_groups.append(group)

    for meshes in mesh_groups:
        merge_mesh(stage, meshes)

    return len(mesh_groups)


@ovpc.profile(
    name="merge_mesh_utils.merge_mesh", category="isaacsim.asset.importer.utils", modes=ovpc.InstrumentationMode.NVTX
)
def merge_mesh(stage: Usd.Stage, meshes: list[str]) -> None:
    """Merge a list of mesh prim paths using USD Optimize.

    Args:
        stage: USD stage containing the mesh prims.
        meshes: List of mesh prim paths to merge.

    Raises:
        RuntimeError: If USD Optimize is unavailable or merging fails.

    Example:

    .. code-block:: python

        >>> from isaacsim.asset.importer.utils import merge_mesh
        >>> from pxr import Usd, UsdGeom
        >>>
        >>> stage = Usd.Stage.CreateInMemory()
        >>> paths = ["/World/Body/Mesh0", "/World/Body/Mesh1"]
        >>> for i, path in enumerate(paths):
        ...     mesh = UsdGeom.Mesh.Define(stage, path)
        ...     _ = mesh.CreatePointsAttr([(i, 0, 0), (i + 1, 0, 0), (i, 1, 0)])
        ...     _ = mesh.CreateFaceVertexCountsAttr([3])
        ...     _ = mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
        >>> merge_mesh(stage, paths)
    """
    if not meshes:
        return

    _logger.info(
        f"Mesh merging modifies authored mesh geometry and replaces {len(meshes):d} source prim(s): {', '.join(meshes)!s}"
    )

    core, context = _create_optimizer_context(stage)

    merge_config = {
        "meshPrimPaths": list(meshes),
        "considerMaterials": False,
        "materialAlbedoAsVertexColors": False,
        "originalGeomOption": 1,
        "mergePoint": 1,
        "rootPath": "visual",
        "considerAllAttributes": False,
        "allowSingleMeshes": False,
        "spatialMode": 0,
        "spatialThreshold": 10.0,
        "spatialMaxSize": 0.0,
        "spatialVertexCount": 10000,
    }

    _execute_optimizer_operation(core, context, "merge", merge_config)
