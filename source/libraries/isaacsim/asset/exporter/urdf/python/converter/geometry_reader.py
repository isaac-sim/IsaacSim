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
"""Read geometry primitives from USD for URDF export."""

from __future__ import annotations

from dataclasses import dataclass, field

from isaacsim.common.logging import Logger
from pxr import Usd, UsdGeom

from .transform_utils import get_prim_name

_logger = Logger(__name__)


@dataclass
class GeometryData:
    """URDF geometry element data."""

    geom_type: str = ""  # "box", "sphere", "cylinder", "capsule", "mesh"
    source_prim: Usd.Prim | None = None
    # Box
    box_size: tuple[float, float, float] | None = None
    # Sphere
    sphere_radius: float | None = None
    # Cylinder
    cylinder_radius: float | None = None
    cylinder_length: float | None = None
    axis: str = "Z"
    # Capsule
    capsule_radius: float | None = None
    capsule_length: float | None = None
    # Mesh
    mesh_prim: Usd.Prim | None = None
    mesh_scale: tuple[float, float, float] | None = None
    mesh_filename: str | None = None
    # Compound / converted primitives
    name_suffix: str = ""
    local_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Round-trip breadcrumb for the importer to reconstruct the original prim
    original_type: str | None = None
    original_params: dict = field(default_factory=dict)


def read_geometry(prim: Usd.Prim) -> list[GeometryData]:
    """Read geometry data from a USD prim.

    Args:
        prim: A UsdGeomGprim (Cube, Sphere, Cylinder, Capsule, Cone, Mesh, etc.)

    Returns:
        List of GeometryData (empty if the prim type is unsupported).
        Each supported URDF geometry primitive yields one element.

    """
    type_name = prim.GetTypeName()

    if type_name == "Cube":
        return [_read_cube(prim)]
    elif type_name == "Sphere":
        return [_read_sphere(prim)]
    elif type_name == "Cylinder":
        return [_read_cylinder(prim)]
    elif type_name == "Capsule":
        return [_read_capsule(prim)]
    elif type_name == "Cone":
        _logger.warning(f"Cone '{prim.GetPath()}' has no URDF equivalent; converting to tessellated mesh")
        return [_read_cone(prim)]
    elif type_name == "Mesh":
        return [_read_mesh(prim)]

    _logger.warning(f"Unsupported geometry type '{type_name}' at '{prim.GetPath()}'; skipping prim")
    return []


def _read_cube(prim: Usd.Prim) -> GeometryData:
    """Read box geometry from a UsdGeomCube.

    Returns the authored size without applying Xform scale. The exporter later
    applies the composed geometry-to-link scale, including ancestor Xforms.

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the cube.
    """
    cube = UsdGeom.Cube(prim)
    size_attr = cube.GetSizeAttr()
    size = float(size_attr.Get()) if size_attr and size_attr.Get() is not None else 2.0

    return GeometryData(geom_type="box", source_prim=prim, box_size=(size, size, size))


def _read_sphere(prim: Usd.Prim) -> GeometryData:
    """Read sphere geometry from a UsdGeomSphere.

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the sphere.
    """
    sphere = UsdGeom.Sphere(prim)
    radius_attr = sphere.GetRadiusAttr()
    radius = float(radius_attr.Get()) if radius_attr and radius_attr.Get() is not None else 1.0

    return GeometryData(geom_type="sphere", source_prim=prim, sphere_radius=radius)


def _read_cylinder(prim: Usd.Prim) -> GeometryData:
    """Read cylinder geometry from a UsdGeomCylinder.

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the cylinder.
    """
    cyl = UsdGeom.Cylinder(prim)
    radius_attr = cyl.GetRadiusAttr()
    height_attr = cyl.GetHeightAttr()
    radius = float(radius_attr.Get()) if radius_attr and radius_attr.Get() is not None else 1.0
    height = float(height_attr.Get()) if height_attr and height_attr.Get() is not None else 2.0

    axis_attr = cyl.GetAxisAttr()
    axis = axis_attr.Get() if axis_attr else "Z"

    return GeometryData(
        geom_type="cylinder",
        source_prim=prim,
        cylinder_radius=radius,
        cylinder_length=height,
        axis=axis,
    )


def _read_capsule(prim: Usd.Prim) -> GeometryData:
    """Read capsule geometry from a UsdGeomCapsule.

    URDF 1.1 and later represent capsules natively. USD ``height`` and URDF
    capsule ``length`` both describe the cylindrical section between caps.

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the capsule.
    """
    capsule = UsdGeom.Capsule(prim)
    radius_attr = capsule.GetRadiusAttr()
    height_attr = capsule.GetHeightAttr()
    radius = float(radius_attr.Get()) if radius_attr and radius_attr.Get() is not None else 0.5
    height = float(height_attr.Get()) if height_attr and height_attr.Get() is not None else 1.0

    axis_attr = capsule.GetAxisAttr()
    axis = axis_attr.Get() if axis_attr else "Z"

    return GeometryData(
        geom_type="capsule",
        source_prim=prim,
        capsule_radius=radius,
        capsule_length=height,
        axis=axis,
    )


def _read_cone(prim: Usd.Prim) -> GeometryData:
    """Read cone geometry from a UsdGeomCone.

    URDF has no cone primitive, so it is exported as a procedurally
    tessellated mesh.  The original parameters are preserved in
    ``original_type`` / ``original_params`` for round-trip reconstruction.

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the cone mesh placeholder.
    """
    cone = UsdGeom.Cone(prim)
    radius_attr = cone.GetRadiusAttr()
    height_attr = cone.GetHeightAttr()
    radius = float(radius_attr.Get()) if radius_attr and radius_attr.Get() is not None else 1.0
    height = float(height_attr.Get()) if height_attr and height_attr.Get() is not None else 2.0

    axis_attr = cone.GetAxisAttr()
    axis = axis_attr.Get() if axis_attr else "Z"

    prim_name = get_prim_name(prim)
    breadcrumb = {
        "radius": radius,
        "height": height,
        "axis": axis,
        "source_prim_name": prim_name,
    }

    return GeometryData(
        geom_type="mesh",
        source_prim=prim,
        mesh_prim=None,
        axis=axis,
        original_type="Cone",
        original_params=breadcrumb,
    )


def _read_mesh(prim: Usd.Prim) -> GeometryData:
    """Read mesh geometry reference from a UsdGeomMesh.

    ``mesh_scale`` is left as ``None`` here. The exporter's orchestrator
    fills it in (when needed) from the composed mesh-to-link transform,
    which captures scale authored on the Mesh prim itself *or* on any
    ancestor Xform between the link and the mesh. Reading scale only
    from the Mesh prim's local xformOps misses the latter (common in
    Isaac Sim assets where ``<link>/geometry/<Mesh>`` carries scale on
    the intermediate ``geometry`` Xform).

    Args:
        prim: USD prim to read.

    Returns:
        Geometry data for the mesh.
    """
    return GeometryData(geom_type="mesh", source_prim=prim, mesh_prim=prim)
