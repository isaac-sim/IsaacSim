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
"""URDF XML serialization using stdlib xml.etree.ElementTree."""

from __future__ import annotations

import math
import xml.dom.minidom
import xml.etree.ElementTree as ET
from collections.abc import Callable
from typing import Literal, TypeAlias

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

from .geometry_reader import GeometryData
from .inertia_utils import InertiaData
from .joint_reader import JointData, LoopJointData
from .link_reader import CollisionData, LinkData, VisualData
from .material_reader import MaterialData
from .transform_utils import is_origin_identity

_logger = Logger(__name__)

UrdfVersion: TypeAlias = Literal["1.0", "1.2"]
SUPPORTED_URDF_VERSIONS: tuple[UrdfVersion, ...] = ("1.0", "1.2")
URDF_1_0_DEFAULT_EFFORT = 100000.0
URDF_1_0_DEFAULT_VELOCITY = 100000.0


@ovpc.profile(
    name="urdf_writer.write_urdf", category="isaacsim.asset.exporter.urdf", modes=ovpc.InstrumentationMode.NVTX
)
def write_urdf(
    robot_name: str,
    links: list[LinkData],
    joints: list[JointData],
    materials: list[MaterialData],
    output_path: str,
    loop_joints: list[LoopJointData] | None = None,
    postprocess: Callable[[ET.Element], None] | None = None,
    urdf_version: UrdfVersion = "1.2",
) -> None:
    """Write a complete URDF XML file.

    Args:
        robot_name: The robot name attribute.
        links: All link data.
        joints: All joint data.
        materials: All material data (for global definitions).
        output_path: File path to write.
        loop_joints: Optional loop joint data for closed kinematic chains.
        postprocess: Function that modifies the completed ``<robot>`` element
            before it is written.
        urdf_version: URDF specification version to emit.

    Raises:
        ValueError: If ``urdf_version`` is unsupported or required limits are invalid.
    """
    if urdf_version not in SUPPORTED_URDF_VERSIONS:
        raise ValueError(
            f"Unsupported URDF version '{urdf_version}'. Expected one of: {', '.join(SUPPORTED_URDF_VERSIONS)}."
        )

    robot = ET.Element("robot", name=robot_name, version=urdf_version)

    omitted_limits = []
    defaulted_limits = []
    omitted_extended_limits = []
    invalid_extended_limits = []
    for joint in joints:
        if joint.joint_type not in ("revolute", "prismatic", "continuous"):
            continue
        missing = [
            name
            for name in ("effort", "velocity")
            if (value := getattr(joint, f"limit_{name}")) is None or not math.isfinite(value)
        ]
        if missing:
            if urdf_version == "1.0":
                defaulted_limits.append(f"{joint.name}: {', '.join(missing)}")
            else:
                omitted_limits.append(f"{joint.name}: {', '.join(missing)}")
        authored_extended = [
            name for name in ("acceleration", "deceleration", "jerk") if getattr(joint, f"limit_{name}") is not None
        ]
        if urdf_version == "1.0" and authored_extended:
            omitted_extended_limits.append(f"{joint.name}: {', '.join(authored_extended)}")
        invalid_extended = [
            name
            for name in ("acceleration", "deceleration", "jerk")
            if (value := getattr(joint, f"limit_{name}")) is not None and not math.isfinite(value)
        ]
        if invalid_extended:
            invalid_extended_limits.append(f"{joint.name}: {', '.join(invalid_extended)}")
    if omitted_limits:
        _logger.warning(
            "Omitting unavailable joint limits from URDF 1.2; omitted effort and velocity limits default to infinity "
            f"({'; '.join(omitted_limits)})."
        )
    if defaulted_limits:
        _logger.warning(
            "Replacing unavailable URDF 1.0 effort and velocity limits with compatibility defaults "
            f"({'; '.join(defaulted_limits)})."
        )
    if omitted_extended_limits:
        _logger.warning(
            "Omitting acceleration, deceleration, and jerk limits unsupported by URDF 1.0 "
            f"({'; '.join(omitted_extended_limits)})."
        )
    if urdf_version == "1.2" and invalid_extended_limits:
        raise ValueError(
            "Cannot export URDF 1.2: explicitly authored acceleration, deceleration, and jerk limits must be finite "
            f"and non-negative ({'; '.join(invalid_extended_limits)})."
        )

    non_mesh_mat_names = set()
    for link in links:
        for visual in link.visuals:
            if visual.material_name and visual.geometry and visual.geometry.geom_type != "mesh":
                non_mesh_mat_names.add(visual.material_name)

    for mat in materials:
        if mat.name in non_mesh_mat_names:
            _write_material(robot, mat)

    for link in links:
        _write_link(robot, link, urdf_version)

    for joint in joints:
        _write_joint(robot, joint, urdf_version)

    if loop_joints:
        for lj in loop_joints:
            _write_loop_joint(robot, lj)

    if postprocess is not None:
        postprocess(robot)

    # Fail before opening the destination, preserving any previous good export.
    problems = []
    for joint in robot.findall("joint"):
        if joint.get("type") not in ("revolute", "prismatic", "continuous"):
            continue
        limit = joint.find("limit")
        invalid = []
        required = () if joint.get("type") == "continuous" else ("lower", "upper")
        for name in required:
            raw_value = limit.get(name) if limit is not None else None
            try:
                valid = raw_value is not None and math.isfinite(float(raw_value))
            except ValueError:
                valid = False
            if not valid:
                invalid.append(name)
        optional_limits = ["effort", "velocity"]
        if urdf_version == "1.2":
            optional_limits.extend(("acceleration", "deceleration", "jerk"))
        for name in optional_limits:
            raw_value = limit.get(name) if limit is not None else None
            if raw_value is None:
                if urdf_version == "1.0":
                    invalid.append(name)
                continue
            try:
                valid = math.isfinite(float(raw_value)) and float(raw_value) >= 0.0
            except ValueError:
                valid = False
            if not valid:
                invalid.append(name)
        if invalid:
            problems.append(f"{joint.get('name')}: {', '.join(invalid)}")
    if problems:
        raise ValueError(
            f"Cannot export URDF {urdf_version}: missing required or invalid joint limits ("
            + "; ".join(problems)
            + "). Author finite lower and upper bounds for revolute and prismatic joints; emitted optional limits "
            "must be finite and non-negative."
        )

    rough_xml = ET.tostring(robot, encoding="unicode", xml_declaration=False)
    dom = xml.dom.minidom.parseString(rough_xml)
    pretty = dom.toprettyxml(indent="  ", encoding="utf-8")

    with open(output_path, "wb") as f:
        f.write(pretty)


def _write_material(parent: ET.Element, mat: MaterialData) -> None:
    """Write a global <material> element.

    Args:
        parent: Parent XML element.
        mat: Matrix to convert or material data to write.
    """
    mat_elem = ET.SubElement(parent, "material", name=mat.name)

    if mat.color_rgba is not None:
        rgba_str = " ".join(f"{v:.6f}" for v in mat.color_rgba)
        ET.SubElement(mat_elem, "color", rgba=rgba_str)

    if mat.texture_filename is not None:
        ET.SubElement(mat_elem, "texture", filename=mat.texture_filename)


def _write_link(parent: ET.Element, link: LinkData, urdf_version: UrdfVersion = "1.2") -> None:
    """Write a <link> element with inertial, visual, and collision children.

    Args:
        parent: Parent XML element.
        link: Link data to write.
        urdf_version: URDF specification version to emit.
    """
    link_elem = ET.SubElement(parent, "link", name=link.name)

    if link.inertial:
        _write_inertial(link_elem, link.inertial)

    for visual in link.visuals:
        _write_visual(link_elem, visual, urdf_version)

    for collision in link.collisions:
        _write_collision(link_elem, collision, urdf_version)


def _write_inertial(parent: ET.Element, inertial: InertiaData) -> None:
    """Write an <inertial> element.

    Args:
        parent: Parent XML element.
        inertial: Inertial data to write.
    """
    inertial_elem = ET.SubElement(parent, "inertial")

    if not is_origin_identity(inertial.origin_xyz, inertial.origin_rpy):
        _write_origin(inertial_elem, inertial.origin_xyz, inertial.origin_rpy)

    ET.SubElement(inertial_elem, "mass", value=_fmt_mass_inertia(inertial.mass))

    ET.SubElement(
        inertial_elem,
        "inertia",
        ixx=_fmt_mass_inertia(inertial.ixx),
        ixy=_fmt_mass_inertia(inertial.ixy),
        ixz=_fmt_mass_inertia(inertial.ixz),
        iyy=_fmt_mass_inertia(inertial.iyy),
        iyz=_fmt_mass_inertia(inertial.iyz),
        izz=_fmt_mass_inertia(inertial.izz),
    )


def _write_visual(parent: ET.Element, visual: VisualData, urdf_version: UrdfVersion = "1.2") -> None:
    """Write a <visual> element.

    Args:
        parent: Parent XML element.
        visual: Visual data to write.
        urdf_version: URDF specification version to emit.
    """
    attrs = {}
    if visual.name:
        attrs["name"] = visual.name
    vis_elem = ET.SubElement(parent, "visual", **attrs)

    if not is_origin_identity(visual.origin_xyz, visual.origin_rpy):
        _write_origin(vis_elem, visual.origin_xyz, visual.origin_rpy)

    _write_geometry(vis_elem, visual.geometry, urdf_version)

    if visual.material_name and visual.geometry and visual.geometry.geom_type != "mesh":
        ET.SubElement(vis_elem, "material", name=visual.material_name)

    _write_source_geometry_breadcrumb(vis_elem, visual.geometry)


def _write_collision(parent: ET.Element, collision: CollisionData, urdf_version: UrdfVersion = "1.2") -> None:
    """Write a <collision> element.

    Args:
        parent: Parent XML element.
        collision: Value to use.
        urdf_version: URDF specification version to emit.
    """
    attrs = {}
    if collision.name:
        attrs["name"] = collision.name
    col_elem = ET.SubElement(parent, "collision", **attrs)

    if not is_origin_identity(collision.origin_xyz, collision.origin_rpy):
        _write_origin(col_elem, collision.origin_xyz, collision.origin_rpy)

    _write_geometry(col_elem, collision.geometry, urdf_version)
    _write_source_geometry_breadcrumb(col_elem, collision.geometry)


def _write_geometry(parent: ET.Element, geom: GeometryData | None, urdf_version: UrdfVersion = "1.2") -> None:
    """Write a <geometry> element.

    Args:
        parent: Parent XML element.
        geom: Geometry data to write.
        urdf_version: URDF specification version to emit.
    """
    if geom is None:
        return

    geom_elem = ET.SubElement(parent, "geometry")

    if geom.geom_type == "box":
        size_str = " ".join(_fmt(v) for v in geom.box_size)
        ET.SubElement(geom_elem, "box", size=size_str)

    elif geom.geom_type == "sphere":
        ET.SubElement(geom_elem, "sphere", radius=_fmt(geom.sphere_radius))

    elif geom.geom_type == "cylinder":
        ET.SubElement(
            geom_elem,
            "cylinder",
            radius=_fmt(geom.cylinder_radius),
            length=_fmt(geom.cylinder_length),
        )

    elif geom.geom_type == "capsule":
        if urdf_version == "1.0":
            radius = geom.capsule_radius or 0.0
            cylindrical_length = geom.capsule_length or 0.0
            source_path = str(geom.source_prim.GetPath()) if geom.source_prim is not None else "<unknown>"
            _logger.warning(
                f"Approximating capsule '{source_path}' as a URDF 1.0 cylinder with the same radius and total length."
            )
            ET.SubElement(
                geom_elem,
                "cylinder",
                radius=_fmt(radius),
                length=_fmt(cylindrical_length + 2.0 * radius),
            )
        else:
            ET.SubElement(
                geom_elem,
                "capsule",
                radius=_fmt(geom.capsule_radius),
                length=_fmt(geom.capsule_length),
            )

    elif geom.geom_type == "mesh":
        mesh_attrs = {"filename": geom.mesh_filename or ""}
        if geom.mesh_scale is not None:
            mesh_attrs["scale"] = " ".join(_fmt(v) for v in geom.mesh_scale)
        ET.SubElement(geom_elem, "mesh", **mesh_attrs)


def _write_source_geometry_breadcrumb(parent_elem: ET.Element, geom: GeometryData | None) -> None:
    """Append an XML comment with original geometry metadata for round-trip.

    The importer can parse these ``isaac:source_geometry`` comments to
    reconstruct the original USD primitive type (currently Cone).

    Args:
        parent_elem: Parent XML element.
        geom: Geometry data to write.
    """
    if geom is None or geom.original_type is None:
        return

    import json

    meta: dict = {"type": geom.original_type}
    if geom.original_params:
        meta.update(geom.original_params)
    if geom.name_suffix:
        meta["role"] = geom.name_suffix.lstrip("_")
    parent_elem.append(ET.Comment(f" isaac:source_geometry {json.dumps(meta, sort_keys=True)} "))


def _write_source_joint_breadcrumb(parent_elem: ET.Element, joint: JointData) -> None:
    """Append an XML comment with original USD joint metadata for round-trip.

    The importer can parse these ``isaac:source_joint`` comments to
    reconstruct multi-DOF USD joint types (SphericalJoint, D6Joint)
    from their chained single-DOF URDF representation.

    Args:
        parent_elem: Parent XML element.
        joint: Joint data or USD physics joint to read.
    """
    if joint.original_usd_type is None:
        return

    import json

    meta: dict = {"type": joint.original_usd_type}
    if joint.original_params:
        meta.update(joint.original_params)
    parent_elem.append(ET.Comment(f" isaac:source_joint {json.dumps(meta, sort_keys=True)} "))


def _write_joint(parent: ET.Element, joint: JointData, urdf_version: UrdfVersion = "1.2") -> None:
    """Write a <joint> element.

    Args:
        parent: Parent XML element.
        joint: Joint data or USD physics joint to read.
        urdf_version: URDF specification version to emit.
    """
    joint_elem = ET.SubElement(parent, "joint", name=joint.name, type=joint.joint_type)

    if not is_origin_identity(joint.origin_xyz, joint.origin_rpy):
        _write_origin(joint_elem, joint.origin_xyz, joint.origin_rpy)

    ET.SubElement(joint_elem, "parent", link=joint.parent_link)
    ET.SubElement(joint_elem, "child", link=joint.child_link)

    if joint.joint_type in ("revolute", "continuous", "prismatic", "planar"):
        axis_str = " ".join(_fmt(v) for v in joint.axis)
        ET.SubElement(joint_elem, "axis", xyz=axis_str)

    if joint.joint_type in ("revolute", "continuous", "prismatic"):
        limit_attrs = {}
        if joint.joint_type != "continuous":
            if joint.limit_lower is not None:
                limit_attrs["lower"] = _fmt(joint.limit_lower)
            if joint.limit_upper is not None:
                limit_attrs["upper"] = _fmt(joint.limit_upper)
        for name in ("effort", "velocity"):
            value = getattr(joint, f"limit_{name}")
            if value is not None and math.isfinite(value):
                limit_attrs[name] = _fmt(value)
            elif urdf_version == "1.0":
                default_value = URDF_1_0_DEFAULT_EFFORT if name == "effort" else URDF_1_0_DEFAULT_VELOCITY
                limit_attrs[name] = _fmt(default_value)
        if urdf_version == "1.2":
            for name in ("acceleration", "deceleration", "jerk"):
                value = getattr(joint, f"limit_{name}")
                if value is not None and math.isfinite(value):
                    limit_attrs[name] = _fmt(value)
        if limit_attrs:
            ET.SubElement(joint_elem, "limit", **limit_attrs)

    has_dynamics = joint.dynamics_damping is not None or joint.dynamics_friction is not None
    if has_dynamics:
        dyn_attrs = {}
        if joint.dynamics_damping is not None:
            dyn_attrs["damping"] = _fmt(joint.dynamics_damping)
        if joint.dynamics_friction is not None:
            dyn_attrs["friction"] = _fmt(joint.dynamics_friction)
        ET.SubElement(joint_elem, "dynamics", **dyn_attrs)

    has_cal = (
        joint.calibration_rising is not None
        or joint.calibration_falling is not None
        or joint.calibration_reference_position is not None
    )
    if has_cal:
        cal_attrs = {}
        if joint.calibration_rising is not None:
            cal_attrs["rising"] = _fmt(joint.calibration_rising)
        if joint.calibration_falling is not None:
            cal_attrs["falling"] = _fmt(joint.calibration_falling)
        if joint.calibration_reference_position is not None:
            cal_attrs["reference_position"] = _fmt(joint.calibration_reference_position)
        ET.SubElement(joint_elem, "calibration", **cal_attrs)

    has_safety = (
        joint.safety_k_velocity is not None
        or joint.safety_k_position is not None
        or joint.safety_soft_lower is not None
        or joint.safety_soft_upper is not None
    )
    if has_safety:
        safe_attrs = {}
        if joint.safety_k_velocity is not None:
            safe_attrs["k_velocity"] = _fmt(joint.safety_k_velocity)
        if joint.safety_k_position is not None:
            safe_attrs["k_position"] = _fmt(joint.safety_k_position)
        if joint.safety_soft_lower is not None:
            safe_attrs["soft_lower_limit"] = _fmt(joint.safety_soft_lower)
        if joint.safety_soft_upper is not None:
            safe_attrs["soft_upper_limit"] = _fmt(joint.safety_soft_upper)
        ET.SubElement(joint_elem, "safety_controller", **safe_attrs)

    if joint.mimic_joint is not None:
        mimic_attrs = {"joint": joint.mimic_joint}
        if joint.mimic_multiplier is not None:
            mimic_attrs["multiplier"] = _fmt(joint.mimic_multiplier)
        if joint.mimic_offset is not None:
            mimic_attrs["offset"] = _fmt(joint.mimic_offset)
        ET.SubElement(joint_elem, "mimic", **mimic_attrs)

    _write_source_joint_breadcrumb(joint_elem, joint)
    _write_source_drive_breadcrumb(joint_elem, joint)


def _write_source_drive_breadcrumb(parent_elem: ET.Element, joint: JointData) -> None:
    """Append an XML comment with DriveAPI / MjcActuator / armature data.

    The importer can parse these ``isaac:source_drive`` comments to
    restore actuation parameters that have no URDF equivalent.

    Args:
        parent_elem: Parent XML element.
        joint: Joint data or USD physics joint to read.
    """
    if joint.source_drive is None:
        return

    import json

    metadata = dict(joint.source_drive)
    if metadata.pop("unauthored_effort", False):
        limit = parent_elem.find("limit")
        mimic = parent_elem.find("mimic")
        metadata["unauthored_effort"] = {
            "joint_type": parent_elem.get("type"),
            "effort": limit.get("effort") if limit is not None else None,
            "mimic": dict(mimic.attrib) if mimic is not None else None,
        }
    inferred = metadata.get("inferred_mimic_limits")
    if inferred:
        limit = parent_elem.find("limit")
        mimic = parent_elem.find("mimic")
        if limit is not None and mimic is not None:
            metadata["inferred_mimic_limits"] = {
                "joint_type": parent_elem.get("type"),
                "mimic": dict(mimic.attrib),
                "limits": {name: limit.get(name) for name in inferred if limit.get(name) is not None},
            }
        else:
            metadata.pop("inferred_mimic_limits")
    parent_elem.append(ET.Comment(f" isaac:source_drive {json.dumps(metadata, sort_keys=True)} "))


def _write_origin(
    parent: ET.Element,
    xyz: tuple[float, float, float],
    rpy: tuple[float, float, float],
) -> None:
    """Write an <origin> element.

    Args:
        parent: Parent XML element.
        xyz: Translation values.
        rpy: Roll-pitch-yaw rotation values in radians.
    """
    origin_attrs = {}
    origin_attrs["xyz"] = " ".join(_fmt(v) for v in xyz)
    origin_attrs["rpy"] = " ".join(_fmt(v) for v in rpy)
    ET.SubElement(parent, "origin", **origin_attrs)


def _write_loop_joint(parent: ET.Element, lj: LoopJointData) -> None:
    """Write a <loop_joint> element for closed kinematic chains.

    Isaac Sim custom URDF tag:
      <loop_joint name="..." type="...">
        <link1 link="..." xyz="..." rpy="..."/>
        <link2 link="..." xyz="..." rpy="..."/>
      </loop_joint>

    Args:
        parent: Parent XML element.
        lj: Loop joint data to write.
    """
    lj_elem = ET.SubElement(parent, "loop_joint", name=lj.name, type=lj.joint_type)

    link1_attrs = {"link": lj.link1_name}
    link1_attrs["xyz"] = " ".join(_fmt(v) for v in lj.link1_xyz)
    link1_attrs["rpy"] = " ".join(_fmt(v) for v in lj.link1_rpy)
    ET.SubElement(lj_elem, "link1", **link1_attrs)

    link2_attrs = {"link": lj.link2_name}
    link2_attrs["xyz"] = " ".join(_fmt(v) for v in lj.link2_xyz)
    link2_attrs["rpy"] = " ".join(_fmt(v) for v in lj.link2_rpy)
    ET.SubElement(lj_elem, "link2", **link2_attrs)


def _fmt(value: float | None) -> str:
    """Format a float for URDF output, clamping floating-point noise to zero.

    Magnitudes below 1e-10 are emitted as ``0``. Inertia and mass values, which
    can be legitimately tiny, use :func:`_fmt_mass_inertia` so they are never
    clamped.

    Args:
        value: Value to format.

    Returns:
        Formatted value string.
    """
    if value is None:
        return "0"
    if abs(value) < 1e-10:
        return "0"
    return f"{value:.9g}"


def _fmt_mass_inertia(value: float | None) -> str:
    """Format a mass or inertia value without clamping small magnitudes.

    Inertia tensor entries can legitimately be ~1e-10 or smaller; clamping them
    to zero (as :func:`_fmt` does) would yield a physically invalid inertia.

    Args:
        value: Value to format.

    Returns:
        Formatted value string.
    """
    if value is None:
        return "0"
    return f"{value:.9g}"
