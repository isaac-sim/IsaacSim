# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Utility functions for pre-processing URDF files before USD conversion."""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

_logger = Logger(__name__)


def _rewrite_relative_mesh_paths_to_absolute(
    urdf_file: str,
    reference_dir: str,
    ros_package_paths: list[dict[str, str]] | None = None,
) -> None:
    """Rewrite mesh paths to absolute paths after relocating a URDF.

    Relative paths resolve against *reference_dir*. ``package://`` URIs resolve
    through an explicit package mapping when available, otherwise by walking up
    from *reference_dir* to find the referenced mesh. Unresolved package URIs
    remain unchanged so downstream ROS package resolution can handle them.

    Args:
        urdf_file: Path to the URDF file to mutate in place.
        reference_dir: Directory against which relative mesh filenames are resolved.
        ros_package_paths: Optional ROS package name/path mappings.
    """
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(urdf_file, parser=parser)
    changed = False
    for mesh in tree.getroot().iter("mesh"):
        filename = mesh.get("filename")
        if not filename:
            continue
        if filename.startswith("package://"):
            resolved = _resolve_package_mesh_path(filename, reference_dir, ros_package_paths)
            if resolved is None:
                continue
            mesh.set("filename", resolved)
            changed = True
            continue
        stripped = filename[len("file://") :] if filename.startswith("file://") else filename
        if os.path.isabs(stripped):
            continue
        mesh.set("filename", os.path.normpath(os.path.join(reference_dir, stripped)))
        changed = True
    if changed:
        tree.write(urdf_file, xml_declaration=True, encoding="UTF-8")


def _resolve_package_mesh_path(
    package_uri: str,
    reference_dir: str,
    ros_package_paths: list[dict[str, str]] | None,
) -> str | None:
    """Resolve a ``package://`` mesh URI to an absolute path.

    Args:
        package_uri: Mesh URI beginning with ``package://``.
        reference_dir: Original directory containing the source URDF.
        ros_package_paths: Optional ROS package name/path mappings.

    Returns:
        Absolute mesh path, or None when the URI cannot be resolved locally.
    """
    package_and_path = package_uri.removeprefix("package://")
    package_name, separator, relative_path = package_and_path.partition("/")
    if not package_name or not separator or not relative_path:
        return None

    package_root = _get_configured_package_root(package_name, ros_package_paths)
    if package_root is not None:
        configured_path = _join_package_path(package_root, relative_path)
        if configured_path is not None and os.path.isfile(configured_path):
            return configured_path
        _logger.warning(f"Configured ROS package path does not contain mesh: {package_uri}")

    package_root = _find_package_root(reference_dir, relative_path)
    if package_root is None:
        return None

    return _join_package_path(package_root, relative_path)


def _get_configured_package_root(
    package_name: str,
    ros_package_paths: list[dict[str, str]] | None,
) -> str | None:
    """Return the configured root path for a ROS package.

    Args:
        package_name: Name of the ROS package to resolve.
        ros_package_paths: ROS package name/path mappings.

    Returns:
        Absolute package path, or None when no matching mapping exists.
    """
    for package in ros_package_paths or []:
        if package.get("name") != package_name:
            continue
        package_path = package.get("path")
        if package_path:
            return os.path.abspath(package_path)
    return None


def _find_package_root(reference_dir: str, relative_path: str) -> str | None:
    """Walk up from a source URDF directory to find a package mesh.

    Args:
        reference_dir: Directory containing the original URDF.
        relative_path: Mesh path relative to the package root.

    Returns:
        Absolute package root, or None when no matching mesh is found.
    """
    current = os.path.abspath(reference_dir)
    for _ in range(10):
        candidate = _join_package_path(current, relative_path)
        if candidate is not None and os.path.isfile(candidate):
            return current
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    return None


def _join_package_path(package_root: str, relative_path: str) -> str | None:
    """Join a package root and relative path without allowing path traversal.

    Args:
        package_root: Absolute or relative ROS package root.
        relative_path: Requested path beneath the package root.

    Returns:
        Absolute joined path, or None when the path escapes the package root.
    """
    root = os.path.abspath(package_root)
    resolved = os.path.abspath(os.path.join(root, relative_path))
    if os.path.commonpath((root, resolved)) != root:
        _logger.warning(f"Ignoring package mesh path outside its package root: {relative_path}")
        return None
    return resolved


@ovpc.profile(
    name="urdf_utils.merge_fixed_joints", category="isaacsim.asset.importer.urdf", modes=ovpc.InstrumentationMode.NVTX
)
def merge_fixed_joints(urdf_path: str, output_path: str) -> str:
    """Pre-process a URDF file to merge links connected by fixed joints.

    For each eligible fixed joint, the child link's ``<visual>``, ``<collision>``, and ``<inertial>``
    elements are merged into the parent link with proper transform composition. Any
    downstream joints whose parent was the child link are re-parented to the surviving
    parent link (with their origin transforms composed accordingly).

    The emptied child links and their fixed joints remain as named coordinate frames.
    Downstream frame joints are also re-parented, so merged frames become direct children
    of the surviving link. Joints with ``dont_collapse="true"`` are not merged.

    Args:
        urdf_path: Path to the input URDF file.
        output_path: Path to write the modified URDF file.

    Returns:
        The *output_path* that was written to.
    """
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(urdf_path, parser=parser)
    root = tree.getroot()

    # Visit each eligible joint once: merged frame joints deliberately remain in the tree.
    fixed_joints = [
        joint
        for joint in root.findall("joint")
        if joint.get("type") == "fixed" and joint.get("dont_collapse", "false").strip().lower() not in ("true", "1")
    ]
    for joint in fixed_joints:
        joint_name = joint.get("name", "<unnamed>")
        parent_elem = joint.find("parent")
        child_elem = joint.find("child")
        if parent_elem is None or child_elem is None:
            _logger.warning(
                f"Fixed joint '{joint_name}' in {urdf_path} is missing <parent> and/or <child> element; "
                "dropping the joint without merging links."
            )
            root.remove(joint)
            continue
        parent_link_name = parent_elem.get("link")
        child_link_name = child_elem.get("link")
        if parent_link_name is None or child_link_name is None:
            _logger.warning(
                f"Fixed joint '{joint_name}' in {urdf_path} has parent/child element with no 'link' "
                f"attribute (parent={parent_link_name!r}, child={child_link_name!r}); dropping the joint without merging."
            )
            root.remove(joint)
            continue

        if parent_link_name == child_link_name:
            _logger.error(
                f"Fixed joint '{joint_name}' in {urdf_path} is a self-loop (parent == child == '{parent_link_name}'); "
                "dropping the joint without merging to avoid removing the link."
            )
            root.remove(joint)
            continue

        T_joint = _parse_origin(joint.find("origin"))

        # locate the corresponding `<link>` elements
        parent_link_elem = _find_link(root, parent_link_name)
        child_link_elem = _find_link(root, child_link_name)

        if parent_link_elem is None or child_link_elem is None:
            _logger.error(
                f"Fixed joint '{joint_name}' in {urdf_path} references missing link(s) "
                f"(parent='{parent_link_name}' found={parent_link_elem is not None}, "
                f"child='{child_link_name}' found={child_link_elem is not None}); dropping the joint "
                "without merging. Downstream joints may be left dangling."
            )
            root.remove(joint)
            continue

        # move `<visual>` elements from child to parent (with composed transforms)
        for visual in child_link_elem.findall("visual"):
            _compose_origin(visual, T_joint)
            child_link_elem.remove(visual)
            parent_link_elem.append(visual)

        # move `<collision>` elements from child to parent (with composed transforms)
        for collision in child_link_elem.findall("collision"):
            _compose_origin(collision, T_joint)
            child_link_elem.remove(collision)
            parent_link_elem.append(collision)

        # merge `<inertial>` properties (mass, CoM, inertia tensor)
        _merge_inertial(parent_link_elem, child_link_elem, T_joint)

        for inertial in child_link_elem.findall("inertial"):
            child_link_elem.remove(inertial)

        # re-parent any joints that reference the child link as their parent
        for other_joint in root.findall("joint"):
            if other_joint is joint:
                continue
            other_parent = other_joint.find("parent")
            if other_parent is not None and other_parent.get("link") == child_link_name:
                other_parent.set("link", parent_link_name)
                # compose transforms: new_origin = T_joint @ T_other
                T_other = _parse_origin(other_joint.find("origin"))
                _set_origin(other_joint, T_joint @ T_other)

        # Keep the empty child and this fixed joint as its coordinate frame. The USD
        # converter authors an Xform instead of an additional rigid body for this link.

    tree.write(output_path, xml_declaration=True, encoding="UTF-8")
    return output_path


# ---------------------------------------------------------------------------
# Transform helpers
# ---------------------------------------------------------------------------


def _parse_origin(origin_elem: ET.Element | None) -> np.ndarray:
    """Parse an ``<origin>`` element into a 4x4 homogeneous transform matrix.

    Args:
        origin_elem: The ``<origin>`` XML element (may be ``None``).

    Returns:
        A 4x4 numpy array representing the transform.

    Raises:
        ValueError: If the origin defines conflicting rotations or an invalid quaternion.
    """
    if origin_elem is None:
        return np.eye(4)
    xyz = [float(v) for v in origin_elem.get("xyz", "0 0 0").split()]
    quaternion_text = origin_elem.get("quat_xyzw")
    if quaternion_text is not None:
        if origin_elem.get("rpy") is not None:
            raise ValueError("URDF origin cannot define both rpy and quat_xyzw")
        quaternion = [float(value) for value in quaternion_text.split()]
        if len(quaternion) != 4:
            raise ValueError("URDF quat_xyzw must contain four values")
        return _make_quaternion_transform(xyz, quaternion)
    rpy = [float(v) for v in origin_elem.get("rpy", "0 0 0").split()]
    return _make_transform(xyz, rpy)


def _make_transform(xyz: list[float], rpy: list[float]) -> np.ndarray:
    """Create a 4x4 homogeneous transform from *xyz* translation and *rpy* rotation.

    Args:
        xyz: Translation ``[x, y, z]``.
        rpy: Euler angles ``[roll, pitch, yaw]`` in radians (URDF convention: ``Rz @ Ry @ Rx``).

    Returns:
        A 4x4 numpy array.
    """
    T = np.eye(4)
    T[:3, :3] = _rpy_to_rotation_matrix(rpy)
    T[:3, 3] = xyz
    return T


def _make_quaternion_transform(xyz: list[float], quaternion: list[float]) -> np.ndarray:
    """Create a homogeneous transform from translation and an XYZW quaternion.

    Args:
        xyz: Translation ``[x, y, z]``.
        quaternion: Quaternion components in ``[x, y, z, w]`` order.

    Returns:
        A 4x4 numpy array.

    Raises:
        ValueError: If the quaternion has zero magnitude.
    """
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("URDF quat_xyzw must have non-zero magnitude")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    transform = np.eye(4)
    transform[:3, :3] = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )
    transform[:3, 3] = xyz
    return transform


def _rpy_to_rotation_matrix(rpy: list[float]) -> np.ndarray:
    """Convert roll-pitch-yaw to a 3x3 rotation matrix (``Rz @ Ry @ Rx``).

    Args:
        rpy: Euler angles ``[roll, pitch, yaw]`` in radians.

    Returns:
        A 3x3 rotation matrix.
    """
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _rotation_matrix_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Convert a 3x3 rotation matrix to roll-pitch-yaw.

    Args:
        R: A 3x3 rotation matrix.

    Returns:
        Tuple ``(roll, pitch, yaw)`` in radians.
    """
    sy = -R[2, 0]
    if abs(sy) >= 1.0 - 1e-12:
        # Recover the coupled roll with `yaw = 0`, accounting for the pitch sign.
        pitch = math.copysign(math.pi / 2, sy)
        roll = math.atan2(R[0, 1], R[0, 2]) if sy > 0 else math.atan2(-R[0, 1], -R[0, 2])
        yaw = 0.0
    else:
        pitch = math.asin(np.clip(sy, -1.0, 1.0))
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return (roll, pitch, yaw)


def _set_origin(element: ET.Element, T: np.ndarray) -> None:
    """Set or create the ``<origin>`` sub-element of *element* from a 4x4 transform.

    Args:
        element: The parent XML element (e.g. ``<joint>``, ``<visual>``).
        T: The 4x4 homogeneous transform.
    """
    xyz = T[:3, 3]
    rpy = _rotation_matrix_to_rpy(T[:3, :3])

    origin = element.find("origin")
    if origin is None:
        origin = ET.SubElement(element, "origin")

    origin.set("xyz", f"{_fmt(xyz[0])} {_fmt(xyz[1])} {_fmt(xyz[2])}")
    origin.attrib.pop("quat_xyzw", None)
    origin.set("rpy", f"{_fmt(rpy[0])} {_fmt(rpy[1])} {_fmt(rpy[2])}")


def _compose_origin(element: ET.Element, T_parent: np.ndarray) -> None:
    """Compose *element*'s ``<origin>`` with *T_parent* (``T_parent @ T_element``).

    The composed transform replaces the element's existing origin.

    Args:
        element: An XML element that may contain an ``<origin>`` child.
        T_parent: The parent transform to prepend.
    """
    T_elem = _parse_origin(element.find("origin"))
    _set_origin(element, T_parent @ T_elem)


def _find_link(root: ET.Element, name: str) -> ET.Element | None:
    """Find a ``<link>`` element by its ``name`` attribute.

    Args:
        root: The ``<robot>`` root element.
        name: Link name to search for.

    Returns:
        The matching ``<link>`` element, or ``None``.
    """
    for link in root.findall("link"):
        if link.get("name") == name:
            return link
    return None


def _fmt(v: float) -> str:
    """Format a float for URDF output, suppressing near-zero noise.

    Args:
        v: The value to format.

    Returns:
        A string representation.
    """
    if abs(v) < 1e-12:
        return "0"
    return f"{v:.10g}"


# ---------------------------------------------------------------------------
# Inertial merge
# ---------------------------------------------------------------------------


def _parse_inertia_matrix(inertia_elem: ET.Element | None) -> np.ndarray:
    """Parse an ``<inertia>`` element into a 3x3 symmetric inertia matrix.

    Args:
        inertia_elem: The ``<inertia>`` XML element (may be ``None``).

    Returns:
        A 3x3 numpy array.
    """
    if inertia_elem is None:
        return np.zeros((3, 3))
    ixx = float(inertia_elem.get("ixx", "0"))
    ixy = float(inertia_elem.get("ixy", "0"))
    ixz = float(inertia_elem.get("ixz", "0"))
    iyy = float(inertia_elem.get("iyy", "0"))
    iyz = float(inertia_elem.get("iyz", "0"))
    izz = float(inertia_elem.get("izz", "0"))
    return np.array(
        [
            [ixx, ixy, ixz],
            [ixy, iyy, iyz],
            [ixz, iyz, izz],
        ]
    )


def _merge_inertial(parent_link: ET.Element, child_link: ET.Element, T_joint: np.ndarray) -> None:
    """Merge the child link's inertial properties into the parent link.

    Uses the parallel axis theorem to correctly combine mass, center of mass, and
    inertia tensors when the two bodies are rigidly attached.

    Args:
        parent_link: The parent ``<link>`` element that will absorb the child.
        child_link: The child ``<link>`` element being merged.
        T_joint: The 4x4 transform from parent link frame to child link frame.
    """
    child_inertial = child_link.find("inertial")
    if child_inertial is None:
        return  # nothing to merge

    child_mass_elem = child_inertial.find("mass")
    child_mass = float(child_mass_elem.get("value", "0")) if child_mass_elem is not None else 0.0
    if child_mass == 0.0:
        return  # zero mass — nothing to merge

    # -- child inertial in parent link frame --
    T_child_inertial = _parse_origin(child_inertial.find("origin"))
    T_child_in_parent = T_joint @ T_child_inertial
    R_child = T_child_in_parent[:3, :3]
    child_com_in_parent = T_child_in_parent[:3, 3]

    child_I_local = _parse_inertia_matrix(child_inertial.find("inertia"))
    child_I_in_parent = R_child @ child_I_local @ R_child.T

    # -- parent inertial --
    parent_inertial = parent_link.find("inertial")
    if parent_inertial is not None:
        parent_mass_elem = parent_inertial.find("mass")
        parent_mass = float(parent_mass_elem.get("value", "0")) if parent_mass_elem is not None else 0.0
        T_parent_inertial = _parse_origin(parent_inertial.find("origin"))
        R_parent = T_parent_inertial[:3, :3]
        parent_com = T_parent_inertial[:3, 3]
        parent_I_local = _parse_inertia_matrix(parent_inertial.find("inertia"))
        parent_I_in_link = R_parent @ parent_I_local @ R_parent.T
    else:
        parent_inertial = ET.SubElement(parent_link, "inertial")
        parent_mass = 0.0
        parent_com = np.zeros(3)
        parent_I_in_link = np.zeros((3, 3))

    # -- combined mass and center of mass --
    total_mass = parent_mass + child_mass
    if total_mass == 0.0:
        return
    combined_com = (parent_mass * parent_com + child_mass * child_com_in_parent) / total_mass

    # -- parallel axis theorem: shift each inertia tensor to the combined CoM --
    def _shift_inertia(I_at_com: np.ndarray, mass: float, com: np.ndarray, ref: np.ndarray) -> np.ndarray:
        d = ref - com
        return I_at_com + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))

    parent_I_shifted = (
        _shift_inertia(parent_I_in_link, parent_mass, parent_com, combined_com) if parent_mass > 0 else parent_I_in_link
    )
    child_I_shifted = _shift_inertia(child_I_in_parent, child_mass, child_com_in_parent, combined_com)

    combined_I = parent_I_shifted + child_I_shifted

    # -- write back to parent <inertial> --
    # origin: combined CoM with identity rotation (tensor is already in link frame)
    origin = parent_inertial.find("origin")
    if origin is None:
        origin = ET.SubElement(parent_inertial, "origin")
    origin.set("xyz", f"{_fmt(combined_com[0])} {_fmt(combined_com[1])} {_fmt(combined_com[2])}")
    origin.set("rpy", "0 0 0")

    # mass
    mass_elem = parent_inertial.find("mass")
    if mass_elem is None:
        mass_elem = ET.SubElement(parent_inertial, "mass")
    mass_elem.set("value", f"{_fmt(total_mass)}")

    # inertia tensor
    inertia_elem = parent_inertial.find("inertia")
    if inertia_elem is None:
        inertia_elem = ET.SubElement(parent_inertial, "inertia")
    inertia_elem.set("ixx", _fmt(combined_I[0, 0]))
    inertia_elem.set("ixy", _fmt(combined_I[0, 1]))
    inertia_elem.set("ixz", _fmt(combined_I[0, 2]))
    inertia_elem.set("iyy", _fmt(combined_I[1, 1]))
    inertia_elem.set("iyz", _fmt(combined_I[1, 2]))
    inertia_elem.set("izz", _fmt(combined_I[2, 2]))
