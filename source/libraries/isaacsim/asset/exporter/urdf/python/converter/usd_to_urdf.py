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
"""Main USD-to-URDF converter orchestrator.

Discovers robot structure from the physics graph (ArticulationRootAPI +
RigidBodyAPI + UsdPhysicsJoint), reads all link/joint/material data,
exports meshes, and writes a URDF file.
"""

from __future__ import annotations

import math
import os
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from urllib.parse import urlsplit, urlunsplit

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from .geometry_reader import GeometryData
from .joint_reader import JointData, LoopJointData, read_joints, read_loop_joints
from .link_reader import CollisionData, LinkData, VisualData, read_link
from .material_reader import collect_materials, populate_material_colors
from .mesh_exporter import MeshExporter
from .robot_finder import find_robot
from .transform_utils import get_prim_name, is_unit_scale, matrix4_to_origin_and_scale
from .urdf_frames import (
    build_urdf_frames,
    compute_geom_origin_from_frames,
    compute_geom_to_link_transform,
    compute_mesh_bake_transform,
)
from .urdf_writer import SUPPORTED_URDF_VERSIONS, UrdfVersion, write_urdf

WORLD_LINK_NAME = "world"

_logger = Logger(__name__)


class UsdToUrdfConverter:
    """Convert a USD stage's articulated robot to URDF.

    Discovers robot structure from physics graph, reads link/joint/material
    data, exports meshes to OBJ, and writes URDF XML.

    Args:
        stage: An open ``Usd.Stage`` or a file-system path (str / os.PathLike)
            to a USD file (``.usd``, ``.usda``, ``.usdc``).  When a path is
            given the stage is opened with ``Usd.Stage.Open``.
        root_prim_path: Prim path of the articulation root.  ``None`` uses the
            stage default prim.
        mesh_dir_name: Subdirectory name for exported mesh files.
        mesh_path_prefix: Path prefix written into URDF mesh references.
        visualize_collision_meshes: If ``True``, duplicate collision meshes as
            visual geometry.
        variant_selections: Optional mapping of variant-set names to variant
            selections to apply on the variant root prim before conversion. For
            example ``{"Physics": "PhysX", "LOD": "high"}``. Explicit
            selections override current stage selections during conversion.
            Other current selections are preserved, while unselected variant
            sets temporarily use their first non-``none`` variant. All
            temporary selections are restored after conversion.
        export_duplicate_ghost_links: If ``True``, export site ghost links
            whose names collide with existing links by appending a numeric
            suffix to the generated link and joint names.
        urdf_version: URDF specification version to emit.
        variant_root_prim_path: Prim path whose variant sets control export
            composition. ``None`` uses ``root_prim_path`` when provided,
            otherwise the stage default prim.

    Raises:
        ValueError: If ``urdf_version`` is unsupported.
    """

    def __init__(
        self,
        stage: Usd.Stage | str,
        root_prim_path: str | None = None,
        mesh_dir_name: str = "meshes",
        mesh_path_prefix: str = "./",
        visualize_collision_meshes: bool = False,
        variant_selections: dict[str, str] | None = None,
        export_duplicate_ghost_links: bool = False,
        urdf_version: UrdfVersion = "1.2",
        variant_root_prim_path: str | None = None,
    ) -> None:
        if urdf_version not in SUPPORTED_URDF_VERSIONS:
            raise ValueError(
                f"Unsupported URDF version '{urdf_version}'. Expected one of: {', '.join(SUPPORTED_URDF_VERSIONS)}."
            )
        if isinstance(stage, (str, os.PathLike)):
            usd_path = str(stage)
            stage = Usd.Stage.Open(usd_path)
            if stage is None:
                raise ValueError(f"Failed to open USD stage from path: {usd_path}")
        self._stage = stage
        self._root_prim_path = root_prim_path
        self._mesh_dir_name = mesh_dir_name
        self._mesh_path_prefix = mesh_path_prefix
        self._visualize_collision_meshes = visualize_collision_meshes
        self._variant_selections = dict(variant_selections or {})
        self._export_duplicate_ghost_links = export_duplicate_ghost_links
        self._urdf_version = urdf_version
        self._variant_root_prim_path = variant_root_prim_path

    @ovpc.profile(
        name="UsdToUrdfConverter.convert", category="isaacsim.asset.exporter.urdf", modes=ovpc.InstrumentationMode.NVTX
    )
    def convert(
        self,
        output_path: str | None = None,
        *,
        stage_preprocess: Callable[[Usd.Stage], None] | None = None,
        postprocess: Callable[..., None] | None = None,
    ) -> str:
        """Convert the USD stage to URDF and write to *output_path*.

        When *output_path* is ``None`` the URDF is written next to the source
        USD file using the same base name (``robot.usd`` -> ``robot.urdf``).
        For a stage loaded from an ``omniverse://`` URL, the default path is the
        ``.urdf`` URL in the source directory. The URDF and meshes are written
        with local file I/O, so pass a local *output_path* for a remote stage.

        The input stage is modified: the requested variant selections are applied,
        a Physics variant is selected when none is active, and, when the robot
        schema module is available, ``IsaacRobotAPI`` is applied to the robot
        root and its relationships are populated if they have no targets.

        Args:
            output_path: URDF output file path.
            stage_preprocess: Function called with the stage after temporary variant selections and payloads are
                composed, but before robot data is read.
            postprocess: Function that modifies the completed ``<robot>`` XML
                element before it is written.

        Returns:
            Path to the written URDF file.

        Raises:
            ValueError: If *output_path* is ``None`` and no source path can
                be determined from the stage; the stage has no exportable articulated robot;
                a revolute or prismatic joint lacks finite position limits; an emitted optional
                joint limit is invalid; or a requested variant selection cannot be composed.
        """
        if output_path is None:
            output_path = self._resolve_default_output_path()

        with self._temporary_variant_selections():
            if stage_preprocess is not None:
                stage_preprocess(self._stage)
            return self._convert_with_selected_variants(output_path, postprocess)

    def _convert_with_selected_variants(
        self,
        output_path: str,
        postprocess: Callable[..., None] | None,
    ) -> str:
        """Convert the stage while temporary variant selections are composed.

        Args:
            output_path: URDF output file path.
            postprocess: Function that modifies the completed robot element.

        Returns:
            Path to the written URDF file.
        """
        _logger.info(f"Starting USD to URDF conversion, output: {output_path}")

        desc = find_robot(self._stage, self._root_prim_path)
        _logger.info(
            f"Found robot '{desc.name}' with {len(desc.ordered_links)} links and {len(desc.ordered_joints)} joints"
        )

        output_dir = os.path.dirname(os.path.abspath(output_path))
        mesh_dir = os.path.join(output_dir, self._mesh_dir_name)
        mesh_prefix = self._mesh_path_prefix
        if not mesh_prefix or mesh_prefix == "./":
            mesh_prefix = f"./{self._mesh_dir_name}/"
        elif mesh_prefix == "file://":
            abs_mesh_dir = os.path.abspath(mesh_dir)
            mesh_prefix = f"file://{abs_mesh_dir}/"
        elif mesh_prefix.startswith("package://"):
            if not mesh_prefix.endswith("/"):
                mesh_prefix += "/"
            mesh_prefix = f"{mesh_prefix}{self._mesh_dir_name}/"
        else:
            if not mesh_prefix.endswith("/"):
                mesh_prefix += "/"

        mesh_exporter = MeshExporter(mesh_dir, mesh_prefix)

        # Build URDF frames for all links using joint poses from robot_schema
        urdf_frames, axis_flips = build_urdf_frames(desc)

        link_name_map: dict[str, str] = {}
        links_data: list[LinkData] = []

        for link_prim in desc.ordered_links:
            link_path = str(link_prim.GetPath())
            link_data = read_link(link_prim, visualize_collision_meshes=self._visualize_collision_meshes)
            link_name_map[link_path] = link_data.name

            # Recompute geometry origins and export meshes
            for visual in link_data.visuals:
                _process_element_geometry(visual, link_path, urdf_frames, desc.root_prim, mesh_exporter)

            for collision in link_data.collisions:
                _process_element_geometry(collision, link_path, urdf_frames, desc.root_prim, mesh_exporter)

            links_data.append(link_data)

        actuator_map = _build_actuator_map(desc.root_prim)

        joints_data, ghost_links = read_joints(desc, link_name_map, urdf_frames, axis_flips, actuator_map)
        links_data.extend(ghost_links)
        _logger.info(f"Read {len(joints_data)} joints for URDF export")

        if not desc.is_fixed_base and links_data:
            world_link = LinkData(name=WORLD_LINK_NAME)
            floating_joint = JointData(
                name="floating_base",
                joint_type="floating",
                parent_link=WORLD_LINK_NAME,
                child_link=links_data[0].name,
            )
            links_data.insert(0, world_link)
            joints_data.insert(0, floating_joint)

        loop_joints_data = read_loop_joints(desc, link_name_map)
        if loop_joints_data:
            _logger.info(f"Read {len(loop_joints_data)} loop joints for URDF export")

        existing_link_names = {ld.name for ld in links_data}
        added_sites = 0
        for site in desc.sites:
            site_name = get_prim_name(site.prim)

            parent_path = str(site.parent_link_prim.GetPath())
            parent_name = link_name_map.get(parent_path, "")
            if not parent_name:
                continue

            if site_name in existing_link_names:
                if not self._export_duplicate_ghost_links:
                    if site_name == parent_name:
                        _logger.warning(
                            f"Skipping site '{site_name}' under link '{parent_name}': name collides with its parent link."
                        )
                    else:
                        _logger.verbose(
                            f"Skipping site '{site_name}' at {site.prim.GetPath()}: name collides with an existing URDF link"
                        )
                    continue

                # Rename with a numeric suffix. Parent-name collisions are
                # included: the fixed joint becomes parent -> renamed child,
                # not a self-loop.
                original_site_name = site_name
                suffix = 1
                while site_name in existing_link_names:
                    site_name = f"{original_site_name}_{suffix}"
                    suffix += 1
                _logger.verbose(
                    f"Renaming site '{original_site_name}' at {site.prim.GetPath()} to '{site_name}': "
                    "name collides with an existing URDF link"
                )

            site_link = LinkData(name=site_name)
            links_data.append(site_link)
            existing_link_names.add(site_name)
            added_sites += 1

            origin_xyz, origin_rpy = compute_geom_origin_from_frames(
                urdf_frames, parent_path, site.prim, desc.root_prim
            )

            site_joint = JointData(
                name=f"{site_name}_fixed_joint",
                joint_type="fixed",
                parent_link=parent_name,
                child_link=site_name,
                origin_xyz=origin_xyz,
                origin_rpy=origin_rpy,
            )
            joints_data.append(site_joint)

        if added_sites:
            _logger.info(f"Added {added_sites} site frames as ghost links")

        materials = collect_materials(links_data, mesh_dir)
        populate_material_colors(materials, self._stage, mesh_dir)

        _convert_stage_units(self._stage, links_data, joints_data, loop_joints_data)
        write_urdf(
            desc.name,
            links_data,
            joints_data,
            materials,
            output_path,
            loop_joints=loop_joints_data,
            postprocess=postprocess,
            urdf_version=self._urdf_version,
        )
        _logger.info(f"URDF written to {output_path}")

        return output_path

    def _resolve_default_output_path(self) -> str:
        """Derive a ``.urdf`` output path from the stage's source layer.

        Returns:
            Default URDF output path.

        Raises:
            ValueError: If the stage has no source file, or its ``omniverse://`` URL has no directory or
                file name.
        """
        layer = self._stage.GetRootLayer()
        real_path = layer.realPath
        identifier = layer.identifier

        # Local file — use its directory and basename
        if real_path and os.path.isabs(real_path):
            dirname = os.path.dirname(real_path)
            stem = os.path.splitext(os.path.basename(real_path))[0]
            return os.path.join(dirname, f"{stem}.urdf")

        # Derive the output location from the Omniverse URL's path.
        if identifier and identifier.startswith("omniverse://"):
            dirurl, basename = _split_omniverse_url(identifier)
            if not basename:
                raise ValueError(
                    f"Cannot extract file name from omniverse URL: {identifier}. "
                    "Pass an explicit output_path to convert()."
                )
            stem = os.path.splitext(basename)[0]
            if not dirurl:
                raise ValueError(
                    f"Cannot resolve directory from omniverse URL: {identifier}. "
                    "Pass an explicit output_path to convert()."
                )
            return f"{dirurl}/{stem}.urdf"

        # Fallback: treat identifier as a local path
        if identifier and not identifier.startswith("anon"):
            dirname = os.path.dirname(os.path.abspath(identifier))
            stem = os.path.splitext(os.path.basename(identifier))[0]
            return os.path.join(dirname, f"{stem}.urdf")

        raise ValueError(
            "Cannot derive output path: stage has no source file. Pass an explicit output_path to convert()."
        )

    def _get_variant_root_prim(self) -> Usd.Prim | None:
        """Get the prim whose variant selections control robot composition.

        Returns:
            Selected robot root prim, or None if no valid root is available.
        """
        root_prim = None
        root_path = self._variant_root_prim_path
        if root_path is None:
            root_path = self._root_prim_path
        if root_path:
            path = root_path if root_path.startswith("/") else f"/{root_path}"
            prim = self._stage.GetPrimAtPath(path)
            if prim and prim.IsValid():
                root_prim = prim
            elif self._variant_root_prim_path is not None:
                _logger.warning(
                    f"Variant root prim '{self._variant_root_prim_path}' not found; using the stage default prim"
                )
        if root_prim is None:
            root_prim = self._stage.GetDefaultPrim()
        if root_prim is None or not root_prim.IsValid():
            children = list(self._stage.GetPseudoRoot().GetChildren())
            root_prim = children[0] if children else None
        return root_prim if root_prim and root_prim.IsValid() else None

    @contextmanager
    def _temporary_variant_selections(self) -> Iterator[None]:
        """Compose export variant selections and restore source opinions afterward.

        Yields:
            Control while the export variant selections are active.

        Raises:
            ValueError: If any requested variant selection cannot be composed.
        """
        root_prim = self._get_variant_root_prim()
        if root_prim is None:
            _logger.warning("Cannot apply variant selections: no valid root prim found")
            yield
            return

        session_layer = self._stage.GetSessionLayer()
        previous_session_selections: dict[str, object] = {}
        temporary_layer = None
        original_load_rules = self._stage.GetLoadRules()
        root_path = root_prim.GetPath()

        def apply_selection(set_name: str, selection: str) -> bool:
            """Apply one selection and report whether composition changed.

            Args:
                set_name: Name of the variant set.
                selection: Variant selection to compose.

            Returns:
                Whether the composed selection changed.

            Raises:
                RuntimeError: If the requested selection does not become composed.
            """
            nonlocal temporary_layer

            variant_sets = root_prim.GetVariantSets()
            if set_name not in variant_sets.GetNames():
                return False

            variant_set = variant_sets.GetVariantSet(set_name)
            if selection not in variant_set.GetVariantNames():
                return False

            selection_changed = selection != variant_set.GetVariantSelection()
            if selection_changed:
                session_prim = session_layer.GetPrimAtPath(root_path)
                if session_prim and set_name in session_prim.variantSelections:
                    previous_session_selections.setdefault(set_name, session_prim.variantSelections[set_name])
                    with Usd.EditContext(self._stage, session_layer):
                        root_prim.GetVariantSet(set_name).SetVariantSelection(selection)
                else:
                    if temporary_layer is None:
                        temporary_layer = Sdf.Layer.CreateAnonymous("urdf_export_variants.usda")
                        session_layer.subLayerPaths.insert(0, temporary_layer.identifier)
                    with Usd.EditContext(self._stage, temporary_layer):
                        root_prim.GetVariantSet(set_name).SetVariantSelection(selection)
                self._stage.Load(root_path, Usd.LoadWithDescendants)

            actual_selection = root_prim.GetVariantSet(set_name).GetVariantSelection()
            if actual_selection != selection:
                raise RuntimeError(
                    f"Failed to compose variant '{set_name}' = '{selection}' on {root_path}; "
                    f"the composed selection is '{actual_selection}'"
                )
            _logger.info(f"Using variant '{set_name}' = '{selection}' on {root_path}")
            return selection_changed

        try:
            self._stage.Load(root_path, Usd.LoadWithDescendants)

            # Retry explicit requests after every composition change so parent
            # selections and fallbacks can expose requests in any mapping order.
            seen_compositions = set()
            while True:
                variant_sets = root_prim.GetVariantSets()
                composition = tuple(
                    (
                        set_name,
                        variant_sets.GetVariantSet(set_name).GetVariantSelection(),
                        str(variant_sets.GetVariantSet(set_name).HasAuthoredVariantSelection()),
                        tuple(variant_sets.GetVariantSet(set_name).GetVariantNames()),
                    )
                    for set_name in variant_sets.GetNames()
                )
                if composition in seen_compositions:
                    break
                seen_compositions.add(composition)

                explicit_selection_changed = False
                for set_name, selection in self._variant_selections.items():
                    if apply_selection(set_name, selection):
                        explicit_selection_changed = True
                        break
                if explicit_selection_changed:
                    continue

                # Apply one fallback at a time because it can expose a pending
                # explicit request or another unselected variant set.
                fallback_selection_changed = False
                variant_sets = root_prim.GetVariantSets()
                for set_name in variant_sets.GetNames():
                    if set_name in self._variant_selections:
                        continue
                    variant_set = variant_sets.GetVariantSet(set_name)
                    if variant_set.HasAuthoredVariantSelection() is not None:
                        continue
                    selection = next(
                        (name for name in variant_set.GetVariantNames() if name.lower() != "none"),
                        None,
                    )
                    if selection and apply_selection(set_name, selection):
                        fallback_selection_changed = True
                        break
                if not fallback_selection_changed:
                    break

            variant_sets = root_prim.GetVariantSets()
            unresolved_selections = {
                set_name: selection
                for set_name, selection in self._variant_selections.items()
                if set_name not in variant_sets.GetNames()
                or selection not in variant_sets.GetVariantSet(set_name).GetVariantNames()
                or variant_sets.GetVariantSet(set_name).GetVariantSelection() != selection
            }
            if unresolved_selections:
                requests = ", ".join(
                    f"'{set_name}' = '{selection}'" for set_name, selection in unresolved_selections.items()
                )
                raise ValueError(f"Could not compose requested variant selection(s) on {root_path}: {requests}")

            yield
        finally:
            if previous_session_selections:
                session_prim = session_layer.GetPrimAtPath(root_prim.GetPath())
                with Usd.EditContext(self._stage, session_layer):
                    for set_name, selection in reversed(previous_session_selections.items()):
                        if set_name not in root_prim.GetVariantSets().GetNames():
                            session_prim.variantSelections[set_name] = selection
                        elif selection in (None, "") or isinstance(selection, Sdf.ValueBlock):
                            root_prim.GetVariantSet(set_name).BlockVariantSelection()
                        else:
                            root_prim.GetVariantSet(set_name).SetVariantSelection(selection)
            if temporary_layer is not None and temporary_layer.identifier in session_layer.subLayerPaths:
                session_layer.subLayerPaths.remove(temporary_layer.identifier)
            self._stage.SetLoadRules(original_load_rules)


def _split_omniverse_url(url: str) -> tuple[str, str]:
    """Split an ``omniverse://`` URL into ``(directory_url, basename)``.

    Args:
        url: Omniverse URL to split.

    Returns:
        Directory URL and encoded basename, with query and fragment components omitted.

    Raises:
        ValueError: If the URL authority is malformed.
    """
    parsed = urlsplit(url)
    directory, _, basename = parsed.path.rpartition("/")
    return urlunsplit((parsed.scheme, parsed.netloc, directory, "", "")), basename


def _get_radial_and_axial_scale(scale: tuple[float, float, float], axis: str) -> tuple[float, float]:
    """Get radial and axial scale factors for an axial primitive.

    Args:
        scale: Composed XYZ scale.
        axis: Primitive axis token.

    Returns:
        Radial and axial scale factors.
    """
    scale_abs = tuple(abs(value) for value in scale)
    axis_index = {"X": 0, "Y": 1, "Z": 2}.get(axis.upper(), 2)
    radial_indices = [index for index in range(3) if index != axis_index]
    return max(scale_abs[index] for index in radial_indices), scale_abs[axis_index]


def _apply_composed_primitive_scale(geom: GeometryData, scale: tuple[float, float, float]) -> None:
    """Apply composed geometry-to-link scale to primitive dimensions.

    Args:
        geom: Geometry data to update.
        scale: Composed XYZ scale from the geometry prim to its URDF link.
    """
    scale_abs = tuple(abs(value) for value in scale)

    if geom.original_type == "Cone":
        radial_scale, axial_scale = _get_radial_and_axial_scale(scale_abs, geom.axis)
        geom.original_params["radius"] *= radial_scale
        geom.original_params["height"] *= axial_scale
    elif geom.geom_type == "box":
        geom.box_size = tuple(geom.box_size[index] * scale_abs[index] for index in range(3))
    elif geom.geom_type == "sphere":
        geom.sphere_radius *= max(scale_abs)
    elif geom.geom_type == "cylinder":
        radial_scale, axial_scale = _get_radial_and_axial_scale(scale_abs, geom.axis)
        geom.cylinder_radius *= radial_scale
        geom.cylinder_length *= axial_scale
    elif geom.geom_type == "capsule":
        radial_scale, axial_scale = _get_radial_and_axial_scale(scale_abs, geom.axis)
        geom.capsule_radius *= radial_scale
        geom.capsule_length *= axial_scale


def _get_axis_alignment_matrix(axis: str) -> Gf.Matrix4d:
    """Get the rotation that maps URDF's Z-axis primitive convention to a USD axis.

    Args:
        axis: USD primitive axis token.

    Returns:
        Axis-alignment rotation matrix.
    """
    matrix = Gf.Matrix4d(1.0)
    if axis.upper() == "X":
        matrix.SetRotateOnly(Gf.Rotation(Gf.Vec3d(0.0, 1.0, 0.0), 90.0))
    elif axis.upper() == "Y":
        matrix.SetRotateOnly(Gf.Rotation(Gf.Vec3d(1.0, 0.0, 0.0), -90.0))
    return matrix


def _process_element_geometry(
    element: VisualData | CollisionData,
    link_path: str,
    urdf_frames: dict,
    root_prim: Usd.Prim,
    mesh_exporter: MeshExporter,
) -> None:
    """Compute origin and export mesh data for a single visual/collision element.

    Args:
        element: Visual or collision element to process.
        link_path: Link prim path.
        urdf_frames: Mapping from link prim paths to URDF frames.
        root_prim: Robot root prim.
        mesh_exporter: Mesh exporter used for mesh files.
    """
    geom = element.geometry
    if geom is None:
        return

    primitive_relative = None
    if geom.source_prim and (geom.geom_type != "mesh" or geom.original_type == "Cone"):
        primitive_relative = compute_geom_to_link_transform(urdf_frames, link_path, geom.source_prim, root_prim)
        _, _, composed_scale = matrix4_to_origin_and_scale(primitive_relative)
        _apply_composed_primitive_scale(geom, composed_scale)

    if geom.geom_type == "mesh" and geom.mesh_prim is not None:
        _export_mesh_geometry(element, link_path, urdf_frames, root_prim, mesh_exporter)
    elif geom.geom_type == "mesh" and geom.mesh_prim is None and geom.original_type == "Cone":
        _export_procedural_cone(element, link_path, urdf_frames, root_prim, mesh_exporter)
    elif geom.source_prim:
        relative = primitive_relative
        if geom.geom_type in ("cylinder", "capsule"):
            relative = _get_axis_alignment_matrix(geom.axis) * relative
        origin_xyz, origin_rpy, _ = matrix4_to_origin_and_scale(relative)
        if geom.local_offset_xyz != (0.0, 0.0, 0.0):
            origin_xyz = _compose_local_offset(origin_xyz, origin_rpy, geom.local_offset_xyz)
        element.origin_xyz = origin_xyz
        element.origin_rpy = origin_rpy


def _compose_local_offset(
    origin_xyz: tuple[float, float, float],
    origin_rpy: tuple[float, float, float],
    local_offset: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Rotate a local-frame offset by the origin's RPY and add to origin XYZ.

    The local offset is a translation in the geometry prim's local frame.
    In the URDF link frame it becomes ``R(rpy) @ offset + xyz``.

    Args:
        origin_xyz: Origin translation to compose.
        origin_rpy: Origin rotation to compose.
        local_offset: Local-frame offset to compose.

    Returns:
        Composed translation.
    """
    r, p, y = origin_rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    # ZYX Euler rotation matrix (URDF convention)
    ox, oy, oz = local_offset
    rx = cy * cp * ox + (cy * sp * sr - sy * cr) * oy + (cy * sp * cr + sy * sr) * oz
    ry = sy * cp * ox + (sy * sp * sr + cy * cr) * oy + (sy * sp * cr - cy * sr) * oz
    rz = -sp * ox + cp * sr * oy + cp * cr * oz

    return (origin_xyz[0] + rx, origin_xyz[1] + ry, origin_xyz[2] + rz)


def _export_procedural_cone(
    element: VisualData | CollisionData,
    link_path: str,
    urdf_frames: dict,
    root_prim: Usd.Prim,
    mesh_exporter: MeshExporter,
) -> None:
    """Generate a cone mesh OBJ procedurally and assign it to the element.

    Args:
        element: Visual or collision element to process.
        link_path: Link prim path.
        urdf_frames: Mapping from link prim paths to URDF frames.
        root_prim: Robot root prim.
        mesh_exporter: Mesh exporter used for mesh files.
    """
    geom = element.geometry
    params = geom.original_params
    name = params.get("source_prim_name", "cone")
    radius = params["radius"]
    height = params["height"]
    axis = params.get("axis", "Z")

    filename = mesh_exporter.export_cone(name, radius, height, axis)
    geom.mesh_filename = filename
    geom.mesh_scale = None

    if geom.source_prim:
        origin_xyz, origin_rpy = compute_geom_origin_from_frames(urdf_frames, link_path, geom.source_prim, root_prim)
        element.origin_xyz = origin_xyz
        element.origin_rpy = origin_rpy
    else:
        element.origin_xyz = (0.0, 0.0, 0.0)
        element.origin_rpy = (0.0, 0.0, 0.0)


def _build_actuator_map(root_prim: Usd.Prim) -> dict[str, Usd.Prim]:
    """Build a map from joint prim path to its MjcActuator prim.

    Traverses the subtree under *root_prim* looking for ``MjcActuator``
    prims and resolves their ``mjc:target`` relationship to identify the
    target joint.  Returns an empty dict when no actuators are present.

    Args:
        root_prim: Robot root prim.

    Returns:
        Mapping from joint prim paths to actuator prims.
    """
    actuator_map: dict[str, Usd.Prim] = {}
    for prim in Usd.PrimRange(root_prim, Usd.TraverseInstanceProxies()):
        if prim.GetTypeName() != "MjcActuator":
            continue
        target_rel = prim.GetRelationship("mjc:target")
        if not target_rel or not target_rel.IsValid():
            continue
        targets = target_rel.GetTargets()
        if targets:
            actuator_map[str(targets[0])] = prim
    return actuator_map


def _is_instance_proxy(prim: Usd.Prim) -> bool:
    """Check if a prim is a USD instance proxy (lives inside an instanceable subtree).

    Args:
        prim: USD prim to read.

    Returns:
        True if the prim is an instance proxy, False otherwise.
    """
    if prim.IsInstanceProxy():
        return True
    current = prim.GetParent()
    while current and current.IsValid() and not current.IsPseudoRoot():
        if current.IsInstanceProxy():
            return True
        current = current.GetParent()
    return False


def _export_mesh_geometry(
    element: VisualData | CollisionData,
    link_path: str,
    urdf_frames: dict,
    root_prim: Usd.Prim,
    mesh_exporter: MeshExporter,
) -> None:
    """Export a mesh visual or collision, sharing OBJ files for USD instances.

    Instance proxy meshes are exported without baking transforms so that
    multiple links referencing the same prototype reuse a single OBJ file.
    The mesh-to-link placement is expressed via the URDF origin instead.

    Non-instanced meshes are baked as before (origin = identity).

    Args:
        element: Visual or collision element to process.
        link_path: Link prim path.
        urdf_frames: Mapping from link prim paths to URDF frames.
        root_prim: Robot root prim.
        mesh_exporter: Mesh exporter used for mesh files.
    """
    geom = element.geometry
    mesh_prim = geom.mesh_prim
    source_prim = geom.source_prim

    if _is_instance_proxy(mesh_prim):
        # Instanced meshes are exported untransformed so multiple links can
        # share a single OBJ. The mesh-to-link placement is split into a
        # URDF <origin> (rotation+translation) and a <mesh scale=...>
        # attribute (scale on the geom path, e.g. an ancestor xform).
        relative = compute_geom_to_link_transform(urdf_frames, link_path, source_prim, root_prim)
        origin_xyz, origin_rpy, scale = matrix4_to_origin_and_scale(relative)

        filename = mesh_exporter.export_mesh(mesh_prim, bake_transform=None)
        geom.mesh_filename = filename
        geom.mesh_scale = None if is_unit_scale(scale) else scale
        element.origin_xyz = origin_xyz
        element.origin_rpy = origin_rpy
    else:
        # Non-instanced meshes bake the full transform (including any scale)
        # into vertex coordinates so the URDF geometry origin is identity
        # and no <mesh scale=...> is required.
        bake_xf = compute_mesh_bake_transform(urdf_frames, link_path, source_prim, root_prim)
        filename = mesh_exporter.export_mesh(mesh_prim, bake_transform=bake_xf)
        geom.mesh_filename = filename
        geom.mesh_scale = None
        element.origin_xyz = (0.0, 0.0, 0.0)
        element.origin_rpy = (0.0, 0.0, 0.0)


def _convert_stage_units(
    stage: Usd.Stage, links: list[LinkData], joints: list[JointData], loop_joints: list[LoopJointData]
) -> None:
    """Convert stage-space geometry and inertia to URDF SI units once.

    Mesh files contain stage-unit vertices; their URDF scale supplies the unit
    conversion. Joint readers already convert limits and preserve SI-valued
    URDF breadcrumbs. Rotations and dimensionless scales are unchanged.

    Args:
        stage: Source stage providing unit metadata.
        links: Links to convert in place.
        joints: Tree joints to convert in place.
        loop_joints: Loop joints to convert in place.
    """
    length = UsdGeom.GetStageMetersPerUnit(stage)
    mass = UsdPhysics.GetStageKilogramsPerUnit(stage)
    for joint in joints:
        joint.origin_xyz = tuple(value * length for value in joint.origin_xyz)
    for joint in loop_joints:
        joint.link1_xyz = tuple(value * length for value in joint.link1_xyz)
        joint.link2_xyz = tuple(value * length for value in joint.link2_xyz)
    converted_geometry = set()
    for link in links:
        if link.inertial:
            inertia = link.inertial
            inertia.origin_xyz = tuple(value * length for value in inertia.origin_xyz)
            inertia.mass *= mass
            for field in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                setattr(inertia, field, getattr(inertia, field) * mass * length**2)
        for element in (*link.visuals, *link.collisions):
            element.origin_xyz = tuple(value * length for value in element.origin_xyz)
            geometry = element.geometry
            if geometry is None or id(geometry) in converted_geometry:
                continue
            converted_geometry.add(id(geometry))
            if geometry.geom_type == "mesh":
                converted_scale = tuple(value * length for value in (geometry.mesh_scale or (1.0, 1.0, 1.0)))
                geometry.mesh_scale = None if converted_scale == (1.0, 1.0, 1.0) else converted_scale
            elif geometry.geom_type == "box":
                geometry.box_size = tuple(value * length for value in geometry.box_size)
            elif geometry.geom_type == "sphere":
                geometry.sphere_radius *= length
            elif geometry.geom_type == "cylinder":
                geometry.cylinder_radius *= length
                geometry.cylinder_length *= length
            elif geometry.geom_type == "capsule":
                geometry.capsule_radius *= length
                geometry.capsule_length *= length
            for field in ("radius", "height"):
                if field in geometry.original_params:
                    geometry.original_params[field] *= length
