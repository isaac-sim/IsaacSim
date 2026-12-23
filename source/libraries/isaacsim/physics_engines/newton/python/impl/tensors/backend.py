# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Provide backend selections for the Newton tensor API."""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING, Any

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

_log = Logger("isaacsim.physics_engines.newton.impl.tensors")


def _no_profile(fn: Callable[..., Any]) -> Callable[..., Any]:
    """Return a callable without adding profiling instrumentation.

    Args:
        fn: Function to preserve.

    Returns:
        The original callable.

    """
    return fn


import newton
import numpy as np
import warp as wp
from isaacsim.physics.registration import DofType, JointType

from .utils import find_matching_labels, find_matching_paths, hierarchy_sort_key

if TYPE_CHECKING:
    from ..newton_stage import NewtonStage


UNRESOLVED_BODY = -2
"""Returned by ``_resolve_filter_path_to_body_index`` when a path cannot be
resolved to any body or world shape."""


def _resolve_filter_path_to_body_index(filter_path: str, model: Any) -> int:
    """Resolve a filter prim path to a body index.

    Args:
        filter_path: The prim path to resolve.
        model: The Newton model containing body labels and shape data.

    Returns:
        Body index (at least zero), -1 for world-body shapes,
        or :data:`UNRESOLVED_BODY` (-2) if the path cannot be resolved.

    """
    if not filter_path or model is None:
        return UNRESOLVED_BODY
    body_label = model.body_label
    if filter_path in body_label:
        return body_label.index(filter_path)
    candidates = [(i, path) for i, path in enumerate(body_label) if filter_path.startswith(path + "/")]
    if candidates:
        best = max(candidates, key=lambda x: len(x[1]))
        return best[0]
    shape_body = model.shape_body.numpy() if hasattr(model.shape_body, "numpy") else model.shape_body
    for i, label in enumerate(model.shape_label):
        if label == filter_path or filter_path.startswith(label + "/") or label.startswith(filter_path + "/"):
            if shape_body[i] == -1:
                return -1
    return UNRESOLVED_BODY


# Map Newton joint types to JointType enum
JointTypeDic = {
    newton.JointType.PRISMATIC: JointType.Prismatic,
    newton.JointType.REVOLUTE: JointType.Revolute,
    newton.JointType.BALL: JointType.Spherical,
    newton.JointType.FIXED: JointType.Fixed,
    newton.JointType.FREE: JointType.Invalid,
    newton.JointType.DISTANCE: JointType.Invalid,
    newton.JointType.D6: JointType.Invalid,
}


class ArticulationSet:
    """Group articulations for tensor-based access.

    Args:
        newton_stage: Stage that owns the model and simulation state.
        articulation_indices: Model articulation index for each selected row.
        root_body_indices: Model root-body index for each selected row.
        root_joint_indices: Model root-joint index for each selected row.
        dof_position_indices: Model position-coordinate indices in view order.
        dof_velocity_indices: Model velocity-coordinate indices in view order.
        dof_axis_indices: Model degree-of-freedom axis indices in view order.
        dof_body_indices: Model child-body indices in view order.
        joint_indices: Model joint indices in view order.
        shape_indices: Model shape indices grouped by articulation.
        link_indices: Model body indices grouped by articulation.
        link_joint_indices: Model joint indices of each link, grouped by articulation.
        meta_types: Structural metadata for each selected articulation.
        count: Number of selected articulations.
        max_dofs: Maximum degree-of-freedom count across the selection.

    """

    def __init__(
        self,
        newton_stage: NewtonStage,
        articulation_indices: wp.array,
        root_body_indices: wp.array,
        root_joint_indices: wp.array,
        dof_position_indices: wp.array,
        dof_velocity_indices: wp.array,
        dof_axis_indices: wp.array,
        dof_body_indices: wp.array,
        joint_indices: wp.array,
        shape_indices: wp.array,
        link_indices: wp.array,
        link_joint_indices: wp.array,
        meta_types: list[ArticulationMetaType],
        count: int,
        max_dofs: int,
    ) -> None:
        self.newton_stage = newton_stage
        self.articulation_indices = articulation_indices
        self.root_body_indices = root_body_indices
        self.root_joint_indices = root_joint_indices
        self.dof_position_indices = dof_position_indices
        self.dof_velocity_indices = dof_velocity_indices
        self.dof_axis_indices = dof_axis_indices
        self.dof_body_indices = dof_body_indices
        self.joint_indices = joint_indices
        self.shape_indices = shape_indices
        self.link_indices = link_indices
        self.link_joint_indices = link_joint_indices
        self.meta_types = meta_types
        self.count = count
        self.max_dofs = max_dofs
        self.max_fixed_tendons = 0
        self.q_ik = self.model.joint_q
        self.qd_ik = self.model.joint_qd
        self.q_forces = wp.zeros(self.dof_axis_indices.shape[0], dtype=wp.float32)

    @property
    def model(self) -> Any | None:
        """Get the Newton model.

        Returns:
            Newton model owned by the stage, or None before model construction.

        """
        return self.newton_stage.model

    @property
    def shared_metatype(self) -> ArticulationMetaType:
        """Get representative metadata from the first articulation.

        Returns:
            Metadata for the first selected articulation.

        Raises:
            IndexError: If the set contains no articulations.

        """
        return self.meta_types[0]

    @property
    def max_links(self) -> int:
        """Get the maximum number of links per articulation.

        Returns:
            The maximum link count.

        """
        return int(self.link_indices.shape[1])

    @property
    def link_paths(self) -> list[list[str]]:
        """Get link paths for all articulations.

        Returns:
            Link paths grouped by articulation.

        """
        link_paths = []
        for meta in self.meta_types:
            paths = meta.link_paths
            link_paths.append(paths)
        return link_paths

    @property
    def max_shapes(self) -> int:
        """Get the maximum number of shapes per articulation.

        Returns:
            The maximum shape count.

        """
        max_shapes = 0
        for i in range(self.count):
            max_shapes = max(max_shapes, len(self.meta_types[i].link_shapes))
        return max_shapes


class ArticulationMetaType:
    """Describe an articulation structure for tensor access.

    Args:
        link_paths: USD paths for the articulation links.
        link_shapes: Shape indices across the articulation links.
        joint_paths: USD paths for the non-root joints.
        dof_paths: USD paths for the degrees of freedom.
        link_indices: Mapping from link name to model body index.
        joint_indices: Mapping from joint name to articulation-local joint index.
        dof_indices: Mapping from degree-of-freedom name to local index.
        joint_types: Tensor API joint type for each non-root joint.
        joint_dof_offsets: Starting degree-of-freedom offset for each non-root joint.
        joint_dof_counts: Position-coordinate count for each non-root joint.
        dof_types: Tensor API type for each degree of freedom.
        fixed_base: Whether the articulation has a fixed base.

    """

    def __init__(
        self,
        link_paths: list[str],
        link_shapes: list[int],
        joint_paths: list[str],
        dof_paths: list[str],
        link_indices: dict[str, int],
        joint_indices: dict[str, int],
        dof_indices: dict[str, int],
        joint_types: list[JointType],
        joint_dof_offsets: list[int],
        joint_dof_counts: list[int],
        dof_types: list[DofType],
        fixed_base: bool,
    ) -> None:
        self.link_count = len(link_paths)
        self.joint_count = len(joint_paths)
        self.dof_count = len(dof_paths)
        self.link_paths = link_paths
        self.link_shapes = link_shapes
        self.joint_paths = joint_paths
        self.dof_paths = dof_paths
        self.link_indices = link_indices
        self.joint_indices = joint_indices
        self.dof_indices = dof_indices
        self.joint_types = joint_types
        self.joint_dof_offsets = joint_dof_offsets
        self.joint_dof_counts = joint_dof_counts
        self.dof_types = dof_types
        self.fixed_base = fixed_base

    @property
    def link_names(self) -> list[str]:
        """Get link names derived from the final component of each link path.

        Returns:
            Link names in articulation order.

        """
        return [path.rsplit("/", 1)[-1] for path in self.link_paths]

    @property
    def joint_names(self) -> list[str]:
        """Get joint names derived from the final component of each joint path.

        Returns:
            Joint names in articulation order.

        """
        return [path.rsplit("/", 1)[-1] for path in self.joint_paths]

    @property
    def dof_names(self) -> list[str]:
        """Get degree-of-freedom names derived from the final component of each path.

        Returns:
            Degree-of-freedom names in articulation order.

        """
        return [path.rsplit("/", 1)[-1] for path in self.dof_paths]


class RigidBodySet:
    """Group rigid bodies for tensor-based access.

    Args:
        newton_stage: Stage that owns the model and simulation state.
        body_indices: Model body indices in view order.
        body_paths: USD paths in view order.
        body_names: Body names in view order.

    """

    def __init__(
        self,
        newton_stage: NewtonStage,
        body_indices: wp.array,
        body_paths: list[str],
        body_names: list[str],
    ) -> None:
        self.newton_stage = newton_stage
        self.body_indices = body_indices
        self.body_paths = body_paths
        self.prim_paths = body_paths
        self.body_names = body_names
        self.count = len(body_names)

        body_indices_list = (
            self.body_indices.list() if hasattr(self.body_indices, "list") else self.body_indices.tolist()
        )
        self.max_shapes = 0
        for i in range(self.count):
            body_idx = body_indices_list[i]
            shape_ids = self.model.body_shapes[body_idx]
            self.max_shapes = max(self.max_shapes, len(shape_ids))

    @property
    def model(self) -> Any | None:
        """Get the Newton model.

        Returns:
            Newton model owned by the stage, or None before model construction.

        """
        return self.newton_stage.model


class RigidContactSet:
    """Group rigid-body contacts for tensor-based access.

    Args:
        newton_stage: Stage that owns the model and simulation state.
        sensor_indices: Model body index for each sensor.
        sensor_paths: USD paths for the sensors.
        sensor_names: Names for the sensors.
        filter_indices: Model body indices grouped by sensor and filter slot.
        filter_paths: Filter body paths grouped by sensor.
        filter_names: Filter body names grouped by sensor.
        max_filters: Maximum number of filters per sensor.
        body_sensor_map: Sensor index for each model body, plus a final world-body slot.
        world_body_idx: Index representing the world body in sensor and filter mappings.
        max_contact_data_count: Maximum raw-contact record capacity.

    """

    def __init__(
        self,
        newton_stage: NewtonStage,
        sensor_indices: wp.array,
        sensor_paths: list[str],
        sensor_names: list[str],
        filter_indices: wp.array,
        filter_paths: list[list[str]],
        filter_names: list[list[str]],
        max_filters: int,
        body_sensor_map: wp.array,
        world_body_idx: int,
        max_contact_data_count: int = 0,
    ) -> None:
        self.newton_stage = newton_stage
        self.sensor_indices = sensor_indices
        self.sensor_paths = sensor_paths
        self.sensor_names = sensor_names
        self.filter_indices = filter_indices
        self.filter_paths = filter_paths
        self.filter_names = filter_names
        self.sensor_count = len(sensor_names)
        self.filter_count = max_filters
        self.count = self.sensor_count
        self.body_sensor_map = body_sensor_map
        self.world_body_idx = world_body_idx
        self.max_contact_data_count = max_contact_data_count

    @property
    def model(self) -> Any | None:
        """Get the Newton model.

        Returns:
            Newton model owned by the stage, or None before model construction.

        """
        return self.newton_stage.model


class NewtonSimView:
    """Provide simulation-level tensor access to Newton physics.

    Args:
        newton_stage: Stage that owns the model and simulation state.

    """

    def __init__(self, newton_stage: NewtonStage) -> None:
        self.newton_stage = newton_stage
        self.is_valid_flag = True
        self.device = newton_stage.device

    @property
    def model(self) -> Any | None:
        """Get the Newton model.

        Returns:
            Newton model owned by the stage, or None before model construction.

        """
        return self.newton_stage.model

    def _find_paths(self, pattern: str, model_labels: list[str]) -> list[str]:
        """Preserve exact native prim matches before recursive model-label matching.

        Args:
            pattern: Requested prim path or pattern.
            model_labels: Candidate Newton body, articulation, or collider paths.

        Returns:
            Matching paths from the USD stage, native stage, or model labels.
        """
        if self.newton_stage.usd_stage is not None:
            return find_matching_paths(self.newton_stage.usd_stage, pattern)
        native = self.newton_stage.ovstage
        # Like the USD short-circuit, only a literal path can name an exact prim.
        if native is not None and "*" not in pattern and "[" not in pattern:
            import ovstage

            # An exact existing Xform must win even when it is not a Newton body.
            # Merely interning a path is insufficient evidence that the prim exists.
            predicate = ovstage.Predicate("usd-path", ovstage.FilterOp.IN, [pattern])
            with native.query(ovstage.Filter([predicate])) as query:
                query.wait()
                if native.fetch_query_result(query).total_prim_count:
                    return [pattern]
        return find_matching_labels(model_labels, pattern)

    def update_articulations_kinematic(self) -> bool:
        """Accept a request to update articulation kinematics.

        Returns:
            Always True. Newton requires no additional update on this callback.

        """
        return True

    def invalidate(self) -> None:
        """Mark the simulation view invalid."""
        self.is_valid_flag = False

    def is_valid(self) -> bool:
        """Check whether the simulation view is valid.

        Returns:
            True until :meth:`invalidate` is called.

        """
        return self.is_valid_flag

    @ovpc.profile(
        name="NewtonSimView.create_rigid_contact_view",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def create_rigid_contact_view(
        self,
        pattern: str | list[str],
        filter_patterns: list[list[str]] | None = None,
        max_contact_data_count: int = 0,
    ) -> RigidContactSet | None:
        """Create a rigid-contact selection from sensor and filter patterns.

        Args:
            pattern: Sensor path pattern or list of sensor path patterns.
            filter_patterns: Filter-pattern groups corresponding to the sensor patterns.
            max_contact_data_count: Maximum number of raw contact records stored by a view.

        Returns:
            Selection for the matching sensors, or None when no sensor matches or the filter groups are invalid.

        """
        if self.model is None:
            return None
        if filter_patterns is None:
            filter_patterns = []

        stage = self.newton_stage.usd_stage
        filter_candidates = {}
        if stage is None:
            # Static collider filters may name an ancestor of the actual shape.
            # Include those paths as well as body/shape labels, with no duplicates.
            for label in [*self.model.body_label, *self.model.shape_label]:
                path = str(label)
                while path.startswith("/") and path != "/":
                    filter_candidates[path] = None
                    path = path.rsplit("/", 1)[0]

        if isinstance(pattern, str):
            pattern = [pattern]

        if len(filter_patterns) == 0:
            filter_patterns = [[]] * len(pattern)
        elif len(filter_patterns) != len(pattern):
            _log.error(f"filter_patterns length ({len(filter_patterns)}) must match pattern length ({len(pattern)})")
            return None

        all_sensor_paths = []
        all_sensor_indices = []
        all_sensor_names = []
        all_filter_paths_per_sensor = []
        all_filter_indices_per_sensor = []
        all_filter_names_per_sensor = []
        # Set by the first sensor pattern that matches; later patterns must have the same filter count.
        num_filters: int | None = None

        # Model labels are only consulted when no USD stage resolves the patterns.
        body_labels = list(self.model.body_label) if stage is None else []
        filter_labels = list(filter_candidates)
        for pattern_idx, sensor_pattern in enumerate(pattern):
            matched_sensor_paths = self._find_paths(sensor_pattern, body_labels)
            if len(matched_sensor_paths) == 0:
                _log.warning(f"Sensor pattern '{sensor_pattern}' matched no paths")
                continue

            sensor_filter_patterns = filter_patterns[pattern_idx]
            num_filter_patterns_for_this_group = len(sensor_filter_patterns)

            filter_paths_per_pattern = []

            for filt_pat in sensor_filter_patterns:
                matched_filter_paths = self._find_paths(filt_pat, filter_labels)
                # Same as PhysX BaseSimulationView: single filter match → use for all sensors (e.g. ground plane).
                if len(matched_filter_paths) == 1:
                    filter_paths_per_pattern.append([matched_filter_paths[0]] * len(matched_sensor_paths))
                elif len(matched_filter_paths) == len(matched_sensor_paths):
                    if stage is None:
                        # Model labels and the native stage both group prims by type, keeping authored order only
                        # within a type. Pair by natural path order instead of authored order: each environment's
                        # prims pair with each other, as USD traversal pairs cloned environments. Labels are unique
                        # model paths, so each sensor has one rank.
                        rank_pairs = zip(
                            sorted(matched_sensor_paths, key=hierarchy_sort_key),
                            sorted(matched_filter_paths, key=hierarchy_sort_key),
                            strict=True,
                        )
                        filter_for_sensor = dict(rank_pairs)
                        matched_filter_paths = [filter_for_sensor[path] for path in matched_sensor_paths]
                    filter_paths_per_pattern.append(matched_filter_paths)
                else:
                    _log.error(
                        f"Filter pattern '{filt_pat}' matched {len(matched_filter_paths)} objects, "
                        f"expected 1 or {len(matched_sensor_paths)}"
                    )
                    filter_paths_per_pattern.append([""] * len(matched_sensor_paths))

            if num_filters is None:
                num_filters = num_filter_patterns_for_this_group
            elif num_filter_patterns_for_this_group != num_filters:
                _log.error(
                    f"Sensor pattern '{sensor_pattern}' has {num_filter_patterns_for_this_group} filters, "
                    f"but previous patterns had {num_filters} filters"
                )

            for sensor_local_idx, sensor_path in enumerate(matched_sensor_paths):
                if sensor_path not in self.model.body_label:
                    _log.warning(f"Sensor path '{sensor_path}' not in simulator")
                    continue

                body_idx = self.model.body_label.index(sensor_path)
                all_sensor_paths.append(sensor_path)
                all_sensor_indices.append(body_idx)
                all_sensor_names.append(
                    self.model.body_label[body_idx] if body_idx < len(self.model.body_label) else f"body_{body_idx}"
                )

                sensor_filter_paths = []
                sensor_filter_indices = []
                sensor_filter_names = []

                for filter_pattern_idx in range(num_filter_patterns_for_this_group):
                    filter_path = filter_paths_per_pattern[filter_pattern_idx][sensor_local_idx]
                    sensor_filter_paths.append(filter_path)

                    filter_body_idx = (
                        _resolve_filter_path_to_body_index(filter_path, self.model) if filter_path else UNRESOLVED_BODY
                    )
                    if filter_body_idx == -1:
                        sensor_filter_indices.append(self.model.body_count)
                        sensor_filter_names.append("world")
                    elif filter_body_idx >= 0:
                        sensor_filter_indices.append(filter_body_idx)
                        sensor_filter_names.append(self.model.body_label[filter_body_idx])
                    else:
                        sensor_filter_indices.append(-1)
                        sensor_filter_names.append("")

                all_filter_paths_per_sensor.append(sensor_filter_paths)
                all_filter_indices_per_sensor.append(sensor_filter_indices)
                all_filter_names_per_sensor.append(sensor_filter_names)

        num_sensors = len(all_sensor_paths)
        if num_sensors == 0:
            _log.error("No sensors matched")
            return None

        world_body_idx = self.model.body_count

        num_filters = num_filters or 0
        filter_indices = np.ones((num_sensors, num_filters), dtype=int) * -1
        # Extra slot at index body_count for the world body (shape_body = -1).
        body_sensor_map = np.ones((world_body_idx + 1), dtype=int) * -1

        for i in range(num_sensors):
            body_sensor_map[all_sensor_indices[i]] = i
            for j in range(len(all_filter_indices_per_sensor[i])):
                filter_indices[i, j] = all_filter_indices_per_sensor[i][j]

        sensor_indices = wp.array(all_sensor_indices, dtype=wp.int32, device=self.device)
        filter_indices = wp.array(filter_indices, dtype=wp.int32, device=self.device)
        body_sensor_map = wp.array(body_sensor_map, dtype=wp.int32, device=self.device)

        return RigidContactSet(
            self.newton_stage,
            sensor_indices,
            all_sensor_paths,
            all_sensor_names,
            filter_indices,
            all_filter_paths_per_sensor,
            all_filter_names_per_sensor,
            num_filters,
            body_sensor_map,
            world_body_idx,
            max_contact_data_count,
        )

    @ovpc.profile(
        name="NewtonSimView.create_rigid_body_view",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def create_rigid_body_view(self, pattern: str | list[str]) -> RigidBodySet:
        """Create a rigid-body selection for paths matching a pattern.

        Args:
            pattern: Path pattern or list of patterns to match.

        Returns:
            Selection containing all matching Newton bodies. The selection is empty when no body matches.

        """
        if self.model is None:
            return RigidBodySet(self.newton_stage, wp.array([], dtype=int, device=self.device), [], [])
        if isinstance(pattern, str):
            pattern_list = [pattern]
        else:
            pattern_list = pattern

        body_indices = []
        body_names = []
        body_paths = []

        all_prim_paths = []
        # Model labels are only consulted when no USD stage resolves the patterns.
        body_labels = list(self.model.body_label) if self.newton_stage.usd_stage is None else []
        for patt in pattern_list:
            current_size = len(all_prim_paths)
            prim_paths = self._find_paths(patt, body_labels)
            all_prim_paths.extend(prim_paths)
            if len(all_prim_paths) == current_size:
                _log.error(f"Pattern '{patt}' did not match any rigid bodies")

        # A body that several patterns match keeps the row of the first one, as articulation views do.
        index_by_label: dict[str, int] = {}
        for index, label in enumerate(self.model.body_label):
            index_by_label.setdefault(label, index)
        for body_path in dict.fromkeys(all_prim_paths):
            body_idx = index_by_label.get(body_path)
            if body_idx is None:
                _log.warning(f"Rigid body path '{body_path}' not found in Newton model")
                continue
            body_indices.append(body_idx)
            body_paths.append(body_path)
            body_names.append(self.model.body_label[body_idx])

        body_indices = wp.array(body_indices, dtype=int, device=self.device)

        return RigidBodySet(self.newton_stage, body_indices, body_paths, body_names)

    @ovpc.profile(
        name="NewtonSimView.create_articulation_view",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def create_articulation_view(self, pattern: str | list[str]) -> ArticulationSet:
        """Create an articulation selection for paths matching a pattern.

        Args:
            pattern: Path pattern or list of patterns to match.

        Returns:
            Selection containing all matching articulations. The selection is empty when no articulation matches.

        Raises:
            RuntimeError: If the Newton model is not initialized.
            ValueError: If a matched articulation has an unsupported root-joint type.

        """
        if isinstance(pattern, str):
            pattern_list = [pattern]
        else:
            pattern_list = pattern

        if self.model is None:
            raise RuntimeError(
                "Newton model is not initialized. Make sure the simulation has been started and "
                "initialize_newton() has been called."
            )

        matched_arti_paths = []
        # Model labels are only consulted when no USD stage resolves the patterns.
        articulation_labels = list(self.model.articulation_label) if self.newton_stage.usd_stage is None else []
        for p in pattern_list:
            current_size = len(matched_arti_paths)
            prim_paths = self._find_paths(p, articulation_labels)
            matched_arti_paths.extend(prim_paths)
            if len(matched_arti_paths) == current_size:
                _log.error(f"Pattern '{p}' did not match any articulations")

        arti_starts = self.model.articulation_start.numpy().tolist()
        joint_q_start = self.model.joint_q_start.numpy().tolist()
        joint_qd_start = self.model.joint_qd_start.numpy().tolist()
        joint_dof_dim = self.model.joint_dof_dim.numpy()
        joint_axis = self.model.joint_axis.numpy().tolist()
        joint_label = self.model.joint_label
        joint_types = self.model.joint_type.numpy().tolist()
        view_indices = []
        root_indices = []
        root_joint_indices = []
        dof_position_indices = []
        dof_velocity_indices = []
        dof_axis_indices = []
        dof_body_indices = []
        joint_indices = []
        meta_types = []
        max_dofs = 0

        indices_by_path: dict[str, list[int]] = {}
        for index, path in enumerate(self.model.articulation_label):
            indices_by_path.setdefault(path, []).append(index)
        joint_children = self.model.joint_child.numpy()
        for arti_path in dict.fromkeys(matched_arti_paths):
            for arti_idx in indices_by_path.get(arti_path, []):
                joint_start = arti_starts[arti_idx]
                root_body_idx = joint_children[joint_start]
                view_indices.append(arti_idx)
                root_indices.append(root_body_idx)
                # The root joint is the articulation's first joint (its child is the
                # root body); keep a direct map so setters index it in O(1) instead
                # of scanning every model joint per articulation.
                root_joint_indices.append(joint_start)
                joint_count = arti_starts[arti_idx + 1] - arti_starts[arti_idx]
                start_joint_index = arti_starts[arti_idx]
                joint_index = 0
                joint_dof_start = 0
                total_dof_count = 0
                articulation_dof_types = []
                articulation_dof_paths = []
                articulation_joint_dof_counts = []
                articulation_joint_types = []
                articulation_joint_indices = []
                articulation_g_joint_indices = []
                joint_dof_offsets = [0]
                is_fixed_base = False
                for j in range(joint_count):
                    global_joint_index = j + start_joint_index
                    joint_type = joint_types[global_joint_index]
                    if j == 0:
                        # Only FREE (floating base) and FIXED (fixed base) roots are
                        # supported. A DISTANCE/D6 root carries a 7-coord/6-DOF pose
                        # that root-transform SET would accept but forward kinematics
                        # would silently rebuild from the stale joint coordinates, and
                        # a single-DOF (PRISMATIC/REVOLUTE/BALL) root has no full root
                        # pose to set. Reject any such topology explicitly at build.
                        if joint_type == newton.JointType.FIXED:
                            is_fixed_base = True
                        elif joint_type != newton.JointType.FREE:
                            raise ValueError(
                                f"Articulation '{arti_path}' has an unsupported root joint "
                                f"type '{newton.JointType(joint_type).name}'. The Newton "
                                f"tensor backend supports only FREE (floating-base) or "
                                f"FIXED (fixed-base) roots."
                            )
                        continue

                    if joint_type in [
                        newton.JointType.PRISMATIC,
                        newton.JointType.REVOLUTE,
                        newton.JointType.BALL,
                        newton.JointType.D6,
                    ]:
                        next_q_start = joint_q_start[global_joint_index + 1]
                        joint_dof_count = next_q_start - joint_q_start[global_joint_index]
                        joint_dof_start = joint_q_start[global_joint_index]

                        for c in range(joint_dof_count):
                            dof_position_indices.append(joint_dof_start + c)

                        next_qd_start = joint_qd_start[global_joint_index + 1]

                        joint_dof_vel_count = next_qd_start - joint_qd_start[global_joint_index]
                        joint_dof_vel_start = joint_qd_start[global_joint_index]

                        for c in range(joint_dof_vel_count):
                            dof_velocity_indices.append(joint_dof_vel_start + c)

                        joint_axis_s = joint_qd_start[global_joint_index]
                        joint_axis_count = int(
                            joint_dof_dim[global_joint_index][0] + joint_dof_dim[global_joint_index][1]
                        )
                        joint_path = joint_label[global_joint_index]
                        for c in range(joint_axis_count):
                            dof_axis_indices.append(joint_axis_s + c)
                            dof_body_indices.append(joint_children[global_joint_index])
                            if joint_type == newton.JointType.BALL or joint_type == newton.JointType.D6:
                                if joint_axis[joint_axis_s + c] == [1.0, 0.0, 0.0]:
                                    articulation_dof_paths.append(joint_path + ":0")
                                    articulation_dof_types.append(DofType.Rotation)
                                if joint_axis[joint_axis_s + c] == [0.0, 1.0, 0.0]:
                                    articulation_dof_paths.append(joint_path + ":1")
                                    articulation_dof_types.append(DofType.Rotation)
                                if joint_axis[joint_axis_s + c] == [0.0, 0.0, 1.0]:
                                    articulation_dof_paths.append(joint_path + ":2")
                                    articulation_dof_types.append(DofType.Rotation)
                            else:
                                articulation_dof_paths.append(joint_path)
                                if joint_type == newton.JointType.PRISMATIC:
                                    articulation_dof_types.append(DofType.Translation)
                                else:
                                    articulation_dof_types.append(DofType.Rotation)

                        joint_indices.append(global_joint_index)

                        joint_dof_offsets.append(joint_dof_offsets[-1] + joint_dof_vel_count)
                        articulation_joint_dof_counts.append(joint_dof_count)
                        articulation_joint_types.append(joint_type)
                        articulation_joint_indices.append(joint_index)
                        articulation_g_joint_indices.append(global_joint_index)
                        joint_index += 1
                        total_dof_count += joint_dof_vel_count

                articulation_link_indices = []
                for j in range(joint_count):
                    global_joint_index = j + start_joint_index
                    child_body_idx = joint_children[global_joint_index]
                    articulation_link_indices.append(child_body_idx)

                l_shapes = []
                for idx in articulation_link_indices:
                    shape_ids = self.model.body_shapes[idx]
                    l_shapes.extend(shape_ids)
                l_paths = [self.model.body_label[idx] for idx in articulation_link_indices]
                l_names = [path.rsplit("/", 1)[-1] for path in l_paths]
                l_indices = dict(zip(l_names, articulation_link_indices, strict=True))
                j_paths = [self.model.joint_label[j] for j in articulation_g_joint_indices]
                j_names = [path.rsplit("/", 1)[-1] for path in j_paths]

                j_indices = dict(zip(j_names, articulation_joint_indices, strict=True))

                j_types = [JointTypeDic[jt] for jt in articulation_joint_types]

                d_names = [path.rsplit("/", 1)[-1] for path in articulation_dof_paths]
                # BALL and D6 axes that are not unit X, Y, or Z get no DOF path, so d_names can be shorter than
                # total_dof_count; keep the existing truncation until the path building names every DOF.
                d_indices = dict(zip(d_names, range(total_dof_count), strict=False))

                meta_types.append(
                    ArticulationMetaType(
                        l_paths,
                        l_shapes,
                        j_paths,
                        articulation_dof_paths,
                        l_indices,
                        j_indices,
                        d_indices,
                        j_types,
                        joint_dof_offsets[:-1],
                        articulation_joint_dof_counts,
                        articulation_dof_types,
                        is_fixed_base,
                    )
                )

                max_dofs = max(max_dofs, total_dof_count)

        arti_indices = wp.array(view_indices, dtype=int, device=self.device)
        root_body_indices = wp.array(root_indices, dtype=int, device=self.device)
        root_joint_indices = wp.array(root_joint_indices, dtype=int, device=self.device)
        dof_position_indices = wp.array(dof_position_indices, dtype=int, device=self.device)
        dof_velocity_indices = wp.array(dof_velocity_indices, dtype=int, device=self.device)
        dof_axis_indices = wp.array(dof_axis_indices, dtype=int, device=self.device)
        dof_body_indices = wp.array(dof_body_indices, dtype=int, device=self.device)
        joint_indices = wp.array(joint_indices, dtype=int, device=self.device)

        max_shapes = 0
        max_links = 0
        shape_counts = []
        link_counts = []
        for meta in meta_types:
            max_shapes = max(max_shapes, len(meta.link_shapes))
            max_links = max(max_links, len(meta.link_names))
            shape_counts.append(len(meta.link_shapes))
            link_counts.append(len(meta.link_names))

        shape_indices = np.ones((len(view_indices), max_shapes), dtype=int) * -1
        link_indices = np.ones((len(view_indices), max_links), dtype=int) * -1
        link_joint_indices = np.ones((len(view_indices), max_links), dtype=int) * -1

        for i, meta in enumerate(meta_types):
            for j in range(shape_counts[i]):
                shape_indices[i, j] = meta.link_shapes[j]

            for j in range(link_counts[i]):
                link_indices[i, j] = meta.link_indices[meta.link_names[j]]
                if j > 0:
                    link_joint_indices[i, j] = arti_starts[view_indices[i]] + j

        count = len(view_indices)
        shape_indices = wp.array(shape_indices, dtype=wp.int32, device=self.device)
        link_indices = wp.array(link_indices, dtype=wp.int32, device=self.device)
        link_joint_indices = wp.array(link_joint_indices, dtype=wp.int32, device=self.device)

        return ArticulationSet(
            self.newton_stage,
            arti_indices,
            root_body_indices,
            root_joint_indices,
            dof_position_indices,
            dof_velocity_indices,
            dof_axis_indices,
            dof_body_indices,
            joint_indices,
            shape_indices,
            link_indices,
            link_joint_indices,
            meta_types,
            count,
            max_dofs,
        )
