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

"""Validate nested rigid-body and articulation paths with OvPhysX.

The articulation scenarios add PhysX settings that disable sleeping and
self-collision. The tests cover explicit paths, recursive patterns, wildcard
patterns, alternation, and nested articulation roots.
"""

from __future__ import annotations

import os
import sys

import numpy as np
import warp as wp

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import (  # noqa: E402
    cpu_device,
    gpu_device,
    gpu_only,
    run_scenario,
)
from common.nested_rigid_bodies import (  # noqa: E402
    ArticulationViewAtNestedRootLinkCommon,
    ArticulationViewNestedLinksCommon,
    ArticulationViewRecursiveRootLinkCommon,
    RigidBodyViewExplicitNestedPathsCommon,
    RigidBodyViewNestedAlternationCommon,
    RigidBodyViewRecursiveNamedLinkCommon,
    RigidBodyViewRecursiveUnderRobotCommon,
    RigidBodyViewStandaloneExplicitPathsCommon,
    RigidBodyViewStandaloneRecursiveUnderClusterCommon,
    RigidBodyViewWildcardUnderRobotCommon,
    _NestedLinkArticulationBase,
)
from physx_usd_schemas import PhysxSchema  # noqa: E402

# ---------------------------------------------------------------------------
# ovphysx engine-specific extension.
# ---------------------------------------------------------------------------


class _PhysxArticulationApiMixin:
    """Configure each nested robot articulation for deterministic tests.

    The mixin disables sleeping and self-collision on every replicated robot
    root.
    """

    def _apply_engine_specifics(self) -> None:
        super()._apply_engine_specifics()
        for i in range(self.num_envs):
            prim = self.stage.GetPrimAtPath(f"/envs/env{i}/Robot")
            if prim:
                arti_api = PhysxSchema.PhysxArticulationAPI.Apply(prim)
                arti_api.CreateSleepThresholdAttr(0.0)
                arti_api.CreateEnabledSelfCollisionsAttr().Set(False)


class _ArticulationViewNestedLinksScenario(_PhysxArticulationApiMixin, ArticulationViewNestedLinksCommon):
    pass


class _ArticulationViewAtNestedRootLinkScenario(_PhysxArticulationApiMixin, ArticulationViewAtNestedRootLinkCommon):
    pass


# ---------------------------------------------------------------------------
# Test classes.
# ---------------------------------------------------------------------------


class TestArticulationViewNestedLinks:
    """Resolve four-link, three-DOF articulations from their outer Robot prims."""

    def test_articulation_view_nested_links_ovphysx_cc(self) -> None:
        """Check topology and root paths with CPU simulation and CPU tensors."""
        run_scenario(self, _ArticulationViewNestedLinksScenario, "physx", cpu_device())

    @gpu_only
    def test_articulation_view_nested_links_ovphysx_gg(self) -> None:
        """Check topology and root paths with GPU simulation and GPU tensors."""
        run_scenario(self, _ArticulationViewNestedLinksScenario, "physx", gpu_device())


class TestArticulationViewAtNestedRootLink:
    """Resolve four-link, three-DOF articulations from nested base-link prims."""

    def test_articulation_view_at_nested_root_link_ovphysx_cc(self) -> None:
        """Check base-link articulation resolution with CPU simulation and CPU tensors."""
        run_scenario(self, _ArticulationViewAtNestedRootLinkScenario, "physx", cpu_device())

    @gpu_only
    def test_articulation_view_at_nested_root_link_ovphysx_gg(self) -> None:
        """Check base-link articulation resolution with GPU simulation and GPU tensors."""
        run_scenario(self, _ArticulationViewAtNestedRootLinkScenario, "physx", gpu_device())


class _ExplicitNestedScenario(_PhysxArticulationApiMixin, RigidBodyViewExplicitNestedPathsCommon):
    pass


class _RecursiveUnderRobotScenario(_PhysxArticulationApiMixin, RigidBodyViewRecursiveUnderRobotCommon):
    pass


class _RecursiveNamedLinkScenario(_PhysxArticulationApiMixin, RigidBodyViewRecursiveNamedLinkCommon):
    pass


class _ArticulationRecursiveScenario(_PhysxArticulationApiMixin, ArticulationViewRecursiveRootLinkCommon):
    pass


class _WildcardUnderRobotScenario(_PhysxArticulationApiMixin, RigidBodyViewWildcardUnderRobotCommon):
    pass


class _NestedAlternationScenario(_PhysxArticulationApiMixin, RigidBodyViewNestedAlternationCommon):
    pass


class _LinkComWriteScenario(_PhysxArticulationApiMixin, _NestedLinkArticulationBase):
    """Write centers of mass through a rigid-body view over every link, root included.

    A center of mass shares the pose's seven-float layout but is a mass property: it
    must reach each link and must not move the articulation the way a root pose
    write does.
    """

    def on_start(self, sim: object) -> None:
        """Create the link and articulation views.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        self.links = sim.create_rigid_body_view("/envs/*/Robot/**")
        self.robots = sim.create_articulation_view("/envs/*/Robot")
        self.check_rigid_body_view(self.links, self.num_envs * self.LINKS_PER_ROBOT)

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Rewrite every link's center of mass, then only the root links', once the scene has stepped.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        del sim, dt
        if stepno < 1:
            return
        roots = self.robots.get_data("root-transforms").numpy().copy()
        coms = self.links.get_data("coms").numpy().reshape(self.links.count, 7).astype("float32")
        # A non-identity rotation catches a dropped or reordered quaternion write.
        coms[:, 0] += 0.05
        coms[:, 3:7] = (0.0, 0.0, np.sin(0.3), np.cos(0.3))
        self._write_coms(coms, np.arange(self.links.count))
        # Root links alone are the rows a pose write would redirect to the articulation.
        paths = list(self.links.get_metadata("prim-paths"))
        root_rows = np.array([row for row, path in enumerate(paths) if path.endswith("/base_link")])
        assert len(root_rows) == self.num_envs, f"expected one base_link per robot in {paths}"
        coms[root_rows, 1] += 0.02
        self._write_coms(coms, root_rows)
        np.testing.assert_allclose(
            self.robots.get_data("root-transforms").numpy(),
            roots,
            atol=1e-6,
            err_msg="a center-of-mass write moved the articulation roots",
        )
        self.finish()

    def _write_coms(self, coms: np.ndarray, rows: np.ndarray) -> None:
        """Write the selected rows of a full center-of-mass table and require them to read back.

        Args:
            coms: Center-of-mass table with one row per link.
            rows: Link rows to write.

        """
        indices = wp.from_numpy(rows.astype(np.int32), dtype=wp.int32, device=self.wp_device)
        self.links.set_data("coms", wp.from_numpy(coms, dtype=wp.float32, device=self.wp_device), indices)
        np.testing.assert_allclose(
            self.links.get_data("coms").numpy().reshape(self.links.count, 7),
            coms,
            atol=1e-5,
            err_msg=f"link centers of mass did not take the values written to rows {rows.tolist()}",
        )


# Standalone-cluster variants don't need PhysxArticulationAPI.
_StandaloneExplicitScenario = RigidBodyViewStandaloneExplicitPathsCommon
_StandaloneRecursiveScenario = RigidBodyViewStandaloneRecursiveUnderClusterCommon


class TestRigidBodyViewExplicitNestedPaths:
    """Resolve one deepest articulation link from each explicit environment path."""

    def test_rigid_body_view_explicit_nested_paths_ovphysx_cc(self) -> None:
        """Resolve explicit ``link_2`` paths with CPU simulation and CPU tensors."""
        run_scenario(self, _ExplicitNestedScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_explicit_nested_paths_ovphysx_gg(self) -> None:
        """Resolve explicit ``link_2`` paths with GPU simulation and GPU tensors."""
        run_scenario(self, _ExplicitNestedScenario, "physx", gpu_device())


class TestRigidBodyViewRecursiveUnderRobot:
    """Resolve all four rigid links below each Robot through recursive descent."""

    def test_rigid_body_view_recursive_under_robot_ovphysx_cc(self) -> None:
        """Resolve every Robot descendant with CPU simulation and CPU tensors."""
        run_scenario(self, _RecursiveUnderRobotScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_recursive_under_robot_ovphysx_gg(self) -> None:
        """Resolve every Robot descendant with GPU simulation and GPU tensors."""
        run_scenario(self, _RecursiveUnderRobotScenario, "physx", gpu_device())


class TestRigidBodyViewRecursiveNamedLink:
    """Resolve one deepest ``link_2`` per Robot with a recursive-tail pattern."""

    def test_rigid_body_view_recursive_named_link_ovphysx_cc(self) -> None:
        """Resolve recursive ``link_2`` matches with CPU simulation and CPU tensors."""
        run_scenario(self, _RecursiveNamedLinkScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_recursive_named_link_ovphysx_gg(self) -> None:
        """Resolve recursive ``link_2`` matches with GPU simulation and GPU tensors."""
        run_scenario(self, _RecursiveNamedLinkScenario, "physx", gpu_device())


class TestArticulationViewRecursiveRootLink:
    """Resolve nested articulation topology with a recursive base-link pattern."""

    def test_articulation_view_recursive_root_link_ovphysx_cc(self) -> None:
        """Resolve recursive base links with CPU simulation and CPU tensors."""
        run_scenario(self, _ArticulationRecursiveScenario, "physx", cpu_device())

    @gpu_only
    def test_articulation_view_recursive_root_link_ovphysx_gg(self) -> None:
        """Resolve recursive base links with GPU simulation and GPU tensors."""
        run_scenario(self, _ArticulationRecursiveScenario, "physx", gpu_device())


class TestRigidBodyViewWildcardUnderRobot:
    """Ensure a one-level Robot wildcard selects only each base link."""

    def test_rigid_body_view_wildcard_under_robot_ovphysx_cc(self) -> None:
        """Check non-recursive base-link matching with CPU simulation and CPU tensors."""
        run_scenario(self, _WildcardUnderRobotScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_wildcard_under_robot_ovphysx_gg(self) -> None:
        """Check non-recursive base-link matching with GPU simulation and GPU tensors."""
        run_scenario(self, _WildcardUnderRobotScenario, "physx", gpu_device())


class TestRigidBodyViewNestedAlternation:
    """Resolve each base link and first child through leaf-name alternation."""

    def test_rigid_body_view_nested_alternation_ovphysx_cc(self) -> None:
        """Resolve two alternated links per Robot with CPU simulation and CPU tensors."""
        run_scenario(self, _NestedAlternationScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_nested_alternation_ovphysx_gg(self) -> None:
        """Resolve two alternated links per Robot with GPU simulation and GPU tensors."""
        run_scenario(self, _NestedAlternationScenario, "physx", gpu_device())


class TestRigidBodyViewStandaloneExplicitPaths:
    """Resolve every non-articulated cluster body from an explicit path list."""

    def test_rigid_body_view_standalone_explicit_paths_ovphysx_cc(self) -> None:
        """Resolve all explicit cluster bodies with CPU simulation and CPU tensors."""
        run_scenario(self, _StandaloneExplicitScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_standalone_explicit_paths_ovphysx_gg(self) -> None:
        """Resolve all explicit cluster bodies with GPU simulation and GPU tensors."""
        run_scenario(self, _StandaloneExplicitScenario, "physx", gpu_device())


class TestRigidBodyViewStandaloneRecursiveUnderCluster:
    """Resolve every non-articulated cluster body through recursive descent."""

    def test_rigid_body_view_standalone_recursive_under_cluster_ovphysx_cc(self) -> None:
        """Resolve recursive cluster descendants with CPU simulation and CPU tensors."""
        run_scenario(self, _StandaloneRecursiveScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_body_view_standalone_recursive_under_cluster_ovphysx_gg(self) -> None:
        """Resolve recursive cluster descendants with GPU simulation and GPU tensors."""
        run_scenario(self, _StandaloneRecursiveScenario, "physx", gpu_device())


class TestLinkComWrite:
    """Write link centers of mass through a rigid-body view that includes each root link."""

    def test_link_com_write_ovphysx_cc(self) -> None:
        """Write link centers of mass with CPU simulation and CPU tensors."""
        run_scenario(self, _LinkComWriteScenario, "physx", cpu_device())

    @gpu_only
    def test_link_com_write_ovphysx_gg(self) -> None:
        """Write link centers of mass with GPU simulation and GPU tensors."""
        run_scenario(self, _LinkComWriteScenario, "physx", gpu_device())
