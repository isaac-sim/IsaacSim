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

"""Read-only stage checks with stale-result tracking."""

from __future__ import annotations

from collections.abc import Callable

import omni.usd
from pxr import Sdf, Usd, UsdPhysics

from ._stage_watch import StageWatch, changed_prim_paths
from .stage_assessment import TeleopTargetAssessment, assess_teleop_target


def _watched_paths(report: TeleopTargetAssessment) -> tuple[Sdf.Path, ...]:
    """Return the selected prim and its connected topology, whose edits invalidate findings."""
    paths = {
        path
        for path in (
            report.selected_path,
            report.target_path,
            report.rigid_body_path,
            report.articulation_root_path,
            *report.articulation_root_paths,
            report.articulation_selection_path,
            report.root_body_path,
            *report.body_paths,
            *report.joint_paths,
            *report.world_anchor_joint_paths,
            *report.asset_articulation_paths,
            *report.attachment_joint_paths,
        )
        if path and Sdf.Path.IsValidPathString(path) and Sdf.Path(path).IsAbsolutePath()
    }
    return tuple(Sdf.Path(path) for path in sorted(paths))


class StageCheckSession:
    """Inspect controller targets and track changes to their connected physics.

    Args:
        on_invalidated: Optional observer called when findings become stale.
    """

    def __init__(self, on_invalidated: Callable[[], None] | None = None) -> None:
        self.report: TeleopTargetAssessment | None = None
        self.stale = True
        self._watch: StageWatch | None = None
        self._watched: tuple[Sdf.Path, ...] = ()
        self._on_invalidated = on_invalidated

    @property
    def _stage(self) -> Usd.Stage | None:
        return self._watch.stage if self._watch is not None else None

    def close(self) -> None:
        """Detach stage notices and discard findings."""
        if self._watch is not None:
            self._watch.close()
            self._watch = None
        self._watched = ()
        self.report = None
        self.stale = True

    def invalidate(self) -> None:
        """Mark the previous findings stale until another inspection."""
        self.stale = True
        if self._on_invalidated is not None:
            self._on_invalidated()

    def _on_changed(self, notice: Usd.Notice.ObjectsChanged) -> None:
        """Invalidate selected prims or connected topology after external edits, notifying once per check."""
        if self.stale or self.report is None or self._stage is None:
            return
        watched = self._watched
        for prim_path in changed_prim_paths(notice):
            if any(prim_path.HasPrefix(path) or path.HasPrefix(prim_path) for path in watched):
                self.invalidate()
                return
            # A joint outside the selected namespace can newly connect to it.
            prim = self._stage.GetPrimAtPath(prim_path)
            if prim and prim.IsA(UsdPhysics.Joint):
                joint = UsdPhysics.Joint(prim)
                targets = (*joint.GetBody0Rel().GetTargets(), *joint.GetBody1Rel().GetTargets())
                if any(target.HasPrefix(path) or path.HasPrefix(target) for target in targets for path in watched):
                    self.invalidate()
                    return

    def inspect(
        self,
        prim_path: str,
        control_kind: str,
        *,
        search_children: bool = False,
        ee_link: str = "",
        drive_mode: str = "auto",
        articulation_path: str | None = None,
    ) -> TeleopTargetAssessment:
        """Read the current stage without authoring physics or configuring controllers.

        Args:
            prim_path: Selected prim or placement scope.
            control_kind: Controller kind accepted by assess_teleop_target.
            search_children: Discover all matching targets under a scope.
            ee_link: Exact body path or unique link name for IK.
            drive_mode: Requested base drive mode.
            articulation_path: Floating payload scope or the gripper Xform for an arm/gripper attachment check.

        Returns:
            Read-only stage findings.
        """
        self.close()
        stage = omni.usd.get_context().get_stage()
        self.report = assess_teleop_target(
            prim_path,
            control_kind,
            stage=stage,
            search_children=search_children,
            ee_link=ee_link,
            drive_mode=drive_mode,
            articulation_path=articulation_path,
        )
        if stage is not None:
            self._watched = _watched_paths(self.report)
            self._watch = StageWatch(stage, self._on_changed)
        self.stale = False
        return self.report
