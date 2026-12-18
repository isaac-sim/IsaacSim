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

"""Tests for the two-tone link selection outline (OMPE-100493)."""

from collections.abc import Callable

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
from isaacsim.robot.schema.ui.link_selection_outline import (
    DEFAULT_SELECTION_GROUP,
    DEFAULT_SUBTREE_WIDTH,
    SETTING_ENABLED,
    SETTING_INTERIOR_FLAGS,
    SETTING_OUTLINE_WIDTH,
    SETTING_PROTECT_CUSTOM_GROUPS,
    SETTING_PROTECT_OPT_IN,
    SOLID_PRIORITY,
    LinkSelectionOutline,
    collect_link_outline_paths,
    is_link_prim,
    per_group_outline_available,
)
from pxr import Usd, UsdGeom, UsdPhysics

OUTLINE_WIDTHS = "/persistent/app/viewport/outline/widths"


class _KitWithPerGroup:
    """Stand-in for a UsdContext exposing the OMPE-100493 per-group API."""

    def set_selection_group_priority(self, group_id: int, priority: float) -> None:
        pass


class _KitWithoutPerGroup:
    """Stand-in for a Kit predating the per-group API."""


def _build_nested_hand_stage() -> Usd.Stage:
    """Build an in-memory stage mirroring the inspire_hand link nesting.

    Structure::

        /hand/Geometry/base            (rigid body link)
            /base/base_mesh            (own visual mesh)
            /base_col/base_col_mesh    (own collision mesh)
            /finger_1                  (nested rigid body link)
                /finger_1/f1_mesh      (finger own mesh)
                /finger_2              (deeper nested link)
                    /finger_2/f2_mesh

    Returns:
        The composed in-memory stage.
    """
    stage = Usd.Stage.CreateInMemory()
    base = UsdGeom.Xform.Define(stage, "/hand/Geometry/base").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    UsdGeom.Mesh.Define(stage, "/hand/Geometry/base/base/base_mesh")
    UsdGeom.Mesh.Define(stage, "/hand/Geometry/base/base_col/base_col_mesh")

    finger_1 = UsdGeom.Xform.Define(stage, "/hand/Geometry/base/finger_1").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(finger_1)
    UsdGeom.Mesh.Define(stage, "/hand/Geometry/base/finger_1/finger_1/f1_mesh")

    finger_2 = UsdGeom.Xform.Define(stage, "/hand/Geometry/base/finger_1/finger_2").GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(finger_2)
    UsdGeom.Mesh.Define(stage, "/hand/Geometry/base/finger_1/finger_2/finger_2/f2_mesh")
    return stage


class TestLinkSelectionOutline(omni.kit.test.AsyncTestCase):
    """Validate the own/nested Gprim split used for the two-tone outline."""

    async def test_parent_link_splits_own_and_nested(self):
        stage = _build_nested_hand_stage()
        own, nested = collect_link_outline_paths(stage, "/hand/Geometry/base")
        self.assertEqual(
            own,
            {
                "/hand/Geometry/base/base/base_mesh",
                "/hand/Geometry/base/base_col/base_col_mesh",
            },
        )
        self.assertEqual(
            nested,
            {
                "/hand/Geometry/base/finger_1/finger_1/f1_mesh",
                "/hand/Geometry/base/finger_1/finger_2/finger_2/f2_mesh",
            },
        )

    async def test_mid_link_prunes_only_deeper_links(self):
        stage = _build_nested_hand_stage()
        own, nested = collect_link_outline_paths(stage, "/hand/Geometry/base/finger_1")
        self.assertEqual(own, {"/hand/Geometry/base/finger_1/finger_1/f1_mesh"})
        self.assertEqual(nested, {"/hand/Geometry/base/finger_1/finger_2/finger_2/f2_mesh"})

    async def test_leaf_link_has_no_nested(self):
        stage = _build_nested_hand_stage()
        own, nested = collect_link_outline_paths(stage, "/hand/Geometry/base/finger_1/finger_2")
        self.assertEqual(own, {"/hand/Geometry/base/finger_1/finger_2/finger_2/f2_mesh"})
        self.assertEqual(nested, set())

    async def test_non_link_prim_is_ignored(self):
        stage = _build_nested_hand_stage()
        own, nested = collect_link_outline_paths(stage, "/hand/Geometry")
        self.assertEqual(own, set())
        self.assertEqual(nested, set())

    async def test_is_link_prim(self):
        stage = _build_nested_hand_stage()
        self.assertTrue(is_link_prim(stage.GetPrimAtPath("/hand/Geometry/base")))
        self.assertFalse(is_link_prim(stage.GetPrimAtPath("/hand/Geometry")))
        self.assertFalse(is_link_prim(stage.GetPrimAtPath("/does/not/exist")))

    async def test_per_group_detection(self):
        """Detection keys off our own opt-in, never Kit's protectCustomGroups.

        Kit registers that setting at UsdContext startup and defaults it to
        false, so reading it cannot distinguish "app disabled it" from "nobody
        touched it" -- keying off it would silently disable the feature.
        """
        settings = carb.settings.get_settings()
        saved = settings.get(SETTING_PROTECT_OPT_IN)
        try:
            settings.destroy_item(SETTING_PROTECT_OPT_IN)
            self.assertTrue(per_group_outline_available(_KitWithPerGroup()))
            self.assertFalse(per_group_outline_available(_KitWithoutPerGroup()))

            settings.set_bool(SETTING_PROTECT_OPT_IN, True)
            self.assertTrue(per_group_outline_available(_KitWithPerGroup()))

            settings.set_bool(SETTING_PROTECT_OPT_IN, False)
            self.assertFalse(per_group_outline_available(_KitWithPerGroup()))
        finally:
            if saved is None:
                settings.destroy_item(SETTING_PROTECT_OPT_IN)
            else:
                settings.set_bool(SETTING_PROTECT_OPT_IN, bool(saved))


class _FakeSelection:
    """Selection stand-in returning a settable path list."""

    def __init__(self) -> None:
        self.paths: list[str] = []

    def get_selected_prim_paths(self) -> list[str]:
        return list(self.paths)


class _FakePerGroupContext:
    """UsdContext stand-in with the per-group outline API and the Kit production/110.4 width contract.

    Group 255's width setter writes the global outline width, and any other group's width is a sparse override
    under ``/persistent/app/viewport/outline/widths``, as in Kit. Priorities, union flags and group membership are
    recorded rather than sent to a renderer.
    """

    def __init__(self, stage: Usd.Stage) -> None:
        self._stage = stage
        self.selection = _FakeSelection()
        self._next_group = 1
        self.groups: dict[str, int] = {}
        self.priorities: dict[int, float] = {}
        self.union_flags: dict[int, bool] = {}

    def get_stage(self) -> Usd.Stage:
        return self._stage

    def get_selection(self) -> _FakeSelection:
        return self.selection

    def stage_event_name(self, event_type) -> str:
        return "isaacsim.robot.schema.ui.tests.fake_selection_changed"

    def register_selection_group(self) -> int:
        group_id = self._next_group
        self._next_group += 1
        return group_id

    def set_selection_group_outline_color(self, group_id: int, color) -> None:
        pass

    def set_selection_group_shade_color(self, group_id: int, color) -> None:
        pass

    def set_selection_group(self, group_id: int, path: str) -> None:
        if group_id:
            self.groups[path] = group_id
        else:
            self.groups.pop(path, None)

    def set_selection_group_outline_width(self, group_id: int, width: float) -> None:
        settings = carb.settings.get_settings()
        if group_id == DEFAULT_SELECTION_GROUP:
            settings.set_int(SETTING_OUTLINE_WIDTH, int(round(width)))
        else:
            settings.set_float(f"{OUTLINE_WIDTHS}/{group_id}", float(width))

    def set_selection_group_priority(self, group_id: int, priority: float) -> None:
        self.priorities[group_id] = priority

    def set_selection_group_union_flag(self, group_id: int, enabled: bool) -> None:
        self.union_flags[group_id] = enabled


class TestLinkSelectionOutlinePerGroupMode(omni.kit.test.AsyncTestCase):
    """Entering and leaving link mode on a Kit with the per-group outline API."""

    USER_WIDTH = 3

    async def setUp(self):
        self._settings = carb.settings.get_settings()
        self._saved = {
            path: self._settings.get(path)
            for path in (
                SETTING_OUTLINE_WIDTH,
                SETTING_INTERIOR_FLAGS,
                SETTING_ENABLED,
                SETTING_PROTECT_OPT_IN,
                SETTING_PROTECT_CUSTOM_GROUPS,
                OUTLINE_WIDTHS,
            )
        }
        self._settings.set_int(SETTING_OUTLINE_WIDTH, self.USER_WIDTH)
        self._settings.set_bool(SETTING_ENABLED, True)
        self._settings.destroy_item(SETTING_PROTECT_OPT_IN)
        # The tests play the real timeline, whose other listeners (Replicator, physics) need an open stage.
        await omni.usd.get_context().new_stage_async()
        self._timeline = omni.timeline.get_timeline_interface()
        self._set_timeline_state(self._timeline.stop)
        self._ctx = _FakePerGroupContext(_build_nested_hand_stage())
        self._outline = LinkSelectionOutline(self._ctx)

    async def tearDown(self):
        self._outline.destroy()
        self._set_timeline_state(self._timeline.stop)
        for path, value in self._saved.items():
            self._settings.destroy_item(path)
            if isinstance(value, dict):
                for key, entry in value.items():
                    self._settings.set(f"{path}/{key}", entry)
            elif value is not None:
                self._settings.set(path, value)

    def _select(self, *paths: str) -> None:
        self._ctx.selection.paths = list(paths)
        self._outline._on_selection_changed()

    def _set_timeline_state(self, change: Callable[[], None]) -> None:
        """Request a timeline state change and commit it, which dispatches its event right away."""
        change()
        self._timeline.commit()

    def _assert_stock_outline(self) -> None:
        """No link groups, per-group params or width changes are left for the renderer."""
        self.assertEqual(self._ctx.groups, {})
        for group_id in (self._outline._solid_group_id, self._outline._subtree_group_id):
            self.assertEqual(self._ctx.priorities.get(group_id, 0.0), 0.0)
            self.assertFalse(self._ctx.union_flags.get(group_id, False))
            self.assertIsNone(self._settings.get(f"{OUTLINE_WIDTHS}/{group_id}"))
        self.assertEqual(self._ctx.priorities.get(DEFAULT_SELECTION_GROUP, 0.0), 0.0)
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), self.USER_WIDTH)

    async def test_leaving_link_mode_restores_global_outline_width(self):
        """Group 255's width is the global outline width on this Kit; it must come back, never become 0."""
        self._select("/hand/Geometry/base")
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), DEFAULT_SUBTREE_WIDTH)
        self._select("/hand/Geometry")
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), self.USER_WIDTH)
        self._select("/hand/Geometry/base/finger_1")
        self._select()
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), self.USER_WIDTH)

    async def test_leaving_link_mode_clears_per_group_params(self):
        """Nothing per-group is left for the renderer once no link is selected."""
        self._select("/hand/Geometry/base")
        solid = self._outline._solid_group_id
        subtree = self._outline._subtree_group_id
        self.assertEqual(self._ctx.priorities[solid], SOLID_PRIORITY)
        self.assertTrue(self._ctx.union_flags[subtree])
        self.assertIsNotNone(self._settings.get(f"{OUTLINE_WIDTHS}/{subtree}"))

        self._select("/hand/Geometry")
        for group_id in (solid, subtree, DEFAULT_SELECTION_GROUP):
            self.assertEqual(self._ctx.priorities.get(group_id, 0.0), 0.0)
        for group_id in (solid, subtree):
            self.assertFalse(self._ctx.union_flags.get(group_id, False))
            self.assertIsNone(self._settings.get(f"{OUTLINE_WIDTHS}/{group_id}"))
        self.assertEqual(self._ctx.groups, {})

        # Selecting a link again re-applies everything.
        self._select("/hand/Geometry/base")
        self.assertEqual(self._ctx.priorities[solid], SOLID_PRIORITY)
        self.assertIsNotNone(self._settings.get(f"{OUTLINE_WIDTHS}/{subtree}"))

    async def test_enabled_setting_applies_without_a_selection_change(self):
        """Switching the feature off or on at runtime takes effect at once, not on the next click."""
        self._select("/hand/Geometry/base")
        self.assertTrue(self._ctx.groups)

        self._settings.set_bool(SETTING_ENABLED, False)
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(self._ctx.groups, {})
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), self.USER_WIDTH)

        self._settings.set_bool(SETTING_ENABLED, True)
        await omni.kit.app.get_app().next_update_async()
        self.assertTrue(self._ctx.groups)

    async def test_simulation_switches_the_outline_off_until_stop(self):
        """Play and pause turn the outline off for the current selection; stop brings it back."""
        self._select("/hand/Geometry/base")
        applied = dict(self._ctx.groups)
        self.assertTrue(applied)

        self._set_timeline_state(self._timeline.play)
        self._assert_stock_outline()

        self._set_timeline_state(self._timeline.pause)
        self._assert_stock_outline()

        # Selections made during the simulation keep the stock outline too.
        self._select("/hand/Geometry/base/finger_1")
        self._assert_stock_outline()
        self._select("/hand/Geometry/base")
        self._assert_stock_outline()

        self._set_timeline_state(self._timeline.stop)
        self.assertEqual(self._ctx.groups, applied)
        self.assertEqual(self._ctx.priorities[self._outline._solid_group_id], SOLID_PRIORITY)
        self.assertEqual(self._settings.get(SETTING_OUTLINE_WIDTH), DEFAULT_SUBTREE_WIDTH)

    async def test_stop_keeps_a_disabled_outline_off(self):
        """Stopping the timeline does not override the user's enabled setting."""
        self._select("/hand/Geometry/base")
        self._settings.set_bool(SETTING_ENABLED, False)
        await omni.kit.app.get_app().next_update_async()

        self._set_timeline_state(self._timeline.play)
        self._set_timeline_state(self._timeline.stop)
        self.assertEqual(self._ctx.groups, {})
        self.assertFalse(self._settings.get(SETTING_ENABLED))
