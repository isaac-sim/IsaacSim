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

"""Distinct viewport outline for selected rigid body links (OMPE-100493).

When a prim that is a rigid body link (``UsdPhysics.RigidBodyAPI`` or
``IsaacLinkAPI``) is selected, the default viewport outline highlights its
entire scenegraph subtree with one color. For nested rigid body assets
(e.g. a URDF-imported hand where finger links are children of the palm
link) this makes it impossible to tell which meshes belong to the selected
link itself.

While a link is selected, its Gprims are split across two selection
groups, matching the OMPE-100493 design mockup:

- the link's *own* meshes -- descendants reached without crossing into a
  nested child link -- go to a solid group using the stock selection
  orange, and
- every mesh under nested child links goes to a single *subtree* group
  drawn in a light translucent color, so the whole prim structure stays
  readable as one light silhouette.

The default selection outline (group 255) draws per-prim outlines on
every selected prim regardless of custom group membership and always
renders on top, so it is made fully transparent while a link is selected
(and restored afterwards). ``interiorFlags`` is set to 1 at the same time
so the pass draws only group silhouettes instead of per-prim interior
boundary lines.

On Kit builds with the OMPE-100493 outline features (per-group
width/priority/union-band API on ``UsdContext`` plus the
``/app/viewport/outline/protectCustomGroups`` sync fix, which this
extension enables for the session because Kit ships it opt-in), a cleaner
path is used instead: the solid group gets a narrow high-priority outline, the
subtree group a wide low-priority one, both feed the group-255-styled
union band, and the default selection look is restyled (not hidden) while
a link is selected. The mockup's double line renders at coincident
sections, the solid outline stays continuous across occluding child
links, and none of the legacy workarounds below (255 hide, global width
override, parking group) are needed.

Note on overlapping outlines (legacy Kit only): the outline pass resolves
one selection group per pixel, so coincident sections render a single
line (the link's solid color wins on its exposed silhouette; the front
prim wins where a nested link occludes the selected one).

The link outline is an editing aid. It is off while the timeline plays or
is paused, so a simulation keeps the stock outline and its GPU cost, and
it comes back for the current selection when the timeline stops.
"""

from typing import Any

import carb.eventdispatcher
import carb.settings
import omni.timeline
import omni.usd
from pxr import Sdf, Usd, UsdGeom, UsdPhysics
from usd.schema.isaac import robot_schema

SETTING_ROOT = "/persistent/exts/isaacsim.robot.schema.ui/linkSelectionOutline/"
SETTING_ENABLED = SETTING_ROOT + "enabled"
SETTING_SOLID_COLOR = SETTING_ROOT + "solidColor"
SETTING_WIDTH = SETTING_ROOT + "width"

SETTING_OUTLINE_WIDTH = "/persistent/app/viewport/outline/width"
"""Global outline width in pixels. The legacy path raises it for the whole
pass while a link is selected. On Kit builds with per-group widths it is
also group 255's width, which the union band uses, so the per-group path
sets it to the band width. Both paths restore the user's value afterwards."""

SETTING_OUTLINE_WIDTHS = "/persistent/app/viewport/outline/widths"
"""Kit's sparse per-group width overrides; a group without an entry uses the
global width."""

SETTING_OUTLINE_COLOR = "/persistent/app/viewport/outline/color"
"""Flat float array of outline colors per selection group; the last four floats are group 255."""

SETTING_INTERIOR_FLAGS = "/persistent/app/viewport/outline/interiorFlags"
"""When non-zero, the outline pass draws only group silhouettes and skips
interior prim-vs-prim boundary lines."""

DEFAULT_SELECTION_GROUP = 255
"""The selection group the viewport uses for the regular selection outline."""

DEFAULT_LINK_OUTLINE_WIDTH = 2
"""Outline width applied while a link is selected. Set the width setting
to 0 to keep the user's global width untouched.

Kept at half the subtree width so the light band still reads as a second
line outside the solid one. See DEFAULT_SUBTREE_WIDTH for why both are
small."""

DEFAULT_SOLID_COLOR = (1.0, 0.6, 0.0, 1.0)
"""Solid outline for the meshes owned directly by the selected link.

Matches Kit's default selection orange (and the default intersection
color, which fills the boundary toward nested links) so the link outline
reads exactly like selecting its meshes directly.
"""
SUBTREE_COLOR = (1.0, 0.98, 0.9, 0.6)
"""Outline for meshes under nested child links: the light color from the
OMPE-100493 design mockup, so the whole prim structure reads as one light
silhouette while the selected link's own meshes stand out in the solid
selection orange.
"""
INVISIBLE_COLOR = (0.0, 0.0, 0.0, 0.0)
FALLBACK_SELECTION_COLOR = (1.0, 0.6, 0.0, 1.0)
"""Kit's default selection outline color, used for the parking group."""

SETTING_SUBTREE_WIDTH = SETTING_ROOT + "subtreeWidth"
DEFAULT_SUBTREE_WIDTH = 4
"""Width in pixels of the light structure outline (per-group path only).

This is the single knob that decides what the per-group outline costs. Kit's
legacy outline scans one discrete circle of radius W, but the per-group scan
walks every circle from 1 to the widest configured group, so its cost grows
with the square of the width while the legacy path stays flat. Measured on an
L40 at 720p with the OMPE-100493 inspire_hand asset, per-group minus legacy:
+0.35 ms at width 4, +1.6 ms at width 8, +5.9 ms at width 15. Dropping this
from 8 to 4 removes roughly three quarters of that with no Kit-side change.
Raise it only if the wider band is worth the frame time."""

SOLID_PRIORITY = 10.0
"""Outline priority of the link's own meshes: wins over the subtree band
and stays continuous where nested child links occlude the link."""
SUBTREE_PRIORITY = 1.0

SETTING_PROTECT_CUSTOM_GROUPS = "/app/viewport/outline/protectCustomGroups"
"""Kit's custom-group sync fix. Opt-in since Kit !47370: Kit registers it at
``UsdContext`` startup and defaults it to False, so it reads as False both when
the app disabled it and when nobody touched it. The two cannot be told apart,
hence the extension-side switch below rather than probing this one."""

SETTING_PROTECT_OPT_IN = SETTING_ROOT + "protectCustomGroups"
"""Whether to enable Kit's protected custom-group sync on our behalf. Turn it
off to exercise the legacy path on a Kit that supports the per-group features."""


def per_group_outline_available(usd_context: Any) -> bool:
    """Check for the OMPE-100493 per-group outline features in this Kit.

    Requires the per-group API on ``UsdContext`` (the same Kit change set
    ships the protected custom-group sync, so the API implies it is
    available) and our opt-in switch.

    Args:
        usd_context: The USD context instance.

    Returns:
        True when the per-group outline path can be used.
    """
    if not hasattr(usd_context, "set_selection_group_priority"):
        return False
    opt_in = carb.settings.get_settings().get(SETTING_PROTECT_OPT_IN)
    return opt_in is None or bool(opt_in)


def is_link_prim(prim: Usd.Prim) -> bool:
    """Check whether a prim is a rigid body link.

    A prim counts as a link when it has ``UsdPhysics.RigidBodyAPI`` or the
    robot schema ``IsaacLinkAPI`` applied.

    Args:
        prim: The prim to check.

    Returns:
        True when the prim is a valid link prim.
    """
    if not prim or not prim.IsValid():
        return False
    return prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.HasAPI(robot_schema.Classes.LINK_API.value)


def collect_link_outline_paths(stage: Usd.Stage, link_path: str) -> tuple[set[str], set[str]]:
    """Split the Gprim descendants of a link into own and nested sets.

    Traverses the subtree of ``link_path`` (including instance proxies,
    since URDF-imported assets reference their meshes through instanceable
    prims). Descent stops at any descendant that is itself a link; every
    Gprim found below such a boundary belongs to a nested child link.

    Args:
        stage: The USD stage.
        link_path: Path of the selected link prim.

    Returns:
        Tuple ``(own_paths, nested_paths)`` of Gprim path strings: meshes
        owned directly by the link, and meshes under nested child links.
        Both sets are empty when the prim is not a valid link.
    """
    link_prim = stage.GetPrimAtPath(link_path)
    if not is_link_prim(link_prim):
        return set(), set()

    own: set[str] = set()
    nested: set[str] = set()

    it = iter(Usd.PrimRange(link_prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)))
    for prim in it:
        if prim != link_prim and is_link_prim(prim):
            it.PruneChildren()
            for sub in Usd.PrimRange(prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
                if sub.IsA(UsdGeom.Gprim):
                    nested.add(str(sub.GetPath()))
            continue
        if prim.IsA(UsdGeom.Gprim):
            own.add(str(prim.GetPath()))

    return own, nested


class LinkSelectionOutline:
    """Applies the link outline groups on USD selection changes.

    Active only in edit mode: while the timeline plays or is paused, the
    current selection keeps the stock outline.

    Args:
        usd_context: Optional USD context. Uses the default context if None.
    """

    def __init__(self, usd_context: Any | None = None) -> None:
        self._usd_context: Any = usd_context or omni.usd.get_context()
        self._solid_group_id: int | None = None
        self._subtree_group_id: int | None = None
        self._default_look_group_id: int | None = None
        self._assigned: dict[str, int] = {}
        self._parked: set[str] = set()
        self._saved_width: int | None = None
        self._saved_selection_color: tuple[float, float, float, float] | None = None
        self._saved_interior_flags: int | None = None
        self._saved_protect_custom_groups: bool | None = None
        self._settings = carb.settings.get_settings()
        self._settings.set_default_bool(SETTING_ENABLED, True)
        self._settings.set_default(SETTING_SOLID_COLOR, list(DEFAULT_SOLID_COLOR))
        self._settings.set_default_int(SETTING_WIDTH, DEFAULT_LINK_OUTLINE_WIDTH)
        self._settings.set_default_int(SETTING_SUBTREE_WIDTH, DEFAULT_SUBTREE_WIDTH)
        self._settings.set_default_bool(SETTING_PROTECT_OPT_IN, True)
        self._per_group = per_group_outline_available(self._usd_context)
        self._timeline = omni.timeline.get_timeline_interface()

        self._selection_event_sub: Any | None = carb.eventdispatcher.get_eventdispatcher().observe_event(
            observer_name="isaacsim.robot.schema.ui:link_selection_outline",
            event_name=self._usd_context.stage_event_name(omni.usd.StageEventType.SELECTION_CHANGED),
            on_event=self._on_selection_changed,
        )
        # Switching the feature off (for example to get the frame time back) applies to the current selection
        # at once rather than on the next selection change.
        self._enabled_sub: Any | None = self._settings.subscribe_to_node_change_events(
            SETTING_ENABLED, self._on_enabled_changed
        )
        # Play and pause switch the outline off for the current selection, and stop brings it back. The timeline
        # dispatches each event after its state changed, so _is_active() already reads the new state.
        self._timeline_subs: list[Any] = [
            carb.eventdispatcher.get_eventdispatcher().observe_event(
                observer_name="isaacsim.robot.schema.ui:link_selection_outline",
                event_name=event_name,
                filter=self._timeline.get_event_key(),
                on_event=self._on_timeline_event,
            )
            for event_name in (
                omni.timeline.GLOBAL_EVENT_PLAY,
                omni.timeline.GLOBAL_EVENT_PAUSE,
                omni.timeline.GLOBAL_EVENT_STOP,
            )
        ]

    def destroy(self) -> None:
        """Clear all outline assignments and release subscriptions."""
        self._selection_event_sub = None
        self._timeline_subs = []
        if self._enabled_sub is not None:
            self._settings.unsubscribe_to_change_events(self._enabled_sub)
            self._enabled_sub = None
        self.clear()
        if self._saved_protect_custom_groups is not None:
            self._settings.set_bool(SETTING_PROTECT_CUSTOM_GROUPS, self._saved_protect_custom_groups)
            self._saved_protect_custom_groups = None
        self._usd_context = None

    def clear(self) -> None:
        """Reset every outlined prim and restore the outline width.

        Call when the stage is closing or a new stage is opened so stale
        paths are not carried over.
        """
        if self._usd_context is not None:
            if self._usd_context.get_stage() is not None:
                for path in set(self._assigned) | self._parked:
                    self._usd_context.set_selection_group(0, path)
            self._restore_pass_overrides()
        self._assigned = {}
        self._parked = set()

    def _ensure_groups(self) -> None:
        """Register the selection groups on first use.

        The per-group availability latches here rather than in ``__init__``
        so a persistent opt-out set after startup is still picked up, and
        the mode must not change once groups are registered.
        """
        if self._solid_group_id is not None:
            return
        self._per_group = per_group_outline_available(self._usd_context)
        if self._per_group:
            self._enable_protected_custom_groups()
        solid = tuple(self._settings.get(SETTING_SOLID_COLOR) or DEFAULT_SOLID_COLOR)
        self._subtree_group_id = self._usd_context.register_selection_group()
        self._usd_context.set_selection_group_outline_color(self._subtree_group_id, SUBTREE_COLOR)
        self._usd_context.set_selection_group_shade_color(self._subtree_group_id, INVISIBLE_COLOR)
        self._solid_group_id = self._usd_context.register_selection_group()
        self._usd_context.set_selection_group_outline_color(self._solid_group_id, solid)
        self._usd_context.set_selection_group_shade_color(self._solid_group_id, INVISIBLE_COLOR)
        if self._per_group:
            self._apply_per_group_params()
            return
        # Parking group for prims leaving the link outline while they are
        # still selected: clearing a group assignment (group 0) does not take
        # visual effect until the prim's selection state changes, but a
        # group-to-group transfer applies immediately. Its color mirrors the
        # default selection outline so parked prims look normally selected.
        self._default_look_group_id = self._usd_context.register_selection_group()
        self._usd_context.set_selection_group_outline_color(self._default_look_group_id, FALLBACK_SELECTION_COLOR)
        self._usd_context.set_selection_group_shade_color(self._default_look_group_id, INVISIBLE_COLOR)

    def _enable_protected_custom_groups(self) -> None:
        """Turn on Kit's protected custom-group sync for the session.

        Called before the first group is registered: Kit only repairs an
        already-diverged custom-group map on a sync where the engine reports
        updated rprims, so this is a startup switch rather than something to
        toggle once groups are in use.
        """
        if self._saved_protect_custom_groups is not None:
            return
        self._saved_protect_custom_groups = bool(self._settings.get(SETTING_PROTECT_CUSTOM_GROUPS))
        self._settings.set_bool(SETTING_PROTECT_CUSTOM_GROUPS, True)

    def _apply_per_group_params(self) -> None:
        """Apply the per-group outline params for the link groups.

        Narrow high-priority solid outline over a wide low-priority
        structure band; both feed the group-255-styled union band so the
        light line runs just outside the solid one where they coincide
        (the mockup's double line). Idempotent; re-applied on every link
        selection so external resets of the outline settings arrays
        self-heal.
        """
        solid_width = float(self._settings.get(SETTING_WIDTH) or DEFAULT_LINK_OUTLINE_WIDTH)
        subtree_width = float(self._settings.get(SETTING_SUBTREE_WIDTH) or DEFAULT_SUBTREE_WIDTH)
        self._usd_context.set_selection_group_outline_width(self._solid_group_id, solid_width)
        self._usd_context.set_selection_group_priority(self._solid_group_id, SOLID_PRIORITY)
        self._usd_context.set_selection_group_union_flag(self._solid_group_id, True)
        self._usd_context.set_selection_group_outline_width(self._subtree_group_id, subtree_width)
        self._usd_context.set_selection_group_priority(self._subtree_group_id, SUBTREE_PRIORITY)
        self._usd_context.set_selection_group_union_flag(self._subtree_group_id, True)
        # Group 255 doubles as the union band while a link is selected. Its width is the global outline width
        # (Kit's setter writes that setting for group 255), so keep the user's value to restore on exit.
        if self._saved_width is None:
            self._saved_width = int(self._settings.get(SETTING_OUTLINE_WIDTH) or DEFAULT_LINK_OUTLINE_WIDTH)
        self._usd_context.set_selection_group_outline_width(DEFAULT_SELECTION_GROUP, subtree_width)
        self._usd_context.set_selection_group_priority(DEFAULT_SELECTION_GROUP, SUBTREE_PRIORITY)

    def _clear_per_group_params(self) -> None:
        """Remove every per-group outline param this extension set.

        Leaves nothing behind for the renderer once no link is selected: a non-zero priority anywhere keeps the
        selection rays peeling for every later selection, and dropping the width overrides together with the
        priorities keeps the outline pass on its single-width path while the groups are being emptied.
        """
        for group_id in (self._solid_group_id, self._subtree_group_id):
            if group_id is None:
                continue
            self._usd_context.set_selection_group_priority(group_id, 0.0)
            self._usd_context.set_selection_group_union_flag(group_id, False)
            self._settings.destroy_item(f"{SETTING_OUTLINE_WIDTHS}/{group_id}")
        self._usd_context.set_selection_group_priority(DEFAULT_SELECTION_GROUP, 0.0)

    def _apply_pass_overrides(self) -> None:
        """Adjust the global outline pass while a link is selected.

        Hides the default selection outline (group 255): it draws per-prim
        outlines on every selected prim regardless of custom group
        membership and always renders on top, washing out the link groups.
        Sets ``interiorFlags`` to 1 so only group silhouettes are drawn,
        and raises the global outline width (no per-group width exists;
        set the width setting to 0 to disable that part). All previous
        values are restored once the selection no longer contains a link.
        """
        if self._per_group and self._solid_group_id is not None:
            self._apply_per_group_params()
        if self._saved_interior_flags is None:
            self._saved_interior_flags = int(self._settings.get(SETTING_INTERIOR_FLAGS) or 0)
            self._settings.set(SETTING_INTERIOR_FLAGS, 1)
        if not self._per_group:
            link_width = int(self._settings.get(SETTING_WIDTH) or 0)
            if self._saved_width is None and link_width > 0:
                self._saved_width = int(self._settings.get(SETTING_OUTLINE_WIDTH) or 2)
                self._settings.set(SETTING_OUTLINE_WIDTH, link_width)
        if self._saved_selection_color is not None:
            return
        saved = FALLBACK_SELECTION_COLOR
        colors = self._settings.get(SETTING_OUTLINE_COLOR)
        if colors and len(colors) >= 4:
            stored = tuple(colors[-4:])
            if stored != INVISIBLE_COLOR:
                saved = stored
        self._saved_selection_color = saved
        if self._per_group:
            # Restyle (not hide) the default selection look: it doubles as
            # the union band, so co-selected non-link prims and the
            # whole-structure line share the light color while a link is
            # selected. Its band width/priority are kept fresh by
            # _apply_per_group_params.
            self._usd_context.set_selection_group_outline_color(DEFAULT_SELECTION_GROUP, SUBTREE_COLOR)
            return
        self._usd_context.set_selection_group_outline_color(DEFAULT_SELECTION_GROUP, INVISIBLE_COLOR)
        if self._default_look_group_id is not None:
            self._usd_context.set_selection_group_outline_color(self._default_look_group_id, INVISIBLE_COLOR)

    def _restore_pass_overrides(self) -> None:
        """Restore the global outline pass state if it was adjusted."""
        if self._saved_interior_flags is not None:
            self._settings.set(SETTING_INTERIOR_FLAGS, self._saved_interior_flags)
            self._saved_interior_flags = None
        if self._saved_width is not None:
            self._settings.set(SETTING_OUTLINE_WIDTH, self._saved_width)
            self._saved_width = None
        if self._saved_selection_color is None:
            return
        self._usd_context.set_selection_group_outline_color(DEFAULT_SELECTION_GROUP, self._saved_selection_color)
        if self._per_group:
            self._clear_per_group_params()
        if self._default_look_group_id is not None:
            self._usd_context.set_selection_group_outline_color(
                self._default_look_group_id, self._saved_selection_color
            )
        self._saved_selection_color = None

    def _is_active(self) -> bool:
        """Whether link selections get the link outline.

        Returns:
            True when the ``enabled`` setting is on and the timeline is stopped (edit mode).
        """
        return bool(self._settings.get(SETTING_ENABLED)) and self._timeline.is_stopped()

    def _on_enabled_changed(self, *args: Any) -> None:
        """Re-evaluate the current selection when the enabled setting changes.

        Args:
            *args: Settings change event payload (unused).
        """
        if self._usd_context is not None:
            self._on_selection_changed()

    def _on_timeline_event(self, event: Any) -> None:
        """Re-evaluate the current selection when the timeline plays, pauses or stops.

        Args:
            event: Timeline event payload (unused).
        """
        if self._usd_context is not None:
            self._on_selection_changed()

    def _on_selection_changed(self, event: Any = None) -> None:
        """Recompute outline group membership for the current selection.

        Args:
            event: Event payload (unused).
        """
        stage = self._usd_context.get_stage() if self._usd_context else None
        if stage is None:
            self._assigned = {}
            self._parked = set()
            self._saved_width = None
            self._saved_selection_color = None
            self._saved_interior_flags = None
            return

        selected_paths = self._usd_context.get_selection().get_selected_prim_paths()

        desired: dict[str, int] = {}
        has_link_selection = False
        if self._is_active():
            for path in selected_paths:
                own, nested = collect_link_outline_paths(stage, path)
                if not own and not nested:
                    continue
                has_link_selection = True
                self._ensure_groups()
                for p in nested:
                    desired.setdefault(p, self._subtree_group_id)
                for p in own:
                    # A selected child link keeps its own meshes solid even
                    # when a selected ancestor link claims them as nested.
                    desired[p] = self._solid_group_id

        if has_link_selection:
            self._apply_pass_overrides()
        else:
            self._restore_pass_overrides()

        self._apply_groups(desired, selected_paths)

    def _apply_groups(self, desired: dict[str, int], selected_paths: list[str]) -> None:
        """Apply the group membership diff for the current selection.

        Clearing a group assignment (group 0) only takes visual effect when
        the prim's selection state changes, while group-to-group transfers
        apply immediately. Prims leaving the link outline are therefore
        cleared directly when they also left the selection (same event, the
        clear lands with the refresh), and parked in the default-look group
        while they remain selected; parked prims are cleared as soon as a
        later selection change drops them.

        Args:
            desired: Target mapping of prim path to selection group id.
            selected_paths: Currently selected prim paths.
        """
        if self._per_group:
            # With protected custom groups, clearing takes effect
            # immediately (still-selected prims revert to the regular
            # look), so a plain diff is all that is needed.
            for path in set(self._assigned) - set(desired):
                self._usd_context.set_selection_group(0, path)
            for path, group_id in desired.items():
                if self._assigned.get(path) != group_id:
                    self._usd_context.set_selection_group(group_id, path)
            self._assigned = desired
            return

        selected_roots = [Sdf.Path(p) for p in selected_paths]

        def _is_selected(path: str) -> bool:
            p = Sdf.Path(path)
            return any(p.HasPrefix(root) for root in selected_roots)

        for path in set(self._assigned) - set(desired):
            if _is_selected(path):
                self._usd_context.set_selection_group(self._default_look_group_id, path)
                self._parked.add(path)
            else:
                self._usd_context.set_selection_group(0, path)

        for path, group_id in desired.items():
            if self._assigned.get(path) != group_id:
                self._usd_context.set_selection_group(group_id, path)
            self._parked.discard(path)

        for path in list(self._parked):
            if path in desired:
                continue
            if not _is_selected(path):
                self._usd_context.set_selection_group(0, path)
                self._parked.discard(path)

        self._assigned = desired
