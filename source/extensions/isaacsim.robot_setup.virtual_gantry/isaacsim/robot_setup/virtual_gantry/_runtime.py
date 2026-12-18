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

"""Runtime manager: discover IsaacVirtualGantry prims and drive one rope each."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import Any

import carb

from .virtual_gantry import (
    _ATTR_BODY_OFFSET,
    _ATTR_DAMPING,
    _ATTR_EMA_ALPHA,
    _ATTR_ENABLED,
    _ATTR_MIN_ROPE_LENGTH,
    _ATTR_ROPE_LENGTH,
    _ATTR_STIFFNESS,
    _ATTR_VISUALIZE,
    _REL_ATTACH_BODY,
    GANTRY_PRIM_TYPE,
    VirtualGantry,
    _first_target,
    _get_attr,
    anchor_from_prim,
    articulation_path_from_prim,
    config_from_prim,
    write_status_to_prim,
)

# The manager owned by the running backend extension, or None when it is not
# started. Kept here (rather than in extension.py) so it stays importable
# without Kit, and exposed so the companion
# ``isaacsim.robot_setup.virtual_gantry.ui`` extension can drive the live
# ropes from its hotkeys without the backend depending on any UI module.
_ACTIVE_MANAGER: VirtualGantryManager | None = None


def get_manager() -> VirtualGantryManager | None:
    """Return the live gantry manager, or None if the extension isn't running.

        Resolve this lazily at call time rather than caching it: the UI
        extension can start before the backend, in which case an early lookup
        would latch None forever.

    Returns:
        The value, or ``None`` when unavailable.
    """
    return _ACTIVE_MANAGER


def _set_active_manager(manager: VirtualGantryManager | None) -> None:
    """Publish (or clear) the manager. Called by the backend extension only.

    Args:
        manager: The manager to publish, or ``None`` to clear it.
    """
    global _ACTIVE_MANAGER
    _ACTIVE_MANAGER = manager


def _is_traversable(prim: Any) -> bool:
    """Return whether ``Usd.Stage.Traverse`` would visit ``prim`` (default predicate).

    Args:
        prim: The prim to check.

    Returns:
        True if the prim is valid, active, loaded, defined and not abstract.
    """
    return prim.IsValid() and prim.IsActive() and prim.IsLoaded() and prim.IsDefined() and not prim.IsAbstract()


@dataclass(frozen=True)
class _Descriptor:
    """USD-only discovery result; never owns a physics view.

    Args:
        prim: Discovered gantry prim whose attributes are read when needed.
    """

    prim: Any


class VirtualGantryManager:
    """Discover while inactive and drive a fixed cohort during physics playback.

    ``prepare`` captures enabled, wired descriptors and disconnects USD notices.
    ``start`` constructs their physics objects once the simulation is ready.
    Runtime steps can only remove members of that cohort, never admit or retry
    candidates. Stop/pause reconcile edits missed while the listener was detached.
    """

    def __init__(self) -> None:
        self._gantries: dict[str, tuple[VirtualGantry, Any]] = {}
        self._last_rope: dict[str, float] = {}
        self._bindings: dict[str, tuple[str | None, Any]] = {}
        self._stage: Any = None
        self._listener: Any = None
        self._candidates: set[str] = set()
        self._descriptors: dict[str, _Descriptor] = {}
        self._prepared: dict[str, _Descriptor] = {}
        self._dirty_paths: set[Any] | None = None
        self._active = False

    def reset(self, clear_overlay: bool = True) -> None:
        """Release runtime objects and discovery state without starting discovery.

        Args:
            clear_overlay: False during stage close or extension shutdown.
        """
        self._unwatch()
        for path in list(self._gantries):
            self._remove(path, clear_overlay)
        self._stage = None
        self._candidates.clear()
        self._descriptors.clear()
        self._prepared.clear()
        self._dirty_paths = None
        self._active = False

    def discover(self, stage: Any) -> None:
        """Enter an inactive boundary and reconcile missed playback edits.

        Args:
            stage: Current USD stage, or None.

        Raises:
            RuntimeError: If physics is active.
        """
        if self._active:
            raise RuntimeError("Discovery requires inactive physics")
        if stage is None:
            self.reset()
            return
        if stage != self._stage:
            self.reset()
            self._stage = stage
        self._watch(stage)
        # Active playback intentionally had no listener. Reconcile once here.
        self._dirty_paths = None
        self._sync(stage)

    def prepare(self, stage: Any) -> bool:
        """Capture the next cohort before physics starts and suspend discovery.

        Args:
            stage: Current USD stage, or None.

        Returns:
            Whether there are enabled, wired candidates.
        """
        if self._active:
            return bool(self._prepared)
        if stage is None:
            self.reset(clear_overlay=False)
            return False
        if stage != self._stage:
            # An unexpected stage at Play has no safely discovered cohort.
            # Stay dormant until an inactive stage boundary reconciles it.
            self.reset(clear_overlay=False)
            self._stage = stage
        self._prepared = {
            path: descriptor
            for path, descriptor in self._descriptors.items()
            if bool(_get_attr(descriptor.prim, _ATTR_ENABLED, True)) and self._is_wired(stage, descriptor.prim)
        }
        self._unwatch()
        self._active = True
        for path in list(self._gantries):
            if path not in self._prepared or self._bindings[path] != self._read_binding(
                stage, self._prepared[path].prim
            ):
                self._remove(path)
        return bool(self._prepared)

    def start(self) -> bool:
        """Build the captured cohort once, after physics setup.

        Returns:
            Whether any runtime ropes remain.
        """
        prepared, self._prepared = self._prepared, {}
        for path, descriptor in prepared.items():
            if path in self._gantries:
                continue
            prim = descriptor.prim
            if not _is_traversable(prim) or not _get_attr(prim, _ATTR_ENABLED, True):
                continue
            try:
                articulation = self._make_articulation(self._stage, prim)
                if articulation is None:
                    continue
                gantry = VirtualGantry(
                    articulation,
                    replace(config_from_prim(prim), enabled=False),
                    anchor_provider=self._make_anchor_provider(prim),
                )
                gantry.enable()
                if not gantry.is_enabled():
                    continue
                self._reanchor(gantry, prim)
                self._gantries[path] = (gantry, prim)
                self._bindings[path] = self._read_binding(self._stage, prim)
                carb.log_info(f"[virtual-gantry] Managing {path}")
            except Exception as exc:  # noqa: BLE001 — isolate malformed gantries.
                carb.log_warn(f"[virtual-gantry] Failed to build {path}: {exc!r}")
        return bool(self._gantries)

    def suspend(self, stage: Any, *, stopped: bool = False) -> None:
        """Resume inactive discovery, preserving surviving ropes across pause.

        Args:
            stage: Current USD stage.
            stopped: Whether physics views have been invalidated by Stop.
        """
        self._active = False
        self._prepared.clear()
        if stopped:
            for path in list(self._gantries):
                self._remove(path)
        self.discover(stage)

    def _remove(self, path: str, clear_drawing: bool = True) -> None:
        """Disable and release a managed rope and its cached runtime state.

        Args:
            path: Path of a currently managed gantry prim.
            clear_drawing: Whether to clear owned drawing and write Disabled status
                when the prim is valid. Pass False during stage or extension teardown.
        """
        gantry, prim = self._gantries.pop(path)
        self._last_rope.pop(path, None)
        self._bindings.pop(path, None)
        try:
            gantry.disable(clear_drawing=clear_drawing)
            if clear_drawing and prim.IsValid():
                write_status_to_prim(prim, "Disabled")
        except Exception:  # noqa: BLE001 — teardown is best effort.
            pass

    def step(self, dt: float) -> bool:
        """Advance only the admitted cohort; return whether any ropes remain.

        Args:
            dt: Physics timestep in seconds.

        Returns:
            Whether the caller should retain its physics callback.
        """
        for path, (gantry, prim) in list(self._gantries.items()):
            if (
                not _is_traversable(prim)
                or prim.GetTypeName() != GANTRY_PRIM_TYPE
                or not bool(_get_attr(prim, _ATTR_ENABLED, True))
                or not gantry.is_enabled()
            ):
                self._remove(path)
                continue
            rope = float(_get_attr(prim, _ATTR_ROPE_LENGTH, -1.0))
            if rope != self._last_rope.get(path):
                self._last_rope[path] = rope
                gantry.set_configured_rope_length(rope)
            gantry.update_tunables(
                kp=_get_attr(prim, _ATTR_STIFFNESS, None),
                kd=_get_attr(prim, _ATTR_DAMPING, None),
                ema_alpha=_get_attr(prim, _ATTR_EMA_ALPHA, None),
                min_rope_length=_get_attr(prim, _ATTR_MIN_ROPE_LENGTH, None),
                body_offset=_get_attr(prim, _ATTR_BODY_OFFSET, None),
                visualize=_get_attr(prim, _ATTR_VISUALIZE, None),
            )
            try:
                cmd = gantry.step(float(dt))
                if not gantry.is_enabled():
                    self._remove(path)
                    continue
                write_status_to_prim(prim, "Taut" if cmd.applied else "Slack")
            except Exception as exc:  # noqa: BLE001 — no recurring failed-rope retries.
                carb.log_warn(f"[virtual-gantry] Step failed for {path}: {exc!r}")
                self._remove(path)
        return bool(self._gantries)

    def toggle_all(self) -> None:
        """Toggle discovered prims while inactive, admitted ropes during playback.

        Enabling a removed or newly created gantry takes effect at the next
        inactive/start boundary. UI actions never construct physics objects.
        """
        prims = (
            [prim for _gantry, prim in self._gantries.values()]
            if self._active
            else [descriptor.prim for descriptor in self._descriptors.values()]
        )
        for prim in prims:
            if prim.IsValid():
                attr = prim.GetAttribute(_ATTR_ENABLED)
                if attr and attr.IsValid():
                    attr.Set(not bool(attr.Get()))

    def adjust_rope_length_all(self, delta: float) -> None:
        """Adjust admitted ropes without changing the authored length.

        Args:
            delta: Signed length change in meters.
        """
        for gantry, _prim in self._gantries.values():
            gantry.adjust_rope_length(float(delta))

    @staticmethod
    def _reanchor(gantry: VirtualGantry, prim: Any) -> None:
        """Move the anchor prim above the attach body's current x/y (keep its z).

                Mirrors the deploy gantry: every enable re-anchors over the body where it
                is now, so a disable -> fall -> enable catches the robot in place instead
                of yanking it back to the prim's original spot.

                ``attach_world_position`` is in world space while the translate op is in
                the prim's parent space, so the target is converted through the parent's
                inverse (as :func:`~.create._set_anchor_world` does). Without that, a
                gantry parented under anything with a non-identity transform re-anchors
                to the wrong world spot on every enable.

        Args:
            gantry: The live gantry being re-anchored.
            prim: The gantry prim to read from.
        """
        pos = gantry.attach_world_position()
        if pos is None:
            return
        from pxr import Gf, Usd, UsdGeom

        xform = UsdGeom.Xformable(prim)
        op = next(
            (o for o in xform.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate),
            None,
        )
        if op is None:
            op = xform.AddTranslateOp()
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        # Keep the anchor's current world height; only track the body in x/y.
        cur_world = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
        target_world = Gf.Vec3d(float(pos[0]), float(pos[1]), float(cur_world[2]))
        parent = prim.GetParent()
        if parent is not None and parent.IsValid():
            target_world = cache.GetLocalToWorldTransform(parent).GetInverse().Transform(target_world)
        op.Set(Gf.Vec3d(target_world))

    def _watch(self, stage: Any) -> None:
        """Listen only while inactive, keeping the descriptor cache intact.

        Args:
            stage: USD stage whose structural changes are observed.

        Raises:
            RuntimeError: If physics is active.
        """
        from pxr import Tf, Usd

        if self._active:
            raise RuntimeError("Cannot watch USD during active physics")
        if self._listener is None:
            self._stage = stage
            self._listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_objects_changed, stage)

    def _unwatch(self) -> None:
        """Revoke discovery without clearing cached USD descriptors."""
        if self._listener is not None:
            self._listener.Revoke()
            self._listener = None

    def _on_objects_changed(self, notice: Any, _sender: Any) -> None:
        """Reconcile structural edits while physics is inactive.

        Args:
            notice: USD objects-changed notice containing resynced paths.
            _sender: Unused stage that emitted the notice.
        """
        if self._active or self._stage is None:
            return
        changed = {path for path in notice.GetResyncedPaths() if not path.IsPropertyPath()}
        if not changed:
            return
        if self._dirty_paths is not None:
            self._dirty_paths.update(changed)
        # Reconcile synchronously while physics is inactive. Play only filters
        # known prim descriptors and cannot perform delayed discovery work.
        self._sync(self._stage)

    def _refresh_candidates(self, stage: Any) -> None:
        """Bring the gantry candidate set up to date with the recorded stage changes.

        A full traversal happens only on the first sync (or a root resync, such as
        a sublayer edit); otherwise only the resynced subtrees are re-scanned.

        Args:
            stage: The USD stage to operate on.
        """
        from pxr import Sdf, Usd

        dirty = self._dirty_paths
        self._dirty_paths = set()
        if dirty is None or Sdf.Path.absoluteRootPath in dirty:
            self._candidates = {
                prim.GetPath().pathString for prim in stage.Traverse() if prim.GetTypeName() == GANTRY_PRIM_TYPE
            }
            return
        # Coalesce structural resyncs so nested roots are traversed only once.
        roots: list[Any] = []
        for path in sorted(dirty):
            if not roots or not path.HasPrefix(roots[-1]):
                roots.append(path)
        for root in roots:
            self._candidates = {c for c in self._candidates if not Sdf.Path(c).HasPrefix(root)}
            prim = stage.GetPrimAtPath(root)
            if _is_traversable(prim):
                self._candidates.update(
                    p.GetPath().pathString for p in Usd.PrimRange(prim) if p.GetTypeName() == GANTRY_PRIM_TYPE
                )

    def _sync(self, stage: Any) -> None:
        """Refresh USD-only descriptors at an inactive boundary.

        Args:
            stage: USD stage whose gantry descriptors are refreshed.

        Raises:
            RuntimeError: If physics is active.
        """
        if self._active:
            raise RuntimeError("Cannot discover gantries during active physics")
        self._refresh_candidates(stage)
        self._descriptors = {}
        for path in self._candidates:
            prim = stage.GetPrimAtPath(path)
            self._descriptors[path] = _Descriptor(prim)

    @staticmethod
    def _read_binding(stage: Any, prim: Any) -> tuple[str | None, Any]:
        """Read the articulation and attachment identities for a gantry.

        Args:
            stage: USD stage containing the gantry and its targets.
            prim: Gantry prim whose relationships are read.

        Returns:
            The articulation path and attach-body target, with None for unresolved
            articulation or absent attachment relationships.
        """
        return VirtualGantryManager._resolve_articulation_path(stage, prim), _first_target(prim, _REL_ATTACH_BODY)

    @staticmethod
    def _is_wired(stage: Any, prim: Any) -> bool:
        """Check whether a gantry has valid attachment and articulation targets.

        Args:
            stage: USD stage containing the gantry and its targets.
            prim: Gantry prim to check.

        Returns:
            True when both required targets resolve to valid prims.
        """
        target = _first_target(prim, _REL_ATTACH_BODY)
        attach = stage.GetPrimAtPath(target) if target is not None else None
        return bool(attach and attach.IsValid() and VirtualGantryManager._resolve_articulation_path(stage, prim))

    @staticmethod
    def _make_anchor_provider(prim: Any) -> Callable[[], Any]:
        """Create a callable that reads the gantry anchor position when invoked.

        Args:
            prim: Gantry prim that supplies the world-space anchor position.

        Returns:
            A callable that returns the prim's current world-space anchor position.
        """

        def _provider() -> Any:
            """Read the gantry prim's current world-space anchor position.

            Returns:
                The world-space anchor position, or None when it cannot be resolved.
            """
            return anchor_from_prim(prim)

        return _provider

    @staticmethod
    def _resolve_articulation_path(stage: Any, prim: Any) -> str | None:
        """Resolve the gantry's articulation relationship or attachment ancestor.

        Args:
            stage: USD stage containing the gantry and its targets.
            prim: Gantry prim whose articulation root is resolved.

        Returns:
            A valid articulation prim path, or None when no root can be resolved.
        """
        from pxr import UsdPhysics

        art_path = articulation_path_from_prim(prim)
        if not art_path:
            # Fall back to the first ArticulationRoot ancestor of the attach body.
            target = _first_target(prim, _REL_ATTACH_BODY)
            cur = stage.GetPrimAtPath(target) if target is not None else None
            while cur is not None and cur.IsValid() and cur.GetPath().pathString != "/":
                if cur.HasAPI(UsdPhysics.ArticulationRootAPI):
                    art_path = cur.GetPath().pathString
                    break
                cur = cur.GetParent()
        return art_path if art_path and stage.GetPrimAtPath(art_path).IsValid() else None

    @staticmethod
    def _make_articulation(stage: Any, prim: Any) -> Any:
        """Construct a physics articulation for the gantry's resolved root.

        Args:
            stage: USD stage containing the gantry and its targets.
            prim: Gantry prim whose articulation is constructed.

        Returns:
            The articulation, or None when no valid root can be resolved.
        """
        from isaacsim.core.experimental.prims import Articulation

        art_path = VirtualGantryManager._resolve_articulation_path(stage, prim)
        return Articulation(art_path) if art_path else None
