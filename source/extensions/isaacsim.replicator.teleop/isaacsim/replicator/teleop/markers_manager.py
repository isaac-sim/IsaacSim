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

"""Visual markers manager for teleop ground truth display.

Left, right, and head markers are **children** of the TrackingOrigin
marker under ``/Teleop/Markers/TrackingOrigin/``, mirroring the CloudXR
play-space model.  Moving the origin in the viewport (or via locomotion
carry) automatically moves all child markers via USD transform
inheritance.

Live VR updates write finalized **world-space** poses to the children so
their display matches Kit XR and robot targets. With a custom scene anchor,
the origin marker is a live visualization proxy for the canonical resolved
anchor. With the built-in origin, locomotion and manual viewport edits remain
authoritative.

In debug mode, markers are the authoritative pose source —
``get_marker_world_pose`` returns composed world poses via
``XformPrim.get_world_poses()``.

Marker prims are authored into an **anonymous USD session sublayer**
so they never pollute the user's stage, are not saved with the scene,
and are removed cleanly when the layer is dropped.  **All** writes
(creation, xformOp reset, scale, per-frame pose) go through a
``Usd.EditContext`` targeting this layer to prevent stale overrides
from leaking into the root layer.
"""

from collections.abc import Generator
from contextlib import contextmanager
from typing import Literal

import carb
import carb.eventdispatcher
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.usd
from isaacsim.core.experimental.prims import XformPrim
from pxr import Gf, Sdf, Usd, UsdGeom

from ._backend import SUPPORTED_BACKENDS as _SUPPORTED_BACKENDS
from ._backend import get_teleop_backend, set_teleop_backend, teleop_backend_ctx
from ._controller_mesh import (
    _read_controller_model_transform,
    _resolve_controller_model_path,
)
from ._xform_utils import WorldPosePrimCache, read_world_pose_arrays


class MarkersManager:
    """Manages visual frame markers for VR pose ground truth visualization.

    The origin marker lives at ``/Teleop/Markers/TrackingOrigin`` and
    left, right, head markers are its USD children.  Moving the origin
    automatically moves all children via USD transform inheritance.

    Live updates write finalized world poses to the child markers. The
    origin remains the built-in writable locomotion frame, or becomes a
    visualization proxy while a custom scene anchor is active. Markers are
    authored in an anonymous session sublayer, never saved, and removing the
    layer instantly removes all teleop prims.
    """

    MARKERS_SCOPE = "/Teleop/Markers"
    ORIGIN_PATH = f"{MARKERS_SCOPE}/TrackingOrigin"
    MARKER_PATHS: dict[str, str] = {
        "origin": ORIGIN_PATH,
        "left": f"{ORIGIN_PATH}/Left",
        "right": f"{ORIGIN_PATH}/Right",
        "head": f"{ORIGIN_PATH}/Head",
    }
    DEFAULT_MARKER_POSES: dict[str, tuple[tuple[float, float, float], tuple[float, float, float, float]]] = {
        "origin": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        "left": ((0.0, 0.3, 1.0), (0.0, 0.0, 0.0, 1.0)),
        "right": ((0.0, -0.3, 1.0), (0.0, 0.0, 0.0, 1.0)),
        "head": ((0.0, 0.0, 1.5), (0.0, 0.0, 0.0, 1.0)),
    }

    DEFAULT_FRAME_SCALE = 0.05
    FRAME_CHILD_NAME = "FramePrim"
    CONTROLLER_CHILD_NAME = "ControllerMesh"

    SUPPORTED_BACKENDS: tuple[str, ...] = _SUPPORTED_BACKENDS

    def __init__(self, *, namespace: str = "/Teleop") -> None:
        self.MARKERS_SCOPE = f"{namespace}/Markers"
        self.ORIGIN_PATH = f"{self.MARKERS_SCOPE}/TrackingOrigin"
        self.MARKER_PATHS = {name: f"{self.ORIGIN_PATH}/{name.capitalize()}" for name in ("left", "right", "head")}
        self.MARKER_PATHS["origin"] = self.ORIGIN_PATH
        self._namespace = namespace
        self._layer_stage = None
        self._frame_scale: float = self.DEFAULT_FRAME_SCALE
        self._frames_visible = True
        self._controller_meshes_visible = True
        self._failed_controller_models: set[str] = set()
        self._controller_selection_sub = None
        self._markers: dict[str, XformPrim] = {}
        self._world_pose_caches: dict[str, WorldPosePrimCache] = {}
        self._layer: Sdf.Layer | None = None

        # Pre-allocated buffers for set_local_poses (avoid per-frame allocs)
        self._trans_buf: list[list[float]] = [[0.0, 0.0, 0.0]]
        self._orient_buf: list[list[float]] = [[1.0, 0.0, 0.0, 0.0]]

    # ------------------------------------------------------------------
    # Anonymous session sublayer
    # ------------------------------------------------------------------

    def _ensure_layer(self, stage: Usd.Stage) -> Sdf.Layer:
        """Return the anonymous teleop layer, creating it if needed.

        User-authored prims remain untouched. The layer belongs to this manager
        and is detached from its original stage during cleanup.

        Args:
            stage: Value for stage.

        Returns:
            The requested value.
        """
        if self._layer is not None:
            return self._layer

        self._layer_stage = stage
        self._layer = Sdf.Layer.CreateAnonymous("anon_teleop_markers")
        session = stage.GetSessionLayer()
        session.subLayerPaths.append(self._layer.identifier)
        print(f"[Teleop][Markers] Created anonymous marker layer: {self._layer.identifier}")
        return self._layer

    def _remove_layer(self) -> None:
        """Remove the anonymous layer from the session, deleting all teleop prims.

        Only this manager's anonymous layer is removed; authored root-layer
        content and other scripted sessions are preserved.
        """
        if self._layer is None:
            return

        stage = self._layer_stage
        if stage:
            session = stage.GetSessionLayer()
            ident = self._layer.identifier
            if ident in session.subLayerPaths:
                session.subLayerPaths.remove(ident)

        self._layer = None
        self._layer_stage = None

    @contextmanager
    def _edit_ctx(self) -> Generator[Usd.Stage | None, None, None]:
        """Context manager that directs all USD writes to the anonymous layer.

        Yields:
            Stage for convenience, or None if no marker layer exists yet.
        """
        stage = omni.usd.get_context().get_stage()
        if stage and self._layer is not None:
            with Usd.EditContext(stage, self._layer):
                yield stage
        else:
            yield None

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

    @property
    def has_active_markers(self) -> bool:
        """True if any tracking marker (left, right, or head) is active.

        Returns:
            The requested value.
        """
        return bool(self._markers)

    @property
    def layer(self) -> Sdf.Layer | None:
        """The anonymous session sublayer used for all teleop prim writes, or ``None``.

        Returns:
            The requested value.
        """
        return self._layer

    @property
    def frame_scale(self) -> float:
        """Current uniform scale factor for frame markers.

        Returns:
            The requested value.
        """
        return self._frame_scale

    @property
    def frames_visible(self) -> bool:
        """Return whether axis geometry is visible on existing and new markers."""
        return self._frames_visible

    def set_frames_visible(self, visible: bool) -> None:
        """Set axis visibility while preserving target transforms and tracking.

        Args:
            visible: Whether marker axis geometry should be visible.
        """
        self._frames_visible = bool(visible)
        with self._edit_ctx() as stage:
            if stage is not None:
                for name in self._markers:
                    self._apply_frame_visibility(stage, name)

    def _apply_frame_visibility(self, stage: Usd.Stage, name: str) -> None:
        """Apply visibility only to a marker's axis geometry."""
        path = f"{self.MARKER_PATHS[name]}/{self.FRAME_CHILD_NAME}"
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(
                UsdGeom.Tokens.inherited if self._frames_visible else UsdGeom.Tokens.invisible
            )

    @property
    def controller_meshes_visible(self) -> bool:
        """Return the requested visibility of the optional hand-controller meshes.

        Returns:
            Whether available controller meshes should be shown.

        Example:

        .. code-block:: python

            >>> markers_manager.controller_meshes_visible
            True
        """
        return self._controller_meshes_visible

    def get_controller_mesh_availability(self) -> tuple[bool, str]:
        """Check whether both generic controller assets are installed locally.

        This does not enable XR or create targets. A saved visibility preference
        remains valid when assets are unavailable.

        Returns:
            Availability and an explanation when either asset is unavailable.

        Example:

        .. code-block:: python

            >>> markers_manager.get_controller_mesh_availability()  # doctest: +NO_CHECK
            (True, '')
        """
        for side in ("left", "right"):
            path = _resolve_controller_model_path(side)
            if path is None:
                return (
                    False,
                    "Controller models are unavailable in this Kit installation. Target axes remain available.",
                )
            if path in self._failed_controller_models:
                return False, "Controller model alignment is unavailable. Target axes remain available."
        return True, ""

    def set_controller_meshes_visible(self, visible: bool) -> None:
        """Show or hide hand-controller meshes without changing targets or input.

        Meshes reference installed Kit assets in the anonymous marker layer.
        They keep their physical size independently of the axis scale. The
        preference also applies to targets created later, and axes continue
        working when the optional assets are unavailable.

        Args:
            visible: Whether available controller meshes should be shown.

        Example:

        .. code-block:: python

            >>> markers_manager.set_controller_meshes_visible(True)
            >>> markers_manager.controller_meshes_visible
            True
        """
        self._controller_meshes_visible = bool(visible)
        if not visible:
            self._controller_selection_sub = None
        with self._edit_ctx() as stage:
            if stage is None:
                return
            for side in ("left", "right"):
                if side not in self._markers:
                    continue
                if visible:
                    self._ensure_controller_mesh(stage, side)
                else:
                    path = f"{self.MARKER_PATHS[side]}/{self.CONTROLLER_CHILD_NAME}"
                    prim = stage.GetPrimAtPath(path)
                    if prim:
                        UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    def _ensure_controller_mesh(self, stage: Usd.Stage, side: str) -> None:
        """Reference a controller inside an aim-aligned wrapper in the current edit context.

        Args:
            stage: Stage with the anonymous marker layer as the edit target.
            side: Hand identifier, ``left`` or ``right``.
        """
        if side not in ("left", "right") or not self._controller_meshes_visible:
            return
        path = f"{self.MARKER_PATHS[side]}/{self.CONTROLLER_CHILD_NAME}"
        prim = stage.GetPrimAtPath(path)
        if not prim:
            model_path = _resolve_controller_model_path(side)
            if model_path is None or model_path in self._failed_controller_models:
                return
            try:
                transform = Gf.Matrix4d(_read_controller_model_transform(model_path))
                transform *= Gf.Matrix4d().SetScale(1.0 / UsdGeom.GetStageMetersPerUnit(stage))
                wrapper = UsdGeom.Xform.Define(stage, path)
                wrapper.MakeMatrixXform().Set(transform)
                asset = UsdGeom.Xform.Define(stage, f"{path}/Asset").GetPrim()
                if not asset.GetReferences().AddReference(model_path):
                    raise ValueError(f"Cannot reference controller model '{model_path}'")
                prim = wrapper.GetPrim()
            except (ValueError, RuntimeError) as exc:
                self._failed_controller_models.add(model_path)
                stage.RemovePrim(path)
                carb.log_warn(f"[Teleop][Markers] Controller mesh unavailable: {exc}")
                return
        UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
        if self._controller_selection_sub is None:
            context = omni.usd.get_context()
            self._controller_selection_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=context.stage_event_name(omni.usd.StageEventType.SELECTION_CHANGED),
                on_event=self._on_controller_selection_changed,
                observer_name="MarkersManager._on_controller_selection_changed",
            )

    def _on_controller_selection_changed(self, _event: object) -> None:
        """Redirect selection of controller geometry to its editable hand target.

        Args:
            _event: USD selection-change event.
        """
        selection = omni.usd.get_context().get_selection()
        selected = selection.get_selected_prim_paths()
        targets = []
        for path in selected:
            target = path
            for side in ("left", "right"):
                mesh_path = f"{self.MARKER_PATHS[side]}/{self.CONTROLLER_CHILD_NAME}"
                if side in self._markers and (path == mesh_path or path.startswith(f"{mesh_path}/")):
                    target = self.MARKER_PATHS[side]
                    break
            if target not in targets:
                targets.append(target)
        if targets != selected:
            selection.set_selected_prim_paths(targets, True)

    @property
    def backend(self) -> str:
        """Active XformPrim write backend (``"usd"``, ``"usdrt"``, or ``"fabric"``).

        Returns:
            The requested value.
        """
        return get_teleop_backend()

    def set_backend(self, backend: Literal["usd", "usdrt", "fabric"]) -> None:
        """Set the global teleop write backend.

        ``"usdrt"`` and ``"fabric"`` require Fabric Scene Delegate (FSD).
        If FSD is not enabled the request is ignored and a warning is printed.

        Args:
            backend: One of ``"usd"``, ``"usdrt"``, ``"fabric"``.
        """
        set_teleop_backend(backend)

    @classmethod
    def get_default_marker_pose(cls, name: str) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        """Return the default pose for a marker.

        Args:
            name: Value for name.

        Returns:
            The requested value.
        """
        return cls.DEFAULT_MARKER_POSES.get(name, cls.DEFAULT_MARKER_POSES["origin"])

    def get_marker_world_pose(
        self, name: str
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float]] | None:
        """Return the world-space (position, orientation) of a marker.

        Reads through the same backend used for writes so that poses
        written via usdrt/fabric are visible immediately.

        Args:
            name: Marker identifier (e.g. ``"left"``, ``"right"``).

        Returns:
            The requested value.
        """
        xform = self._markers.get(name)
        if xform is None:
            return None
        cache = self._world_pose_caches.get(name)
        if cache is None:
            cache = WorldPosePrimCache(self.MARKER_PATHS.get(name, ""))
            self._world_pose_caches[name] = cache
        pos_arr, quat_arr = read_world_pose_arrays(cache)
        pos = pos_arr.reshape(-1, 3)[0]
        quat = quat_arr.reshape(-1, 4)[0]  # [w, x, y, z]; callers expect xyzw
        return (
            (float(pos[0]), float(pos[1]), float(pos[2])),
            (float(quat[1]), float(quat[2]), float(quat[3]), float(quat[0])),
        )

    def clear_cached_state(self) -> None:
        """Invalidates all cached XformPrim handles and removes the layer.

        Must be called when the USD stage is about to close so that stale
        prim references are not kept.
        """
        self._markers.clear()
        self._world_pose_caches.clear()
        self._controller_selection_sub = None
        self._remove_layer()

    # ------------------------------------------------------------------
    # Scale
    # ------------------------------------------------------------------

    def set_frame_scale(self, scale: float) -> None:
        """Set the frame visual scale and applies it to all existing markers.

        Scale is applied to each marker's ``FramePrim`` child, not to the
        marker Xform itself, so that child marker translations are not
        affected by the parent's scale.

        Args:
            scale: Uniform scale factor (e.g. 0.05).
        """
        self._frame_scale = max(0.001, scale)
        s = self._frame_scale
        with self._edit_ctx() as stage:
            if stage is None:
                return
            for name, xform in self._markers.items():
                path = self.MARKER_PATHS.get(name)
                if not path:
                    continue
                child_path = f"{path}/{self.FRAME_CHILD_NAME}"
                if stage.GetPrimAtPath(child_path).IsValid():
                    frame_xform = XformPrim(child_path, reset_xform_op_properties=True)
                    frame_xform.set_local_scales([[s, s, s]])

    # ------------------------------------------------------------------
    # Tracking-space helpers
    # ------------------------------------------------------------------

    def move_tracking_space_to(self, source_prim_path: str) -> bool:
        """Copies the world transform of the given prim to the tracking-space marker.

        This repositions the VR workspace so that the VR zero maps to the
        source prim's location in the scene.

        Args:
            source_prim_path: USD prim path whose world pose is copied.

        Returns:
            The requested value.
        """
        origin = self._markers.get("origin")
        if not origin:
            print("[Teleop][Markers] Tracking Space marker not active - create markers first.")
            return False

        stage = stage_utils.get_current_stage()
        if not stage:
            return False

        source = stage.GetPrimAtPath(source_prim_path)
        if not source or not source.IsValid():
            print(f"[Teleop][Markers] Source prim not found at '{source_prim_path}'.")
            return False

        positions, orientations = read_world_pose_arrays(source_prim_path)
        with self._edit_ctx() as stage:
            if stage is None:
                return False
            origin.set_world_poses(positions, orientations)
        print(f"[Teleop][Markers] Tracking Space marker moved to '{source_prim_path}'.")
        return True

    def set_origin_world_pose(
        self,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float],
    ) -> bool:
        """Set the built-in tracking origin to an explicit world pose.

        Args:
            position: World position in Isaac Sim coordinates.
            orientation: World quaternion in ``xyzw`` order.

        Returns:
            Whether the origin marker was available and updated.
        """
        origin = self._markers.get("origin")
        if origin is None or not origin.valid:
            return False
        with self._edit_ctx() as stage:
            if stage is None:
                return False
            with teleop_backend_ctx():
                origin.set_world_poses(
                    positions=[[position[0], position[1], position[2]]],
                    orientations=[[orientation[3], orientation[0], orientation[1], orientation[2]]],
                )
        return True

    # ------------------------------------------------------------------
    # Marker lifecycle
    # ------------------------------------------------------------------

    def ensure_marker(self, name: str) -> tuple[bool, str]:
        """Create a frame marker by name in the anonymous session layer.

        Child markers (left, right, head) automatically ensure their
        parent origin marker exists first.

        Args:
            name: Marker identifier (e.g. "left", "right", "origin").

        Returns:
            The requested value.
        """
        if name in self._markers:
            with self._edit_ctx() as stage:
                if stage is not None:
                    self._ensure_controller_mesh(stage, name)
            return True, f"Marker '{name}' already active"

        path = self.MARKER_PATHS.get(name)
        if not path:
            return False, f"Unknown marker name: '{name}'"

        if name != "origin" and "origin" not in self._markers:
            ok, msg = self.ensure_marker("origin")
            if not ok:
                return False, f"Cannot create '{name}': origin marker failed — {msg}"

        stage = stage_utils.get_current_stage()
        if not stage:
            return False, "No USD stage available"

        layer = self._ensure_layer(stage)

        with Usd.EditContext(stage, layer):
            stage_utils.define_prim(path, "Xform")
            child_path = f"{path}/{self.FRAME_CHILD_NAME}"
            self._create_frame_geometry(stage, child_path)

            xform = XformPrim(path, reset_xform_op_properties=True)
            frame_xform = XformPrim(child_path, reset_xform_op_properties=True)
            s = self._frame_scale
            frame_xform.set_local_scales([[s, s, s]])
            self._apply_frame_visibility(stage, name)
            default_position, default_orientation = self.get_default_marker_pose(name)
            xform.set_local_poses(
                translations=[list(default_position)],
                orientations=[[default_orientation[3], *default_orientation[:3]]],
            )
            self._ensure_controller_mesh(stage, name)

        self._markers[name] = xform
        self._world_pose_caches[name] = WorldPosePrimCache(path)
        print(f"[Teleop][Markers] Created '{name}' marker at '{path}' (scale={self._frame_scale}).")
        return True, f"Created '{name}' marker"

    def remove_marker(self, name: str) -> bool:
        """Remove a single marker by name.

        Removing the origin also removes all child markers (left, right,
        head) since they are USD children of the origin prim.

        Args:
            name: Marker identifier (e.g. "left", "right", "origin").

        Returns:
            The requested value.
        """
        path = self.MARKER_PATHS.get(name)
        if not path:
            return False

        self._clear_teleop_selection()

        if self._layer:
            spec = self._layer.GetPrimAtPath(path)
            if spec and spec.nameParent:
                del spec.nameParent.nameChildren[spec.name]
        else:
            stage = stage_utils.get_current_stage()
            if stage and stage.GetPrimAtPath(path).IsValid():
                stage_utils.delete_prim(path)

        self._markers.pop(name, None)
        self._world_pose_caches.pop(name, None)
        if name == "origin":
            for child in ("left", "right", "head"):
                self._markers.pop(child, None)
                self._world_pose_caches.pop(child, None)
        if not any(side in self._markers for side in ("left", "right")):
            self._controller_selection_sub = None
        print(f"[Teleop][Markers] Removed '{name}' marker.")
        return True

    def remove_all_markers(self) -> bool:
        """Remove all markers by dropping the anonymous layer.

        This is faster and cleaner than deleting individual prims -
        removing the layer from the session stack instantly removes all
        teleop prims from the composed stage.

        Returns:
            The requested value.
        """
        self._clear_teleop_selection()
        self._markers.clear()
        self._world_pose_caches.clear()
        self._controller_selection_sub = None
        self._remove_layer()
        print("[Teleop][Markers] Removed all markers (layer dropped).")
        return True

    # ------------------------------------------------------------------
    # Per-frame transform updates
    # ------------------------------------------------------------------

    def update_marker_transform(
        self,
        name: str,
        position: tuple[float, float, float] | None = None,
        orientation: tuple[float, float, float, float] | None = None,
    ) -> None:
        """Update a single marker's local pose.

        For child markers (left, right, head) this is origin-local.

        Args:
            name: Marker identifier.
            position: (x, y, z) local position, or None to skip.
            orientation: (x, y, z, w) local quaternion, or None.
        """
        xform = self._markers.get(name)
        if not xform:
            return

        pos = position if position is not None else (0.0, 0.0, 0.0)
        ori = orientation if orientation is not None else (0.0, 0.0, 0.0, 1.0)

        with self._edit_ctx() as stage:
            if stage is None:
                return
            xform.set_local_poses(
                translations=[list(pos)],
                orientations=[[ori[3], ori[0], ori[1], ori[2]]],
            )

    def update_marker_transforms(
        self,
        left_position: tuple[float, float, float] | None = None,
        left_orientation: tuple[float, float, float, float] | None = None,
        right_position: tuple[float, float, float] | None = None,
        right_orientation: tuple[float, float, float, float] | None = None,
        head_position: tuple[float, float, float] | None = None,
        head_orientation: tuple[float, float, float, float] | None = None,
    ) -> None:
        """Update left/right/head markers in one call (origin-local poses).

        The origin marker is **not** written — only locomotion carry or
        ``move_tracking_space_to`` should change the origin.  USD composes
        the final world transforms through the parent-child hierarchy.

        When a non-USD backend is selected (``"usdrt"`` or ``"fabric"``),
        the ``XformPrim`` writes are dispatched through that backend for
        lower per-frame overhead.

        Args:
            left_position: Value for left position.
            left_orientation: Value for left orientation.
            right_position: Value for right position.
            right_orientation: Value for right orientation.
            head_position: Value for head position.
            head_orientation: Value for head orientation.
        """
        with self._edit_ctx() as stage:
            if stage is None:
                return
            with teleop_backend_ctx():
                self._set_all_poses(
                    left_position, left_orientation, right_position, right_orientation, head_position, head_orientation
                )

    def update_marker_world_transforms(
        self,
        left_position: tuple[float, float, float] | None = None,
        left_orientation: tuple[float, float, float, float] | None = None,
        right_position: tuple[float, float, float] | None = None,
        right_orientation: tuple[float, float, float, float] | None = None,
        head_position: tuple[float, float, float] | None = None,
        head_orientation: tuple[float, float, float, float] | None = None,
    ) -> None:
        """Write live frame markers from finalized world-space poses.

        This keeps marker visualization registered with the same canonical
        anchor transform used by Kit XR and robot controllers, including
        custom-anchor offset, yaw, smoothing, and fixed-height behavior.
        """
        with self._edit_ctx() as stage:
            if stage is None:
                return
            with teleop_backend_ctx():
                for name, position, orientation in (
                    ("left", left_position, left_orientation),
                    ("right", right_position, right_orientation),
                    ("head", head_position, head_orientation),
                ):
                    xform = self._markers.get(name)
                    if xform is None or not xform.valid or position is None:
                        continue
                    resolved_orientation = orientation or (0.0, 0.0, 0.0, 1.0)
                    xform.set_world_poses(
                        positions=[[position[0], position[1], position[2]]],
                        orientations=[
                            [
                                resolved_orientation[3],
                                resolved_orientation[0],
                                resolved_orientation[1],
                                resolved_orientation[2],
                            ]
                        ],
                    )

    def _set_all_poses(
        self,
        left_position: tuple[float, float, float] | None,
        left_orientation: tuple[float, float, float, float] | None,
        right_position: tuple[float, float, float] | None,
        right_orientation: tuple[float, float, float, float] | None,
        head_position: tuple[float, float, float] | None,
        head_orientation: tuple[float, float, float, float] | None,
    ) -> None:
        """Write left/right/head marker poses. Must be called inside ``_edit_ctx``.

        Args:
            left_position: Value for left position.
            left_orientation: Value for left orientation.
            right_position: Value for right position.
            right_orientation: Value for right orientation.
            head_position: Value for head position.
            head_orientation: Value for head orientation.
        """
        self._set_pose("left", left_position, left_orientation)
        self._set_pose("right", right_position, right_orientation)
        self._set_pose("head", head_position, head_orientation)

    def reset_marker_transform(self, name: str) -> None:
        """Reset a single marker to its default pose.

        Args:
            name: Value for name.
        """
        with self._edit_ctx() as stage:
            if stage is None:
                return
            self._set_default_pose(name)

    def reset_marker_transforms(self) -> None:
        """Reset all tracked markers to their default poses."""
        with self._edit_ctx() as stage:
            if stage is None:
                return
            for name in ("left", "right", "head"):
                self._set_default_pose(name)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _clear_teleop_selection(self) -> None:
        """Clear the USD selection if any ``/Teleop`` prim (or descendant) is selected.

        This prevents Kit's Property panel from inspecting prims that are
        about to be removed, which would trigger async ``_delayed_dirty_handler``
        errors on the now-invalid prim references.
        """
        usd_ctx = omni.usd.get_context()
        if not usd_ctx:
            return
        selection = usd_ctx.get_selection()
        if not selection:
            return
        selected = selection.get_selected_prim_paths()
        retained = [p for p in selected if not (p == self._namespace or p.startswith(self._namespace + "/"))]
        if retained != selected:
            selection.set_selected_prim_paths(retained, False)

    def _set_pose(
        self,
        name: str,
        position: tuple[float, float, float] | None,
        orientation: tuple[float, float, float, float] | None,
    ) -> None:
        """Set pose on a marker.  Must be called inside ``_edit_ctx``.

        Args:
            name: Value for name.
            position: Value for position.
            orientation: Value for orientation.
        """
        xform = self._markers.get(name)
        if not xform:
            return
        t = self._trans_buf[0]
        if position is not None:
            t[0], t[1], t[2] = position
        else:
            t[0] = t[1] = t[2] = 0.0
        o = self._orient_buf[0]
        if orientation is not None:
            o[0], o[1], o[2], o[3] = orientation[3], orientation[0], orientation[1], orientation[2]
        else:
            o[0], o[1], o[2], o[3] = 1.0, 0.0, 0.0, 0.0
        xform.set_local_poses(translations=self._trans_buf, orientations=self._orient_buf)

    def _set_default_pose(self, name: str) -> None:
        """Set a marker to its default pose. Must be called inside ``_edit_ctx``.

        Args:
            name: Value for name.
        """
        position, orientation = self.get_default_marker_pose(name)
        self._set_pose(name, position, orientation)

    @staticmethod
    def _create_frame_geometry(stage: Usd.Stage, path: str) -> None:
        """Author RGB axis arrows in the current edit layer without external assets.

        Each axis has unit length in meters before the marker's uniform scale.

        Args:
            stage: Stage with the anonymous marker layer as the edit target.
            path: Frame geometry root beneath the target Xform.
        """
        UsdGeom.Xform.Define(stage, path)
        unit_scale = 1.0 / UsdGeom.GetStageMetersPerUnit(stage)
        for index, axis in enumerate((UsdGeom.Tokens.x, UsdGeom.Tokens.y, UsdGeom.Tokens.z)):
            color = Gf.Vec3f(0.0)
            color[index] = 1.0
            for part, schema, height, radius, center in (
                ("Shaft", UsdGeom.Cylinder, 0.8, 0.025, 0.4),
                ("Tip", UsdGeom.Cone, 0.2, 0.06, 0.9),
            ):
                geometry = schema.Define(stage, f"{path}/{axis.upper()}{part}")
                geometry.CreateAxisAttr(axis)
                geometry.CreateHeightAttr(height * unit_scale)
                geometry.CreateRadiusAttr(radius * unit_scale)
                geometry.CreateDisplayColorAttr([color])
                translation = Gf.Vec3d(0.0)
                translation[index] = center * unit_scale
                geometry.AddTranslateOp().Set(translation)
