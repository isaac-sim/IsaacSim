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

"""Extension-owned interactive teleop state and widget-independent profile application.

Acquiring the service never opens a stage, connects VR, or starts playback.
Views own their subscriptions; the extension owns the service lifetime.
"""

from __future__ import annotations

import copy
from collections.abc import Callable

import carb
import carb.settings
import isaacsim.core.experimental.utils.app as app_utils
import omni.usd

from ._definitions import ARM_IK_NUMERIC_SETTINGS
from .controllers import load_grasp_config
from .controllers.floating_rigid_body import (
    DEFAULT_ORIENTATION_KD,
    DEFAULT_ORIENTATION_KP,
    DEFAULT_POSITION_KD,
    DEFAULT_POSITION_KP,
    FloatingRigidBodyController,
)
from .controllers.grasp import GraspController
from .controllers.locomotion import LocomotionController, LocomotionDriveMode
from .controllers.robot_ik import IK_METHOD_VALUE_MAP, IKSolverType, RobotIKController
from .coordinate_utils import CoordinateSystem
from .markers_manager import MarkersManager
from .stage_assessment import shared_stage_topology
from .teleop_manager import TeleopManager
from .teleop_profiles import TeleopProfile
from .visual_cues_manager import VisualCuesManager
from .xr_anchor_manager import AnchorRotationMode


class InteractiveTeleopRuntime:
    """Shared interactive controllers and profile intent."""

    def __init__(self) -> None:
        self.manager = TeleopManager()
        self.markers = MarkersManager()
        settings = carb.settings.get_settings()
        mesh_setting = "/persistent/exts/isaacsim.replicator.teleop/session/controller_meshes_visible"
        settings.set_default_bool(mesh_setting, True)
        self.markers.set_controller_meshes_visible(settings.get_as_bool(mesh_setting))
        self.visual_cues = VisualCuesManager()
        self.floating = FloatingRigidBodyController()
        self.ik = RobotIKController()
        self.grasp = GraspController()
        self.locomotion = LocomotionController()
        self.manager.set_markers_manager(self.markers)
        self.manager.set_floating_controller(self.floating)
        self.manager.set_ik_controller(self.ik)
        self.manager.set_grasp_controller(self.grasp)
        self.manager.set_locomotion_controller(self.locomotion)
        self._profile = TeleopProfile()
        self.revision = 0
        self.closed = False
        self._listeners: list[Callable[[], None]] = []
        self.configured = {kind: dict.fromkeys(("left", "right"), False) for kind in ("floating", "ik", "grasp")}
        self.locomotion_configured = False
        self.issues: dict[str, str] = {}
        self._stage_cleanup = self.manager.subscribe("stage_cleanup", self._on_stage_cleanup)
        self._grasp_failure = self.manager.subscribe("grasp_failure", self._on_grasp_failure)

    def capture_profile(self) -> TeleopProfile:
        """Return an independent snapshot, including unresolved and disabled settings."""
        profile = copy.deepcopy(self._profile)
        profile.session.controller_meshes_visible = self.markers.controller_meshes_visible
        return profile

    def subscribe(self, callback: Callable[[], None]) -> Callable[[], None]:
        """Observe configuration changes; return an idempotent detach handle."""
        self._listeners.append(callback)

        def detach() -> None:
            if callback in self._listeners:
                self._listeners.remove(callback)

        return detach

    def publish(self) -> None:
        """Notify observers that configuration or stage state changed.

        Only configuration and stage changes advance :attr:`revision`.
        """
        for callback in tuple(self._listeners):
            try:
                callback()
            except Exception as exc:
                carb.log_warn(f"Teleop view refresh failed: {exc}")

    def _publish_configuration_change(self) -> None:
        self.revision += 1
        self.publish()

    def record_section(self, name: str, section: object) -> None:
        """Record a completed editor action without reconfiguring its controller."""
        if self.closed:
            return
        resolved_issue = False
        if name == "grasp":
            for side in ("left", "right"):
                if self.configured["grasp"][side]:
                    resolved_issue |= self.issues.pop(f"grasp.{side}", None) is not None
        if getattr(self._profile, name) != section or resolved_issue:
            setattr(self._profile, name, copy.deepcopy(section))
            self._publish_configuration_change()

    def _on_grasp_failure(self, side: str, message: str) -> None:
        """Publish a failed side and recovery guidance without interrupting other controllers."""
        if self.closed:
            return
        self.configured["grasp"][side] = False
        getattr(self._profile.grasp, side).enabled = False
        self.issues[f"grasp.{side}"] = (
            f"Grasp tracking failed: {message}. Stop playback, review the prim and grasp map, then Apply and Enable."
        )
        self.manager.set_grasp_tracking(self.grasp.has_any_side_tracking_enabled)
        self._publish_configuration_change()

    def apply_profile(self, profile: TeleopProfile, *, resolve_stage: bool | None = None) -> tuple[bool, str]:
        """Apply a stopped-stage profile, restoring the previous configuration on failure.

        Missing stages defer resolution while retaining the desired settings.
        """
        if self.closed:
            return False, "The Teleop runtime has closed"
        if not app_utils.is_stopped():
            return False, "Stop the timeline before loading a profile"
        from .profile_validation import prepare_teleop_profile
        from .teleop_profile_stage import resolve_teleop_profile_stage

        try:
            profile = prepare_teleop_profile(profile)
            if profile.stage is not None:
                profile = prepare_teleop_profile(resolve_teleop_profile_stage(profile))
                # Keep only the derived bindings; re-resolving the recipe would overwrite later controller edits.
                profile.stage = None
        except (ValueError, TypeError) as exc:
            return False, str(exc)
        resolve = omni.usd.get_context().get_stage() is not None if resolve_stage is None else resolve_stage
        previous = self.capture_profile()
        try:
            self._configure(profile, resolve)
        except Exception as exc:
            message = str(exc) or type(exc).__name__
            try:
                self._configure(previous, resolve)
            except Exception as rollback:
                carb.log_warn(f"Teleop profile rollback failed: {rollback}")
                message += f" (rollback also failed: {rollback}; reload the profile)"
            self._publish_configuration_change()
            return False, message
        self._profile = copy.deepcopy(profile)
        self._publish_configuration_change()
        if self.issues:
            return True, "Loaded profile; unresolved controllers: " + "; ".join(self.issues.values())
        return True, "Loaded and resolved profile" if resolve else "Loaded profile; stage resolution deferred"

    def _configure(self, profile: TeleopProfile, resolve: bool) -> None:
        with shared_stage_topology():
            self._configure_controllers(profile, resolve)

    def _configure_controllers(self, profile: TeleopProfile, resolve: bool) -> None:
        self.issues = {}
        session = profile.session
        self.manager.set_coordinate_system(CoordinateSystem(session.coordinate_system))
        self.manager.set_xr_anchor_pos((session.anchor_x, session.anchor_y, session.anchor_z))
        self.manager.set_xr_anchor_rotation_mode(AnchorRotationMode(session.anchor_rotation_mode))
        self.manager.set_xr_anchor_smoothing_time(session.anchor_smoothing)
        self.manager.set_xr_anchor_fixed_height(session.anchor_fixed_height)
        self.markers.set_frame_scale(session.marker_scale)
        self.markers.set_frames_visible(session.marker_axes_visible)
        if resolve and session.tracking_space_enabled and session.tracking_space_path:
            ok, message = self.manager.set_tracking_space_prim_path(session.tracking_space_path)
            if not ok:
                raise ValueError(message)
        else:
            self.manager.disable_tracking_space()
        for side in ("left", "right"):
            for kind in self.configured:
                self.configured[kind][side] = False
            self.floating.destroy(side)
            self.manager.clear_floating_side(side)
            cfg = getattr(profile.floating, side)
            settings = cfg.settings
            self.floating.set_prim_path(side, settings.get("prim_path", ""))
            self.floating.set_gains(
                *(
                    float(settings.get(key, default))
                    for key, default in (
                        ("pos_kp", DEFAULT_POSITION_KP),
                        ("pos_kd", DEFAULT_POSITION_KD),
                        ("orient_kp", DEFAULT_ORIENTATION_KP),
                        ("orient_kd", DEFAULT_ORIENTATION_KD),
                    )
                ),
                side=side,
            )
            self.floating.set_target_rotation_offsets(
                side, *(float(settings.get(f"target_rot_{a}_deg", 0)) for a in "xyz")
            )
            self.floating.set_target_position_offset(
                side, tuple(float(settings.get(f"target_pos_{a}", 0)) for a in "xyz")
            )
            self.floating.set_absolute_target_rotation(side, bool(settings.get("absolute_target_rotation", False)))
            if resolve and settings.get("prim_path"):
                ok, message = self.floating.validate(side)
                if not ok:
                    self.issues[f"floating.{side}"] = message
                self.configured["floating"][side] = ok
                if ok and cfg.enabled:
                    if not self.floating.configure(side):
                        raise RuntimeError(f"Could not configure {side} floating controller")
                    self.manager.set_floating_side_assigned(side, True)
            self.ik.reset_configuration(side)
            cfg = getattr(profile.ik, side)
            settings = cfg.settings
            self.ik.set_articulation_path(side, settings.get("robot_path", ""))
            self.ik.set_ee_link_name(side, settings.get("ee_link", ""))
            if "solver" in settings:
                ok, message = self.ik.set_solver_type(side, IKSolverType(settings["solver"]))
                if not ok:
                    raise ValueError(message)
            if "method" in settings:
                method = IK_METHOD_VALUE_MAP.get(settings["method"])
                if method is None:
                    raise ValueError(f"Unknown IK method: {settings['method']}")
                self.ik.set_ik_method(side, method)
            for key, setter in ARM_IK_NUMERIC_SETTINGS:
                if key in settings:
                    getattr(self.ik, setter)(side, float(settings[key]))
            if "pink_qp_solver" in settings:
                ok, message = self.ik.set_pink_qp_solver(side, settings["pink_qp_solver"])
                if not ok:
                    raise ValueError(message)
            self.ik.set_ee_rotation_offsets(side, *(float(settings.get(f"ee_rot_{a}_deg", 0)) for a in "xyz"))
            self.ik.set_target_position_offset(side, tuple(float(settings.get(f"target_pos_{a}", 0)) for a in "xyz"))
            if resolve and settings.get("robot_path"):
                validation = self.ik.validate(side)
                if not validation.valid:
                    self.issues[f"ik.{side}"] = validation.message
                self.configured["ik"][side] = validation.valid
                if validation.valid and cfg.enabled and not self.ik.enable(side):
                    raise RuntimeError(f"Could not enable {side} IK controller")
            self.grasp.remove(side)
            cfg = getattr(profile.grasp, side)
            if resolve and cfg.prim_path and cfg.config_path:
                validation = self.grasp.validate_prim(cfg.prim_path)
                if not validation.is_valid:
                    self.issues[f"grasp.{side}"] = "; ".join(validation.errors)
                    continue
                config, errors = load_grasp_config(cfg.config_path)
                if errors or config is None:
                    raise ValueError(f"{side} grasp: {errors}")
                if cfg.drive_mode == "retargeted" and (not cfg.retargeter_kind or not cfg.joint_aliases):
                    raise ValueError("Retargeted grasp requires a retargeter and joint aliases")
                if not self.grasp.configure(
                    cfg.prim_path,
                    side,
                    config,
                    drive_mode=cfg.drive_mode,
                    retargeter_kind=cfg.retargeter_kind or None,
                    joint_aliases=cfg.joint_aliases or None,
                ):
                    raise ValueError(f"Could not configure {side} grasp controller")
                self.configured["grasp"][side] = True
                self.grasp.set_side_tracking_enabled(side, cfg.enabled)
        self.manager.set_grasp_tracking(
            any(getattr(profile.grasp, side).enabled and self.configured["grasp"][side] for side in ("left", "right"))
        )
        self.locomotion.disable()
        self.manager.set_locomotion_tracking(False)
        self.locomotion_configured = False
        cfg = profile.locomotion
        locomotion_path = cfg.settings.get("prim_path", "")
        # The profile can be loaded before input creates the generated workspace.
        # Author only our built-in origin; custom base paths must already exist.
        if resolve and cfg.enabled and locomotion_path == self.markers.ORIGIN_PATH:
            if session.tracking_space_enabled:
                ok, message = self.markers.ensure_marker("origin")
            else:
                ok, message = self.manager.set_builtin_tracking_space()
            if not ok:
                raise ValueError(message)
        self.locomotion.set_prim_path(locomotion_path)
        self.locomotion.set_drive_mode(LocomotionDriveMode(cfg.settings.get("drive_mode", "auto")))
        self.locomotion.set_linear_speed(
            float(cfg.settings.get("linear_speed", LocomotionController.DEFAULT_LINEAR_SPEED))
        )
        self.locomotion.set_angular_speed(
            float(cfg.settings.get("angular_speed", LocomotionController.DEFAULT_ANGULAR_SPEED))
        )
        if resolve and cfg.settings.get("prim_path"):
            ok, message = self.locomotion.validate()
            if not ok:
                self.issues["locomotion"] = message
            self.locomotion_configured = ok
            if ok and cfg.enabled:
                ok, message = self.locomotion.enable()
                if not ok:
                    raise ValueError(message)
                self.manager.set_locomotion_tracking(True)
        cues = profile.visual_cues
        self.visual_cues.set_reference_z(cues.reference_z)
        self.visual_cues.set_opacity(cues.opacity)
        self.visual_cues.set_size(cues.size)
        for side in ("left", "right"):
            cfg = getattr(cues, side)
            path = cfg.prim_path or (self.markers.MARKER_PATHS[side] if cfg.enabled else "")
            self.visual_cues.set_override_prim_path(side, path)
            if resolve and cfg.enabled and path:
                self.visual_cues.show_side(side)
            else:
                self.visual_cues.hide_side(side)

    def _on_stage_cleanup(self) -> None:
        for sides in self.configured.values():
            sides.update(left=False, right=False)
        self.locomotion_configured = False
        self.issues.clear()
        self._publish_configuration_change()

    def destroy(self) -> None:
        """Release owned resources exactly once at extension shutdown."""
        if self.closed:
            return
        self.closed = True
        self._stage_cleanup()
        self._grasp_failure()
        self._listeners.clear()
        self.visual_cues.hide_all()
        self.manager.destroy()
        self.markers.remove_all_markers()


_runtime: InteractiveTeleopRuntime | None = None


def acquire_interactive_runtime() -> InteractiveTeleopRuntime:
    """Return the lazy, extension-owned interactive service."""
    global _runtime
    if _runtime is None or _runtime.closed:
        _runtime = InteractiveTeleopRuntime()
    return _runtime


def shutdown_interactive_runtime() -> None:
    """Release the service without creating it during shutdown."""
    global _runtime
    if _runtime is not None:
        _runtime.destroy()
        _runtime = None
