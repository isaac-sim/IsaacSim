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

"""Route Kit's translate and rotate gizmos to Newton runtime poses."""

from __future__ import annotations

from typing import Any

import carb
import newton
import numpy as np
import omni.kit.app
import omni.physics.tensors as tensors
import omni.timeline
import omni.usd
import warp as wp
from carb.eventdispatcher import get_eventdispatcher
from isaacsim.physics.newton import NewtonStage, acquire_stage, get_active_physics_engine
from omni.kit.manipulator.prim.core.model import OpFlag, PrimTransformModel
from omni.kit.manipulator.prim.core.prim_transform_manipulator import PrimTransformManipulator
from omni.kit.manipulator.transform import Constants, OpSettingsListener
from omni.kit.viewport.registry import RegisterScene
from pxr import Sdf, Usd, UsdPhysics
from usdrt import Gf, hierarchy

_MANIPULATOR_NAME = "isaacsim.physics.newton.ui.transform"


def _update_hierarchy(runtime: NewtonStage) -> None:
    """Make Newton's world-matrix writes visible to Kit's transform queries.

    Args:
        runtime: Initialized runtime owning the Fabric stage.
    """
    stage = runtime.stage
    hierarchy.IFabricHierarchy().get_fabric_hierarchy(
        stage.GetFabricId(), stage.GetStageIdAsStageId()
    ).update_world_xforms()


def _get_runtime(context_name: str) -> NewtonStage | None:
    """Return the initialized Newton runtime belonging to the viewport's stage.

    Args:
        context_name: Viewport USD context.

    Returns:
        Active runtime, or None outside Newton playback.
    """
    if not omni.timeline.get_timeline_interface().is_playing() or get_active_physics_engine().lower() != "newton":
        return None
    runtime = acquire_stage()
    if (
        runtime is None
        or not runtime.initialized
        or not runtime.playing
        or runtime.model is None
        or runtime.stage_id != omni.usd.get_context(context_name).get_stage_id()
    ):
        return None
    return runtime


class _TransformTargets:
    """Resolve USD selections to distinct runtime bodies or articulation roots.

    Args:
        runtime: Initialized Newton stage whose topology is being indexed.
    """

    def __init__(self, runtime: NewtonStage) -> None:
        self.model = runtime.model
        self.body_targets: dict[Sdf.Path, tuple[str, bool]] = {}
        self.root_paths: dict[str, Sdf.Path] = {}
        model = self.model
        children = model.joint_child.numpy()
        types = model.joint_type.numpy()
        for index, (start, end) in enumerate(zip(model.articulation_start.numpy(), model.articulation_end.numpy())):
            root = int(children[start])
            if root < 0:
                continue
            root_path = str(model.body_label[root])
            root_prim = runtime.usd_stage.GetPrimAtPath(root_path)
            if not root_prim or UsdPhysics.RigidBodyAPI(root_prim).GetKinematicEnabledAttr().Get():
                continue
            is_articulation = end - start > 1 or types[start] != int(newton.JointType.FREE)
            # Tensor articulation views match articulation_label, which may name a
            # container or a fixed joint rather than the root rigid body.
            target = (str(model.articulation_label[index]) if is_articulation else root_path, is_articulation)
            self.root_paths[target[0]] = Sdf.Path(root_path)
            for body in children[start:end]:
                if body >= 0:
                    self.body_targets[Sdf.Path(str(model.body_label[body]))] = target

    def resolve(self, selection: list[Sdf.Path]) -> list[tuple[str, bool]]:
        """Resolve bodies, their visual descendants, or containing robot prims, without duplicates.

        Args:
            selection: Selected prim paths.

        Returns:
            Unique root paths and articulation flags, or an empty list for unsupported selections.
        """
        targets = {}
        for selected in selection:
            path = Sdf.Path(str(selected))
            ancestor = path
            matches = []
            while ancestor != Sdf.Path.absoluteRootPath and not ancestor.isEmpty:
                if ancestor in self.body_targets:
                    matches = [self.body_targets[ancestor]]
                    break
                ancestor = ancestor.GetParentPath()
            if not matches:
                matches = [target for body, target in self.body_targets.items() if body.HasPrefix(path)]
            # Let the normal manipulator handle selections containing non-physics objects.
            if not matches:
                return []
            for target in matches:
                targets[target[0]] = target
        return list(targets.values())


class _TransformSession:
    """Apply world-space gizmo deltas through solver-aware tensor setters.

    Args:
        runtime: Runtime owning the tensor views.
        targets: Distinct body/root paths with their articulation flags.
    """

    def __init__(self, runtime: NewtonStage, targets: list[tuple[str, bool]]) -> None:
        self.runtime = runtime
        self.model = runtime.model
        self.sim = tensors.create_simulation_view("warp", stage_id=runtime.stage_id, backend="newton")
        self.views = []
        self.indices = wp.array([0], dtype=wp.uint32, device=runtime.device)
        for path, is_articulation in targets:
            view = self.sim.create_articulation_view(path) if is_articulation else self.sim.create_rigid_body_view(path)
            if view.count != 1:
                raise RuntimeError(f"Expected one Newton transform target at {path}, got {view.count}")
            self.views.append((view, is_articulation))
        # A gizmo drag supersedes a force-based mouse grab.
        runtime.interaction.cancel()

    def apply(self, delta: Gf.Matrix4d) -> None:
        """Move each target once while preserving joint configuration.

        Args:
            delta: World-space translation/rotation delta in stage units, using row-vector convention.
        """
        scale = self.runtime.scene_scale
        for view, is_articulation in self.views:
            poses = (view.get_root_transforms() if is_articulation else view.get_transforms()).numpy().copy()
            pose = poses[0]
            world = Gf.Matrix4d(1.0)
            world.SetRotate(Gf.Quatd(float(pose[6]), Gf.Vec3d(*(float(v) for v in pose[3:6]))))
            world.SetTranslateOnly(Gf.Vec3d(*(float(v) * scale for v in pose[:3])))
            moved = world * delta
            rotation = moved.ExtractRotationQuat().GetNormalized()
            poses[0, :3] = np.asarray(moved.ExtractTranslation()) / scale
            poses[0, 3:6] = rotation.GetImaginary()
            poses[0, 6] = rotation.GetReal()
            data = wp.array(poses, dtype=wp.float32, device=self.runtime.device)
            if is_articulation:
                view.set_root_transforms(data, self.indices)
            else:
                view.set_transforms(data, self.indices)
        self.runtime.update_fabric()
        _update_hierarchy(self.runtime)


class NewtonTransformModel(PrimTransformModel):
    """Present Kit's transform gizmo and apply edits to the running Newton simulation.

    Args:
        usd_context_name: Viewport USD context.
        viewport_api: Viewport supplying the transform widget.
    """

    def __init__(self, usd_context_name: str = "", viewport_api: Any = None) -> None:
        self.context_name = usd_context_name
        self.targets: list[tuple[str, bool]] = []
        self.session: _TransformSession | None = None
        super().__init__(usd_context_name, viewport_api)

    def on_began(self, payload: Any) -> None:
        """Begin a runtime drag without changing authored USD poses.

        Args:
            payload: Kit gesture payload containing the changing transform item.
        """
        self.finish()
        runtime = _get_runtime(self.context_name)
        if runtime is None or not self.targets:
            return
        try:
            self.session = _TransformSession(runtime, self.targets)
            super().on_began(payload)
        except Exception as error:
            self.finish()
            carb.log_error(f"[Newton] Cannot begin gizmo manipulation: {error}")

    def finish(self) -> None:
        """Discard views and end the edit without creating a USD transform command."""
        self.session = None
        super().on_canceled(None)

    def on_ended(self, payload: Any) -> None:
        """End the drag and refresh the displayed simulation pose.

        Args:
            payload: Kit gesture payload (unused).
        """
        self.finish()
        if self._update_transform_from_prims():
            self._item_changed(self._transform_item)

    def on_canceled(self, payload: Any) -> None:
        """Cancel the drag without authoring a USD undo operation.

        Args:
            payload: Kit gesture payload (unused).
        """
        self.finish()

    def destroy(self) -> None:
        """Release runtime views before destroying Kit's model subscriptions."""
        self.finish()
        super().destroy()

    def _transform_selected_prims(
        self,
        new_manipulator_transform: Gf.Matrix4d,
        old_manipulator_transform_no_scale: Gf.Matrix4d,
        old_manipulator_scale: Gf.Vec3d,
        dirty_ops: OpFlag,
    ) -> None:
        """Apply a translation or rotation delta to the current runtime selection.

        Args:
            new_manipulator_transform: Requested world transform of the gizmo.
            old_manipulator_transform_no_scale: Previous gizmo world pose without scale.
            old_manipulator_scale: Previous gizmo scale.
            dirty_ops: Operations changed by the gesture.
        """
        if self.session is None or dirty_ops & OpFlag.SCALE:
            return
        runtime = _get_runtime(self.context_name)
        if runtime is not self.session.runtime or runtime.model is not self.session.model:
            self.finish()
            return
        scale = Gf.Matrix4d(1.0)
        scale.SetScale(old_manipulator_scale)
        delta = (scale * old_manipulator_transform_no_scale).GetInverse() * new_manipulator_transform
        try:
            self.session.apply(delta)
            self.get_da().clear_xform_cache()
            if self._update_transform_from_prims():
                self._item_changed(self._transform_item)
        except Exception as error:
            self.finish()
            carb.log_error(f"[Newton] Gizmo manipulation failed: {error}")

    def _transform_all_selected_prims_to_manipulator_pivot(
        self, new_manipulator_transform: Gf.Matrix4d, dirty_ops: OpFlag
    ) -> None:
        """Apply a shared delta for uniform manipulation.

        Args:
            new_manipulator_transform: Requested world transform of the gizmo.
            dirty_ops: Operations changed by the gesture.
        """
        # Keep articulation spacing even when the generic snap tool requests individual placement.
        self._transform_selected_prims(
            new_manipulator_transform, self._no_scale_transform_manipulator, self._scale_manipulator, dirty_ops
        )


class NewtonTransformManipulator(PrimTransformManipulator):
    """Select Newton's runtime gizmo only for supported physics selections during playback.

    Args:
        usd_context_name: Viewport USD context.
        viewport_api: Viewport supplying the transform widget.
    """

    def __init__(self, usd_context_name: str = "", viewport_api: Any = None) -> None:
        self._runtime_key = None
        self._targets = None
        self._update_sub = None
        super().__init__(
            usd_context_name, viewport_api, _MANIPULATOR_NAME, NewtonTransformModel(usd_context_name, viewport_api)
        )
        self._update_sub = get_eventdispatcher().observe_event(
            observer_name=_MANIPULATOR_NAME,
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._on_update,
        )

    def _on_update(self, event: Any) -> None:
        """Reconsider gizmo ownership when the runtime or selected operation changes.

        Args:
            event: Application update event (unused).
        """
        runtime = _get_runtime(self.model.context_name)
        key = (runtime, id(runtime.model) if runtime else None, self._op_settings_listener.selected_op)
        if key != self._runtime_key:
            self._runtime_key = key
            self.model.finish()
            self._targets = _TransformTargets(runtime) if runtime else None
            self._selector._refresh()
        if runtime is not None and self.enabled:
            _update_hierarchy(runtime)
            if self.model._update_transform_from_prims():
                self.model._item_changed(self.model._transform_item)

    def _on_op_listener_changed(self, event_type: OpSettingsListener.CallbackType, value: str) -> None:
        """Refresh gizmo styling and schedule selection reevaluation.

        Args:
            event_type: Changed operation setting.
            value: New setting value.
        """
        super()._on_op_listener_changed(event_type, value)
        self._runtime_key = None

    def on_selection_changed(
        self, stage: Usd.Stage, selection: list[Sdf.Path] | None, *args: Any, **kwargs: Any
    ) -> bool:
        """Map robot containers and selected links to whole-articulation runtime targets.

        Args:
            stage: Viewport USD stage.
            selection: Selected paths, or None when a preceding manipulator owns the selection.
            *args: Additional selector arguments (unused).
            **kwargs: Additional selector options (unused).

        Returns:
            True when this manipulator handles the selection.
        """
        self.model.finish()
        self.model.targets = []
        runtime = _get_runtime(self.model.context_name)
        if not selection or runtime is None or self._op_settings_listener.selected_op == Constants.TRANSFORM_OP_SCALE:
            super().on_selection_changed(stage, None)
            return False
        if self._targets is None or self._targets.model is not runtime.model:
            self._targets = _TransformTargets(runtime)
        self.model.targets = self._targets.resolve(selection)
        # The generic manipulator prefers USD in some apps. Newton's live transforms are
        # in Fabric, so choose that accessor locally without changing authoring preferences.
        accessor = next(
            (accessor for accessor in self.model.get_da().get_data_accessors() if accessor.get_data_tag() == "FABRIC"),
            None,
        )
        if accessor is None:
            self.model.on_selection_changed([])
            return False
        # The gizmo follows the simulated root body, even when the tensor view
        # identifies the articulation by a non-body container or joint prim.
        paths = [accessor.get_sdf_path(self._targets.root_paths[path]) for path, _ in self.model.targets]
        self.model.on_selection_changed(paths)
        return bool(paths)

    def destroy(self) -> None:
        """Unregister viewport callbacks and explicitly destroy the externally supplied model."""
        self._update_sub = None
        self._targets = None
        if self.model is not None:
            self.model.destroy()
        super().destroy()


class NewtonTransformScene:
    """Install a runtime gizmo in each viewport through Kit's scene registry.

    Args:
        description: Viewport registry description including context and viewport API.
    """

    def __init__(self, description: dict[str, Any]) -> None:
        self._manipulator = NewtonTransformManipulator(
            description.get("usd_context_name", ""), description.get("viewport_api")
        )

    def destroy(self) -> None:
        """Remove this viewport's gizmo."""
        if self._manipulator is not None:
            self._manipulator.destroy()
            self._manipulator = None

    @property
    def visible(self) -> bool:
        """Return whether the registry scene is available.

        Returns:
            True; selection controls the gizmo's visibility.
        """
        return True

    @visible.setter
    def visible(self, value: bool) -> None:
        """Keep visibility under the manipulator selector's control.

        Args:
            value: Registry visibility request (unused).
        """

    @property
    def categories(self) -> tuple[str, ...]:
        """Return viewport registry categories.

        Returns:
            Category identifying this as a rigid body manipulator.
        """
        return ("rigid body manipulator",)

    @property
    def name(self) -> str:
        """Return the viewport registry display name.

        Returns:
            Display name of the scene.
        """
        return "Newton Body Transform"


def register_transform_manipulator() -> RegisterScene:
    """Register Newton's gizmo for existing and subsequently created viewports.

    Returns:
        Registration handle; release it to remove the viewport gizmos.
    """
    return RegisterScene(NewtonTransformScene, _MANIPULATOR_NAME)
