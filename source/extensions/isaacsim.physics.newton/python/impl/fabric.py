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

"""Fabric synchronization for Newton physics simulation."""

from __future__ import annotations

from typing import TYPE_CHECKING

import carb
import numpy as np
import usdrt
import warp as wp
from pxr import Usd, UsdGeom

if TYPE_CHECKING:
    import newton


@wp.kernel(enable_backward=False)
def set_fabric_transforms(
    fabric_transforms: wp.fabricarray(dtype=wp.mat44d),  # type: ignore[valid-type]
    newton_indices: wp.fabricarray(dtype=wp.uint32),  # type: ignore[valid-type]
    body_scales: wp.array(ndim=1, dtype=wp.vec3f),  # type: ignore[valid-type]
    newton_body_q: wp.array(ndim=1, dtype=wp.transformf),  # type: ignore[valid-type]
    body_count: int,
    scene_scale: float,
) -> None:
    """Write Newton body transforms to Fabric world matrices.

    Args:
        fabric_transforms: Output Fabric world matrices.
        newton_indices: Newton body indices to read from.
        body_scales: Local scales authored on the USD bodies.
        newton_body_q: Newton body transforms.
        body_count: Number of valid bodies in newton_body_q for bounds checking.
        scene_scale: Scale factor from Newton meters to USD units.
    """
    i = int(wp.tid())  # type: ignore[arg-type]
    idx = int(newton_indices[i])
    if idx < body_count:
        transform = newton_body_q[idx]
        position = transform.p * scene_scale
        rotation = transform.q
        scale = body_scales[idx]
        fabric_transforms[i] = wp.mat44d(wp.transpose(wp.transform_compose(position, rotation, scale)))  # type: ignore[call-overload]


class FabricManager:
    """Manager for syncing Newton simulation state to USD Fabric.

    Args:
        usdrt_stage: The USDRT stage instance to synchronize with.
    """

    def __init__(self, usdrt_stage: usdrt.Usd.Stage) -> None:
        self.stage = usdrt_stage
        self.newton_index_attr = "newton:index"
        self._first_update_done = False
        self._no_prims_warning_logged = False
        self._body_scales: wp.array | None = None
        self._particles: list[dict] = []

    def bind_particles(self, usd_stage: Usd.Stage, ranges: dict[str, tuple[int, int]]) -> None:
        """Bind imported Points ranges and preserve authored geometry for reset.

        Points are written on the CPU because the RTX Fabric delegate reads
        Points there. Keep world-to-local transforms so nested, transformed
        authoring regions render correctly without changing their hierarchy.

        Args:
            usd_stage: USD stage containing the imported geometry.
            ranges: Mapping from Points prim paths to half-open particle index ranges.

        Raises:
            ValueError: A range does not match its prim's authored point count, or a Points prim is
                unavailable in Fabric.
        """
        self.stage.SynchronizeToFabric()
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self._particles = []
        for path, (start, end) in ranges.items():
            points = UsdGeom.Points(usd_stage.GetPrimAtPath(path))
            original = np.asarray(points.GetPointsAttr().Get(), dtype=np.float32).copy()
            if end - start != len(original):
                raise ValueError(f"{path}: imported MPM particle count does not match authored points")
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise ValueError(f"{path}: MPM Points prim is unavailable in Fabric")
            usdrt.Rt.Xformable(prim).SetWorldXformFromUsd()
            widths = points.GetWidthsAttr().Get()
            radius = float(max(widths)) * 0.5 if widths else 0.0
            extent = points.GetExtentAttr().Get()
            original_extent = (
                np.asarray(extent, dtype=np.float32)
                if extent
                else np.array([original.min(axis=0) - radius, original.max(axis=0) + radius], dtype=np.float32)
            )
            self._particles.append(
                {
                    "path": path,
                    "range": (start, end),
                    "original": original,
                    "extent": original_extent,
                    "radius": radius,
                    "inverse": np.asarray(cache.GetLocalToWorldTransform(points.GetPrim()).GetInverse()),
                    "world": np.asarray(cache.GetLocalToWorldTransform(points.GetPrim())),
                }
            )

    def _write_particles(self, binding: dict, points: np.ndarray, extent: np.ndarray) -> None:
        prim = self.stage.GetPrimAtPath(binding["path"])
        if not prim:
            return
        prim.GetAttribute("points").Set(usdrt.Vt.Vec3fArray(points))
        # Fabric represents USD extent's two vec3 values as a Range3d.
        prim.CreateAttribute("extent", usdrt.Sdf.ValueTypeNames.Range3d).Set(
            usdrt.Gf.Range3d(usdrt.Gf.Vec3d(*extent[0]), usdrt.Gf.Vec3d(*extent[1]))
        )
        # Fabric's scene delegate also needs world bounds for visibility/culling.
        corners = np.array([[x, y, z] for x in extent[:, 0] for y in extent[:, 1] for z in extent[:, 2]])
        matrix = binding["world"]
        world = corners @ matrix[:3, :3] + matrix[3, :3]
        usdrt.Rt.Boundable(prim).CreateWorldExtentAttr(
            usdrt.Gf.Range3d(usdrt.Gf.Vec3d(*world.min(axis=0)), usdrt.Gf.Vec3d(*world.max(axis=0)))
        )

    def restore_particles(self) -> None:
        """Restore initial Fabric points and bounds without dirtying USD."""
        for binding in self._particles:
            self._write_particles(binding, binding["original"], binding["extent"])
        self._particles = []

    def _update_particles(self, state: newton.State, scene_scale: float) -> None:
        if not self._particles:
            return
        # One device-to-host transfer for all domains. USD remains unchanged.
        positions = state.particle_q.numpy() * scene_scale
        for binding in self._particles:
            start, end = binding["range"]
            inverse = binding["inverse"]
            local = np.asarray(positions[start:end] @ inverse[:3, :3] + inverse[3, :3], dtype=np.float32)
            radius = binding["radius"]
            extent = np.array([local.min(axis=0) - radius, local.max(axis=0) + radius], dtype=np.float32)
            self._write_particles(binding, local, extent)

    def set_body_scales(self, scales: list[tuple[float, float, float]], device: str) -> None:
        """Set the composed USD world scales for Newton bodies.

        Args:
            scales: Body scales in Newton body index order.
            device: Warp device on which to store the scales.
        """
        self._body_scales = wp.array(scales, dtype=wp.vec3f, device=device)

    def cleanup_stale_newton_index(self, valid_paths: set[str], device: str) -> None:
        """Remove newton:index from Fabric prims that are no longer dynamic bodies.

        Args:
            valid_paths: Set of prim paths that should have newton:index.
            device: Device string.
        """
        selection = self.stage.SelectPrims(
            require_attrs=[
                (usdrt.Sdf.ValueTypeNames.Matrix4d, "omni:fabric:worldMatrix", usdrt.Usd.Access.ReadWrite),
                (usdrt.Sdf.ValueTypeNames.UInt, self.newton_index_attr, usdrt.Usd.Access.Read),
            ],
            device=str(device),
        )
        if selection.GetCount() == 0:
            return
        paths = selection.GetPaths()
        for path in paths:
            if str(path) not in valid_paths:
                prim = self.stage.GetPrimAtPath(path)
                if prim.IsValid() and prim.HasAttribute(self.newton_index_attr):
                    prim.RemoveAttribute(self.newton_index_attr)

    def update_fabric(self, model: "newton.Model", state: "newton.State", scene_scale: float, device: str) -> None:
        """Sync Newton body transforms to Fabric.

        Args:
            model: Newton Model object.
            state: Newton State object containing body_q transforms.
            scene_scale: Scale factor from Newton meters to USD units.
            device: Device string.
        """
        self._update_particles(state, scene_scale)
        if model.body_count == 0:
            return

        # Select all prims that have both the world matrix and newton index
        selection = self.stage.SelectPrims(
            require_attrs=[
                (usdrt.Sdf.ValueTypeNames.Matrix4d, "omni:fabric:worldMatrix", usdrt.Usd.Access.ReadWrite),
                (usdrt.Sdf.ValueTypeNames.UInt, self.newton_index_attr, usdrt.Usd.Access.Read),
            ],
            device=str(device),
        )

        if selection.GetCount() == 0:
            if not self._no_prims_warning_logged:
                carb.log_warn(
                    "[isaacsim.physics.newton] No prims found with newton:index attribute. Fabric transforms will not update!"
                )
                self._no_prims_warning_logged = True
            return

        try:
            body_count = int(model.body_count)
        except Exception:
            body_count = int(state.body_q.shape[0]) if state and state.body_q is not None else 0

        if selection.GetCount() != body_count and not self._first_update_done:
            carb.log_warn(
                f"[isaacsim.physics.newton] Fabric selection mismatch: selected {selection.GetCount()} prims, "
                f"but model has {body_count} bodies. Out-of-range indices will be skipped."
            )

        try:
            fabric_transforms = wp.fabricarray(selection, "omni:fabric:worldMatrix")  # type: ignore[var-annotated]
            newton_indices = wp.fabricarray(selection, self.newton_index_attr)  # type: ignore[var-annotated]
            self._first_update_done = True
        except Exception as e:
            carb.log_error(
                f"[isaacsim.physics.newton] Failed to build fabric arrays: {e}. count={selection.GetCount()}, device={device}"
            )
            return

        if newton_indices.shape[0] == 0 or state is None or state.body_q is None:
            return

        if self._body_scales is None or self._body_scales.shape[0] != body_count:
            self._body_scales = wp.array([(1.0, 1.0, 1.0)] * body_count, dtype=wp.vec3f, device=device)

        try:
            wp.launch(
                set_fabric_transforms,
                dim=newton_indices.shape[0],
                inputs=[fabric_transforms, newton_indices, self._body_scales, state.body_q, body_count, scene_scale],
                device=device,
            )
            wp.synchronize_device(device)
        except Exception as e:
            carb.log_error(
                f"[isaacsim.physics.newton] Fabric update failed: {e}. count={newton_indices.shape[0]}, bodies={state.body_q.shape[0]}"
            )
