# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test-owned standalone USD stage lifecycle for motion-generation behavior."""

import unittest
from typing import Any

import warp as wp
from isaacsim.client.prims.shapes import Shape
from isaacsim.context.usd import Backend, make_usd_context
from pxr import Usd, UsdUtils


class StandaloneStageTestCase(unittest.TestCase):
    """Own one stage per case without changing the process default or driving Kit.

    Stage scopes are thread-local. These cases run serially inside each pytest
    process.
    """

    def setUp(self) -> None:
        """Activate the native stage before compatibility wrappers resolve it."""
        self._local_context = make_usd_context(Backend.OPENUSD)
        self._local_context.create()
        self.addCleanup(self.close_stage)
        self._stage_id = self._local_context.stage_id
        self.stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(self._stage_id))

    def define_shape(
        self,
        shape: type[Shape],
        paths: str | list[str],
        *,
        positions: Any = None,
        orientations: Any = None,
        scales: Any = None,
        **kwargs: Any,
    ) -> Shape:
        """Author test geometry through native APIs using explicit wxyz fixture inputs.

        Args:
            shape: Native shape class to define.
            paths: Paths of the new prims.
            positions: Optional world positions.
            orientations: Optional world orientations in wxyz order.
            scales: Optional local scales.
            **kwargs: Shape-specific definition parameters.

        Returns:
            Wrapper for the new prims.
        """
        prim = shape.define(self._local_context, paths, **kwargs)
        if positions is not None or orientations is not None:
            prim.set_world_poses(positions, orientations, rotation_format="wxyz")
        if scales is not None:
            prim.set_local_scales(scales)
        return prim

    def close_stage(self) -> None:
        """Close the stage after restoring the previous scope, including on failure."""
        try:
            wp.synchronize()
        finally:
            self._local_context.close()
            self.stage = None
            self._local_context = None
