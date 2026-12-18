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

"""Regressions for home initialization and same-robot physics rebinds."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import omni.kit.app
import omni.kit.test
import omni.ui as ui
import warp as wp
from isaacsim.robot_setup.gain_tuner.tests import test_home_pose
from isaacsim.robot_setup.gain_tuner.ui.home_pose_widget import HomePoseWidget
from isaacsim.robot_setup.gain_tuner.ui.ui_builder import Classes, UIBuilder
from omni.physics.tensors import DofType
from pxr import Sdf


class _HomeLifecycleBuilder(UIBuilder):
    """Keep production render/selection paths, replacing unrelated panel work."""

    def __init__(self, tuner) -> None:
        self._gains_tuner = tuner
        self._timeline = tuner._timeline
        self._home_pose_widget = None
        self._restarting_for_override = False
        self._articulation_menu_model = SimpleNamespace(has_item=lambda: True)
        self._awaiting_articulation_dofs = False
        self._reset_ui_next_frame = False
        self._make_plot_on_next_frame = False
        self._gains_tuning_frame = None
        self._charts_frame = None
        self._test_controls_frame = None
        self._test_button_is_running = False
        self._robot_content_signature = None

    def sync_viewport_from_scroll_frame(self) -> None:
        pass

    def _sync_backend_if_engine_changed(self) -> bool:
        return False

    def _reset_robot_ui_state(self) -> None:
        pass

    def _apply_schema_visibility(self) -> None:
        pass

    def _gain_source_signature_for(self, path: str) -> None:
        return None


class TestHomePoseLifecycle(omni.kit.test.AsyncTestCase):
    """Exercise actual widget construction and UI selection with a deterministic articulation."""

    async def test_play_populates_previously_empty_home_panel(self) -> None:
        """Opening Test Gains before Play must still expose editable home controls."""
        tuner, _, _ = test_home_pose.TestHomePose()._make_tuner()
        playing = [False]
        tuner._timeline = SimpleNamespace(is_playing=lambda: playing[0], is_stopped=lambda: not playing[0])
        tuner._articulation.dof_types = [DofType.Rotation, DofType.Translation]
        builder = _HomeLifecycleBuilder(tuner)
        window = ui.Window("gain_tuner_home_lifecycle", width=500, height=320)
        try:
            with window.frame:
                builder._home_pose_widget = HomePoseWidget(tuner)
            self.assertEqual(len(builder._home_pose_widget._models), 0)
            playing[0] = True
            builder.on_timeline_event(None)
            builder.on_render_step(None)
            builder._home_pose_widget.frame.collapsed = False
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            widget = builder._home_pose_widget
            self.assertEqual(len(widget._models), 2)
            # Check the rendered tree: clear()+inline construction can create
            # models while dropping the CollapsableFrame's content container.
            pending = [widget.frame]
            fields = []
            while pending:
                child = pending.pop()
                if isinstance(child, ui.FloatField):
                    fields.append(child)
                pending.extend(ui.Inspector.get_children(child))
            self.assertEqual(len(fields), 2)
            self.assertTrue(all(field.computed_height > 0 for field in fields))
            self.assertAlmostEqual(widget._models[0].get_value_as_float(), -32.7, places=4)
            widget._edit_position(0, -20.0)
            widget._apply_home()
            self.assertAlmostEqual(float(tuner.get_home_positions()[0]), np.deg2rad(-20.0), places=6)
            # Later frames must not overwrite an edit still being typed.
            widget._models[0].set_value(-15.0)
            builder.on_render_step(None)
            self.assertAlmostEqual(widget._models[0].get_value_as_float(), -15.0, places=4)
        finally:
            window.destroy()

    async def test_engine_rebind_preserves_unstored_home(self) -> None:
        """Follow both real UI rebind methods; a full reset would lose the edited values."""
        tuner, stage, _ = test_home_pose.TestHomePose()._make_tuner()
        tuner._robot.ApplyAPI(Classes.ROBOT_API.value)
        tuner._robot_prim_path = "/Robot"
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        tuner._articulation.prims = [tuner._robot]
        tuner._robot.CreateAttribute("newton:selfCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(True)
        self.assertIsNone(tuner.apply_self_collision_override())
        self.assertTrue(tuner.self_collision_override_active())
        builder = _HomeLifecycleBuilder(tuner)
        builder._robot_content_signature = builder._selected_robot_signature("/Robot")
        replacement, _, state = test_home_pose.TestHomePose()._make_tuner(stage)
        tuner._setup_robot_links = lambda stage: None
        tuner._setup_articulation = lambda stage: setattr(tuner, "_articulation", replacement._articulation)
        tuner._setup_fixed_links = lambda stage: None
        tuner._setup_joint_entries = lambda stage: setattr(tuner, "_joints", {})
        with patch("omni.usd.get_context", return_value=SimpleNamespace(get_stage=lambda: stage)):
            builder._reacquire_articulation_for_engine_switch()
            self.assertFalse(tuner.self_collision_override_active())
            self.assertEqual(list(stage.GetSessionLayer().subLayerPaths), [])
            np.testing.assert_allclose(state.positions, [[-0.4, 0.3]])
            # Newton's deferred retry must keep the same home too.
            builder._awaiting_articulation_dofs = True
            builder._maybe_repopulate_deferred_joints()
            np.testing.assert_allclose(tuner.get_home_positions(), [-0.4, 0.3])
            # A different robot still receives its own live capture.
            other = stage.DefinePrim("/Other", "Xform")
            other.ApplyAPI(Classes.ROBOT_API.value)
            state.positions[:] = [[0.1, 0.2]]
            replacement._articulation.dof_paths = [["/Other/joint_0", "/Other/slide"]]
            builder._on_articulation_selection("/Other")
            np.testing.assert_allclose(tuner.get_home_positions(), [0.1, 0.2])

    async def test_stopped_rebind_aligns_home_before_showing_or_storing(self) -> None:
        """A stopped engine switch must not label old-order values with new-order joints."""
        tuner, stage, _ = test_home_pose.TestHomePose()._make_tuner(names=("left", "right"))
        tuner._robot.ApplyAPI(Classes.ROBOT_API.value)
        tuner._robot_prim_path = "/Robot"
        tuner.initialize()
        tuner.set_home_positions([-0.4, 0.3])
        playing = [False]
        tuner._timeline = SimpleNamespace(is_playing=lambda: playing[0], is_stopped=lambda: not playing[0])
        replacement, _, state = test_home_pose.TestHomePose()._make_tuner(stage, names=("right", "left"))
        replacement._articulation.dof_types = [DofType.Rotation, DofType.Rotation]
        replacement._articulation.get_dof_limits.return_value = (wp.array([-1.0, -1.0]), wp.array([1.0, 1.0]))
        tuner._setup_robot_links = lambda stage: None
        tuner._setup_articulation = lambda stage: setattr(tuner, "_articulation", replacement._articulation)
        tuner._setup_fixed_links = lambda stage: None
        tuner._setup_joint_entries = lambda stage: setattr(tuner, "_joints", {})
        builder = _HomeLifecycleBuilder(tuner)
        window = ui.Window("gain_tuner_stopped_rebind", width=500, height=320)
        try:
            with patch("omni.usd.get_context", return_value=SimpleNamespace(get_stage=lambda: stage)):
                builder._reacquire_articulation_for_engine_switch()
            with window.frame:
                builder._home_pose_widget = HomePoseWidget(tuner)
            self.assertEqual(len(builder._home_pose_widget._models), 0)
            playing[0] = True
            builder.on_render_step(None)
            builder._home_pose_widget.frame.collapsed = False
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            widget = builder._home_pose_widget
            self.assertEqual(len(widget._models), 2)
            self.assertAlmostEqual(widget._models[0].get_value_as_float(), np.rad2deg(0.3), places=4)
            self.assertAlmostEqual(widget._models[1].get_value_as_float(), np.rad2deg(-0.4), places=4)
            np.testing.assert_allclose(state.positions, [[0.3, -0.4]])
            tuner.store_home_pose()
            np.testing.assert_allclose(tuner._robot.GetAttribute("isaac:gainTuner:home:positions").Get(), [0.3, -0.4])
        finally:
            window.destroy()
