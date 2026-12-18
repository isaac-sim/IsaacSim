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

"""Unit conversion and rejected-edit feedback in the test-home panel."""

from __future__ import annotations

from unittest.mock import Mock, patch

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.gain_tuner.ui.home_pose_widget import HomePoseWidget


class TestHomePoseWidget(omni.kit.test.AsyncTestCase):
    """Check home editing at the UI/core boundary without requiring a viewport."""

    def _widget(self) -> HomePoseWidget:
        widget = object.__new__(HomePoseWidget)
        widget._tuner = Mock()
        widget._tuner.get_home_positions.side_effect = lambda: np.array([-0.4, 0.2])
        widget._scales = [180.0 / np.pi, 1.0]
        widget._models = [Mock(), Mock()]
        return widget

    async def test_angular_edit_converts_degrees_to_radians(self) -> None:
        """Use UI degrees for rotation while preserving the untouched linear DOF."""
        widget = self._widget()
        widget._edit_position(0, -32.7)
        positions = widget._tuner.set_home_positions.call_args.args[0]
        np.testing.assert_allclose(positions, [np.deg2rad(-32.7), 0.2])

    async def test_rejected_edit_restores_visible_capture_and_warns(self) -> None:
        """An invalid position must not remain visible as if it were accepted."""
        widget = self._widget()
        widget._tuner.set_home_positions.side_effect = ValueError("Outside joint limits")
        with patch("isaacsim.robot_setup.gain_tuner.ui.home_pose_widget.nm.post_notification") as notify:
            widget._edit_position(1, 100.0)
        widget._models[1].set_value.assert_called_with(0.2)
        self.assertIn("Outside joint limits", notify.call_args.args[0])

    async def test_failed_store_does_not_report_success(self) -> None:
        """An uneditable layer produces an error notice, not a successful-save message."""
        widget = self._widget()
        widget._tuner.store_home_pose.side_effect = ValueError("Root layer is not editable")
        with patch("isaacsim.robot_setup.gain_tuner.ui.home_pose_widget.nm.post_notification") as notify:
            widget._store()
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[0], "Root layer is not editable")

    async def test_apply_home_requires_live_physics_state(self) -> None:
        """Tell users to start simulation instead of reaching an invalid tensor."""
        widget = self._widget()
        widget._tuner.get_articulation.return_value.is_physics_tensor_entity_valid.return_value = False
        with patch("isaacsim.robot_setup.gain_tuner.ui.home_pose_widget.nm.post_notification") as notify:
            widget._apply_home()
        widget._tuner.stop_test.assert_not_called()
        self.assertIn("Start simulation", notify.call_args.args[0])
