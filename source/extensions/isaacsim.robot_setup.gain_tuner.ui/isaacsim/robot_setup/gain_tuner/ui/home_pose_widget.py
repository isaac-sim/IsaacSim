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

"""Explicit capture, editing, and USD storage for the Gain Tuner test home."""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
import omni.kit.notification_manager as nm
from isaacsim.robot_setup.gain_tuner import GainTuner
from omni import ui
from omni.physics.tensors import DofType
from pxr import Tf


class HomePoseWidget:
    """Display the positions each test sequence restores before collecting samples.

    Args:
        tuner: Initialized tuner bound to the selected articulation.
    """

    def __init__(self, tuner: GainTuner) -> None:
        self._tuner = tuner
        self._models: list[ui.AbstractValueModel] = []
        self._scales: list[float] = []
        self.frame = ui.CollapsableFrame("Test home positions", collapsed=True, height=0)
        self._build()

    @property
    def is_populated(self) -> bool:
        """Whether editable DOF fields have been built after the first capture."""
        return bool(self._models)

    def _build(self) -> None:
        tuner = self._tuner
        self._models.clear()
        self._scales.clear()
        with self.frame:  # noqa: SIM117
            with ui.VStack(spacing=4, height=0):
                ui.Label("Every sequence starts here at rest. Angular values are in degrees.", height=20)
                with ui.ScrollingFrame(height=110):  # noqa: SIM117
                    with ui.VStack(spacing=2, height=0):
                        positions = tuner.get_home_positions() if tuner.initialized else None
                        if positions is None:
                            ui.Label("Start simulation to initialize the test home.")
                            return
                        articulation = tuner.get_articulation()
                        for index, name in enumerate(articulation.dof_names):
                            rotation = tuner.get_dof_type(index) == DofType.Rotation
                            scale = 180.0 / np.pi if rotation else 1.0
                            self._scales.append(scale)
                            with ui.HStack(height=22):
                                ui.Label(name, tooltip=name)
                                ui.Label("deg" if rotation else "stage units", width=70)
                                field = ui.FloatField(width=100, precision=4)
                                field.model.set_value(float(positions[index] * scale))
                                self._models.append(field.model)
                                field.model.add_end_edit_fn(
                                    lambda model, i=index: self._edit_position(i, model.get_value_as_float())
                                )
                with ui.HStack(height=24, spacing=4):
                    ui.Button("Capture current", clicked_fn=lambda: self._perform(tuner.capture_home_pose))
                    ui.Button("Apply home", clicked_fn=self._apply_home)
                    ui.Button("Store in USD", clicked_fn=self._store)
                ui.Label("Store in USD, then File > Save to retain this test home after reopening.", height=20)

    def refresh(self) -> None:
        """Populate after initialization, or refresh values after an explicit action."""
        if not self._tuner.initialized:
            return
        positions = self._tuner.get_home_positions()
        if positions is not None and len(positions) and not self.is_populated:
            self.frame.set_build_fn(self._build)
            self.frame.rebuild()
        elif positions is not None:
            for index, model in enumerate(self._models):
                model.set_value(float(positions[index] * self._scales[index]))

    def _perform(self, action: Callable[[], None]) -> bool:
        try:
            action()
        except (ValueError, RuntimeError, Tf.ErrorException) as exc:
            nm.post_notification(str(exc), status=nm.NotificationStatus.WARNING, duration=6)
            self.refresh()
            return False
        self.refresh()
        return True

    def _edit_position(self, index: int, value: float) -> None:
        positions = self._tuner.get_home_positions()
        if positions is not None:
            positions[index] = value / self._scales[index]
            self._perform(lambda: self._tuner.set_home_positions(positions))

    def _apply_home(self) -> None:
        def apply() -> None:
            articulation = self._tuner.get_articulation()
            if articulation is None or not articulation.is_physics_tensor_entity_valid():
                raise ValueError("Start simulation before applying the test home")
            self._tuner.stop_test()

        self._perform(apply)

    def _store(self) -> None:
        if self._perform(self._tuner.store_home_pose):
            nm.post_notification(
                "Test home stored in the stage. Use File > Save to keep it after reopening.", duration=6
            )
