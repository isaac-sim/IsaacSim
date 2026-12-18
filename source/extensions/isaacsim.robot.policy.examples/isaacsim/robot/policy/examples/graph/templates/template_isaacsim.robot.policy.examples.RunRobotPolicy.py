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

"""Display planar velocity components with their physical meanings and units."""

from __future__ import annotations

import weakref
from typing import Any

import omni.ui as ui
from omni.graph.ui import OmniGraphPropertiesWidgetBuilder
from omni.kit.property.usd.usd_attribute_widget import UsdPropertyUiEntry


class _CommandBuilder(OmniGraphPropertiesWidgetBuilder):
    """Reuse OmniGraph's vector models and editing controls with named components."""

    @classmethod
    def create_float_drag_per_channel_with_labels_and_control(
        cls, models: list[Any], metadata: dict, labels: list, **kwargs: Any
    ) -> ui.VStack:
        """Build named velocity rows using the standard vector component models."""
        rows = ui.VStack(spacing=4)
        with rows:
            for index, (model, name) in enumerate(
                zip(models, ("X velocity (m/s)", "Y velocity (m/s)", "Yaw rate (rad/s)"))
            ):
                with ui.HStack(spacing=4):
                    label = ui.Label(name, width=125)
                    widget_kwargs = dict(kwargs, model=model, widget_comp_index=index)
                    with ui.ZStack():
                        field = ui.FloatDrag(**widget_kwargs)
                        overlay = cls.create_mixed_text_overlay(model, model)
                    cls.create_control_state(value_widget=field, mixed_overlay=overlay, label=label, **widget_kwargs)
        return rows


class CustomLayout:
    """Override only the command editor, preserving the standard node properties."""

    def __init__(self, compute_node_widget: Any) -> None:
        self.enable = True
        self._widget = weakref.proxy(compute_node_widget)
        _CommandBuilder.startup()

    def apply(self, props: list[UsdPropertyUiEntry]) -> list[UsdPropertyUiEntry]:
        """Use the named component editor for the existing command vector."""
        for prop in props:
            if prop.prop_name == "inputs:command":
                prop.build_fn = _CommandBuilder.build
        return self._widget.apply_default_layout(props)
