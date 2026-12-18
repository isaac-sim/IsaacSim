# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The state tile of a property control compares with, and resets to, the default rather than the shown value."""

from __future__ import annotations

import omni.kit.test
import omni.ui as ui
from isaacsim.robot_setup.sysid.ui.ui_components import (
    CheckProperty,
    ComboProperty,
    FloatProperty,
    IntProperty,
    RadioGroup,
    RadioProperty,
    StringProperty,
)

_OPTIONS = ("First", "Second", "Third")


class PropertyDefaultTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._window = ui.Window("sysid_property_defaults_test", width=600, height=400)
        self._changes: list[object] = []

    async def tearDown(self) -> None:
        self._window.destroy()
        self._window = None

    async def test_a_value_that_differs_from_the_default_is_shown_as_changed_and_resets_to_it(self) -> None:
        with self._window.frame:
            with ui.VStack():
                controls = {
                    "string": StringProperty(
                        "Path", "/World/custom", tooltip="", on_changed=self._changes.append, default="/World/default"
                    ),
                    "combo": ComboProperty(
                        "Engine", _OPTIONS, 2, tooltip="", on_changed=self._changes.append, default_index=0
                    ),
                    "int": IntProperty(
                        "Iterations",
                        77,
                        minimum=1,
                        maximum=100,
                        tooltip="",
                        on_changed=self._changes.append,
                        default=20,
                    ),
                    "float": FloatProperty("Weight", 0.25, tooltip="", on_changed=self._changes.append, default=1.0),
                    "check": CheckProperty("Enabled", False, tooltip="", on_changed=self._changes.append, default=True),
                    "radio": RadioProperty(
                        "Mode", _OPTIONS, 1, tooltip="", on_changed=self._changes.append, default_index=0
                    ),
                    "group": RadioGroup(
                        "Placement",
                        _OPTIONS,
                        2,
                        tooltip="",
                        on_changed=self._changes.append,
                        width=ui.Fraction(1),
                        default_index=1,
                    ),
                }

        # The controls show the current values, not the defaults.
        self.assertEqual(controls["string"].value, "/World/custom")
        self.assertEqual(controls["combo"].index, 2)
        self.assertEqual(controls["int"].value, 77)
        self.assertEqual(controls["float"].value, 0.25)
        self.assertFalse(controls["check"].value)
        self.assertEqual(controls["radio"].index, 1)
        self.assertEqual(controls["group"].index, 2)
        for name, control in controls.items():
            self.assertTrue(control.status.is_different_from_default(), name)

        for control in controls.values():
            control.status.set_default()

        self.assertEqual(controls["string"].value, "/World/default")
        self.assertEqual(controls["combo"].index, 0)
        self.assertEqual(controls["int"].value, 20)
        self.assertEqual(controls["float"].value, 1.0)
        self.assertTrue(controls["check"].value)
        self.assertEqual(controls["radio"].index, 0)
        self.assertEqual(controls["group"].index, 1)
        for name, control in controls.items():
            self.assertFalse(control.status.is_different_from_default(), name)
        # A reset is an edit: each control reported its default to its owner.
        self.assertEqual(self._changes, ["/World/default", "First", 20, 1.0, True, 0, 1])

    async def test_without_a_default_the_shown_value_is_the_default(self) -> None:
        with self._window.frame:
            with ui.VStack():
                number = IntProperty("Iterations", 77, minimum=1, maximum=100, tooltip="", on_changed=lambda _v: None)
                radio = RadioProperty("Mode", _OPTIONS, 2, tooltip="", on_changed=lambda _v: None)

        self.assertEqual(number.default, 77)
        self.assertFalse(number.status.is_different_from_default())
        self.assertEqual(radio.default_index, 2)
        self.assertEqual(radio.index, 2)
