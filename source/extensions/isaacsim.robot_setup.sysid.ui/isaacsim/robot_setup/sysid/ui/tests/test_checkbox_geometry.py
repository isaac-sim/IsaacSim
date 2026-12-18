# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Geometry checks for the shared painted-checkbox centering component."""

from pathlib import Path

import omni.kit.test
from isaacsim.robot_setup.sysid.ui.ui_components import (
    _checkbox_spacers,
)


class CheckboxGeometryTests(omni.kit.test.AsyncTestCase):
    async def test_raw_checkboxes_only_exist_in_shared_component(self) -> None:
        ui_root = Path(__file__).resolve().parents[1]
        raw_constructor = "ui." + "CheckBox("
        violations = [
            path.relative_to(ui_root).as_posix()
            for path in ui_root.glob("*.py")
            if path.name != "ui_components.py" and raw_constructor in path.read_text(encoding="utf-8")
        ]

        self.assertEqual(violations, [])

    async def test_form_checkbox_centers_the_painted_square(self) -> None:
        left, right, top, bottom = _checkbox_spacers(24, 24, 18)

        self.assertEqual(left + 18 + right, 24)
        self.assertEqual(top + 18 + bottom, 24)
        self.assertEqual(left + 7, 12)
        self.assertEqual(top + 7, 12)

    async def test_table_header_and_row_center_the_painted_square(self) -> None:
        for slot_width, row_height in ((30, 24), (30, 26)):
            left, right, top, bottom = _checkbox_spacers(
                slot_width,
                row_height,
                18,
                horizontal_compensation=2,
                vertical_compensation=2,
            )

            self.assertEqual(left + 18 + right, slot_width)
            self.assertEqual(top + 18 + bottom, row_height)
            # The painted 14 px square is anchored at the widget's top-left.
            self.assertEqual(left + 7, slot_width / 2)
            self.assertEqual(top + 7, row_height / 2)
