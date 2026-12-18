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

"""Real widget callback tests for Layer Stack inline edits and opinion gestures."""

import asyncio
import hashlib
import tempfile
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import carb.input
import carb.logging
import omni.kit.app
import omni.kit.test
import omni.kit.ui_test.input
import omni.kit.ui_test.vec2
import omni.kit.undo
import omni.ui as ui
import omni.usd
from carb.eventdispatcher import Event, get_eventdispatcher
from isaacsim.asset.transformer.authoring import DestinationSite, inspect_prim, inspect_property
from isaacsim.asset.transformer.ui.authoring_inspector import LayerStackInspector
from pxr import Sdf, Usd, Vt


class TestInlineAuthoring(omni.kit.test.AsyncTestCase):
    """Exercise real cell callbacks with distinct composed and local USD values."""

    async def setUp(self) -> None:
        """Open a fresh file-backed layered stage and build its real widgets."""
        super().setUp()
        omni.kit.undo.clear_history()
        self.context = omni.usd.get_context()
        await self.context.new_stage_async()
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.interface_path = self.root / "robot.usda"
        self.destination_path = self.root / "destination.usda"
        self.source_path = self.root / "shared.usda"

        source = Usd.Stage.CreateNew(str(self.source_path))
        source_prim = source.DefinePrim("/Robot", "Xform")
        source_prim.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        source.GetRootLayer().Save()
        destination = Usd.Stage.CreateNew(str(self.destination_path))
        destination.DefinePrim("/Robot", "Xform")
        destination.GetRootLayer().Save()
        interface = Usd.Stage.CreateNew(str(self.interface_path))
        robot = interface.DefinePrim("/Robot", "Xform")
        robot.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).SetDocumentation("strong metadata")
        interface.DefinePrim("/Other", "Xform").CreateAttribute("other", Sdf.ValueTypeNames.Float).Set(7.0)
        interface.GetRootLayer().subLayerPaths = [self.destination_path.name, self.source_path.name]
        interface.GetRootLayer().Save()

        self.context.open_stage(str(self.interface_path))
        self.source_identifier = Sdf.Layer.FindOrOpen(str(self.source_path)).identifier
        self.destination_identifier = Sdf.Layer.FindOrOpen(str(self.destination_path)).identifier
        self.context.get_selection().set_selected_prim_paths(["/Robot"], False)
        self.inspector = LayerStackInspector()
        self.inspector.show(True)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Release windows, stages, temporary files and Kit undo history."""
        self.inspector.destroy()
        await self.context.new_stage_async()
        await omni.kit.app.get_app().next_update_async()
        omni.kit.undo.clear_history()
        self.temporary.cleanup()
        super().tearDown()

    def _widget(self, identifier: str) -> ui.Widget:
        """Find a constructed inspector widget by its stable identifier.

        Args:
            identifier: Cell or row identifier.

        Returns:
            Matching widget in the actual Kit tree.
        """
        pending = [self.inspector._window.frame]
        while pending:
            widget = pending.pop()
            if widget.identifier == identifier:
                return widget
            pending.extend(ui.Inspector.get_children(widget))
        self.fail(f"Widget {identifier!r} was not constructed")

    def _menu_widget(self, identifier: str, root: ui.Widget | None = None) -> ui.Widget:
        """Find an actual transient menu item by stable identifier.

        Args:
            identifier: Menu item identifier.
            root: Optional submenu to constrain the search.

        Returns:
            Matching menu widget.
        """
        pending = [root if root is not None else self.inspector._transfer_menu]
        while pending:
            widget = pending.pop()
            if widget.identifier == identifier:
                return widget
            pending.extend(ui.Inspector.get_children(widget))
        self.fail(f"Menu item {identifier!r} was not constructed")

    def _transfer_button(self, identifier: str) -> ui.Widget:
        """Find an action button in the live transfer preview.

        Args:
            identifier: Stable button identifier.

        Returns:
            Matching button widget.
        """
        self.assertIsNotNone(self.inspector._transfer_dialog)
        pending = [self.inspector._transfer_dialog.frame]
        while pending:
            widget = pending.pop()
            if widget.identifier == identifier:
                return widget
            pending.extend(ui.Inspector.get_children(widget))
        self.fail(f"Transfer button {identifier!r} was not constructed")

    def _transfer_labels(self) -> list[str]:
        """Read the actual labels in the live transfer review dialog.

        Returns:
            Visible review text from the modal widget tree.
        """
        self.assertIsNotNone(self.inspector._transfer_dialog)
        pending = [self.inspector._transfer_dialog.frame]
        labels = []
        while pending:
            widget = pending.pop()
            if isinstance(widget, ui.Label):
                labels.append(widget.text)
            pending.extend(ui.Inspector.get_children(widget))
        return labels

    @contextmanager
    def _capture_container_errors(self) -> Iterator[list[str]]:
        """Capture synchronous Kit errors around one real pointer action.

        Yields:
            Error messages emitted by Kit UI during the gesture and next draw.
        """
        messages = []

        def on_log_event(event: Event) -> None:
            if event["level"] >= carb.logging.LEVEL_WARN:
                messages.append(str(event["message"]))

        subscription = get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_ERROR_LOG_IMMEDIATE,
            on_event=on_log_event,
            observer_name="Layer Stack transfer event teardown test",
        )
        try:
            yield messages
        finally:
            del subscription

    async def _click_transfer_button(self, identifier: str) -> list[str]:
        """Click a real modal button and collect Kit UI errors through deferred teardown.

        Args:
            identifier: Stable transfer action button identifier.

        Returns:
            Kit error messages emitted during the action.
        """
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()
            button = self._transfer_button(identifier)
            if button.computed_content_width > 0 and button.computed_content_height > 0:
                break
        self.assertGreater(button.computed_content_width, 0)
        self.assertGreater(button.computed_content_height, 0)
        point = omni.kit.ui_test.vec2.Vec2(
            button.screen_position_x + button.computed_content_width / 2,
            button.screen_position_y + button.computed_content_height / 2,
        )
        with self._capture_container_errors() as messages:
            await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
            for _ in range(4):
                await omni.kit.app.get_app().next_update_async()
        return messages

    async def _populate_scroll_fixture(self) -> list[Sdf.Layer]:
        """Add enough authored properties and composition sites to scroll both tables.

        Returns:
            Anonymous layers kept alive through the test.
        """
        source = Sdf.Layer.Find(self.source_identifier)
        interface = self.context.get_stage().GetRootLayer()
        extras = []
        with Sdf.ChangeBlock():
            for index in range(40):
                attr = Sdf.AttributeSpec(
                    source.GetPrimAtPath("/Robot"), f"probe:field{index:03}", Sdf.ValueTypeNames.Float
                )
                attr.default = float(index)
            for index in range(18):
                layer = Sdf.Layer.CreateAnonymous(f"scroll{index:02}.usda")
                Sdf.CreatePrimInLayer(layer, "/Robot")
                extras.append(layer)
            interface.subLayerPaths = [
                self.destination_identifier,
                *(layer.identifier for layer in extras),
                self.source_identifier,
            ]
        for _ in range(6):
            await omni.kit.app.get_app().next_update_async()
        self.assertGreater(self._widget("property_table_scroll").scroll_y_max, 0)
        self.assertGreater(self._widget("layer_table_scroll").scroll_y_max, 0)
        return extras

    async def test_large_table_interactions_preserve_rows(self) -> None:
        """A 500-property, 50-layer view keeps stable rows during common actions."""
        source = Sdf.Layer.Find(self.source_identifier)
        interface = self.context.get_stage().GetRootLayer()
        extras = []
        with Sdf.ChangeBlock():
            for index in range(500):
                attribute = Sdf.AttributeSpec(
                    source.GetPrimAtPath("/Robot"), f"probe:large{index:03}", Sdf.ValueTypeNames.Float
                )
                attribute.default = float(index)
            large = Sdf.AttributeSpec(source.GetPrimAtPath("/Robot"), "probe:huge", Sdf.ValueTypeNames.Point3fArray)
            large.default = Vt.Vec3fArray([(1, 2, 3)] * 200000)
            for index in range(50):
                layer = Sdf.Layer.CreateAnonymous(f"perf{index:02}.usda")
                Sdf.CreatePrimInLayer(layer, "/Robot")
                extras.append(layer)
            interface.subLayerPaths = [
                self.destination_identifier,
                *(layer.identifier for layer in extras),
                self.source_identifier,
            ]
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        self.assertLess(len(self.inspector._cached_properties["probe:huge"].value_text), 240)
        row_before = self.inspector._layer_highlights[(self.source_identifier, "/Robot")]
        property_before = self.inspector._property_highlights["physics:mass"]
        start = time.perf_counter()
        self.inspector._choose_property("probe:large499")
        selection_callback = time.perf_counter() - start
        await omni.kit.app.get_app().next_update_async()
        selection_frame = time.perf_counter() - start
        selection_layer_replaced = (
            self.inspector._layer_highlights[(self.source_identifier, "/Robot")] is not row_before
        )
        start = time.perf_counter()
        self.inspector._choose_property("physics:mass")
        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector.discover_destination_sites",
            side_effect=AssertionError("Right-click must reuse the visible destination inventory"),
        ):
            self.inspector._show_value_context_menu(self.source_identifier, "/Robot.physics:mass")
        context_callback = time.perf_counter() - start
        await omni.kit.app.get_app().next_update_async()
        context_frame = time.perf_counter() - start
        context_property_replaced = self.inspector._property_highlights["physics:mass"] is not property_before
        self.inspector._close_context_menu()
        start = time.perf_counter()
        self.inspector._start_inline_edit("physics:mass", self.source_identifier, "/Robot")
        inline_callback = time.perf_counter() - start
        await omni.kit.app.get_app().next_update_async()
        inline_frame = time.perf_counter() - start
        print(
            "INSPECTOR_PERF "
            f"selection_callback={selection_callback:.4f} selection_frame={selection_frame:.4f} "
            f"context_callback={context_callback:.4f} context_frame={context_frame:.4f} "
            f"inline_callback={inline_callback:.4f} inline_frame={inline_frame:.4f} "
            f"layer_replaced={selection_layer_replaced} property_replaced={context_property_replaced}"
        )
        self.assertEqual(len(extras), 50)
        self.assertFalse(selection_layer_replaced)
        self.assertFalse(context_property_replaced)
        self.assertIs(self.inspector._property_highlights["physics:mass"], property_before)
        self.assertIs(self.inspector._layer_highlights[(self.source_identifier, "/Robot")], row_before)

    def _detail_id(self, layer_id: str) -> str:
        """Build the visible Detail cell identifier for the fixture site.

        Args:
            layer_id: Authored layer identifier.

        Returns:
            Stable Detail widget identifier.
        """
        digest = hashlib.sha256((layer_id + "/Robot").encode()).hexdigest()[:12]
        return "layer_detail_" + digest

    async def test_upper_value_uses_resolved_supplier_beneath_stronger_metadata(self) -> None:
        """Upper value double-click opens the value supplier, not a metadata-only spec."""
        stage = self.context.get_stage()
        property_state = inspect_property(stage, "/Robot", "physics:mass")
        self.assertEqual(property_state.value_layer_identifier, self.source_identifier)
        self.assertEqual(stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 1.0)
        identifier = "property_value_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]
        self._widget(identifier).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.assertEqual(
            self.inspector._inline_edit,
            ("property", "physics:mass", self.source_identifier, "/Robot"),
        )
        self.assertEqual(self.inspector._value.get_value_as_string(), "1.0")
        self.inspector._inline_key(int(carb.input.KeyboardInput.ESCAPE), 0, True)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        name_id = "property_name_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]
        self._widget(name_id).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.assertEqual(self.inspector._inline_edit[2], self.source_identifier)
        self.inspector._cancel_inline_edit()

    async def test_property_selection_and_inline_entry_update_layer_details(self) -> None:
        """Both selection and direct double-click entry show the chosen property's opinions."""
        source = Sdf.Layer.Find(self.source_identifier)
        extra = Sdf.AttributeSpec(source.GetPrimAtPath("/Robot"), "probe:value", Sdf.ValueTypeNames.Float)
        extra.default = 12.0
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()

        def detail_labels() -> list[str]:
            pending = [self.inspector._detail_frames[(self.source_identifier, "/Robot")]]
            labels = []
            while pending:
                widget = pending.pop()
                if isinstance(widget, ui.Label):
                    labels.append(widget.text)
                pending.extend(ui.Inspector.get_children(widget))
            return labels

        row = self.inspector._layer_highlights[(self.source_identifier, "/Robot")]
        for name, expected in (("physics:mass", "VALUE 1.0"), ("probe:value", "VALUE 12.0")):
            cell = self._widget("property_name_" + hashlib.sha256(name.encode()).hexdigest()[:12])
            point = omni.kit.ui_test.vec2.Vec2(cell.screen_position_x + 20, cell.screen_position_y + 10)
            await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            self.assertEqual(self.inspector._property_name, name)
            self.assertIn(expected, detail_labels())
            self.assertIs(self.inspector._layer_highlights[(self.source_identifier, "/Robot")], row)

        self._widget("property_name_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]).call_mouse_double_clicked_fn(
            0, 0, 0, 0
        )
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertIn("VALUE 1.0", detail_labels())
        self.assertTrue(self.inspector._property_highlights["physics:mass"].visible)
        self.assertFalse(self.inspector._property_highlights["probe:value"].visible)
        self.inspector._cancel_inline_edit()

    async def test_pointer_double_click_on_name_reaches_inline_editor(self) -> None:
        """A screen-coordinate double-click reaches the real name-cell callback."""
        name_id = "property_name_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]
        for _ in range(6):
            await omni.kit.app.get_app().next_update_async()
            cell = self._widget(name_id)
            if cell.computed_content_width > 0 and cell.computed_content_height > 0:
                break
        self.assertGreater(cell.computed_content_width, 0)
        self.assertGreater(cell.computed_content_height, 0)
        point = omni.kit.ui_test.vec2.Vec2(
            cell.screen_position_x + cell.computed_content_width / 2,
            cell.screen_position_y + cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, double=True, human_delay_speed=1)
        self.assertEqual(
            self.inspector._inline_edit,
            ("property", "physics:mass", self.source_identifier, "/Robot"),
        )
        self.inspector._cancel_inline_edit()

    async def _click_inline_button(self, identifier: str) -> None:
        """Deliver a real pointer click to a rendered inline editor control.

        Args:
            identifier: Apply or Cancel button identifier.
        """
        for _ in range(6):
            await omni.kit.app.get_app().next_update_async()
            button = self._widget(identifier)
            if button.computed_content_width > 0 and button.computed_content_height > 0:
                break
        self.assertGreater(button.computed_content_width, 0)
        point = omni.kit.ui_test.vec2.Vec2(
            button.screen_position_x + button.computed_content_width / 2,
            button.screen_position_y + button.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def _press_inline_key(self, key: carb.input.KeyboardInput) -> None:
        """Deliver a real key press and release to the focused editor.

        Args:
            key: Keyboard key to send.
        """
        # `_start_inline_edit` requests a frame rebuild; the field must exist
        # and receive its build-time keyboard focus before native input arrives.
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        field = self._widget("layer_stack_inline_detail")
        field_point = omni.kit.ui_test.vec2.Vec2(
            field.screen_position_x + field.computed_content_width / 2,
            field.screen_position_y + field.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(field_point, human_delay_speed=1)
        self.inspector._window.focus()
        field.focus_keyboard()
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.ui_test.input.emulate_keyboard_press(key, human_delay_speed=1)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def test_pointer_apply_and_cancel_upper_editor(self) -> None:
        """Pointer controls survive their parent row's selection press callback."""
        name = "property_value_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]
        self._widget(name).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.assertEqual(self.inspector._inline_edit[0], "property")
        self.inspector._value.set_value("6.0")
        await self._click_inline_button("inline_cancel_property")
        self.assertIsNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        await omni.kit.app.get_app().next_update_async()
        self._widget(name).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.inspector._value.set_value("6.0")
        await self._click_inline_button("inline_apply_property")
        self.assertIsNone(self.inspector._inline_edit, self.inspector._status)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 6.0)
        omni.kit.undo.undo()
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)

    async def test_pointer_apply_and_cancel_detail_editor(self) -> None:
        """Lower Detail editor controls do not start an opinion drag."""
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        cell = self._widget(self._detail_id(self.source_identifier))
        cell.call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.inspector._value.set_value("8.0")
        await self._click_inline_button("inline_cancel_detail")
        self.assertIsNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        await omni.kit.app.get_app().next_update_async()
        self._widget(self._detail_id(self.source_identifier)).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.inspector._value.set_value("8.0")
        await self._click_inline_button("inline_apply_detail")
        self.assertIsNone(self.inspector._inline_edit, self.inspector._status)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 8.0)
        self.assertIsNone(self.inspector._transfer_dialog)

    async def test_dragging_off_apply_button_does_not_commit(self) -> None:
        """A press inside Apply followed by a release outside leaves the draft intact."""
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        self._widget(self._detail_id(self.source_identifier)).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.inspector._value.set_value("12.0")
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        button = self._widget("inline_apply_detail")
        inside = omni.kit.ui_test.vec2.Vec2(
            button.screen_position_x + button.computed_content_width / 2,
            button.screen_position_y + button.computed_content_height / 2,
        )
        outside = omni.kit.ui_test.vec2.Vec2(button.screen_position_x - 35, inside.y)
        await omni.kit.ui_test.input.emulate_mouse_move(inside, human_delay_speed=1)
        await omni.kit.ui_test.input.emulate_mouse(carb.input.MouseEventType.LEFT_BUTTON_DOWN, inside)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.ui_test.input.emulate_mouse_move(outside, human_delay_speed=1)
        await omni.kit.ui_test.input.emulate_mouse(carb.input.MouseEventType.LEFT_BUTTON_UP, outside)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNotNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.inspector._cancel_inline_edit()

    async def _real_type_and_enter_without_focus_calls(self, cell_identifier: str, location: str) -> None:
        """Double-click, replace text, move pointer away, then press Enter.

        Args:
            cell_identifier: Visible value cell identifier to double-click.
            location: Property or Detail editor location.
        """
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        cell = self._widget(cell_identifier)
        point = omni.kit.ui_test.vec2.Vec2(
            cell.screen_position_x + cell.computed_content_width / 2,
            cell.screen_position_y + cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, double=True, human_delay_speed=1)
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNotNone(self.inspector._inline_edit, self.inspector._status)
        self.assertEqual(self.inspector._inline_edit[0], location)
        self.assertIsNotNone(self._widget("layer_stack_inline_" + location))
        await omni.kit.ui_test.input.emulate_keyboard_press(
            carb.input.KeyboardInput.A, carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL, human_delay_speed=1
        )
        await omni.kit.ui_test.input.emulate_char_press("13.0", delay_every_n_symbols=1, human_delay_speed=1)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertEqual(self.inspector._value.get_value_as_string(), "13.0")
        away = omni.kit.ui_test.vec2.Vec2(
            self.inspector._window.position_x + 15,
            self.inspector._window.position_y + 15,
        )
        await omni.kit.ui_test.input.emulate_mouse_move(away, human_delay_speed=1)
        await omni.kit.ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.ENTER, human_delay_speed=1)
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(self.inspector._inline_edit, self.inspector._status)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 13.0)
        omni.kit.undo.undo()

    async def test_real_enter_detail_without_manual_focus(self) -> None:
        """A physical Detail double-click and typed value commit after mouse leaves."""
        self.inspector._choose_property("physics:mass")
        await self._real_type_and_enter_without_focus_calls(self._detail_id(self.source_identifier), "detail")

    async def test_real_enter_upper_without_manual_focus(self) -> None:
        """A physical upper value double-click and typed value commit after mouse leaves."""
        identifier = "property_value_" + hashlib.sha256(b"physics:mass").hexdigest()[:12]
        await self._real_type_and_enter_without_focus_calls(identifier, "property")

    async def test_real_enter_docked_detail_without_manual_focus(self) -> None:
        """A docked Detail editor accepts typed value and Enter without test focus calls."""
        target = ui.Workspace.get_window("Viewport")
        self.assertIsNotNone(target)
        self.inspector._window.dock_in(target, ui.DockPosition.LEFT, 0.75)
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        self.inspector._choose_property("physics:mass")
        await self._real_type_and_enter_without_focus_calls(self._detail_id(self.source_identifier), "detail")

    async def test_enter_commits_and_escape_cancels_focused_editor(self) -> None:
        """Real keyboard events apply a draft on Enter and discard it on Escape."""
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        cell_id = self._detail_id(self.source_identifier)
        self._widget(cell_id).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.inspector._value.set_value("9.0")
        await self._press_inline_key(carb.input.KeyboardInput.ESCAPE)
        self.assertIsNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        await omni.kit.app.get_app().next_update_async()
        self._widget(cell_id).call_mouse_double_clicked_fn(0, 0, 0, 0)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        field = self._widget("layer_stack_inline_detail")
        self.inspector._window.focus()
        field.focus_keyboard()
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.ui_test.input.emulate_keyboard_press(
            carb.input.KeyboardInput.A, carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL, human_delay_speed=1
        )
        await omni.kit.ui_test.input.emulate_char_press("9.0", delay_every_n_symbols=1, human_delay_speed=1)
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        self.assertEqual(self.inspector._value.get_value_as_string(), "9.0")
        await self._press_inline_key(carb.input.KeyboardInput.ENTER)
        self.assertIsNone(self.inspector._inline_edit, self.inspector._status)
        self.assertEqual(
            Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default,
            9.0,
            f"inline={self.inspector._inline_edit} status={self.inspector._status} "
            f"focused={self.inspector._window.focused} exclusive={self.inspector._window.exclusive_keyboard}",
        )
        omni.kit.undo.undo()
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)

    async def test_detail_reads_masked_local_default_and_undoes_inline_commit(self) -> None:
        """The lower Detail cell edits its weak local value even when the root masks it."""
        stage = self.context.get_stage()
        stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").default = 5.0
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        self._widget(self._detail_id(self.source_identifier)).call_mouse_double_clicked_fn(0, 0, 0, 0)
        self.assertEqual(self.inspector._value.get_value_as_string(), "1.0")
        self.assertEqual(self.inspector._inline_edit[0], "detail")
        self.inspector._value.set_value("2.0")
        self.inspector._commit_inline_edit()
        self.assertIsNone(self.inspector._inline_edit)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        self.assertEqual(stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 5.0)
        omni.kit.undo.undo()
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)

    async def test_read_only_and_selection_change_cancel_inline_without_authorship(self) -> None:
        """A protected opinion and a changed selection cannot be committed inline."""
        source = Sdf.Layer.Find(self.source_identifier)
        source.SetPermissionToEdit(False)
        try:
            self.inspector._choose_property("physics:mass")
            await omni.kit.app.get_app().next_update_async()
            self._widget(self._detail_id(self.source_identifier)).call_mouse_double_clicked_fn(0, 0, 0, 0)
            self.assertIsNone(self.inspector._inline_edit)
            self.assertIn("Read only", self.inspector._status)
        finally:
            source.SetPermissionToEdit(True)
        self.inspector._start_inline_edit("physics:mass", self.source_identifier, "/Robot")
        self.assertIsNotNone(self.inspector._inline_edit)
        self.inspector._value.set_value("9.0")
        self.context.get_selection().set_selected_prim_paths(["/Other"], False)
        self.inspector.refresh()
        self.inspector._commit_inline_edit()
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)

    async def test_drag_preview_displays_masked_source_value(self) -> None:
        """The cursor preview identifies the local opinion, not the resolved value."""
        self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        self.inspector.refresh()
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        source_cell = self._widget(self._detail_id(self.source_identifier))
        preview = ui.Window("Drag preview test", width=340, height=70)
        try:
            for modifiers, mode in ((0, "Move"), (carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL, "Copy")):
                preview.frame.clear()
                source_cell.call_mouse_pressed_fn(0, 0, 0, modifiers)
                with preview.frame:
                    payload = source_cell.call_drag_fn()
                self.assertTrue(payload.startswith("isaacsim-opinion:"))
                pending = [preview.frame]
                labels = []
                while pending:
                    widget = pending.pop()
                    if isinstance(widget, ui.Label):
                        labels.append(widget.text)
                    pending.extend(ui.Inspector.get_children(widget))
                self.assertTrue(any(text.startswith(mode + " ") for text in labels), labels)
                self.assertIn("1.0", labels)
                self.assertNotIn("5.0", labels)
        finally:
            preview.destroy()

    async def test_drag_modes_and_right_chooser_plan_without_writing(self) -> None:
        """Real cell gestures only plan until a confirmed move or copy."""
        self.inspector._choose_property("physics:mass")
        await omni.kit.app.get_app().next_update_async()
        source = Sdf.Layer.Find(self.source_identifier)
        destination = Sdf.Layer.Find(self.destination_identifier)
        source_cell = self._widget(self._detail_id(self.source_identifier))
        source_cell.call_mouse_pressed_fn(0, 0, 0, 0)
        move_data = source_cell.call_drag_fn()
        self.assertTrue(
            self.inspector._accept_opinion_drop(
                SimpleNamespace(mime_data=move_data), self.destination_identifier, "/Robot"
            )
        )
        self.inspector._preview_opinion_drop(
            SimpleNamespace(mime_data=move_data), self.destination_identifier, "/Robot"
        )
        self.assertEqual(self.inspector._transfer_plan.mode, "move")
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertIsNotNone(source.GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._close_transfer()

        source_cell.call_mouse_pressed_fn(0, 0, 0, carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL)
        copy_data = source_cell.call_drag_fn()
        self.inspector._preview_opinion_drop(
            SimpleNamespace(mime_data=copy_data), self.destination_identifier, "/Robot"
        )
        self.assertEqual(self.inspector._transfer_plan.mode, "copy")
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._commit_transfer()
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        omni.kit.undo.undo()
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))

        for _ in range(6):
            await omni.kit.app.get_app().next_update_async()
            source_cell = self._widget(self._detail_id(self.source_identifier))
            target_row = self.inspector._drop_rows[(self.destination_identifier, "/Robot")]
            if target_row.computed_width > 0 and target_row.computed_height > 0:
                break
        self.assertGreater(target_row.computed_width, 0)
        self.assertGreater(target_row.computed_height, 0)
        source_point = (source_cell.screen_position_x + 2, source_cell.screen_position_y + 2)
        target_point = (target_row.screen_position_x + 2, target_row.screen_position_y + 2)
        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector._pointer_screen_pos",
            side_effect=(source_point, target_point),
        ):
            source_cell.call_mouse_pressed_fn(0, 0, 1, 0)
            target_row.call_mouse_released_fn(0, 0, 1, 0)
        self.assertIsNotNone(self.inspector._transfer_menu)
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        move_item = self._menu_widget("opinion_drop_move")
        copy_item = self._menu_widget("opinion_drop_copy")
        self.assertTrue(move_item.has_triggered_fn())
        self.assertTrue(copy_item.has_triggered_fn())
        copy_item.call_triggered_fn()
        self.assertEqual(self.inspector._transfer_plan.mode, "copy")
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._close_transfer()

        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector._pointer_screen_pos",
            side_effect=(source_point, source_point),
        ):
            source_cell.call_mouse_pressed_fn(0, 0, 1, 0)
            source_cell.call_mouse_released_fn(0, 0, 1, 0)
        self.assertIsNotNone(self.inspector._transfer_menu)
        context_digest = hashlib.sha256((self.destination_identifier + "/Robot").encode()).hexdigest()[:12]
        move_menu = self._menu_widget("opinion_context_move_menu")
        copy_menu = self._menu_widget("opinion_context_copy_menu")
        self.assertIsInstance(move_menu, ui.Menu)
        self.assertIsInstance(copy_menu, ui.Menu)
        context_move = self._menu_widget("opinion_context_move_" + context_digest, move_menu)
        context_copy = self._menu_widget("opinion_context_copy_" + context_digest, copy_menu)
        self.assertTrue(context_move.has_triggered_fn())
        self.assertTrue(context_copy.has_triggered_fn())
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        context_move.call_triggered_fn()
        self.assertEqual(self.inspector._transfer_plan.mode, "move")
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._close_transfer()

    async def test_collapsible_tables_and_divider_hover_survive_refresh(self) -> None:
        """Independent table headers shrink content and retain state across refresh."""
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        properties = self._widget("property_table_frame")
        layers = self._widget("layer_table_frame")
        splitter = self._widget("layer_splitter")
        hover = self._widget("layer_splitter_hover")
        self.assertIsInstance(properties, ui.CollapsableFrame)
        self.assertIsInstance(layers, ui.CollapsableFrame)
        self.assertFalse(properties.collapsed)
        self.assertFalse(layers.collapsed)
        expanded_property_height = properties.computed_height
        expanded_layer_height = layers.computed_height
        self.assertGreater(expanded_property_height, 0)
        self.assertGreater(expanded_layer_height, 0)
        self.assertFalse(hover.visible)
        splitter.call_mouse_hovered_fn(True)
        self.assertTrue(self.inspector._split_hover_strip.visible)
        splitter.call_mouse_hovered_fn(False)
        self.assertFalse(self.inspector._split_hover_strip.visible)

        properties.collapsed = True
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        properties = self._widget("property_table_frame")
        layers = self._widget("layer_table_frame")
        self.assertTrue(self.inspector._properties_collapsed)
        self.assertFalse(self.inspector._layers_collapsed)
        self.assertLess(properties.computed_height, expanded_property_height)
        self.assertGreaterEqual(
            layers.screen_position_y,
            properties.screen_position_y + properties.computed_height,
        )

        layers.collapsed = True
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertTrue(self.inspector._layers_collapsed)
        self.assertLess(self._widget("layer_table_frame").computed_height, expanded_layer_height)
        self.inspector.refresh()
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        self.assertTrue(self._widget("property_table_frame").collapsed)
        self.assertTrue(self._widget("layer_table_frame").collapsed)

    async def _real_left_drag_to(self, target_area: str, *, select_property: bool = True) -> None:
        """Drag one local opinion into a real destination widget.

        Args:
            target_area: Destination Detail cell or layer-label area.
            select_property: Whether to select the property before this gesture.
        """
        if select_property:
            self.inspector._choose_property("physics:mass")
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()
            source_cell = self._widget(self._detail_id(self.source_identifier))
            target_detail = self._widget(self._detail_id(self.destination_identifier))
            target_row = self.inspector._drop_rows[(self.destination_identifier, "/Robot")]
            if (
                source_cell.computed_content_width > 0
                and source_cell.computed_content_height > 0
                and target_detail.computed_content_width > 0
                and target_detail.computed_content_height > 0
                and target_row.computed_width > 0
                and target_row.computed_height > 0
            ):
                break
        self.assertGreater(source_cell.computed_content_width, 0)
        self.assertGreater(target_row.computed_width, 0)
        source_point = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        if target_area == "detail":
            target_point = omni.kit.ui_test.vec2.Vec2(
                target_detail.screen_position_x + target_detail.computed_content_width / 2,
                target_detail.screen_position_y + target_detail.computed_content_height / 2,
            )
        else:
            target_point = omni.kit.ui_test.vec2.Vec2(
                target_row.screen_position_x + 35,
                target_row.screen_position_y + target_row.computed_height / 2,
            )
        source = Sdf.Layer.Find(self.source_identifier)
        destination = Sdf.Layer.Find(self.destination_identifier)
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        await omni.kit.ui_test.input.emulate_mouse_drag_and_drop(source_point, target_point, human_delay_speed=1)
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
            if self.inspector._transfer_plan is not None:
                break
        self.assertIsNotNone(self.inspector._transfer_plan, self.inspector._status)
        self.assertEqual(self.inspector._transfer_plan.mode, "move")
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.inspector._close_transfer()

    async def test_real_pointer_drag_onto_detail_opens_move_preview(self) -> None:
        """A physical drag onto the opaque Detail cell reaches the drop callback."""
        await self._real_left_drag_to("detail")

    async def test_real_pointer_drag_onto_layer_label_opens_move_preview(self) -> None:
        """A physical drag onto the layer label reaches the row drop callback."""
        await self._real_left_drag_to("label")

    async def test_repeated_pointer_drag_after_cancel_uses_same_inspector(self) -> None:
        """Closing one preview restores focus for a second physical drag."""
        await self._real_left_drag_to("detail")
        # A new gesture must begin outside Kit's native double-click interval.
        await asyncio.sleep(0.7)
        await omni.kit.app.get_app().next_update_async()
        await self._real_left_drag_to("label", select_property=False)

    async def test_real_pointer_ctrl_drag_opens_copy_preview(self) -> None:
        """Holding Control during a physical left drag selects Copy without writing."""
        self.inspector._choose_property("physics:mass")
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()
            source_cell = self._widget(self._detail_id(self.source_identifier))
            target_detail = self._widget(self._detail_id(self.destination_identifier))
            if source_cell.computed_content_width > 0 and target_detail.computed_content_width > 0:
                break
        start = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        end = omni.kit.ui_test.vec2.Vec2(
            target_detail.screen_position_x + target_detail.computed_content_width / 2,
            target_detail.screen_position_y + target_detail.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_keyboard(
            carb.input.KeyboardEventType.KEY_PRESS,
            carb.input.KeyboardInput.LEFT_CONTROL,
            carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL,
        )
        try:
            await omni.kit.app.get_app().next_update_async()
            await omni.kit.ui_test.input.emulate_mouse_drag_and_drop(start, end, human_delay_speed=1)
        finally:
            await omni.kit.ui_test.input.emulate_keyboard(
                carb.input.KeyboardEventType.KEY_RELEASE,
                carb.input.KeyboardInput.LEFT_CONTROL,
                0,
            )
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
            if self.inspector._transfer_plan is not None:
                break
        self.assertIsNotNone(self.inspector._transfer_plan, self.inspector._status)
        self.assertEqual(self.inspector._transfer_plan.mode, "copy")
        self.assertIsNone(Sdf.Layer.Find(self.destination_identifier).GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._close_transfer()

    async def test_real_pointer_right_drag_opens_choice_menu(self) -> None:
        """A physical right drag reaches the chooser before any USD mutation."""
        self.inspector._choose_property("physics:mass")
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()
            source_cell = self._widget(self._detail_id(self.source_identifier))
            target_row = self.inspector._drop_rows[(self.destination_identifier, "/Robot")]
            if source_cell.computed_content_width > 0 and target_row.computed_width > 0:
                break
        start = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        end = omni.kit.ui_test.vec2.Vec2(
            target_row.screen_position_x + 35,
            target_row.screen_position_y + target_row.computed_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_drag_and_drop(start, end, right_click=True, human_delay_speed=1)
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
            if self.inspector._transfer_menu is not None:
                break
        self.assertIsNotNone(self.inspector._transfer_menu, self.inspector._status)
        self.assertTrue(self._menu_widget("opinion_drop_move").has_triggered_fn())
        self.assertTrue(self._menu_widget("opinion_drop_copy").has_triggered_fn())
        self.assertIsNone(Sdf.Layer.Find(self.destination_identifier).GetAttributeAtPath("/Robot.physics:mass"))
        self.inspector._close_context_menu()

    async def test_transfer_preview_is_invalidated_by_new_selection(self) -> None:
        """A reviewed transfer for Robot cannot commit after selecting Other."""
        self.inspector._choose_property("physics:mass")
        source = Sdf.Layer.Find(self.source_identifier)
        destination = Sdf.Layer.Find(self.destination_identifier)
        self.inspector._open_transfer_to(
            self.source_identifier, "/Robot.physics:mass", self.destination_identifier, "/Robot", "move"
        )
        self.assertIsNotNone(self.inspector._transfer_plan)
        self.context.get_selection().set_selected_prim_paths(["/Other"], False)
        self.inspector.refresh()
        self.assertIsNone(self.inspector._transfer_plan)
        self.inspector._commit_transfer()
        self.assertIsNone(destination.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)

    async def test_real_transfer_cancel_button_defers_window_destruction(self) -> None:
        """Cancel from a Kit click leaves opinions intact and destroys the modal safely."""
        self.inspector._choose_property("physics:mass")
        self.inspector._open_transfer_to(
            self.source_identifier, "/Robot.physics:mass", self.destination_identifier, "/Robot", "move"
        )
        self.assertIsNotNone(self.inspector._transfer_plan)
        messages = await self._click_transfer_button("transfer_cancel")
        self.assertIsNone(self.inspector._transfer_dialog)
        self.assertIsNone(self.inspector._transfer_plan)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertIsNone(Sdf.Layer.Find(self.destination_identifier).GetAttributeAtPath("/Robot.physics:mass"))
        self.assertFalse([message for message in messages if "Container::destroy" in message], messages)

    async def test_real_transfer_commit_button_defers_window_destruction(self) -> None:
        """Commit from a Kit click transfers once without destroying a drawn container."""
        self.inspector._choose_property("physics:mass")
        self.inspector._open_transfer_to(
            self.source_identifier, "/Robot.physics:mass", self.destination_identifier, "/Robot", "copy"
        )
        self.assertIsNotNone(self.inspector._transfer_plan)
        messages = await self._click_transfer_button("transfer_commit")
        self.assertIsNone(self.inspector._transfer_dialog)
        self.assertIsNone(self.inspector._transfer_plan)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertEqual(
            Sdf.Layer.Find(self.destination_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0
        )
        self.assertFalse([message for message in messages if "Container::destroy" in message], messages)
        omni.kit.undo.undo()
        self.assertIsNone(Sdf.Layer.Find(self.destination_identifier).GetAttributeAtPath("/Robot.physics:mass"))

    async def test_refresh_does_not_reinspect_selected_property(self) -> None:
        """One refresh shares the selected property's snapshot with its table row."""
        self.inspector._choose_property("physics:mass")
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector.inspect_property", wraps=inspect_property
        ) as inspected:
            self.inspector.refresh()
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
        mass_calls = [call for call in inspected.call_args_list if call.args[-1] == "physics:mass"]
        self.assertLessEqual(len(mass_calls), 1, mass_calls)

    async def test_stable_refresh_reuses_inspection_until_usd_notice(self) -> None:
        """Stable rows reuse snapshots; one property notice updates only that row."""
        self.inspector._choose_property("physics:mass")
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        property_snapshot = self.inspector._cached_properties["physics:mass"]
        self.assertIsNotNone(property_snapshot)
        with (
            patch("isaacsim.asset.transformer.ui.authoring_inspector.inspect_prim", wraps=inspect_prim) as prim_scan,
            patch(
                "isaacsim.asset.transformer.ui.authoring_inspector.inspect_property", wraps=inspect_property
            ) as prop_scan,
        ):
            for _ in range(3):
                self.inspector.refresh()
                await omni.kit.app.get_app().next_update_async()
            stable_prim_calls = prim_scan.call_count
            stable_mass_calls = sum(call.args[-1] == "physics:mass" for call in prop_scan.call_args_list)
            self.assertLessEqual(stable_prim_calls, 1)
            self.assertLessEqual(stable_mass_calls, 1)
            self.assertIs(self.inspector._cached_properties["physics:mass"], property_snapshot)
            row = self.inspector._property_rows["physics:mass"]

            source = Sdf.Layer.Find(self.source_identifier)
            source.GetAttributeAtPath("/Robot.physics:mass").default = 2.0
            for _ in range(8):
                await omni.kit.app.get_app().next_update_async()
                if sum(call.args[-1] == "physics:mass" for call in prop_scan.call_args_list) > stable_mass_calls:
                    break
            self.assertIs(self.inspector._property_rows["physics:mass"], row)
            self.assertLessEqual(prim_scan.call_count, stable_prim_calls + 1)
            self.assertIsNot(self.inspector._cached_properties["physics:mass"], property_snapshot)
            self.assertEqual(self.inspector._cached_properties["physics:mass"].value_text, "2.0")
            self.assertGreater(
                sum(call.args[-1] == "physics:mass" for call in prop_scan.call_args_list),
                stable_mass_calls,
            )

    async def test_unrelated_usd_notice_preserves_selected_tables(self) -> None:
        """An edit on a different branch does not rebuild selected prim rows."""
        self.inspector._choose_property("physics:mass")
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        property_row = self.inspector._property_rows["physics:mass"]
        layer_highlight = self.inspector._layer_highlights[(self.source_identifier, "/Robot")]
        cached_property = self.inspector._cached_properties["physics:mass"]
        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector.inspect_property", wraps=inspect_property
        ) as inspected:
            self.context.get_stage().GetRootLayer().GetAttributeAtPath("/Other.other").default = 8.0
            for _ in range(4):
                await omni.kit.app.get_app().next_update_async()
        self.assertIs(self.inspector._property_rows["physics:mass"], property_row)
        self.assertIs(self.inspector._layer_highlights[(self.source_identifier, "/Robot")], layer_highlight)
        self.assertIs(self.inspector._cached_properties["physics:mass"], cached_property)
        self.assertEqual(inspected.call_count, 0)

    async def test_pointer_selection_preserves_both_table_scroll_offsets(self) -> None:
        """Clicking either scrolled table retains both offsets through later frames."""
        extras = await self._populate_scroll_fixture()
        property_scroll = self._widget("property_table_scroll")
        layer_scroll = self._widget("layer_table_scroll")
        property_scroll.scroll_y = property_scroll.scroll_y_max
        layer_scroll.scroll_y = layer_scroll.scroll_y_max
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        property_before = property_scroll.scroll_y
        layer_before = layer_scroll.scroll_y
        self.assertGreater(property_before, 0)
        self.assertGreater(layer_before, 0)
        last_property = self._widget("property_name_" + hashlib.sha256(b"probe:field039").hexdigest()[:12])
        self.assertGreater(last_property.computed_content_height, 0)
        self.assertLess(
            last_property.screen_position_y + last_property.computed_content_height / 2,
            property_scroll.screen_position_y + property_scroll.computed_content_height,
        )
        point = omni.kit.ui_test.vec2.Vec2(
            last_property.screen_position_x + last_property.computed_content_width / 2,
            last_property.screen_position_y + last_property.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
        self.assertEqual(self.inspector._property_name, "probe:field039")
        self.assertTrue(self.inspector._property_highlights["probe:field039"].visible)
        await asyncio.sleep(0.7)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        property_scroll = self._widget("property_table_scroll")
        layer_scroll = self._widget("layer_table_scroll")
        self.assertAlmostEqual(property_scroll.scroll_y, property_before, delta=2)
        self.assertAlmostEqual(layer_scroll.scroll_y, layer_before, delta=2)

        destination_id = extras[-1].identifier
        row_id = "layer_" + hashlib.sha256((destination_id + "/Robot").encode()).hexdigest()[:12]
        destination_row = self._widget(row_id)
        self.assertGreater(destination_row.computed_content_height, 0)
        self.assertLess(
            destination_row.screen_position_y + destination_row.computed_content_height / 2,
            layer_scroll.screen_position_y + layer_scroll.computed_content_height,
        )
        point = omni.kit.ui_test.vec2.Vec2(
            destination_row.screen_position_x + 35,
            destination_row.screen_position_y + destination_row.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
        self.assertEqual(self.inspector._layer_identifier, destination_id)
        self.assertTrue(self.inspector._layer_highlights[(destination_id, "/Robot")].visible)
        await asyncio.sleep(0.7)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertAlmostEqual(self._widget("property_table_scroll").scroll_y, property_before, delta=2)
        self.assertAlmostEqual(self._widget("layer_table_scroll").scroll_y, layer_before, delta=2)

    async def test_pointer_clear_opinion_deletes_only_clicked_property_spec(self) -> None:
        """Right-click Clear deletes one whole local property spec and undoes."""
        source = Sdf.Layer.Find(self.source_identifier)
        destination = Sdf.Layer.Find(self.destination_identifier)
        source_spec = source.GetAttributeAtPath("/Robot.physics:mass")
        source_spec.SetInfo("documentation", "keep source metadata")
        destination_spec = Sdf.AttributeSpec(
            destination.GetPrimAtPath("/Robot"), "physics:mass", Sdf.ValueTypeNames.Float
        )
        destination_spec.default = 3.0
        self.inspector._choose_property("physics:mass")
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        source_cell = self._widget(self._detail_id(self.source_identifier))
        self.assertGreater(source_cell.computed_content_width, 0)
        point = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, right_click=True, human_delay_speed=1)
        self.assertIsNotNone(self.inspector._transfer_menu)
        clear = self._menu_widget("opinion_context_clear")
        self.assertTrue(clear.has_triggered_fn())
        clear.call_triggered_fn()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(source.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)
        self.assertEqual(
            self.context.get_stage().GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").GetInfo("documentation"),
            "strong metadata",
        )
        self.assertEqual(self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 3.0)
        omni.kit.undo.undo()
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertEqual(
            source.GetAttributeAtPath("/Robot.physics:mass").GetInfo("documentation"), "keep source metadata"
        )
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)

    async def test_pointer_clear_metadata_only_property_spec(self) -> None:
        """Clear removes a stronger metadata-only spec and reveals the weaker value."""
        self.inspector._choose_property("physics:mass")
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        root = self.context.get_stage().GetRootLayer()
        self.assertEqual(root.GetAttributeAtPath("/Robot.physics:mass").GetInfo("documentation"), "strong metadata")
        root_cell = self._widget(self._detail_id(root.identifier))
        point = omni.kit.ui_test.vec2.Vec2(
            root_cell.screen_position_x + root_cell.computed_content_width / 2,
            root_cell.screen_position_y + root_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, right_click=True, human_delay_speed=1)
        clear = self._menu_widget("opinion_context_clear")
        self.assertTrue(clear.enabled)
        clear.call_triggered_fn()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(root.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertEqual(self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 1.0)
        omni.kit.undo.undo()
        self.assertEqual(root.GetAttributeAtPath("/Robot.physics:mass").GetInfo("documentation"), "strong metadata")

    async def test_pointer_clear_then_author_in_empty_detail(self) -> None:
        """A cleared mapped site accepts a new typed opinion through its Detail cell."""
        self.inspector._choose_property("physics:mass")
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        root = self.context.get_stage().GetRootLayer()
        root_cell = self._widget(self._detail_id(root.identifier))
        point = omni.kit.ui_test.vec2.Vec2(
            root_cell.screen_position_x + root_cell.computed_content_width / 2,
            root_cell.screen_position_y + root_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, right_click=True, human_delay_speed=1)
        self._menu_widget("opinion_context_clear").call_triggered_fn()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(root.GetAttributeAtPath("/Robot.physics:mass"))
        await asyncio.sleep(0.7)
        root_cell = self._widget(self._detail_id(root.identifier))
        point = omni.kit.ui_test.vec2.Vec2(
            root_cell.screen_position_x + root_cell.computed_content_width / 2,
            root_cell.screen_position_y + root_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, double=True, human_delay_speed=1)
        self.assertEqual(
            self.inspector._inline_edit,
            ("detail", "physics:mass", root.identifier, "/Robot"),
        )
        self.assertEqual(self.inspector._value.get_value_as_string(), "1.0")
        self.inspector._value.set_value("2.0")
        await omni.kit.app.get_app().next_update_async()
        apply = self._widget("inline_apply_detail")
        apply_point = omni.kit.ui_test.vec2.Vec2(
            apply.screen_position_x + apply.computed_content_width / 2,
            apply.screen_position_y + apply.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(apply_point, human_delay_speed=1)
        self.assertIsNotNone(
            root.GetAttributeAtPath("/Robot.physics:mass"),
            f"status={self.inspector._status}; inline={self.inspector._inline_edit}",
        )
        self.assertEqual(root.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        omni.kit.undo.undo()
        self.assertIsNone(root.GetAttributeAtPath("/Robot.physics:mass"))

    async def test_pointer_clear_last_value_then_author_from_blank_detail(self) -> None:
        """A cleared last-value site opens a blank typed draft instead of read-only."""
        self.inspector._choose_property("physics:mass")
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        source = Sdf.Layer.Find(self.source_identifier)
        source_cell = self._widget(self._detail_id(source.identifier))
        source_point = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(source_point, right_click=True, human_delay_speed=1)
        self._menu_widget("opinion_context_clear").call_triggered_fn()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(source.GetAttributeAtPath("/Robot.physics:mass"))
        self.assertIsNone(self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get())
        await asyncio.sleep(0.7)
        source_cell = self._widget(self._detail_id(source.identifier))
        source_point = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(source_point, double=True, human_delay_speed=1)
        self.assertEqual(self.inspector._inline_edit, ("detail", "physics:mass", source.identifier, "/Robot"))
        self.assertEqual(self.inspector._value.get_value_as_string(), "")
        self.inspector._value.set_value("2.0")
        self.inspector._commit_inline_edit()
        self.assertEqual(source.GetAttributeAtPath("/Robot.physics:mass").default, 2.0)
        omni.kit.undo.undo()
        self.assertIsNone(source.GetAttributeAtPath("/Robot.physics:mass"))

    async def test_pointer_double_click_on_empty_mapped_destination_detail(self) -> None:
        """An active mapped destination with no prim spec shows a usable inline field."""
        empty_path = self.root / "empty.usda"
        empty = Sdf.Layer.CreateNew(str(empty_path))
        empty.Save()
        root = self.context.get_stage().GetRootLayer()
        root.subLayerPaths.insert(0, empty_path.name)
        self.inspector._choose_property("physics:mass")
        destination = DestinationSite(
            layer_identifier=empty.identifier,
            role="shared",
            composed_prim_path="/Robot",
            spec_prim_path="/Robot",
            state="active",
            editable=True,
            reason="",
            spec_property_path="/Robot.physics:mass",
        )
        with patch(
            "isaacsim.asset.transformer.ui.authoring_inspector.discover_destination_sites",
            return_value=(destination,),
        ):
            self.inspector.refresh()
            for _ in range(6):
                await omni.kit.app.get_app().next_update_async()
            digest = hashlib.sha256((empty.identifier + "/Robot").encode()).hexdigest()[:12]
            cell = self._widget("destination_detail_" + digest)
            self.assertGreater(cell.computed_content_width, 0)
            point = omni.kit.ui_test.vec2.Vec2(
                cell.screen_position_x + cell.computed_content_width / 2,
                cell.screen_position_y + cell.computed_content_height / 2,
            )
            await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, double=True, human_delay_speed=1)
            self.assertEqual(self.inspector._inline_edit, ("detail", "physics:mass", empty.identifier, "/Robot"))
            self.assertIsNotNone(self._widget("inline_apply_detail"))
            self.inspector._value.set_value("4.0")
            self.inspector._commit_inline_edit()
        self.assertEqual(empty.GetAttributeAtPath("/Robot.physics:mass").default, 4.0)
        omni.kit.undo.undo()
        self.assertIsNone(empty.GetAttributeAtPath("/Robot.physics:mass"))

    async def test_pointer_clear_then_copy_back_needs_no_override(self) -> None:
        """Copying into a cleared property site never requests destination override."""
        self.inspector._choose_property("physics:mass")
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        root = self.context.get_stage().GetRootLayer()
        root_cell = self._widget(self._detail_id(root.identifier))
        point = omni.kit.ui_test.vec2.Vec2(
            root_cell.screen_position_x + root_cell.computed_content_width / 2,
            root_cell.screen_position_y + root_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, right_click=True, human_delay_speed=1)
        self._menu_widget("opinion_context_clear").call_triggered_fn()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(root.GetAttributeAtPath("/Robot.physics:mass"))
        await asyncio.sleep(0.7)
        source_cell = self._widget(self._detail_id(self.source_identifier))
        source_point = omni.kit.ui_test.vec2.Vec2(
            source_cell.screen_position_x + source_cell.computed_content_width / 2,
            source_cell.screen_position_y + source_cell.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(source_point, right_click=True, human_delay_speed=1)
        digest = hashlib.sha256((root.identifier + "/Robot").encode()).hexdigest()[:12]
        self._menu_widget("opinion_context_copy_" + digest).call_triggered_fn()
        self.assertIsNotNone(self.inspector._transfer_plan)
        self.assertFalse(self.inspector._transfer_plan.destination_conflict)
        self.assertFalse(self.inspector._transfer_override_model.get_value_as_bool())
        self.assertTrue(self._transfer_button("transfer_commit").enabled)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        await self._click_transfer_button("transfer_commit")
        self.assertIsNotNone(
            root.GetAttributeAtPath("/Robot.physics:mass"),
            f"status={self.inspector._status}; dialog={self.inspector._transfer_dialog}",
        )
        self.assertEqual(root.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        omni.kit.undo.undo()
        self.assertIsNone(root.GetAttributeAtPath("/Robot.physics:mass"))

    async def test_pointer_transfer_requires_explicit_override_of_destination(self) -> None:
        """Review shows one selected mode and blocks a conflict until Override is checked."""
        destination = Sdf.Layer.Find(self.destination_identifier)
        destination_spec = Sdf.AttributeSpec(
            destination.GetPrimAtPath("/Robot"), "physics:mass", Sdf.ValueTypeNames.Float
        )
        destination_spec.default = 3.0
        self.inspector._choose_property("physics:mass")
        self.inspector._open_transfer_to(
            self.source_identifier, "/Robot.physics:mass", self.destination_identifier, "/Robot", "move"
        )
        self.assertTrue(self.inspector._transfer_plan.destination_conflict)
        self.assertFalse(self.inspector._transfer_plan.overwrite_existing)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        labels = self._transfer_labels()
        self.assertTrue(any("Source" in label and "/Robot.physics:mass" in label for label in labels), labels)
        self.assertTrue(any("Authored value" in label and "1.0" in label for label in labels), labels)
        self.assertTrue(self._transfer_button("transfer_mode_move").text.endswith("(selected)"))
        self.assertFalse(self._transfer_button("transfer_mode_copy").text.endswith("(selected)"))
        self.assertFalse(self._transfer_button("transfer_commit").enabled)
        self.assertFalse(self.inspector._transfer_override_model.get_value_as_bool())
        await self._click_transfer_button("transfer_commit")
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)
        self.assertIsNotNone(self.inspector._transfer_dialog)

        await self._click_transfer_button("transfer_mode_copy")
        self.assertEqual(self.inspector._transfer_plan.mode, "copy")
        self.assertFalse(self._transfer_button("transfer_mode_move").text.endswith("(selected)"))
        self.assertTrue(self._transfer_button("transfer_mode_copy").text.endswith("(selected)"))
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)
        await self._click_transfer_button("transfer_override_existing")
        self.assertTrue(self.inspector._transfer_override_model.get_value_as_bool())
        self.assertTrue(self.inspector._transfer_plan.overwrite_existing)
        self.assertTrue(self._transfer_button("transfer_commit").enabled)
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)
        messages = await self._click_transfer_button("transfer_commit")
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertEqual(Sdf.Layer.Find(self.source_identifier).GetAttributeAtPath("/Robot.physics:mass").default, 1.0)
        self.assertFalse([message for message in messages if "Container::destroy" in message], messages)
        omni.kit.undo.undo()
        self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 3.0)
