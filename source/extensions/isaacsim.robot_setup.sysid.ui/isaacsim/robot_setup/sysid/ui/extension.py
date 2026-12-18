# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Extension entry point for the System Identification workflow window."""

from __future__ import annotations

import asyncio
import gc
import json

import carb.settings
import omni
import omni.kit.actions.core
import omni.kit.app
import omni.ui as ui
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

from .design_tokens import WINDOW_HEIGHT, WINDOW_WIDTH
from .ui_builder import UIBuilder

EXTENSION_TITLE = "System Identification"
_SESSION_SPEC_SETTING = "/exts/isaacsim.robot_setup.sysid.ui/sessionSpec"
_SESSION_STEP_SETTING = "/exts/isaacsim.robot_setup.sysid.ui/sessionStep"
_SESSION_PARAMETERS_SETTING = "/exts/isaacsim.robot_setup.sysid.ui/sessionParameters"
_WINDOW_VISIBLE_SETTING = "/exts/isaacsim.robot_setup.sysid.ui/windowVisible"


class Extension(omni.ext.IExt):
    """Open the System Identification workflow from Tools > Robotics > Asset Editors."""

    def on_startup(self, ext_id: str) -> None:
        """Create the workflow window, restore the saved session, and register the menu entry.

        The window opens only when it was visible before the extension was last shut down. Motion data is
        loaded again when the restored session names a telemetry source.

        Args:
            ext_id: Extension identifier provided by the extension manager.
        """
        self._ext_name = omni.ext.get_extension_name(ext_id)
        settings = carb.settings.get_settings()
        restore_window_visible = settings.get_as_bool(_WINDOW_VISIBLE_SETTING)
        self._center_task = None
        self._window_positioned = False
        self._hide_orphaned_windows(EXTENSION_TITLE)
        restored_spec, restored_step, restored_parameters = self._restore_session()
        self._builder = UIBuilder(restored_spec)
        self._builder.restore_progress(restored_step, restored_parameters)
        self._window = ui.Window(
            EXTENSION_TITLE,
            width=WINDOW_WIDTH,
            height=WINDOW_HEIGHT,
            visible=False,
            padding_x=0,
            padding_y=0,
        )
        self._window.set_visibility_changed_fn(self._on_visibility_changed)
        self._builder.set_rebuild_fn(self._window.frame.rebuild)
        self._window.frame.set_build_fn(self._builder.build_ui)
        self._window.frame.rebuild()

        registry = omni.kit.actions.core.get_action_registry()
        registry.register_action(
            self._ext_name,
            f"CreateUIExtension:{EXTENSION_TITLE}",
            self._toggle_window,
            description=f"Open {EXTENSION_TITLE}",
        )
        items = [
            MenuItemDescription(
                name=EXTENSION_TITLE,
                onclick_action=(self._ext_name, f"CreateUIExtension:{EXTENSION_TITLE}"),
                ticked_fn=lambda: self._window is not None and self._window.visible,
            )
        ]
        self._menu_items = [
            MenuItemDescription(
                name="Robotics",
                sub_menu=[MenuItemDescription(name="Asset Editors", sub_menu=items)],
            )
        ]
        add_menu_items(self._menu_items, "Tools")
        self._window.visible = restore_window_visible
        if restored_spec is not None and restored_spec.telemetry.source_path:
            self._builder._on_load_motion_data()

    @staticmethod
    def _restore_session() -> tuple[SysIdRunSpec | None, int, object]:
        """Restore this Isaac Sim session after an extension reload."""
        settings = carb.settings.get_settings()
        raw_spec = settings.get_as_string(_SESSION_SPEC_SETTING)
        try:
            active_step = int(settings.get(_SESSION_STEP_SETTING) or 0)
        except (TypeError, ValueError):
            active_step = 0
        if not raw_spec:
            return None, active_step, None
        try:
            spec = SysIdRunSpec.from_dict(json.loads(raw_spec))
        except (TypeError, ValueError, json.JSONDecodeError):
            return None, 0, None
        try:
            parameters = json.loads(settings.get_as_string(_SESSION_PARAMETERS_SETTING) or "null")
        except json.JSONDecodeError:
            parameters = None
        return spec, active_step, parameters

    def _save_session(self) -> None:
        """Keep configured inputs and selections in process-local settings."""
        builder = getattr(self, "_builder", None)
        if builder is None:
            return
        settings = carb.settings.get_settings()
        settings.set_string(
            _SESSION_SPEC_SETTING,
            json.dumps(builder.adapter.spec.to_dict()),
        )
        settings.set_int(_SESSION_STEP_SETTING, int(builder._active_step))
        settings.set_string(_SESSION_PARAMETERS_SETTING, json.dumps(builder.parameter_edits()))

    @staticmethod
    def _hide_orphaned_windows(title: str) -> None:
        """Hide stale same-title windows left by prior hot reloads."""
        for window in ui.Workspace.get_windows():
            if window.title == title:
                window.visible = False

    def on_shutdown(self) -> None:
        """Save the session, then remove the menu entry and action and destroy the window."""
        self._save_session()
        if self._center_task is not None:
            self._center_task.cancel()
            self._center_task = None
        if getattr(self, "_menu_items", None):
            remove_menu_items(self._menu_items, "Tools")
        if getattr(self, "_ext_name", ""):
            registry = omni.kit.actions.core.get_action_registry()
            registry.deregister_action(
                self._ext_name,
                f"CreateUIExtension:{EXTENSION_TITLE}",
            )
        if getattr(self, "_builder", None) is not None:
            self._builder.cleanup()
            self._builder = None
        if getattr(self, "_window", None) is not None:
            self._window.set_visibility_changed_fn(None)
            self._window.destroy()
            self._window = None
        gc.collect()

    def _toggle_window(self) -> None:
        """Show or hide the workflow from its menu entry, which carries a check mark while it is open."""
        if self._window is None:
            return
        visible = not self._window.visible
        self._window.visible = visible
        if visible:
            if hasattr(self._window, "focus"):
                self._window.focus()
        else:
            # Hiding from the menu does not always raise the visibility callback.
            self._builder.on_window_hidden()

    def _on_visibility_changed(self, visible: bool) -> None:
        """Save the window visibility, center the window on its first showing, and tell the builder when it hides."""
        carb.settings.get_settings().set_bool(
            _WINDOW_VISIBLE_SETTING,
            bool(visible),
        )
        if visible:
            if not self._window_positioned:
                self._window_positioned = True
                self._schedule_center()
        elif self._builder is not None:
            self._builder.on_window_hidden()

    def _schedule_center(self) -> None:
        """Start centering the window on the next update, replacing a centering task that is still pending."""
        if self._center_task is not None:
            self._center_task.cancel()
        self._center_task = asyncio.ensure_future(self._center_window())

    async def _center_window(self) -> None:
        """Fit the window height to the main window, center it, and give it focus."""
        await omni.kit.app.get_app().next_update_async()
        if self._window is None:
            return
        main_width = float(ui.Workspace.get_main_window_width())
        main_height = float(ui.Workspace.get_main_window_height())
        window_width = float(getattr(self._window.width, "value", self._window.width))
        usable_height = max(640.0, main_height - 48.0)
        window_height = usable_height
        self._window.height = window_height
        self._window.position_x = max(0.0, (main_width - window_width) * 0.5)
        self._window.position_y = max(0.0, (main_height - window_height) * 0.5)
        if hasattr(self._window, "focus"):
            self._window.focus()
        self._center_task = None
