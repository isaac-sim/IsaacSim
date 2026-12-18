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

"""Viewport camera menu integration for selecting an authored RenderProduct and RenderVar."""

from __future__ import annotations

import weakref
from typing import TYPE_CHECKING, Any

import carb
import carb.eventdispatcher
import carb.settings
import omni.ext
import omni.kit.app
import omni.ui as ui
from omni.kit.viewport.menubar.camera import get_instance
from omni.kit.viewport.menubar.core import ViewportMenuDelegate
from omni.kit.window.popup_dialog import MessageDialog
from pxr import Sdf, UsdRender

from . import routes
from .routes import clear_render_output, get_render_output, get_render_output_status, set_render_output

if TYPE_CHECKING:
    from omni.kit.widget.viewport.api import ViewportAPI
    from pxr import Usd


class Extension(omni.ext.IExt):
    """Adds a Products submenu to the viewport camera menu for displaying an authored RenderProduct's RenderVars."""

    def on_startup(self, ext_id: str) -> None:
        """Register the Products submenu and the per-update handler.

        Args:
            ext_id: Extension identifier.
        """
        self._pending = {}
        self._dialog = None
        self._menus = weakref.WeakSet()
        routes.changed_fns.append(self._refresh_menus)
        routes.failed_fns.append(self._show_message)
        get_instance().register_menu_item(self._build_menu, order=-95)
        self._update = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._tick,
            observer_name="Render output menu actions",
        )

    def on_shutdown(self) -> None:
        """Remove the Products submenu and return every viewport to camera view."""
        self._update = None
        self._pending.clear()
        routes.changed_fns.remove(self._refresh_menus)
        routes.failed_fns.remove(self._show_message)
        if get_instance():
            get_instance().deregister_menu_item(self._build_menu)
        routes.shutdown()
        if self._dialog:
            self._dialog.destroy()
            self._dialog = None

    def _build_menu(self, viewport_context: dict[str, Any], root: Any) -> None:
        menu = ui.Menu("Products", delegate=ViewportMenuDelegate())
        menu.set_on_build_fn(lambda: self._build_products(viewport_context))
        # Refresh this submenu on entry without rebuilding other camera controls.
        menu.set_mouse_hovered_fn(lambda hovered: menu.invalidate() if hovered and not menu.shown else None)
        self._menus.add(menu)

    def _refresh_menus(self, viewport: ViewportAPI) -> None:
        # Keep check marks and 'Return to camera view' current for script-driven changes too.
        for menu in list(self._menus):
            menu.invalidate()

    def _build_products(self, viewport_context: dict[str, Any]) -> None:
        viewport = viewport_context.get("viewport_api")
        stage = viewport.stage if viewport else None
        if not stage:
            ui.MenuItem("No open stage", enabled=False)
            return
        selected = get_render_output(viewport)
        if selected:
            ui.MenuItem("Return to camera view", triggered_fn=lambda: self._queue(viewport, stage, None))
            status = get_render_output_status(viewport)
            if status:
                ui.MenuItem(status, enabled=False)
        prefix = carb.settings.get_settings().get("/exts/omni.kit.hydra_texture/renderProduct/path/prefix")
        prefix = "OmniverseKit/HydraTextures/" if prefix is None else prefix
        # Hide products Kit owns: the viewports' own products and this extension's proxies.
        owned = [routes.PROXY_ROOT] + ([Sdf.Path("/Render/" + prefix.rstrip("/"))] if prefix else [])
        products = [
            prim
            for prim in stage.Traverse()
            if prim.IsA(UsdRender.Product) and not any(prim.GetPath().HasPrefix(root) for root in owned)
        ]
        for prim in sorted(products, key=lambda prim: str(prim.GetPath())):
            product = UsdRender.Product(prim)
            path = str(prim.GetPath())
            with ui.Menu(path, delegate=ViewportMenuDelegate()):
                targets = product.GetOrderedVarsRel().GetForwardedTargets()
                for target in targets:
                    var = UsdRender.Var.Get(stage, target)
                    ui.MenuItem(
                        target.name,
                        tooltip=str(target),
                        enabled=bool(var),
                        checkable=True,
                        checked=selected == (path, str(target)),
                        triggered_fn=lambda path=path, target=str(target): self._queue(viewport, stage, (path, target)),
                    )
                if not targets:
                    ui.MenuItem("No connected RenderVars", enabled=False)
        if not products:
            ui.MenuItem("No authored RenderProducts", enabled=False)

    def _queue(self, viewport: ViewportAPI, stage: Usd.Stage, output: tuple[str, str] | None) -> None:
        # Route changes rebuild UI; run after input dispatch and retain stage identity.
        self._pending[(viewport.usd_context_name, viewport.id)] = (viewport, stage, output)

    def _tick(self, event: carb.eventdispatcher.Event) -> None:
        actions, self._pending = self._pending, {}
        for viewport, stage, output in actions.values():
            try:
                if viewport.stage != stage:
                    continue
                if output:
                    set_render_output(viewport, *output)
                else:
                    clear_render_output(viewport)
            except ReferenceError:
                # The viewport can close after a menu click was queued.
                continue
            except (ValueError, RuntimeError) as error:
                self._show_message(viewport, str(error))
        routes.update()

    def _show_message(self, viewport: ViewportAPI, message: str) -> None:
        if self._dialog:
            self._dialog.destroy()
        self._dialog = MessageDialog(title="Render output", message=message, disable_cancel_button=True)
        self._dialog.show()
