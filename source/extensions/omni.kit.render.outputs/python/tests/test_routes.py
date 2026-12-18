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

"""Tests for RenderProduct/RenderVar selection in the viewport."""

from __future__ import annotations

import asyncio
import ctypes
from pathlib import Path
from typing import TYPE_CHECKING, Any

import carb.eventdispatcher
import carb.settings
import omni.kit.app
import omni.kit.commands
import omni.kit.test
import omni.timeline
import omni.usd
from omni.kit.render.outputs import clear_render_output, get_render_output, get_render_output_status, set_render_output
from omni.kit.render.outputs.impl.routes import PROXY_ROOT
from omni.kit.ui_test import Vec2
from omni.kit.ui_test.input import emulate_mouse_move
from omni.kit.ui_test.query import MenuRef
from omni.kit.viewport.menubar.camera import get_instance as get_camera_menu
from omni.kit.viewport.utility import create_viewport_window, get_active_viewport
from omni.kit.widget.viewport.capture import ByteCapture, FileCapture
from pxr import Gf, Sdf, Usd, UsdGeom, UsdRender

if TYPE_CHECKING:
    from omni.kit.widget.viewport.api import ViewportAPI

DEMO = str(Path(__file__).parent / "data" / "demo.usda")
GRAY = "/Render/GrayscaleDemo"
SMALL = "/Render/SmallColor"


def _spec_text(layer: Sdf.Layer, path: str) -> str | None:
    """Serialize one prim spec, to prove a layer's opinions about it did not change.

    Args:
        layer: Layer holding the spec.
        path: Prim path of the spec.

    Returns:
        The spec exported as text, or None when the layer has no spec at that path.
    """
    spec = layer.GetPrimAtPath(path)
    if not spec:
        return None
    scratch = Sdf.Layer.CreateAnonymous()
    Sdf.CreatePrimInLayer(scratch, "/Copy")
    Sdf.CopySpec(layer, Sdf.Path(path), scratch, Sdf.Path("/Copy"))
    return scratch.ExportToString()


class TestRenderOutputs(omni.kit.test.AsyncTestCase):
    """Tests for selecting RenderProduct outputs in a viewport."""

    async def setUp(self) -> None:
        """Open the demo stage and wait for the viewport to render."""
        self._clock_update = None
        self._clock_stage_id = 0
        self._clock_stage = None
        if carb.settings.get_settings().get("/exts/omni.kit.render.outputs/tests/provideSimulationTime"):
            import usdrt

            def update_clock(event: carb.eventdispatcher.Event) -> None:
                stage_id = omni.usd.get_context().get_stage_id()
                if stage_id != self._clock_stage_id:
                    self._clock_stage_id = stage_id
                    self._clock_stage = None
                    if stage_id > 0:
                        self._clock_stage = usdrt.Usd.Stage.Attach(stage_id)
                if self._clock_stage:
                    # Fabric can discard transient prims when playback starts.
                    prim = self._clock_stage.DefinePrim("/ExternalSimulationTime", "")
                    clock_time = prim.CreateAttribute("omni:time", usdrt.Sdf.ValueTypeNames.Double, custom=True)
                    clock_time.Set(omni.timeline.get_timeline_interface().get_current_time())

            # Standalone Kit has no simulator to publish its clock into Fabric.
            self._clock_update = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
                on_event=update_clock,
                observer_name="Render output test simulation clock",
            )
        self.app = omni.kit.app.get_app()
        self.context = omni.usd.get_context()
        opened, error = await self.context.open_stage_async(DEMO)
        self.assertTrue(opened, error)
        self.stage = self.context.get_stage()
        self.viewport = get_active_viewport()
        await self.updates(30)
        await asyncio.wait_for(self.viewport.wait_for_rendered_frames(3), timeout=300)
        self.output_dir = Path(omni.kit.test.get_test_output_path())
        self.output_dir.mkdir(parents=True, exist_ok=True)

    async def tearDown(self) -> None:
        """Return the viewport to camera view and open a new stage."""
        clear_render_output(self.viewport)
        await self.updates(15)
        await self.context.new_stage_async()
        await self.updates(5)
        self._clock_update = self._clock_stage = None

    def skip_if_multitick(self, reason: str) -> None:
        """Skip the test when multi-tick rendering is enabled.

        Args:
            reason: Why the test is skipped.
        """
        if carb.settings.get_settings().get("/rtx/hydra/supportMultiTickRate"):
            self.skipTest(reason)

    async def updates(self, count: int = 20) -> None:
        """Wait for app updates.

        Args:
            count: Number of updates to wait for.
        """
        for _ in range(count):
            await self.app.next_update_async()

    async def settle(self, viewport: ViewportAPI | None = None, count: int = 30) -> None:
        """Wait for app updates, then for the viewport to render new frames.

        Args:
            viewport: Viewport to wait for. Defaults to the active viewport.
            count: Number of updates to wait for first.
        """
        await self.updates(count)
        await asyncio.wait_for((viewport or self.viewport).wait_for_rendered_frames(5), timeout=120)

    async def status(self, viewport: ViewportAPI, expected: str, count: int = 120) -> str:
        """Wait for the output status to contain the expected text ('' means no message).

        Args:
            viewport: Viewport to query.
            expected: Text the status must contain, or '' for no status message.
            count: Maximum number of updates to wait for.

        Returns:
            The last status message.
        """
        for _ in range(count):
            await self.app.next_update_async()
            message = get_render_output_status(viewport)
            if (expected in message) if expected else (message == ""):
                break
        return get_render_output_status(viewport)

    async def pixels(self, viewport: ViewportAPI, aov_name: str) -> tuple[int, int, bytes]:
        """Capture a delivered output.

        Args:
            viewport: Viewport to capture.
            aov_name: Name of the output to capture.

        Returns:
            The width, height and RGBA bytes of the output.
        """
        result = {}

        def on_capture(buffer: Any, size: int, width: int, height: int, fmt: Any) -> None:
            ctypes.pythonapi.PyCapsule_GetPointer.restype = ctypes.POINTER(ctypes.c_ubyte * size)
            ctypes.pythonapi.PyCapsule_GetPointer.argtypes = [ctypes.py_object, ctypes.c_char_p]
            result["data"] = (width, height, bytes(ctypes.pythonapi.PyCapsule_GetPointer(buffer, None).contents))

        capture = viewport.schedule_capture(ByteCapture(on_capture, aov_name=aov_name))
        await asyncio.wait_for(capture.wait_for_result(), timeout=60)
        return result["data"]

    @staticmethod
    def saturation(width: int, height: int, data: bytes) -> int:
        """Measure how colorful an RGBA image is.

        Args:
            width: Image width.
            height: Image height.
            data: RGBA bytes of the image.

        Returns:
            The largest channel spread over a sparse grid of pixels: about 0 for a grayscale image.
        """
        spread = 0
        for y in range(4, height - 4, 12):
            for x in range(4, width - 4, 12):
                r, g, b = data[(y * width + x) * 4 : (y * width + x) * 4 + 3]
                spread = max(spread, max(r, g, b) - min(r, g, b))
        return spread

    def authored(self) -> dict[str, str | None]:
        """Serialize the root layer's specs of the demo products and camera.

        Returns:
            Each prim path mapped to its spec text.
        """
        root = self.stage.GetRootLayer()
        return {path: _spec_text(root, path) for path in (GRAY, SMALL, "/World/Camera")}

    async def assert_no_proxies(self) -> None:
        """Assert that no proxy product or registration of one is left on the stage."""
        await self.updates(50)
        self.assertFalse(self.stage.GetPrimAtPath(PROXY_ROOT), "A proxy product was left on the stage")
        for layer in self.stage.GetLayerStack(includeSessionLayers=True):
            self.assertIsNone(layer.GetPrimAtPath(PROXY_ROOT), f"Proxy spec left in {layer.identifier}")
            render = layer.GetPrimAtPath("/Render")
            for child in (render.nameChildren if render else ()):
                products = child.relationships.get("products")
                for target in (products.targetPathList.GetAddedOrExplicitItems() if products else ()):
                    self.assertFalse(target.HasPrefix(PROXY_ROOT), f"{child.path} still lists {target}")

    async def test_select_outputs_preserves_authored_products(self) -> None:
        """Select outputs of two products and return to camera view without authoring onto them."""
        self.skip_if_multitick(
            "Intermittently renders a black frame after selecting an output with multi-tick rendering; not yet root-caused"
        )
        viewport, stage = self.viewport, self.stage
        before = self.authored()
        implicit = viewport.render_product_path
        camera_view_resolution = viewport.resolution
        self.assertIsNone(get_render_output(viewport))

        for product, var, resolution, gray in (
            (GRAY, "LdrGrayscale", (640, 360), True),
            (SMALL, "LdrColor", (320, 240), False),
            (GRAY, "LdrColor", (640, 360), False),
        ):
            var_path = f"{GRAY}/{var}"
            self.assertTrue(set_render_output(viewport, product, var_path))
            self.assertEqual(get_render_output(viewport), (product, var_path))
            await self.settle()
            self.assertEqual(viewport.display_render_var, var)
            self.assertEqual(tuple(viewport.resolution), resolution)
            self.assertEqual(viewport.camera_path, Sdf.Path("/World/Camera"))
            self.assertEqual(get_render_output_status(viewport), "")
            # The viewport renders a proxy; the authored product is not what Hydra is bound to.
            self.assertTrue(Sdf.Path(viewport.render_product_path).HasPrefix(PROXY_ROOT))
            width, height, data = await self.pixels(viewport, var)
            self.assertEqual((width, height), resolution)
            spread = self.saturation(width, height, data)
            if gray:
                self.assertLess(spread, 6, "The SPG grayscale kernel did not run")
            else:
                self.assertGreater(spread, 60, "Expected a color image")
            capture = viewport.schedule_capture(
                FileCapture(str(self.output_dir / f"{Sdf.Path(product).name}-{var}.png"), aov_name=var)
            )
            await asyncio.wait_for(capture.wait_for_result(), timeout=60)
            # Nothing was authored onto the products, in any layer.
            self.assertEqual(self.authored(), before)
            for path in (GRAY, SMALL):
                self.assertIsNone(stage.GetSessionLayer().GetPrimAtPath(path))

        self.assertTrue(clear_render_output(viewport))
        self.assertIsNone(get_render_output(viewport))
        await self.settle()
        self.assertEqual(viewport.render_product_path, implicit)
        self.assertEqual(viewport.display_render_var, "")
        self.assertEqual(tuple(viewport.resolution), tuple(camera_view_resolution))
        self.assertEqual(self.authored(), before)
        await self.assert_no_proxies()
        self.assertFalse(clear_render_output(viewport))
        print("RENDER_OUTPUT_SELECT_CHECKS_PASSED", flush=True)

    async def test_invalid_selection_keeps_current_view(self) -> None:
        """Reject invalid selections and keep the current view."""
        viewport, stage = self.viewport, self.stage
        implicit = viewport.render_product_path
        for product, var in (
            ("relative", f"{GRAY}/LdrColor"),
            ("/", f"{GRAY}/LdrColor"),
            (f"{GRAY}.resolution", f"{GRAY}/LdrColor"),
            (GRAY, "/MissingVar"),
            ("/MissingProduct", f"{GRAY}/LdrColor"),
            (SMALL, f"{GRAY}/LdrGrayscale"),
        ):
            with self.assertRaises(ValueError):
                set_render_output(viewport, product, var)
            self.assertIsNone(get_render_output(viewport))
            self.assertEqual(viewport.render_product_path, implicit)

        set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle()
        bound = viewport.render_product_path
        other = UsdRender.Var.Define(stage, "/Other/DuplicateColor")
        other.CreateSourceNameAttr("LdrColor")
        product = UsdRender.Product.Get(stage, GRAY)
        product.GetOrderedVarsRel().AddTarget(other.GetPath())
        with self.assertRaisesRegex(ValueError, "sourceName must be unique"):
            set_render_output(viewport, GRAY, f"{GRAY}/LdrColor")
        self.assertEqual(get_render_output(viewport), (GRAY, f"{GRAY}/LdrGrayscale"))
        self.assertEqual(viewport.render_product_path, bound)
        product.GetOrderedVarsRel().RemoveTarget(other.GetPath())
        print("RENDER_OUTPUT_INVALID_CHECKS_PASSED", flush=True)

    async def test_products_menu(self) -> None:
        """Select and leave an output through the camera menu's Products submenu."""
        viewport, stage = self.viewport, self.stage
        menu = get_camera_menu()._camera_menu
        menu_context = menu._CameraMenuContainer__menu_context[viewport.id]
        root_menu = menu_context.root_menu
        root_menu.show()
        await self.updates(3)
        products_menu = MenuRef(root_menu, "").find_menu("Products")
        self.assertIsNotNone(products_menu)
        product_menu = products_menu.find_menu(GRAY)
        self.assertIsNotNone(product_menu)
        self.assertIsNotNone(product_menu.find_menu("LdrGrayscale"))
        # Kit's own viewport product and this extension's proxies are not offered.
        self.assertIsNone(products_menu.find_menu(viewport.render_product_path))
        root_menu.hide()

        # Hovering the Products row must open the submenu, and entering it must
        # refresh the product list.
        UsdRender.Product.Define(stage, "/Render/MenuRefreshTest")
        await emulate_mouse_move(Vec2(800, 500))
        root_menu.show_at(30, 60)
        await self.updates(5)
        await emulate_mouse_move(products_menu.position + Vec2(80, 10))
        await self.updates(20)
        self.assertTrue(products_menu.widget.shown, "Hovering Products did not open the submenu")
        self.assertIsNotNone(products_menu.find_menu("/Render/MenuRefreshTest"))
        root_menu.hide()
        stage.RemovePrim("/Render/MenuRefreshTest")
        await self.updates(5)

        # Choosing an entry selects the output and labels the camera menu button.
        camera_label = menu_context.delegate.text
        root_menu.show()
        await self.updates(3)
        item = MenuRef(root_menu, "").find_menu("Products").find_menu(GRAY).find_menu("LdrGrayscale")
        item.widget.call_triggered_fn()
        root_menu.hide()
        await self.settle()
        self.assertEqual(get_render_output(viewport), (GRAY, f"{GRAY}/LdrGrayscale"))
        self.assertEqual(menu_context.delegate.text, "GrayscaleDemo/LdrGrayscale")
        root_menu.show()
        await self.updates(3)
        products_menu = MenuRef(root_menu, "").find_menu("Products")
        self.assertTrue(products_menu.find_menu(GRAY).find_menu("LdrGrayscale").widget.checked)
        self.assertIsNone(products_menu.find_menu(viewport.render_product_path))
        back = products_menu.find_menu("Return to camera view")
        self.assertIsNotNone(back)
        back.widget.call_triggered_fn()
        root_menu.hide()
        await self.settle()
        self.assertIsNone(get_render_output(viewport))
        self.assertEqual(menu_context.delegate.text, camera_label)
        print("RENDER_OUTPUT_MENU_CHECKS_PASSED", flush=True)

    async def test_window_resize_keeps_product_resolution(self) -> None:
        """Keep the product's resolution while the window resizes, and restore fitting afterwards."""
        stage = self.stage
        product = UsdRender.Product.Get(stage, SMALL)
        original = product.GetResolutionAttr().Get()
        for fit_mode in ("fill_frame", "expand_viewport"):
            window = create_viewport_window(f"Render output {fit_mode}", width=420, height=300)
            try:
                await self.updates(40)
                widget, viewport = window.viewport_widget, window.viewport_api
                widget.set_resolution((256, 192))
                setattr(widget, fit_mode, True)
                await self.updates(40)
                set_render_output(viewport, SMALL, f"{GRAY}/LdrColor")
                await self.updates(40)
                before = (window.frame.computed_width, window.frame.computed_height)
                window.width, window.height = 640, 460
                await self.updates(40)
                self.assertNotEqual((window.frame.computed_width, window.frame.computed_height), before)
                self.assertEqual(get_render_output(viewport), (SMALL, f"{GRAY}/LdrColor"))
                self.assertEqual(product.GetResolutionAttr().Get(), original)
                self.assertEqual(tuple(viewport.resolution), tuple(original))

                clear_render_output(viewport)
                await self.updates(40)
                self.assertTrue(getattr(widget, fit_mode), "Fitting was not restored")
                before = tuple(viewport.resolution)
                window.width, window.height = 500, 380
                await self.updates(40)
                self.assertNotEqual(tuple(viewport.resolution), before, "Camera-view fitting did not resume")
                self.assertEqual(product.GetResolutionAttr().Get(), original)
            finally:
                window.destroy()
            await self.updates(10)
        print("RENDER_OUTPUT_RESIZE_CHECKS_PASSED", flush=True)

    async def test_camera_pick_returns_to_camera_view(self) -> None:
        """Leave output mode when a camera is picked or the viewport is rebound by a script."""
        viewport, stage = self.viewport, self.stage
        before = self.authored()
        implicit = viewport.render_product_path
        other = UsdGeom.Camera.Define(stage, "/World/OtherCamera")
        UsdGeom.Xformable(other).AddTranslateOp().Set(Gf.Vec3d(100, 250, 600))
        before_camera = self.authored()
        set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle()
        # This is what the camera menu does when a camera is clicked.
        omni.kit.commands.execute("SetViewportCamera", camera_path="/World/OtherCamera", viewport_api=viewport)
        await self.settle()
        self.assertIsNone(get_render_output(viewport))
        self.assertEqual(viewport.render_product_path, implicit)
        self.assertEqual(viewport.camera_path, Sdf.Path("/World/OtherCamera"))
        # The authored product still points at its own camera.
        self.assertEqual(UsdRender.Product.Get(stage, GRAY).GetCameraRel().GetTargets(), [Sdf.Path("/World/Camera")])
        self.assertEqual(self.authored(), before_camera)
        self.assertEqual(
            {k: v for k, v in before.items() if k != "/World/Camera"},
            {k: v for k, v in self.authored().items() if k != "/World/Camera"},
        )
        await self.assert_no_proxies()

        # The legacy two-line API also leaves output mode cleanly.
        set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle()
        viewport.render_product_path = implicit
        await self.settle()
        self.assertIsNone(get_render_output(viewport))
        await self.assert_no_proxies()
        print("RENDER_OUTPUT_CAMERA_CHECKS_PASSED", flush=True)

    async def test_two_viewports_show_the_same_product(self) -> None:
        """Show outputs of the same product in two viewports independently."""
        self.skip_if_multitick(
            "Intermittently renders a black frame after selecting an output with multi-tick rendering; not yet root-caused"
        )
        viewport = self.viewport
        before = self.authored()
        window = create_viewport_window("Second render output", width=320, height=240)
        try:
            await self.updates(40)
            other = window.viewport_api
            set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
            set_render_output(other, GRAY, f"{GRAY}/LdrColor")
            await self.settle(viewport)
            await self.settle(other)
            self.assertNotEqual(viewport.render_product_path, other.render_product_path)
            self.assertLess(self.saturation(*await self.pixels(viewport, "LdrGrayscale")), 6)
            self.assertGreater(self.saturation(*await self.pixels(other, "LdrColor")), 60)
            for _ in range(2):
                clear_render_output(viewport)
                await self.settle(viewport)
                set_render_output(viewport, SMALL, f"{GRAY}/LdrColor")
                await self.settle(viewport)
                await self.settle(other)
                self.assertEqual(get_render_output(other), (GRAY, f"{GRAY}/LdrColor"))
                self.assertEqual(tuple(other.resolution), (640, 360))
                self.assertEqual(tuple(viewport.resolution), (320, 240))
            clear_render_output(other)
            clear_render_output(viewport)
            await self.updates(20)
        finally:
            window.destroy()
        await self.updates(20)
        self.assertEqual(self.authored(), before)
        await self.assert_no_proxies()
        print("RENDER_OUTPUT_TWO_VIEWPORT_CHECKS_PASSED", flush=True)

    async def test_live_edits_and_unsupported_formats(self) -> None:
        """Follow edits to the selected product and report outputs that cannot be displayed."""
        viewport, stage = self.viewport, self.stage
        product = UsdRender.Product.Get(stage, GRAY)
        set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle()
        # An authored resolution edit is followed.
        product.GetResolutionAttr().Set(Gf.Vec2i(400, 300))
        await self.settle()
        self.assertEqual(tuple(viewport.resolution), (400, 300))
        self.assertEqual(product.GetResolutionAttr().Get(), Gf.Vec2i(400, 300))
        self.assertLess(self.saturation(*await self.pixels(viewport, "LdrGrayscale")), 6)
        # A renamed renderer output is followed while the selection keeps its prim path.
        alias = UsdRender.Var.Define(stage, "/Other/Preview")
        alias.CreateSourceNameAttr("LdrColor")
        small = UsdRender.Product.Get(stage, SMALL)
        small.GetOrderedVarsRel().SetTargets([alias.GetPath()])
        set_render_output(viewport, SMALL, "/Other/Preview")
        await self.settle()
        self.assertEqual(viewport.display_render_var, "LdrColor")
        self.assertEqual(get_render_output(viewport), (SMALL, "/Other/Preview"))
        # Disconnecting the selected Var is reported rather than silently ignored.
        small.GetOrderedVarsRel().SetTargets([Sdf.Path(f"{GRAY}/LdrColor")])
        await self.updates(10)
        self.assertIn("connected", get_render_output_status(viewport))
        # Formats the viewport cannot convert are reported.
        set_render_output(viewport, GRAY, f"{GRAY}/HdrColor")
        await self.settle()
        self.assertIn("conversion", await self.status(viewport, "conversion"))
        set_render_output(viewport, GRAY, f"{GRAY}/LdrColor")
        await self.settle()
        self.assertEqual(get_render_output_status(viewport), "")
        print("RENDER_OUTPUT_LIVE_EDIT_CHECKS_PASSED", flush=True)

    async def test_closing_viewport_removes_proxy(self) -> None:
        """Remove the proxy of a viewport that is closed while it displays an output."""
        # Closing a viewport that displays an output hung the app once in a multi-tick GUI run; not yet understood.
        self.skip_if_multitick(
            "Closing a viewport that displays an output is not yet verified with multi-tick rendering"
        )
        before = self.authored()
        window = create_viewport_window("Closed render output", width=320, height=240)
        await self.updates(40)
        other = window.viewport_api
        set_render_output(other, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle(other)
        proxy = Sdf.Path(other.render_product_path)
        self.assertTrue(proxy.HasPrefix(PROXY_ROOT))
        window.destroy()
        window = other = None
        await self.updates(20)
        self.assertEqual(self.authored(), before)
        await self.assert_no_proxies()

    async def test_forwarded_relationships_in_weaker_layer(self) -> None:
        """Display a product whose relationships are forwarded from a weaker layer, without masking them."""
        settings = carb.settings.get_settings()
        save_path = "/app/hydra/renderSettings/saveUsdAttributes"
        previous = settings.get(save_path)
        try:
            for index, save_usd in enumerate((True, False)):
                settings.set(save_path, save_usd)
                if index:
                    opened, error = await self.context.open_stage_async(DEMO)
                    self.assertTrue(opened, error)
                    self.stage = self.context.get_stage()
                    await self.settle()
                await self._check_forwarded_relationships()
        finally:
            settings.set(save_path, previous)
        print("RENDER_OUTPUT_FORWARDING_CHECKS_PASSED", flush=True)

    async def _check_forwarded_relationships(self) -> None:
        viewport, stage = self.viewport, self.stage
        asset = Sdf.Layer.CreateAnonymous("forwarded-output.usda")
        stage.GetRootLayer().subLayerPaths.append(asset.identifier)
        with Usd.EditContext(stage, asset):
            choices = stage.DefinePrim("/OutputChoices")
            camera_choice = choices.CreateRelationship("camera")
            camera_choice.SetTargets(["/World/Camera"])
            vars_choice = choices.CreateRelationship("outputs")
            color = UsdRender.Var.Define(stage, "/OutputChoices/Color")
            color.CreateSourceNameAttr("LdrColor")
            vars_choice.SetTargets([color.GetPath()])
            product = UsdRender.Product.Define(stage, "/Render/ForwardedOutput")
            product.CreateCameraRel().SetTargets([camera_choice.GetPath()])
            product.CreateOrderedVarsRel().SetTargets([vars_choice.GetPath()])
            product.CreateResolutionAttr(Gf.Vec2i(320, 240))
        await self.updates(10)

        def assert_preserved() -> None:
            self.assertEqual(product.GetCameraRel().GetTargets(), [camera_choice.GetPath()])
            self.assertEqual(product.GetOrderedVarsRel().GetTargets(), [vars_choice.GetPath()])
            # No stronger layer may hold opinions that would mask the asset layer.
            for layer in (stage.GetRootLayer(), stage.GetSessionLayer()):
                self.assertIsNone(layer.GetPrimAtPath(product.GetPath()), layer.identifier)

        set_render_output(viewport, str(product.GetPath()), str(color.GetPath()))
        await self.settle()
        self.assertEqual(tuple(viewport.resolution), (320, 240))
        self.assertEqual(get_render_output_status(viewport), "")
        assert_preserved()
        # An edit in the weaker layer is still seen, because nothing stronger was authored.
        with Usd.EditContext(stage, asset):
            product.GetResolutionAttr().Set(Gf.Vec2i(400, 300))
        await self.settle()
        self.assertEqual(tuple(viewport.resolution), (400, 300))
        assert_preserved()
        # Incomplete or missing targets on the authored product must survive a selection.
        with Usd.EditContext(stage, asset):
            incomplete = UsdRender.Var.Define(stage, "/OutputChoices/Incomplete")
            incomplete.CreateSourceNameAttr("")
            targets = [color.GetPath(), incomplete.GetPath(), Sdf.Path("/OutputChoices/Missing")]
            vars_choice.SetTargets(targets)
        set_render_output(viewport, str(product.GetPath()), str(color.GetPath()))
        await self.settle()
        assert_preserved()
        self.assertEqual(vars_choice.GetTargets(), targets)
        clear_render_output(viewport)
        await self.settle()
        assert_preserved()
        self.assertEqual(vars_choice.GetTargets(), targets)

    async def test_stage_close_discards_selection(self) -> None:
        """Discard the selection when its stage closes."""
        viewport = self.viewport
        set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
        await self.settle()
        await self.context.close_stage_async()
        self.assertIsNone(get_render_output(viewport))
        await self.context.new_stage_async()
        await self.updates(20)
        self.assertIsNone(get_render_output(viewport))
        self.assertEqual(viewport.display_render_var, "")
        await asyncio.wait_for(viewport.wait_for_rendered_frames(3), timeout=120)
        self.assert_no_proxies_on(self.context.get_stage())
        print("RENDER_OUTPUT_STAGE_CLOSE_CHECKS_PASSED", flush=True)

    def assert_no_proxies_on(self, stage: Usd.Stage) -> None:
        """Assert that the stage has no proxy products.

        Args:
            stage: Stage to check.
        """
        self.assertFalse(stage.GetPrimAtPath(PROXY_ROOT))

    async def test_multitick_settings(self) -> None:
        """Only meaningful in the multitick configurations; documents what they enable."""
        settings = carb.settings.get_settings()
        if not settings.get("/exts/omni.kit.render.outputs/tests/provideSimulationTime"):
            return
        for path in (
            "/rtx/hydra/supportMultiTickRate",
            "/rtx/rendering/perSensorTickTlas",
            "/app/useFabricSceneDelegate",
        ):
            self.assertTrue(settings.get(path), path)

    async def test_selected_var_edits(self) -> None:
        """Follow edits to and removal of the selected RenderVar."""
        viewport, stage = self.viewport, self.stage
        alias = UsdRender.Var.Define(stage, "/Other/Preview")
        alias.CreateSourceNameAttr("LdrColor")
        small = UsdRender.Product.Get(stage, SMALL)
        small.GetOrderedVarsRel().SetTargets([alias.GetPath()])
        set_render_output(viewport, SMALL, str(alias.GetPath()))
        await self.settle()
        self.assertEqual(get_render_output_status(viewport), "")
        # Editing the selected Var's sourceName is followed; the selection keeps its prim path.
        alias.GetSourceNameAttr().Set("HdrColor")
        await self.settle()
        self.assertEqual(viewport.display_render_var, "HdrColor")
        self.assertEqual(get_render_output(viewport), (SMALL, "/Other/Preview"))
        self.assertIn("conversion", await self.status(viewport, "conversion"))
        # The raw output stays available to captures even though it is not display-converted.
        width, height, data = await self.pixels(viewport, "HdrColor")
        self.assertEqual((width, height), (320, 240))
        self.assertTrue(data)
        # Removing the selected Var is reported.
        stage.RemovePrim(alias.GetPath())
        await self.updates(15)
        self.assertTrue(get_render_output_status(viewport))
        clear_render_output(viewport)
        await self.settle()
        await self.assert_no_proxies()
        print("RENDER_OUTPUT_VAR_EDIT_CHECKS_PASSED", flush=True)

    async def test_explicit_resolution_does_not_edit_authored_product(self) -> None:
        """Keep the authored resolution when the viewport resolution is set explicitly."""
        product = UsdRender.Product.Get(self.stage, SMALL)
        original = product.GetResolutionAttr().Get()
        window = create_viewport_window("Render output explicit resolution", width=420, height=300)
        try:
            await self.updates(40)
            widget, viewport = window.viewport_widget, window.viewport_api
            set_render_output(viewport, SMALL, f"{GRAY}/LdrColor")
            await self.updates(40)
            widget.set_resolution((384, 256))
            await self.updates(40)
            # The proxy absorbs the edit; the authored product keeps its resolution.
            self.assertEqual(product.GetResolutionAttr().Get(), original)
            self.assertEqual(get_render_output(viewport), (SMALL, f"{GRAY}/LdrColor"))
            clear_render_output(viewport)
            await self.updates(40)
            self.assertEqual(product.GetResolutionAttr().Get(), original)
        finally:
            window.destroy()
        await self.updates(10)
        print("RENDER_OUTPUT_EXPLICIT_RESOLUTION_CHECKS_PASSED", flush=True)

    async def test_switching_under_playback(self) -> None:
        """Switch outputs while stopped, playing and stopped again."""
        self.skip_if_multitick(
            "Intermittently renders a black frame after selecting an output with multi-tick rendering; not yet root-caused"
        )
        viewport = self.viewport
        before = self.authored()
        timeline = omni.timeline.get_timeline_interface()
        choices = ((GRAY, "LdrGrayscale", True), (SMALL, "LdrColor", False), (GRAY, "LdrColor", False))

        async def color_spread(var: str) -> int:
            # With asynchronous rendering and a cold shader cache, the first frames after a
            # switch can still be blank. Allow a few more settle windows before judging color.
            spread = 0
            for _ in range(5):
                spread = self.saturation(*await self.pixels(viewport, var))
                if spread > 60:
                    break
                await self.settle()
            return spread

        try:
            for phase in ("stopped", "playing", "stopped-again"):
                if phase == "playing":
                    timeline.play()
                else:
                    timeline.stop()
                await self.updates(10)
                for product, var, gray in choices:
                    set_render_output(viewport, product, f"{GRAY}/{var}")
                    await self.settle()
                    self.assertEqual(get_render_output_status(viewport), "", phase)
                    if gray:
                        self.assertLess(self.saturation(*await self.pixels(viewport, var)), 6, phase)
                    else:
                        self.assertGreater(await color_spread(var), 60, phase)
                clear_render_output(viewport)
                await self.settle()
                self.assertGreater(await color_spread("LdrColor"), 60, phase)
        finally:
            timeline.stop()
        await self.updates(20)
        self.assertEqual(self.authored(), before)
        await self.assert_no_proxies()
        print("RENDER_OUTPUT_PLAYBACK_CHECKS_PASSED", flush=True)

    async def test_spg_product_needs_spg_extension(self) -> None:
        """Reject a sensor processing graph product while omni.rtx.spg is disabled."""
        viewport = self.viewport
        manager = self.app.get_extension_manager()
        implicit = viewport.render_product_path
        manager.set_extension_enabled_immediate("omni.rtx.spg", False)
        try:
            await self.updates(5)
            with self.assertRaisesRegex(ValueError, "omni.rtx.spg"):
                set_render_output(viewport, GRAY, f"{GRAY}/LdrGrayscale")
            self.assertIsNone(get_render_output(viewport))
            self.assertEqual(viewport.render_product_path, implicit)
            # A product without a processing graph is still available.
            set_render_output(viewport, SMALL, f"{GRAY}/LdrColor")
            await self.settle()
            self.assertEqual(tuple(viewport.resolution), (320, 240))
            clear_render_output(viewport)
            await self.settle()
        finally:
            manager.set_extension_enabled_immediate("omni.rtx.spg", True)
            await self.updates(5)
        print("RENDER_OUTPUT_SPG_GUARD_CHECKS_PASSED", flush=True)
