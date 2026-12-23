# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Add an application-owned button panel to the shared viewer."""

from __future__ import annotations

import argparse
import math
import time
from contextlib import ExitStack
from http import HTTPStatus
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Lock

from isaacsim.application.host import Access, Request, Router, ServiceError
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, StageRenderer
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"


class Counter:
    """Queue button actions for the example loop and publish its counter state."""

    def __init__(self) -> None:
        self._actions: Queue[str] = Queue(maxsize=64)
        self._lock = Lock()
        self._count = 0
        self._message = "Count: 0"

    def register_routes(self, router: Router) -> None:
        """Register session-scoped routes before starting the viewer.

        Args:
            router: HTTP router belonging to the viewer.
        """

        def submit(request: Request) -> dict[str, bool]:
            """Validate and queue a button action on the HTTP thread.

            Args:
                request: Authorized button action request.

            Returns:
                Confirmation that the action was queued.

            Raises:
                ServiceError: The action is unknown or the button queue is full.
            """
            body = request.json()
            if set(body) != {"action"} or body["action"] not in ("increment", "reset", "hello"):
                raise ServiceError(HTTPStatus.BAD_REQUEST, "invalid_action", "Unknown button action")
            try:
                self._actions.put_nowait(body["action"])
            except Full as error:
                raise ServiceError(HTTPStatus.TOO_MANY_REQUESTS, "busy", "Button queue is full") from error
            return {"queued": True}

        router.add("GET", "/example/state", lambda request: self.snapshot(), access=Access.SESSION)
        router.add("POST", "/example/action", submit, access=Access.COMMAND)

    def snapshot(self) -> dict[str, int | str]:
        """Return a consistent copy of the state for browser polling.

        Returns:
            Current count and display message.
        """
        with self._lock:
            return {"count": self._count, "message": self._message}

    def process_events(self) -> None:
        """Apply queued actions on the owning example thread."""
        for _ in range(self._actions.maxsize):
            try:
                action = self._actions.get_nowait()
            except Empty:
                break
            with self._lock:
                if action == "increment":
                    self._count += 1
                elif action == "reset":
                    self._count = 0
                self._message = (
                    f"Hello from Python! Count: {self._count}" if action == "hello" else f"Count: {self._count}"
                )


def main() -> None:
    """Display a cube and a custom panel with Python button callbacks."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--browser", action="store_true", help="Serve the viewer without launching Electron")
    parser.add_argument("--seconds", type=float, default=0, help="Stop after this many seconds; zero is unlimited")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--seconds must be finite and nonnegative")

    counter = Counter()
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        Cube.define(context, "/Cube", sizes=1.0)
        DomeLight.define(context, "/Light").set_intensities([1000.0])
        # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at PRODUCT_PATH.
        camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
        camera.get_render_products().set_resolutions([960, 540])
        # A wide field of view, so the cube fills the view from the navigation distance.
        camera.get_cameras().set_fields_of_view([60.0])
        context.finalize()
        config = RendererConfig()
        config.provider_config = GlConfig()
        config.render_products = [PRODUCT_PATH]
        config.gpu_presentation = not args.browser
        config.cpu_readback = args.browser
        renderer = StageRenderer(context.stage_id, config)
        cleanup.enter_context(renderer)
        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-3.7, 2.8, 1.9), target=(0, 0, 0)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Custom panel example",
                application_id="example-custom-panel",
                panels=["viewports", "controls"],
                layout={
                    "type": "split",
                    "direction": "horizontal",
                    "children": [
                        {"panel": "viewport:0", "size": 0.7},
                        {"panel": "controls", "size": 0.3},
                    ],
                },
                renderer=Path(__file__).with_name("renderer"),
                desktop=not args.browser,
            ),
        )
        counter.register_routes(viewer.router)
        cleanup.enter_context(viewer)
        print("Custom panel viewer ready.", flush=True)
        if args.browser:
            print(f"Open {viewer.url}", flush=True)
        started = time.monotonic()
        while viewer.control(interval=1 / 60):
            counter.process_events()
            if viewer.should_render():
                renderer.render()
            if args.seconds and time.monotonic() - started >= args.seconds:
                break


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
