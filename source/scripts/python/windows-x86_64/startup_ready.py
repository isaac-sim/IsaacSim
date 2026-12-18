# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exit the windowed Windows startup test after Kit and the active viewport are ready."""

import asyncio

import carb
import omni.kit.app
from omni.kit.viewport.utility import get_active_viewport

_READY_TIMEOUT_SECONDS = 120


async def _quit_when_ready() -> None:
    """Fail the startup test if Kit or the viewport never becomes ready."""
    app = omni.kit.app.get_app()
    app_ready = viewport_ready = False
    try:
        async with asyncio.timeout(_READY_TIMEOUT_SECONDS):
            while True:
                await app.next_update_async()
                viewport = get_active_viewport()
                viewport_ready = viewport is not None and viewport.frame_info.get("viewport_handle") is not None
                app_ready = app.is_app_ready()
                if viewport_ready and app_ready:
                    break
    except TimeoutError:
        carb.log_error(
            f"Startup timed out after {_READY_TIMEOUT_SECONDS}s (app={app_ready}, viewport={viewport_ready})"
        )
        app.post_quit(1)
    except Exception as exc:
        carb.log_error(f"Startup readiness check failed: {exc}")
        app.post_quit(1)
    else:
        print("Startup test: viewport and Kit app ready", flush=True)
        app.post_quit(0)


_startup_task = asyncio.ensure_future(_quit_when_ready())
