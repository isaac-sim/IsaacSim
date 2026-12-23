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

"""The viewer host: assembles the framework host for a scene and runs it."""

from __future__ import annotations

import argparse
import errno
import json
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

from isaacsim.application.host import AppHost, RendererMode
from isaacsim.viewports.adapters import EmbeddedVisualizer
from isaacsim.viewports.presentation import FrameEncoder
from sim_viewer.cli import client_roots_for_backend, content_writes_enabled
from sim_viewer.scene import (
    CAMERA_SCOPE,
    RENDER_SCOPE,
    available_renderer_modes,
    dynamic_viewport_spec,
    make_world_opener,
    read_scene_metadata,
)

__all__ = ["SELF_TEST_PASSED", "build_host", "run_self_test", "serve"]

#: Printed when the self-test passed; the examples runner's ``test`` action matches on it.
SELF_TEST_PASSED = "SIM_VIEWER_SELF_TEST_PASSED"


def build_host(arguments: argparse.Namespace, *, port: int | None = None) -> AppHost:
    """Create the host for parsed arguments.

    Args:
        arguments: Parsed command line.
        port: Port override.

    Returns:
        The host, not started.
    """
    scene = Path(arguments.scene).expanduser().resolve()
    metadata = read_scene_metadata(scene)
    specs = []
    modes = available_renderer_modes()
    # Each renderer offers one mode.
    first_modes: dict[str, RendererMode] = {}
    for mode in modes:
        first_modes.setdefault(mode.renderer, mode)
    host = AppHost(
        open_world=make_world_opener(
            specs,
            arguments.viewport_rate,
            device_frames=(
                arguments.presentation == "webrtc"
                or (arguments.presentation == "gpu" and sys.platform == "linux" and arguments.image_codec != "png")
                or (arguments.presentation == "auto" and arguments.image_codec != "png")
            ),
        ),
        scene=str(scene),
        viewports=specs,
        viewport_factory=lambda index: dynamic_viewport_spec(index, tuple(arguments.view_resolution)),
        encoder=FrameEncoder(arguments.image_codec),
        presentation=arguments.presentation,
        renderer_name=arguments.renderer,
        renderer_modes=modes,
        preload_renderer_modes=tuple(
            mode for renderer, mode in first_modes.items() if renderer in arguments.preload_renderers
        ),
        hidden_roots=(CAMERA_SCOPE, RENDER_SCOPE),
        world_up=metadata.up_vector,
        host=arguments.host,
        port=arguments.port if port is None else port,
        client_roots=client_roots_for_backend(arguments.ui_backend),
        content_writes=content_writes_enabled(arguments),
        stage_writes=not arguments.read_only_stage,
    )
    for name, url in arguments.visualizer.items():
        host.visualizers.register(name, lambda url=url: EmbeddedVisualizer(url), label=name, provider="embedded")
    return host


def serve(arguments: argparse.Namespace) -> int:
    """Open the scene and serve until interrupted or the time limit passes.

    Args:
        arguments: Parsed command line.

    Returns:
        Process exit status.

    Raises:
        OSError: The host cannot listen or serve for a reason other than the port already being in use.
    """
    scene = Path(arguments.scene).expanduser()
    if not scene.is_file():
        print(f"Scene not found: {scene}", file=sys.stderr, flush=True)
        return 2
    host = build_host(arguments)

    def announce() -> None:
        # Register PhysX while HTTP is available. A stop during registration can then
        # unwind before viewports start or the world opener begins composing the stage.
        import isaacsim.physics_engines.physx  # noqa: F401

        print(f"serving  {host.url}", flush=True)
        if arguments.ui_backend == "web":
            # The token in the page URL is what lets this page connect as the constructor.
            print(f"client   {host.url}/index.html?entry=index.js&token={host.token}", flush=True)
        print(f"scene    {scene.resolve()}", flush=True)
        print(f"verbs    {', '.join(host.inbox.verbs)}", flush=True)
        print("SERVICE_READY", flush=True)

    try:
        return host.serve(seconds=arguments.seconds, on_listening=announce)
    except OSError as error:
        if error.errno != errno.EADDRINUSE:
            raise
        print(f"{error.strerror}; another host may still be running (try --port 0).", flush=True)
        return 2


def _request(
    url: str, method: str = "GET", body: Any = None, timeout: float = 30.0
) -> tuple[int, dict[str, str], bytes]:
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return response.status, dict(response.headers), response.read()


def run_self_test(arguments: argparse.Namespace) -> int:
    """Open the scene headless, check a frame and a pick over HTTP, and exit.

    Args:
        arguments: Parsed command line; the port is chosen automatically.

    Returns:
        Process exit status; a failed check returns 1 instead of raising.
    """  # noqa: DOC501
    arguments.ui_backend = "web"
    host = build_host(arguments, port=0)
    try:
        host.start()
        base = host.url
        status, _, body = _request(f"{base}/health")
        if status != 200 or not json.loads(body)["ok"]:
            raise RuntimeError(f"health check failed (HTTP {status})")
        session = json.loads(_request(f"{base}/connect", "POST", {"role": "observer"})[2])["session_id"]
        pane = json.loads(
            _request(f"{base}/managed-viewports/open?session={session}", "POST", {"source": arguments.renderer})[2]
        )["id"]
        _request(
            f"{base}/managed-viewports/update?session={session}",
            "POST",
            {"id": pane, "visible": True, "width": 640, "height": 480},
        )
        deadline = time.monotonic() + 30
        while True:
            streams = json.loads(_request(f"{base}/capabilities?session={session}")[2])["view_streams"]
            if streams:
                stream = streams[0]["stream"]
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Client viewport did not become ready")
            time.sleep(0.05)
        status, headers, payload = _request(f"{base}/frame?id={stream}&timeout_s=10&session={session}")
        if status != 200 or not payload:
            raise RuntimeError(f"no frame was rendered (HTTP {status})")
        print(
            f"self-test: frame {headers.get('X-Frame-width')}x{headers.get('X-Frame-height')} "
            f"{headers.get('Content-Type')} {len(payload)} bytes",
            flush=True,
        )
        if arguments.renderer != "lite.gl":
            pick = json.loads(_request(f"{base}/pick?view=0&session={session}", "POST", {"x": 0.5, "y": 0.5})[2])
            print(f"self-test: pick answered with {[hit['prim_path'] for hit in pick['hits']]}", flush=True)
        state = json.loads(_request(f"{base}/state")[2])
        if state["failure"]:
            raise RuntimeError(f"the host reports a failure: {state['failure']}")
    except Exception as error:  # noqa: BLE001 - reported as the test result
        print(f"self-test: FAILED: {type(error).__name__}: {error}", flush=True)
        return 1
    finally:
        host.stop()
    print(SELF_TEST_PASSED, flush=True)
    return 0
