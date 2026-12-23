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

"""Command-line parsing for the viewer host; imports no simulation module."""

from __future__ import annotations

import argparse
from pathlib import Path

from isaacsim.application.host import add_host_arguments

__all__ = [
    "APP_CLIENT_ROOT",
    "DEFAULT_PORT",
    "DEFAULT_SCENE",
    "client_roots_for_backend",
    "content_writes_enabled",
    "parse_arguments",
    "parse_resolution",
]

HOST_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCENE = HOST_ROOT / "scenes" / "falling_cube.usda"
APP_CLIENT_ROOT = HOST_ROOT.parent / "client" / "dist" / "renderer"
DEFAULT_PORT = 8214


def content_writes_enabled(arguments: argparse.Namespace) -> bool:
    """Return whether the content browser may write: by default with the Electron window, not in a browser.

    Args:
        arguments: Parsed command-line options.

    Returns:
        Whether the selected deployment permits content writes.
    """
    if arguments.read_only_content:
        return False
    return arguments.ui_backend == "native" or arguments.content_writes


def parse_resolution(text: str) -> tuple[int, int]:
    """Convert ``"1280x720"`` to a positive ``(width, height)``.

    Args:
        text: Two integers separated by ``x``.

    Returns:
        Width and height.

    Raises:
        ValueError: Malformed or non-positive.
    """
    width, separator, height = str(text).lower().partition("x")
    try:
        size = (int(width), int(height)) if separator else None
    except ValueError:
        size = None
    if size is None:
        raise ValueError(f"resolution must look like 1280x720, got {text!r}")
    if size[0] < 1 or size[1] < 1:
        raise ValueError(f"resolution must be positive, got {text!r}")
    return size


def client_roots_for_backend(backend: str) -> list[tuple[str, Path]]:
    """Return the client directories to serve: the shell at ``/`` and the app at ``/app/``, for ``web`` only.

    Args:
        backend: Client backend selected by the application.

    Returns:
        URL prefixes and client directories, or an empty list for a non-web backend.
    """
    if backend != "web":
        return []
    from isaacsim.application.client import renderer_directory

    return [("/app/", APP_CLIENT_ROOT), ("/", renderer_directory())]


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    """Parse the host arguments.

    Args:
        argv: Arguments without the program name.

    Returns:
        The parsed arguments.
    """
    parser = argparse.ArgumentParser(description="Serve a USD scene to the Isaac Sim Viewer client.")
    parser.add_argument(
        "--scene", default=str(DEFAULT_SCENE), help=f"USD scene to open (default: {DEFAULT_SCENE.name})."
    )
    parser.add_argument(
        "--renderer",
        choices=("full.rtx", "lite.vk", "lite.gl"),
        default="full.rtx",
        help="Rendering participant backend.",
    )
    parser.add_argument(
        "--preload-renderers",
        nargs="+",
        choices=("full.rtx", "lite.vk", "lite.gl"),
        default=[],
        help="Renderers every world opens besides --renderer, so switching a viewport to them does not reset the "
        "simulation.",
    )
    parser.add_argument(
        "--presentation",
        choices=("auto", "gpu", "http", "webrtc"),
        default="auto",
        help="auto uses local native textures/images or remote WebRTC; gpu probes native textures with image fallback; "
        "http uses images; "
        "webrtc uses NVENC H.264 or CPU VP8.",
    )
    parser.add_argument(
        "--image-codec",
        choices=("auto", "jpeg", "png"),
        default="auto",
        help="HTTP display codec; PNG preserves exact pixels and alpha.",
    )
    add_host_arguments(parser, default_port=DEFAULT_PORT)
    parser.add_argument("--self-test", action="store_true", help="Render a frame, answer a pick, then exit.")
    parser.add_argument(
        "--view-resolution", default="1280x720", metavar="WxH", help="Initial render size per viewport."
    )
    parser.add_argument(
        "--viewport-hz", type=float, default=60.0, help="Frame rate of rendering and stepping (default: 60)."
    )
    parser.add_argument("--read-only-content", action="store_true", help="Serve the content browser without writes.")
    parser.add_argument(
        "--content-writes",
        action="store_true",
        help="Offer content-browser writes with --ui-backend web too; they are off there by default.",
    )
    parser.add_argument("--read-only-stage", action="store_true", help="Serve the stage without property edits.")
    parser.add_argument(
        "--visualizer",
        action="append",
        default=[],
        metavar="NAME=URL",
        help="Register an existing local web visualizer, such as debug=http://127.0.0.1:8080 (repeatable).",
    )
    arguments = parser.parse_args(argv)
    from isaacsim.simulation import RationalRate

    try:
        arguments.viewport_rate = RationalRate.from_hz(arguments.viewport_hz)
    except ValueError as error:
        parser.error(f"--viewport-hz: {error}")
    del arguments.viewport_hz
    if arguments.read_only_content and arguments.content_writes:
        parser.error("--read-only-content and --content-writes contradict each other")
    try:
        arguments.view_resolution = parse_resolution(arguments.view_resolution)
    except ValueError as error:
        parser.error(str(error))
    if arguments.visualizer:
        from isaacsim.viewports.adapters import EmbeddedVisualizer

    visualizers = {}
    for entry in arguments.visualizer:
        name, separator, url = entry.partition("=")
        if not separator or not name.strip():
            parser.error("--visualizer requires NAME=http://127.0.0.1:PORT")
        if name in visualizers:
            parser.error(f"--visualizer: duplicate name {name!r}")
        try:
            EmbeddedVisualizer(url)
        except ValueError as error:
            parser.error(f"--visualizer: {error}")
        visualizers[name] = url
    arguments.visualizer = visualizers
    # The scene module imports the host framework, which argument parsing alone does not need.
    from sim_viewer.scene import available_renderers

    available = set(available_renderers())
    missing = sorted({arguments.renderer, *arguments.preload_renderers} - available)
    if missing:
        parser.error(
            f"{', '.join(missing)} is not installed; Linux x86-64, Linux aarch64 and Windows x86-64 library builds "
            "provide it unless configured without it"
        )
    return arguments
