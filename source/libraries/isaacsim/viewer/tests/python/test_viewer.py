# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise viewport registration, frame delivery and producer-thread navigation over HTTP."""

from __future__ import annotations

import json
import re
import sys
import threading
import time
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import MappingProxyType, SimpleNamespace
from typing import Any
from unittest.mock import patch
from urllib.parse import urljoin, urlsplit
from urllib.request import urlopen

import numpy as np
import pytest
from isaacsim.application.client import renderer_directory
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports.adapters import CallbackSource, CameraNavigation, RenderProductSource, Viewport
from isaacsim.viewports.manager import ViewportFrame, ViewportManager
from isaacsim_test import SIMULATION_STAGE_HEADER
from viewer_http import request, wait_for_frame, wait_until


class Output:
    """Synthetic image source that records capture and shutdown ownership."""

    def __init__(self) -> None:
        self.closed = False
        self.captures = []
        self.frame_id = 1
        self.demands = []

    def describe(self) -> dict:
        """Advertise CPU images.

        Returns:
            Image presentation metadata.
        """
        return {"type": "image", "memory": "cpu"}

    def set_demand(self, **demand: object) -> None:
        """Accept demand without resizing the deterministic fixture.

        Args:
            **demand: Requested image dimensions and visibility.
        """
        self.demands.append(demand)

    def close(self) -> None:
        """Record provider shutdown."""
        self.closed = True

    def read_frame(self) -> ViewportFrame:
        """Capture a deterministic image.

        Returns:
            Retained RGBA pixels and producer sequence.
        """
        self.captures.append(threading.get_ident())
        return ViewportFrame(
            pixels=np.full((3, 4, 4), 255, dtype=np.uint8),
            frame_id=self.frame_id,
            time_ns=10,
        )


@pytest.fixture
def output() -> Output:
    """Provide a synthetic image source for viewports that viewers register.

    Returns:
        Synthetic image source.
    """
    return Output()


def open_pane(viewer: Viewer, *, author: bool = True, source: str = "test") -> tuple[str, str]:
    """Connect a client and open an image subscription.

    Args:
        viewer: Running viewer.
        author: Whether to authenticate with constructor rights.
        source: Source identifier of the viewport to display.

    Returns:
        Session and pane identifiers.
    """
    from urllib.parse import parse_qs

    token = parse_qs(urlsplit(viewer.url).query)["token"][0]
    _, session, _ = request(
        viewer,
        "/connect",
        {"role": "constructor" if author else "observer", "token": token},
    )
    owner = session["session_id"]
    _, pane, _ = request(viewer, f"/managed-viewports/open?session={owner}", {"source": source})
    identifier = pane["id"]
    request(
        viewer,
        f"/managed-viewports/update?session={owner}",
        {"id": identifier, "visible": True, "width": 4, "height": 3},
    )
    # The open schedules the provider's first pass, which makes the pane "ready". Later demand changes never reset it.
    deadline = time.monotonic() + 3
    while viewer.manager.state(identifier, owner=owner)["phase"] != "ready":
        assert time.monotonic() < deadline
        time.sleep(0.005)
    return owner, identifier


#: Context shared by the synthetic viewports, so one viewer accepts several of them.
CONTEXT = SimpleNamespace(name="synthetic context")


class FakeViewport:
    """Real viewport over a synthetic frame source, whose visibility and publication a test can set.

    Args:
        real: Real viewport whose registration, navigation, camera flushing and outputs the viewer uses.
    """

    def __init__(self, real: Viewport) -> None:
        self._real = real
        self.capture_id = 0
        self._visible: bool | None = None

    def __getattr__(self, name: str) -> Any:
        """Forward the rest of the viewport protocol to the real viewport."""
        return getattr(self._real, name)

    def read_publication(self, *, context: Any = None) -> tuple[int, int]:
        """Report the synthetic publication identity.

        Args:
            context: Active simulation view, unused by the synthetic source.

        Returns:
            Generation and capture id.
        """
        return 1, self.capture_id

    @property
    def visible(self) -> bool:
        """Whether a pane displays this source, unless a test forces the value."""
        return self._real.visible if self._visible is None else self._visible

    @visible.setter
    def visible(self, value: bool) -> None:
        self._visible = value


def bind_viewport(
    backend: Output,
    source: str = "test",
    writer: Any = None,
    *,
    navigation: CameraNavigation | None = None,
    on_click: Any = None,
    context: Any = CONTEXT,
) -> FakeViewport:
    """Show a synthetic image source through a real viewport over a one-output product.

    Args:
        backend: Synthetic image source.
        source: Synthetic source identity.
        writer: Optional test camera writer.
        navigation: Explicit navigation configuration, matching the real viewport API.
        on_click: Optional click-ray callback, with a fixed synthetic lens.
        context: Context of the viewport; viewports of one viewer share it.

    Returns:
        Synthetic viewport that a viewer registers.
    """
    # Keep the real viewport navigation/coalescing with a synthetic frame source and pose sink.
    with patch("isaacsim.viewports.adapters.impl.sources.ContextOutput"):
        # A product with one color output whose camera is the navigated one.
        attributes = {"camera": [[navigation.path if navigation else "/Camera"]], "orderedVars": [["/Color"]]}
        attributes |= {"sourceName": ["LdrColor"], "sourceType": ["raw"], "dataType": ["color4f"]}
        real = Viewport(
            RenderProductSource(
                SimpleNamespace(read=lambda path, name: attributes[name]), "/Product", render_var="/Color"
            ),
            navigation=navigation,
            source_id=source,
            label="Test image",
        )
    real._on_click, real._lens = on_click, (0.5, 0.75)
    # The product was read above; frames now come from the backend, and the viewer compares the shared context.
    real.source._open = lambda: backend
    real.source._context = context
    if writer is not None:
        real.source._write_camera = lambda path, matrix, *, context=None: (
            writer(matrix) if context is None else writer(matrix, context=context)
        )
    return FakeViewport(real)


def test_custom_routes_require_command_access(output: Output) -> None:
    """Serve a registered route and enforce the viewer host's session roles.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.application.host import Access

    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False))
    viewer.router.add(
        "POST",
        "/example/button",
        lambda request: {"clicked": True},
        access=Access.COMMAND,
    )
    with viewer:
        assert request(viewer, "/example/button", {})[0] == 401
        owner, _ = open_pane(viewer)
        assert request(viewer, f"/example/button?session={owner}", {})[:2] == (
            200,
            {"clicked": True},
        )
        observer, _ = open_pane(viewer, author=False)
        assert request(viewer, f"/example/button?session={observer}", {})[0] == 403
        _, operator, _ = request(viewer, "/connect", {"role": "operator"})
        assert request(viewer, f"/example/button?session={operator['session_id']}", {})[:2] == (200, {"clicked": True})


def test_raw_router_defaults_and_static_fallback(output: Output) -> None:
    """Confirm public defaults and that explicit routes precede client asset fallback.

    Args:
        output: Synthetic image source.
    """
    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False))
    viewer.router.add("GET", "/example/public", lambda request: {"public": True})
    with viewer:
        assert request(viewer, "/example/public")[:2] == (200, {"public": True})
        assert request(viewer, "/viewer.js")[0] == 200
        assert request(viewer, "/app/index.js")[0] == 200
        viewer.router.add("GET", "/app/", lambda request: {"shadowed": True}, prefix=True)
        viewer.router.add("GET", "/viewer.js", lambda request: {"shadowed": True}, prefix=True)
        assert request(viewer, "/app/index.js")[:2] == (200, {"shadowed": True})
        assert request(viewer, "/viewer.js")[:2] == (200, {"shadowed": True})


def test_custom_javascript_uses_installed_sdk(output: Output, tmp_path: Path) -> None:
    """Serve application JavaScript with the installed SDK and its browser import map.

    Args:
        output: Synthetic image source.
        tmp_path: Application directory outside the installed client package.
    """
    entry = """import { startViewer } from '@isaacsim/application/renderer';
await startViewer({ panels: [{ id: 'controls', title: 'Controls',
  mount(element) { element.textContent = 'Custom controls'; },
}] });
"""
    (tmp_path / "index.js").write_bytes(entry.encode("utf-8"))
    with Viewer(
        bind_viewport(output),
        ViewerConfig(panels=["viewports", "controls"], renderer=tmp_path, desktop=False),
    ) as viewer:
        status, html, _ = request(viewer, "/")
        assert status == 200
        import_map = re.search(rb'<script type="importmap">([^<]+)</script>', html)
        assert import_map is not None
        sdk_url = json.loads(import_map[1])["imports"]["@isaacsim/application/renderer"]
        sdk_path = urlsplit(urljoin(viewer.url, sdk_url)).path
        status, sdk, headers = request(viewer, sdk_path)
        assert status == 200
        assert "javascript" in headers["Content-Type"]
        assert sdk == (renderer_directory() / "index.js").read_bytes()
        assert request(viewer, "/app/index.js")[:2] == (200, entry.encode())
        status, configuration, _ = request(viewer, "/viewer/config")
        assert status == 200
        assert configuration["panels"] == ["viewports", "controls"]


def test_slow_consumers_do_not_trigger_repeated_encoding(output: Output) -> None:
    """Retain each pane's last image until it asks for another, sharing encoded images.

    Args:
        output: Synthetic image source.
    """
    backend = output
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        key = (owner, pane)
        wait_until(lambda: key in viewer._frames._frames)
        first = viewer._frames._frames[key][1]
        backend.frame_id = 6
        other_owner, other_pane = open_pane(viewer)
        other_key = (other_owner, other_pane)
        wait_until(lambda: other_key in viewer._frames._frames)
        assert viewer._frames._frames[key][1] is first
        second = viewer._frames._frames[other_key][1]
        assert second is not first
        assert request(viewer, f"/managed-frame?session={owner}&id={pane}")[0] == 200
        wait_until(lambda: viewer._frames._frames[key][1] is second)
        assert all(identifier != threading.get_ident() for identifier in backend.captures)


@pytest.mark.parametrize("codec", ["auto", "jpeg", "png"])
def test_frame_ack_and_close_stop_the_owned_manager(output: Output, codec: str) -> None:
    """Acknowledge frames, then stop the viewer's manager and unregister its viewport on close.

    Args:
        output: Synthetic image source.
        codec: HTTP image codec.
    """
    backend = output
    viewport = bind_viewport(backend)
    with Viewer(viewport, ViewerConfig(desktop=False, image_codec=codec)) as viewer:
        manager = viewer.manager
        assert viewport.manager is manager
        # An external frame consumer subscribes through the viewer's manager.
        other = manager.open("test", owner="external")["id"]
        manager.update(other, owner="external", visible=True, width=4, height=3)
        owner, pane = open_pane(viewer)
        assert not viewer.ready
        viewer.control()
        status, image, headers = wait_for_frame(viewer, owner, pane)
        assert status == 200
        content_type = headers["Content-Type"]
        assert content_type == ("image/jpeg" if codec == "auto" else f"image/{codec}")
        assert image.startswith(b"\x89PNG\r\n\x1a\n" if content_type == "image/png" else b"\xff\xd8")
        assert backend.captures and threading.get_ident() not in backend.captures
        backend.frame_id += 1
        viewer.control()
        # The frame can advance between drawing and acknowledging the offered image.
        request(
            viewer,
            f"/managed-frame/presented?session={owner}",
            {"id": pane, "capture": headers["X-Frame-capture"]},
        )
        assert viewer.ready
        outsider, _ = open_pane(viewer, author=False)
        assert request(viewer, f"/managed-frame?session={outsider}&id={pane}")[0] == 404
    assert not manager.sources()
    assert not manager.states(owner=owner) and not manager.states(owner="external")
    assert viewport.manager is None and not viewport.visible
    # Closing the subscriptions releases the provider; the producer itself keeps running.
    wait_until(lambda: backend.closed)
    assert not viewer.control()


@pytest.mark.parametrize("codec", ["auto", "jpeg", "png"])
def test_codec_controls_video_without_disabling_native(output: Output, codec: str) -> None:
    """Explicit PNG disables video while native presentation remains available.

    Args:
        output: Synthetic image source.
        codec: HTTP image codec.
    """
    from isaacsim.viewer.impl import viewer as implementation

    with patch.object(implementation, "ManagedFrames", wraps=implementation.ManagedFrames) as frames:
        with Viewer(bind_viewport(output), ViewerConfig(desktop=False, image_codec=codec)) as viewer:
            assert frames.call_args.kwargs["video"] is (codec != "png")
            assert frames.call_args.kwargs["image_codec"] == codec
            assert viewer._frames._gpu.presenter is not None
            if codec == "png":
                assert viewer._frames._gpu.video is None


def test_close_retries_a_host_that_failed_to_stop(output: Output) -> None:
    """A manager that did not drain is stopped again by the next close, and only then are viewports released.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    viewer = Viewer(viewport, ViewerConfig(desktop=False)).start()
    host_stop = viewer._host.stop
    attempts = []

    def stop() -> None:
        attempts.append(True)
        if len(attempts) == 1:
            host_stop()
            raise RuntimeError("Viewport provider connections did not finish closing")
        host_stop()

    viewer._host.stop = stop
    with pytest.raises(RuntimeError, match="did not finish closing"):
        viewer.close()
    # The viewport stays with this viewer until its manager is known to have drained.
    assert viewport.manager is viewer.manager
    viewer.close()
    assert len(attempts) == 2
    assert viewport.manager is None
    viewer.close()
    assert len(attempts) == 2


def test_close_during_an_exception_retries_an_undrained_manager(output: Output) -> None:
    """While an exception propagates the host only logs an undrained manager, and a later close still drains it.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    viewer = Viewer(viewport, ViewerConfig(desktop=False))
    manager = viewer.manager
    waits = []

    class Undrained:
        """Forward to the real manager, but report the first two drain checks as unfinished."""

        def __getattr__(self, name: str) -> Any:
            return getattr(manager, name)

        def wait_stopped(self, timeout: float = 5.0) -> bool:
            waits.append(timeout)
            return len(waits) > 2 and manager.wait_stopped(timeout)

    with pytest.raises(ValueError, match="body failed"):
        with viewer:
            viewer._host.viewport_manager = Undrained()
            raise ValueError("body failed")
    # The original exception survived, and the viewport stays with this viewer until the manager drains.
    assert len(waits) == 2
    assert viewport.manager is manager
    viewer.close()
    assert viewport.manager is None
    viewer.close()
    assert len(waits) == 4


def test_panes_offer_and_switch_the_outputs_of_their_product(output: Output) -> None:
    """A pane lists its viewport's outputs, and a switch runs on the producer thread through ``control()``.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    active = ["/Color"]
    switches = []

    def describe() -> list[dict]:
        return [
            {
                "path": path,
                "name": path[1:],
                "source_name": path[1:],
                "active": path == active[0],
                "selectable": True,
                "preview": preview,
                "reason": None,
            }
            for path, preview in (("/Color", None), ("/Depth", "Distance as grayscale"))
        ]

    def select(path: str) -> None:
        if path not in ("/Color", "/Depth"):
            raise ValueError(f"{path} is not an output")
        switches.append(threading.get_ident())
        active[0] = path

    viewport.source.describe_render_vars, viewport.source.select_render_var = describe, select
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        listed = request(viewer, f"/managed-viewports?session={owner}")[1]["viewports"][0]["presentation"]
        assert [(entry["path"], entry["active"]) for entry in listed["outputs"]] == [
            ("/Color", True),
            ("/Depth", False),
        ]
        observer, _ = open_pane(viewer, author=False)
        assert request(viewer, f"/managed-output?session={observer}", {"id": pane, "render_var": "/Depth"})[0] in (
            403,
            404,
        )
        with ThreadPoolExecutor() as pool:
            result = pool.submit(
                request, viewer, f"/managed-output?session={owner}", {"id": pane, "render_var": "/Depth"}
            )
            deadline = time.monotonic() + 3
            while not result.done():
                assert time.monotonic() < deadline
                viewer.control()
                time.sleep(0.005)
            status, body, _ = result.result()
        assert status == 200 and [entry["active"] for entry in body["outputs"]] == [False, True]
        assert switches == [threading.get_ident()]
        listed = request(viewer, f"/managed-viewports?session={owner}")[1]["viewports"][0]["presentation"]
        # The depth output needs a preview, so the pane receives images rather than native textures.
        assert listed["outputs"][1]["active"] and "gpu_view" not in listed


def test_navigation_runs_only_on_producer_thread(output: Output) -> None:
    """Navigation runs only on producer thread.

    Args:
        output: Synthetic image source.
    """
    poses = []
    clicks = []

    def write(matrix: Any) -> None:
        poses.append((threading.get_ident(), matrix))

    with Viewer(
        bind_viewport(
            output,
            navigation=CameraNavigation(path="/ViewportCamera"),
            writer=write,
            on_click=lambda *ray: clicks.append(threading.get_ident()),
        ),
        ViewerConfig(desktop=False),
    ) as viewer:
        owner, pane = open_pane(viewer)
        assert not poses
        viewer.control()
        first = poses[-1][1]
        assert request(viewer, f"/managed-viewports?session={owner}")[1]["viewports"][0]["presentation"]["picking"]
        with ThreadPoolExecutor() as pool:
            for operations in ({"click": [0.5, 0.5]}, {"orbit": [20, 0]}):
                result = pool.submit(
                    request,
                    viewer,
                    f"/managed-camera?session={owner}",
                    {"id": pane, "operations": operations},
                )
                deadline = time.monotonic() + 3
                while not result.done():
                    assert time.monotonic() < deadline
                    viewer.control()
                    time.sleep(0.005)
                assert result.result()[0] == 200
            assert clicks == [threading.get_ident()]
            assert poses[-1][1] != first
            assert {thread for thread, _ in poses} == {threading.get_ident()}
            with pytest.raises(RuntimeError, match="producer thread"):
                pool.submit(viewer.control).result()
        observer, observed_pane = open_pane(viewer, author=False)
        assert (
            request(
                viewer,
                f"/managed-camera?session={observer}",
                {"id": observed_pane, "operations": {"orbit": [1, 0]}},
            )[0]
            == 403
        )


@pytest.mark.parametrize(
    ("flags", "navigation", "picking", "layout_editing", "statuses"),
    [
        ({}, True, True, True, {"orbit": 200, "click": 200}),
        (
            {"clicks": False, "layout_editing": False},
            True,
            False,
            False,
            {"orbit": 200, "click": 403},
        ),
        ({"navigation": False}, False, True, True, {"orbit": 403, "click": 200}),
        (
            {"navigation": False, "clicks": False},
            False,
            False,
            True,
            {"orbit": 403, "click": 403},
        ),
    ],
    ids=["full", "view-only", "clicks-only", "neither"],
)
def test_interaction_settings_reach_clients_and_bound_camera_requests(
    output: Output,
    flags: dict[str, bool],
    navigation: bool,
    picking: bool,
    layout_editing: bool,
    statuses: dict[str, int],
) -> None:
    """Describe only enabled interactions and refuse camera requests for disabled ones.

    Args:
        output: Synthetic image source.
        flags: Configured interaction flags.
        navigation: Expected navigation flag in the pane presentation.
        picking: Expected click forwarding flag in the pane presentation.
        layout_editing: Expected layout editing flag in the client configuration.
        statuses: Expected HTTP status for an orbit and a click request.
    """
    clicks = []
    viewport = bind_viewport(
        output,
        navigation=CameraNavigation(path="/ViewportCamera"),
        writer=lambda matrix: None,
        on_click=lambda *ray: clicks.append(ray),
    )
    initial = viewport.navigation_state()
    with Viewer(viewport, ViewerConfig(desktop=False, **flags)) as viewer:
        assert request(viewer, "/viewer/config")[1]["layoutEditing"] is layout_editing
        owner, pane = open_pane(viewer)
        presentation = request(viewer, f"/managed-viewports?session={owner}")[1]["viewports"][0]["presentation"]
        assert presentation["navigation"] is navigation
        assert presentation.get("picking", False) is picking
        with ThreadPoolExecutor() as pool:
            for name, operations in (
                ("orbit", {"orbit": [20, 0]}),
                ("click", {"click": [0.5, 0.5]}),
            ):
                result = pool.submit(
                    request,
                    viewer,
                    f"/managed-camera?session={owner}",
                    {"id": pane, "operations": operations},
                )
                deadline = time.monotonic() + 3
                while not result.done():
                    assert time.monotonic() < deadline
                    viewer.control()
                    time.sleep(0.005)
                assert result.result()[0] == statuses[name], name
    assert (viewport.navigation_state() != initial) is (statuses["orbit"] == 200)
    assert len(clicks) == (statuses["click"] == 200)


def test_unsupported_panels_and_source_fail_before_launch(output: Output, tmp_path: Path) -> None:
    """Unsupported panels and source fail before launch.

    Args:
        output: Synthetic image source.
        tmp_path: Renderer directory without an ``index.js`` entry.
    """
    with pytest.raises(ValueError, match="AppHost"):
        Viewer(bind_viewport(output), ViewerConfig(panels=["viewports", "content"]))
    with pytest.raises(ValueError, match="reads simulation data"):
        Viewer(bind_viewport(output), ViewerConfig(panels=["viewports", "stage"]))
    viewport = bind_viewport(output)
    circular: dict = {"type": "tabs"}
    circular["children"] = [circular]
    deep: dict = {"panel": "viewport:0"}
    for _ in range(100_000):
        deep = {"type": "tabs", "children": [deep]}
    for config, message in (
        (ViewerConfig(panels="viewports"), "not one string"),
        (ViewerConfig(desktop=0), "desktop"),
        (ViewerConfig(port=-1), "port"),
        (ViewerConfig(port="0"), "port"),
        (ViewerConfig(rate=60), "RationalRate"),
        (ViewerConfig(image_codec="webp"), "image_codec"),
        (ViewerConfig(navigation=None), "navigation"),
        (ViewerConfig(clicks="no"), "clicks"),
        (ViewerConfig(layout_editing=0), "layout_editing"),
        (ViewerConfig(layout={"panel": {"viewport:0"}}), "JSON serializable"),
        (ViewerConfig(layout={("panel",): "viewport:0"}), "JSON serializable"),
        (ViewerConfig(layout={"panel": float("nan")}), "JSON serializable"),
        (ViewerConfig(layout=circular), "JSON serializable"),
        (ViewerConfig(layout=deep), "JSON serializable"),
        (ViewerConfig(panels=["viewports", ""]), "valid nonempty IDs"),
        (ViewerConfig(panels=["viewports", 1]), "valid nonempty IDs"),
        (ViewerConfig(panels=["toolbar"]), "exactly once"),
        (ViewerConfig(panels=["viewports", "viewports"]), "exactly once"),
        (ViewerConfig(title=""), "nonempty title"),
        (ViewerConfig(title=1), "nonempty title"),
        (ViewerConfig(application_id="attached viewer"), "application ID"),
        (ViewerConfig(application_id=None), "application ID"),
        (ViewerConfig(layout=[{"panel": "viewport:0"}]), "declarative tree"),
        (ViewerConfig(panels=["viewports", "custom"]), "renderer entry"),
        (ViewerConfig(renderer=tmp_path), "Missing viewer renderer entry"),
        # With two faults, the configuration's renderer fault is reported before the stage panels' context fault.
        (ViewerConfig(panels=["viewports", "stage", "custom"]), "renderer entry"),
        (ViewerConfig(panels=["viewports", "stage"], renderer=tmp_path), "Missing viewer renderer entry"),
    ):
        with pytest.raises(ValueError, match=message):
            Viewer(viewport, config)
    # Configuration is validated before registration, so the viewport stays free for a valid viewer.
    assert viewport.manager is None
    with Viewer(viewport, ViewerConfig(desktop=False)):
        assert viewport.manager is not None


def test_read_only_mapping_layouts_are_accepted(output: Output) -> None:
    """Copy any mapping layout, including an immutable one, into the client configuration.

    Args:
        output: Synthetic image source.
    """
    child = MappingProxyType({"panel": "viewport:0"})
    layout = MappingProxyType({"type": "split", "direction": "horizontal", "children": (child,)})
    with Viewer(bind_viewport(output), ViewerConfig(layout=layout, desktop=False)) as viewer:
        assert request(viewer, "/viewer/config")[1]["layout"] == {
            "type": "split",
            "direction": "horizontal",
            "children": [{"panel": "viewport:0"}],
        }


def test_close_cancels_pending_input_without_writing_producer(output: Output) -> None:
    """Shutdown releases a waiting HTTP writer even when update has not drained it.

    Args:
        output: Synthetic image source.
    """
    poses = []
    viewer = Viewer(
        bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera"), writer=poses.append),
        ViewerConfig(desktop=False),
    ).start()
    owner, pane = open_pane(viewer)
    with ThreadPoolExecutor() as pool:
        pending = pool.submit(
            request,
            viewer,
            f"/managed-camera?session={owner}",
            {"id": pane, "operations": {"orbit": [1, 0]}},
        )
        # Wait on the queue rather than a guessed scheduling delay.
        deadline = time.monotonic() + 3
        while viewer._frames._work.qsize() < 1:
            assert time.monotonic() < deadline
            time.sleep(0.005)
        viewer.close()
        assert pending.result()[0] == 503
    assert poses == []


@pytest.mark.parametrize("panels", [("viewports",), ("viewports", "toolbar")])
def test_builtin_panel_selection(output: Output, panels: tuple[str, ...]) -> None:
    """Publish selected built-in panels through the viewer configuration.

    Args:
        output: Synthetic image source.
        panels: Built-in panels selected by the Python application.
    """
    with Viewer(bind_viewport(output), ViewerConfig(panels=panels, desktop=False)) as viewer:
        status, configuration, _ = request(viewer, "/viewer/config")
        assert status == 200
        assert configuration["panels"] == list(panels)
        assert "toolbar" not in configuration
        assert "transport" not in configuration


def test_offscreen_capture_releases_its_pane_and_client_readiness(
    output: Output,
) -> None:
    """Capture on the producer without a browser, leaving another consumer's pane untouched.

    Args:
        output: Synthetic image source.
    """
    backend = output
    with Viewer(bind_viewport(backend), ViewerConfig(desktop=False)) as viewer:
        manager = viewer.manager
        other = manager.open("test", owner="external")["id"]
        manager.update(other, owner="external", visible=False, width=4, height=3)
        first = viewer.read_frame()
        assert first.read_pixels().shape == (3, 4, 4)
        assert not viewer.ready
        backend.frame_id += 1
        second = viewer.read_frame()
        assert second.frame_id > first.frame_id
        assert backend.captures == [threading.get_ident()] * 2
        deadline = time.monotonic() + 3
        while not backend.demands or backend.demands[-1]["visible"]:
            assert time.monotonic() < deadline
            time.sleep(0.005)
        assert manager.state(other, owner="external")["id"] == other
        assert len(manager.states(owner=viewer._capture_owner)) == 1
    assert not manager.states(owner=viewer._capture_owner)
    with pytest.raises(RuntimeError, match="closed"):
        viewer.read_frame()


def test_read_frame_after_idle_pane_expiry(output: Output) -> None:
    """Read each viewport's latest frame after the viewport manager expires the capture panes.

    Args:
        output: Synthetic image source of the first viewport.
    """
    second = Output()
    second.frame_id = 7
    with Viewer([bind_viewport(output), bind_viewport(second, "second")], ViewerConfig(desktop=False)) as viewer:
        manager = viewer.manager
        first = viewer.read_frame()
        viewer.read_frame(source_id="second")
        panes = {state["source"]: state["id"] for state in manager.states(owner=viewer._capture_owner)}
        manager.expire(idle_seconds=0)
        assert not manager.states(owner=viewer._capture_owner)
        # Another consumer keeps the second output open, so the capture pane rejoins it instead of recreating it.
        external = manager.open("second", owner="external")["id"]
        output.frame_id += 1
        second.frame_id += 1
        assert viewer.read_frame().frame_id > first.frame_id
        assert viewer.read_frame(source_id="second").frame_id == 8
        assert {state["source"]: state["id"] for state in manager.states(owner=viewer._capture_owner)} == panes
        assert manager.state(external, owner="external")["source"] == "second"


@pytest.mark.parametrize("options", [{"timeout": 0}, {"timeout": -1}, {"timeout": float("nan")}])
def test_capture_rejects_invalid_demand(output: Output, options: dict) -> None:
    """Reject invalid capture demand before opening a subscription.

    Args:
        output: Synthetic image source.
        options: Invalid capture parameters.
    """
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        with pytest.raises(ValueError):
            viewer.read_frame(**options)
        assert not viewer.manager.states(owner=viewer._capture_owner)


@pytest.mark.parametrize("failure", [False, True])
def test_capture_reports_empty_and_failed_sources(output: Output, failure: bool) -> None:
    """Distinguish a source that never publishes from a source that explicitly fails.

    Args:
        output: Synthetic image source.
        failure: Whether the source raises instead of returning no frame.
    """
    backend = output

    def read() -> None:
        if failure:
            raise RuntimeError("Synthetic image failure")

    backend.read_frame = read
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        if failure:
            with pytest.raises(RuntimeError, match="Synthetic image failure"):
                viewer.read_frame(timeout=0.2)
        else:
            with pytest.raises(TimeoutError, match="did not produce"):
                viewer.read_frame(timeout=0.05)
        deadline = time.monotonic() + 3
        while not backend.demands or backend.demands[-1]["visible"]:
            assert time.monotonic() < deadline
            time.sleep(0.005)


def test_close_retries_after_frame_delivery_cannot_drain(output: Output) -> None:
    """Keep provider lifetime safe on a failed drain, then finish cleanup on retry.

    Args:
        output: Synthetic image source.
    """
    from urllib.error import URLError

    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False)).start()
    url = viewer.url
    drain = viewer._frames.drain

    def fail() -> None:
        raise RuntimeError("Synthetic drain failure")

    viewer._frames.drain = fail
    try:
        with pytest.raises(RuntimeError, match="Synthetic drain failure"):
            viewer.close()
        assert viewer._closed and not viewer._cleanup_complete
        with urlopen(url, timeout=1) as response:
            assert response.status == 200
    finally:
        viewer._frames.drain = drain
        viewer.close()
    assert viewer._cleanup_complete
    with pytest.raises(URLError):
        urlopen(url, timeout=1)


@pytest.mark.parametrize("exit_code", [0, 3])
def test_desktop_exit_reports_cleanup_failure(output: Output, exit_code: int) -> None:
    """A direct loop reports a failed exit status caused by cleanup, or the cleanup failure after a clean exit.

    Args:
        output: Synthetic image source.
        exit_code: Desktop exit status.
    """
    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False)).start()
    drain = viewer._frames.drain

    def fail() -> None:
        raise RuntimeError("Synthetic drain failure")

    viewer._frames.drain = fail
    viewer._desktop = SimpleNamespace(returncode=exit_code, close=lambda: None)
    try:
        if exit_code:
            with pytest.raises(RuntimeError, match="Electron exited with status 3") as failure:
                viewer.control()
            assert str(failure.value.__cause__) == "Synthetic drain failure"
        else:
            with pytest.raises(RuntimeError, match="Synthetic drain failure"):
                viewer.control()
    finally:
        viewer._frames.drain = drain
        viewer.close()
    assert viewer._cleanup_complete


@pytest.mark.parametrize("resource", ["gpu", "encoder", "desktop", "host"])
def test_cleanup_failure_attempts_every_resource_once(output: Output, resource: str) -> None:
    """A cleanup error cannot leave other resources running; only a failed host stop is retried.

    Args:
        output: Synthetic image source.
        resource: Cleanup that fails after disposing its resource.
    """
    from urllib.error import URLError

    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False)).start()
    url = viewer.url
    calls = []

    def dispose(name: str, callback: Callable[[], None]) -> None:
        calls.append(name)
        callback()
        if name == resource:
            raise RuntimeError(f"Synthetic {name} cleanup failure")

    gpu_close = viewer._frames._gpu.close
    host_stop = viewer._host.stop
    viewer._frames._gpu.close = lambda: dispose("gpu", gpu_close)
    viewer._frames._encoder = SimpleNamespace(close=lambda: dispose("encoder", lambda: None))
    viewer._desktop = SimpleNamespace(close=lambda: dispose("desktop", lambda: None))
    viewer._host.stop = lambda: dispose("host", host_stop)
    with pytest.raises(RuntimeError, match=f"Synthetic {resource} cleanup failure"):
        viewer.close()
    assert sorted(calls) == ["desktop", "encoder", "gpu", "host"]
    assert viewer._frames._encoder is None
    assert viewer._desktop is None
    if resource == "host":
        # The host stops the viewport manager, whose workers must drain before exit, so close stops it again.
        with pytest.raises(RuntimeError, match="Synthetic host cleanup failure"):
            viewer.close()
        assert calls[4:] == ["host"]
    else:
        viewer.close()
        assert len(calls) == 4
    with pytest.raises(URLError):
        urlopen(url, timeout=1)


def test_delivery_failure_preserves_liveness_and_explicit_capture(
    output: Output,
) -> None:
    """A background encoder failure surfaces in control without disabling explicit capture.

    Args:
        output: Synthetic image source.
    """

    def fail_encode(pixels: Any) -> None:
        raise RuntimeError("Synthetic encoder failure")

    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        viewer._frames._encoder = SimpleNamespace(encode=fail_encode, close=lambda: None)
        owner, pane = open_pane(viewer)
        wait_until(lambda: viewer._frames._failure is not None)
        assert viewer.alive
        assert viewer.read_frame().frame_id == 1
        with pytest.raises(RuntimeError, match="Synthetic encoder failure"):
            viewer.control()
        status, body, _ = request(viewer, f"/managed-frame?session={owner}&id={pane}")
        assert status == 500
        assert "presentation_failed" in str(body)


def test_closed_viewer_cannot_restart(output: Output) -> None:
    """Reject restart before reopening the HTTP server or delivery worker.

    Args:
        output: Synthetic image source.
    """
    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False)).start()
    viewer.close()
    with pytest.raises(RuntimeError, match="closed viewer"):
        viewer.start()
    assert not viewer.alive
    assert not viewer._frames._worker.is_alive()


def test_start_again_keeps_the_running_viewer(output: Output) -> None:
    """A second start returns the running viewer without reopening its server.

    Args:
        output: Synthetic image source.
    """
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        url = viewer.url
        assert viewer.start() is viewer
        assert viewer.url == url
        assert request(viewer, "/viewer/config")[0] == 200


def test_paced_control_waits_out_its_interval(output: Output) -> None:
    """Paced control calls are at least one interval apart.

    Args:
        output: Synthetic image source.
    """
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        interval = 0.2
        deadline = time.perf_counter() + interval
        assert viewer.control(interval=interval)
        assert viewer.control(interval=interval)
        assert time.perf_counter() >= deadline


def test_capture_reports_a_source_that_fails_to_connect(output: Output) -> None:
    """A capture of a source whose connection fails reports the failure instead of waiting.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)

    def fail() -> None:
        raise RuntimeError("Synthetic connection failure")

    viewport.source._open = fail
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        with pytest.raises(RuntimeError, match="Synthetic connection failure"):
            viewer.read_frame(timeout=3)


def test_attached_viewer_does_not_move_camera(output: Output) -> None:
    """Opening, resizing and capturing a sensor preview preserves its camera and raw pixels.

    Args:
        output: Synthetic image source.
    """
    poses = []
    with Viewer(bind_viewport(output, writer=poses.append), ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        viewer.manager.update(pane, owner=owner, visible=True, width=800, height=900)
        viewer.control()
        frame = viewer.read_frame()
        assert frame.read_pixels().shape == (3, 4, 4)
        np.testing.assert_array_equal(frame.read_pixels(), np.full((3, 4, 4), 255, dtype=np.uint8))
        assert not poses
        with pytest.raises(TypeError):
            viewer.read_frame(width=320, height=240)
    assert not poses


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_native_reads_follow_consumer_requests_and_recover_hidden_panes(
    output: Output,
) -> None:
    """Read only for requesting native consumers, with independent visibility and frame identities.

    Args:
        output: Synthetic image source.
    """
    backend = output
    viewport = bind_viewport(output)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        other_owner, other_pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slots = [gpu.describe(owner, pane), gpu.describe(other_owner, other_pane)]
        for slot in slots:
            _open_native(gpu, slot)
        viewer.control()
        for _ in range(3):
            viewer.control()
        first = gpu.read_frame(slots[0])
        assert first.frame_id == 1
        # A publication can advance without another producer-side presentation pass.
        backend.frame_id = 2
        assert all(gpu.read_frame(slot).frame_id == 2 for slot in slots)
        assert first.frame_id == 1
        viewer.manager.update(pane, owner=owner, visible=False, width=4, height=3)
        assert gpu.read_frame(slots[0]) is None
        # Pane visibility changes synchronously with the update, and "ready" is never reset, so nothing below waits
        # for the provider's asynchronous demand pass.
        assert gpu.read_frame(slots[1]).frame_id == 2
        # A new publication satisfies the pending render.
        viewport.capture_id = 1
        viewer.control()
        assert not viewer.needs_render
        viewer.manager.update(pane, owner=owner, visible=True, width=4, height=3)
        viewer.control()
        assert viewer.needs_render  # Showing a pane on an idle shared source still requests presentation.
        assert gpu.read_frame(slots[0]).frame_id == 2


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_native_broker_samples_identity_on_request(output: Output) -> None:
    """Recognize unchanged publications and see new ones without a producer presentation pass.

    Args:
        output: Synthetic image source.
    """
    backend = output
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slot = gpu.describe(owner, pane)
        token = _open_native(gpu, slot)
        viewer.control()
        frame = gpu.read_frame(slot)
        identity = json.dumps(
            [frame.source, str(frame.generation), str(frame.frame_id)],
            separators=(",", ":"),
        )
        assert gpu.presenter._read({"id": token, "after": identity}) == (
            {"unchanged": True},
            [],
            None,
        )
        backend.frame_id += 1
        # This fixture supplies CPU images. Seeing the new publication takes the native-probe fallback path.
        assert gpu.presenter._read({"id": token}) == (
            {"imageFallback": "This renderer published pixels without a native texture"},
            [],
            None,
        )


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_native_and_browser_panes_keep_independent_delivery(output: Output) -> None:
    """Keep image production available while another pane reads the same source through native requests.

    Args:
        output: Synthetic image source.
    """
    backend = output
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        browser_owner, browser_pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slot = gpu.describe(owner, pane)
        _open_native(gpu, slot)
        viewer.control()
        status, pixels, headers = wait_for_frame(viewer, browser_owner, browser_pane)
        assert status == 200 and headers["Content-Type"] in ("image/jpeg", "image/png")
        assert pixels.startswith(b"\x89PNG\r\n\x1a\n" if headers["Content-Type"] == "image/png" else b"\xff\xd8")
        assert gpu.read_frame(slot).frame_id == backend.frame_id


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
@pytest.mark.parametrize("invalidate", ["hide", "close-pane", "release-session", "stop"])
def test_native_read_discards_frames_invalidated_during_provider_work(output: Output, invalidate: str) -> None:
    """Do not deliver a retained frame after its pane, session, or viewer stops accepting it.

    Args:
        output: Synthetic image source.
        invalidate: Action invalidating the pending native read.
    """
    backend = output
    entered, released = threading.Event(), threading.Event()
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slot = gpu.describe(owner, pane)
        _open_native(gpu, slot)
        viewer.control()
        original = backend.read_frame

        def read() -> ViewportFrame:
            entered.set()
            assert released.wait(3)
            return original()

        backend.read_frame = read
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(gpu.read_frame, slot)
            try:
                assert entered.wait(3)
                if invalidate == "hide":
                    viewer.manager.update(pane, owner=owner, visible=False, width=4, height=3)
                elif invalidate == "close-pane":
                    viewer.manager.close(pane, owner=owner)
                elif invalidate == "release-session":
                    viewer._host.sessions.close(owner)
                else:
                    viewer._frames.stop_input()
                # Input control and stop do not need a lock held by the blocked frame reader.
                if invalidate != "stop":
                    viewer.control()
            finally:
                released.set()
            assert pending.result(timeout=3) is None
        assert gpu.read_frame(slot) is None


def test_repeated_cpu_polls_do_not_transfer_images_or_replenish_demand(output: Output) -> None:
    """Unchanged images neither transfer another body nor grant more render credits.

    Args:
        output: Synthetic image source.
    """
    backend = output
    viewport = bind_viewport(output)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        viewer.control()
        url = f"/managed-frame?session={owner}&id={pane}"
        status, pixels, headers = wait_for_frame(viewer, owner, pane)
        assert status == 200 and pixels
        after = headers["X-Frame-capture"]
        assert viewer.frame_requested
        viewport.capture_id = 1
        viewer.control()
        assert viewer.frame_requested
        viewport.capture_id = 2
        viewer.control()
        assert not viewer.frame_requested
        for _ in range(5):
            status, body, headers = request(viewer, url + "&after=" + after)
            assert status == 204 and body == b""
            assert headers["Cache-Control"] == "no-store"
            assert not viewer.frame_requested
        backend.frame_id += 1
        wait_for_frame(viewer, owner, pane, frame_id=backend.frame_id)
        assert viewer.frame_requested


def test_native_slot_survives_an_older_pane_snapshot(output: Output) -> None:
    """Opening a pane after snapshot collection must not free or reuse its native slot.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        gpu = viewer._frames._gpu
        owner, pane = open_pane(viewer)
        slot = gpu.describe(owner, pane)
        gpu.update([])  # This snapshot predates the HTTP open/describe calls.
        gpu.authorize_gpu(owner, slot)
        other_owner, other_pane = open_pane(viewer)
        assert gpu.describe(other_owner, other_pane) != slot
        viewer.manager.close(pane, owner=owner)
        gpu.update([])
        with pytest.raises(ValueError, match="another session"):
            gpu.authorize_gpu(owner, slot)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_native_reads_do_not_renew_or_resurrect_sessions(output: Output) -> None:
    """Broker polling neither renews HTTP leases nor fails when a session disappears.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slot = gpu.describe(owner, pane)
        _open_native(gpu, slot)
        viewer.control()
        session = viewer._host.sessions.peek(owner)
        session.last_seen = time.monotonic() - 120
        seen = session.last_seen
        assert gpu.read_frame(slot) is not None
        assert session.last_seen == seen
        assert viewer._host.sessions.expire(60) == [session]
        assert gpu.read_frame(slot) is None
        assert gpu.offer_frame(slot, SimpleNamespace()) == ""
        gpu.update([])
        assert gpu.read_frame(slot) is None


@pytest.mark.skipif(sys.platform != "linux", reason="Linux native texture broker")
def test_control_does_not_read_native_frames(output: Output) -> None:
    """Controls process input while native image reads remain consumer-driven.

    Args:
        output: Synthetic image source.
    """
    backend = output
    viewport = bind_viewport(output)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        owner, pane = open_pane(viewer)
        gpu = viewer._frames._gpu
        slot = gpu.describe(owner, pane)
        _open_native(gpu, slot)
        for _ in range(4):
            viewer.control()
            backend.frame_id += 1
        assert threading.get_ident() not in backend.captures
        assert gpu.read_frame(slot).frame_id == backend.frame_id
        viewer.manager.close(pane, owner=owner)
        viewer.control()
        assert gpu.read_frame(slot) is None


def test_new_cpu_pane_requests_a_frame_on_an_idle_producer(output: Output) -> None:
    """New and newly visible panes redraw without restarting paused physics.

    Args:
        output: Synthetic image source.
    """
    backend = output
    viewport = bind_viewport(output)
    viewport.visible = True
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        viewport.capture_id = 1
        viewer.control()
        assert not viewer.should_render()
        owner, pane = open_pane(viewer)
        viewer.control()
        assert viewer.should_render()
        wait_for_frame(viewer, owner, pane)
        viewport.capture_id = 2
        viewer.control()
        viewport.capture_id = 3
        viewer.control()
        assert not viewer.frame_requested
        viewer.manager.update(pane, owner=owner, visible=False, width=4, height=3)
        viewer.control()
        # The control pass sees the pane visible as soon as the update returns; the provider's demand pass plays no part.
        viewer.manager.update(pane, owner=owner, visible=True, width=4, height=3)
        viewer.control()
        assert viewer.should_render()
        assert viewer.frame_requested
        backend.frame_id += 1
        wait_for_frame(viewer, owner, pane, frame_id=backend.frame_id)


def test_render_decision_handles_startup_idle_and_visibility(output: Output) -> None:
    """The shared decision handles unready and idle clients without rendering hidden sources.

    Args:
        output: Synthetic image source.
    """
    viewport = bind_viewport(output)
    viewport.visible = True
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        assert viewer.should_render()
        viewer._frames.observe_publications({viewport.source_id: (1, 1)})
        viewer._frames.request_frame()
        assert not viewer.should_render(True)
        viewer._frames.presented.set()
        assert viewer.should_render(True)
        assert not viewer.should_render(False)
        viewport.visible = False
        viewer._frames.request_render(viewport.source_id)
        assert not viewer.should_render(True)


def test_scheduled_control_precedes_render_and_delivery_is_independent(
    output: Output,
) -> None:
    """Publish navigation before rendering, then deliver images independently of the schedule.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import PythonParticipant, make_simulation

    backend = output
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {}')
    seen, writes = [], []

    def write(matrix: Any, *, context: Any) -> None:
        assert isinstance(context, ISimulationView)
        writes.append((threading.get_ident(), matrix))
        context.write("/Output", "pose", np.asarray(matrix).reshape(1, 16))

    def render(view: Any) -> Iterator[None]:
        while True:
            seen.append(view.read("/Output", "pose").numpy().copy())
            backend.frame_id += 1
            yield

    try:
        with Viewer(
            bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera"), writer=write),
            ViewerConfig(desktop=False),
        ) as viewer:
            owner, pane = open_pane(viewer)
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                simulation.attach_participant("renderer", PythonParticipant(render), position=2)
                simulation.step(1)
                assert len(writes) == len(seen) == 1
                np.testing.assert_allclose(seen[0].reshape(-1), writes[0][1])
                assert writes[0][0] != threading.get_ident()
                wait_for_frame(viewer, owner, pane, frame_id=backend.frame_id)
                assert writes[0][0] not in backend.captures
                with pytest.raises(RuntimeError, match="simulation drives"):
                    viewer.control()
                assert viewer.read_frame().frame_id == backend.frame_id
                viewer.close()
                captures = len(backend.captures)
                simulation.step(16_666_667)
                assert len(writes) == 1 and len(backend.captures) == captures and len(seen) == 2
            assert viewer.control._closed
        assert not viewer.manager.sources()
    finally:
        stage.close()


def test_closing_an_attached_viewer_waits_for_its_running_phase(output: Output) -> None:
    """Close from the owner while control runs on a worker; later activations leave the viewer untouched.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    backend = output
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    entered, release = threading.Event(), threading.Event()
    updates = []
    try:
        with Viewer(
            bind_viewport(
                output, navigation=CameraNavigation(path="/ViewportCamera"), writer=lambda matrix, *, context: None
            ),
            ViewerConfig(desktop=False),
        ) as viewer:
            update = viewer._frames.update

            def blocking_update(**options: Any) -> None:
                updates.append(options)
                if threading.get_ident() != owner and not entered.is_set():
                    entered.set()
                    assert release.wait(5)
                return update(**options)

            owner = threading.get_ident()
            viewer._frames.update = blocking_update
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                with ThreadPoolExecutor(1) as pool:
                    stepping = pool.submit(simulation.step, 1)
                    assert entered.wait(5)
                    releaser = threading.Timer(0.2, release.set)
                    releaser.start()
                    viewer.close()
                    # close() returned only after the blocked control phase finished.
                    assert release.is_set()
                    stepping.result(timeout=5)
                    releaser.join()
                captures, calls = len(backend.captures), len(updates)
                simulation.step(16_666_667)
                assert len(backend.captures) == captures
                assert len(updates) == calls
                assert not viewer.alive
    finally:
        stage.close()


def test_a_viewer_closed_before_its_first_activation_does_nothing(
    output: Output,
) -> None:
    """Attached phases of a viewer closed before stepping initialize and activate without work.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    backend = output
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with Viewer(
            bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera")), ViewerConfig(desktop=False)
        ) as viewer:
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                viewer.close()
                simulation.step(16_666_667)
                assert not backend.captures
            assert viewer.control._closed
    finally:
        stage.close()


def test_scheduled_camera_coalesces_initial_pose_and_two_panes(output: Output) -> None:
    """An idle owner wakes for navigation and writes one final pose for all queued gestures.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Camera" {}')
    writes = []
    submitted = threading.Condition()
    count = 0

    def wake() -> None:
        nonlocal count
        with submitted:
            count += 1
            submitted.notify_all()

    def write(matrix: Any, *, context: Any) -> None:
        writes.append(np.asarray(matrix))
        context.write("/Camera", "omni:xform", np.asarray(matrix).reshape(1, 16))

    viewport = bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera"), writer=write)
    viewport.visible = True
    try:
        with Viewer(viewport, ViewerConfig(desktop=False), on_control_submit=wake) as viewer:
            owners = [open_pane(viewer) for _ in range(2)]
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                with ThreadPoolExecutor(2) as pool:
                    requests = [
                        pool.submit(
                            request,
                            viewer,
                            f"/managed-camera?session={owner}",
                            {"id": pane, "operations": {"orbit": [10, 0]}},
                        )
                        for owner, pane in owners
                    ]
                    with submitted:
                        assert submitted.wait_for(lambda: count == 2, timeout=2)
                    assert viewer.should_render()
                    simulation.step(1)
                    assert all(future.result(timeout=2)[0] == 200 for future in requests)
                assert len(writes) == 1
                assert not np.allclose(writes[0], CameraNavigation(path="/ViewportCamera").orbit.matrix())
                np.testing.assert_allclose(stage.read("/Camera", "omni:xform").numpy().ravel(), writes[0])
                viewport.capture_id += 1
                simulation.step(16_666_667)
                assert not viewer.should_render()
                with ThreadPoolExecutor(1) as pool:
                    owner, pane = owners[0]
                    pending = pool.submit(
                        request,
                        viewer,
                        f"/managed-camera?session={owner}",
                        {"id": pane, "operations": {"orbit": [5, 0]}},
                    )
                    with submitted:
                        assert submitted.wait_for(lambda: count == 3, timeout=2)
                    assert viewer.should_render()
                    simulation.step(16_666_667)
                    assert pending.result(timeout=2)[0] == 200
                assert len(writes) == 2
    finally:
        stage.close()


@pytest.mark.parametrize("exit_code", [0, 3])
def test_scheduled_desktop_exit(output: Output, exit_code: int) -> None:
    """Desktop exit ends visibility; lifecycle cleanup waits for simulation close.

    Args:
        output: Synthetic image source.
        exit_code: Successful or failed desktop exit.
    """
    from isaacsim.common.exceptions import StatusError
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    closed = []
    try:
        with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
            owner, pane = open_pane(viewer)
            viewer._desktop = SimpleNamespace(returncode=exit_code, close=lambda: closed.append(True))
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                if exit_code:
                    with pytest.raises(StatusError, match="Electron exited"):
                        simulation.step(1)
                else:
                    simulation.step(1)
                assert not viewer.alive
                started = time.monotonic()
                assert (
                    request(
                        viewer,
                        f"/managed-camera?session={owner}",
                        {"id": pane, "operations": {"orbit": [1, 0]}},
                    )[0]
                    == 503
                )
                assert time.monotonic() - started < 1
                assert not closed
            with pytest.raises(RuntimeError, match="simulation drives"):
                viewer.control()
        assert closed == [True]
    finally:
        stage.close()


def test_a_later_viewer_shares_viewport_navigation_without_reset(
    output: Output,
) -> None:
    """One viewer at a time registers a viewport; the next sees the current camera and never reapplies its initial pose.

    Args:
        output: Synthetic image source.
    """
    poses = []
    viewport = bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera"), writer=poses.append)
    with Viewer(viewport, ViewerConfig(desktop=False)) as first:
        first.control()
        viewport.navigate({"orbit": [20, 5]})
        first.control()
        assert len(poses) == 2
        state = viewport.navigation_state()
        with pytest.raises(RuntimeError, match="already registered"):
            Viewer(viewport, ViewerConfig(desktop=False))
        assert viewport.manager is first.manager
    assert viewport.manager is None and not viewport.visible
    with Viewer(viewport, ViewerConfig(desktop=False)) as second:
        owner, pane = open_pane(second)
        assert viewport.visible
        second.control()
        assert len(poses) == 2
        status, observed, _ = request(second, f"/managed-camera?session={owner}&id={pane}")
        assert status == 200
        assert observed == {**state, "locked": False, "lockable": False}


def test_exception_unwinds_viewer_before_simulation(output: Output) -> None:
    """Wrong nesting on an exceptional exit still releases the UI and preserves the original exception.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with pytest.raises(ValueError, match="original failure"):
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
                    owner, _ = open_pane(viewer)
                    simulation.attach_participant("viewer_control", viewer.control, position=1)
                    simulation.step(1)
                    raise ValueError("original failure")
        assert viewer._closed
        assert viewer._frames._closed
        assert not viewer.manager.states(owner=owner)
    finally:
        stage.close()


def _open_native(gpu: Any, slot: int) -> str:
    """Open an authenticated broker lease without changing renderer output.

    Args:
        gpu: Managed native presenter.
        slot: Already assigned native slot.

    Returns:
        Native presentation lease token.
    """
    owner = gpu._slots[slot][0]
    return gpu.presenter._open(SimpleNamespace(view=lambda: slot, session=SimpleNamespace(session_id=owner)))["id"]


def test_viewer_control_preconditions_and_rate(output: Output) -> None:
    """Control cadence and lifecycle are independent of presentation.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.simulation import ParticipantActivation, RationalRate

    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False, rate=RationalRate(25)))
    try:
        with pytest.raises(RuntimeError, match="Start the viewer"):
            viewer.control.initialize(None)
        with pytest.raises(RuntimeError, match="started|Start"):
            viewer.read_frame()
        viewer.start()
        with pytest.raises(ValueError, match="interval"):
            viewer.control(interval=-1)
        viewer.control.initialize(None)
        viewer.control.execute(ParticipantActivation(0, 0, 0))
        assert viewer.control.get_next_activation_time() == 40_000_000
        assert not hasattr(viewer, "capture")
        assert not hasattr(viewer, "present")
    finally:
        viewer.control.close()
        viewer.close()


def test_cleanup_note_preserves_original_exception(output: Output) -> None:
    """A failed cleanup is attached to the application exception rather than replacing it.

    Args:
        output: Synthetic image source.
    """
    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False))
    with pytest.raises(ValueError, match="application failed") as original:
        with viewer:
            viewer._desktop = SimpleNamespace(close=lambda: (_ for _ in ()).throw(RuntimeError("cleanup failed")))
            raise ValueError("application failed")
    assert original.value.__notes__ == ["Viewer cleanup also failed: cleanup failed"]
    assert viewer._frames._closed


def test_cleanup_failure_raises_without_an_application_exception(output: Output) -> None:
    """A failed cleanup raises from the context exit when no application exception propagates.

    Args:
        output: Synthetic image source.
    """
    viewer = Viewer(bind_viewport(output), ViewerConfig(desktop=False))
    with pytest.raises(RuntimeError, match="cleanup failed"):
        with viewer:
            viewer._desktop = SimpleNamespace(close=lambda: (_ for _ in ()).throw(RuntimeError("cleanup failed")))
    assert viewer._frames._closed


@pytest.mark.parametrize("fail", [False, True])
def test_simulation_stop_cancels_queued_camera_requests(output: Output, fail: bool) -> None:
    """Stop and unrelated participant failure both reject camera work without a five-second timeout.

    Args:
        output: Synthetic image source.
        fail: Whether an unrelated participant fails instead of stopping explicitly.
    """
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.common.exceptions import StatusError
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import PythonParticipant, make_simulation

    queued = threading.Event()
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with Viewer(
            bind_viewport(output),
            ViewerConfig(desktop=False),
            on_control_submit=queued.set,
        ) as viewer:
            owner, pane = open_pane(viewer)
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)

                def task(view: Any) -> Iterator[None]:
                    yield
                    raise RuntimeError("unrelated failure")

                simulation.attach_participant("task", PythonParticipant(task), position=2)
                simulation.step(1)
                simulation.suspend_participant("viewer_control")
                with ThreadPoolExecutor(1) as pool:
                    pending = pool.submit(
                        request,
                        viewer,
                        f"/managed-camera?session={owner}",
                        {"id": pane, "operations": {"orbit": [1, 0]}},
                    )
                    assert queued.wait(2)
                    if fail:
                        with pytest.raises(StatusError, match="unrelated failure"):
                            simulation.step(20_000_000)
                    else:
                        simulation.stop()
                    assert pending.result(timeout=2)[0] == 503
                    assert (
                        request(
                            viewer,
                            f"/managed-camera?session={owner}",
                            {"id": pane, "operations": {"orbit": [1, 0]}},
                        )[0]
                        == 503
                    )
    finally:
        stage.close()


def test_slow_encoding_does_not_delay_control_or_simulation(output: Output) -> None:
    """A blocked encoder cannot delay camera updates or scheduled simulation progress.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import PythonParticipant, make_simulation

    backend = output
    entered, release = threading.Event(), threading.Event()
    closed = threading.Event()
    ticks, poses = [], []

    class Encoder:
        def encode(self, pixels: Any) -> tuple[bytes, str]:
            entered.set()
            assert release.wait(5)
            return b"image", "png"

        def close(self) -> None:
            closed.set()

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with Viewer(
            bind_viewport(
                output,
                navigation=CameraNavigation(path="/ViewportCamera"),
                writer=lambda matrix, *, context: poses.append(matrix),
            ),
            ViewerConfig(desktop=False),
        ) as viewer:
            viewer._frames._encoder = Encoder()
            owner, pane = open_pane(viewer)
            assert entered.wait(3)

            def tick(view: Any) -> Iterator[None]:
                while True:
                    ticks.append(1)
                    yield

            try:
                with make_simulation(stage.stage_id) as simulation:
                    simulation.create()
                    simulation.attach_participant("viewer_control", viewer.control, position=1)
                    simulation.attach_participant("physics", PythonParticipant(tick), position=2)
                    with ThreadPoolExecutor(1) as pool:
                        pool.submit(simulation.step, 1).result(timeout=2)
                        assert len(ticks) == len(poses) == 1
                        simulation.suspend_participant("physics")
                        viewport = viewer._viewports[0]
                        viewport.navigate({"orbit": [10, 0]})
                        pool.submit(simulation.step, 16_666_667).result(timeout=2)
                        assert len(ticks) == 1 and len(poses) == 2
                    assert not release.is_set()
                    assert not closed.is_set()
                    release.set()
                    wait_for_frame(viewer, owner, pane, frame_id=backend.frame_id)
            finally:
                release.set()
        assert closed.is_set()
    finally:
        stage.close()


def test_control_observes_render_before_applying_new_navigation(output: Output) -> None:
    """A completed old render cannot clear a newer pending camera change.

    Args:
        output: Synthetic image source.
    """
    poses = []
    viewport = bind_viewport(output, navigation=CameraNavigation(path="/ViewportCamera"), writer=poses.append)
    with Viewer(viewport, ViewerConfig(desktop=False)) as viewer:
        viewer.control()
        assert viewer.needs_render
        viewport.capture_id = 1
        viewport.navigate({"orbit": [20, 0]})
        viewer.control()
        assert len(poses) == 2
        assert viewer.needs_render
        viewer.control()
        assert viewer.needs_render
        viewport.capture_id = 2
        viewer.control()
        assert not viewer.needs_render


def test_close_waits_for_encoding_before_releasing_encoder(output: Output) -> None:
    """Shutdown drains an in-flight encode before disposing its resources.

    Args:
        output: Synthetic image source.
    """
    entered, release = threading.Event(), threading.Event()
    closing, disposed = threading.Event(), threading.Event()

    class Encoder:
        def encode(self, pixels: Any) -> tuple[bytes, str]:
            entered.set()
            assert release.wait(5)
            return b"image", "png"

        def close(self) -> None:
            assert release.is_set()
            disposed.set()

    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        viewer._frames._encoder = Encoder()
        open_pane(viewer)
        assert entered.wait(3)
        drain = viewer._frames.drain

        def drain_frames() -> None:
            closing.set()
            drain()

        def finish_encode() -> None:
            assert closing.wait(3)
            assert not disposed.is_set()
            release.set()

        viewer._frames.drain = drain_frames
        with ThreadPoolExecutor(1) as pool:
            finished = pool.submit(finish_encode)
            try:
                viewer.close()
                finished.result(timeout=3)
                assert disposed.is_set()
                assert not viewer._frames._worker.is_alive()
            finally:
                release.set()


class RecordingSimulation:
    """Stands in for a simulation: records suspension and steps, and runs a hook after each step.

    Args:
        on_step: Called with the number of steps taken so far.
        start_ns: Owner time before the first step, in nanoseconds.
    """

    def __init__(self, on_step: Callable[[int], None] = lambda steps: None, *, start_ns: int = 0) -> None:
        self.calls: list[tuple[str, object]] = []
        self._on_step = on_step
        #: Owner time in nanoseconds; each step advances it like the orchestration does.
        self.current_time = start_ns

    def suspend_participant(self, identity: str) -> None:
        """Record a suspended participant.

        Args:
            identity: Participant identity.
        """
        self.calls.append(("suspend", identity))

    def resume_participant(self, identity: str) -> None:
        """Record a resumed participant.

        Args:
            identity: Participant identity.
        """
        self.calls.append(("resume", identity))

    def step(self, interval: int) -> None:
        """Record one step.

        Args:
            interval: Owner-time duration in nanoseconds; recorded as the owner time it reaches.
        """
        self.current_time += interval
        self.calls.append(("step", self.current_time))
        self._on_step(sum(call[0] == "step" for call in self.calls))


@pytest.mark.parametrize("rate", [None, 120])
def test_wait_until_ready_steps_held_participants_until_a_client_draws(output: Output, rate: int | None) -> None:
    """Waiting steps just past each control activation with participants held, then resumes them.

    Args:
        output: Synthetic image source.
        rate: Viewer control rate in hertz, or the default 60 Hz.
    """
    from isaacsim.simulation import Period, RationalRate

    period = Period(RationalRate(rate or 60))
    with Viewer(
        bind_viewport(output),
        ViewerConfig(desktop=False, rate=rate and RationalRate(rate)),
    ) as viewer:
        simulation = RecordingSimulation(lambda steps: steps == 3 and viewer._frames.presented.set())
        assert viewer.wait_until_ready(simulation, suspend=("control", "physics"))
        assert simulation.calls == [
            ("suspend", "control"),
            ("suspend", "physics"),
            *[("step", period.time_at(index) + 1) for index in range(3)],
            ("resume", "control"),
            ("resume", "physics"),
        ]
        # A client that has already drawn needs no further steps.
        repeat = RecordingSimulation()
        assert viewer.wait_until_ready(repeat)
        assert repeat.calls == []


@pytest.mark.parametrize("start_ns", [0, 1, 5, 16_666_667, 20_000_000])
def test_wait_until_ready_keeps_owner_time_on_the_activation_grid(output: Output, start_ns: int) -> None:
    """However many steps waiting takes, each lands just past an activation, so later stepping stays on the grid.

    Args:
        output: Synthetic image source.
        start_ns: Owner time when waiting begins, on or off the grid.
    """
    from isaacsim.simulation import Period, RationalRate

    period = Period(RationalRate(60))
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        simulation = RecordingSimulation(
            lambda steps: steps == 5 and viewer._frames.presented.set(),
            start_ns=start_ns,
        )
        viewer.wait_until_ready(simulation)
    first = period.index_at_or_after(start_ns)
    assert [time for kind, time in simulation.calls if kind == "step"] == [
        period.time_at(index) + 1 for index in range(first, first + 5)
    ]


def test_wait_until_ready_reports_a_viewer_closed_first(output: Output) -> None:
    """Closing the viewer ends the wait without a client.

    Args:
        output: Synthetic image source.
    """
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        simulation = RecordingSimulation(lambda steps: steps == 2 and viewer.close())
        assert not viewer.wait_until_ready(simulation, suspend=("physics",))
        assert [call[0] for call in simulation.calls] == [
            "suspend",
            "step",
            "step",
            "resume",
        ]


@pytest.mark.parametrize("timeout", [0.0, -1.0, float("nan"), float("inf")])
def test_wait_until_ready_rejects_an_invalid_timeout(output: Output, timeout: float) -> None:
    """An invalid timeout fails before any participant is suspended.

    Args:
        output: Synthetic image source.
        timeout: Invalid timeout.
    """
    simulation = RecordingSimulation()
    with (
        Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer,
        pytest.raises(ValueError, match="timeout"),
    ):
        viewer.wait_until_ready(simulation, suspend=("physics",), timeout=timeout)
    assert simulation.calls == []


def test_wait_until_ready_times_out_without_a_client(output: Output) -> None:
    """No client before the deadline raises after stepping, leaving held participants for the caller's cleanup.

    Args:
        output: Synthetic image source.
    """
    simulation = RecordingSimulation()
    with (
        Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer,
        pytest.raises(TimeoutError),
    ):
        viewer.wait_until_ready(simulation, suspend=("physics",), timeout=0.05)
    assert simulation.calls[0] == ("suspend", "physics") and simulation.calls[1][0] == "step"
    assert ("resume", "physics") not in simulation.calls


def test_hold_until_closed_keeps_stepping_a_finished_scene(output: Output) -> None:
    """Holding steps with participants still until the viewer closes, even after a client drew.

    Args:
        output: Synthetic image source.
    """
    with Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer:
        viewer._frames.presented.set()
        simulation = RecordingSimulation(lambda steps: steps == 4 and viewer.close())
        viewer.hold_until_closed(simulation, suspend=("control",))
        assert [call[0] for call in simulation.calls] == [
            "suspend",
            *["step"] * 4,
            "resume",
        ]


def test_stepping_helpers_run_only_on_the_producer_thread(output: Output) -> None:
    """The helpers drive the producer's simulation, so another thread is refused.

    Args:
        output: Synthetic image source.
    """
    simulation = RecordingSimulation()
    with (
        Viewer(bind_viewport(output), ViewerConfig(desktop=False)) as viewer,
        ThreadPoolExecutor(max_workers=1) as executor,
    ):
        for helper in (viewer.wait_until_ready, viewer.hold_until_closed):
            with pytest.raises(RuntimeError, match="producer thread"):
                executor.submit(helper, simulation, suspend=("physics",)).result(timeout=5)
    assert simulation.calls == []


def test_one_viewer_shows_several_viewports(output: Output) -> None:
    """Open every viewport side by side, navigate and render each on its own, and capture any of them.

    Args:
        output: Synthetic image source of the first viewport.
    """
    second, third = Output(), Output()
    second.frame_id = 7
    poses_a, poses_b = [], []
    first_view = bind_viewport(output, "a", poses_a.append, navigation=CameraNavigation(path="/ViewportCamera"))
    second_view = bind_viewport(second, "b", poses_b.append, navigation=CameraNavigation(path="/ViewportCamera"))
    third_view = bind_viewport(third, "c")
    viewports = [first_view, second_view, third_view]
    with Viewer(viewports, ViewerConfig(desktop=False)) as viewer:
        configuration = request(viewer, "/viewer/config")[1]
        assert configuration["initialSources"] == ["a", "b", "c"]
        assert configuration["layout"] == {
            "type": "split",
            "direction": "horizontal",
            "children": [
                {"panel": "viewport:0"},
                {"panel": "viewport:1"},
                {"panel": "viewport:2"},
            ],
        }
        assert [source["id"] for source in viewer.manager.sources()] == ["a", "b", "c"]
        assert all(viewport.manager is viewer.manager for viewport in viewports)

        # The first control writes the initial pose of each navigable viewport.
        viewer.control()
        assert len(poses_a) == len(poses_b) == 1
        for viewport in viewports:
            viewport.capture_id = 1
        viewer.control()
        assert not viewer.needs_render
        # Navigating one viewport requests a render of that source only.
        second_view.navigate({"orbit": [10, 0]})
        viewer.control()
        assert len(poses_a) == 1 and len(poses_b) == 2
        first_view.capture_id = third_view.capture_id = 2
        viewer.control()
        assert viewer.needs_render
        second_view.capture_id = 2
        viewer.control()
        assert not viewer.needs_render

        # Rendering is needed once any viewport is visible.
        assert not viewer.should_render()
        owner, pane = open_pane(viewer, source="b")
        viewer.control()
        assert second_view.visible and not first_view.visible
        assert viewer.should_render()
        status, _, headers = wait_for_frame(viewer, owner, pane)
        assert status == 200 and int(headers["X-Frame-frame-id"]) == 7
        assert not output.captures

        # Each pane navigates only when its viewport has a camera.
        third_owner, third_pane = open_pane(viewer, source="c")
        listed = {
            entry["source"]: entry["presentation"]
            for owner_id in (owner, third_owner)
            for entry in request(viewer, f"/managed-viewports?session={owner_id}")[1]["viewports"]
        }
        assert listed["b"]["navigation"] and not listed["c"]["navigation"]
        with ThreadPoolExecutor(1) as pool:
            pending = pool.submit(
                request,
                viewer,
                f"/managed-camera?session={third_owner}",
                {"id": third_pane, "operations": {"orbit": [1, 0]}},
            )
            wait_until(lambda: viewer.control() and pending.done())
            assert pending.result()[0] == 400

        assert viewer.read_frame().frame_id == output.frame_id
        assert viewer.read_frame(source_id="b").frame_id == 7
        with pytest.raises(ValueError, match="source_id"):
            viewer.read_frame(source_id="missing")
    assert all(viewport.manager is None for viewport in viewports)


def test_viewer_rejects_viewports_it_cannot_show_together(output: Output) -> None:
    """Reject empty, duplicate, mixed-context and already registered viewports, leaving the others free.

    Args:
        output: Synthetic image source.
    """
    with pytest.raises(ValueError, match="at least one"):
        Viewer([])
    with pytest.raises(ValueError, match="distinct source_id"):
        Viewer([bind_viewport(output, "a"), bind_viewport(output, "a")])
    with pytest.raises(ValueError, match="same context"):
        Viewer(
            [
                bind_viewport(output, "a"),
                bind_viewport(output, "b", context=SimpleNamespace()),
            ]
        )
    # A closed viewport no longer has a context, but is still refused as closed rather than as a callback viewport.
    attributes = {"camera": [["/ViewportCamera"]], "orderedVars": [["/Color"]], "sourceName": ["LdrColor"]}
    attributes |= {"sourceType": ["raw"], "dataType": ["color4f"]}
    with patch("isaacsim.viewports.adapters.impl.sources.ContextOutput"):
        source = RenderProductSource(SimpleNamespace(read=lambda path, name: attributes[name]), "/Product")
        closed = Viewport(source, navigation=CameraNavigation(path="/ViewportCamera"))
    closed.close()
    with pytest.raises(RuntimeError, match="closed"):
        Viewer(closed, ViewerConfig(desktop=False))
    # Beside an open viewport, too, and when only the viewport's source was closed.
    with pytest.raises(RuntimeError, match="closed"):
        Viewer([bind_viewport(output, "a"), closed], ViewerConfig(desktop=False))
    released = bind_viewport(output, "b")
    released.source.close()
    assert released.closed
    with pytest.raises(RuntimeError, match="closed"):
        Viewer(released, ViewerConfig(desktop=False))
    manager = ViewportManager()
    try:
        with pytest.raises(RuntimeError, match="closed"):
            released.register(manager)
    finally:
        manager.stop()
        assert manager.wait_stopped()
    first, second = bind_viewport(output, "a"), bind_viewport(output, "b")
    with Viewer(second, ViewerConfig(desktop=False)):
        with pytest.raises(RuntimeError, match="already registered"):
            Viewer([first, second], ViewerConfig(desktop=False))
        # The failed viewer unregistered the viewport it registered before the failure.
        assert first.manager is None
    with Viewer([first, second], ViewerConfig(desktop=False)) as viewer:
        assert first.manager is second.manager is viewer.manager


def test_callback_viewports_sit_beside_context_viewports(output: Output) -> None:
    """Show frames from an application callback beside a context viewport, and on their own.

    Args:
        output: Synthetic image source of the context viewport.
    """
    frames = [ViewportFrame(pixels=np.full((3, 4, 4), 9, dtype=np.uint8), frame_id=9, generation=1)]
    lab = Viewport(CallbackSource(lambda: frames[-1]), source_id="lab", label="Lab")
    scene = bind_viewport(output, "scene", [].append, navigation=CameraNavigation(path="/ViewportCamera"))
    # A callback viewport reads no context, so it never conflicts with the context of the others.
    with pytest.raises(ValueError, match="same context"):
        Viewer([scene, bind_viewport(output, "other", context=SimpleNamespace()), lab])
    # The refused viewer registered none of them for good.
    assert not lab.visible and scene.manager is None
    with Viewer([scene, lab], ViewerConfig(desktop=False)) as viewer:
        assert request(viewer, "/viewer/config")[1]["initialSources"] == ["scene", "lab"]
        owner, pane = open_pane(viewer, source="lab")
        viewer.control()
        assert lab.visible and not scene.visible
        status, _, headers = wait_for_frame(viewer, owner, pane)
        assert status == 200 and int(headers["X-Frame-frame-id"]) == 9
        presentation = next(
            entry["presentation"]
            for entry in request(viewer, f"/managed-viewports?session={owner}")[1]["viewports"]
            if entry["source"] == "lab"
        )
        assert not presentation["navigation"] and "outputs" not in presentation
        assert viewer.read_frame(source_id="lab").frame_id == 9
        assert lab.read_publication() == (1, 9)
        # No render produces the callback's image, so its pane never waits for one, even when the image never
        # changes: once the scene publishes, nothing needs a render, and the visible callback pane alone does not
        # ask the scene to render.
        # The scene still owes its first render, but only its own visible pane would ask for it.
        assert viewer.needs_render and not scene.visible and not viewer.should_render()
        scene.capture_id = 1
        viewer.control()
        assert not viewer.needs_render and not viewer.should_render(scene_changed=True)
        # Showing the callback pane again asks for no render either.
        for visible in (False, True):
            update = {"id": pane, "visible": visible, "width": 4, "height": 3}
            request(viewer, f"/managed-viewports/update?session={owner}", update)
            viewer.control()
        assert lab.visible and not viewer.needs_render
        # Once the scene's client has drawn and caught up, the callback pane's images and visibility changes never
        # ask the scene for another frame.
        scene_owner, scene_pane = open_pane(viewer, source="scene")
        viewer.control()
        scene_headers = wait_for_frame(viewer, scene_owner, scene_pane)[2]
        presented = {"id": scene_pane, "capture": scene_headers["X-Frame-capture"]}
        request(viewer, f"/managed-frame/presented?session={scene_owner}", presented)
        for _ in range(2):
            scene.capture_id += 1
            viewer.control()
        assert viewer.ready and scene.visible and not viewer.frame_requested
        frames.append(ViewportFrame(pixels=np.full((3, 4, 4), 11, dtype=np.uint8), frame_id=11, generation=1))
        wait_for_frame(viewer, owner, pane, frame_id=11)
        assert not viewer.frame_requested and not viewer.should_render(scene_changed=True)
        for visible in (False, True):
            update = {"id": pane, "visible": visible, "width": 4, "height": 3}
            request(viewer, f"/managed-viewports/update?session={owner}", update)
            viewer.control()
        assert not viewer.frame_requested and not viewer.should_render(scene_changed=True)
    with pytest.raises(ValueError, match="Stage and property panels"):
        Viewer(lab, ViewerConfig(desktop=False, panels=("viewports", "stage")))
    with Viewer(lab, ViewerConfig(desktop=False)) as viewer:
        assert not viewer.needs_render
        assert viewer.read_frame().frame_id == frames[-1].frame_id
        owner, pane = open_pane(viewer, source="lab")
        viewer.control()
        assert lab.visible and not viewer.needs_render
        headers = wait_for_frame(viewer, owner, pane)[2]
        request(
            viewer, f"/managed-frame/presented?session={owner}", {"id": pane, "capture": headers["X-Frame-capture"]}
        )
        # A client drew, but no frame of a callback viewport comes from rendering the scene, so none is requested.
        assert viewer.ready and not viewer.frame_requested and not viewer.should_render(scene_changed=True)
        # A new callback image reaches the client without requesting a render either.
        frames.append(ViewportFrame(pixels=np.full((3, 4, 4), 12, dtype=np.uint8), frame_id=12, generation=1))
        assert int(wait_for_frame(viewer, owner, pane, frame_id=12)[2]["X-Frame-frame-id"]) == 12
        assert not viewer.frame_requested and not viewer.should_render(scene_changed=True)
    lab.close()


def test_scheduled_control_flushes_every_viewport_in_the_activation(
    output: Output,
) -> None:
    """Attached control writes each viewport's camera through the activation's simulation view.

    Args:
        output: Synthetic image source.
    """
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import make_simulation

    writes = []

    def writer(path: str) -> Callable[..., None]:
        def write(matrix: Any, *, context: Any) -> None:
            assert isinstance(context, ISimulationView)
            writes.append(path)
            context.write(path, "pose", np.asarray(matrix).reshape(1, 16))

        return write

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "A" {}\ndef Xform "B" {}')
    viewports = [
        bind_viewport(output, "a", writer("/A"), navigation=CameraNavigation(path="/ViewportCamera")),
        bind_viewport(output, "b", writer("/B"), navigation=CameraNavigation(path="/ViewportCamera")),
    ]
    try:
        with Viewer(viewports, ViewerConfig(desktop=False)) as viewer:
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("viewer_control", viewer.control, position=1)
                simulation.step(1)
                assert sorted(writes) == ["/A", "/B"]
                for path in ("/A", "/B"):
                    np.testing.assert_allclose(
                        stage.read(path, "pose").numpy().ravel(),
                        CameraNavigation(path="/ViewportCamera").orbit.matrix(),
                    )
    finally:
        stage.close()
