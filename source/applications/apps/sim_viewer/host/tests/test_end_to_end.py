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

"""End to end: the host process serving the sample scene, driven over HTTP. Needs a GPU."""

from __future__ import annotations

import array
import http.client
import importlib.util
import itertools
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest
from isaacsim.viewports.authoring import OrbitCamera, framing_distance, standard_view_angles

pytest.importorskip("isaacsim.rendering.full.rtx")

HOST = Path(__file__).resolve().parents[1] / "host.py"
FRAME_NS = 16_666_667
JPEG, PNG = b"\xff\xd8", b"\x89PNG"
TOKEN = "end-to-end-launch-token-0123456789"
#: Render mode the viewer offers for each renderer.
MODES = {"full.rtx": "RealTimePathTracing", "lite.vk": "Lit", "lite.gl": "OpenGL"}
#: Linux ``prctl`` option that sends a signal when the thread that started the process exits.
PR_SET_PDEATHSIG = 1
#: Runs in a new single-threaded interpreter, then replaces itself with the host, keeping its process id. Linux
#: ``prctl(PR_SET_PDEATHSIG)`` makes the kernel send SIGTERM when the thread that started it exits, and the signal
#: survives the exec; if that thread already exited, the host is not started.
EXIT_WITH_PARENT = (
    "import ctypes, os, signal, sys\n"
    f"if ctypes.CDLL(None, use_errno=True).prctl({PR_SET_PDEATHSIG}, signal.SIGTERM) != 0:\n"
    "    raise OSError(ctypes.get_errno(), 'prctl(PR_SET_PDEATHSIG) failed')\n"
    "if os.getppid() != int(sys.argv[1]):\n"
    "    sys.stderr.write('the test process that started this host exited first\\n')\n"
    "    os._exit(1)\n"
    "os.execv(sys.argv[2], sys.argv[2:])\n"
)


def launch(renderer: str, presentation: str = "auto", arguments: tuple[str, ...] = ()) -> subprocess.Popen[str]:
    """Start a host process that cannot outlive this test process.

    The host is tied to the calling thread, so start it from a thread that lives as long as the host.

    Args:
        renderer: Renderer the host starts with.
        presentation: Presentation mode passed to the host.
        arguments: More command-line arguments for the host.

    Returns:
        The host process, with stdout and stderr on one text pipe.
    """
    exit_with_parent = [sys.executable, "-c", EXIT_WITH_PARENT, str(os.getpid())] if sys.platform == "linux" else []
    return subprocess.Popen(
        [
            *exit_with_parent,
            sys.executable,
            str(HOST),
            "--serve",
            "--renderer",
            renderer,
            "--presentation",
            presentation,
            "--port",
            "0",
            "--ui-backend",
            "web",
            "--view-resolution",
            "320x240",
            *arguments,
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "ISAACSIM_APP_TOKEN": TOKEN},
    )


class Host:
    """A host process and a small HTTP client for it.

    Args:
        renderer: Test input for renderer.
        presentation: Presentation mode passed to the host.
        arguments: More command-line arguments for the host.
    """

    def __init__(self, renderer: str, *, presentation: str = "auto", arguments: tuple[str, ...] = ()) -> None:
        self.renderer = renderer
        self.process = launch(renderer, presentation, arguments)
        self.lines: list[str] = []
        self.ready = threading.Event()
        self.port = 0
        self.stopping = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()
        # Callers only stop a host they received, so a failed start must stop its own process.
        try:
            if not self.ready.wait(240) or not self.port:
                raise RuntimeError("the host did not report SERVICE_READY:\n" + "".join(self.lines[-40:]))
            self.session = self.post("/connect", {"role": "constructor", "token": TOKEN})[1]["session_id"]
            threading.Thread(target=self._renew, daemon=True).start()
            self.open_view(0)
            # SERVICE_READY announces the HTTP listener. The first RTX view can still need
            # several minutes to compile shaders on a machine with an empty cache.
            wait_until(self._first_view_active, timeout_s=600 if renderer == "full.rtx" else 240)
        except BaseException:
            self.stop()
            raise

    def open_view(self, view: int) -> tuple[int, Any]:
        """Open a manager-owned renderer subscription for this test client.

        Args:
            view: Client-local pane number.

        Returns:
            HTTP status and initial managed pane state.
        """
        result = self.post(
            f"/managed-viewports/open?session={self.session}",
            {"id": f"pane-{view}", "source": self.renderer},
        )
        self.post(
            f"/managed-viewports/update?session={self.session}",
            {"id": f"pane-{view}", "visible": True, "width": 320, "height": 240},
        )
        return result

    def _first_view_active(self) -> bool:
        """Fail immediately on a host error while waiting for the initial renderer."""
        state = self.state()
        assert state["failure"] is None, (state["failure"], self.lines[-20:])
        if state["views"][0]["active"]:
            return True
        status, panes = self.get("/managed-viewports")
        assert status == 200 and panes["viewports"], panes
        pane = panes["viewports"][0]
        assert pane["phase"] != "failed", (pane, self.lines[-20:])
        return False

    def _renew(self) -> None:
        """Renew this client's managed viewport subscriptions, as a client polls while it has open panes.

        The module-scoped host outlives the 60 second subscription lease, and a renderer can take longer than that
        to load, so renewal runs for the life of the host rather than from the test's own requests.
        """
        while not self.stopping.wait(5.0):
            try:
                status, _, body = self.request("GET", "/managed-viewports")
            except OSError as error:
                self.lines.append(f"[test] managed viewport renewal failed: {error}\n")
            else:
                if status != 200:
                    self.lines.append(f"[test] managed viewport renewal answered {status}: {body[:200]!r}\n")

    def _read(self) -> None:
        for line in self.process.stdout:
            self.lines.append(line)
            if line.startswith("serving  http://"):
                self.port = int(line.rsplit(":", 1)[1])
            if line.strip() == "SERVICE_READY":
                self.ready.set()
        self.ready.set()

    def request(self, method: str, path: str, body: Any = None) -> tuple[int, dict[str, str], bytes]:
        """Provide request behavior for the test.

        Args:
            method: HTTP method.
            path: Absolute prim or resource path.
            body: Test input for body.

        Returns:
            Value supplied by the test fixture.
        """
        if method == "GET" and hasattr(self, "session") and "session=" not in path:
            path += ("&" if "?" in path else "?") + f"session={self.session}"
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=60)
        try:
            payload = None if body is None else json.dumps(body).encode()
            headers = {"Content-Type": "application/json"} if method == "POST" else {}
            connection.request(method, path, body=payload, headers=headers)
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally:
            connection.close()

    def get(self, path: str) -> tuple[int, Any]:
        """Provide get behavior for the test.

        Args:
            path: Absolute prim or resource path.

        Returns:
            Value supplied by the test fixture.
        """
        status, _, body = self.request("GET", path)
        return status, json.loads(body)

    def post(self, path: str, body: Any) -> tuple[int, Any]:
        """Provide post behavior for the test.

        Args:
            path: Absolute prim or resource path.
            body: Test input for body.

        Returns:
            Value supplied by the test fixture.
        """
        status, _, raw = self.request("POST", path, body)
        return status, json.loads(raw)

    def write_property(self, name: str, value: Any, *, actor: str | None = None) -> tuple[int, Any]:
        """Write one typed cube property through the standard data endpoint."""
        identity = self.get("/simulations")[1]["simulations"][0]["simulation_id"]
        return self.post(
            f"/simulations/{identity}/world-state:write?session={actor or self.session}",
            {
                "write": [
                    {
                        "update": {
                            "keys": {"packed_string": {"values": ["/World/Cube"]}},
                            "attributes": [name],
                            "columns": [{"packed_double": {"values": [value]}}],
                        }
                    }
                ]
            },
        )

    def read_camera(self, view: int = 0, *, actor: str | None = None) -> dict[str, Any]:
        """Read viewport identities and the published free-camera pose."""
        status, configuration = self.get(f"/viewport?view={view}&session={actor or self.session}")
        assert status == 200, configuration
        cameras = configuration["cameras"]
        pose = self.read_world_state_values([cameras["free"]], ["omni:xform", "focusDistance", "omni:resetXformStack"])[
            cameras["free"]
        ]
        return {"cameras": cameras, "pose": pose}

    def write_camera(self, pose: OrbitCamera, view: int = 0, *, actor: str | None = None) -> None:
        """Publish a world-space spectator pose and verify its data readback."""
        owner = actor or self.session
        status, configuration = self.get(f"/viewport?view={view}&session={owner}")
        assert status == 200, configuration
        path = configuration["cameras"]["free"]
        identity = self.get("/simulations")[1]["simulations"][0]["simulation_id"]
        status, result = self.post(
            f"/simulations/{identity}/world-state:write?session={owner}",
            {
                "write": [
                    {
                        "update": {
                            "keys": {"packed_string": {"values": [path]}},
                            "attributes": ["omni:xform", "focusDistance", "omni:resetXformStack"],
                            "columns": [
                                {"packed_matrix4d": {"values": [list(pose.matrix())]}},
                                {"packed_float": {"values": [pose.distance]}},
                                {"packed_bool": {"values": [True]}},
                            ],
                        }
                    }
                ]
            },
        )
        assert status == 200, result
        published = self.read_camera(view, actor=owner)["pose"]
        assert published["omni:xform"] == pytest.approx(pose.matrix())
        assert published["focusDistance"] == pytest.approx(pose.distance)
        assert published["omni:resetXformStack"] is True

    def control(self, verb: str, **args: Any) -> None:
        """Submit a simulation control action for the test.

        Args:
            verb: Test input for verb.
            **args: Positional arguments forwarded to the test double.
        """
        assert verb in {"play", "pause", "step", "stop"}
        identity = self.get("/simulations")[1]["simulations"][0]["simulation_id"]
        action = "resume" if verb == "play" else verb
        expected = 202 if verb in {"step", "stop"} else 204
        assert self.request("POST", f"/simulations/{identity}:{action}?session={self.session}", args)[0] == expected

    def state(self) -> dict[str, Any]:
        """Provide state behavior for the test.

        Returns:
            Current presentation and lifecycle state.
        """
        return self.get("/state")[1]

    def frame(self, stream: str, newer_than: int | None = None) -> tuple[int, dict[str, str], bytes]:
        """Provide frame behavior for the test.

        Args:
            stream: Registered stream identifier.
            newer_than: Test input for newer than.

        Returns:
            Value supplied by the test fixture.
        """
        query = f"/frame?id={stream}" + (f"&newer_than={newer_than}&timeout_s=10" if newer_than is not None else "")
        return self.request("GET", query)

    def read_world_state_values(self, paths: list[str], names: list[str]) -> dict:
        """Read current world-state attributes grouped by prim path.

        Args:
            paths: Absolute prim paths to read.
            names: Attribute names to project.

        Returns:
            Attribute values keyed by prim path and attribute name.
        """
        route = f"/simulations/{self.get('/simulations')[1]['simulations'][0]['simulation_id']}/world-state"
        status, result = self.post(
            route + ":read",
            {
                "read": {
                    "select": ["usd-path", *names],
                    "filter": {
                        "predicates": [
                            {
                                "attribute": "usd-path",
                                "op": "IN",
                                "values": {"packed_string": {"values": paths}},
                            }
                        ]
                    },
                }
            },
        )
        assert status == 200, result
        rows = {}
        for group in result["result_sets"]:
            columns = {
                name: next(iter(column.values()))["values"]
                for name, column in zip(group["attributes"], group["columns"], strict=True)
            }
            for index, path in enumerate(columns.pop("usd-path")):
                rows.setdefault(path, {}).update({name: values[index] for name, values in columns.items()})
        return rows

    def stop(self) -> None:
        """Stop the host process, killing it if it does not exit, even when interrupted while waiting."""
        self.stopping.set()
        try:
            self.process.terminate()
            self.process.wait(30)
        except subprocess.TimeoutExpired:
            pass
        finally:
            if self.process.poll() is None:
                self.process.kill()
                self.process.wait()


def reset_since(host: Host, generation: int) -> bool:
    """Return whether a world newer than ``generation`` has opened and rendered.

    A reset advances the generation before it reopens the world, so the generation alone does not say it finished.

    Args:
        host: Running host.
        generation: Generation before the reset.

    Returns:
        True once the reset has finished.
    """
    state = host.state()
    return state["generation"] > generation and not state["resetting"] and not state["scene"]["loading"]


@pytest.fixture(scope="module", params=["lite.gl", "full.rtx"])
def host(request: pytest.FixtureRequest) -> Iterator[Host]:
    """Provide host behavior for the test.

    Args:
        request: Test input for request.

    Yields:
        The initialized test resource, released after the test.
    """
    instance = Host(request.param)
    try:
        wait_until(lambda: not instance.state()["scene"]["loading"], timeout_s=240)
        assert instance.state()["failure"] is None, instance.lines[-20:]
        yield instance
    finally:
        instance.stop()


@pytest.fixture(scope="module")
def stream(host: Host) -> str:
    """Provide stream behavior for the test.

    Args:
        host: Test input for host.

    Returns:
        Value supplied by the test fixture.
    """
    return host.get("/capabilities")[1]["view_streams"][0]["stream"]


def wait_until(condition: Callable[[], bool], timeout_s: float = 15.0) -> None:
    """Provide wait until behavior for the test.

    Args:
        condition: Test input for condition.
        timeout_s: Maximum wait in seconds.
    """
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "condition not met in time"
        time.sleep(0.05)


def test_health_capabilities_and_state(host: Host) -> None:
    """Verify health capabilities and state.

    Args:
        host: Test input for host.
    """
    assert host.get("/health") == (200, {"ok": True})
    capabilities = host.get("/capabilities")[1]
    assert capabilities["verbs"] == ["pause", "play", "step", "stop"]
    assert capabilities["view_capacity"] is None and capabilities["active_views"] == [0]
    assert capabilities["renderer"] == host.renderer and "png" in capabilities["encodings"]
    state = host.state()
    assert state["failure"] is None and state["scene"]["path"].endswith("falling_cube.usda")
    assert len(state["views"]) == 1 and state["views"][0]["active"]
    assert any(line.startswith("client   http://") and f"token={TOKEN}" in line for line in host.lines)
    status, refused = host.post("/connect", {"role": "constructor", "token": "guess"})
    assert status == 403 and refused["code"] == "token_required"
    assert host.post("/connect", {"role": "operator"})[0] == 201


def test_the_stage_tree_hides_viewer_prims(host: Host) -> None:
    """Verify the stage tree hides viewer prims.

    Args:
        host: Test input for host.
    """
    roots = host.read_world_state_values(["/"], ["usd-children"])["/"]["usd-children"]
    hidden = host.state()["data_api"]["hidden_roots"]
    visible = [path for path in roots if path not in hidden and not path.rsplit("/", 1)[-1].startswith("__")]
    assert visible == ["/World"]
    children = host.read_world_state_values(["/World"], ["usd-children"])["/World"]["usd-children"]
    assert "/World/Cube" in children
    assert host.read_world_state_values(["/World/Cube"], ["usd-prim-type"])["/World/Cube"]["usd-prim-type"] == "Cube"
    assert host.read_world_state_values(["/Missing"], ["usd-children"]) == {}


def test_prim_properties_and_edits(host: Host) -> None:
    """Verify prim properties and edits.

    Args:
        host: Test input for host.
    """
    attributes = host.read_world_state_values(["/World/Cube"], ["size", "xformOp:translate"])["/World/Cube"]
    assert attributes["xformOp:translate"] == [0.0, 0.0, 3.0]
    status, result = host.write_property("size", 1.5)
    assert (status, result) == (200, {})
    attributes = host.read_world_state_values(["/World/Cube"], ["size", "xformOp:translate"])["/World/Cube"]
    assert attributes["size"] == 1.5
    status, error = host.write_property("size", [1, 2])
    assert status == 400 and error["code"] == "INVALID_ARGUMENT"
    observer = host.post("/connect", {"role": "observer"})[1]["session_id"]
    assert host.write_property("size", 1, actor=observer)[0] == 403


def test_frames_are_images(host: Host, stream: str) -> None:
    """Verify frames are images.

    Args:
        host: Test input for host.
        stream: Registered stream identifier.
    """
    status, headers, payload = host.frame(stream)
    assert status == 200 and (payload[:2] == JPEG or payload[:4] == PNG)
    assert headers["Content-Type"] in ("image/png", "image/jpeg")
    assert (headers["X-Frame-width"], headers["X-Frame-height"]) == ("320", "240")


def test_moving_the_camera_changes_the_next_frames_and_picks_the_cube(host: Host, stream: str) -> None:
    """Verify moving the camera changes the next frames and picks the cube.

    Args:
        host: Test input for host.
        stream: Registered stream identifier.
    """
    _, headers, before = host.frame(stream)
    state_before = host.state()
    assert state_before["run_state"] in ("stopped", "paused")
    cube = host.read_world_state_values(["/World/Cube"], ["omni:fabric:worldMatrix", "size"])["/World/Cube"]
    target = tuple(cube["omni:fabric:worldMatrix"][12:15])
    assert target == (0.0, 0.0, 3.0)
    pose = OrbitCamera(target, framing_distance(cube["size"] * 3**0.5 / 2), *standard_view_angles("perspective"))
    host.write_camera(pose)
    cursor = int(headers["X-Frame-frame-id"])
    changed = False
    deadline = time.monotonic() + 15
    while not changed and time.monotonic() < deadline:
        _, headers, after = host.frame(stream, newer_than=cursor)
        cursor = int(headers.get("X-Frame-frame-id", cursor))
        changed = after != before and len(after) > 0
    assert changed
    # The new view was rendered by a presentation frame: simulation time stayed where it was.
    state_after = host.state()
    assert state_after["sim_time_ns"] == state_before["sim_time_ns"]
    assert state_after["presentation_time_ns"] > state_before["presentation_time_ns"]
    assert headers["X-Frame-sim-time-ns"] == str(state_before["sim_time_ns"])
    assert host.post("/pick?view=0", {"x": 0.5, "y": 0.5})[1]["code"] == "no_session"
    status, pick = host.post(f"/pick?view=0&session={host.session}", {"x": 0.5, "y": 0.5})
    assert status == 200 and pick["hits"][0]["prim_path"] == "/World/Cube"
    status, corner = host.post(
        f"/pick?view=0&session={host.session}", {"left": 0.0, "top": 0.0, "right": 0.02, "bottom": 0.02}
    )
    if host.renderer == "lite.gl":
        # OpenGL picks points only, and reports no world position or distance.
        assert status == 501 and corner["code"] == "unsupported_pick"
        assert "world_position" not in pick["hits"][0] and "distance" not in pick["hits"][0]
    else:
        assert status == 200 and corner["hits"] == []
    assert pick["hits"][0]["object_id"] == "/World/Cube"
    status, managed = host.post(
        f"/managed-viewports/pick?session={host.session}", {"id": "pane-0", "request": {"x": 0.5, "y": 0.5}}
    )
    assert status == 200 and managed["hits"][0]["object_id"] == "/World/Cube"
    status, capabilities = host.post(
        f"/managed-viewports/picking-capabilities?session={host.session}", {"id": "pane-0"}
    )
    assert status == 200 and capabilities["point"]
    assert capabilities["region"] == (host.renderer == "full.rtx")
    assert host.state()["views"][0]["renderer"]["picking"] is True
    assert host.post(f"/pick?view=0&session={host.session}", {"x": 0, "y": 0})[1]["hits"] == []
    assert host.post(f"/pick?view=0&session={host.session}", {"x": 0.5, "y": 0.5, "generation": -1})[0] == 409
    assert host.post(f"/pick?view=0&session={host.session}", {"x": "left"})[0] == 400
    host.write_camera(pose.orbit(10, 0))
    assert host.post(f"/viewport?view=0&session={host.session}", {"warp": 1})[0] == 400


def test_play_pause_and_step_advance_time(host: Host) -> None:
    """Verify play pause and step advance time.

    Args:
        host: Test input for host.
    """
    host.control("play")
    # Play can rebuild physics from authored edits before the clock starts advancing.
    wait_until(lambda: host.state()["run_state"] == "playing" and host.state()["sim_time_ns"] > 0)
    start = host.state()["sim_time_ns"]
    time.sleep(1.0)
    played = host.state()["sim_time_ns"] - start
    # Rendering and physics share the schedule; loaded GPUs need not run in real time.
    wait_until(lambda: host.state()["sim_time_ns"] > start)
    assert played < 1.5e9
    host.control("pause")
    wait_until(lambda: host.state()["run_state"] == "paused")
    frozen = host.state()["sim_time_ns"]
    time.sleep(0.3)
    assert host.state()["sim_time_ns"] == frozen
    host.control("step")
    wait_until(lambda: host.state()["sim_time_ns"] != frozen)
    assert host.state()["sim_time_ns"] - frozen == pytest.approx(FRAME_NS, abs=1)
    stepped = host.state()["sim_time_ns"]
    host.control("step", count=5)
    wait_until(lambda: host.state()["sim_time_ns"] != stepped)
    time.sleep(0.3)
    # Exactly five frames of simulation time, on the 60 Hz cadence.
    frames = round(stepped * 60 / 1e9)
    assert host.state()["sim_time_ns"] == (2 * (frames + 5) * 1_000_000_000 + 60) // 120


def test_viewport_lifecycle_and_framed_images(host: Host) -> None:
    """Verify viewport lifecycle and framed images.

    Args:
        host: Test input for host.
    """
    status, result = host.open_view(1)
    assert status == 200
    wait_until(lambda: len(host.get("/capabilities")[1]["view_streams"]) == 2)
    streams = host.get("/capabilities")[1]["view_streams"]
    assert [entry["index"] for entry in streams] == [0, 1]
    connection = http.client.HTTPConnection("127.0.0.1", host.port, timeout=30)
    try:
        connection.request("GET", f"/stream?id={streams[1]['stream']}&max_rate_hz=30&session={host.session}")
        response = connection.getresponse()
        assert response.status == 200
        assert response.getheader("Content-Type") == "application/x-isaacsim-frames"
        metadata_size, image_size = struct.unpack("!II", response.read(8))
        metadata = json.loads(response.read(metadata_size))
        image = response.read(image_size)
        assert metadata["encoding"] in ("png", "jpeg") and len(image) == image_size > 0
        assert response.getheader("Connection") == "close"
        status, result = host.post(f"/managed-viewports/close?session={host.session}", {"id": "pane-1"})
        assert status == 200
        wait_until(lambda: len(host.state()["views"]) == 1)
        # Deactivating ends the stream, so the client sees end-of-stream and rebinds.
        response.read()
    finally:
        connection.close()
    assert host.post(f"/viewport?view=1&session={host.session}", {"camera": None})[1]["code"] == "unknown_view"


def test_resize_and_render_vars(host: Host, stream: str) -> None:
    """Verify resize and render vars.

    Args:
        host: Test input for host.
        stream: Registered stream identifier.
    """
    status, size = host.post(
        f"/managed-viewports/update?session={host.session}",
        {"id": "pane-0", "visible": True, "width": 400, "height": 10},
    )
    assert status == 200
    wait_until(lambda: host.get("/viewport?view=0")[1]["height"] == 240)
    wait_until(lambda: host.frame(stream)[1].get("X-Frame-width") == "320")
    report = host.get("/rendervars?view=0")[1]
    assert [entry["name"] for entry in report["vars"]] == ["LdrColor"] and report["vars"][0]["active"]
    assert host.post(f"/rendervars?view=0&session={host.session}", {"result_id": None})[0] == 200


def test_falling_cube_camera_render_vars(host: Host, tmp_path: Path) -> None:
    """Discover camera outputs and keep rendering supported color and numeric previews.

    Args:
        host: Running viewer host.
        tmp_path: Directory for captured output images.
    """
    try:
        camera = "/World/ViewportCamera"
        assert host.post(f"/viewport?view=0&session={host.session}", {"camera": camera})[0] == 200
        report = host.get("/rendervars?view=0")[1]
        assert "vars" in report, report
        authored = [entry for entry in report["vars"] if entry["product"] == "/Render/Viewport"]
        assert authored, (report, host.get("/prim/metadata?path=/Render/Viewport"))
        assert [entry["name"] for entry in authored] == [
            "LdrColor",
            "DistanceToImagePlaneSD",
            "DistanceToCameraSD",
            "DepthSD",
            "NormalSD",
        ]
        assert [entry["selectable"] for entry in authored] == [True, True] + [host.renderer == "full.rtx"] * 3
        assert all(entry["camera"] == camera for entry in authored)
        assert all(entry["source"] == "stage" for entry in report["vars"])
        assert report["vars"][0]["active"]
        assert all(entry["resolution"] == [1280, 720] for entry in authored)
        if host.renderer == "lite.gl":
            assert host.state()["views"][0]["stream_id"] == "/Render/Viewport:LdrColor"
            assert all("did not produce" in entry["unsupported_reason"] for entry in authored[2:]), [
                entry.get("unsupported_reason") for entry in authored
            ]
        supported = [item for item in authored if item["selectable"]]
        for entry in supported + supported[:1]:
            assert (
                host.post(
                    f"/managed-viewports/update?session={host.session}",
                    {"id": "pane-0", "visible": True, "width": 320, "height": 240},
                )[0]
                == 200
            )
            status, result = host.post(f"/rendervars?view=0&session={host.session}", {"result_id": entry["result_id"]})
            assert status in (200, 202), result
            view = host.state()["views"][0]
            assert view["output"]["result_id"] == entry["result_id"]
            try:
                wait_until(lambda: host.frame(view["stream_id"])[1].get("X-Frame-width") == "1280")
            except AssertionError:
                pytest.fail(f"{entry['name']} has no preview: {host.state()}\n{''.join(host.lines[-30:])}")
            status, headers, pixels = host.frame(view["stream_id"])
            assert status == 200 and pixels.startswith(JPEG), (entry, host.state(), host.lines[-30:])
            assert (headers["X-Frame-width"], headers["X-Frame-height"]) == ("1280", "720")
            assert view["stream_id"] == f"/Render/Viewport:{entry['name']}"
            assert view["render_product_path"] == "/Render/Viewport"
            metadata = json.loads(headers["X-Frame-Metadata"])
            assert metadata["capture"]["source"] == view["stream_id"]
            capture = int(metadata["capture"]["sequence"])
            # A new renderer capture must arrive after stepping, while pane resizing preserves sensor dimensions.
            assert (
                host.post(
                    f"/managed-viewports/update?session={host.session}",
                    {"id": "pane-0", "visible": True, "width": 344, "height": 240},
                )[0]
                == 200
            )

            def newer_capture() -> bool:
                status, headers, _ = host.frame(view["stream_id"])
                return (
                    status == 200
                    and int(json.loads(headers["X-Frame-Metadata"])["capture"]["sequence"]) > capture
                    and (headers["X-Frame-width"], headers["X-Frame-height"]) == ("1280", "720")
                )

            # The renderer runs at its own cadence, so a single physics step may fall between its captures.
            for _ in range(8):
                host.control("step")
                try:
                    wait_until(newer_capture, timeout_s=2.0)
                    break
                except AssertionError:
                    continue
            else:
                pytest.fail(f"{entry['name']} produced no capture after stepping: {host.state()}")
            assert host.state()["failure"] is None
            _, _, rendered = host.frame(view["stream_id"])
            (tmp_path / f"{entry['name']}.jpg").write_bytes(rendered)
            if entry["name"] != "LdrColor":
                assert rendered != (tmp_path / "LdrColor.jpg").read_bytes(), "numeric preview still shows color"
        assert not any('A render var with sourceName "LdrColor" is already present' in line for line in host.lines)
        assert host.post(f"/viewport?view=0&session={host.session}", {"camera": None})[0] == 200
        assert host.state()["views"][0]["output"] is None
        assert [entry["source"] for entry in host.get("/rendervars?view=0")[1]["vars"]] == ["presentation"]
    finally:
        assert host.post(f"/viewport?view=0&session={host.session}", {"camera": None})[0] == 200


def test_web_client_is_served(host: Host) -> None:
    """Verify web client is served.

    Args:
        host: Test input for host.
    """
    status, headers, _ = host.request("GET", "/index.html")
    assert status == 200 and headers["Content-Type"].startswith("text/html")
    assert host.request("GET", "/app/index.js")[0] == 200


def test_stop_resets_the_world_and_preserves_authored_properties(host: Host) -> None:
    """Verify stop resets simulation time while retaining authored properties.

    Args:
        host: Test input for host.
    """
    before = host.read_world_state_values(["/World/Cube"], ["size", "xformOp:translate"])["/World/Cube"]
    generation = host.state()["generation"]
    host.control("stop")
    wait_until(lambda: reset_since(host, generation) and host.state()["presentation_time_ns"] > 0)
    state = host.state()
    assert state["run_state"] == "stopped" and state["failure"] is None and state["sim_time_ns"] == 0
    attributes = host.read_world_state_values(["/World/Cube"], ["size", "xformOp:translate"])["/World/Cube"]
    assert attributes["size"] == before["size"]


def test_two_clients_own_their_viewports_while_sharing_the_simulation(host: Host) -> None:
    """Navigate, resize, select, and disconnect one client without disturbing the other.

    Args:
        host: Running viewer host.
    """
    status, connected = host.post("/connect", {"role": "observer"})
    assert status == 201
    second = connected["session_id"]
    try:
        status, pane = host.post(f"/managed-viewports/open?session={second}", {"source": host.renderer})
        assert status == 200
        assert (
            host.post(
                f"/managed-viewports/update?session={second}",
                {"id": pane["id"], "visible": True, "width": 160, "height": 120},
            )[0]
            == 200
        )
        wait_until(lambda: host.get(f"/state?session={second}")[1]["views"][0]["active"])
        original = host.read_camera()
        host.write_camera(OrbitCamera((0, 0, 0), 15, *standard_view_angles("top")), actor=second)
        assert host.read_camera() == original
        first_state = host.state()
        other = host.get(f"/state?session={second}")[1]
        assert other["views"][0]["cameras"]["free"] != first_state["views"][0]["cameras"]["free"]
        # A pane's requested size does not resize its authored product.
        assert other["views"][0]["viewport"] == {"width": 320, "height": 240}
        assert other["views"][0]["stream_id"] != first_state["views"][0]["stream_id"]
        foreign = first_state["views"][0]["stream_id"]
        assert host.request("GET", f"/frame?id={foreign}&session={second}")[0] == 404
        assert host.post(f"/selection?session={second}", {"paths": ["/World/Cube"]})[0] == 200
        assert host.post(f"/selection?session={host.session}", {"paths": []})[0] == 200
        assert host.post(f"/viewport?session={second}&view=0", {"camera": "/World/ViewportCamera"})[0] == 200
        assert host.read_camera() == original
        assert host.get(f"/viewport?view=0&session={second}")[1]["cameras"]["active"] == "/World/ViewportCamera"
        generation = host.state()["generation"]
        host.control("play")
        wait_until(lambda: host.get(f"/state?session={second}")[1]["sim_time_ns"] > 0)
        host.control("pause")
        wait_until(lambda: host.state()["run_state"] == "paused")
        assert host.get(f"/state?session={second}")[1]["sim_time_ns"] == host.state()["sim_time_ns"]
        assert host.state()["generation"] == generation
    finally:
        assert host.post(f"/disconnect?session={second}", {})[0] == 200
    assert host.state()["views"][0]["active"]
    assert host.get(f"/viewport?view=0&session={second}")[0] == 401


def test_live_drag_keeps_frame_calibration_while_simulation_runs(host: Host) -> None:
    """Apply a live drag and retain matching gizmo transforms in the rendered frames.

    Args:
        host: Running viewer host.
    """
    host.control("play")
    wait_until(lambda: host.state()["run_state"] == "playing")
    generation = host.state()["generation"]
    assert host.post(f"/selection?session={host.session}", {"paths": ["/World/Cube"]})[0] == 200
    gesture = f"drag-{time.monotonic_ns()}"

    def send(action: str, sequence: int, **pose: Any) -> dict[str, Any]:
        identifier = f"{gesture}-{sequence}"
        body = {
            "action": action,
            "paths": ["/World/Cube"],
            "generation": generation,
            "gesture": gesture,
            "command_id": identifier,
            "sequence": sequence,
            "at_ns": None,
            **pose,
        }
        status, accepted = host.post(f"/manipulation?session={host.session}", body)
        if status == 200:
            assert accepted["state"] == "applied", accepted
            return accepted
        assert status == 202, accepted
        receipt = {}

        def applied() -> bool:
            nonlocal receipt
            receipt = host.get(f"/manipulation/command?id={identifier}&generation={generation}")[1]
            assert receipt["state"] not in ("rejected", "failed"), receipt
            return receipt["state"] == "applied"

        wait_until(applied)
        return receipt

    begun = send("begin", 0)
    try:
        start = host.state()["sim_time_ns"]
        for sequence in range(1, 4):
            pose = [sequence * 0.1, 0, 4]
            receipt = send("update", sequence, position=pose, orientation=begun["orientation"])
            assert receipt["position"] == pytest.approx(pose)
        stream = host.state()["views"][0]["stream_id"]

        # Calibration follows physics, which integrates gravity after the live pose write.
        def captured_pose() -> bool:
            status, headers, _ = host.frame(stream)
            if status != 200:
                return False
            capture = json.loads(headers["X-Frame-Metadata"])["capture"]
            transform = capture["transforms"].get("/World/Cube")
            return (
                capture["camera"] is not None
                and transform is not None
                and transform[12:15] == pytest.approx(pose, abs=0.02)
            )

        wait_until(captured_pose)
        assert host.state()["sim_time_ns"] > start
    finally:
        send("end", 4)
        host.post(f"/selection?session={host.session}", {"paths": []})
        host.control("pause")


def test_two_perspective_panes_allocate_and_release_independently(host: Host) -> None:
    """Create, navigate, reset, and retire independent panes during a shared simulation.

    Args:
        host: Running viewer host.
    """
    second = host.post("/connect", {"role": "constructor", "token": TOKEN})[1]["session_id"]
    suffix = f"session={second}"
    assert host.get(f"/state?{suffix}")[1]["views"] == []
    generation = host.state()["generation"]
    host.control("play")
    try:
        panes = []
        for _ in range(2):
            status, pane = host.post(f"/managed-viewports/open?{suffix}", {"source": host.renderer})
            assert status == 200
            panes.append(pane["id"])
            assert (
                host.post(
                    f"/managed-viewports/update?{suffix}",
                    {"id": pane["id"], "visible": True, "width": 200, "height": 150},
                )[0]
                == 200
            )
        wait_until(lambda: all(v["active"] for v in host.get(f"/state?{suffix}")[1]["views"]))
        perspective = OrbitCamera((0, 0, 0), 15, *standard_view_angles("perspective"))
        for i in range(2):
            host.write_camera(perspective, i, actor=second)
        before = host.read_camera(1, actor=second)
        host.write_camera(perspective.orbit(40, 20).dolly(1), actor=second)
        assert host.read_camera(1, actor=second) == before
        views = host.get(f"/state?{suffix}")[1]["views"]
        assert views[0]["cameras"]["free"] != views[1]["cameras"]["free"]
        images = []
        for view in views:
            status, _, image = host.request("GET", f"/frame?id={view['stream_id']}&timeout_s=5&{suffix}")
            assert status == 200 and image.startswith((PNG, JPEG))
            images.append(image)
        # Camera writes and image publication are asynchronous; wait for a rendered change.
        wait_until(
            lambda: host.request("GET", f"/frame?id={views[0]['stream_id']}&timeout_s=5&{suffix}")[2]
            != host.request("GET", f"/frame?id={views[1]['stream_id']}&timeout_s=5&{suffix}")[2]
        )
        time_before = host.state()["sim_time_ns"]
        assert host.post(f"/managed-viewports/close?{suffix}", {"id": panes[0]})[0] == 200
        state = host.get(f"/state?{suffix}")[1]
        assert state["views"][0] is None and state["views"][1]["active"]
        assert host.request("GET", f"/frame?id={views[1]['stream_id']}&timeout_s=5&{suffix}")[0] == 200
        wait_until(lambda: host.state()["sim_time_ns"] > time_before)
        assert host.state()["generation"] == generation
        assert host.post(f"/managed-viewports/open?{suffix}", {"source": host.renderer})[0] == 200
        wait_until(lambda: host.get(f"/state?{suffix}")[1]["views"][0]["active"])
        assert host.read_camera(1, actor=second) == before
        host.control("stop")
        wait_until(lambda: reset_since(host, generation))
        assert host.read_camera(1, actor=second) == before
        assert host.request("GET", f"/frame?id={views[1]['stream_id']}&timeout_s=5&{suffix}")[0] == 200
    finally:
        host.post(f"/disconnect?{suffix}", {})
        host.control("pause")


def test_closing_panes_while_they_are_starting_releases_resources(host: Host) -> None:
    """Closing a pane before its asynchronous clone finishes must not stop the world.

    Args:
        host: Running viewer host.
    """
    wait_until(lambda: "generation" in host.state())
    session = host.post("/connect", {"role": "observer"})[1]["session_id"]
    generation = host.state()["generation"]
    host.control("play")
    try:
        for _ in range(5):
            status, pane = host.post(f"/managed-viewports/open?session={session}", {"source": host.renderer})
            assert status == 200
            assert host.post(f"/managed-viewports/close?session={session}", {"id": pane["id"]})[0] == 200
        before = host.state()["sim_time_ns"]
        wait_until(lambda: host.state()["sim_time_ns"] > before + 3 * FRAME_NS)
        assert host.get(f"/state?session={session}")[1]["views"] == []
        assert host.state()["generation"] == generation and host.state()["failure"] is None
    finally:
        host.post(f"/disconnect?session={session}", {})
        host.control("pause")


def test_scene_switch_discards_unsaved_edits_but_reset_preserves_them(host: Host, tmp_path: Path) -> None:
    """Retain edits only while their scene is open, including after a failed scene switch.

    Args:
        host: Running viewer host.
        tmp_path: Directory for independent copies of the sample scene.
    """
    original = (HOST.parent / "scenes" / "falling_cube.usda").read_bytes()
    first, second = tmp_path / "first.usda", tmp_path / "second.usda"
    for path in (first, second):
        path.write_bytes(original)
    broken = tmp_path / "broken.usda"
    broken.write_text("Not a USD scene")

    def open_scene(path: Path) -> dict[str, Any]:
        status, result = host.post(f"/scene?session={host.session}", {"path": str(path)})
        assert status == 202, result
        wait_until(lambda: not host.state()["scene"]["loading"], timeout_s=120)
        state = host.state()
        assert state["failure"] is None, state
        return state["scene"]

    def cube_size() -> float:
        return host.read_world_state_values(["/World/Cube"], ["size"])["/World/Cube"]["size"]

    assert open_scene(first)["error"] is None
    status, result = host.write_property("size", 1.75)
    assert (status, result) == (200, {}), result
    assert cube_size() == 1.75

    generation = host.state()["generation"]
    host.control("stop")
    wait_until(lambda: reset_since(host, generation), timeout_s=120)
    assert cube_size() == 1.75

    fallback = open_scene(broken)
    assert fallback["error"] and fallback["path"] == str(first)
    assert cube_size() == 1.75

    assert open_scene(second)["error"] is None
    assert cube_size() == 1.0
    assert open_scene(first)["error"] is None
    assert cube_size() == 1.0
    assert first.read_bytes() == second.read_bytes() == original


def read_native_texture(
    session: dict[str, Any], received: array.array, releases: list[str] | None = None
) -> dict[str, Any] | None:
    """Request the newest native texture of a GPU presentation session.

    Args:
        session: Session the host opened, with its socket path and id.
        received: Collects the received descriptors, which the caller closes.
        releases: Allocations of earlier textures the caller no longer uses. The host holds at most three per session
            and answers pending until some are released.

    Returns:
        The texture metadata, or None while no texture is available.
    """
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
        client.settimeout(15)
        client.connect(session["path"])
        client.sendall(json.dumps({"id": session["id"], "releases": releases or []}).encode())
        data, ancillary, flags, _ = client.recvmsg(65536, socket.CMSG_SPACE(4 * received.itemsize))
    descriptors = array.array("i")
    for level, kind, payload in ancillary:
        assert (level, kind) == (socket.SOL_SOCKET, socket.SCM_RIGHTS)
        descriptors.frombytes(payload)
    received.extend(descriptors)
    assert not flags
    result = json.loads(data)
    assert "error" not in result, result
    if result.get("pending"):
        assert not descriptors
        return None
    assert result["synchronization"] == "producer-complete"
    assert result["sequence"] and result["allocation"]
    information = result["textureInfo"]
    assert information["codedSize"] == {"width": 320, "height": 240}
    assert information["pixelFormat"] == "rgba"
    planes = information["handle"]["nativePixmap"]["planes"]
    assert len(descriptors) == len(planes) == 1
    assert planes[0]["stride"] >= 320 * 4
    os.fstat(descriptors[0])
    return result


@pytest.mark.skipif(sys.platform != "linux", reason="Native texture broker requires Linux")
@pytest.mark.parametrize("renderer", ["lite.gl", "full.rtx"])
def test_native_presentation_uses_the_renderer_participant(renderer: str) -> None:
    """Receive a completed native texture through the real host's GPU broker."""
    host = Host(renderer, presentation="gpu")
    received = array.array("i")
    try:
        status, session = host.post(f"/presentation/gpu/open?session={host.session}&view=0", {})
        assert status == 200, session
        assert session["path"] and session["id"]
        wait_until(lambda: read_native_texture(session, received) is not None)
        status, result = host.post(f"/presentation/gpu/close?session={host.session}", {"id": session["id"]})
        assert status == 200 and result["closed"]
    finally:
        for descriptor in received:
            os.close(descriptor)
        host.stop()


@pytest.mark.skipif(sys.platform != "linux", reason="Native texture broker requires Linux")
@pytest.mark.parametrize("renderer", ["lite.gl", "full.rtx"])
def test_native_presentation_continues_across_renderer_switches(renderer: str) -> None:
    """Keep a native texture session open while its viewport switches renderers, receiving each renderer's frames.

    The first switch reopens the world with the other renderer; switching back moves the viewport within that world.
    OpenGL presents GL textures and OVRTX CUDA frames, so the session's source changes kind with each switch. Each read
    releases the previous texture, as a client does, and reading continues during the switch so the session stays in
    use.
    """
    host = Host(renderer, presentation="gpu")
    received = array.array("i")
    held: list[str] = []

    def read() -> dict[str, Any] | None:
        result = read_native_texture(session, received, held[:])
        held.clear()
        if result is not None:
            held.append(result["allocation"])
        return result

    def texture(newer: Callable[[dict[str, Any]], bool]) -> Callable[[], bool]:
        def check() -> bool:
            result = read()
            return result is not None and newer(result)

        return check

    def switched(name: str) -> Callable[[], bool]:
        return lambda: (lambda view: view["renderer"] == name and not view["pending"])(
            host.state()["views"][0]["renderer"]
        )

    try:
        status, session = host.post(f"/presentation/gpu/open?session={host.session}&view=0", {})
        assert status == 200, session
        wait_until(texture(lambda result: True))
        other = "lite.gl" if renderer == "full.rtx" else "full.rtx"
        generation = host.state()["generation"]
        status, state = host.post(f"/renderer?view=0&session={host.session}", {"mode": MODES[other]})
        assert status == 202 and state["phase"] == "loading", state
        # The reopened world's first frame has a later capture generation than any frame of the old one.
        wait_until(texture(lambda result: int(result["capture"]["generation"]) > generation), timeout_s=240)
        wait_until(switched(other), timeout_s=240)
        host.control("play")
        generation = host.state()["generation"]
        status, state = host.post(f"/renderer?view=0&session={host.session}", {"mode": MODES[renderer]})
        assert status == 202, state
        wait_until(switched(renderer), timeout_s=60)
        assert host.state()["generation"] == generation, "a renderer the world runs must not reopen it"
        # The old renderer no longer renders the product, so a texture newer than the first one read now is from
        # the renderer the viewport moved to, which must export it again.
        latest: list[int] = []
        wait_until(texture(lambda result: latest.append(int(result["sequence"])) is None))
        wait_until(texture(lambda result: int(result["sequence"]) > latest[0]))
        state = host.state()
        assert state["failure"] is None, host.lines[-20:]
        status, result = host.post(f"/presentation/gpu/close?session={host.session}", {"id": session["id"]})
        assert status == 200 and result["closed"]
    finally:
        for descriptor in received:
            os.close(descriptor)
        host.stop()


def aim_at_cube(host: Host, view: int, *, yaw: float = 0.0) -> None:
    """Point a pane's free camera at the cube, framing it whole.

    Args:
        host: Running host.
        view: Pane to aim.
        yaw: Degrees to orbit around the cube; it stays centered.
    """
    cube = host.read_world_state_values(["/World/Cube"], ["omni:fabric:worldMatrix", "size"])["/World/Cube"]
    target = tuple(cube["omni:fabric:worldMatrix"][12:15])
    pose = OrbitCamera(target, framing_distance(cube["size"] * 3**0.5 / 2), *standard_view_angles("perspective"))
    host.write_camera(pose.orbit(yaw, 0), view)


#: Distinct yaws, so each camera move in :func:`switch_view` changes the pose and renders a frame.
_YAWS = itertools.count(1)


def switch_view(host: Host, view: int, name: str, stream: str, *, reopens: bool) -> None:
    """Switch one pane to the mode of ``name`` and wait for its next frame from that renderer.

    Args:
        host: Running host.
        view: Pane to switch.
        name: Renderer to switch it to.
        stream: The pane's stream.
        reopens: Whether the world must reopen, because it does not run ``name``.
    """
    generation = host.state()["generation"]
    _, headers, _ = host.frame(stream)
    cursor = int(headers["X-Frame-frame-id"])
    status, state = host.post(f"/renderer?view={view}&session={host.session}", {"mode": MODES[name]})
    assert status == 202 and state["accepted"] is True, state
    assert (state["requested"], state["requested_renderer"], state["pending"]) == (MODES[name], name, True)
    assert state["phase"] == ("loading" if reopens else "preparing"), state
    wait_until(
        lambda: not host.state()["views"][view]["renderer"]["pending"] and not host.state()["scene"]["loading"],
        timeout_s=240,
    )
    state = host.state()
    assert state["failure"] is None and state["scene"]["error"] is None, host.lines[-20:]
    assert (state["generation"] > generation) == reopens
    renderer = state["views"][view]["renderer"]
    assert (renderer["renderer"], renderer["current"], renderer["error"]) == (name, MODES[name], None)
    # OVRTX providers pick regions and outline selections; OpenGL picks points only.
    assert renderer["pick_capabilities"]["region"] == (name != "lite.gl")
    assert renderer["selection_outline"] == (name != "lite.gl")
    if not reopens:
        # Nothing steps a stopped world, so move the camera to render the next frame.
        aim_at_cube(host, view, yaw=next(_YAWS) % 10 + 1)
    status, headers, payload = host.frame(stream, newer_than=cursor)
    assert status == 200, payload[:256]
    assert payload[:2] == JPEG or payload[:4] == PNG
    status, pick = host.post(f"/pick?view={view}&session={host.session}", {"x": 0.5, "y": 0.5})
    assert status == 200 and pick["hits"][0]["prim_path"] == "/World/Cube", pick


def renderers_of(host: Host) -> list[str]:
    """Return the renderer of each open pane.

    Args:
        host: Running host.

    Returns:
        Renderer names in pane order.
    """
    return [view["renderer"]["renderer"] for view in host.state()["views"]]


def loaded_modes(host: Host) -> dict[str, bool]:
    """Return whether the world runs each offered renderer other than an installed but unused Vulkan renderer.

    Args:
        host: Running host.

    Returns:
        Renderer name to whether its mode is loaded.
    """
    modes = {entry["renderer"]: entry["loaded"] for entry in host.state()["views"][0]["renderer"]["modes"]}
    if not modes.get("lite.vk", True):
        del modes["lite.vk"]
    return modes


#: Whether this library build provides lite.vk, which the viewer then offers beside full.rtx and lite.gl.
VULKAN = importlib.util.find_spec("isaacsim.rendering.lite.vk") is not None


def test_each_viewport_renders_with_its_own_renderer(host: Host) -> None:
    """Switch panes to different renderers, reopening the world only for one it does not run yet.

    Both panes keep their cameras and the authored edit, picks answer from each pane's renderer, and a reset keeps
    each pane's renderer while dropping one no pane uses.

    Args:
        host: Running host; the test restores the property it edits and closes the pane it opens.
    """
    renderer = host.state()["views"][0]["renderer"]
    assert [(entry["renderer"], entry["mode"], entry["label"]) for entry in renderer["modes"]] == [
        ("full.rtx", "RealTimePathTracing", "RealTimePathTracing (full.rtx)"),
        *([("lite.vk", "Lit", "Lit (lite.vk)")] if VULKAN else []),
        ("lite.gl", "OpenGL", "OpenGL (lite.gl)"),
    ]
    assert (renderer["renderer"], renderer["current"]) == (host.renderer, MODES[host.renderer])
    other = "lite.gl" if host.renderer == "full.rtx" else "full.rtx"
    assert loaded_modes(host) == {host.renderer: True, other: False}
    size = host.read_world_state_values(["/World/Cube"], ["size"])["/World/Cube"]["size"]
    assert host.write_property("size", 1.25)[0] == 200
    # Earlier tests may have bound the first pane to a scene camera, so aim both panes at the cube.
    assert host.open_view(1)[0] == 200
    wait_until(lambda: len(host.get("/capabilities")[1]["view_streams"]) == 2 and host.state()["views"][1]["active"])
    for view in (0, 1):
        aim_at_cube(host, view)
    first, second = (stream["stream"] for stream in host.get("/capabilities")[1]["view_streams"][:2])
    try:
        switch_view(host, 0, other, first, reopens=True)
        assert renderers_of(host) == [other, host.renderer]
        assert loaded_modes(host) == {host.renderer: True, other: True}
        assert host.read_world_state_values(["/World/Cube"], ["size"])["/World/Cube"]["size"] == 1.25
        # The client pane keeps its source name.
        assert host.get("/capabilities")[1]["renderer"] == host.renderer
        switch_view(host, 1, other, second, reopens=False)
        switch_view(host, 0, host.renderer, first, reopens=False)
        assert renderers_of(host) == [host.renderer, other]
        # A reset keeps each pane's renderer.
        generation = host.state()["generation"]
        host.control("stop")
        wait_until(lambda: reset_since(host, generation), timeout_s=240)
        assert renderers_of(host) == [host.renderer, other] and loaded_modes(host)[other]
        switch_view(host, 1, host.renderer, second, reopens=False)
        # Once no pane uses the other renderer, the next reset no longer opens it.
        generation = host.state()["generation"]
        host.control("stop")
        wait_until(lambda: reset_since(host, generation), timeout_s=240)
        assert loaded_modes(host) == {host.renderer: True, other: False}
        assert host.read_world_state_values(["/World/Cube"], ["size"])["/World/Cube"]["size"] == 1.25
    finally:
        # Later tests share this host, so leave pane 0 on the host's renderer even after a failure.
        wait_until(lambda: not host.state()["views"][0]["renderer"]["pending"], timeout_s=240)
        if host.state()["views"][0]["renderer"]["renderer"] != host.renderer:
            host.post(f"/renderer?view=0&session={host.session}", {"mode": MODES[host.renderer]})
            wait_until(lambda: host.state()["views"][0]["renderer"]["renderer"] == host.renderer, timeout_s=240)
        host.write_property("size", size)
        host.post(f"/managed-viewports/close?session={host.session}", {"id": "pane-1"})
    status, error = host.post(f"/renderer?view=0&session={host.session}", {"mode": "PathTracing"})
    assert status == 400 and error["code"] == "bad_renderer_mode"


def test_a_preloaded_renderer_switches_without_reopening_the_world() -> None:
    """Open the preloaded renderer with the first world, so a viewport's first switch to it is a move."""
    host = Host("lite.gl", arguments=("--preload-renderers", "full.rtx"))
    try:
        wait_until(lambda: not host.state()["scene"]["loading"], timeout_s=240)
        assert loaded_modes(host) == {"lite.gl": True, "full.rtx": True}
        stream = host.get("/capabilities")[1]["view_streams"][0]["stream"]
        aim_at_cube(host, 0)
        switch_view(host, 0, "full.rtx", stream, reopens=False)
        # A reset still opens the preloaded renderer, also after the viewport moved back to the default one.
        switch_view(host, 0, "lite.gl", stream, reopens=False)
        generation = host.state()["generation"]
        host.control("stop")
        wait_until(lambda: reset_since(host, generation), timeout_s=240)
        assert loaded_modes(host) == {"lite.gl": True, "full.rtx": True}
    finally:
        host.stop()


@pytest.mark.skipif(not VULKAN, reason="This library build does not compile the Vulkan provider")
@pytest.mark.parametrize("preload", [True, False], ids=["preloaded", "reopened"])
def test_three_viewports_each_render_with_their_own_renderer(preload: bool) -> None:
    """Render one viewport each with full.rtx, lite.vk and lite.gl in one host, and pick the cube in each.

    Args:
        preload: Open every renderer with the first world, so switches move viewports; otherwise each new renderer
            reopens the world, which must restore every viewport's camera before its first frame.
    """
    arguments = ("--preload-renderers", "lite.vk", "lite.gl") if preload else ()
    host = Host("full.rtx", arguments=arguments)
    try:
        wait_until(lambda: not host.state()["scene"]["loading"], timeout_s=240)
        for view in (1, 2):
            assert host.open_view(view)[0] == 200
        wait_until(lambda: len(host.get("/capabilities")[1]["view_streams"]) == 3)
        wait_until(lambda: all(view["active"] for view in host.state()["views"][:3]))
        for view in range(3):
            aim_at_cube(host, view, yaw=10 * view)
        streams = [stream["stream"] for stream in host.get("/capabilities")[1]["view_streams"][:3]]
        switch_view(host, 1, "lite.vk", streams[1], reopens=not preload)
        switch_view(host, 2, "lite.gl", streams[2], reopens=not preload)
        assert renderers_of(host)[:3] == ["full.rtx", "lite.vk", "lite.gl"]
        assert loaded_modes(host) == {"full.rtx": True, "lite.vk": True, "lite.gl": True}
        # Every viewport keeps rendering with its own renderer while the simulation runs.
        host.control("play")
        for view, stream in enumerate(streams):
            _, headers, _ = host.frame(stream)
            status, _, payload = host.frame(stream, newer_than=int(headers["X-Frame-frame-id"]))
            assert status == 200 and (payload[:2] == JPEG or payload[:4] == PNG), view
            status, pick = host.post(f"/pick?view={view}&session={host.session}", {"x": 0.5, "y": 0.5})
            assert status == 200 and pick["hits"] and pick["hits"][0]["prim_path"] == "/World/Cube", (view, pick)
        host.control("pause")
        state = host.state()
        assert state["failure"] is None and state["scene"]["error"] is None, host.lines[-20:]
        assert all(view["renderer"]["error"] is None for view in state["views"][:3])
    finally:
        host.stop()


@pytest.mark.skipif(not VULKAN, reason="This library build does not compile the Vulkan provider")
def test_a_vulkan_viewport_rejects_other_shading_modes() -> None:
    """Keep Lit active when a client requests a Vulkan shading mode the viewer does not offer."""
    host = Host("lite.vk")
    try:
        wait_until(lambda: not host.state()["scene"]["loading"], timeout_s=240)
        generation = host.state()["generation"]
        for mode in ("Diffuse", "Flat Diffuse", "Unlit"):
            status, error = host.post(f"/renderer?view=0&session={host.session}", {"mode": mode})
            assert status == 400 and error["code"] == "bad_renderer_mode"
        state = host.state()
        assert state["generation"] == generation and state["failure"] is None, host.lines[-20:]
        assert state["views"][0]["renderer"]["current"] == "Lit"
        assert state["views"][0]["renderer"]["error"] is None
    finally:
        host.stop()


def test_a_host_that_fails_to_start_is_stopped(monkeypatch: pytest.MonkeyPatch) -> None:
    """Stop the host process when startup fails after it is running, since the caller never receives the Host."""
    started: list[subprocess.Popen[str]] = []

    def fail(self: Host, view: int) -> tuple[int, Any]:
        started.append(self.process)
        raise RuntimeError("the view never became active")

    monkeypatch.setattr(Host, "open_view", fail)
    with pytest.raises(RuntimeError, match="never became active"):
        Host("lite.gl")
    assert started and started[0].poll() is not None


@pytest.mark.skipif(sys.platform != "linux", reason="The host is tied to its parent with Linux prctl")
def test_a_killed_test_process_takes_its_host_with_it() -> None:
    """Stop a running host when the test process that started it is killed and cannot clean up.

    A drain that outlives the killed process keeps reading the host's output, so the host is not stopped by a
    closed pipe the way a quiet host after startup would not be.
    """
    script = (
        f"import subprocess, sys; sys.path.insert(0, {str(Path(__file__).parent)!r}); "
        "import test_end_to_end; "
        "process = test_end_to_end.launch('lite.gl'); "
        "drain = subprocess.Popen(['cat'], stdin=process.stdout, stdout=subprocess.DEVNULL); "
        "print(process.pid, drain.pid, flush=True); "
        "process.wait()"
    )
    parent = subprocess.Popen([sys.executable, "-c", script], stdout=subprocess.PIPE, text=True)
    pids: list[int] = []

    def running(pid: int) -> bool:
        # An exited process that init has not reaped yet is not running.
        try:
            return not Path(f"/proc/{pid}/stat").read_text().split(") ", 1)[1].startswith("Z")
        except FileNotFoundError:
            return False

    try:
        pids = [int(pid) for pid in parent.stdout.readline().split()]
        assert len(pids) == 2, "the test process did not report the host and drain process ids"
        os.kill(parent.pid, signal.SIGKILL)
        parent.wait(30)
        wait_until(lambda: not running(pids[0]), timeout_s=30)
    finally:
        if parent.poll() is None:
            parent.kill()
            parent.wait()
        for pid in pids:
            if running(pid):
                os.kill(pid, signal.SIGKILL)
