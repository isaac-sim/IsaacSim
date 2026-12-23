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

"""Test doubles for the simulation host, a world and stage access, and HTTP helpers for a running host."""

from __future__ import annotations

import http.client
import json
import time
from collections.abc import Callable, Iterator, Sequence
from concurrent.futures import Future
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.run_loop import Progress
from isaacsim.application.host.impl.world import DEFAULT_RENDERER_MODES, AttachedRenderer, World
from isaacsim_test import SIMULATION_STAGE_HEADER

if TYPE_CHECKING:
    from isaacsim.application.host.impl.external_client import ExternalWrite

STAGE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Cube "Cube"
    {
        double size = 1
        token visibility = "inherited"
        double3 xformOp:translate = (0, 0, 3)
        float xformOp:rotateZ = 0
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ"]
    }
}
"""


#: The optional services a real ``World`` declares, absent until attachment helpers or a test supply them.
WORLD_SERVICES: dict[str, Any] = {
    "renderers": (),
    "scene_render_products": (),
    "authoring": None,
    "authoring_revision": 0,
    "authoring_sync": None,
    "running": True,
    "manipulation": None,
    "pose_backend": None,
    "manipulation_worker": None,
    "inspection": None,
    "gizmo_capture": None,
    "viewport_specs": (),
    "create_viewport": None,
    "remove_viewport": None,
    "set_render_product_enabled": None,
}


def set_default_renderer(world: Any, *, participant: Any = None, picker: Any = None, mode: Any = None) -> None:
    """Replace a world double's default renderer, keeping any field not given and the other renderers.

    Args:
        world: World double.
        participant: Renderer participant; one without selection outlines when neither given nor already set.
        picker: Picker of the default renderer's products.
        mode: Render mode of the default renderer; the OVRTX mode when neither given nor already set.
    """
    current = world.renderers[0] if world.renderers else None
    world.renderers = (
        AttachedRenderer(
            mode or (current.mode if current else DEFAULT_RENDERER_MODES["full.rtx"]),
            participant or (current.participant if current else SimpleNamespace(supports_selection_outline=False)),
            picker or (current.picker if current else None),
        ),
        *world.renderers[1:],
    )


def world_double(**fields: Any) -> SimpleNamespace:
    """Build a world test double with every declared editing service, overridden by ``fields``.

    Args:
        **fields: World attributes the test supplies.

    Returns:
        Namespace standing in for a ``World``.
    """
    return SimpleNamespace(**{**WORLD_SERVICES, **fields})


def route_request(
    session: Any, body: dict[str, Any] | None = None, *, view: int = 0, params: dict[str, str] | None = None
) -> SimpleNamespace:
    """Build the request a route handler receives, without an HTTP server.

    Args:
        session: Calling session, or its identifier for a handler that reads only ``session.session_id``.
        body: JSON request payload; an empty object when omitted.
        view: Client-local viewport number.
        params: Query parameters.

    Returns:
        Request double with ``session``, ``view()``, ``json()`` and ``param()``.
    """
    if isinstance(session, str):
        session = SimpleNamespace(session_id=session)
    params = params or {}
    return SimpleNamespace(
        session=session,
        view=lambda: view,
        json=lambda: body or {},
        param=lambda key, default=None: params.get(key, default),
    )


def call(host: ApplicationHost, method: str, path: str, body: Any = None) -> tuple[int, Any]:
    """Provide call behavior for the test.

    Args:
        host: Test input for host.
        method: HTTP method.
        path: Absolute prim or resource path.
        body: Test input for body.

    Returns:
        Value supplied by the test fixture.
    """
    port = int(host.url.rsplit(":", 1)[1])
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
    try:
        payload = None if body is None else json.dumps(body).encode()
        connection.request(method, path, body=payload, headers={"Content-Type": "application/json"})
        response = connection.getresponse()
        raw = response.read()
        return response.status, json.loads(raw) if raw else None
    finally:
        connection.close()


def session(host: ApplicationHost, role: str = "constructor") -> str:
    """Provide session behavior for the test.

    Args:
        host: Test input for host.
        role: Test input for role.

    Returns:
        Value supplied by the test fixture.
    """
    return call(host, "POST", "/connect", {"role": role, "token": host.token})[1]["session_id"]


def opener(scene: str, wake: Callable[[], None]) -> World:
    """Provide opener behavior for the test.

    Args:
        scene: Scene identifier or file path.
        wake: Callback waking the host after new work arrives.

    Returns:
        Value supplied by the test fixture.
    """
    # Imported here so tests that only use the HTTP helpers do not need the simulation stack.
    from isaacsim.application.host.impl.world import World
    from isaacsim.simulation import RationalRate

    return World.open(Path(scene).read_text(), scene=scene, rate=RationalRate(60), on_capture_submit=wake)


class RecordingView:
    """Stands in for a ``SimulationView``: records writes, failing those of prims the test made missing."""

    def __init__(self, missing: set[str] | None = None) -> None:
        self.write_calls: list[tuple[list[str], str, Any]] = []
        self.missing = missing or set()

    def read(self, paths: list[str], attribute: str) -> list[Any]:
        """Read nothing, raising for prims the test made missing.

        Args:
            paths: Absolute prim paths.
            attribute: Scene attribute.

        Returns:
            One empty value per path.

        Raises:
            KeyError: A path is missing.
        """
        absent = [path for path in paths if path in self.missing]
        if absent:
            raise KeyError(absent[0])
        return [None for _ in paths]

    def write(self, paths: list[str], attribute: str, values: Any) -> None:
        """Provide write behavior for the test.

        Args:
            paths: Absolute prim paths to inspect.
            attribute: Scene attribute bound to the object.
            values: Transform attribute values used for recomposition.

        Raises:
            KeyError: A path is missing.
        """
        absent = [path for path in paths if path in self.missing]
        if absent:
            raise KeyError(absent[0])
        self.write_calls.append((list(paths), attribute, values))


class FakeCommands:
    """Applies queued writes immediately to a recording view."""

    def __init__(self) -> None:
        self.writes: list[tuple[list[str], str, Any]] = []
        #: Prims that reads and writes report as missing.
        self.missing: set[str] = set()
        #: Failure policy of each command passed to ``submit_command``, by command identifier.
        self.commands: dict[str, dict[str, Any]] = {}
        #: Error that later submissions fail with, as a closed queue would.
        self.failure: Exception | None = None

    def submit(self, path: str, attribute: str, apply: Callable[[Any], None]) -> Future:
        """Provide submit behavior for the test.

        Args:
            path: Absolute prim or resource path.
            attribute: Scene attribute bound to the object.
            apply: Test input for apply.

        Returns:
            Value supplied by the test fixture.
        """
        future: Future = Future()
        if self.failure is not None:
            future.set_exception(self.failure)
            return future
        view = RecordingView(self.missing)
        try:
            apply(view)
        except Exception as error:  # noqa: BLE001 - a failed command fails its future
            future.set_exception(error)
            return future
        finally:
            self.writes.extend(view.write_calls)
        future.set_result(0)
        return future

    def submit_command(
        self, command_id: str, signature: str, columns: tuple[str, ...], apply: Callable[[Any], None], **options: Any
    ) -> Future:
        """Apply a scene command at once, recording its write like a submitted one.

        Args:
            command_id: Command identifier.
            signature: Deduplication signature.
            columns: Columns the command writes.
            apply: Command callback.
            **options: Failure policy, recorded in ``commands``.

        Returns:
            A resolved future.
        """
        self.commands[command_id] = options
        return self.submit("", columns[0], apply)

    def last(self, attribute: str) -> tuple[list[str], str, Any]:
        """Provide last behavior for the test.

        Args:
            attribute: Scene attribute bound to the object.

        Returns:
            Value supplied by the test fixture.
        """
        return [write for write in self.writes if write[1] == attribute][-1]


class FakeExternalClient(FakeCommands):
    """Record external data batches separately from host commands."""

    def __init__(self) -> None:
        super().__init__()
        self.values: dict[tuple[str, str], np.ndarray] = {}

    def read(self, paths: list[str], attribute: str) -> np.ndarray:
        """Read recorded camera columns, falling back to their initial stage values.

        Args:
            paths: Absolute prim paths.
            attribute: Camera attribute.

        Returns:
            One value per path.

        Raises:
            KeyError: A path is missing.
        """
        defaults = {
            "omni:xform": np.eye(4).reshape(16),
            "focusDistance": np.float32(15),
            "omni:resetXformStack": np.bool_(False),
        }
        absent = [path for path in paths if path in self.missing]
        if absent:
            raise KeyError(absent[0])
        return np.asarray([self.values.get((path, attribute), defaults[attribute]) for path in paths])

    def _publish(self, paths: list[str], attribute: str, values: Any) -> None:
        self.writes.append((list(paths), attribute, values))
        for path, value in zip(paths, values, strict=True):
            self.values[(path, attribute)] = np.asarray(value).copy()

    def write(
        self,
        writes: Sequence[ExternalWrite],
        *,
        prepare: Callable[[Any, Sequence[ExternalWrite]], Callable[[], None]] | None = None,
    ) -> Future:
        """Validate and publish an external batch, retaining columns for subsequent reads."""
        if self.failure is not None:
            failed: Future = Future()
            failed.set_exception(self.failure)
            return failed
        future: Future = Future()
        try:
            if prepare is not None:
                prepare(SimpleNamespace(read=self.read, write=self._publish), writes)()
            else:
                for write in writes:
                    self._publish(list(write.paths), write.attribute, write.values)
        except Exception as error:  # noqa: BLE001 - a rejected batch fails its future, as the participant does
            future.set_exception(error)
            return future
        future.set_result(0)
        return future


class FakeWorld:
    """Test double for FakeWorld.

    Args:
        scene: Scene identifier or file path.
        up: Test input for up.
        meters_per_unit: Test input for meters per unit.
    """

    def __init__(self, scene: str = "scene.usda", up: tuple = (0.0, 0.0, 1.0), meters_per_unit: float = 1.0) -> None:
        self.commands = FakeCommands()
        self.external_client = FakeExternalClient()
        self.scene = scene
        self.up = up
        self.meters_per_unit = meters_per_unit
        self.__dict__.update(WORLD_SERVICES)
        self.product_renderers: dict[str, AttachedRenderer] = {}
        self.move_viewport: Callable[[Any, Any], Future] | None = None

    renderer_of = World.renderer_of
    set_selection_outline = World.set_selection_outline

    def renderer_output(self, path: str, product: str) -> None:
        """Report no renderer output until a test supplies one.

        Args:
            path: RenderVar path.
            product: RenderProduct path.
        """
        return

    @contextmanager
    def renderer_output_probe(self, path: str, product: str) -> Iterator[Any]:
        """Lend the test's output, like the real world's uncached probe.

        Args:
            path: RenderVar path.
            product: RenderProduct path.

        Yields:
            The output the test supplied, or None.
        """
        yield self.renderer_output(path, product=product)


class FakeHost:
    """The parts of ``SimulationHost`` that cameras and viewports use."""

    def __init__(self) -> None:
        self.world = FakeWorld()
        self.listeners: list[Callable[[Any], None]] = []
        self.ready_listeners: list[Callable[[Any], None]] = []
        self.redraws = 0
        self.progress = Progress(1, 1, 1, 1)
        self.reloading = False
        self.renderer_error: str | None = None
        self.reload_result: dict[str, Any] = {"accepted": True}
        self.reloads = 0

    def world_load_state(self) -> tuple[bool, str | None]:
        """Return the loading flag and no terminal failure for the fake world."""
        return self.reloading, None

    @contextmanager
    def reading(self, *, wait: bool = True) -> Iterator[FakeWorld]:
        """Provide reading behavior for the test.

        Args:
            wait: Test input for wait.

        Yields:
            The initialized test resource, released after the test.
        """
        yield self.world

    def add_world_listener(self, listener: Callable[[Any], None], *, after_first_step: bool = False) -> None:
        """Provide add world listener behavior for the test.

        Args:
            listener: Test input for listener.
            after_first_step: Register for successful startup.
        """
        listeners = self.ready_listeners if after_first_step else self.listeners
        listeners.append(listener)

    def request_redraw(self) -> None:
        """Provide request redraw behavior for the test."""
        self.redraws += 1

    def renderer_reload(self) -> tuple[bool, str | None]:
        """Report whether the configured reload is in progress and the last reload error.

        Returns:
            Whether a reload is in progress, and its error.
        """
        return self.reloading, self.renderer_error

    def reload_renderers(self) -> dict[str, Any]:
        """Record a reload request and answer with the configured result.

        Returns:
            The configured admission result.
        """
        self.reloads += 1
        if self.reload_result["accepted"]:
            self.reloading = True
        return dict(self.reload_result)

    def wait_for_progress(self, steps: int, timeout_s: float) -> Progress:
        """Provide wait for progress behavior for the test.

        Args:
            steps: Test input for steps.
            timeout_s: Maximum wait in seconds.

        Returns:
            Value supplied by the test fixture.
        """
        time.sleep(timeout_s)
        return self.progress


class FakeStage:
    """Stage access over fixed values."""

    def __init__(self) -> None:
        self.cameras = ["/World/Rig/Camera"]
        #: Number of scene camera lookups, each a stage walk on a real stage.
        self.scene_camera_lookups = 0
        self.matrices: dict[str, np.ndarray] = {}
        self.values: dict[tuple[str, str], Any] = {}

    def scene_cameras(self, world: Any, *, exclude_prefix: str | None = None) -> list[str]:
        """Provide scene cameras behavior for the test.

        Args:
            world: Open simulation world owning the stage and participants.
            exclude_prefix: Test input for exclude prefix.

        Returns:
            Value supplied by the test fixture.
        """
        self.scene_camera_lookups += 1
        return list(self.cameras)

    def world_matrix(self, world: Any, path: str) -> np.ndarray:
        """Provide world matrix behavior for the test.

        Args:
            world: Open simulation world owning the stage and participants.
            path: Absolute prim or resource path.

        Returns:
            Value supplied by the test fixture.

        Raises:
            KeyError: The path has no matrix or camera entry and starts with neither /World nor /Viewer.
        """
        if path not in self.matrices and path not in self.cameras and not path.startswith(("/World", "/Viewer")):
            raise KeyError(path)
        return self.matrices.get(path, np.eye(4))

    def read_one(self, world: Any, path: str, name: str) -> Any:
        """Provide read one behavior for the test.

        Args:
            world: Open simulation world owning the stage and participants.
            path: Absolute prim or resource path.
            name: Registered resource name.

        Returns:
            Value supplied by the test fixture.
        """
        return self.values[(path, name)]
