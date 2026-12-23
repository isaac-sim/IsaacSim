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


"""Lifecycle, session, and cleanup behavior of the base application host without a simulation."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from typing import Any

import pytest
from fakes import call, session
from isaacsim.application.host.impl import application_host
from isaacsim.application.host.impl.application_host import ApplicationHost
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.viewports.manager import ViewportSource


def test_state_lists_viewport_sources_and_registered_providers() -> None:
    """Serve provider entries beside the viewport sources from the base host's /state route."""
    instance = ApplicationHost()
    instance.add_state("extra", lambda: {"answer": 42})
    instance.start()
    try:
        status, state = call(instance, "GET", "/state")
        assert status == 200
        assert state["extra"] == {"answer": 42}
        assert state["viewport_sources"] == instance.viewport_manager.sources()
        assert call(instance, "GET", "/capabilities")[1]["stage_writes"] is False
    finally:
        instance.stop()


def test_url_requires_a_serving_host() -> None:
    """Refuse to report a URL before the host has started."""
    with pytest.raises(RuntimeError, match="not serving"):
        ApplicationHost().url  # noqa: B018 - property raises


def test_a_host_cannot_start_twice_or_restart_after_stop() -> None:
    """Reject a second start while serving and any start after stop."""
    instance = ApplicationHost().start()
    try:
        with pytest.raises(RuntimeError, match="already serving"):
            instance.start()
    finally:
        instance.stop()
    with pytest.raises(RuntimeError, match="cannot be restarted"):
        instance.start()


def test_a_failed_server_start_closes_the_host(monkeypatch: pytest.MonkeyPatch) -> None:
    """Close the host and re-raise when the HTTP server cannot start."""

    def fail(self: Any) -> None:
        raise OSError("address in use")

    monkeypatch.setattr(application_host.HttpServer, "start", fail)
    instance = ApplicationHost()
    with pytest.raises(OSError, match="address in use"):
        instance.start()
    assert instance._closed  # noqa: SLF001 - lifecycle state
    assert instance._session_thread is None  # noqa: SLF001 - lifecycle state
    with pytest.raises(RuntimeError, match="cannot be restarted"):
        instance.start()


def test_inactive_sessions_cannot_read_capabilities_or_state() -> None:
    """Report a disconnected session as unknown for both capability and state reads."""
    instance = ApplicationHost()
    stale = instance.sessions.connect(role="observer", needs=(), client_info={})
    assert instance.sessions.close(stale.session_id)
    for read in (instance.capabilities, instance.state):
        with pytest.raises(ServiceError) as error:
            read(stale)
        assert (error.value.status, error.value.code) == (401, "unknown_session")


def test_a_failed_attach_closes_and_releases_the_new_session() -> None:
    """Remove a session and run its cleanup when attaching host resources fails."""

    class Failing(ApplicationHost):
        """Host whose session attachment always fails."""

        def _attach_session(self, session: Any) -> None:
            raise RuntimeError("attach failed")

    instance = Failing()
    released: list[str] = []
    instance.add_session_cleanup(released.append)
    instance.start()
    try:
        status, error = call(instance, "POST", "/connect", {"role": "observer"})
        assert status >= 500, error
        assert len(instance.sessions.all()) == 0
        assert len(released) == 1
    finally:
        instance.stop()


class PaneManager:
    """Borrowed viewport manager owning two panes whose close always fails."""

    def __init__(self) -> None:
        self.closed: list[tuple[str, str]] = []

    def sources(self) -> list:
        """Report no viewport sources."""
        return []

    def states(self, owner: str | None = None) -> list[dict]:
        """List two panes for any owner."""
        return [{"id": "pane-1"}, {"id": "pane-2"}]

    def close(self, pane: str, owner: str | None = None) -> None:
        """Record the close request, then fail."""
        self.closed.append((pane, owner))
        raise RuntimeError("close failed")


def test_disconnect_survives_failing_cleanup_and_pane_close() -> None:
    """Keep releasing session resources when one cleanup or pane close raises."""
    manager = PaneManager()
    instance = ApplicationHost(manager=manager)
    released: list[str] = []

    def explode(session_id: str) -> None:
        raise RuntimeError("cleanup failed")

    instance.add_session_cleanup(explode)
    instance.add_session_cleanup(released.append)
    instance.start()
    try:
        actor = session(instance, "observer")
        assert call(instance, "POST", f"/disconnect?session={actor}") == (
            200,
            {"closed": True},
        )
        assert released == [actor]
        assert manager.closed == [("pane-1", actor), ("pane-2", actor)]
        assert len(instance.sessions.all()) == 0
    finally:
        instance.stop()


def test_stop_waits_for_owned_viewport_connections_to_close() -> None:
    """Close provider connections before stop returns, so none close during interpreter shutdown."""

    class SlowClose:
        """Connection whose close outlasts an asynchronous release."""

        def __init__(self) -> None:
            self.closed = threading.Event()

        def describe(self) -> dict[str, Any]:
            """Describe an embedded surface.

            Returns:
                Presentation metadata for the pane.
            """
            return {"type": "embedded", "url": "http://127.0.0.1:8080"}

        def set_demand(self, **demand: Any) -> None:
            """Accept output demand without producing frames.

            Args:
                **demand: Requested output demand.
            """

        def close(self) -> None:
            """Close slowly, then record it."""
            time.sleep(0.3)
            self.closed.set()

    connection = SlowClose()
    instance = ApplicationHost()
    instance.viewport_manager.register(ViewportSource("slow", "Slow", "custom", lambda: connection))
    try:
        pane = instance.viewport_manager.open("slow", owner="client")["id"]
        deadline = time.monotonic() + 5
        while instance.viewport_manager.state(pane, owner="client")["phase"] != "ready":
            assert time.monotonic() < deadline
            time.sleep(0.01)
    finally:
        instance.stop()
    assert connection.closed.is_set()


def test_stop_reports_viewport_connections_that_outlive_the_wait() -> None:
    """Raise from stop while owned provider connections are still closing, and finish on a retry."""
    instance = ApplicationHost()
    manager = instance.viewport_manager
    drained = iter([False, True])
    instance.viewport_manager = SimpleNamespace(
        stop=manager.stop, states=manager.states, wait_stopped=lambda: next(drained)
    )
    with pytest.raises(RuntimeError, match="did not finish closing"):
        instance.stop()
    instance.stop()
    assert manager.wait_stopped()


def test_a_failed_start_keeps_its_error_when_viewport_connections_outlive_the_wait(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Preserve the startup failure, and log the incomplete drain instead of replacing it."""

    def fail(self: Any) -> None:
        raise KeyboardInterrupt

    monkeypatch.setattr(application_host.HttpServer, "start", fail)
    instance = ApplicationHost()
    manager = instance.viewport_manager
    instance.viewport_manager = SimpleNamespace(stop=manager.stop, states=manager.states, wait_stopped=lambda: False)
    try:
        with pytest.raises(KeyboardInterrupt):
            instance.start()
    finally:
        manager.stop()
        assert manager.wait_stopped()
