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

"""Sessions, roles, and capability discovery.

A client connects with a role and optional needs and is refused at connect when a need cannot be met. Sessions hold
no simulation state: detaching every client leaves a valid headless workload.
"""

from __future__ import annotations

import enum
import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from isaacsim.application.host.impl.commands import LatePolicy
from isaacsim.application.host.impl.selection import Selection

__all__ = ["Capabilities", "NeedUnavailableError", "Role", "Session", "SessionRegistry"]


class Role(enum.Enum):
    """What a session is allowed to do."""

    #: Reads, camera navigation and picking. Cannot mutate the simulation.
    OBSERVER = "observer"
    #: Observer plus simulation control.
    OPERATOR = "operator"
    #: Operator plus authoring, including property edits, scene switches and content writes.
    CONSTRUCTOR = "constructor"

    @property
    def may_command(self) -> bool:
        """Whether this role may submit simulation commands."""
        return self is not Role.OBSERVER

    @property
    def may_author(self) -> bool:
        """Whether this role may author the stage or write to the machine."""
        return self is Role.CONSTRUCTOR


class NeedUnavailableError(RuntimeError):
    """A declared need cannot be met. Raised at connect, never later."""


@dataclass(frozen=True)
class Capabilities:
    """What this host can do, as advertised to clients."""

    #: Command verbs the inbox accepts.
    verbs: tuple[str, ...] = ()
    #: Stream ids currently presentable.
    streams: tuple[str, ...] = ()
    #: Media encodings the frame transport produces, best first.
    encodings: tuple[str, ...] = ()
    #: Renderer name, or None without a renderer.
    renderer: str | None = None
    #: Whether reads at a past time are served.
    history: bool = False
    #: Whether this host permits stage edits; individual writes also require authorization.
    stage_writes: bool = False
    #: Available video endpoints and their codecs and encoders.
    webrtc: tuple[dict[str, Any], ...] = ()
    #: Whether native texture presentation is available.
    native_textures: bool = False
    #: Maximum viewports, or None for on-demand creation.
    view_capacity: int | None = 0
    #: Slots that currently publish a stream.
    active_views: tuple[int, ...] = ()
    #: Mapping of active slots to stream ids.
    view_streams: tuple[dict[str, Any], ...] = ()
    #: How commands may be targeted in simulation time.
    command_scheduling: tuple[str, ...] = ("immediate", "scheduled")
    #: What a command targeting a passed time may do.
    late_policies: tuple[str, ...] = tuple(policy.value for policy in LatePolicy)
    #: Delivery policies a frame subscription may declare.
    subscription_policies: tuple[str, ...] = ("newest-wins",)
    viewport_sources: tuple[dict[str, Any], ...] = ()

    def as_dict(self) -> dict[str, Any]:
        """Return the wire form served at ``/capabilities``.

        Returns:
            JSON-compatible discovery or response metadata.
        """
        return {
            "viewport_sources": [dict(entry) for entry in self.viewport_sources],
            "verbs": list(self.verbs),
            "streams": list(self.streams),
            "encodings": list(self.encodings),
            "renderer": self.renderer,
            "history": self.history,
            "stage_writes": self.stage_writes,
            "native_textures": self.native_textures,
            "webrtc": [dict(entry) for entry in self.webrtc],
            "view_capacity": self.view_capacity,
            "active_views": list(self.active_views),
            "view_streams": [dict(entry) for entry in self.view_streams],
            "command_scheduling": list(self.command_scheduling),
            "late_policies": list(self.late_policies),
            "subscription_policies": list(self.subscription_policies),
        }

    def supports(self, need: str) -> bool:
        """Check whether a declared need is met.

        Args:
            need: ``viewport``, ``commands``, ``history`` or ``encoding:<name>``.

        Returns:
            Whether the need is met.
        """
        if need == "viewport":
            return self.renderer is not None or bool(self.viewport_sources)
        if need == "commands":
            return bool(self.verbs)
        if need == "history":
            return self.history
        if need.startswith("encoding:"):
            return need.split(":", 1)[1] in self.encodings
        return False


@dataclass
class Session:
    """One connected client."""

    session_id: str
    role: Role
    capabilities: Capabilities
    client_info: dict[str, Any] = field(default_factory=dict)

    #: Map client-local pane indices to physical viewports; closed panes have value -1.
    view_indices: tuple[int, ...] = ()
    #: This client's selected prim paths, independent of the shared rendered outline.
    selection: Selection = field(default_factory=Selection)
    #: Serialize session mutations and teardown; release before waiting for frames or picks.
    lock: Any = field(default_factory=threading.RLock, repr=False)
    #: Whether this session still accepts requests and owns its viewports.
    active: bool = True
    #: Monotonic time of the latest lease renewal, used to expire idle clients.
    last_seen: float = field(default_factory=time.monotonic)
    #: Scene identity used to clear selection when the host loads a different scene.
    scene: str | None = None

    def require_command_rights(self) -> None:
        """Raise unless this session's role may submit commands.

        Raises:
            PermissionError: The role may not command.
        """
        if not self.role.may_command:
            raise PermissionError(f"role {self.role.value!r} may not submit commands")

    def require_authoring_rights(self) -> None:
        """Raise unless this session's role may author.

        Raises:
            PermissionError: The role may not author.
        """
        if not self.role.may_author:
            raise PermissionError(f"role {self.role.value!r} may not author")

    def as_dict(self) -> dict[str, Any]:
        """Return the wire form answered by ``/connect``.

        Returns:
            JSON-compatible discovery or response metadata.
        """
        return {"session_id": self.session_id, "role": self.role.value, "capabilities": self.capabilities.as_dict()}


class SessionRegistry:
    """Live sessions. Thread-safe.

    Args:
        capabilities_provider: Returns the current capabilities; sampled per connect.
    """

    def __init__(self, capabilities_provider: Callable[[], Capabilities]) -> None:
        self._lock = threading.Lock()
        self._sessions: dict[str, Session] = {}
        self._capabilities = capabilities_provider

    def __len__(self) -> int:
        """Return the number of registered sessions.

        Returns:
            Current session count.
        """
        with self._lock:
            return len(self._sessions)

    def capabilities(self) -> Capabilities:
        """Return what this host can do, without opening a session.

        Returns:
            Currently available host operations and presentation modes.
        """
        return self._capabilities()

    def connect(
        self,
        role: str | Role = Role.OBSERVER,
        needs: tuple[str, ...] = (),
        client_info: dict[str, Any] | None = None,
    ) -> Session:
        """Open a session, or refuse it.

        Args:
            role: Requested role.
            needs: Features the client cannot work without.
            client_info: Free-form client description.

        Returns:
            The new session.

        Raises:
            ValueError: Unknown role.
            NeedUnavailableError: A declared need cannot be met.
        """
        resolved = role if isinstance(role, Role) else Role(role)
        capabilities = self._capabilities()
        unmet = sorted(need for need in needs if not capabilities.supports(need))
        if unmet:
            raise NeedUnavailableError(f"unavailable: {', '.join(unmet)}")
        session = Session(uuid.uuid4().hex, resolved, capabilities, dict(client_info or {}))
        with self._lock:
            self._sessions[session.session_id] = session
        return session

    def get(self, session_id: str) -> Session:
        """Look up a live session.

        Args:
            session_id: Identifier returned by connect.

        Returns:
            The session.

        Raises:
            KeyError: No such session.
        """
        with self._lock:
            session = self._sessions[session_id]
            session.last_seen = time.monotonic()
            return session

    def peek(self, session_id: str) -> Session | None:
        """Look up a session without renewing its lease.

        Args:
            session_id: Identifier returned by connect.

        Returns:
            Registered session, or None after release or expiry.
        """
        with self._lock:
            return self._sessions.get(session_id)

    def close(self, session_id: str) -> bool:
        """Drop a session.

        Args:
            session_id: Identifier returned by connect.

        Returns:
            Whether the session existed.
        """
        with self._lock:
            session = self._sessions.pop(session_id, None)
            if session is not None:
                session.active = False
            return session is not None

    def all(self) -> list[Session]:
        """Snapshot live sessions without renewing their leases.

        Returns:
            Snapshot of live sessions.
        """
        with self._lock:
            return list(self._sessions.values())

    def expire(self, idle_seconds: float = 60.0) -> list[Session]:
        """Remove idle sessions and return them for resource cleanup.

        Args:
            idle_seconds: Maximum time since the last authenticated request.

        Returns:
            Expired sessions requiring resource cleanup.
        """
        with self._lock:
            expired = [
                session for session in self._sessions.values() if time.monotonic() - session.last_seen >= idle_seconds
            ]
            for session in expired:
                self._sessions.pop(session.session_id)
                session.active = False
            return expired
