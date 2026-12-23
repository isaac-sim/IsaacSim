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

"""The host run loop: the owner thread that steps the simulation against the wall clock.

The orchestration does not pace virtual time (``play()`` runs as fast as it can), so the host never calls it. It
steps one frame at a time. Simulation time is the timeline of the world's :class:`SimulationClock`; owner time also
advances when only presentation participants run, and is kept internally as presentation time.

* Playing: the simulation participants run, and the host advances one simulation frame per frame interval of wall
  time. A late step is followed by the next one immediately, but missed intervals are dropped, not replayed in a burst.
* Paused or stopped: the simulation participants are suspended. When the capture participant has queued writes (a camera
  move, an edit, a pick) or a redraw was requested, the host steps one presentation frame so the change is rendered;
  simulation time does not move.
* Step: advances simulation time by exactly one frame per requested step (stepping owner time to the clock's next
  activation each time; a step runs the activations at its target), then suspends the simulation participants and
  leaves the run state paused, also when stepping from stopped.
* Stop: replaces the world with a fresh one from the same scene (a reset), since stopping a simulation is final.

Commands scheduled with ``at_ns`` target simulation time.

Everything else reads the world through :meth:`SimulationHost.reading`, which a rebuild excludes.
"""

from __future__ import annotations

import ctypes
import enum
import sys
import threading
import time
import traceback
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from isaacsim.application.host.impl.commands import Command, CommandInbox
from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.application.host.impl.world import RendererPlan, World
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

_LOGGER = Logger(__name__)

__all__ = ["MAX_STEP_COUNT", "Progress", "RunState", "SimulationHost"]

#: Most frames one ``step`` command may request.
MAX_STEP_COUNT = 1000

#: Longest idle wait of the loop; it also re-checks the capture participant this often.
IDLE_WAIT_SECONDS = 0.25

#: Opens a world for a scene path; the callable argument wakes the host loop when a scene write is queued. A host
#: given a :class:`RendererPlan` also passes the plan to open as the ``renderer_plan`` keyword.
WorldOpener = Callable[..., World]

#: Returns the renderer plan for the next world: with the render modes viewports requested when called with True, or
#: only the modes they already render with when called with False.
RendererPlanner = Callable[[bool], RendererPlan]


def _find_malloc_trim() -> Callable[[int], int] | None:
    """Look up glibc's ``malloc_trim``.

    Returns:
        The C function, or None outside Linux or with a C library that has no ``malloc_trim``.
    """
    if not sys.platform.startswith("linux"):
        return None
    trim = getattr(ctypes.CDLL(None), "malloc_trim", None)
    if trim is not None:
        trim.argtypes = (ctypes.c_size_t,)
        trim.restype = ctypes.c_int
    return trim


_MALLOC_TRIM = _find_malloc_trim()


@ovpc.profile(
    name="run_loop.release_freed_heap", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
)
def _release_freed_heap() -> None:
    """Return the free pages of the C heap to the operating system.

    glibc keeps most of the memory that a closed world frees in its arenas instead of returning it to the system, and
    the next world does not reuse all of it, so without this the resident memory grows with every reset.
    """
    if _MALLOC_TRIM is not None:
        _MALLOC_TRIM(0)


class RunState(enum.Enum):
    """The run state the transport controls show."""

    PLAYING = "playing"
    PAUSED = "paused"
    STOPPED = "stopped"


@dataclass(frozen=True)
class Progress:
    """The newest completed step."""

    #: Which world; increases on every rebuild.
    generation: int
    #: Steps completed in this process.
    steps: int
    #: Simulation time after the step, from the simulation clock.
    sim_time_ns: int
    #: Confirmed owner (presentation) time after the step; scene writes are timed on it.
    owner_time_ns: int
    #: The clock's epoch after the step.
    sim_epoch: int = 0
    #: Simulation frames completed in this world, excluding presentation-only frames.
    frames: int = 0


@dataclass
class _ControlCommand(Command):
    """A generation-bound control request whose caller waits for loop acceptance."""

    #: Expected world generation, checked on the loop thread.
    generation: int = 0
    #: Original transition error, preserved for the waiting caller.
    failure: Exception | None = None


class _ExecutionGate:
    """Serialize steps and data transactions in arrival order, allowing same-thread reentry."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._next_ticket = 0
        self._serving = 0
        self._owner: int | None = None
        self._depth = 0

    @contextmanager
    def hold(self) -> Iterator[None]:
        """Wait for preceding transactions, then hold a stable execution boundary."""
        thread = threading.get_ident()
        with self._condition:
            if self._owner != thread:
                ticket = self._next_ticket
                self._next_ticket += 1
                self._condition.wait_for(lambda: ticket == self._serving)
                self._owner = thread
            self._depth += 1
        try:
            yield
        finally:
            with self._condition:
                self._depth -= 1
                if self._depth == 0:
                    self._owner = None
                    self._serving += 1
                    self._condition.notify_all()


class _WorldGate:
    """Readers-writer lock that prefers the writer, so a rebuild is not starved by frame readers."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._readers = 0
        self._writer = False

    @contextmanager
    def read(self, *, wait: bool = True) -> Iterator[bool]:
        with self._condition:
            entered = wait or not self._writer
            if entered:
                self._condition.wait_for(lambda: not self._writer)
                self._readers += 1
        if not entered:
            yield False
            return
        try:
            yield True
        finally:
            with self._condition:
                self._readers -= 1
                self._condition.notify_all()

    @contextmanager
    def write(self) -> Iterator[None]:
        with self._condition:
            self._condition.wait_for(lambda: not self._writer)
            self._writer = True
            self._condition.wait_for(lambda: self._readers == 0)
        try:
            yield
        finally:
            with self._condition:
                self._writer = False
                self._condition.notify_all()


class SimulationHost:
    """Owns the world and the loop that steps it.

    Args:
        open_world: Opens a world for a scene path.
        scene: Initial scene path.
        mark: Called with startup phase names.
        renderer_plan: Renderer plan of the initial world, passed to ``open_world``. Without one, the opener chooses its
            renderers and they cannot be reloaded.
    """

    def __init__(
        self,
        open_world: WorldOpener,
        scene: str,
        *,
        mark: Callable[[str], None] | None = None,
        renderer_plan: RendererPlan | None = None,
    ) -> None:
        self._open_world = open_world
        # The plan the open world was opened with.
        self._renderer_plan = renderer_plan
        self._planner: RendererPlanner | None = None
        # Held from admission until the reopened world has rendered its first frame or fallen back; a new object for
        # each admission, so a reload admitted while the loop replaces the world for another reason stays queued.
        self._requested_reload: object | None = None
        self._renderer_error: str | None = None
        self._mark = mark or (lambda phase: None)
        self.inbox = CommandInbox(on_submit=self.wake)
        self._gate = _WorldGate()
        # A plain RLock can be reacquired by every overdue step ahead of waiting HTTP
        # readers. Queue both kinds of transaction so neither can starve the other.
        self._execution_gate = _ExecutionGate()
        self._wake = threading.Event()
        self._stopping = threading.Event()
        # Set without a lock by request_stop(), which a signal handler calls; errors the stop causes are not failures.
        self._stop_requested = False
        # Why the latest scene open failed. Every open sets it; only start() reads it, to raise from it, and clears it.
        self._open_failure: BaseException | None = None
        self._lock = threading.Lock()
        self._progress_condition = threading.Condition(self._lock)
        self._world: World | None = None
        self._world_listeners: list[Callable[[World], None]] = []
        self._ready_listeners: list[Callable[[World], None]] = []
        self._generation = 0
        self._created_at: str | None = None
        self._started_at: str | None = None
        self._completed_at: str | None = None
        self._progress = Progress(0, 0, 0, 0)
        self._run_state = RunState.STOPPED
        self._pending_steps = 0
        self._redraw = False
        self._next_due = 0.0
        self._ticks = 0
        self._failure: str | None = None
        self._scene = {"path": str(scene), "loading": True, "error": None}
        self._requested_scene: str | None = None
        self._rebuilding = False
        #: Simulation time of the previous command drain, so a scheduled command a step jumped past is applied.
        self._drained_at: int | None = None
        self._thread: threading.Thread | None = None
        self._register_verbs()

    @property
    def run_state(self) -> RunState:
        """The current run state."""
        with self._lock:
            return self._run_state

    @property
    def progress(self) -> Progress:
        """The newest completed step."""
        with self._lock:
            return self._progress

    def add_world_listener(self, listener: Callable[[World], None], *, after_first_step: bool = False) -> None:
        """Call a listener on the thread opening each world.

        Args:
            listener: Callback that may queue scene writes.
            after_first_step: With True, run after a successful first step. By default, run before it.
        """
        listeners = self._ready_listeners if after_first_step else self._world_listeners
        listeners.append(listener)

    def _notify_world_listeners(self, world: World, listeners: list[Callable[[World], None]]) -> None:
        for listener in listeners:
            if self._stop_requested:
                return
            try:
                listener(world)
            except Exception:  # noqa: BLE001 - a listener must not keep the world from rendering
                # A stop can interrupt a listener; that error is expected, not a listener failure.
                if not self._stop_requested:
                    traceback.print_exc()

    @contextmanager
    def reading(self, *, wait: bool = True) -> Iterator[World]:
        """Hold the current world for a short read; a rebuild waits until the block exits.

        Args:
            wait: Wait for a rebuild in progress; otherwise raise at once.

        Yields:
            The world.

        Raises:
            ReloadingError: No world is open, or one is being rebuilt and ``wait`` is false.
        """
        with self._gate.read(wait=wait) as entered:
            with self._lock:
                # World listeners run outside the write gate before the first frame.
                # Nonblocking HTTP reads must also reject that initialization gap.
                world = self._world if entered and (wait or not self._rebuilding) else None
            if world is None:
                raise ReloadingError("the world is loading")
            yield world

    def wake(self) -> None:
        """Wake the loop, such as after a scene write was queued."""
        self._wake.set()

    @contextmanager
    def data_access(self) -> Iterator[World]:
        """Hold one world at a stable execution boundary for a data transaction.

        Yields:
            Current world while stepping and replacement are excluded.

        Raises:
            RuntimeError: If the simulation failed and requires a reset.
            ReloadingError: If no world is open, or one is being loaded or replaced.
        """
        with self._execution_gate.hold(), self.reading(wait=False) as world:
            with self._lock:
                if self._failure is not None:
                    raise RuntimeError(self._failure)
            yield world

    def request_redraw(self) -> None:
        """Render one more frame even while paused."""
        with self._lock:
            self._redraw = True
        self.wake()

    def world_load_state(self) -> tuple[bool, str | None]:
        """Report whether a pending pane can wait for the world to become usable.

        Returns:
            Whether loading, rebuilding or a failed step can be resolved by waiting for startup or reset,
            and any current failure. A failed open with no world ends the wait immediately.
        """
        with self._lock:
            if self._scene["loading"] or self._rebuilding:
                return True, None
            if self._world is None:
                return False, self._scene["error"]
            # A failed step keeps the world but closes its command queue. Reset replaces both.
            return self._failure is not None, self._failure

    def scene_state(self) -> dict[str, Any]:
        """Return the scene path and whether a switch is in progress.

        Returns:
            Scene path and loading state.
        """
        with self._lock:
            return dict(self._scene)

    @property
    def renderer_plan(self) -> RendererPlan | None:
        """The renderer plan the open world was opened with; None when the opener chooses its renderers."""
        with self._lock:
            return self._renderer_plan

    def set_renderer_planner(self, planner: RendererPlanner) -> None:
        """Let ``planner`` choose the renderer plan of every world this host opens from now on.

        Args:
            planner: Called on the loop thread before each world opens. With True it returns the plan to open, which
                includes the render modes viewports requested; with False, the plan to fall back to, which keeps every
                viewport on the mode it already renders with, or on the mode it is moving to within the open world.

        Raises:
            ValueError: This host was created without a renderer plan, so its opener chooses the renderers.
        """
        with self._lock:
            if self._renderer_plan is None:
                raise ValueError("this host was created without a renderer plan, so it cannot plan renderers")
            self._planner = planner

    def renderer_reload(self) -> tuple[bool, str | None]:
        """Return whether a reload for new renderers is in progress, and why the last one failed.

        Returns:
            Whether :meth:`reload_renderers` was admitted and has not finished, and the error of the last failed
            reload (None after any other replacement of the world).
        """
        with self._lock:
            return self._requested_reload is not None, self._renderer_error

    def reload_renderers(self) -> dict[str, Any]:
        """Admit reopening the current scene with the renderer plan the planner requests; the loop reopens it.

        The world is replaced, as by a scene switch. If the requested plan fails to open or to render its first frame,
        the scene reopens with the fallback plan and :meth:`renderer_reload` reports the error until the world is next
        replaced.

        Returns:
            ``{"accepted"}`` and a ``reason`` when refused.

        Raises:
            ValueError: This host has no renderer planner.

        Example:

            .. code-block:: python

                result = host.simulation.reload_renderers()
                print(result["accepted"])
        """
        with self._lock:
            if self._planner is None:
                raise ValueError("this host has no renderer planner, so it cannot reload renderers")
            # A reset, a rebuild for edits, a scene switch and a renderer reload all replace the world.
            if (
                self._rebuilding
                or self._requested_scene is not None
                or self._requested_reload is not None
                or self._scene["loading"]
            ):
                return {"accepted": False, "reason": "the world is being replaced"}
            self._requested_reload = object()
            self._renderer_error = None
            self._scene = {**self._scene, "loading": True, "error": None}
        self.wake()
        return {"accepted": True}

    def status(self) -> dict[str, Any]:
        """Return the run-state block of ``/state``.

        Returns:
            Authoritative run-state metadata.
        """
        with self._lock:
            world = self._world
            state = {
                "run_state": self._run_state.value,
                "resetting": self._rebuilding
                or self._requested_scene is not None
                or self._requested_reload is not None,
                "sim_time_ns": self._progress.sim_time_ns,
                "presentation_time_ns": self._progress.owner_time_ns,
                "step_count": self._progress.frames,
                "sim_epoch": self._progress.sim_epoch,
                "ticks": self._ticks,
                "generation": self._generation,
                "created_at": self._created_at,
                "started_at": self._started_at,
                "completed_at": self._completed_at,
                "failure": self._failure,
                "scene": dict(self._scene),
            }
        state["capture"] = world.commands.stats() if world is not None else None
        state["commands"] = self.inbox.stats()
        # Publish terminal failures with the paused run state after the host handles them.
        return state

    def control_simulation(self, *, generation: int, action: str, count: int = 1) -> None:
        """Queue an existing control command and wait for the loop to accept it.

        Presentation remains available while paused. Pausing a stopped world preserves its
        authoring mode. Step and stop acknowledge scheduling, not completion of frames or scene loading.
        A pending scene replacement cannot be controlled through its old identity.

        Args:
            generation: World generation observed by the caller.
            action: Resume, pause, step, or stop the named simulation.
            count: Number of simulation frames to schedule for step.

        Raises:
            LookupError: The named world was replaced.
            ReloadingError: The world is loading, replacing, or shutting down.
            ValueError: The action is invalid or the world has failed.
            RuntimeError: The native playback transition failed.
            TimeoutError: Completion is unconfirmed; the queued action may still apply.

        Example:

            Pause a loaded host from a thread other than its simulation loop.

            .. code-block:: python

                generation = host.simulation.progress.generation
                host.simulation.control_simulation(generation=generation, action="pause")
                print(host.simulation.run_state.value)
        """
        with self._lock:
            if generation != self._generation:
                raise LookupError("The simulation no longer exists")
            if (
                self._stopping.is_set()
                or self._rebuilding
                or self._requested_scene
                or self._requested_reload is not None
                or self._scene["loading"]
            ):
                raise ReloadingError("The simulation is loading or stopping")
        if action not in {"resume", "pause", "step", "stop"}:
            raise ValueError("Unknown simulation action")
        command = _ControlCommand(
            verb="play" if action == "resume" else action,
            args={"count": count} if action == "step" else {},
            generation=generation,
        )
        self.inbox.submit(command)
        deadline = time.monotonic() + 10.0
        while not command.completed.wait(0.1):
            if self._stopping.is_set():
                raise ReloadingError("The simulation is stopping")
            if time.monotonic() >= deadline:
                raise TimeoutError("Control action is unconfirmed; inspect the simulation before retrying")
        if command.failure is not None:
            raise command.failure
        if command.error is not None:
            raise RuntimeError(command.error)

    def open_scene(self, path: str) -> dict[str, Any]:
        """Admit a switch to another scene; it is opened by the loop.

        Args:
            path: USD file to open.

        Returns:
            ``{"accepted", "path"}`` and a ``reason`` when refused.

        Raises:
            FileNotFoundError: The scene is not a file.
        """
        scene = Path(path).expanduser()
        if not scene.is_file():
            raise FileNotFoundError(f"scene not found: {scene}")
        resolved = str(scene.resolve())
        with self._lock:
            if self._requested_scene is not None or self._requested_reload is not None or self._scene["loading"]:
                return {"accepted": False, "path": resolved, "reason": "a scene switch is already in progress"}
            self._requested_scene = resolved
            self._scene = {"path": resolved, "loading": True, "error": None}
        self.wake()
        return {"accepted": True, "path": resolved}

    def wait_for_time(self, time_ns: int, generation: int, timeout_s: float) -> Progress:
        """Wait until a step of world ``generation`` has completed past owner time ``time_ns``.

        Args:
            time_ns: Owner time that must be confirmed, such as a scene write's activation time.
            generation: World generation the time belongs to.
            timeout_s: Seconds to wait.

        Returns:
            The progress that covered the time.

        Raises:
            ReloadingError: The world was replaced first.
            TimeoutError: No step covered the time in time.
            RuntimeError: The host stopped before confirming the requested time.
        """
        self.wake()
        with self._progress_condition:
            covered = self._progress_condition.wait_for(
                lambda: self._stopping.is_set()
                or self._progress.generation != generation
                or self._progress.owner_time_ns >= time_ns,
                timeout=timeout_s,
            )
            if self._stopping.is_set():
                raise RuntimeError("The simulation is stopping")
            if self._progress.generation != generation:
                raise ReloadingError("the world was replaced")
            if not covered:
                raise TimeoutError(f"owner time {time_ns} was not reached within {timeout_s:g}s")
            return self._progress

    def wait_for_progress(self, steps: int, timeout_s: float) -> Progress:
        """Wait until more than ``steps`` steps have completed, or the timeout passes.

        Args:
            steps: Step count already seen.
            timeout_s: Seconds to wait.

        Returns:
            The newest progress, which may be unchanged on timeout.
        """
        with self._progress_condition:
            self._progress_condition.wait_for(lambda: self._progress.steps > steps, timeout=timeout_s)
            return self._progress

    def start(self) -> None:
        """Open the initial world, render its first frame and start the loop.

        Raises:
            RuntimeError: The initial world could not be opened.
        """
        with self._lock:
            scene = self._scene["path"]
        if self._stop_requested:
            return
        self._replace_world(scene, fallback=None)
        if self._world is None:
            failure, self._open_failure = self._open_failure, None
            # Chain the open's error, so a caller can tell an interrupted open from a broken scene.
            raise RuntimeError(f"could not open {scene}: {self._scene['error']}") from failure
        if self._stop_requested:
            return
        self._thread = threading.Thread(target=self._loop, name="app-run-loop", daemon=True)
        self._thread.start()

    def request_stop(self) -> None:
        """Mark the host as stopping before :meth:`shutdown` runs.

        Errors that the stop causes in a scene open or a world listener are then not reported as failures. It only
        stores a flag and takes no lock, so a signal handler can call it at any point, including inside
        :meth:`shutdown`.
        """
        self._stop_requested = True

    def shutdown(self) -> None:
        """Stop the loop and close the world. Safe to call twice.

        The simulation is stopped first, which ends a step in progress, so the loop can be joined before the world it
        steps is closed.
        """
        self._stop_requested = True
        self._stopping.set()
        with self._progress_condition:
            self._progress_condition.notify_all()
        self.wake()
        with self._lock:
            running = self._world
        if running is not None:
            running.simulation.stop()
        if self._thread is not None:
            self._thread.join(timeout=30.0)
            if self._thread.is_alive():
                _LOGGER.error("The host loop did not stop; leaving its world open")
                return
            self._thread = None
        with self._gate.write():
            world, self._world = self._world, None
        if world is not None:
            world.close()

    def _register_verbs(self) -> None:
        def play(command: Command) -> str:
            with self._lock:
                if self._failure is not None:
                    raise RuntimeError("the simulation failed; stop to reset it")
                if self._run_state is not RunState.PLAYING:
                    self._next_due = time.monotonic()
                self._run_state = RunState.PLAYING
                self._started_at = self._started_at or datetime.now(timezone.utc).isoformat()
                self._pending_steps = 0
                return self._run_state.value

        def pause(command: Command) -> str:
            with self._lock:
                if self._run_state is RunState.PLAYING:
                    self._run_state = RunState.PAUSED
                self._pending_steps = 0
                return self._run_state.value

        def stop(command: Command) -> str:
            with self._lock:
                if self._requested_scene is None:
                    self._requested_scene = self._scene["path"]
                return RunState.STOPPED.value

        def step(command: Command) -> str:
            count = command.args.get("count", 1)
            if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= MAX_STEP_COUNT:
                raise ValueError(f"step count must be between 1 and {MAX_STEP_COUNT}")
            with self._lock:
                # Stepping leaves the world part-way through its timeline: paused, not stopped.
                self._run_state = RunState.PAUSED
                self._pending_steps += count
                self._started_at = self._started_at or datetime.now(timezone.utc).isoformat()
                return self._run_state.value

        handlers = {"play": play, "pause": pause, "step": step, "stop": stop}

        def control(command: Command) -> str:
            """Run an existing control handler after validating generation-bound requests.

            Args:
                command: Internal command or waiting control-plane request.

            Returns:
                Run state reported by the shared control handler.

            Raises:
                LookupError: A control request targets a replaced simulation.
                ReloadingError: A control request arrives while the simulation is loading or stopping.
                ValueError: A control request other than stop arrives after the simulation failed.
                RuntimeError: The simulation failed during a play or pause transition.
                Exception: The control handler failed.
            """
            # The loop drains this queue between steps. Both transports use the same
            # handlers; control requests additionally validate identity and confirm acceptance.
            try:
                if isinstance(command, _ControlCommand):
                    with self._lock:
                        if command.generation != self._generation:
                            raise LookupError("The simulation no longer exists")
                        if (
                            self._stopping.is_set()
                            or self._rebuilding
                            or self._requested_scene
                            or self._requested_reload is not None
                            or self._scene["loading"]
                        ):
                            raise ReloadingError("The simulation is loading or stopping")
                        if command.verb != "stop" and (self._failure is not None or self._world is None):
                            raise ValueError("The simulation failed; reset it before resuming")
                        world = self._world
                result = handlers[command.verb](command)
                if isinstance(command, _ControlCommand) and command.verb in {"play", "pause"}:
                    self._set_running(world, command.verb == "play")
                    with self._lock:
                        if self._failure is not None:
                            raise RuntimeError(self._failure)
                return result
            except Exception as error:
                if isinstance(command, _ControlCommand):
                    command.failure = error
                raise

        for verb in handlers:
            self.inbox.register(verb, control, exclusive=verb != "step")

    def _loop(self) -> None:
        while not self._stopping.is_set():
            self._wake.clear()
            try:
                timeout = self._tick()
            except Exception as error:  # noqa: BLE001 - one failed iteration must not end the loop
                if self._stopping.is_set():
                    _LOGGER.info(f"Host loop iteration ended by shutdown: {type(error).__name__}: {error}")
                    break
                with self._lock:
                    self._failure = f"host loop failed: {type(error).__name__}: {error}"
                    self._completed_at = self._completed_at or datetime.now(timezone.utc).isoformat()
                traceback.print_exc()
                timeout = IDLE_WAIT_SECONDS
            if timeout > 0.0:
                self._wake.wait(timeout)

    def _tick(self) -> float:
        """Run one loop iteration and return how long to wait before the next.

        Returns:
            Delay in seconds before the next iteration.
        """
        with self._execution_gate.hold():
            return self._tick_locked()

    @ovpc.profile(
        name="SimulationHost._tick_locked", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def _tick_locked(self) -> float:
        with self._lock:
            self._ticks += 1
            world = self._world
        now = world.sim_time_ns if world is not None else 0
        self.inbox.drain(now, self._drained_at)
        self._drained_at = now
        with self._lock:
            requested, self._requested_scene = self._requested_scene, None
            reload = self._requested_reload
            previous = self._scene["path"] if world is None else world.scene
        if requested is not None or reload is not None:
            try:
                self._replace_world(requested or previous, fallback=previous, reload=reload is not None)
            finally:
                with self._lock:
                    # A reload admitted while this tick replaced the world without a reload stays queued.
                    if self._requested_reload is reload:
                        self._requested_reload = None
            return 0.0
        if world is None:
            return IDLE_WAIT_SECONDS
        authoring = world.authoring
        if (
            authoring is not None
            and authoring.revision != world.authoring_revision
            and (self.run_state is RunState.PLAYING or self._pending_steps > 0)
        ):
            # Physics must initialize from the composed authored state, including
            # shape/mass/schema changes; stage writes alone do not update the engine.
            run_state, pending_steps = self.run_state, self._pending_steps
            self._replace_world(world.scene, fallback=None)
            with self._lock:
                if self._world is not None:
                    self._run_state = run_state
                    self._pending_steps = pending_steps
                    self._started_at = datetime.now(timezone.utc).isoformat()
                    self._next_due = time.monotonic()
            return 0.0
        with self._lock:
            failed = self._failure is not None
            state = self._run_state
            simulate = False
            wait = 0.0
            if failed:
                wait = IDLE_WAIT_SECONDS
            elif state is RunState.PLAYING:
                simulate = True
                now = time.monotonic()
                if now < self._next_due:
                    wait = self._next_due - now
                else:
                    self._next_due = max(self._next_due + world.rate.period_s, now)
            elif self._pending_steps > 0:
                self._pending_steps -= 1
                simulate = True
            elif self._redraw or world.has_pending():
                self._redraw = False
            else:
                wait = IDLE_WAIT_SECONDS
        if not simulate and not failed:
            # Paused: presentation may still step, simulation time must not.
            self._set_running(world, False)
        if wait:
            return wait
        self._step(world, simulate=simulate)
        return 0.0

    def _set_running(self, world: World, running: bool) -> None:
        try:
            world.set_running(running)
        except Exception as error:  # noqa: BLE001 - published through /state
            if self._stopping.is_set():
                _LOGGER.info(f"Run state change ended by shutdown: {type(error).__name__}: {error}")
                return
            with self._lock:
                # Keep the first failure: it says why; later ones only say the simulation is terminal.
                self._failure = self._failure or f"{type(error).__name__}: {error}"
                self._completed_at = self._completed_at or datetime.now(timezone.utc).isoformat()
                self._run_state = RunState.PAUSED

    def _step(self, world: World, *, simulate: bool = False) -> None:
        try:
            if simulate:
                world.step_simulation_frame()
            else:
                world.step_frame()
        except Exception as error:  # noqa: BLE001 - published through /state
            if self._stopping.is_set():
                # Shutdown stops the simulation to end this step; that is not a simulation failure.
                _LOGGER.info(f"Simulation step ended by shutdown: {type(error).__name__}: {error}")
                return
            message = f"{type(error).__name__}: {error}"
            with self._lock:
                self._failure = self._failure or message
                self._completed_at = self._completed_at or datetime.now(timezone.utc).isoformat()
                self._run_state = RunState.PAUSED
            _LOGGER.error(f"Simulation step failed: {message}")
            return
        with self._progress_condition:
            self._progress = Progress(
                self._generation,
                self._progress.steps + 1,
                world.sim_time_ns,
                world.current_time,
                world.clock.epoch,
                world.clock.next_index,
            )
            self._progress_condition.notify_all()

    def _plans(self) -> tuple[RendererPlan | None, RendererPlan | None]:
        """Ask the planner for the plan to open and the plan to fall back to.

        Returns:
            The requested and the fallback plan; the current plan for both without a planner.
        """
        with self._lock:
            planner, current = self._planner, self._renderer_plan
        if planner is None:
            return current, current
        return planner(True), planner(False)

    @ovpc.profile(
        name="SimulationHost._replace_world", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def _replace_world(
        self,
        scene: str,
        *,
        fallback: str | None,
        reload: bool = False,
        plan: RendererPlan | None = None,
        retry: bool = True,
    ) -> None:
        """Close the current world and open ``scene``, or ``fallback`` with the fallback renderer plan if that fails.

        Args:
            scene: Scene identifier or file path.
            fallback: Scene to open if the requested scene fails.
            reload: The replacement opens renderers that viewports requested; report its failure as a renderer error.
            plan: Renderer plan to open ``scene`` with instead of the planner's requested plan.
            retry: Reopen the scene with the fallback plan if the requested plan opens but fails its first frame.
        """
        target, settled = (plan, plan) if plan is not None else self._plans()
        candidates = [(scene, target)]
        if fallback is not None:
            candidates.append((fallback, settled))
        with self._lock:
            self._rebuilding = True
        # Times scheduled in the old world's simulation time mean nothing in the new one.
        self.inbox.cancel_scheduled("the world was replaced before the command's target time")
        with self._gate.write():
            with self._progress_condition:
                old, self._world = self._world, None
                self._generation += 1
                self._created_at = datetime.now(timezone.utc).isoformat()
                self._started_at = None
                self._completed_at = None
                self._progress = Progress(self._generation, self._progress.steps, 0, 0)
                self._progress_condition.notify_all()
            if old is not None:
                try:
                    old.close()
                except Exception:  # noqa: BLE001 - a failed close must not keep the host without a world
                    traceback.print_exc()
            error = None
            world = None
            opened = None
            last_error = None
            first_failure: BaseException | None = None
            for candidate, candidate_plan in candidates:
                try:
                    if candidate_plan is None:
                        world = self._open_world(candidate, self.wake)
                    else:
                        world = self._open_world(candidate, self.wake, renderer_plan=candidate_plan)
                    opened = candidate_plan
                    break
                except Exception as failure:  # noqa: BLE001 - reported through the scene block
                    message = f"{type(failure).__name__}: {failure}"
                    error = error or message
                    last_error = message
                    first_failure = first_failure or failure
                    if self._stop_requested:
                        # A stop interrupted the open, which an import can turn into this error; it is not a scene
                        # failure, and opening the fallback would only delay the stop.
                        break
                    _LOGGER.error(f"Could not open {candidate}: {message}")
            self._open_failure = first_failure if world is None else None
            with self._lock:
                if world is not None:
                    self._renderer_plan = opened
                # A reload reports why its plan failed; any other replacement clears that report.
                reload_failed = reload and (world is None or opened != target)
                self._renderer_error = error if reload_failed else None
                # The scene itself is fine when the fallback plan reopened it, so only the renderers report the error.
                # When it did not reopen either, that failure is why the scene has no world.
                if reload_failed:
                    scene_error = None if world is not None else last_error
                else:
                    scene_error = error
                self._world = world
                self._failure = None
                self._run_state = RunState.STOPPED
                self._pending_steps = 0
                self._redraw = False
                self._rebuilding = world is not None
                self._drained_at = None
                self._scene = {
                    "path": world.scene if world else scene,
                    "loading": world is not None,
                    "error": scene_error,
                }
                if world is None:
                    self._completed_at = datetime.now(timezone.utc).isoformat()
        if world is None:
            return
        self._mark("world")
        self._notify_world_listeners(world, self._world_listeners)
        # A signal during native imports can request shutdown while the open still succeeds.
        if self._stop_requested:
            return
        # Initialization can wait on a renderer indefinitely. Keep HTTP reads outside the
        # simulation's publication gate until its first frame has completed.
        with self._gate.write():
            try:
                self._step(world)
            finally:
                with self._lock:
                    failure = self._failure
                    # A requested plan that opened but cannot render reopens the scene with the fallback plan.
                    reopen = retry and failure is not None and reload and opened == target and target != settled
                    if reopen:
                        # Clients keep seeing the reload in progress rather than the failure, which
                        # renderer_reload() reports once the reopen has finished.
                        self._renderer_plan = settled
                        self._failure = None
                        self._completed_at = None
                    else:
                        self._rebuilding = False
                        self._scene["loading"] = False
        if reopen:
            _LOGGER.error(f"The requested renderers failed their first frame: {failure}")
            self._replace_world(world.scene, fallback=None, plan=settled, retry=False)
            with self._lock:
                self._renderer_error = failure
            return
        if failure is None:
            self._notify_world_listeners(world, self._ready_listeners)
        if old is not None:
            # After the first frame: the new world can reuse freed memory while it loads, and the trim stays off the
            # path from Stop to the first frame.
            _release_freed_heap()
