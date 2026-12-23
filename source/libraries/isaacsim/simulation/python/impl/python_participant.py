# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""A Python generator driven by the ordinary participant lifecycle."""

from __future__ import annotations

from collections.abc import Callable, Generator
from typing import Any

from isaacsim.common.interfaces import (
    Cadence,
    ISimulationView,
    IViewParticipant,
    ParticipantActivation,
    RationalRate,
)
from isaacsim.common.logging import Logger

_LOGGER = Logger(__name__)


class PythonParticipant(IViewParticipant):
    """Run a Python generator once per scheduled activation.

    Attach this participant with ``simulation.attach_participant``. The runtime owns its worker, activation
    ordering, failure propagation and cleanup. The task starts on its first activation, after native engines
    initialize. Each yield finishes an activation; returning marks ``done``. A finished participant still receives
    activations but does not run the generator. The owner can suspend a fixed-rate participant and any associated
    physics. Reactive participants cannot be suspended; after completion they accept later triggers without running
    the generator or publishing output, until the simulation closes. No simulation, renderer or viewer is created here.
    Write the stage only through the data context: a direct write to the stage during the run, such as through a
    borrowed stage, is not recorded, and its value may report a publication time earlier than its write.
    Import native Python extensions on the application thread before starting the simulation. Construction
    initializes Warp's runtime, so its one-time cost does not count against an activation timeout; if that fails, the
    task's first Warp use initializes it. Python
    thread-local state persists between activations until the worker exits. Finish thread-affine context managers
    before yielding: close() can unwind an unfinished generator on the thread that removes the participant or
    closes the owner, after its worker exits.
    Close the simulation before interpreter shutdown.

    In a process that joins a remote run, attach it to ``RemoteContext.simulation``: the simulation drives it over the
    participant route as the host binds its slot, which has no initialization activation, with or without a stage. Its
    view reads the host's input of each activation, and what it writes goes to the host with the step write that ends
    the activation, as that activation's output. As in the host's process, the view carries stage input and output
    only and serves no engine data, apart from some body fields: use the process's own context for the engine.
    Unlike in the host's process:

    1. it reads over the network, one round trip to the host per read, which waits without the Python interpreter lock;
    2. it has no timed reads, which fail with NOT_SUPPORTED;
    3. it reads explicit prim paths only: a filter query fails with NOT_SUPPORTED in ``read()`` and
       ``read_attributes()``, and a prim named twice in ``read_attributes()`` fails with INVALID_ARGUMENT;
    4. it cannot read ``usd-path``, clone prims, remove prims or use prim helpers that find prims through ``usd-path``,
       which fail with NOT_SUPPORTED;
    5. the host checks its writes only with the step write that ends its activation, after the activation returned, so
       for a write the host refuses, the participant's part fails with the host's status and the host's run fails with
       the host's message; the view itself refuses at the call, as on the host, a repeated column, a write at another
       time, a write between output-rate points, and untyped values of rank three or more that are not tuple arrays;
    6. its activations' epoch is always 0;
    7. it has no data access in ``initialize()``, where reads and writes fail with PRECONDITION_FAILED;
    8. ``on_published()`` follows each activation once the host accepted its output, which may precede the output's
       publication;
    9. calls of the process's own context inside its activations are calls from outside the run, not activation input or
       output, and before ``finalize()`` they reach the local stage;
    10. through its view it reads no renderer frame publications, which a ``RenderProductSource`` reads; a camera
        sensor's outputs, which a ``SensorOutputSource`` reads, are attributes it reads like any other;
    11. once the host's run started, it takes part only in a host slot that never took part;
    12. it takes part until the joined simulation closes: a stage-free context's ``close()`` closes it, while closing a
        stage-backed context before ``finalize()`` closes only its stage and leaves the simulation open;
    13. the participants of one joined process initialize independently, with no order between them, so a dependency of
        one on another's initialization, as between a provider and its consumer, is not supported;
    14. a callback that fails with STOPPED ends its part as the end of the run, not as its failure: it reports a failure
        of its own with another code.

    Attach with ``reactive=True, trigger_producers=[...]`` to resume on selected producers' publications instead
    of a fixed cadence. Reactive participants first activate at time zero, then only when triggered; simultaneous
    triggers coalesce. The host does not call ``get_next_activation_time()`` for reactive attachments. The same
    generator, activation timing, exception handling, and cleanup apply in both modes.

    Args:
        task: Generator factory receiving the activation-scoped data context. Read and write it only inside
            the generator. Yield any application-defined value to expose it through ``value`` at the next
            completed execution boundary. Generator cleanup runs when the runtime closes the participant.
        rate: Exact activation frequency for fixed-rate attachments, defaulting to 60 Hz. Copied at construction;
            it does not schedule reactive attachments.
    """

    def __init__(
        self,
        task: Callable[[ISimulationView], Generator[Any, None, Any]],
        *,
        rate: RationalRate | None = None,
    ) -> None:
        super().__init__()
        rate = rate if rate is not None else RationalRate(60, 1)
        if not callable(task):
            raise TypeError("task must be a generator factory")
        # Initialize Warp's native runtime now, before the participant's first activation, instead of at the task's
        # first Array conversion or Warp call. The one-time initialization loads large native libraries; on a cold
        # machine it can outlast the activation timeout, which an activation would count it against. Imported here
        # so that importing this package does not load Warp.
        import warp  # noqa: PLC0415

        try:
            warp.init()
        except Exception as error:
            # A task that never uses Warp must still run, for example when Warp cannot create its kernel cache. Warp
            # stays uninitialized, and a later first use initializes it or reports the error.
            _LOGGER.verbose(f"Warp did not initialize before the first activation: {error}")
        self._task: Callable[[ISimulationView], Generator[Any, None, Any]] | None = task
        self._cadence = Cadence(rate)
        self._view: ISimulationView | None = None
        self._program: Generator[Any, None, Any] | None = None
        self._initialized = False
        self._closed = False
        self._done = False
        self._value: Any = None
        self._result: Any = None
        self._activation: ParticipantActivation | None = None

    @property
    def done(self) -> bool:
        """Whether the task returned normally; read at a completed execution boundary."""
        return self._done

    @property
    def value(self) -> Any:
        """Value yielded by the latest activation, or None before startup and after completion."""
        return self._value

    @property
    def result(self) -> Any:
        """The generator's return value, available after ``done`` becomes true."""
        return self._result

    @property
    def activation(self) -> ParticipantActivation | None:
        """Current or most recent activation, including simulation time, elapsed time and resume epoch."""
        return self._activation

    def initialize(self, view: ISimulationView) -> None:
        """Borrow the runtime's simulation view without running application code yet.

        Args:
            view: Activation-scoped simulation view supplied by the runtime.

        Raises:
            RuntimeError: This participant was already initialized or closed.
        """
        if self._initialized or self._closed:
            raise RuntimeError("A PythonParticipant can be initialized only once")
        self._view = view
        self._initialized = True

    def get_next_activation_time(self) -> int:
        """Return the next exact activation on this participant's timeline, in nanoseconds.

        Returns:
            The rational period multiplied by the activation index, rounded to the nearest nanosecond with ties going
            to the later one. Only the product is rounded, so the period's rounding error does not accumulate.
        """
        return self._cadence.next_time()

    def execute(self, activation: ParticipantActivation) -> bool:
        """Advance the task once and allow its writes to publish.

        Args:
            activation: Timing assigned by the scheduler.

        Returns:
            Whether the task ran; actual data writes determine reactive publication.

        Raises:
            RuntimeError: The runtime has not initialized this participant or already closed it.
            TypeError: The task did not return a generator.
        """
        if not self._initialized or self._closed:
            raise RuntimeError("The participant is not open")
        self._activation = activation
        self._cadence.accept(activation.time)
        if self._done:
            return False
        if self._program is None:
            # Only close() clears the task, and a closed participant was rejected above.
            assert self._task is not None
            self._program = self._task(self._view)
            if not isinstance(self._program, Generator):
                self._program = None
                raise TypeError("task must return a generator; yield after each activation")
        try:
            self._value = next(self._program)
        except StopIteration as finished:
            self._value = None
            self._result = finished.value
            self._done = True
        return True

    def close(self) -> None:
        """Unwind the generator and release its data context; repeated closes are harmless."""
        if self._closed:
            return
        self._closed = True
        try:
            if self._program is not None:
                self._program.close()
        finally:
            self._program = None
            self._view = None
            self._task = None
