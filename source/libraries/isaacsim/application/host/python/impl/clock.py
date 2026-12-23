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

"""The simulation clock: a fixed-rate participant whose own timeline is the simulation time the app shows.

Owner time advances whenever any participant runs, including capture and rendering while the app is paused.
Simulation participants (the clock, and physics when an app adds it) are suspended while
paused instead, so presentation keeps running but their timelines do not move. On resume a suspended participant's
timeline continues where it stopped, at an owner time offset from it; the clock tracks that offset so the host can step
to exactly its next activation. ``Simulation.step`` runs the activations at its target time, so the host steps to the
activation's owner time itself.
"""

from __future__ import annotations

import threading
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from isaacsim.simulation import RationalRate

__all__ = ["SimulationClock"]


class SimulationClock:
    """Application participant that counts simulation frames on its own timeline.

    Activation ``k`` of the clock is at ``period.time_at(k)`` on its timeline. Its owner time is that time plus an
    offset, which grows when the clock is resumed after owner time reached its next activation: the scheduler then runs
    the activation at the earliest coordinate not yet sealed, one nanosecond after the confirmed owner time, and the
    epoch increases. :meth:`prepare_resume` predicts which of the two happens; :meth:`confirm_step` checks the
    prediction against what the worker observed.

    Args:
        simulation: Created, not yet started, simulation.
        position: Pipeline position, between the capture participant and the renderer.
        rate: Activation rate; the frame rate.
        identity: Participant identity.
    """

    IDENTITY = "simulation_clock"

    def __init__(self, simulation: Any, *, position: int, rate: RationalRate, identity: str = IDENTITY) -> None:
        import isaacsim.simulation as orchestration

        simulation.attach_participant(identity, position=position)
        self._view = simulation.bind_view(orchestration.SimulationViewContext(identity, rate=rate))
        self.identity = identity
        from isaacsim.simulation import Period

        self._period = Period(rate)
        self._lock = threading.Lock()
        self._next_index = 0
        self._epoch = 0
        self._offset = 0
        self._moved_on_resume = False
        self._failure: str | None = None
        self._thread: threading.Thread | None = None

    @property
    def next_index(self) -> int:
        """Index of the next activation on the clock's timeline; the number of simulated frames."""
        with self._lock:
            return self._next_index

    @property
    def sim_time_ns(self) -> int:
        """Simulation time at the next clock activation, so ``N`` frames read ``N`` periods."""
        with self._lock:
            return self._period.time_at(self._next_index)

    @property
    def epoch(self) -> int:
        """How many times resuming moved the clock's timeline against owner time."""
        with self._lock:
            return self._epoch

    @property
    def failure(self) -> str | None:
        """Why the worker stopped abnormally, or None."""
        with self._lock:
            return self._failure

    def next_owner_time(self) -> int:
        """Owner time at which the clock's next activation runs, assuming it is not suspended.

        Returns:
            Next activation time in owner-clock nanoseconds.
        """
        with self._lock:
            return self._period.time_at(self._next_index) + self._offset

    def prepare_resume(self, owner_time: int) -> None:
        """Account for a resume at confirmed owner time ``owner_time``; call it before resuming.

        If owner time reached the next activation while the clock was suspended, the scheduler moves it to the next
        unsealed nanosecond, ``owner_time + 1``, and increases the epoch; otherwise it keeps its place.

        Args:
            owner_time: Confirmed owner time at the resume.
        """
        with self._lock:
            own = self._period.time_at(self._next_index)
            moved = owner_time >= own + self._offset
            if moved:
                self._offset = owner_time + 1 - own
            # A move not yet confirmed by an activation still raises the epoch that activation reports.
            self._moved_on_resume = self._moved_on_resume or moved

    def confirm_step(self, index: int, epoch: int) -> None:
        """Check that one stepped activation matches the predicted frame and clock epoch.

        Args:
            index: The next index before the step.
            epoch: The epoch before the step.

        Raises:
            RuntimeError: The scheduler ran the clock elsewhere than predicted.
        """
        with self._lock:
            moved, self._moved_on_resume = self._moved_on_resume, False
            if self._next_index != index + 1 or (self._epoch > epoch) != moved:
                raise RuntimeError(
                    f"the simulation clock is at frame {self._next_index} (epoch {self._epoch}); expected frame "
                    f"{index + 1} {'after' if moved else 'without'} a move from epoch {epoch}"
                )

    def start(self) -> None:
        """Start the worker; it waits for the first activation."""
        self._thread = threading.Thread(target=self._run, name=f"{self.identity}-participant", daemon=True)
        self._thread.start()

    def join(self, timeout_s: float = 30.0) -> bool:
        """Join the worker after the simulation stopped.

        Returns:
            Whether the worker has exited; the view is released only then.

        Args:
            timeout_s: Maximum wait in seconds.
        """
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            if self._thread.is_alive():
                return False
        self._view = None
        return True

    def _run(self) -> None:
        view = self._view
        try:
            while view.step():
                index = self._period.index_at_or_after(int(view.current_time))
                with self._lock:
                    self._next_index = index + 1
                    self._epoch = int(view.epoch)
        except Exception as error:  # noqa: BLE001 - published through /state
            with self._lock:
                self._failure = f"{type(error).__name__}: {error}"
