# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Callback subscriptions and dispatch for Newton solver substeps."""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

import newton

if TYPE_CHECKING:
    from .newton_stage import NewtonStage

PreSolverCallback = Callable[[newton.Model, newton.State, newton.Control, newton.Contacts | None, float], None]


class NewtonCallbacks:
    """Own solver callback subscriptions and their captured work.

    Args:
        stage: Runtime supplying simulation inputs and graph lifecycle.
    """

    def __init__(self, stage: NewtonStage) -> None:
        self._stage = stage
        self._pre_solver_callbacks: dict[int, tuple[int, PreSolverCallback]] = {}
        self._next_subscription_id = 0

    def subscribe_pre_solver(self, callback: PreSolverCallback, order: int = 0) -> int:
        """Add a subscription and invalidate captured work.

        Args:
            callback: Function accepting ``(model, state, control, contacts, dt)``.
            order: Execution priority, with lower values first.

        Returns:
            Subscription identifier for removal.
        """
        if not callable(callback):
            raise TypeError("Pre-solver callback must be callable")
        self._next_subscription_id += 1
        subscription_id = self._next_subscription_id
        self._pre_solver_callbacks[subscription_id] = (order, callback)
        self._stage.graph = None
        self._stage._kernels_compiled = False
        return subscription_id

    def unsubscribe_pre_solver(self, subscription_id: int) -> None:
        """Remove a subscription and invalidate captured work if it existed.

        Args:
            subscription_id: Identifier returned by subscribe.
        """
        if self._pre_solver_callbacks.pop(subscription_id, None) is not None:
            self._stage.graph = None

    def notify_pre_solver(self, state: newton.State, contacts: newton.Contacts | None, dt: float) -> None:
        """Invoke callbacks before a solver substep, including during graph capture.

        Args:
            state: Current substep input state.
            contacts: Contact buffer passed to the solver, or None for internal contacts.
            dt: Substep duration in seconds.
        """
        for _, callback in sorted(self._pre_solver_callbacks.values(), key=lambda entry: entry[0]):
            callback(self._stage.model, state, self._stage.control, contacts, dt)
