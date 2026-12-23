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

"""The command inbox: ordering, coalescing, exclusive run-state verbs, time targets, and failures as data."""

from __future__ import annotations

import pytest
from isaacsim.application.host.impl.commands import Command, CommandInbox, LatePolicy, TimeTarget


def make_inbox() -> tuple[CommandInbox, list[str]]:
    """Provide make inbox behavior for the test.

    Returns:
        Value supplied by the test fixture.
    """
    applied: list[str] = []
    inbox = CommandInbox()
    for verb in ("play", "pause", "stop"):
        inbox.register(verb, lambda command, verb=verb: applied.append(verb) or verb, exclusive=True)
    inbox.register("step", lambda command: applied.append(f"step{command.args.get('count', 1)}"))
    inbox.register("fail", lambda command: 1 / 0)
    return inbox, applied


def test_verbs_are_reported_sorted() -> None:
    """Verify verbs are reported sorted."""
    inbox, _ = make_inbox()
    assert inbox.verbs == ("fail", "pause", "play", "step", "stop")


def test_unknown_verbs_are_refused_at_submit() -> None:
    """Verify unknown verbs are refused at submit."""
    inbox, _ = make_inbox()
    with pytest.raises(KeyError):
        inbox.submit(Command("jump"))


def test_submission_wakes_the_host() -> None:
    """Verify submission wakes the host."""
    woken: list[bool] = []
    inbox = CommandInbox(on_submit=lambda: woken.append(True))
    inbox.register("play", lambda command: None)
    inbox.submit(Command("play"))
    assert woken == [True]


def test_commands_apply_in_order_and_complete() -> None:
    """Verify commands apply in order and complete."""
    inbox, applied = make_inbox()
    commands = [inbox.submit(Command("step", {"count": index})) for index in range(3)]
    assert inbox.pending() == 3
    inbox.drain(0)
    assert applied == ["step0", "step1", "step2"]
    assert all(command.completed.is_set() and command.error is None for command in commands)
    assert inbox.stats() == {"pending": 0, "applied": 3, "superseded": 0, "rejected": 0, "last_rejected": None}


def test_two_run_state_transitions_never_share_a_drain() -> None:
    """Verify two run state transitions never share a drain."""
    inbox, applied = make_inbox()
    for verb in ("stop", "play", "step", "pause"):
        inbox.submit(Command(verb))
    inbox.drain(0)
    # Everything behind the held-back transition waits with it, so the order is kept.
    assert applied == ["stop"]
    inbox.drain(0)
    assert applied == ["stop", "play", "step1"]
    inbox.drain(0)
    assert applied == ["stop", "play", "step1", "pause"]


def test_coalescing_replaces_only_the_tail() -> None:
    """Verify coalescing replaces only the tail."""
    inbox, applied = make_inbox()
    first = inbox.submit(Command("step", {"count": 1}, coalesce_key="drag"))
    second = inbox.submit(Command("step", {"count": 2}, coalesce_key="drag"))
    inbox.submit(Command("play"))
    third = inbox.submit(Command("step", {"count": 3}, coalesce_key="drag"))
    assert first.completed.is_set() and first.error == "superseded by a newer command"
    inbox.drain(0)
    assert applied == ["step2", "play", "step3"]
    assert second.error is None and third.error is None
    assert inbox.stats()["superseded"] == 1


def test_future_targets_wait_and_late_ones_follow_their_policy() -> None:
    """Verify future targets wait and late ones follow their policy."""
    inbox, applied = make_inbox()
    future = inbox.submit(Command("step", {"count": 9}, TimeTarget.at(100)))
    late = inbox.submit(Command("step", {"count": 8}, TimeTarget.at(10)))
    clamped = inbox.submit(Command("step", {"count": 7}, TimeTarget.at(10, LatePolicy.CLAMP_TO_EARLIEST)))
    inbox.drain(50)
    assert applied == ["step7"]
    assert late.error == "target 10 is behind 50" and clamped.error is None
    assert not future.completed.is_set()
    inbox.drain(100)
    assert applied == ["step7", "step9"]


def test_handler_failures_are_recorded_not_raised() -> None:
    """Verify handler failures are recorded not raised."""
    inbox, applied = make_inbox()
    failed = inbox.submit(Command("fail"))
    inbox.submit(Command("step"))
    completed = inbox.drain(0)
    assert failed.error.startswith("ZeroDivisionError")
    assert applied == ["step1"] and len(completed) == 2
    assert inbox.stats()["rejected"] == 1
    assert inbox.stats()["last_rejected"] == {"verb": "fail", "error": failed.error}


def test_handler_results_are_returned() -> None:
    """Verify handler results are returned."""
    inbox, _ = make_inbox()
    command = inbox.submit(Command("play"))
    inbox.drain(0)
    assert command.result == "play"


def test_a_target_a_step_jumped_past_applies_rather_than_being_late() -> None:
    """Verify a target a step jumped past applies rather than being late."""
    inbox, applied = make_inbox()
    inbox.drain(0, None)
    scheduled = inbox.submit(Command("step", {"count": 5}, TimeTarget.at(25)))
    inbox.drain(16, 0)
    assert not scheduled.completed.is_set()
    # The next step lands at 33: the target lies between the drains, so it applies now.
    inbox.drain(33, 16)
    assert scheduled.error is None and applied == ["step5"]


def test_only_targets_before_the_previous_drain_are_late() -> None:
    """Verify only targets before the previous drain are late."""
    inbox, applied = make_inbox()
    missed = inbox.submit(Command("step", {"count": 1}, TimeTarget.at(10)))
    reached = inbox.submit(Command("step", {"count": 2}, TimeTarget.at(20)))
    inbox.drain(33, 16)
    assert missed.error == "target 10 is behind 16" and reached.error is None
    assert applied == ["step2"]
    assert inbox.stats()["last_rejected"]["verb"] == "step"


def test_a_due_command_held_behind_a_transition_is_never_late() -> None:
    """Verify a due command held behind a transition is never late."""
    inbox, applied = make_inbox()
    inbox.submit(Command("play"))
    paused = inbox.submit(Command("pause", time_target=TimeTarget.at(10)))
    inbox.drain(16, 0)
    assert applied == ["play"] and not paused.completed.is_set()
    inbox.drain(100, 16)
    assert paused.error is None and applied == ["play", "pause"]
