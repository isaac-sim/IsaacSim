# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Scene command deduplication and bounded receipt retention."""

import contextlib
import threading
import time
from collections.abc import Callable
from concurrent.futures import CancelledError, Future, InvalidStateError
from enum import IntEnum

import numpy as np
import pytest
from isaacsim.viewports.visualizers import CommandLedger


def test_retry_observes_the_original_future_and_rejects_changed_payload() -> None:
    """Prevent a timed-out caller from submitting the same operation twice."""
    ledger = CommandLedger()
    future, first = ledger.reserve("edit", "generation:4,value:1")
    assert first
    assert ledger.status("edit")["state"] == "pending"
    assert ledger.reserve("edit", "generation:4,value:1") == (future, False)
    with pytest.raises(ValueError, match="different arguments"):
        ledger.reserve("edit", "generation:4,value:2")
    future.set_result(12)
    assert ledger.status("edit") == {"state": "applied", "result": 12}


def test_capacity_never_evicts_pending_commands() -> None:
    """Evict completed receipts while keeping uncertain operations queryable."""
    ledger = CommandLedger(1)
    future, _ = ledger.reserve("first", "value")
    with pytest.raises(ValueError, match="Too many"):
        ledger.reserve("second", "value")
    future.set_exception(ValueError("Rejected"))
    assert ledger.status("first")["state"] == "failed"
    ledger.reserve("second", "value")
    assert ledger.status("first")["state"] == "unknown"


def test_close_releases_completed_futures_and_preserves_receipt_status() -> None:
    """Release Python receipt references while preserving native status after close."""
    import gc
    import weakref

    ledger = CommandLedger()
    future, _ = ledger.reserve("command", "signature")
    with pytest.raises(RuntimeError, match="pending"):
        ledger.close()
    future.set_result({"done": True})
    reference = weakref.ref(future)
    del future
    ledger.close()
    gc.collect()
    assert reference() is None
    assert ledger.status("command")["state"] == "applied"
    with pytest.raises(RuntimeError, match="closed"):
        ledger.reserve("another", "signature")


UNRECORDABLE = object()
COMPLETIONS = {
    "result": (lambda future: future.set_result(3), {"state": "applied", "result": 3}),
    "exception": (
        lambda future: future.set_exception(ValueError("Rejected")),
        {"state": "failed", "error": "ValueError: Rejected"},
    ),
    "cancel": (lambda future: future.cancel(), {"state": "failed", "error": "CancelledError: "}),
}


@pytest.fixture
def held_callbacks(monkeypatch: pytest.MonkeyPatch) -> threading.Event:
    """Hold every Future's done callbacks until the returned event is set, as a slow callback thread would.

    Args:
        monkeypatch: Pytest monkeypatch fixture.

    Returns:
        Event that releases the held callbacks.
    """
    release = threading.Event()
    invoke_callbacks = Future._invoke_callbacks

    def invoke_callbacks_after_release(self: Future) -> None:
        release.wait(5)
        invoke_callbacks(self)

    monkeypatch.setattr(Future, "_invoke_callbacks", invoke_callbacks_after_release)
    return release


@pytest.mark.parametrize("completion", COMPLETIONS, ids=list(COMPLETIONS))
def test_a_waiter_never_reads_a_pending_receipt_after_the_future_completes(
    held_callbacks: threading.Event, completion: str
) -> None:
    """A caller woken by a completed command reads its outcome, though done callbacks have not run yet."""
    complete, expected = COMPLETIONS[completion]
    ledger = CommandLedger()
    future, _ = ledger.reserve("edit", "value")
    seen = []

    def wait() -> None:
        try:
            with contextlib.suppress(Exception, CancelledError):
                future.result(timeout=5)
            seen.append(ledger.status("edit"))
        except BaseException as error:
            seen.append(error)
        finally:
            held_callbacks.set()

    waiter = threading.Thread(target=wait)
    waiter.start()
    complete(future)
    waiter.join(5)
    assert not waiter.is_alive()
    assert seen == [expected]


def test_a_result_the_receipt_cannot_hold_fails_the_receipt_and_stays_on_the_future() -> None:
    """A result that is not JSON-compatible fails the receipt; the caller still receives the original value."""
    ledger = CommandLedger()
    future, _ = ledger.reserve("edit", "value")
    future.set_result(UNRECORDABLE)
    assert future.result() is UNRECORDABLE
    status = ledger.status("edit")
    assert status["state"] == "failed"
    assert status["error"].startswith("TypeError: ")


@pytest.mark.parametrize("first", COMPLETIONS, ids=list(COMPLETIONS))
def test_a_late_completion_never_replaces_the_recorded_outcome(held_callbacks: threading.Event, first: str) -> None:
    """The receipt follows the completion the future accepted, even while that completion's callbacks are running."""
    complete, expected = COMPLETIONS[first]
    ledger = CommandLedger()
    future, _ = ledger.reserve("edit", "value")
    completing = complete_while_callbacks_are_held(complete, future)
    for late in (lambda: future.set_result(1), lambda: future.set_exception(ValueError("Late"))):
        with pytest.raises(InvalidStateError):
            late()
    # cancel() reports True only for a future that was already cancelled.
    assert future.cancel() is (first == "cancel")
    assert ledger.status("edit") == expected
    held_callbacks.set()
    completing.join(5)
    assert not completing.is_alive()
    assert ledger.status("edit") == expected


@pytest.mark.parametrize("completion", COMPLETIONS, ids=list(COMPLETIONS))
def test_closing_records_outcomes_whose_callbacks_have_not_run(
    held_callbacks: threading.Event, completion: str
) -> None:
    """Close keeps each completed command's outcome, since status can no longer reach its future afterwards."""
    complete, expected = COMPLETIONS[completion]
    ledger = CommandLedger()
    future, _ = ledger.reserve("edit", "value")
    completing = complete_while_callbacks_are_held(complete, future)
    ledger.close()
    assert ledger.status("edit") == expected
    held_callbacks.set()
    completing.join(5)
    assert not completing.is_alive()
    assert ledger.status("edit") == expected


def complete_while_callbacks_are_held(complete: Callable[[Future], object], future: Future) -> threading.Thread:
    """Complete a future on another thread and return once it is done; its done callbacks stay held.

    Args:
        complete: Completion to apply to the future.
        future: Pending command future.

    Returns:
        Thread that is still running the held done callbacks.
    """
    completing = threading.Thread(target=complete, args=(future,))
    completing.start()
    deadline = time.monotonic() + 5
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert future.done()
    return completing


def test_identifier_length_is_measured_in_utf8_bytes() -> None:
    """Accept 128 bytes of multibyte characters and reject one more character."""
    ledger = CommandLedger()
    assert ledger.reserve("é" * 64, "value")[1]
    with pytest.raises(ValueError, match="1 to 128 bytes, got 130"):
        ledger.reserve("é" * 65, "value")
    with pytest.raises(ValueError, match="got 0"):
        ledger.reserve("", "value")


def test_eviction_releases_only_the_evicted_command_future() -> None:
    """Evict the oldest completed command; pending and newer commands keep their original futures."""
    ledger = CommandLedger(3)
    pending, _ = ledger.reserve("pending", "value")
    oldest, _ = ledger.reserve("oldest", "value")
    newer, _ = ledger.reserve("newer", "value")
    oldest.set_result(1)
    newer.set_result(2)
    following, _ = ledger.reserve("next", "value")
    assert ledger.status("oldest") == {"state": "unknown"}
    assert ledger.reserve("pending", "value") == (pending, False)
    assert ledger.reserve("newer", "value") == (newer, False)
    # A new reservation of the evicted identifier evicts "newer" and runs again with a new future.
    again, first = ledger.reserve("oldest", "value")
    assert first and again is not oldest
    assert ledger.status("newer") == {"state": "unknown"}
    for future in (pending, following, again):
        future.set_result(0)
    ledger.close()


def test_reading_a_recorded_outcome_again_keeps_it() -> None:
    """Status and close record a completed outcome once; later reads return the same outcome."""
    ledger = CommandLedger()
    future, _ = ledger.reserve("edit", "value")
    future.set_result({"moved": True})
    expected = {"state": "applied", "result": {"moved": True}}
    assert ledger.status("edit") == expected
    assert ledger.status("edit") == expected
    ledger.close()
    assert ledger.status("edit") == expected


@pytest.mark.parametrize("capacity", ["3", True, 1.5, None], ids=["str", "bool", "float", "none"])
def test_a_capacity_that_is_not_an_int_raises_type_error(capacity: object) -> None:
    """Reject a capacity of the wrong type, including a bool."""
    with pytest.raises(TypeError, match="capacity must be an integer"):
        CommandLedger(capacity)  # type: ignore[arg-type]


@pytest.mark.parametrize("capacity", [0, -1, 2**63])
def test_a_capacity_outside_its_range_raises_value_error(capacity: int) -> None:
    """Reject a capacity that cannot retain a command or exceeds a 64-bit signed integer, naming the value."""
    with pytest.raises(ValueError, match=rf"capacity must be in \[1, 9223372036854775807\], got {capacity}"):
        CommandLedger(capacity)


@pytest.mark.parametrize("capacity", [np.int64(2), IntEnum("Size", {"TWO": 2}).TWO], ids=["numpy", "int-enum"])
def test_a_capacity_of_any_integer_type_is_accepted(capacity: object) -> None:
    """Accept integer types other than int, and keep their value."""
    ledger = CommandLedger(capacity)  # type: ignore[arg-type]
    for command in ("first", "second", "third"):
        future, _ = ledger.reserve(command, "value")
        future.set_result(0)
    assert ledger.status("first") == {"state": "unknown"}
    assert ledger.status("third")["state"] == "applied"
