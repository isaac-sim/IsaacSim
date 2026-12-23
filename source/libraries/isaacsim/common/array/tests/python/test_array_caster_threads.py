# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check how the Array caster hands Python objects across threads: exports and releases.

Each scenario runs in its own interpreter, so a deadlock fails the test instead of hanging the suite, and interpreter
exit is part of what is checked. These tests have their own ctest entry with a timeout sized for all of them.
"""

from __future__ import annotations

import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest


def _exercise_pending_export() -> None:
    import warp as wp
    from _array_caster_test import PendingArray

    wp.init()
    pending = PendingArray()
    completed = threading.Event()

    def finish_producer() -> None:
        # The native method sets this flag immediately before its return value enters
        # ArrayCaster. No Python thread can observe it until the caster releases the GIL.
        while not pending.export_started:
            time.sleep(0.001)
        pending.complete()
        completed.set()

    producer = threading.Thread(target=finish_producer, daemon=True)
    producer.start()
    pixels = pending.export_array()
    producer.join(timeout=5)
    assert completed.is_set()
    assert pixels.numpy().tolist() == [42]


class _Owner:
    """Array-like Python owner whose finalizer records the thread and interpreter thread state that released it."""

    released_on: list[int] = []
    # One entry per thread state that ran finalizers. A thread without one gets a new thread state each time it takes
    # the GIL, and threading.local data belongs to a thread state, so this counts GIL acquisitions on such a thread.
    thread_states: list[object] = []
    print_on_release = False
    _local = threading.local()

    def __init__(self, array: object) -> None:
        self.array = array

    def __dlpack__(self, **kwargs: object) -> object:
        return self.array.__dlpack__(**kwargs)

    def __dlpack_device__(self) -> tuple[int, int]:
        return self.array.__dlpack_device__()

    def __del__(self) -> None:
        if _Owner.print_on_release:
            print("RELEASED", flush=True)
        _Owner.released_on.append(threading.get_ident())
        if not hasattr(_Owner._local, "mark"):
            _Owner._local.mark = object()
            _Owner.thread_states.append(_Owner._local.mark)


def _wait_until(condition: object, timeout: float = 30.0) -> bool:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            return False
        time.sleep(0.001)
    return True


def _cuda_owners(count: int, owner_type: type = _Owner) -> list[_Owner]:
    import warp as wp

    wp.init()
    return [owner_type(wp.zeros(16, dtype=wp.float32, device="cuda:0")) for _ in range(count)]


def _exercise_worker_release() -> None:
    from _array_caster_test import open_gate, release_behind_gate

    count = 16
    held = release_behind_gate(_cuda_owners(count))
    if held:
        # The reads wait for the gate, so the retirement worker owns every release.
        assert len(_Owner.released_on) == 0, _Owner.released_on
    open_gate()
    assert _wait_until(lambda: len(_Owner.released_on) == count), _Owner.released_on
    if not held:
        # Some imports were then dropped after their reads completed, on this thread.
        print("The gate opened by itself before every import was dropped; not checking the worker or the batch")
        return
    main = threading.main_thread().ident
    worker = _Owner.released_on[0]
    assert worker != main, (main, _Owner.released_on)
    assert all(thread == worker for thread in _Owner.released_on), _Owner.released_on
    # The reads complete together, so the worker releases them in a batch, taking the GIL once per batch rather than
    # once per object.
    assert len(_Owner.thread_states) <= count // 4, len(_Owner.thread_states)


class _LockingOwner(_Owner):
    """Owner whose finalizer needs a lock that the main thread may hold."""

    lock = threading.Lock()

    def __del__(self) -> None:
        with _LockingOwner.lock:
            super().__del__()


def _exercise_finalizer_needs_main_thread_lock() -> None:
    from _array_caster_test import open_gate, release_behind_gate

    count = 4
    held = release_behind_gate(_cuda_owners(count, _LockingOwner))
    with _LockingOwner.lock:
        open_gate()
        # The worker's finalizers wait for the lock while this thread sleeps; none may run on this thread.
        time.sleep(0.5)
        if held:
            assert len(_Owner.released_on) == 0, _Owner.released_on
    assert _wait_until(lambda: len(_Owner.released_on) == count), _Owner.released_on


def _exercise_release_while_main_thread_joins() -> None:
    from _array_caster_test import open_gate, release_behind_gate

    count = 8
    outcome: list[bool] = []

    def drive_reads() -> None:
        release_behind_gate(_cuda_owners(count))
        open_gate()
        outcome.append(_wait_until(lambda: len(_Owner.released_on) == count))

    driver = threading.Thread(target=drive_reads)
    driver.start()
    # The main thread waits without running Python, so the releases must not depend on it.
    driver.join()
    assert outcome == [True], (outcome, _Owner.released_on)


def _exercise_worker_release_after_finalization() -> None:
    from _array_caster_test import open_gate_after_finalization, release_behind_gate

    held = release_behind_gate(_cuda_owners(8))
    open_gate_after_finalization()
    print(f"RELEASE_QUEUED held={held}", flush=True)
    # The retirement worker holds every release through interpreter exit; after finalization the binding reports
    # whether the gate was still closed and whether the worker then reached the releases.


def _exercise_release_in_late_atexit_handler() -> None:
    import atexit

    import numpy as np
    from _array_caster_test import NativeHolder

    held: list[object] = []

    def drop_at_exit() -> None:
        # Runs after the caster's own atexit handler (registered later, so run earlier), on the main thread.
        held.clear()

    # Registered before the first import registers the caster's handler.
    atexit.register(drop_at_exit)
    owner = _Owner(np.arange(4, dtype=np.float32))
    holder = NativeHolder(owner)
    del owner
    held.append(holder)
    _Owner.print_on_release = True
    print("HELD", flush=True)


def _exercise_worker_release_during_exit() -> None:
    from _array_caster_test import release_every_delay

    # Reads finishing a few milliseconds apart, so the retirement worker releases throughout interpreter exit.
    release_every_delay(_cuda_owners(80), 5)
    print("RELEASE_QUEUED", flush=True)


def _exercise_native_release_during_exit() -> None:
    import numpy as np
    from _array_caster_test import release_on_native_thread_through_exit

    release_on_native_thread_through_exit([_Owner(np.arange(4, dtype=np.float32)) for _ in range(2000)], 20)
    print("RELEASE_QUEUED", flush=True)


_SCENARIOS = {
    "--exercise-pending-export": _exercise_pending_export,
    "--worker-release": _exercise_worker_release,
    "--finalizer-needs-main-thread-lock": _exercise_finalizer_needs_main_thread_lock,
    "--release-while-main-thread-joins": _exercise_release_while_main_thread_joins,
    "--worker-release-after-finalization": _exercise_worker_release_after_finalization,
    "--worker-release-during-exit": _exercise_worker_release_during_exit,
    "--native-release-during-exit": _exercise_native_release_during_exit,
    "--release-in-late-atexit-handler": _exercise_release_in_late_atexit_handler,
}


def _run_scenario(name: str) -> subprocess.CompletedProcess[str]:
    # A release that waits for the GIL in the wrong place deadlocks. Bound each child process so such a
    # regression fails rather than hanging the rest of the suite.
    return subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), name],
        capture_output=True,
        text=True,
        # Room for wp.init() on a slow runner; the ctest entry's timeout covers every scenario.
        timeout=120,
        check=False,
    )


def _cuda_available() -> bool:
    try:
        import warp as wp

        wp.init()
        return wp.is_cuda_available()
    except Exception:
        return False


def test_pending_array_export_releases_gil() -> None:
    """A Python producer must be able to fulfill readiness while the caster waits."""
    # A missing gil_scoped_release would deadlock inside C++; the child process is bounded.
    result = _run_scenario("--exercise-pending-export")
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(not _cuda_available(), reason="requires a CUDA device")
def test_retirement_worker_releases_python_objects_in_batches() -> None:
    """CUDA imports whose reads complete together are released by the retirement worker, a batch per GIL hold."""
    result = _run_scenario("--worker-release")
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(not _cuda_available(), reason="requires a CUDA device")
def test_finalizer_waits_for_a_lock_the_main_thread_holds() -> None:
    """A finalizer run by the retirement worker waits for a lock the main thread holds across a sleep."""
    result = _run_scenario("--finalizer-needs-main-thread-lock")
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(not _cuda_available(), reason="requires a CUDA device")
def test_releases_complete_while_the_main_thread_joins() -> None:
    """Releases complete while the main thread waits in join() and a Python thread drives the reads."""
    result = _run_scenario("--release-while-main-thread-joins")
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(not _cuda_available(), reason="requires a CUDA device")
def test_retirement_worker_leaves_python_alone_after_finalization() -> None:
    """Releases the retirement worker holds through interpreter exit are leaked after finalization, not crashed on."""
    result = _run_scenario("--worker-release-after-finalization")
    assert result.returncode == 0, result.stdout + result.stderr
    if "RELEASE_QUEUED held=True" not in result.stdout:
        pytest.skip("The gate opened by itself before every import was dropped")
    assert "GATE_HELD_THROUGH_FINALIZATION" in result.stdout, result.stdout + result.stderr
    assert "WORKER_REACHED_RELEASES" in result.stdout, result.stdout + result.stderr


@pytest.mark.skipif(not _cuda_available(), reason="requires a CUDA device")
def test_interpreter_exits_while_the_retirement_worker_releases_python_objects() -> None:
    """The retirement worker releasing Python-backed imports throughout interpreter exit neither hangs nor crashes."""
    for _ in range(2):
        result = _run_scenario("--worker-release-during-exit")
        assert result.returncode == 0, result.stdout + result.stderr
        assert "RELEASE_QUEUED" in result.stdout


def test_interpreter_exits_while_a_native_thread_releases_python_objects() -> None:
    """A native thread releasing Python-backed imports throughout interpreter exit neither hangs nor crashes."""
    for _ in range(3):
        result = _run_scenario("--native-release-during-exit")
        assert result.returncode == 0, result.stdout + result.stderr
        assert "RELEASE_QUEUED" in result.stdout


def test_a_python_thread_releases_in_a_late_atexit_handler() -> None:
    """An imported array dropped on the main thread in an atexit handler after the caster's is still released."""
    result = _run_scenario("--release-in-late-atexit-handler")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "HELD" in result.stdout
    assert "RELEASED" in result.stdout.split("HELD", 1)[1], result.stdout + result.stderr


if __name__ == "__main__":
    _SCENARIOS[sys.argv[1]]()
