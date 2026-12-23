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

"""Convert between Python OVStage objects and the stage pointers that C++ consumes."""

from __future__ import annotations

import ctypes
import functools
import importlib.metadata
import threading
import weakref

# OVStage has no public constructor that wraps a stage it did not create, so borrow_stage() fills in the
# instance attributes that Stage.__init__ sets in these releases. Replace it once OVStage provides one.
_BORROWABLE_OVSTAGE_RELEASES = ((0, 3), (0, 4))


class _ViewRecords(dict):
    """Path-list ownership shared by the attached views of a stage that no Python Stage owns."""

    attached = 0


# Python Stages that own a stage pointer handed out by get_stage_pointer(). A view follows its owner's lifetime and
# shares its path-list ownership, so it must find the owner from the pointer alone.
_owners: weakref.WeakValueDictionary[int, object] = weakref.WeakValueDictionary()
# Path-list ownership for the views of each stage that native code owns.
_view_records: weakref.WeakValueDictionary[int, _ViewRecords] = weakref.WeakValueDictionary()
# Guards both registries and the attached counts. Reentrant because collecting a view inside the critical section
# detaches it on the same thread.
_lock = threading.RLock()


def _pointer_of(stage: object) -> int | None:
    """Get the native address a Stage currently wraps, or None once it is destroyed."""
    return ctypes.cast(stage._inst, ctypes.c_void_p).value


def _live_owner(pointer: int) -> object | None:
    """Get the Python Stage that still owns ``pointer``, if any."""
    owner = _owners.get(pointer)
    return owner if owner is not None and _pointer_of(owner) == pointer else None


def get_stage_pointer(stage: object) -> int:
    """Get the ``ovstage_instance_t`` pointer of a Python OVStage for APIs that consume one.

    The caller keeps ``stage`` alive while native code uses the pointer. The first call also registers ``stage``
    as the owner that later :func:`borrow_stage` views of the pointer keep alive and share path-list ownership with.

    Args:
        stage: Python ``ovstage.Stage``.

    Returns:
        Stage pointer as an integer.

    Raises:
        TypeError: If ``stage`` is not an OVStage object.
        RuntimeError: If ``stage`` has been destroyed.
    """
    instance = getattr(stage, "_inst", None)
    if instance is None:
        raise TypeError("stage must be an OVStage object")
    pointer = ctypes.cast(instance, ctypes.c_void_p).value
    if pointer is None:
        raise RuntimeError("OVStage object has been destroyed")
    # Views follow only Stages that keep path-list ownership records, never other views.
    if hasattr(stage, "_path_list_refs") and not getattr(stage, "_borrowed_view", False):
        with _lock:
            if _live_owner(pointer) is None:
                try:
                    _owners[pointer] = stage
                except TypeError:
                    pass  # An object without weak-reference support cannot be followed by views.
    return int(pointer)


@functools.cache
def _borrowed_stage_type() -> type:
    """Define the non-owning Stage view once the supported OVStage release is confirmed.

    Returns:
        A subclass of ``ovstage.Stage`` built around an existing native instance.

    Raises:
        RuntimeError: If the installed OVStage release has not been checked against the view.
    """
    try:
        version = importlib.metadata.version("ovstage")
    except importlib.metadata.PackageNotFoundError as error:
        raise RuntimeError("borrow_stage() requires the ovstage package metadata") from error
    if tuple(version.split(".")[:2]) not in {(str(major), str(minor)) for major, minor in _BORROWABLE_OVSTAGE_RELEASES}:
        raise RuntimeError(
            f"borrow_stage() does not support ovstage {version}; supported releases: "
            + ", ".join(f"{major}.{minor}" for major, minor in _BORROWABLE_OVSTAGE_RELEASES)
        )

    import ovstage  # noqa: PLC0415
    from ovstage._src import bindings  # noqa: PLC0415

    class BorrowedStage(ovstage.Stage):
        """Stage view over a native instance that another owner destroys."""

        _borrowed_view = True

        def __init__(self, native: int, owner: object | None, records: dict) -> None:  # noqa: D107
            # Stage.__init__ would create a new instance, so set the attributes it sets.
            self._lib = bindings.load()
            self._api = bindings.instance_api(self._lib, self._invalid_instance_error)
            self._view_inst = ctypes.cast(native, bindings.ovstage_instance_p)
            # The Python Stage that owns the native stage, kept alive and consulted for destruction.
            self._owner = owner
            self._holds_process_ref = False
            self._name_bytes = None
            # Stage.config reports the implementation name, which only the Python owner knows.
            self._implementation = getattr(owner, "_implementation", None)
            # Path-list ownership is per native stage, so every wrapper of it must share one record.
            self._path_list_refs = records
            if isinstance(records, _ViewRecords):
                with _lock:
                    records.attached += 1

        @property
        def _inst(self) -> object:
            """Native instance, or null once this view or its owner is destroyed."""
            if self._owner is not None and not self._owner._inst:
                return bindings.ovstage_instance_p()
            return self._view_inst

        def destroy(self) -> None:
            """Detach this view; the owner still destroys the native stage."""
            with _lock:
                if self._view_inst and isinstance(self._path_list_refs, _ViewRecords):
                    self._path_list_refs.attached -= 1
                self._view_inst = bindings.ovstage_instance_p()
                self._owner = None

    return BorrowedStage


def borrow_stage(pointer: int) -> object:
    """Wrap a native OVStage that another owner created in a Python Stage.

    The returned Stage reads and writes the native stage but never destroys it: ``destroy()``, leaving a
    ``with`` block, and garbage collection only detach the view.

    When a live Python Stage owns ``pointer`` (one passed to :func:`get_stage_pointer`), the view keeps that
    Stage alive, shares its path-list ownership, and reports itself destroyed once that Stage is destroyed.
    Otherwise the attached views of the stage share path-list ownership, and the native owner, such as a host
    lending the stage to a participant, must keep the stage alive until it has detached them. Views borrowed
    before :func:`get_stage_pointer` registers the owner neither follow it nor share its path-list ownership. Release
    path lists created through a view before detaching it; a detached view cannot release them. The
    ``config.implementation`` of a view reports the implementation name of its Python owner, and ``None`` when no
    Python Stage registered through :func:`get_stage_pointer` owns ``pointer``.

    Args:
        pointer: Stage pointer as an integer, such as one from :func:`get_stage_pointer`.

    Returns:
        An ``ovstage.Stage`` view of the native stage.

    Raises:
        ValueError: If ``pointer`` is null.
        RuntimeError: If the installed OVStage release is not supported.
    """
    if not pointer:
        raise ValueError("borrow_stage() requires a non-null stage pointer")
    pointer = int(pointer)
    view_type = _borrowed_stage_type()
    with _lock:
        owner = _live_owner(pointer)
        if owner is not None:
            records = owner._path_list_refs
        else:
            records = _view_records.get(pointer)
            # Records of views that all detached may belong to a destroyed stage whose address was reused.
            if records is None or not records.attached:
                records = _view_records[pointer] = _ViewRecords()
        return view_type(pointer, owner, records)
