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

"""Validate conversions between Python OVStage objects and native stage addresses."""

from __future__ import annotations

import ctypes
import gc
import inspect
import weakref
from pathlib import Path

import pytest
from isaacsim.usd.ovstage import borrow_stage, get_stage_pointer
from isaacsim.usd.ovstage.impl import stage_pointers

_SCENE = """#usda 1.0

def Xform "Body"
{
}
"""


def test_get_stage_pointer_returns_the_stage_pointer() -> None:
    """A live stage reports a stable non-null address; a destroyed one is rejected."""
    import ovstage

    stage = ovstage.Stage("native-handle")
    handle = get_stage_pointer(stage)
    assert handle
    assert get_stage_pointer(stage) == handle
    stage.destroy()
    with pytest.raises(RuntimeError, match="destroyed"):
        get_stage_pointer(stage)


def test_get_stage_pointer_rejects_non_stages() -> None:
    """Only OVStage objects have a stage pointer."""
    with pytest.raises(TypeError, match="OVStage object"):
        get_stage_pointer(object())


def test_borrowed_stage_uses_the_owners_stage_and_never_destroys_it() -> None:
    """A borrowed view shares the owner's stage, matches its instance state, and only detaches itself."""
    import ovstage

    with ovstage.Stage("borrowed-stage-owner") as owner:
        ovstage.population.open_usd_from_string(owner, _SCENE, ordinal=1)
        owner.advance_write_floor(1).wait()
        handle = get_stage_pointer(owner)

        with borrow_stage(handle) as view:
            # Every instance attribute Stage.__init__ sets must exist on the view; _inst follows the owner, and only
            # Stage.__init__ reads _implementation_bytes.
            assert set(vars(owner)) - {"_inst", "_implementation_bytes"} <= set(vars(view))
            package = Path(ovstage.__file__).parent
            readers = [path for path in package.rglob("*.py") if "_implementation_bytes" in path.read_text("utf-8")]
            assert readers == [Path(inspect.getsourcefile(ovstage.Stage))]
            assert readers[0].read_text("utf-8").count("_implementation_bytes") == inspect.getsource(
                ovstage.Stage.__init__
            ).count("_implementation_bytes")
            assert view._inst
            assert get_stage_pointer(view) == handle
            view.advance_write_floor(2).wait()
        with pytest.raises(RuntimeError, match="destroyed"):
            get_stage_pointer(view)
        del view
        gc.collect()

        with ovstage.PathDictionary(owner) as paths:
            with paths.create_path_list_from_strings(["/Body"]) as prims:
                with owner.query_from_path_list(prims) as query:
                    assert query.result().total_prim_count == 1
        owner.advance_write_floor(3).wait()


def test_borrowed_stage_shares_path_list_ownership_with_its_owner() -> None:
    """Releasing a path list through a view updates the ownership record the owner's list relies on."""
    import ovstage

    with ovstage.Stage("borrowed-stage-path-lists") as owner:
        ovstage.population.open_usd_from_string(owner, _SCENE, ordinal=1)
        owner.advance_write_floor(1).wait()
        with ovstage.PathDictionary(owner) as owner_paths, borrow_stage(get_stage_pointer(owner)) as view:
            view_paths = ovstage.PathDictionary(view)
            prims = owner_paths.create_path_list_from_strings(["/Body"])
            handle = ovstage.PrimPathList(prims.raw_id)
            owner_paths.add_path_list_reference(handle)
            view_paths.destroy_path_list(prims)
            assert prims.released
            # Releasing the create reference again would drop the added one instead.
            with pytest.raises(ovstage.OvxError, match="already been released"):
                prims.release()
            assert owner_paths.path_list_count(handle) == 1
            owner_paths.destroy_path_list(handle)
            view_paths.destroy()


def test_borrowed_stage_keeps_its_python_owner_alive_and_follows_its_destruction() -> None:
    """A view of a Python-owned stage pins the owner and reports destruction once the owner is destroyed."""
    import ovstage

    owner = ovstage.Stage("borrowed-stage-lifetime")
    handle = get_stage_pointer(owner)
    view = borrow_stage(handle)
    owner_ref = weakref.ref(owner)
    del owner
    gc.collect()
    assert owner_ref() is not None
    assert get_stage_pointer(view) == handle
    # A second view of the same stage aliases the same owner.
    second = borrow_stage(handle)
    assert second._path_list_refs is view._path_list_refs

    owner_ref().destroy()
    for alias in (view, second):
        with pytest.raises(RuntimeError, match="destroyed"):
            get_stage_pointer(alias)
    view.destroy()
    second.destroy()


def test_borrowed_stage_reports_the_implementation_of_its_python_owner() -> None:
    """A view's configuration names the implementation its Python owner was created with."""
    import ovstage

    config = ovstage.StageConfig(implementation="history_latest")
    with ovstage.Stage("borrowed-stage-implementation", config) as owner:
        assert owner.config.implementation == "history_latest"
        with borrow_stage(get_stage_pointer(owner)) as view:
            assert view.config.implementation == owner.config.implementation


def test_borrowed_stage_without_a_python_owner_reports_no_implementation() -> None:
    """Only a Python owner knows the implementation name, so a view of a natively owned stage reports None."""
    import ovstage

    config = ovstage.StageConfig(implementation="history_latest")
    with ovstage.Stage("borrowed-stage-native-implementation", config) as native:
        with borrow_stage(_natively_owned_pointer(native)) as view:
            assert view.config.implementation is None


def _natively_owned_pointer(stage: object) -> int:
    """Read a stage pointer without registering a Python owner, as native code hands one over."""
    return ctypes.cast(stage._inst, ctypes.c_void_p).value


def test_views_of_a_natively_owned_stage_detach_independently_and_share_path_lists() -> None:
    """Detaching one view of a stage no Python Stage owns leaves the other views attached and sharing records."""
    import ovstage

    with ovstage.Stage("borrowed-stage-native-owner") as native:
        handle = _natively_owned_pointer(native)
        ovstage.population.open_usd_from_string(native, _SCENE, ordinal=1)
        native.advance_write_floor(1).wait()
        first, second = borrow_stage(handle), borrow_stage(handle)
        assert first._path_list_refs is second._path_list_refs
        with ovstage.PathDictionary(first) as first_paths, ovstage.PathDictionary(second) as second_paths:
            prims = first_paths.create_path_list_from_strings(["/Body"])
            second_paths.destroy_path_list(prims)
            with pytest.raises(ovstage.OvxError, match="already been released"):
                prims.release()
        first.destroy()
        assert get_stage_pointer(second) == handle
        third = borrow_stage(handle)
        assert third._path_list_refs is second._path_list_refs
        second.destroy()
        third.destroy()
        # Once every view detached, a new view does not inherit records of a stage that may no longer exist.
        fourth = borrow_stage(handle)
        assert fourth._path_list_refs is not third._path_list_refs
        # Destroying twice, or collecting a view without destroying it, detaches it exactly once.
        fourth.destroy()
        fourth.destroy()
        records = fourth._path_list_refs
        assert records.attached == 0
        fifth, sixth = borrow_stage(handle), borrow_stage(handle)
        assert sixth._path_list_refs is fifth._path_list_refs
        del fifth
        gc.collect()
        assert sixth._path_list_refs.attached == 1
        sixth.destroy()


def test_get_stage_pointer_does_not_register_objects_without_path_list_records() -> None:
    """A stage-like object without ownership records leaves borrowing on the native-owner path."""
    import ovstage

    class _Wrapper:
        pass

    with ovstage.Stage("borrowed-stage-wrapper") as stage:
        wrapper = _Wrapper()
        wrapper._inst = stage._inst
        with borrow_stage(get_stage_pointer(wrapper)) as view:
            assert view._owner is None


def test_get_stage_pointer_accepts_objects_without_weak_references() -> None:
    """A stage-like object that cannot be followed by views still reports its pointer."""
    import ovstage

    class _Slotted:
        __slots__ = ("_inst",)

    with ovstage.Stage("borrowed-stage-slotted") as stage:
        slotted = _Slotted()
        slotted._inst = stage._inst
        assert get_stage_pointer(slotted) == _natively_owned_pointer(stage)


def test_borrow_stage_rejects_null_handles() -> None:
    """A null handle has no stage to borrow."""
    with pytest.raises(ValueError, match="non-null"):
        borrow_stage(0)


def test_borrow_stage_rejects_unsupported_ovstage_releases(monkeypatch: pytest.MonkeyPatch) -> None:
    """An OVStage release the view was not checked against fails with a clear error."""
    monkeypatch.setattr(stage_pointers.importlib.metadata, "version", lambda name: "9.1.0")
    stage_pointers._borrowed_stage_type.cache_clear()
    try:
        with pytest.raises(RuntimeError, match=r"does not support ovstage 9\.1\.0; supported releases: 0\.3"):
            borrow_stage(1)
    finally:
        stage_pointers._borrowed_stage_type.cache_clear()
