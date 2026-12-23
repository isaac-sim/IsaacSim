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

"""Validate Newton initialization from a caller-owned stage pointer.

The initialization contract accepts a null ovstage as an empty scene, borrows a
non-null stage pointer as the physics source, and rejects non-numeric USD
identifiers without raising.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager

import pytest

try:
    from isaacsim.physics_engines.newton.impl.simulation_functions import NewtonSimulationFunctions
    from isaacsim.physics_engines.runtime import setup
    from isaacsim.usd.ovstage import get_stage_pointer

    _NEWTON_AVAILABLE = True
except Exception:  # noqa: BLE001 -- newton stack (warp) may be absent in some envs
    _NEWTON_AVAILABLE = False


class _MockStage:
    """Record the arguments passed to a stand-in Newton stage."""

    def __init__(self) -> None:
        self.init_calls: list[tuple[object | None, int]] = []
        self._ovstage: object | None = None
        self.participant_owned = False
        self.build_succeeds = True

    def initialize(self, ovstage_obj: object | None, stage_id: int = 0) -> bool:
        self.init_calls.append((ovstage_obj, stage_id))
        self._ovstage = ovstage_obj
        return self.build_succeeds

    @property
    def ovstage(self) -> object | None:
        return self._ovstage

    def has_attached_stage(self) -> bool:
        return self._ovstage is not None

    @contextmanager
    def direct_access(self) -> Iterator[bool]:
        yield not self.participant_owned

    def close(self) -> None:
        self._ovstage = None


@pytest.mark.skipif(
    not _NEWTON_AVAILABLE,
    reason="isaacsim.physics_engines.newton.impl not importable",
)
class TestNewtonInitializeContract:
    """Validate ovstage-handle handling for Newton initialize."""

    def setup_method(self) -> None:
        """Create a fresh recording stage and simulation-function adapter."""
        self.stage = _MockStage()
        self.fns = NewtonSimulationFunctions(self.stage)

    def test_non_numeric_id_fails_soft(self) -> None:
        """Verify that a non-numeric identifier fails without reaching the stage."""
        assert not (self.fns.initialize(0, "/World/some/path"))
        assert self.stage.init_calls == []

    def test_empty_ovstage_is_empty_scene(self) -> None:
        """Verify that a null ovstage initializes an empty scene."""
        assert self.fns.initialize(0, "")
        assert self.stage.init_calls == [(None, 0)]
        assert not self.fns.has_attached_stage()

    def test_ovstage_reaches_stage_as_borrowed_view(self) -> None:
        """Verify that a caller's ovstage reaches the stage as a view that leaves the caller's stage alive."""
        setup()
        import ovstage

        ov = ovstage.Stage("newton-init-contract")
        try:
            handle = get_stage_pointer(ov)
            assert self.fns.initialize(handle, "123")
            [(view, stage_id)] = self.stage.init_calls
            assert stage_id == 123
            assert view is not ov
            assert get_stage_pointer(view) == handle
            assert self.fns.has_attached_stage()
            assert self.fns.close()
            # Closing detaches the view, while the caller's stage stays alive.
            with pytest.raises(RuntimeError, match="destroyed"):
                get_stage_pointer(view)
            assert get_stage_pointer(ov) == handle
        finally:
            ov.destroy()

    def test_reinitialize_detaches_the_previous_view(self) -> None:
        """Verify that attaching again detaches the view Newton no longer uses."""
        setup()
        import ovstage

        ov = ovstage.Stage("newton-init-reattach")
        try:
            handle = get_stage_pointer(ov)
            assert self.fns.initialize(handle, "1")
            assert self.fns.initialize(handle, "2")
            (first, _), (second, _) = self.stage.init_calls
            with pytest.raises(RuntimeError, match="destroyed"):
                get_stage_pointer(first)
            assert get_stage_pointer(second) == handle
            assert self.fns.close()
        finally:
            ov.destroy()

    def test_failed_build_keeps_the_view_until_close(self) -> None:
        """Verify that a view Newton keeps for a retry stays attached until close."""
        setup()
        import ovstage

        ov = ovstage.Stage("newton-init-failed-build")
        try:
            handle = get_stage_pointer(ov)
            self.stage.build_succeeds = False
            assert not self.fns.initialize(handle, "0")
            [(view, _)] = self.stage.init_calls
            assert get_stage_pointer(view) == handle
            assert self.fns.close()
            with pytest.raises(RuntimeError, match="destroyed"):
                get_stage_pointer(view)
        finally:
            ov.destroy()

    def test_failed_model_build_retains_ovstage_for_has_attached_stage(self) -> None:
        """Verify a failed build keeps the borrowed ovstage and reports attachment.

        The manager uses ``has_attached_stage`` (not ``get_attached_stage``) to
        classify ``eFailedDirty`` and pin the caller-owned owner after initialize
        returns false. Dropping that signal would let the caller free a stage
        Newton still holds for ``start_simulation`` retry.
        """
        from isaacsim.physics_engines.newton.impl.newton_stage import NewtonStage

        newton = NewtonStage()
        borrowed = object()

        def _fail_build(*_args: object, **_kwargs: object) -> None:
            raise RuntimeError("forced model-build failure")

        newton._import_engine = lambda: (None, None, None)  # type: ignore[method-assign]
        newton._build_newton_model_from_ovstage = _fail_build  # type: ignore[method-assign]

        assert not newton.initialize(borrowed, stage_id=0)
        assert newton.has_attached_stage()
        assert newton._ovstage is borrowed
        assert not newton.initialized

        newton.close()
        assert not newton.has_attached_stage()
