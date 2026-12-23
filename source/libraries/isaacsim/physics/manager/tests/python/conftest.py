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

"""Provide fixtures for physics-manager tests."""

import pathlib
import sys
from collections.abc import Iterator

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).parent))


@pytest.fixture
def physx_backend() -> None:
    """Register OvPhysX for tests that exercise it."""
    from _physics_setup import load_physx_backend

    load_physx_backend()


@pytest.fixture
def initialized_physics_stage() -> Iterator[None]:
    """Attach a populated stage before tests that step real backends.

    Yields:
        Control to the test while the stage remains alive.

    """
    import isaacsim.physics.manager as physics_manager
    from common.usd_fixtures import freefall_stage, populate_ovstage

    stage = freefall_stage()
    try:
        populate_ovstage(stage)
        assert physics_manager.initialize(stage.ovstage_handle, str(stage.stage_id), owner=stage.ovstage)
        yield
    finally:
        physics_manager.close()
        stage.release()


@pytest.fixture
def unraisable(monkeypatch: pytest.MonkeyPatch) -> list:
    """Capture exceptions reported through ``sys.unraisablehook``.

    Replacing the hook also keeps the reports away from pytest's own unraisable plugin,
    which would otherwise turn each one into a ``PytestUnraisableExceptionWarning``.

    Args:
        monkeypatch: Fixture that restores the original hook.

    Returns:
        Reports captured during the test.

    """
    captured: list = []
    monkeypatch.setattr(sys, "unraisablehook", captured.append)
    return captured
