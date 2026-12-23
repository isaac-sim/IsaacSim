# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify optional Python profiling without importing native package bindings."""

from __future__ import annotations

import builtins
import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
from isaacsim.common import profiling as profiling_module

_PROFILING_PATH = Path(profiling_module.__file__)


def _load_profiling() -> ModuleType:
    spec = importlib.util.spec_from_file_location("isaacsim_test_optional_profiling", _PROFILING_PATH)
    assert spec is not None and spec.loader is not None
    profiling = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(profiling)
    return profiling


@pytest.mark.parametrize("requested_modes", [("NVTX",), ("RECORD",), ("NVTX", "RECORD")])
def test_optional_collector_preserves_function_identity_when_absent(
    monkeypatch: pytest.MonkeyPatch, requested_modes: tuple[str, ...]
) -> None:
    monkeypatch.setitem(sys.modules, "ovperf_collector", None)
    ovpc = _load_profiling().ovpc

    def workload(value: int) -> int:
        return value + 1

    modes = 0
    for name in requested_modes:
        modes |= getattr(ovpc.InstrumentationMode, name)
    decorated = ovpc.profile(name="workload.run", category="isaacsim.asset.transformer", modes=modes)(workload)
    assert decorated is workload
    assert decorated(3) == 4


def test_optional_collector_preserves_installed_module(monkeypatch: pytest.MonkeyPatch) -> None:
    collector = ModuleType("ovperf_collector")
    collector.profile = Mock()
    collector.InstrumentationMode = SimpleNamespace(NVTX=4)
    monkeypatch.setitem(sys.modules, "ovperf_collector", collector)

    assert _load_profiling().ovpc is collector
    collector.profile.assert_not_called()


@pytest.mark.parametrize("failure", [ModuleNotFoundError(name="collector_dependency"), OSError("Native load failed")])
def test_optional_collector_keeps_installed_import_failures(
    monkeypatch: pytest.MonkeyPatch, failure: Exception
) -> None:
    original_import = builtins.__import__

    def import_with_failure(name: str, *args: object, **kwargs: object) -> object:
        if name == "ovperf_collector":
            raise failure
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", import_with_failure)
    with pytest.raises(type(failure)) as error:
        _load_profiling()
    assert error.value is failure


def test_optional_collector_keeps_installed_configuration_failures(monkeypatch: pytest.MonkeyPatch) -> None:
    failure = RuntimeError("Invalid collector configuration")
    collector = ModuleType("ovperf_collector")
    collector.profile = Mock(side_effect=failure)
    collector.InstrumentationMode = SimpleNamespace(NVTX=4)
    monkeypatch.setitem(sys.modules, "ovperf_collector", collector)
    ovpc = _load_profiling().ovpc

    with pytest.raises(RuntimeError) as error:
        ovpc.profile(name="workload.run", category="isaacsim.asset.transformer", modes=ovpc.InstrumentationMode.NVTX)
    assert error.value is failure
