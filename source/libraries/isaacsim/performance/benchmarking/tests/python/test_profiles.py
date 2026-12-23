# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for Kit-independent process and GPU metric providers."""

from __future__ import annotations

from unittest import mock

import pytest
from isaacsim.performance.benchmarking.impl import profiles

_MIB = 1024 * 1024


def test_gpu_metrics_use_devices_running_the_current_process() -> None:
    """Exclude unrelated visible devices when the process device is known."""
    before = profiles._GpuSnapshot(
        devices=(
            profiles._GpuDeviceSnapshot(0.2, 1000.0, 100.0, True),
            profiles._GpuDeviceSnapshot(0.9, 8000.0, 0.0, False),
        )
    )
    after = profiles._GpuSnapshot(
        devices=(
            profiles._GpuDeviceSnapshot(0.6, 1100.0, 150.0, True),
            profiles._GpuDeviceSnapshot(1.0, 9000.0, 0.0, False),
        )
    )

    assert profiles.gpu_metrics(before, after) == {
        "device_gpu_utilization": 0.6,
        "device_vram_used_mib": 1100.0,
        "process_vram_used_mib": 150.0,
    }


def test_gpu_metrics_omit_incomplete_process_vram() -> None:
    """Do not report a partial total when one selected device lacks process data."""
    before = profiles._GpuSnapshot(
        devices=(
            profiles._GpuDeviceSnapshot(0.2, 1000.0, 100.0, True),
            profiles._GpuDeviceSnapshot(0.3, 2000.0, None, True),
        )
    )
    after = profiles._GpuSnapshot(
        devices=(
            profiles._GpuDeviceSnapshot(0.4, 1100.0, 150.0, True),
            profiles._GpuDeviceSnapshot(0.5, 2100.0, None, True),
        )
    )

    metrics = profiles.gpu_metrics(before, after)

    assert metrics["device_gpu_utilization"] == 0.5
    assert metrics["device_vram_used_mib"] == 3200.0
    assert "process_vram_used_mib" not in metrics


@pytest.mark.parametrize("known_first", [False, True])
def test_gpu_metrics_require_both_process_memory_boundaries(known_first: bool) -> None:
    """Do not turn an unavailable active allocation into the other boundary's zero.

    Args:
        known_first: Whether the known memory observation precedes the unavailable one.

    """
    inactive = profiles._GpuSnapshot(devices=(profiles._GpuDeviceSnapshot(0.2, 1000.0, 0.0, False),))
    unavailable = profiles._GpuSnapshot(devices=(profiles._GpuDeviceSnapshot(0.4, 1100.0, None, True),))
    before, after = (inactive, unavailable) if known_first else (unavailable, inactive)

    metrics = profiles.gpu_metrics(before, after)

    assert metrics["device_gpu_utilization"] == 0.4
    assert "process_vram_used_mib" not in metrics


def test_process_metrics_omit_unavailable_resident_memory() -> None:
    """Do not turn unsupported resident-memory collection into a zero sample."""
    before = profiles._ProcessSnapshot(rss_mib=None)
    after = profiles._ProcessSnapshot(rss_mib=None)

    metrics = profiles.process_metrics(before, after, elapsed_seconds=1.0, cpu_seconds=0.5)

    assert metrics["process_cpu_time_s"] == 0.5
    assert "process_rss_mib" not in metrics


def test_gpu_metrics_do_not_attribute_unrelated_devices_to_an_inactive_process() -> None:
    """Report known zero process VRAM without adopting another workload's device KPIs."""
    snapshot = profiles._GpuSnapshot((profiles._GpuDeviceSnapshot(0.9, 8000.0, 0.0, False),))

    assert profiles.gpu_metrics(snapshot, snapshot) == {"process_vram_used_mib": 0.0}


@pytest.mark.parametrize("other_active", [False, True])
def test_gpu_metrics_reject_unknown_device_attribution(other_active: bool) -> None:
    """Do not report a complete workload aggregate while any device's PID observation is unknown.

    Args:
        other_active: Whether another device has confirmed process activity.

    """
    before = profiles._GpuSnapshot(
        (
            profiles._GpuDeviceSnapshot(0.1, 100.0, 1.0 if other_active else 0.0, other_active),
            profiles._GpuDeviceSnapshot(0.9, 8000.0, None, None),
        )
    )
    after = profiles._GpuSnapshot(
        (
            profiles._GpuDeviceSnapshot(0.2, 200.0, 2.0 if other_active else 0.0, other_active),
            profiles._GpuDeviceSnapshot(1.0, 9000.0, 0.0, False),
        )
    )

    with pytest.raises(RuntimeError, match="GPU process activity is unavailable"):
        profiles.gpu_metrics(before, after)


@pytest.mark.parametrize("unavailable_first", [False, True])
def test_gpu_metrics_omit_partial_device_memory(unavailable_first: bool) -> None:
    """Preserve utilization and process memory without a partial device VRAM total.

    Args:
        unavailable_first: Whether device memory is unavailable at the first boundary.

    """
    known = profiles._GpuSnapshot(
        (profiles._GpuDeviceSnapshot(0.3, 1000.0, 100.0, True), profiles._GpuDeviceSnapshot(0.5, 2000.0, 200.0, True))
    )
    partial = profiles._GpuSnapshot(
        (profiles._GpuDeviceSnapshot(0.4, None, 150.0, True), profiles._GpuDeviceSnapshot(0.6, 2100.0, 250.0, True))
    )
    before, after = (partial, known) if unavailable_first else (known, partial)

    assert profiles.gpu_metrics(before, after) == {"device_gpu_utilization": 0.6, "process_vram_used_mib": 400.0}


@pytest.mark.parametrize(
    ("integrated", "failure", "expected"),
    [
        (False, "", "dedicated"),
        (True, "", "unified"),
        (True, "mapping", "unknown"),
        (True, "attribute", "unknown"),
    ],
)
def test_memory_architecture_uses_cuda_pci_mapping(
    monkeypatch: pytest.MonkeyPatch, integrated: bool, failure: str, expected: str
) -> None:
    """Identify memory architecture by PCI identity and preserve failed probes as unknown.

    Args:
        monkeypatch: Temporary CUDA driver query override.
        integrated: CUDA integrated-device attribute value.
        failure: Driver query that fails, or an empty string for success.
        expected: Expected architecture label.

    """

    def find_device(bus_id: str) -> int | None:
        assert bus_id == "0000000F:01:00.0"
        return None if failure == "mapping" else 7

    def is_integrated_device(device: int) -> bool | None:
        assert device == 7
        return None if failure == "attribute" else integrated

    monkeypatch.setattr(profiles.cuda, "find_device", find_device)
    monkeypatch.setattr(profiles.cuda, "is_integrated_device", is_integrated_device)

    assert profiles._gpu_memory_architecture("0000000F:01:00.0") == expected
    assert profiles._gpu_memory_architecture(b"0000000F:01:00.0") == expected


def test_memory_architecture_without_pci_id_does_not_query_cuda(monkeypatch: pytest.MonkeyPatch) -> None:
    """Avoid driver initialization when no device identity is available.

    Args:
        monkeypatch: Temporary CUDA driver query override.

    """
    query = mock.Mock(side_effect=AssertionError("Unexpected CUDA query"))
    monkeypatch.setattr(profiles.cuda, "find_device", query)

    assert profiles._gpu_memory_architecture(None) == "unknown"
    assert profiles._gpu_memory_architecture("") == "unknown"


def test_memory_architecture_queries_the_real_driver() -> None:
    """Report a known architecture for a real device, or unknown without CUDA."""
    if not profiles.cuda.is_available() or profiles.cuda.get_device_count() == 0:
        assert profiles._gpu_memory_architecture("0000000F:01:00.0") == "unknown"
        return
    assert profiles._gpu_memory_architecture("not-a-bus-id") == "unknown"
