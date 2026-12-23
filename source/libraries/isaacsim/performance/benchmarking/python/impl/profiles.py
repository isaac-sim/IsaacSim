# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Reduce ovperf-collector observations into benchmark metrics."""

from __future__ import annotations

from dataclasses import dataclass

import isaacsim.common.cuda as cuda


def _gpu_memory_architecture(pci_bus_id: str | bytes | None) -> str:
    """Identify shared host memory without creating a CUDA context.

    Args:
        pci_bus_id: NVML PCI bus identifier, or ``None`` when unavailable.

    Returns:
        ``unified`` or ``dedicated`` from CUDA's integrated-device attribute, or
        ``unknown`` when the driver, device mapping, or attribute is unavailable.

    """
    if not pci_bus_id:
        return "unknown"
    try:
        bus_id = pci_bus_id.decode("ascii") if isinstance(pci_bus_id, bytes) else pci_bus_id
    except UnicodeError:
        return "unknown"
    device = cuda.find_device(bus_id)
    integrated = None if device is None else cuda.is_integrated_device(device)
    if integrated is None:
        return "unknown"
    return "unified" if integrated else "dedicated"


@dataclass(frozen=True)
class _ProcessSnapshot:
    """Process memory observed outside the workload timers."""

    rss_mib: float | None


def process_metrics(
    before: _ProcessSnapshot, after: _ProcessSnapshot, elapsed_seconds: float, *, cpu_seconds: float
) -> dict[str, float]:
    """Combine workload CPU time with before/after memory observations.

    Args:
        before: Process snapshot captured before the sample.
        after: Process snapshot captured after the sample.
        elapsed_seconds: Measured wall-clock duration.
        cpu_seconds: Process CPU time measured around the workload stopwatch.

    Returns:
        Available process metrics keyed by metric name.

    """
    cpu_seconds = max(0.0, cpu_seconds)
    metrics = {
        "process_cpu_time_s": cpu_seconds,
        "process_cpu_utilization": cpu_seconds / elapsed_seconds if elapsed_seconds > 0.0 else 0.0,
    }
    rss_values = [value for value in (before.rss_mib, after.rss_mib) if value is not None]
    if rss_values:
        metrics["process_rss_mib"] = max(rss_values)
    return metrics


@dataclass(frozen=True)
class _GpuDeviceSnapshot:
    """NVML counters for one device captured outside the measured timer."""

    #: Device-wide NVML utilization ratio.
    utilization: float
    #: Device-wide VRAM in mebibytes; `None` when inapplicable on a unified-memory device.
    vram_used_mib: float | None
    #: Current-process VRAM in mebibytes; `0.0` is a known zero and `None` means unavailable.
    process_vram_used_mib: float | None
    #: `True` when the PID is observed, `False` when confirmed absent, or `None` when unknown.
    process_active: bool | None


@dataclass(frozen=True)
class _GpuSnapshot:
    """NVML counters for every visible device at one sample boundary."""

    devices: tuple[_GpuDeviceSnapshot, ...]


def gpu_metrics(before: _GpuSnapshot, after: _GpuSnapshot) -> dict[str, float]:
    """Derive aggregate GPU metrics for one measured sample.

    Args:
        before: GPU snapshot captured before the sample.
        after: GPU snapshot captured after the sample.

    Returns:
        Metrics for devices used by the process at either boundary. If all devices are
        inactive at both boundaries, return only zero ``process_vram_used_mib``. Omit process
        VRAM if any selected device lacks a memory observation at either boundary.
        Omit device VRAM when any selected device uses unified host memory.

    Raises:
        RuntimeError: If the device count changes or any device's process activity is unknown.

    """
    if len(before.devices) != len(after.devices):
        raise RuntimeError("NVML device count changed during benchmark measurement")
    if any(device.process_active is None for snapshot in (before, after) for device in snapshot.devices):
        raise RuntimeError("GPU process activity is unavailable; cannot attribute device metrics to this benchmark")

    selected_indices = [
        index
        for index, (before_device, after_device) in enumerate(zip(before.devices, after.devices, strict=True))
        if before_device.process_active or after_device.process_active
    ]
    if not selected_indices:
        return {"process_vram_used_mib": 0.0}

    metrics = {
        "device_gpu_utilization": max(
            max(before.devices[index].utilization, after.devices[index].utilization) for index in selected_indices
        ),
    }
    device_memory = [
        (before.devices[index].vram_used_mib, after.devices[index].vram_used_mib) for index in selected_indices
    ]
    if all(value is not None for pair in device_memory for value in pair):
        metrics["device_vram_used_mib"] = sum(max(pair) for pair in device_memory)
    process_vram_used_mib = 0.0
    process_vram_available = True
    for index in selected_indices:
        values = [
            value
            for value in (
                before.devices[index].process_vram_used_mib,
                after.devices[index].process_vram_used_mib,
            )
            if value is not None
        ]
        if len(values) != 2:
            process_vram_available = False
            break
        process_vram_used_mib += max(values)
    if process_vram_available:
        metrics["process_vram_used_mib"] = process_vram_used_mib
    return metrics
