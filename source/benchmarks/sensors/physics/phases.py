# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Split the recorded regions of a benchmark's collector capture into its measured frames.

Libraries record the duration of their regions on whatever thread runs them. The collector stores each region as a
series of samples, the end time ``t`` in seconds since the collector started and the duration ``v`` in milliseconds.
The workload records its own frame region around each frame, so a region sample belongs to the frame whose interval
contains it, and a region nests in the smallest region that contains it.
"""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np

_PREFIX = "scope."
_SUFFIX = ".duration_ms"
# Region times are recorded in seconds; allow for their rounding when one interval contains another.
_TOLERANCE_S = 2e-6
UNTIMED = "(untimed)"
FRAME_REGION = "SensorBenchmark.frame"


def _intervals(series: dict[str, Any]) -> list[tuple[float, float, float]]:
    """Return ``(start, end, duration_ms)`` for each sample of a duration series."""
    return [(t - v * 1e-3, t, v) for t, v in zip(series["t"], series["v"], strict=True)]


Frame = tuple[float, float, float]
Sample = tuple[str, float, float, float]


# The key of the benchmark's collector metadata that names, beside the result, the capture of a remote run's sensor
# process. Each run names its own capture, so a result never pairs with another run's.
REMOTE_CAPTURE_KEY = "benchmarks.sensors.physics.remote_capture"


def frame_samples(result_path: Path, frame_region: str) -> tuple[list[Frame], list[list[Sample]]]:
    """Assign the recorded region samples of a saved benchmark result to its measured frames.

    Args:
        result_path: The benchmark result JSON, saved with its collector capture.
        frame_region: The name of the region that the workload records around each frame.

    Returns:
        Each measured frame as ``(start, end, duration_ms)``, and for each frame its region samples as
        ``(name, start, end, duration_ms)``. Times are in seconds since the collector started.

    Raises:
        RuntimeError: If the result has no collector capture or the capture has no frame regions.
    """
    result = json.loads(result_path.read_text(encoding="utf-8"))
    artifact = result["environment"].get("collector", {}).get("artifact")
    if not artifact:
        raise RuntimeError("the result has no collector capture")
    run = json.loads(result_path.with_name(artifact).read_text(encoding="utf-8"))["run"]
    series = {
        entry["name"][len(_PREFIX) : -len(_SUFFIX)]: entry
        for entry in run["series"]
        if entry["name"].startswith(_PREFIX) and entry["name"].endswith(_SUFFIX)
    }
    # A result without the placement parameter ran in process.
    if result.get("benchmark", {}).get("parameters", {}).get("placement") == "remote":
        # The sensor process's regions, moved to this process's collector clock, for the parts that run there.
        name = run.get("metadata", {}).get(REMOTE_CAPTURE_KEY)
        if not name:
            raise RuntimeError("the remote result's capture does not name its sensor process's capture")
        remote = json.loads(result_path.with_name(name).read_text(encoding="utf-8"))
        if remote["clock"] != "collector":
            raise RuntimeError("the sensor process's capture was not moved to the benchmark's clock")
        for entry in remote["series"]:
            if entry["name"].startswith(_PREFIX) and entry["name"].endswith(_SUFFIX):
                series.setdefault(entry["name"][len(_PREFIX) : -len(_SUFFIX)], entry)
    if frame_region not in series:
        raise RuntimeError(f"the capture has no {frame_region} region")
    # Warmup frames come first; keep the frames that the benchmark measured.
    measured = len(result["metrics"]["duration_ms"]["samples"])
    frames = _intervals(series[frame_region])[-measured:]

    samples: list[list[Sample]] = [[] for _ in frames]
    starts = np.array([start for start, _, _ in frames])
    for name, entry in series.items():
        if name == frame_region:
            continue
        for start, end, duration in _intervals(entry):
            index = int(np.searchsorted(starts, start + _TOLERANCE_S, side="right")) - 1
            if index >= 0 and end <= frames[index][1] + _TOLERANCE_S:
                samples[index].append((name, start, end, duration))
    return frames, samples


def split_frames(result_path: Path, frame_region: str) -> dict[str, Any]:
    """Report the recorded regions of a saved benchmark result per measured frame.

    Args:
        result_path: The benchmark result JSON, saved with its collector capture.
        frame_region: The name of the region that the workload records around each frame.

    Returns:
        The phase report: the number of measured frames, and for each region its parent and per-frame statistics.
    """
    frames, samples = frame_samples(result_path, frame_region)

    # A region's parent is the shortest longer region that contains it, most often across the frames.
    parents: dict[str, Counter] = {}
    for frame in samples:
        for name, start, end, duration in frame:
            enclosing = [
                (other_duration, other)
                for other, other_start, other_end, other_duration in frame
                if other != name
                and other_duration > duration
                and other_start <= start + _TOLERANCE_S
                and end <= other_end + _TOLERANCE_S
            ]
            parents.setdefault(name, Counter())[min(enclosing)[1] if enclosing else frame_region] += 1

    per_frame = {name: np.zeros(len(frames)) for name in parents}
    calls = {name: np.zeros(len(frames), dtype=int) for name in parents}
    for index, frame in enumerate(samples):
        for name, _, _, duration in frame:
            per_frame[name][index] += duration
            calls[name][index] += 1
    per_frame[frame_region] = np.array([duration for _, _, duration in frames])
    calls[frame_region] = np.ones(len(frames), dtype=int)
    parent_of = {name: counter.most_common(1)[0][0] for name, counter in parents.items()}

    # Time in a region that none of its children cover: thread handoffs, waits, transport between processes, and work
    # without a region of its own.
    children: dict[str, list[str]] = {}
    for name, parent in parent_of.items():
        children.setdefault(parent, []).append(name)
    for parent, names in list(children.items()):
        key = f"{parent}/{UNTIMED}"
        per_frame[key] = per_frame[parent] - sum(per_frame[name] for name in names)
        calls[key] = np.zeros(len(frames), dtype=int)
        parent_of[key] = parent
        names.append(key)

    def statistics(name: str) -> dict[str, Any]:
        values = per_frame[name]
        return {
            "parent": parent_of.get(name),
            "calls_per_frame": sorted({int(count) for count in calls[name]}),
            "mean_ms": float(values.mean()),
            "p50_ms": float(np.percentile(values, 50)),
            "p95_ms": float(np.percentile(values, 95)),
        }

    return {
        "frame_region": frame_region,
        "frames": len(frames),
        "phases": {name: statistics(name) for name in per_frame},
    }


def format_report(report: dict[str, Any]) -> str:
    """Render a phase report as an indented tree, children in order of their median time.

    Args:
        report: A report from :func:`split_frames`.

    Returns:
        The table, one region per line.
    """
    phases = report["phases"]
    children: dict[str | None, list[str]] = {}
    for name, entry in phases.items():
        children.setdefault(entry["parent"], []).append(name)
    lines = [f"{'phase':66} {'calls':>6} {'p50 ms':>9} {'mean ms':>9} {'p95 ms':>9}"]

    def visit(name: str, depth: int) -> None:
        entry = phases[name]
        label = UNTIMED if name.endswith(f"/{UNTIMED}") else name
        count = (
            "-"
            if not entry["calls_per_frame"] or entry["calls_per_frame"] == [0]
            else ",".join(str(c) for c in entry["calls_per_frame"])
        )
        lines.append(
            f"{'  ' * depth + label:66} {count:>6} {entry['p50_ms']:9.3f} {entry['mean_ms']:9.3f} {entry['p95_ms']:9.3f}"
        )
        for child in sorted(children.get(name, []), key=lambda c: -phases[c]["p50_ms"]):
            visit(child, depth + 1)

    visit(report["frame_region"], 0)
    lines.append(f"{report['frames']} measured frames")
    return "\n".join(lines)
