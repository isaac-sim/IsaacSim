# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the H1 benchmark's rollout and sampling contract."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# Seconds that all runs of the benchmark may take together. A runner that ends this test at its own limit ends
# only this process, and the benchmark it started would keep running. The provider runner allows 600 seconds,
# so this test stops its benchmark before that.
_TIME_LIMIT_S = 540.0


def _check_case(
    directory: Path,
    *,
    runtime: str,
    device: str,
    num_robots: int,
    profile_components: bool,
    deadline: float,
    torchscript: Path | None = None,
    benchmark_id: str | None = None,
    render: bool = False,
) -> None:
    """Check the runtime-specific result, continuous warmup cadence, and optional native work counts.

    The benchmark is stopped, and the check fails, if it is still running at ``deadline`` on the monotonic clock.
    """
    # Start measurement on a hold tick to detect a reset of policy cadence after warmup.
    warmup_frames = 101
    measured_frames = 999
    result_id = (
        "benchmarks.robot_motion.policy.h1.render" if render else "benchmarks.robot_motion.policy.h1.no_publication"
    )
    options = ["--num-robots", str(num_robots)]
    if render:
        options.append("--render")
    if num_robots > 1:
        result_id += f".scale_n{num_robots}.io_both"
    if device == "cuda:0":
        result_id += ".cuda"
        options.extend(("--device", device))
    if runtime == "onnxruntime":
        result_id += ".onnxruntime"
        options.extend(("--runtime", runtime))
    elif runtime == "torch":
        result_id += ".torchscript"
        options.extend(("--runtime", runtime, "--torchscript", str(torchscript)))
    if profile_components:
        result_id += ".components"
        options.append("--profile-components")
    if benchmark_id is not None:
        # An explicit identity replaces the derived one.
        result_id = benchmark_id
        options.extend(("--benchmark-id", benchmark_id))
    output = directory / f"{result_id}.json"
    script = Path(__file__).with_name("main.py")
    subprocess.run(
        [
            sys.executable,
            str(script),
            "--warmup-frames",
            str(warmup_frames),
            "--num-frames",
            str(measured_frames),
            "--output",
            str(output),
            *options,
        ],
        check=True,
        timeout=deadline - time.monotonic(),
    )
    result = json.loads(output.read_text(encoding="utf-8"))

    assert result["schema"] == "isaacsim.performance.benchmarking.result.v3"
    assert result["benchmark"]["id"] == result_id
    assert result["benchmark"]["parameters"]["runtime"] == runtime
    assert result["benchmark"]["parameters"]["device"] == device
    assert result["benchmark"]["parameters"]["num_robots"] == num_robots
    assert result["benchmark"]["parameters"]["render"] == render
    resources = ["cpu", "gpu"] if render or device == "cuda:0" else ["cpu"]
    assert result["benchmark"]["resources"] == resources, result["benchmark"]["resources"]
    assert result["status"]["valid"], result["status"]["errors"]
    assert result["lifecycle"]["validation"] == {"performed": True, "passed": True}
    assert result["environment"]["collector"]["backend"] == "ovperf"
    assert result["sampling"]["warmup_samples"] == warmup_frames
    assert result["sampling"]["measured_samples"] == result["sampling"]["completed_samples"] == measured_frames
    metrics = result["metrics"]
    expected_indices = list(range(measured_frames))
    assert [sample["sample"] for sample in metrics["duration_ms"]["samples"]] == expected_indices
    assert [sample["value"] for sample in metrics["simulated_time_s"]["samples"]] == [0.005] * measured_frames
    assert metrics["policy_updates"]["unit"] == "count"
    assert [(sample["sample"], sample["value"]) for sample in metrics["policy_updates"]["samples"]] == [
        (index, int((warmup_frames + index) % 4 == 0)) for index in expected_indices
    ]
    if num_robots > 1:
        assert [(sample["sample"], sample["value"]) for sample in metrics["robot_policy_updates"]["samples"]] == [
            (index, num_robots * int((warmup_frames + index) % 4 == 0)) for index in expected_indices
        ]
    else:
        assert "robot_policy_updates" not in metrics
    # A 50 Hz frame renders on each tick that ends on a multiple of 20 ms: every fourth 5 ms tick, counting from 1.
    if render:
        assert [(sample["sample"], sample["value"]) for sample in metrics["rendered_frames"]["samples"]] == [
            (index, int((warmup_frames + index + 1) % 4 == 0)) for index in expected_indices
        ]
    else:
        assert "rendered_frames" not in metrics
    captures = list(directory.glob(f"{result_id}.*.collector.json"))
    if not profile_components:
        assert not captures and "policy_update_ms" not in metrics and "policy_inference_ms" not in metrics
        return

    policy_samples = [index for index in expected_indices if (warmup_frames + index) % 4 == 0]
    for metric in ("policy_update_ms", "policy_inference_ms", "adapter_read_ms", "controller_ms", "adapter_write_ms"):
        timing = metrics[metric]
        assert timing["unit"] == "ms"
        assert [sample["sample"] for sample in timing["samples"]] == policy_samples
        assert all(sample["value"] > 0 for sample in timing["samples"])
    assert all(
        inference["value"] <= update["value"]
        for inference, update in zip(
            metrics["policy_inference_ms"]["samples"], metrics["policy_update_ms"]["samples"], strict=True
        )
    )
    (capture,) = captures
    document = json.loads(capture.read_text(encoding="utf-8"))
    assert document["run_id"] == result["run_id"]
    series = {channel["name"]: channel for channel in document["run"]["series"]}
    steps = warmup_frames + measured_frames
    assert series["scope.OvPhysxAdapter._doSimulate.duration_ms"]["seen"] == steps
    if render:
        # Physics publishes at the render rate, once for each rendered frame, not on every tick.
        assert series["scope.Renderer.executeNative.duration_ms"]["seen"] == steps // 4
        assert series["scope.OvPhysxAdapter._doPublishTransformsAt.publish.duration_ms"]["seen"] == steps // 4
    else:
        assert "scope.OvPhysxAdapter._doPublishTransformsAt.publish.duration_ms" not in series
    scene_updates = (steps + 3) // 4
    # Each of the four fields is read once for the scene, and targets are written once.
    assert series["scope.physx.readSessionTensor.duration_ms"]["seen"] == 4 * scene_updates
    assert series["scope.physx.writeSessionTensor.duration_ms"]["seen"] == scene_updates
    joint_maps = "scope.physx.buildDeviceDofCopyPlan.duration_ms"
    if device == "cuda:0":
        # With one robot, the position read and the velocity read each build their joint map on the first update.
        # The target write reuses the map that setup's reset built when it wrote the initial targets. Every later
        # update reuses them.
        assert series[joint_maps]["seen"] == 2
    else:
        assert joint_maps not in series


def main() -> None:
    """Run the real CLI unprofiled and profiled, without publication and an explicit result ID, or with rendering."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", choices=("warp-nn", "onnxruntime", "torch"), default="warp-nn")
    parser.add_argument("--torchscript", type=Path)
    parser.add_argument("--device", choices=("cpu", "cuda:0"), default="cpu")
    parser.add_argument("--num-robots", type=int, default=1)
    parser.add_argument("--render", action="store_true", help="Check the rendered run instead.")
    args = parser.parse_args()
    if (args.runtime == "torch") != (args.torchscript is not None):
        parser.error("--runtime torch and --torchscript PATH must be used together.")
    placement = {
        "runtime": args.runtime,
        "device": args.device,
        "num_robots": args.num_robots,
        "torchscript": args.torchscript,
        "deadline": time.monotonic() + _TIME_LIMIT_S,
    }
    with tempfile.TemporaryDirectory() as directory:
        for profile in (False, True):
            _check_case(Path(directory), **placement, profile_components=profile, render=args.render)
        if args.render:
            print("Benchmark smoke test passed.")
            return
        _check_case(
            Path(directory),
            **placement,
            profile_components=False,
            benchmark_id="benchmarks.robot_motion.policy.h1.explicit",
        )
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    main()
