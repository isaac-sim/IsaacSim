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

"""Compare direct actuator stepping with graph capture and replay on Frankas.

Uses the asset, seven arm joints, gains, placement, and default robot count from
``benchmark_articulation_actuator_grouping.py``. The grouped layout is measured
by default and shown in the plot. Kernel compilation, construction, physics solving, and
rendering are excluded. The robot state is fixed while targets follow a sinusoid.

Reports separately:
* Graph capture cost for all batches, without launching the captured graphs.
* Direct Newton actuator computation versus graph replay, excluding wrapper I/O.
* Full-wrapper trajectory cost, including target updates, input copies, effort
  writeback, and graph capture on the first step. This is measured directly,
  not estimated by adding the isolated timings.

Each trial is synchronized before and after its timed block. Per-step values
are amortized wall times, not individually synchronized step latencies. Error
bars show sample standard deviation across trials. Raw samples are saved in JSON.

Run from the Isaac Sim release directory::

    ./python.sh ../../../source/standalone_examples/benchmarks/benchmark_articulation_actuator_graphs.py \
        --num-robots 32 --steps 1000 --trials 7 --output /tmp/actuator_graphs

Regenerate the PNG without starting Isaac Sim::

    python3 benchmark_articulation_actuator_graphs.py --plot-json /tmp/actuator_graphs.json \
        --output /tmp/actuator_graphs
"""

from __future__ import annotations

import argparse
import gc
import json
import math
import platform
import statistics
import time
import traceback
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    import numpy as np
    import warp as wp
    from isaacsim.core.experimental.actuators import ArticulationActuators

FRANKA_USD_REL_PATH = "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
FRANKA_BASE_PATH = "/World/Franka"
FRANKA_PATH_EXPRESSION = f"{FRANKA_BASE_PATH}_.*"
ARM_JOINTS = [f"panda_joint{index}" for index in range(1, 8)]
KP_GAINS = [67.0, 66.0, 65.0, 64.0, 63.0, 62.0, 61.0]
KD_GAINS = [8.0] * len(ARM_JOINTS)
TARGET_POSITIONS = [0.8, -1.3, 0.0, -2.87, 0.0, 2.0, 0.75]
STEP_DT = 1.0 / 60.0
LAYOUTS = ("python_baseline", "python_grouped", "usd_model_builder")


def parse_args() -> argparse.Namespace:
    """Parse benchmark parameters and preserve Kit command-line options."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--num-robots", type=int, default=32)
    parser.add_argument("--steps", type=int, default=1000, help="Steps per trial and trajectory.")
    parser.add_argument("--trials", type=int, default=7, help="At least two trials for sample standard deviations.")
    parser.add_argument("--warmup-steps", type=int, default=50)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--layouts", nargs="+", choices=LAYOUTS, default=["python_grouped"])
    parser.add_argument("--output", type=Path, default=Path("actuator_graph_benchmark_results"))
    parser.add_argument("--plot-json", type=Path, help="Only regenerate the PNG from existing measurements.")
    args, _ = parser.parse_known_args()
    for name in ("num_robots", "steps", "warmup_steps"):
        if getattr(args, name) < 1:
            parser.error(f"--{name.replace('_', '-')} must be positive")
    if args.trials < 2:
        parser.error("--trials must be at least 2")
    return args


def summarize(samples: list[float]) -> dict[str, Any]:
    """Return raw samples and descriptive statistics in the input unit."""
    return {
        "samples": samples,
        "mean": statistics.fmean(samples),
        "stdev": statistics.stdev(samples),
        "median": statistics.median(samples),
        "min": min(samples),
        "max": max(samples),
    }


async def setup_stage(num_robots: int) -> None:
    """Create the same Franka grid and USD actuator recipes as the grouping benchmark."""
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni.kit.app
    from isaacsim.core.experimental.actuators import PDControlConfig, add_actuator
    from isaacsim.storage.native import get_assets_root_path_async
    from pxr import Gf, UsdGeom

    await stage_utils.create_new_stage_async()
    stage_utils.define_prim("/World", "Xform")
    stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
    assets_root = await get_assets_root_path_async()
    grid_width = math.ceil(math.sqrt(num_robots))
    for index in range(num_robots):
        prim = stage_utils.add_reference_to_stage(f"{assets_root}/{FRANKA_USD_REL_PATH}", f"{FRANKA_BASE_PATH}_{index}")
        xformable = UsdGeom.Xformable(prim)
        translations = [op for op in xformable.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate]
        translation = translations[0] if translations else xformable.AddTranslateOp()
        translation.Set(Gf.Vec3d(2.0 * (index % grid_width), 2.0 * (index // grid_width), 0.0))
    await omni.kit.app.get_app().next_update_async()
    for joint, kp, kd in zip(ARM_JOINTS, KP_GAINS, KD_GAINS, strict=True):
        add_actuator(
            f"{FRANKA_BASE_PATH}_0",
            target_names=joint,
            name=f"{joint}_benchmark_actuator",
            controller=PDControlConfig(kp=kp, kd=kd),
        )


def build_wrapper(layout: str, num_robots: int, device: wp.Device) -> ArticulationActuators:
    """Construct one of the three original grouping layouts on the requested device."""
    import warp as wp
    from isaacsim.core.experimental.actuators import ActuatorConfig, ArticulationActuators
    from newton.actuators import ActuatorControlPD

    if layout == "usd_model_builder":
        return ArticulationActuators(FRANKA_PATH_EXPRESSION, auto_step_pre_physics=False, device=device)
    groups = (
        [[index] for index in range(len(ARM_JOINTS))] if layout == "python_baseline" else [list(range(len(ARM_JOINTS)))]
    )
    configs = [
        (
            ActuatorConfig(
                controller=ActuatorControlPD(
                    kp=wp.array([KP_GAINS[i] for i in group] * num_robots, dtype=wp.float32, device=device),
                    kd=wp.array([KD_GAINS[i] for i in group] * num_robots, dtype=wp.float32, device=device),
                )
            ),
            [ARM_JOINTS[i] for i in group],
        )
        for group in groups
    ]
    return ArticulationActuators.from_actuators(
        FRANKA_PATH_EXPRESSION, configs, auto_step_pre_physics=False, device=device
    )


@contextmanager
def graph_mode(wrapper: ArticulationActuators, enabled: bool) -> Iterator[None]:
    """Select the wrapper's normal graph path or force its direct-execution fallback.

    The override is local to this benchmark and is installed outside timed blocks.
    No mock objects or additional wrappers run inside the measured step calls.
    """
    original = [actuator.is_graphable for actuator in wrapper.actuators]
    wrapper.reset()
    try:
        if not enabled:
            for actuator in wrapper.actuators:
                actuator.is_graphable = lambda: False
        yield
    finally:
        for actuator, method in zip(wrapper.actuators, original, strict=True):
            actuator.is_graphable = method
        wrapper.reset()


def measure_us(callback: Callable[[], Any], device: wp.Device) -> tuple[float, Any]:
    """Measure a synchronized wall-time block in microseconds and return its result."""
    import warp as wp

    wp.synchronize_device(device)
    start = time.perf_counter_ns()
    result = callback()
    wp.synchronize_device(device)
    return (time.perf_counter_ns() - start) / 1000.0, result


def make_targets(steps: int) -> np.ndarray:
    """Precompute a deterministic 0.1-radian sinusoidal target trajectory at 60 Hz."""
    import numpy as np

    times = np.arange(steps, dtype=np.float64)[:, None] * STEP_DT
    phases = np.linspace(0.0, math.pi, len(ARM_JOINTS))[None, :]
    return (np.asarray(TARGET_POSITIONS)[None, :] + 0.1 * np.sin(2.0 * math.pi * 0.5 * times + phases)).astype(
        np.float32
    )


def verify_outputs(wrapper: ArticulationActuators, targets: np.ndarray, arm_indices: wp.array) -> float:
    """Compare both paths at up to sixteen target samples before collecting timings."""
    import numpy as np

    sampled_targets = targets[np.linspace(0, len(targets) - 1, min(16, len(targets)), dtype=int)]
    outputs = []
    for enabled in (False, True):
        with graph_mode(wrapper, enabled):
            efforts = []
            for target in sampled_targets:
                wrapper.articulation.set_dof_position_targets(target, dof_indices=arm_indices)
                wrapper.step_actuators(STEP_DT)
                efforts.append(wrapper._effort_buffer.numpy().copy())
            outputs.append(np.asarray(efforts))
    np.testing.assert_allclose(outputs[1], outputs[0], rtol=1e-5, atol=1e-5)
    return float(np.max(np.abs(outputs[1] - outputs[0])))


def benchmark_layout(wrapper: ArticulationActuators, args: argparse.Namespace, device: wp.Device) -> dict[str, Any]:
    """Measure capture, isolated computation, and the full target trajectory repeatedly."""
    import warp as wp
    from isaacsim.core.experimental.actuators.impl.articulation_actuators import _SimControlAdapter, _SimStateAdapter

    batches = len(wrapper.actuators)
    motors = sum(actuator.num_actuators for actuator in wrapper.actuators)
    if motors != args.num_robots * len(ARM_JOINTS):
        raise RuntimeError(f"Expected {args.num_robots * len(ARM_JOINTS)} motors, got {motors}.")
    if not all(actuator.is_graphable() and not actuator.is_stateful() for actuator in wrapper.actuators):
        raise RuntimeError("This benchmark requires graphable, stateless PD actuators.")
    arm_indices = wrapper.articulation.get_dof_indices(ARM_JOINTS)
    targets = make_targets(args.steps)
    max_error = verify_outputs(wrapper, targets, arm_indices)
    for enabled in (False, True):
        with graph_mode(wrapper, enabled):
            for _ in range(args.warmup_steps):
                wrapper.step_actuators(STEP_DT)
    wp.synchronize_device(device)

    # Graph warmup populated these persistent buffers. Use the same inputs and output
    # for isolated direct calls and capture; wrapper I/O is measured in the trajectory.
    state = _SimStateAdapter(wrapper._joint_q_buffer, wrapper._joint_qd_buffer)
    control = _SimControlAdapter(
        wrapper._joint_target_q_buffer,
        wrapper._joint_target_qd_buffer,
        wrapper._joint_control_feedforward_buffer,
        wrapper._effort_buffer,
    )

    def capture_graphs() -> list[wp.Graph]:
        """Capture one graph per batch, matching the production wrapper."""
        graphs = []
        for actuator in wrapper.actuators:
            with wp.ScopedCapture(device=device) as capture:
                actuator.step(state, control, dt=STEP_DT)
            graphs.append(capture.graph)
        return graphs

    def direct_steps() -> None:
        """Submit each batch's kernels without graphs."""
        for _ in range(args.steps):
            for actuator in wrapper.actuators:
                actuator.step(state, control, dt=STEP_DT)

    def replay_steps() -> None:
        """Replay each batch's graph once per step."""
        for _ in range(args.steps):
            for graph in graphs:
                wp.capture_launch(graph)

    def trajectory() -> None:
        """Run the same target sequence through the complete actuator wrapper."""
        for target in targets:
            wrapper.articulation.set_dof_position_targets(target, dof_indices=arm_indices)
            wrapper.step_actuators(STEP_DT)

    samples = {
        name: []
        for name in ("capture_us", "direct_compute_us", "replay_us", "direct_trajectory_us", "graph_trajectory_us")
    }
    gc_enabled = gc.isenabled()
    gc.collect()
    gc.disable()
    try:
        for trial in range(args.trials):
            capture_us, graphs = measure_us(capture_graphs, device)
            samples["capture_us"].append(capture_us)
            # Warm the new graphs' launch path outside the steady-state replay measurement.
            for graph in graphs:
                wp.capture_launch(graph)
            wp.synchronize_device(device)
            order = (False, True) if trial % 2 == 0 else (True, False)
            for enabled in order:
                # Scatter-add output is intentionally discarded in the isolated measurement.
                # Clearing is outside timing for both modes; the trajectory includes clearing.
                wrapper._effort_buffer.zero_()
                elapsed, _ = measure_us(replay_steps if enabled else direct_steps, device)
                samples["replay_us" if enabled else "direct_compute_us"].append(elapsed / args.steps)
            del graphs

            for enabled in order:
                with graph_mode(wrapper, enabled):
                    elapsed, _ = measure_us(trajectory, device)
                    expected_graphs = batches if enabled else 0
                    if len(wrapper._actuator_graphs) != expected_graphs:
                        raise RuntimeError("Unexpected graph count; the requested execution mode was not used.")
                samples["graph_trajectory_us" if enabled else "direct_trajectory_us"].append(elapsed / args.steps)
            print(f"  Trial {trial + 1}/{args.trials} complete", flush=True)
    finally:
        if gc_enabled:
            gc.enable()
    return {
        "actuator_batches": batches,
        "motor_count": motors,
        "graphs_per_step": batches,
        "max_effort_difference": max_error,
        "timings": {name: summarize(values) for name, values in samples.items()},
        "trajectory_speedup": summarize(
            [
                direct / graph
                for direct, graph in zip(samples["direct_trajectory_us"], samples["graph_trajectory_us"], strict=True)
            ]
        ),
        "trajectory_total_ms": {
            mode: summarize([value * args.steps / 1000.0 for value in samples[f"{mode}_trajectory_us"]])
            for mode in ("direct", "graph")
        },
    }


def plot_results(results: dict[str, Any], path: Path) -> None:
    """Plot the grouped layout, or the first recorded layout, with mean ± sample SD error bars."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cases = results["cases"]
    layout = "python_grouped" if "python_grouped" in cases else next(iter(cases))
    layout_label = {
        "python_baseline": "Per-joint actuators",
        "python_grouped": "Grouped actuators",
        "usd_model_builder": "USD-built actuators",
    }[layout]
    stats = cases[layout]["timings"]
    figure, axes = plt.subplots(1, 3, figsize=(15, 5.8))
    panels = [
        (
            "Capture vs baseline step",
            [("direct_compute_us", "Baseline step", "#6B7280"), ("capture_us", "Graph capture", "#2563EB")],
            "Time (µs)",
        ),
        (
            "Replay vs baseline step",
            [("direct_compute_us", "Baseline step", "#6B7280"), ("replay_us", "Graph replay", "#76B900")],
            "Time per step (µs)",
        ),
        (
            "Full trajectory, capture included",
            [("direct_trajectory_us", "Without graphs", "#6B7280"), ("graph_trajectory_us", "With graphs", "#76B900")],
            "Time per step (µs, trajectory average)",
        ),
    ]
    for axis, (title, series, ylabel) in zip(axes, panels, strict=True):
        upper = max(stats[metric]["mean"] + stats[metric]["stdev"] for metric, _, _ in series)
        for index, (metric, label, color) in enumerate(series):
            mean, stdev = stats[metric]["mean"], stats[metric]["stdev"]
            axis.bar(index, mean, 0.6, yerr=stdev, capsize=5, color=color)
            axis.annotate(
                f"{mean:.1f} ± {stdev:.1f}",
                (index, mean + stdev),
                xytext=(0, 7),
                textcoords="offset points",
                ha="center",
                fontsize=10,
            )
        axis.set(title=title, ylabel=ylabel, xticks=[0, 1], xticklabels=[item[1] for item in series])
        axis.set_ylim(0, upper * 1.20)
        if series[0][0] == "direct_trajectory_us":
            baseline = stats["direct_trajectory_us"]["mean"]
            change_percent = 100.0 * (stats["graph_trajectory_us"]["mean"] / baseline - 1.0)
            direction = "lower" if change_percent <= 0.0 else "higher"
            axis.text(
                0.5,
                0.97,
                f"{abs(change_percent):.1f}% {direction} mean time with graphs",
                transform=axis.transAxes,
                ha="center",
                va="top",
                fontsize=11,
            )
        axis.grid(axis="y", alpha=0.2)
        axis.set_axisbelow(True)
        axis.spines[["top", "right"]].set_visible(False)
    figure.suptitle(f"{layout_label} — {results['num_robots']} Frankas · {results['device_name']}")
    figure.text(
        0.5,
        0.025,
        f"{results['trials']} trials · {results['steps']:,} steps/trial · Mean ± SD · Physics/rendering excluded",
        ha="center",
        fontsize=10,
    )
    figure.tight_layout(rect=(0, 0.07, 1, 0.93))
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=200)
    plt.close(figure)


def run_benchmark(args: argparse.Namespace, simulation_app: Any) -> dict[str, Any]:
    """Set up Frankas and collect all requested grouping layouts."""
    import newton
    import omni.timeline
    import warp as wp
    from isaacsim.core.simulation_manager import SimulationManager

    device = wp.get_device(args.device)
    if not device.is_cuda:
        raise RuntimeError("This benchmark requires a working CUDA device.")
    SimulationManager.set_physics_sim_device(str(device))
    SimulationManager.set_physics_dt(STEP_DT)
    simulation_app.run_coroutine(setup_stage(args.num_robots))
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    simulation_app.update()
    results = {
        "schema_version": 1,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "num_robots": args.num_robots,
        "steps": args.steps,
        "trials": args.trials,
        "warmup_steps": args.warmup_steps,
        "step_dt": STEP_DT,
        "actuator_device": str(device),
        "device_name": device.name,
        "physics_device": str(SimulationManager.get_physics_sim_device()),
        "physics_engine": SimulationManager.get_active_physics_engine(),
        "python_version": platform.python_version(),
        "warp_version": wp.__version__,
        "newton_version": getattr(newton, "__version__", "unknown"),
        "asset": FRANKA_USD_REL_PATH,
        "arm_joints": ARM_JOINTS,
        "kp": KP_GAINS,
        "kd": KD_GAINS,
        "target_trajectory": {"center": TARGET_POSITIONS, "amplitude_rad": 0.1, "frequency_hz": 0.5},
        "measurement": {
            "clock": "perf_counter_ns; device synchronization before and after each block",
            "error_bars": "sample standard deviation of trial averages",
            "capture_us": "Capture all actuator batches once, no replay; compilation warmed beforehand.",
            "direct_compute_us": "Direct Newton actuator.step calls, no wrapper I/O; average per step.",
            "replay_us": "All per-batch wp.capture_launch calls, no wrapper I/O; average per step.",
            "trajectory_us": "Target updates plus full wrapper; graphs captured on first step; average per step.",
            "excluded": "Construction, compilation, physics solving, rendering, target generation, graph destruction.",
            "order": "Direct first on even trials, graphs first on odd trials.",
            "baseline": "The wrapper's direct fallback, selected by overriding is_graphable outside timing.",
        },
        "cases": {},
    }
    try:
        for layout in args.layouts:
            print(f"Benchmarking {layout}...", flush=True)
            with build_wrapper(layout, args.num_robots, device) as wrapper:
                results["cases"][layout] = benchmark_layout(wrapper, args, device)
    finally:
        timeline.stop()
        simulation_app.update()
    return results


def main() -> None:
    """Run the benchmark or regenerate a plot, writing JSON and PNG outputs."""
    args = parse_args()
    json_path = args.output.with_suffix(".json")
    png_path = args.output.with_suffix(".png")
    if args.plot_json:
        results = json.loads(args.plot_json.read_text(encoding="utf-8"))
        plot_results(results, png_path)
        print(f"Wrote {png_path}", flush=True)
        return
    else:
        from isaacsim import SimulationApp

        simulation_app = SimulationApp({"headless": True})
        exit_code = 0
        try:
            results = run_benchmark(args, simulation_app)
            json_path.parent.mkdir(parents=True, exist_ok=True)
            json_path.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            print(f"Wrote {json_path}", flush=True)
            plot_results(results, png_path)
            print(f"Wrote {png_path}", flush=True)
            for layout, case in results["cases"].items():
                stats = case["timings"]
                print(
                    f"{layout}: trajectory direct {stats['direct_trajectory_us']['mean']:.2f} µs/step, "
                    f"graphs {stats['graph_trajectory_us']['mean']:.2f} µs/step; "
                    f"mean paired speedup {case['trajectory_speedup']['mean']:.3f}x",
                    flush=True,
                )
        except BaseException:
            exit_code = 1
            traceback.print_exc()
            raise
        finally:
            simulation_app.close(exit_code=exit_code)


if __name__ == "__main__":
    main()
