#!/usr/bin/env python3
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

"""Render a NuRec USD at explicit camera poses or at sensor-rig keyframes, and check the renders.

Writes each rendered frame as `<output>/<camera>/<ts_ns>.png` plus a `manifest.json`. Auto-
detects whether the NuRec USD is PPISP (SPG) or plain NuRec and sets up capture + photometry
accordingly. Quality knobs come from the shipped render config (override with `--config`).

`poses` — render at explicit TUM camera poses (`--poses`, one trajectory file per camera);
each `timestamp tx ty tz qx qy qz qw` line places the camera at that world pose. The
timestamp names the output frame. Works on any NuRec USD.

`keyframes` — render the sensor-rig keyframe matching each requested timestamp
(`--timestamps`, one integer-ns-timestamp file per camera; `--keyframe-tolerance-us` is the
match window). Requires the NuRec USD to carry a sensor rig.

`evaluate` — score a render `manifest.json` against a GT image tree (PSNR / SSIM / mean
absolute difference) and optionally fail below `--min-psnr` / `--min-ssim`.

`compare` — report the mean absolute RGB difference between two images and optionally fail
above `--max-mad`.

`--stage` and `--gt-root` accept local paths, URLs, or `/Isaac/...` paths under the Isaac Sim
asset root. `--motion-bvh {off,on}` selects the launch-time Motion BVH mode (with stable IDs
enabled). Additional `--/<setting>=<value>` arguments apply as Kit carb setting overrides.

Usage:
    ./python.sh nurec_render.py poses --stage <NuRec USD> --output <dir> \
        --cameras front_stereo_camera_left --poses front_left.tum
    ./python.sh nurec_render.py keyframes --stage <NuRec USD> --output <dir> \
        --cameras front_stereo_camera_left --timestamps front_left_ts.txt
    ./python.sh nurec_render.py evaluate --manifest <dir>/manifest.json --gt-root <GT tree> \
        --min-psnr 24 --min-ssim 0.85
    ./python.sh nurec_render.py compare <a.png> <b.png> --max-mad 8
"""

from __future__ import annotations

import argparse
import os
import sys
import traceback
from typing import Any

_RENDER_MODES = ("keyframes", "poses")


def _build_parser() -> argparse.ArgumentParser:
    """Build the CLI: `keyframes` and `poses` render; `evaluate` and `compare` check renders.

    Returns:
        The configured argument parser.
    """
    parser = argparse.ArgumentParser(description="Render a NuRec USD and check the renders.")
    sub = parser.add_subparsers(dest="mode", required=True, metavar="{keyframes,poses,evaluate,compare}")

    def _common(p: argparse.ArgumentParser) -> None:
        p.add_argument("--stage", required=True, help="input USD stage (NuRec USD)")
        p.add_argument("--output", required=True, help="output dir for <camera>/<ts_ns>.png + manifest")
        p.add_argument("--config", default=None, help="YAML overriding the shipped render config")
        p.add_argument(
            "--resolution", default="1920x1080", help="WxH for the RenderProduct created on a non-SPG NuRec USD"
        )
        p.add_argument(
            "--motion-bvh",
            choices=("off", "on"),
            default=None,
            help="launch with Motion BVH disabled or enabled (and stable IDs enabled); omit for the renderer default",
        )

    kf = sub.add_parser("keyframes", help="render at sensor-rig keyframes for given timestamps (needs a rig)")
    _common(kf)
    kf.add_argument("--cameras", nargs="+", required=True, help="camera names (paired with --timestamps)")
    kf.add_argument(
        "--timestamps", nargs="+", required=True, help="per-camera ns-timestamp files (paired with --cameras)"
    )
    kf.add_argument(
        "--keyframe-tolerance-us", type=float, default=1.0, help="requested-ts -> rig-keyframe match window (us)"
    )

    po = sub.add_parser("poses", help="render at explicit TUM camera poses")
    _common(po)
    po.add_argument("--cameras", nargs="+", required=True, help="camera names (paired with --poses)")
    po.add_argument("--poses", nargs="+", required=True, help="per-camera TUM trajectory files (paired with --cameras)")

    ev = sub.add_parser("evaluate", help="score a render manifest against a GT image tree")
    ev.add_argument("--manifest", required=True, help="manifest.json written by keyframes or poses")
    ev.add_argument("--gt-root", required=True, help="GT tree laid out as <camera>/<ts_ns>.<ext>")
    ev.add_argument("--output", default=None, help="output dir for metrics and panels (default: <manifest dir>/eval)")
    ev.add_argument("--min-psnr", type=float, default=None, help="fail when the mean PSNR (dB) is below this value")
    ev.add_argument("--min-ssim", type=float, default=None, help="fail when the mean SSIM is below this value")

    cmp = sub.add_parser("compare", help="mean absolute RGB difference (0-255) between two images")
    cmp.add_argument("images", nargs=2, metavar="IMAGE", help="the two images to compare")
    cmp.add_argument("--max-mad", type=float, default=None, help="fail when the mean absolute difference is above")
    return parser


def _parse_resolution(text: str) -> tuple[int, int]:
    """Parse a `WxH` resolution string into a (width, height) tuple.

    Args:
        text: Resolution as `<width>x<height>` (e.g. "1920x1080").

    Returns:
        The (width, height) integer tuple.
    """
    w, h = text.lower().split("x")
    return int(w), int(h)


def _build_kit_args(motion_bvh: str | None) -> list[str]:
    """Build the Kit launch arguments for the rendering utilities and the Motion BVH mode.

    Args:
        motion_bvh: Launch-time Motion BVH mode, "off" or "on", or None for the renderer default.

    Returns:
        The Kit command-line arguments.
    """
    # Enable the rendering utilities (which pulls omni.rtx.spg) at launch and render single-GPU.
    kit_args = ["--enable", "isaacsim.replicator.nurec_utils", "--/renderer/multiGpu/enabled=false"]
    if motion_bvh == "off":
        kit_args.append("--/renderer/raytracingMotion/enabled=false")
    # `SimulationApp(enable_motion_bvh=True)` adds the "on" flags.
    if motion_bvh is not None:
        kit_args.append("--/rtx-transient/stableIds/enabled=true")
    return kit_args


def _find_missing_files(paths: list[str]) -> list[str]:
    """Return the local input files that do not exist.

    Args:
        paths: Input file paths (a leading `~` is expanded).

    Returns:
        The paths that are not existing files.
    """
    return [path for path in paths if not os.path.isfile(os.path.expanduser(path))]


def _validate_args(args: argparse.Namespace) -> str | None:
    """Check the arguments that can be validated before Kit starts.

    Args:
        args: The parsed command-line arguments.

    Returns:
        An error message, or None when the arguments are valid.
    """
    if args.mode == "keyframes" and len(args.cameras) != len(args.timestamps):
        return "--cameras and --timestamps must have the same length."
    if args.mode == "poses" and len(args.cameras) != len(args.poses):
        return "--cameras and --poses must have the same length."
    if args.mode == "keyframes":
        input_files = args.timestamps
    elif args.mode == "poses":
        input_files = args.poses
    elif args.mode == "evaluate":
        input_files = [args.manifest]
    else:
        input_files = args.images
    missing = _find_missing_files(input_files)
    if missing:
        return f"Input files not found (relative to {os.getcwd()}): {missing}"
    return None


def _run_render(simulation_app: Any, args: argparse.Namespace) -> int:
    """Render the NuRec USD at keyframes (timestamp mode) or explicit poses (pose mode).

    Args:
        simulation_app: The running SimulationApp.
        args: The parsed `keyframes` or `poses` arguments.

    Returns:
        Exit code 0 when at least one frame was rendered, else 2.
    """
    import carb.settings
    from isaacsim.replicator.nurec_utils.render import render_keyframes, render_poses
    from isaacsim.replicator.nurec_utils.rendering_setup import enable_omni_rtx_spg, load_config, resolve_path
    from isaacsim.replicator.nurec_utils.usd_utils import read_timestamps_file, read_tum

    settings = carb.settings.get_settings()
    print(
        "[nurec_render] /renderer/raytracingMotion/enabled="
        f"{settings.get_as_bool('/renderer/raytracingMotion/enabled')} "
        f"/rtx-transient/stableIds/enabled={settings.get_as_bool('/rtx-transient/stableIds/enabled')}",
        flush=True,
    )
    stage_path = resolve_path(args.stage, os.getcwd())
    output_dir = os.path.abspath(os.path.expanduser(args.output))
    resolution = _parse_resolution(args.resolution)
    simulation_app.update()
    enable_omni_rtx_spg(simulation_app)
    warmup_steps = int(load_config(args.config).get("rendering", {}).get("warmup_steps", 800))
    if args.mode == "keyframes":
        per_camera_ts = {cam: read_timestamps_file(f) for cam, f in zip(args.cameras, args.timestamps)}
        empty = [f for cam, f in zip(args.cameras, args.timestamps) if not per_camera_ts[cam]]
        if empty:
            print(f"ERROR: Timestamp files contain no timestamps: {empty}", file=sys.stderr, flush=True)
            return 2
        manifest_path = render_keyframes(
            simulation_app,
            stage_path,
            output_dir,
            per_camera_ts,
            warmup_steps=warmup_steps,
            keyframe_tol_us=args.keyframe_tolerance_us,
            config_path=args.config,
            resolution=resolution,
        )
    else:
        per_camera_poses = {cam: read_tum(f) for cam, f in zip(args.cameras, args.poses)}
        manifest_path = render_poses(
            simulation_app,
            stage_path,
            output_dir,
            per_camera_poses,
            warmup_steps=warmup_steps,
            config_path=args.config,
            resolution=resolution,
        )
    if manifest_path:
        print(f"[nurec_render] Wrote {manifest_path}", flush=True)
        return 0
    hint = (
        f"no requested timestamp matched a sensor-rig keyframe within {args.keyframe_tolerance_us} us, "
        "the stage has no sensor rig, or "
        if args.mode == "keyframes"
        else ""
    )
    print(
        f"ERROR: No frames were rendered: {hint}the stage or cameras could not be set up. See the Kit log for details.",
        file=sys.stderr,
        flush=True,
    )
    return 2


def _run_evaluate(args: argparse.Namespace) -> int:
    """Score a render manifest against a GT tree and apply the optional PSNR/SSIM floors.

    Args:
        args: The parsed `evaluate` arguments.

    Returns:
        Exit code 0 when frames were scored and meet the floors, else 2.
    """
    from isaacsim.replicator.nurec_utils.eval import evaluate
    from isaacsim.replicator.nurec_utils.rendering_setup import resolve_path

    gt_root = resolve_path(args.gt_root, os.getcwd())
    summary = evaluate(args.manifest, gt_root, out_dir=args.output)
    if summary is None:
        print(f"ERROR: No rendered frame in {args.manifest} has a matching GT image under {gt_root}.", file=sys.stderr)
        return 2
    overall = summary["overall"]
    print(
        f"[nurec_render] evaluate: n={overall['n']} psnr_mean={overall['psnr_mean']:.2f} "
        f"ssim_mean={overall['ssim_mean']:.4f} mean_abs_diff_mean={overall['mean_abs_diff_mean']:.2f} "
        f"n_skipped={summary['n_skipped']}",
        flush=True,
    )
    failures = []
    if args.min_psnr is not None and overall["psnr_mean"] < args.min_psnr:
        failures.append(f"psnr_mean {overall['psnr_mean']:.2f} < {args.min_psnr}")
    if args.min_ssim is not None and overall["ssim_mean"] < args.min_ssim:
        failures.append(f"ssim_mean {overall['ssim_mean']:.4f} < {args.min_ssim}")
    if failures:
        print(f"ERROR: GT quality check failed: {', '.join(failures)}", file=sys.stderr)
        return 2
    print("[nurec_render] evaluate: PASSED", flush=True)
    return 0


def _run_compare(args: argparse.Namespace) -> int:
    """Compare two images by mean absolute RGB difference and apply the optional ceiling.

    Args:
        args: The parsed `compare` arguments.

    Returns:
        Exit code 0 when the images match in shape and are within the ceiling, else 2.
    """
    from isaacsim.replicator.nurec_utils.metrics.psnr_ssim import load_rgb, mean_abs_diff

    first, second = (load_rgb(os.path.expanduser(path)) for path in args.images)
    if first.shape != second.shape:
        print(f"ERROR: Image shapes differ: {first.shape} vs {second.shape}", file=sys.stderr)
        return 2
    difference = mean_abs_diff(first, second)
    print(f"[nurec_render] compare: mean_abs_diff={difference:.4f}", flush=True)
    if args.max_mad is not None and difference > args.max_mad:
        print(f"ERROR: Mean absolute difference {difference:.4f} > {args.max_mad}", file=sys.stderr)
        return 2
    print("[nurec_render] compare: PASSED", flush=True)
    return 0


def main() -> int:
    """Run the selected render or check mode in a headless SimulationApp.

    Returns:
        Process exit code 0 on success, 1 on an unexpected error, or 2 on invalid inputs, when
        nothing was rendered, or when a check fails.
    """
    # Kit also receives the process command line, so unknown `--/<setting>=<value>` overrides apply.
    args, _ = _build_parser().parse_known_args()
    error = _validate_args(args)
    if error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    motion_bvh = getattr(args, "motion_bvh", None)
    extra_args = _build_kit_args(motion_bvh)
    print(f"[nurec_render] mode={args.mode} motion_bvh={motion_bvh} extra_args={extra_args}", flush=True)

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(
        launch_config={
            "headless": True,
            "multi_gpu": False,
            "enable_motion_bvh": motion_bvh == "on",
            "extra_args": extra_args,
        }
    )

    exit_code = 1
    try:
        # The NuRec utilities import only once a SimulationApp exists.
        if args.mode in _RENDER_MODES:
            exit_code = _run_render(simulation_app, args)
        elif args.mode == "evaluate":
            exit_code = _run_evaluate(args)
        else:
            exit_code = _run_compare(args)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        exit_code = 1
    finally:
        # Fast shutdown exits the process inside `close()`, so pass the status through.
        sys.stderr.flush()
        simulation_app.close(exit_code=exit_code)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
