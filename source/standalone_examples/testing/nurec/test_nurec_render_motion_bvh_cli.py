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

"""Run the documented `nurec_render.py` Motion BVH workflow on the Galileo particle sample.

Mirrors the "Check static Gaussians with Motion BVH" commands in the NuRec utilities docs:
render the same keyframe with `--motion-bvh off` and `--motion-bvh on`, score both renders
with `evaluate`, compare them with `compare`, and check the logs for the unsupported-Gaussian
diagnostic. Also checks that `compare` exits with a non-zero code for a render and its inverse.

Usage:
    ./python.sh standalone_examples/testing/nurec/test_nurec_render_motion_bvh_cli.py [--output-dir DIR]
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

NUREC_RENDER = Path(__file__).resolve().parents[2] / "nurec" / "nurec_render.py"
STAGE = "/Isaac/Samples/NuRec/Galileo/NRE_26_06/PPISP_ON/particle_spg.usdz"
GT_ROOT = "/Isaac/Samples/NuRec/Galileo/CI_Test_GT_Images/"
CAMERA = "front_stereo_camera_left"
TIMESTAMP_NS = 1723596841712182376
MIN_PSNR = 24.0
MIN_SSIM = 0.85
MAX_MAD = 8.0


def run_cli(output_dir: Path, name: str, cli_args: list[str]) -> tuple[int, str]:
    """Run `nurec_render.py` in a fresh process and capture its output.

    Args:
        output_dir: Directory receiving the process log.
        name: Log file stem.
        cli_args: Arguments passed to `nurec_render.py`.

    Returns:
        The process exit code and its combined stdout/stderr text.
    """
    log_path = output_dir / f"{name}.log"
    print(f"Running nurec_render.py {cli_args[0]} ({name}); log: {log_path}", flush=True)
    with log_path.open("w") as log:
        process = subprocess.run(
            [sys.executable, str(NUREC_RENDER), *cli_args],
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=900,
            check=False,
        )
    return process.returncode, log_path.read_text(errors="replace")


def expect_success(output_dir: Path, name: str, cli_args: list[str], expected: list[str]) -> str:
    """Run `nurec_render.py` and require exit code 0 plus the expected output lines.

    Args:
        output_dir: Directory receiving the process log.
        name: Log file stem.
        cli_args: Arguments passed to `nurec_render.py`.
        expected: Substrings that must appear in the process output.

    Returns:
        The process output.

    Raises:
        RuntimeError: If the process fails or an expected line is missing.
    """
    code, output = run_cli(output_dir, name, cli_args)
    if code != 0:
        raise RuntimeError(f"nurec_render.py {name} exited with code {code}; see {output_dir / name}.log")
    missing = [line for line in expected if line not in output]
    if missing:
        raise RuntimeError(f"nurec_render.py {name} output is missing {missing}; see {output_dir / name}.log")
    return output


def main() -> None:
    """Render both Motion BVH modes, then evaluate and compare the renders through the CLI."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=None)
    args, _ = parser.parse_known_args()
    output_dir = (args.output_dir or Path(tempfile.mkdtemp(prefix="nurec_motion_bvh_cli_"))).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    timestamps = output_dir / "front_left_ts.txt"
    timestamps.write_text(f"{TIMESTAMP_NS}\n")

    for mode, readback in (("off", "False"), ("on", "True")):
        output = expect_success(
            output_dir,
            f"render_{mode}",
            [
                "keyframes",
                "--stage",
                STAGE,
                "--output",
                str(output_dir / mode),
                "--cameras",
                CAMERA,
                "--timestamps",
                str(timestamps),
                "--keyframe-tolerance-us",
                "1000",
                "--motion-bvh",
                mode,
            ],
            [f"/renderer/raytracingMotion/enabled={readback}", "/rtx-transient/stableIds/enabled=True"],
        )
        if "Gaussians do not support motion BVH" in output:
            raise RuntimeError(f"The unsupported Gaussian Motion BVH diagnostic occurred in render_{mode}")
        image = output_dir / mode / CAMERA / f"{TIMESTAMP_NS}.png"
        if not image.is_file() or not (output_dir / mode / "manifest.json").is_file():
            raise RuntimeError(f"render_{mode} did not write {image} and its manifest.json")

        expect_success(
            output_dir,
            f"evaluate_{mode}",
            [
                "evaluate",
                "--manifest",
                str(output_dir / mode / "manifest.json"),
                "--gt-root",
                GT_ROOT,
                "--min-psnr",
                str(MIN_PSNR),
                "--min-ssim",
                str(MIN_SSIM),
            ],
            ["[nurec_render] evaluate: PASSED"],
        )

    images = [str(output_dir / mode / CAMERA / f"{TIMESTAMP_NS}.png") for mode in ("off", "on")]
    expect_success(
        output_dir, "compare", ["compare", *images, "--max-mad", str(MAX_MAD)], ["[nurec_render] compare: PASSED"]
    )

    inverted = output_dir / "off_inverted.png"
    Image.fromarray(255 - np.asarray(Image.open(images[0]).convert("RGB"))).save(inverted)
    code, output = run_cli(
        output_dir, "compare_different", ["compare", images[0], str(inverted), "--max-mad", str(MAX_MAD)]
    )
    if code == 0 or "ERROR: Mean absolute difference" not in output:
        raise RuntimeError(
            f"Comparing a render with its inverse must exit non-zero with an error; see {output_dir}/compare_different.log"
        )

    print(f"The nurec_render.py Motion BVH workflow passed; outputs in {output_dir}", flush=True)


if __name__ == "__main__":
    main()
