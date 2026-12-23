# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify joint motion and the applied effort using the samples that the example reports."""

from __future__ import annotations

import argparse
import subprocess
import sys
from unittest.mock import patch

import main as example
import numpy as np
from isaacsim.context.local import LocalContext
from isaacsim.sensors.outputs import OutputFrames, OutputSelection

# Smallest effort that counts as applied, above the solvers' round-off.
EFFORT_TOLERANCE = 1e-3


def main(engine: str = example.DEFAULT_ENGINE) -> None:
    """Run the example and check that every report has a sample, that the joints move, and that the drives push them.

    Args:
        engine: Physics engine used by the example.

    Raises:
        RuntimeError: A report has no sample, the positions remain unchanged, or no report has an applied effort.
    """
    positions: list[np.ndarray] = []
    efforts: list[np.ndarray] = []
    read_output_frames = example.read_output_frames

    def record_frames(context: LocalContext, selections: list[OutputSelection]) -> OutputFrames:
        """Record the position and effort samples as the example reads them for display."""
        result = read_output_frames(context, selections)
        # Each RenderVar is named after the output it publishes.
        by_source = {frame.path.rsplit("/", 1)[-1]: frame for frame in result.frames}
        if all(frame.valid for frame in result.frames):
            positions.append(by_source["Positions"].field().numpy().copy())
            efforts.append(by_source["Efforts"].field().numpy().copy())
        return result

    with patch.object(example, "read_output_frames", record_frames):
        example.main(engine)

    if len(positions) != example.REPORTS:
        raise RuntimeError(f"Expected {example.REPORTS} position samples, got {len(positions)}.")
    if np.allclose(positions[0], positions[-1]):
        raise RuntimeError("The DOF positions did not change while the drives ran.")
    print("The DOF positions changed while the drives ran.")
    # The applied effort includes the drives' force; the commanded effort would read zero throughout.
    if not any(np.any(np.abs(effort) > EFFORT_TOLERANCE) for effort in efforts):
        raise RuntimeError("The sensor reported no applied effort while the drives moved the joints.")
    print("The drives applied an effort to the joints.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=example.ENGINES, default=example.DEFAULT_ENGINE)
    arguments = parser.parse_args()
    if arguments.engine == "newton":
        # Watch for leaks at interpreter shutdown before checking the joint values in this process.
        result = subprocess.run(
            [sys.executable, example.__file__, "--engine", arguments.engine],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=480,
        )
        print(result.stdout, end="")
        if (
            result.returncode
            or "nanobind: leaked" in result.stdout
            or "Read 8 valid joint state samples of 2 DOFs." not in result.stdout
        ):
            raise RuntimeError(
                f"Newton joint state example failed, leaked bindings or missed samples (exit {result.returncode})."
            )
    main(arguments.engine)
