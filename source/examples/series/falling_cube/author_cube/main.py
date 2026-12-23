# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author a cube on a new stage."""

from __future__ import annotations

import argparse

from isaacsim.client.prims.shapes import Cube
from isaacsim.context.local import make_local_context


def main() -> None:
    """Create a stage and author a cube."""
    context = make_local_context()
    context.create()
    try:
        cube = Cube.define(context, "/World/Cube", sizes=1.0)
        cube.set_world_poses([0.0, 0.0, 2.0])
        position = cube.get_world_poses()[0].numpy()[0]
        print(f"Authored /World/Cube at ({position[0]:.1f}, {position[1]:.1f}, {position[2]:.1f}).")
    finally:
        context.close()


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
