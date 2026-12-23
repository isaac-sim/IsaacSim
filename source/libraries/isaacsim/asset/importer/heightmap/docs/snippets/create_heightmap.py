# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Convert an occupancy image into USD terrain on an explicit stage."""

from pathlib import Path

from PIL import Image as _Image

# An 8 x 4 occupancy image with five dark (occupied) pixels; the rest stay white.
occupancy = _Image.new("L", (8, 4), 255)
for x, y in [(0, 0), (1, 0), (3, 2), (6, 1), (7, 3)]:
    occupancy.putpixel((x, y), 0)
occupancy.save("occupancy.png")


# isort: off
# [start-create]
from PIL import Image
from pxr import Usd
from isaacsim.asset.importer.heightmap import HeightmapImporter

stage = Usd.Stage.CreateNew("terrain.usda")
with Image.open("occupancy.png") as image:
    count = HeightmapImporter(stage).create_heightmap(image, cell_scale=0.05)
stage.GetRootLayer().Save()
# [end-create]
# isort: on

assert count == 5, count
# Reopen the saved file to check that the terrain was written, not only authored in memory.
del stage
saved = Usd.Stage.Open(str(Path("terrain.usda").resolve()))
assert saved.GetPrimAtPath("/World/occupancyMap").IsValid()
assert any(prim.GetTypeName() == "PointInstancer" for prim in saved.Traverse())
