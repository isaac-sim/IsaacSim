# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author a persistent value and a transform gesture in a session layer, then export the edited scene."""

import tempfile
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

directory = Path(tempfile.mkdtemp())
source = Usd.Stage.CreateNew(str(directory / "scene.usda"))
UsdGeom.Cube.Define(source, "/World/Cube")
source.GetRootLayer().Save()

# [start-session]
from isaacsim.viewports.authoring import AuthoringSession

session = AuthoringSession(str(directory / "scene.usda"))
session.edit("/World/Cube", "size", 3.0)

# A gesture begins, moves the cube in world space, and ends; each command has a higher sequence.
gesture = {"path": "/World/Cube", "gesture": "move-cube", "action": "begin", "sequence": 0}
pose = session.transform("editor", gesture)
session.transform(
    "editor",
    gesture | {"action": "update", "sequence": 1, "position": [1.0, 0.0, 0.0], "orientation": pose["orientation"]},
)
session.transform("editor", gesture | {"action": "end", "sequence": 2})

session.export(str(directory / "edited.usda"))
# [end-session]

edited = Usd.Stage.Open(str(directory / "edited.usda"))
cube = edited.GetPrimAtPath("/World/Cube")
assert cube.GetAttribute("size").Get() == 3.0
world = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(cube))
assert np.allclose(world[3, :3], [1.0, 0.0, 0.0])
# The source scene is unchanged; the edits live in the session layer and the exported file.
original = Usd.Stage.Open(str(directory / "scene.usda"))
assert original.GetPrimAtPath("/World/Cube").GetAttribute("size").Get() == 2.0
assert session.revision == 2
