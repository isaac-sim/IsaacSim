# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read and write simulation data through reusable selections."""

import numpy as np
from isaacsim.context.usd import Backend, make_usd_context

data = make_usd_context(Backend.OPENUSD)
XFORM = (
    "  double3 xformOp:translate = ({})\n"
    "  quatd xformOp:orient = (1, 0, 0, 0)\n"
    "  double3 xformOp:scale = (1, 1, 1)\n"
    '  uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]\n'
)
data.create_from_string(
    "#usda 1.0\n"
    'def Xform "World" {\n'
    f' def Cube "A" {{\n{XFORM.format("1, 2, 3")} }}\n'
    f' def Sphere "B" {{\n{XFORM.format("4, 5, 6")} }}\n'
    ' def Cube "C" {\n }\n'
    "}\n"
)

# [start-selections]
from isaacsim.common.interfaces import PrimPaths, Query

selected = PrimPaths(["/World/B", "/World/A", "/World/B"])
types = data.read(selected, "usd-prim-type")
parents = data.read(selected, "usd-parent")

cubes = Query().prefix("usd-path", "/World/").contains("usd-prim-type", "Cube")
paths = data.read(cubes, "usd-path")
# [end-selections]

assert types == ["Sphere", "Cube", "Sphere"]
assert parents == ["/World", "/World", "/World"]
assert sorted(paths) == ["/World/A", "/World/C"]

# [start-read-write]
values = data.read(["/World/A", "/World/B"], "xform:local:translation")
data.write("/World/A", "xform:local:translation", [[0.0, 0.0, 1.0]])
# [end-read-write]

assert np.allclose(values.numpy(), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
assert np.allclose(data.read("/World/A", "xform:local:translation").numpy(), [[0.0, 0.0, 1.0]])
data.close()
