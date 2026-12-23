# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create prims with a static define method, then wrap existing prims with a constructor."""

# [start-define]
from isaacsim.client.prims import Xform
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()

cubes = Cube.define(context, ["/World/Cube0", "/World/Cube1"], sizes=2.0, colors="red")  # create
xforms = Xform(context, "/World/Cube.*")  # wrap existing
# [end-define]

assert xforms.paths == ["/World/Cube0", "/World/Cube1"]
assert cubes.get_sizes().numpy().tolist() == [[2.0], [2.0]]
context.close()
