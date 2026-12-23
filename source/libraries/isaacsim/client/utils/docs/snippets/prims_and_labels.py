# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Find prims and add and read semantic labels through a simulation data context."""

# [start-utils]
from isaacsim.client.utils.prim import find_matching_prim_paths
from isaacsim.client.utils.semantics import add_labels, get_labels
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()
context.define_prim("/World/Cube", "Cube")

paths = find_matching_prim_paths(context, "/World", traverse=True)
add_labels(context, "/World/Cube", labels="vehicle")
labels = get_labels(context, "/World/Cube")  # {"class": ["vehicle"]}
# [end-utils]

assert paths == ["/World", "/World/Cube"]
assert labels == {"class": ["vehicle"]}
context.close()
