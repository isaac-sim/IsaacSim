# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Define a prim and set stage metadata through a Stage view over a context."""

# [start-stage]
from isaacsim.client.stage import Stage
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()

stage = Stage(context)
stage.define_prim("/World")
stage.set_up_axis("Z")
print(stage)  # tree representation of the stage hierarchy
# [end-stage]

assert stage.get_up_axis() == "Z"
assert "World" in str(stage)
context.close()
