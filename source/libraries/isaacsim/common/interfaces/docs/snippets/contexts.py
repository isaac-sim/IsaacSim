# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that contexts are IContext instances and author prims through the IPrim capability."""

# [start-is-context]
from isaacsim.common.interfaces import IContext
from isaacsim.context.usd import make_usd_context

assert isinstance(make_usd_context(), IContext)  # simulation views are contexts too; simulations are not
# [end-is-context]

# [start-define-prim]
from contextlib import closing

from isaacsim.common.interfaces import IPrim
from isaacsim.context import usd

with closing(usd.make_usd_context()) as context:
    context.create_from_string('#usda 1.0\ndef Xform "World" {\n}\n')
    assert isinstance(context, IPrim)
    context.define_prim("/World/Cube", "Cube")
    assert context.is_a("/World/Cube", "Cube") == [True]
# [end-define-prim]
