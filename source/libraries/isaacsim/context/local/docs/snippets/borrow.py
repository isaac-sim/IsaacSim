# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Borrow an OVStage stage that a UsdContext owns, then detach from it."""

# [start-borrow]
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context

owner = make_usd_context(Backend.OVSTAGE)
owner.create()
context = make_local_context(owner.stage_id, Backend.OVSTAGE)
assert context.is_simulating
context.close()  # Detaches; owner's stage stays open.
# [end-borrow]

# The borrowing context detached and left the simulation phase, while the owner can still use its stage.
assert not context.is_simulating
owner.define_prim("/World", "Xform")
assert owner.read("/", "usd-children")[0] == ["/World"]
owner.close()
