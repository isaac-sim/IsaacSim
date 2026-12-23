# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build local contexts over stages that another owner opened."""

from __future__ import annotations

import argparse

from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context

SCENE = """#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Xform "World" {
    def Cube "Cube" {
    }
}
"""
PRIMS = ["/World/Cube", "/World/Sphere"]


def main() -> dict[str, list[str]]:
    """Borrow an OpenUSD stage for authoring, then an OVStage stage for simulation.

    Returns:
        Prim types of ``PRIMS`` that the context reads after ``finalize()``, and that each owner reads after the
        contexts that borrowed its stage closed.
    """
    # An editor opens an OpenUSD stage and keeps owning it.
    editor = make_usd_context(Backend.OPENUSD)
    editor.create_from_string(SCENE)

    # A borrowed OpenUSD stage starts the authoring phase; the context authors the editor's stage in place.
    context = make_local_context(editor.stage_id, Backend.OPENUSD)
    context.define_prim("/World/Sphere", "Sphere")
    print(f"editor reads {editor.read(PRIMS, 'usd-prim-type')} while the context authors")

    # `finalize()` loads the authored stage into an OVStage stage that the context owns,
    # and detaches the editor's stage instead of closing it.
    context.finalize()
    finalized = context.read(PRIMS, "usd-prim-type")
    owned = context.stage_pointer != editor.stage_pointer
    print(f"context simulating={context.is_simulating}, own stage={owned}, reads {finalized}")
    context.close()
    authored = editor.read(PRIMS, "usd-prim-type")
    print(f"editor still reads {authored}")

    # A runtime that already simulates an OVStage stage shares it; a borrowed OVStage stage starts simulating.
    runtime = make_usd_context(Backend.OVSTAGE)
    runtime.create_from_string(SCENE)
    context = make_local_context(runtime.stage_id, Backend.OVSTAGE)
    print(f"shared stage simulating={context.is_simulating}, same stage={context.stage_id == runtime.stage_id}")
    context.define_prim("/World/Sphere", "Sphere")
    # `close()` only detaches the borrowed stage; the runtime keeps it open and sees the context's changes.
    context.close()
    shared = runtime.read(PRIMS, "usd-prim-type")
    print(f"runtime still reads {shared}")

    runtime.close()
    editor.close()
    return {"finalized": finalized, "editor": authored, "runtime": shared}


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
