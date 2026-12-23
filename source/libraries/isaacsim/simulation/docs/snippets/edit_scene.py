# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Clone and remove a runtime subtree from an application view while the simulation plays."""

from __future__ import annotations

from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import RationalRate, SimulationViewContext, StatusError, make_simulation

stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string("""#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Scope "Templates" {
    def Camera "Camera" {
        def Xform "Mount" {}
    }
}
""")
with make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("editor", position=1)
    editor = simulation.bind_view(SimulationViewContext("editor", rate=RationalRate(60)))
    simulation.play()

    # [start-edit]
    editor.step()
    editor.clone_prim("/Templates/Camera", ["/ViewportCamera"])
    editor.step()
    cloned = editor.read("/ViewportCamera/Mount", "usd-prim-type")  # The cloned subtree is visible here.
    editor.remove_prim("/ViewportCamera")  # Includes every descendant.
    editor.step()  # The subtree is gone.
    # [end-edit]

    assert "Xform" in cloned, cloned
    try:
        editor.read("/ViewportCamera/Mount", "usd-prim-type")
    except StatusError:
        pass
    else:
        raise AssertionError("The removed subtree is still visible")
    simulation.stop()
stage.close()
