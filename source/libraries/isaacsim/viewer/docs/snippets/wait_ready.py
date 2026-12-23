# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Hold physics until the Electron viewer draws, step until done, then keep the scene navigable until closed."""

# doc-snippet: requires=cuda,display

import threading
import time
from collections.abc import Iterator

from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.simulation import PythonParticipant, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

physics_steps = []
steps_when_done = 0
done = False


def physics(view: ISimulationView) -> Iterator[None]:
    """Stand in for a physics participant: record the simulation time of each activation."""
    while True:
        physics_steps.append(physics_participant.activation.time)
        yield


def finish_then_close_window() -> None:
    """Stand in for the application and the user: finish after physics ran a while, then close the window."""
    global done, steps_when_done
    deadline = time.monotonic() + 120
    while len(physics_steps) < 30 and time.monotonic() < deadline:
        time.sleep(0.01)
    done = True
    steps_when_done = len(physics_steps)
    time.sleep(0.5)  # hold_until_closed keeps stepping, with physics suspended.
    # Viewer.close() must run on the viewer's own thread, so close the Electron process as the user would.
    viewer._desktop.close()


context = make_local_context()
context.create()
Cube.define(context, "/Cube", sizes=1.0)
camera = CameraSensor.define(context, "/Camera", product_paths=["/Product"], provider=RENDERER_ID).get_cameras()
camera.set_fields_of_view([60.0])
camera.set_local_poses(translations=[0.0, 0.0, 7.0], orientations=[0.0, 0.0, 0.0, 1.0])
context.finalize()
config = RendererConfig()
config.provider_config = GlConfig()
config.render_products = ["/Product"]
config.gpu_presentation = True
renderer = make_renderer(config)
physics_participant = PythonParticipant(physics)
simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
simulation.create()
viewport = Viewport(RenderProductSource(context, "/Product"), navigation=CameraNavigation(path="/Camera"))
viewer = Viewer(viewport, ViewerConfig()).start()
simulation.attach_participant("viewer_control", viewer.control, position=1)
simulation.attach_participant("physics", physics_participant, position=2)
simulation.attach_participant("renderer", renderer, position=3)
threading.Thread(target=finish_then_close_window, daemon=True).start()

# [start-wait-ready]
from isaacsim.simulation import Period, RationalRate

period = Period(RationalRate(60))
viewer.wait_until_ready(simulation, suspend=("physics",))
while viewer.alive and not done:
    now = simulation.current_time
    simulation.step(period.time_at(period.index_at_or_after(now)) + 1 - now)
viewer.hold_until_closed(simulation, suspend=("physics",))
# [end-wait-ready]

assert viewer.ready and not viewer.alive
assert steps_when_done >= 30, "Physics did not resume after the viewer became ready"
assert len(physics_steps) <= steps_when_done + 1, "Physics ran while hold_until_closed suspended it"
viewer.close()
viewport.close()
simulation.close()
renderer.close()
context.close()
