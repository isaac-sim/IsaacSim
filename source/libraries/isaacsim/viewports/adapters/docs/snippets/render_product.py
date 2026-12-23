# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author a camera with a RenderProduct and wrap the product in a viewport."""

from isaacsim.context.local import make_local_context

context = make_local_context()
context.create()

# [start-render-product]
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.rendering.lite.gl import RENDERER_ID
from isaacsim.viewports.adapters import RenderProductSource, Viewport

# Before context.finalize(): a camera and its product /Viewer/Camera/RenderProduct, with an LdrColor output.
camera = CameraSensor.define(context, "/Viewer/Camera", provider=RENDERER_ID)
camera.get_render_products().set_resolutions([1280, 720])
camera.get_cameras().set_fields_of_view([60.0])  # a wide view; the USD default lens is a 50 mm telephoto

viewport = Viewport(RenderProductSource(context, "/Viewer/Camera/RenderProduct"))
# [end-render-product]

assert viewport.source.render_vars == ("/Viewer/Camera/RenderProduct/LdrColor",)
assert viewport.source.render_var == "/Viewer/Camera/RenderProduct/LdrColor"
assert viewport.source_id == "/Viewer/Camera/RenderProduct/LdrColor", "source_id defaults to the RenderVar path"
viewport.close()
context.close()
