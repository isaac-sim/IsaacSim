# Overview

The omni.kit.render.outputs extension displays an authored `UsdRender.Product` in the viewport. Pick a render product and
one of its connected RenderVars from the viewport camera menu's **Products** submenu, and the viewport shows that output
through the product's own camera and resolution. Use it to inspect sensor outputs, Sensor Processing Graph (SPG) results
such as NuRec runtime Physically-Plausible Image Signal Processing (PPISP), and depth sensor outputs.

The extension is not enabled by default. Enable **Render Outputs** in **Window > Extensions**, or start the app with
`--enable omni.kit.render.outputs`. For a walkthrough, see {ref}`isaacsim_sensors_camera_view_render_outputs`.

## Functionality

- **Products submenu**: lists the stage's authored render products and the RenderVars connected through each product's
  `orderedVars`. **Return to camera view** restores the previous viewport camera, resolution, and fit-to-window mode.
  Picking another camera, or re-enabling fit-to-window, also returns to camera view.
- **Authored data is preserved**: the viewport renders a hidden session-layer render product under
  `/Render/OmniverseKit/RenderOutputs` that references the authored product, so the renderer never writes to the
  authored product. Edits to the authored product's camera, resolution, or connected RenderVars update the viewport.
- **Display formats**: RGBA8 outputs display as authored. Other texture formats, such as HDR color or float depth, display
  without conversion, and an output the renderer does not produce falls back to color. Both cases are reported in the
  **Products** submenu and by {func}`get_render_output_status <omni.kit.render.outputs.get_render_output_status>`.
- **Multi-tick rendering**: when `/rtx/hydra/supportMultiTickRate` is enabled, the extension retires the previously
  displayed product from sensor scheduling whenever the selection changes.
- **Settings**: `exts."omni.kit.render.outputs".labelCameraMenu` shows `Product/RenderVar` on the camera menu button
  while an output is displayed.

The Python API mirrors the menu:

- {func}`set_render_output <omni.kit.render.outputs.set_render_output>` displays a RenderVar of a render product.
- {func}`clear_render_output <omni.kit.render.outputs.clear_render_output>` returns to camera view.
- {func}`get_render_output <omni.kit.render.outputs.get_render_output>` returns the displayed product and RenderVar.
- {func}`get_render_output_status <omni.kit.render.outputs.get_render_output_status>` explains why an output is not
  displayed as authored.

```python
from omni.kit.render.outputs import clear_render_output, get_render_output_status, set_render_output
from omni.kit.viewport.utility import get_active_viewport

viewport = get_active_viewport()
set_render_output(viewport, "/Render/front_stereo_camera_left", "/Render/front_stereo_camera_left/LdrColor")
print(get_render_output_status(viewport))  # Empty when the output displays as authored.
clear_render_output(viewport)
```

`set_render_output` raises `ValueError` for a selection it cannot display, such as a RenderVar that is not connected to
the product, and leaves the current view unchanged.

## Limitations

- Undoing a camera selection does not restore the output that was displayed.
- Selecting the camera that the product already uses does not return to camera view; use **Return to camera view**.
- Navigating the viewport while an output is displayed moves the camera that the product references.
