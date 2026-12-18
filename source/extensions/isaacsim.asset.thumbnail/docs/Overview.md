# Overview

The isaacsim.asset.thumbnail extension generates thumbnails for USD assets with Isaac Sim's own RTX renderer, using
the SimReady thumbnail look: an orthographic three-quarter camera framed to the asset, a studio lighting rig, and a
dark, light, or transparent background. It is the runtime behind the Thumbnail Generator window and the URDF/MJCF
importer thumbnail option, and it can be scripted directly.

## Key Components

### Thumbnail pipeline

The extension owns the renderer-independent pipeline and the Isaac Sim host adapters below. {func}`generate_thumbnail <isaacsim.asset.thumbnail.generate_thumbnail>`
renders an asset through a local stub that brings in only its default prim, checks the image for a visible asset,
retries once with the asset's own lights kept when the asset has lights, and writes the PNG only on success.
Set `ThumbnailRequest.validate_image=False` to write the captured image without visibility checks or lighting retries
when users assess an interactive preview. Automated and importer requests validate by default.
Thumbnails are written to `<asset folder>/.thumbs/<width>x<height>/<file>.png`, with `_light` or `_transparent`
appended for those backgrounds.

### Isaac Sim host

- {func}`capture_main_context <isaacsim.asset.thumbnail.capture_main_context>` renders a camera of the main
  stage into an offscreen texture at the requested size. Render mode, synchronous material loading and the viewport
  grid are switched only for the capture and then restored.
- {class}`ReviewStageCapture <isaacsim.asset.thumbnail.ReviewStageCapture>` opens a review stage as the main
  stage and captures it. Because it replaces the main stage, it is meant for the worker, scripts and tests, and it
  refuses to discard unsaved changes.
- {func}`run_in_worker <isaacsim.asset.thumbnail.run_in_worker>` runs requests in a headless Isaac Sim process,
  so the calling app's stage, viewport and settings are untouched.

### Settings

- `exts."isaacsim.asset.thumbnail".worker_python`: Isaac Sim Python launcher used to start the worker. Empty uses the
  launcher beside the running app.

## Example

Generate a thumbnail without touching the open stage:

```python
import asyncio
from pathlib import Path

from isaacsim.asset.thumbnail import Background, Resolution, ThumbnailRequest, run_in_worker

request = ThumbnailRequest(
    Path("/data/robots/my_robot.usd"), resolution=Resolution(512, 512), background=Background.LIGHT
)


async def generate() -> None:
    result = (await run_in_worker([request]))[0]
    print(result.status, result.output_path, result.message)


asyncio.ensure_future(generate())
```

## Requirements

Thumbnails need the `simready-thumbnail` package, which this extension bundles without its OVRTX dependencies;
Isaac Sim itself does the rendering. Assets must be local USD files with a default prim.

## User guide

In the Isaac Sim documentation, open **Robot Setup > Thumbnail Generator**.
The {external+isaac-sim-user-guide:doc}`Thumbnail Generator guide <robot_setup/thumbnail_generator>`
covers the interactive workflow, saved looks, importer integration, output naming, and Python batch examples.
