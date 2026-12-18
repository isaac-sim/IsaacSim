# Overview

The isaacsim.asset.thumbnail.ui extension adds the **Thumbnail Generator** window (Tools > Robotics > Asset Editors)
for creating thumbnails of USD assets with the SimReady thumbnail look, rendered by Isaac Sim. It is built on
`isaacsim.asset.thumbnail`.

## Functionality

- **Generate** renders the selected asset in a background, headless Isaac Sim process. The open stage, viewport and
  render settings are not changed. Choose the resolution (any size, non-square allowed), background (dark, light or
  transparent), fill, whether to keep the asset's own lights, and an optional saved look.
- **Thumbnail Studio** opens the thumbnail scene in the viewport, through the thumbnail camera, at the thumbnail's
  resolution and aspect ratio and without the grid or axis guides, so the viewport frames exactly what is captured.
  Move or retune the lights and orbit the camera, then **Capture** to write exactly what the viewport shows.
  **Save Look** writes the lights and camera angle as a setup layer that later thumbnails can reuse through the Look
  field. **Close** reopens the stage that was open before and restores the viewport's camera, resolution and guides;
  you are asked to save unsaved changes before the studio opens. If you have opened another scene, Close preserves
  that scene and its unsaved edits.

Thumbnails are written beside the asset as `.thumbs/<width>x<height>/<file>.png`, with `_light` or `_transparent`
appended for those backgrounds. Generate and Capture write the rendered image and show its preview so you can assess
the framing and lighting. Interactive captures do not reject empty images or retry with different lighting.

The Python API is available from {class}`ThumbnailStudio <isaacsim.asset.thumbnail.ui.ThumbnailStudio>` for scripted
studio sessions.

## User guide

In the Isaac Sim documentation, open **Robot Setup > Thumbnail Generator**.
The {external+isaac-sim-user-guide:doc}`Thumbnail Generator guide <robot_setup/thumbnail_generator>`
covers the interactive workflow, saved looks, importer integration, output naming, and Python batch examples.
