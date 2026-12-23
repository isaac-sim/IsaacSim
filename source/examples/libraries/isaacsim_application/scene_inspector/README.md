<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Wire a stage tree and property inspector to a viewer

Open two cubes in a viewport beside a custom panel containing a stage tree and property inspector.
Under `/World`, select `BlueCube` or `OrangeCube`. The inspector follows that selection.
Read each cube's `size` and translation, and move the camera to view the scene. Property values and
visibility are read-only. The scene has no physics participant.

## How the components connect

`renderer/index.js` imports `mountStagePanel` and `mountPropertyPanel` from the public
`@isaacsim/application/panels` entry point. It registers one custom panel with `startApp`, alongside
the built-in viewport. Its mount function passes the same `selection`, `state`, and `errors` to both
components. It also passes `stage` to the tree and `properties` to the inspector. The viewer owns
the host connection and state polling; the example does not create another session.

The shared `selection` connects the tree, inspector, and viewport. Each component has its own
container. The panel's abort signal cancels its reads, `isVisible` pauses hidden live inspection,
and the returned cleanup closes both components. The shared shell already loads their scoped styles.

`main.py` uses `AppHost` and `World` for hierarchy and property reads. `attach_viewports` supplies
rendering, camera navigation, and picking; `attach_inspection` supplies live property snapshots.
The host disables stage and content writes. The example does not attach authoring, transform
manipulation, or editing overlays. The smaller `Viewer` wrapper supplies viewport services only,
so this example uses `AppHost`. `scene.usda` contains the cubes and a private camera/product template.

## Run and reuse

The example needs Python 3.12, the libraries listed in `isaacsim.toml`, and a GPU supported by OpenGL.
By default it opens Electron. Use `--browser` to print a local browser URL, or `--seconds 10` to
limit the run. Otherwise, close the desktop window or press Ctrl+C. The printed browser URL carries
the session launch credential.

Copy `main.py`, `scene.usda`, and the `renderer` directory together to use this layout in another
application. The installed application package supplies the shared HTML shell and JavaScript SDK;
no npm installation or JavaScript build step is necessary. Keep one shared selection for panels that
follow the same objects. Live inspectors with independent selections currently need separate host
sessions because each session has one live inspection request.
