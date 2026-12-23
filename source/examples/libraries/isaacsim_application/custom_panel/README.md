<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Add a custom viewer panel

Open a cube viewport next to an HTML panel that the application owns. **Increment** changes a Python
counter. **Reset** clears it. **Say hello** shows a message from Python. The controls inherit the
viewer's styles.

`main.py` creates the scene and the viewer, selects a split layout, and registers two HTTP routes
on `viewer.router`. The read route requires `Access.SESSION`, and the action route requires
`Access.COMMAND`. Button requests enter a bounded queue. The example loop applies them and publishes
the counter state. `renderer/index.js` defines the panel, posts actions, and polls the state every
250 ms. When you close the panel, it cancels its requests, listeners, and polling.

`Router.add()` defaults to public access, and a secret launch URL does not protect public routes.
Observer and operator sessions can connect without the launch token, so this counter lets operators
press its buttons. To limit an action to constructor rights established by the token, use
`Access.AUTHOR`.

## Options

To serve the viewer without Electron, use `--browser` and open the printed URL. Treat this URL as a
local access credential. To limit a run, use `--seconds 10`. Otherwise, close the window or press
Ctrl+C to stop. The example prints `Custom panel viewer ready.` when the viewer starts.

## Use in your Python application

Install the `isaacsim-viewer[lite-gl]` wheel and its dependencies in Python 3.12. This also installs
the application host, client, and Electron runtime used by this example. Copy this
example's `main.py` and `renderer/index.js` into your own directory, preserving this layout:

```text
my_app/
  main.py
  renderer/
    index.js
```

The JavaScript imports the public SDK by name:

```js
import { startViewer } from '@isaacsim/application/renderer';
```

`ViewerConfig(renderer=...)` serves your directory with the installed wheel's shared HTML shell.
The shell's import map resolves the package name. `startViewer` reads the panels and layout that
Python selects and registers your JavaScript panel definitions. Open the URL that Python prints so
that the shell loads the import map; opening `index.js` directly or from a separate HTML page does
not provide it. Desktop mode loads the same JavaScript in Electron.

Your application needs no `package.json`, `node_modules`, npm install, JavaScript build, UI
library, or extracted SDK. The installed package supplies the framework assets.
