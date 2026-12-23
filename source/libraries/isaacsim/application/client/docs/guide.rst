.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-client-guide:

Build a desktop client
======================

Use the shared client to add a desktop window, panels, and viewport controls to your application. It
supplies an Electron shell that manages the host process. An ES-module renderer sends HTTP commands
and displays images, video, or native GPU frames. Your app supplies a manifest and renderer modules.
See :ref:`Isaac Sim Viewer <isaacsim-app-sim-viewer>` for a complete application. Its client sources
are in ``source/applications/apps/sim_viewer/client`` in a source checkout.

The client uses the routes, JSON shapes, and session model documented in the :ref:`host protocol
<isaacsim-application-host-protocol>`.

.. _isaacsim-application-client-sdk:

Public JavaScript SDK
---------------------

Import browser functions from ``@isaacsim/application/renderer``: ``startApp`` and ``startViewer``.
Its type exports include ``RendererManifest``, ``PanelDefinition``, ``PanelContext``,
``PanelServices``, ``LayoutNode``, ``RendererView``, and ``RendererViewState``. Panel callbacks receive
services through the panel context. Use ``@isaacsim/application/panels`` to mount a stage tree or
property inspector without the application shell. Use ``@isaacsim/application/services`` for
``HostClient`` and ``createSceneServices``, and ``@isaacsim/application/panels.css`` for standalone
panel styling. See :doc:`panels_and_layouts` for service ownership, state fields, and cleanup.
Import ``startMain`` and the ``MainManifest`` and ``HostLaunch`` types from
``@isaacsim/application/electron``. These are the supported application entry points; implementation
module paths are not package exports. The ``eslint.config.js`` and ``package.json`` exports are
development tooling, not SDK entry points.

The shared HTML shell maps the browser SDK package names to its installed SDK module in both HTTP and
Electron. Applications and examples use the same imports without bundling the framework or installing
npm dependencies at runtime. The npm package remains a private development workspace; the Python wheel
ships the built assets. The wheel also contains the build's TypeScript declaration files (``.d.ts``,
``.d.cts``). They are not runtime assets: browsers and Electron load only the JavaScript, and the
Python host does not serve them.

.. _isaacsim-application-client-writing-an-app:

Create the application entry points
-----------------------------------

A desktop application supplies two JavaScript entry points. The following files configure the host process and renderer.
Replace ``my_application.host`` with the importable Python module that starts your host:

1. ``main.cjs`` — ``require('@isaacsim/application/electron').startMain(manifest)``. The main
   manifest uses the SDK's ``MainManifest`` type:

   .. code-block:: js

      const path = require('node:path');
      const { startMain } = require('@isaacsim/application/electron');

      startMain({
        title: 'My App',
        rendererDir: path.join(__dirname, 'renderer'),
        rendererEntry: 'index.js',
        envPrefix: 'MY_APP',
        host: { command: 'python3', launcher: ['-m', 'my_application.host'] },
        menus: [{ label: 'File', items: [{ label: 'Open…', verb: 'browse', accelerator: 'CmdOrCtrl+O' }] }],
      });

   Omit ``host`` for an app that only attaches. Do not use Alt in accelerators. The shell reserves
   Alt for camera navigation.

2. In ``renderer/index.js``, use ``import { startApp } from '@isaacsim/application/renderer'``.
   The shared shell's import map resolves this package name.
   Call ``startApp`` with the renderer manifest.
   The ``RendererManifest`` type from the renderer SDK defines this manifest:

   .. code-block:: js

      import { startApp } from '@isaacsim/application/renderer';

      await startApp({
        id: 'my-app',
        title: 'My App',
        panels: ['toolbar', 'stage', 'property', 'content', 'viewports'],
      });

   Use the optional ``menus`` field for the in-page menu bar, ``commands`` for client-side
   actions, and ``routes`` for additional host routes.

.. _isaacsim-application-client-panels-and-workspaces:

Panels and workspaces
---------------------

Register custom panel modules in the renderer manifest's ``panels`` array alongside built-in names.
Each panel supplies ``id``, ``title``, and ``mount(container, services)``. The mount function can
return a cleanup function. The framework supports independent instances, split and tab layouts,
named workspaces, per-application persistence, and reset controls in both browser and Electron
clients.

See :doc:`Panels and layouts <panels_and_layouts>` for the registration contract, layout examples,
viewport behavior, and saved-layout format. The viewer's manifest demonstrates Editing and
Inspection workspaces.

.. _isaacsim-application-client-selection-and-transforms:

Select and transform prims
--------------------------

The transform toolbar starts in Selection mode. Translate has arrows and plane handles. Rotate has
rings. Scale has axis boxes and a center box for uniform scaling.

Translate and Rotate keep separate Local/World choices for the session, with Local as the initial
choice. Their icons show the active space. Scale uses Local space and is available while the
simulation is stopped. A tool or space change cancels an unfinished drag. The rotation overlay shows
the applied angle and a radius indicator.

Every tool supports rectangle selection when the renderer supplies it and the gesture starts away
from a gizmo handle. OVRTX and Vulkan support rectangle picks. OpenGL supports point picks only.

The inspector and transform controls use the same selection contract for one or many prims. Shared
scalar and vector properties show mixed values per component, and edits preserve each target's
untouched components.

For multiple selections, array property names stay visible with "Not visualized for multiple
selections" in place of their values. The client does not fetch or compare those arrays.
Single-selection arrays remain visible.

A single prim uses its origin as the pivot. Multiple prims use their combined bounds center, with
Local axes from the last selected prim. Translate moves the selection together. Rotate and Scale
also move members around that pivot. For unsupported selections, the client shows the host's
restriction. It does not partially manipulate the eligible members.

See :ref:`viewer controls <isaacsim-app-sim-viewer-controls>` for camera gestures, selection
modifiers, toolbar shortcuts, fine adjustment, and Stage-browser bindings.

.. _isaacsim-application-client-desktop-menus:

Desktop menus
-------------

On every desktop platform, the client draws File, View, and Help inside the application window, so
opening menus does not interrupt native GPU frame delivery. App commands and desktop shortcuts
remain available, including Quit, zoom, developer tools, and fullscreen.

Select **View > Toggle Menu Bar** to hide the entire top bar, including workspace controls. The app
remembers this preference across reloads and restarts. The desktop shell has actions to restore the
bar and focus its first menu. See the canonical controls reference for their accelerators. This
shared behavior applies to applications, example viewers, and benchmarks.
