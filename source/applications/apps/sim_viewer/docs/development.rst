.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-app-sim-viewer-development:

Develop Isaac Sim Viewer
========================

The viewer combines the shared application host and client libraries with its own scenes, menus,
and launch settings. This guide describes its source layout, builds, and tests. Run the commands
from the repository root.

.. _isaacsim-app-sim-viewer-development-code:

Find the application code
-------------------------

The application source is in ``source/applications/apps/sim_viewer``:

* ``host/host.py`` starts the host. In ``host/sim_viewer``, ``cli.py`` parses the command line,
  ``desktop.py`` starts Electron before the simulation libraries load, ``scene.py`` builds the root
  layer and opens the world with physics and renderers, and ``app.py`` creates the ``AppHost``.
* ``host/scenes`` contains the local sample scenes.
* ``client/main.cts`` and ``client/main-manifest.cts`` are the Electron entry point and its
  manifest: window title, host launch, and native menus.
* ``client/renderer/manifest.ts`` selects the shared panels and defines the **Editing** and
  **Inspection** workspaces. ``client/renderer/menus.ts`` defines the menus once. The page menu
  omits the accelerators, and ``client/tests/menu-parity.test.ts`` makes sure that both menus offer
  the same commands.
* ``isaacsim.toml`` registers ``applications.sim_viewer`` with the examples runner for builds,
  launches, and tests. The CLI catalog includes this application for downloads and workspace builds.

The :ref:`application library <isaacsim-application-development>` handles HTTP requests and
starts and stops the desktop client. The client displays the frames and panels that the
library provides. The viewer uses the shared
:ref:`host authoring protocol <isaacsim-application-host-authoring-commands>` and
:ref:`scene authoring library <isaacsim-viewports-authoring>`.

.. _isaacsim-app-sim-viewer-development-client-build:

Build and check the client
--------------------------

.. code-block:: bash

   ./build.sh libraries -r                                       # build the host libraries and runtime
   ./tools/pixi.sh run --locked -e build-driver clients-start  # build the clients and open the desktop viewer
   ./tools/pixi.sh run --locked -e build-driver clients-check  # build the clients and run all client checks

``client/build.mjs`` type-checks the renderer and Electron sources, then writes ``client/dist``.
The Python launchers serve ``client/dist/renderer`` and start ``client/dist/main.cjs``.

In a source checkout, ``npm run build:clients`` builds the framework and then the viewer through
the repository npm workspace. The Pixi client tasks install dependencies and build before they start
the client or run tests. When the examples runner builds the viewer, it generates
``client/package.json`` from ``npm_packages`` in ``isaacsim.toml``, installs those packages, and
runs ``client/build.mjs``. The runner supplies the pinned Node release through Pixi, downloading
Pixi when ``PIXI_EXE`` is unset.
With installed wheels, the generated manifest also links the ``@isaacsim/application`` package from
the ``isaacsim_application`` wheel.

To configure a direct Electron launch, use the environment variables in
:ref:`isaacsim-app-sim-viewer-environment`.

.. _isaacsim-app-sim-viewer-development-tests:

Run the application tests
-------------------------

``./isaacsim-cli.sh test applications.sim_viewer`` runs these tests from
``isaacsim.toml``:

* ``self_test`` runs ``--self-test``. It opens the sample scene without a window, reads a rendered
  frame and an OVRTX pick over HTTP, and prints ``SIM_VIEWER_SELF_TEST_PASSED``.
* ``self_test_lite_gl`` runs the same frame check with ``--renderer lite.gl``, without a pick.
* ``headless`` serves the browser client for five seconds without a window.
* ``suites`` runs ``host/run_suites.py``, the viewer's pytest suite in ``host/tests``. It covers
  command-line parsing, scene metadata, desktop startup, and end-to-end host behavior: frames,
  picks, edits, Play/Pause/Step, multiple clients and panes, scene switches, renderer switches, and
  native presentation.

.. _isaacsim-app-sim-viewer-development-browser-tests:

Test the viewer in a browser
----------------------------

The browser tests in ``client/tests/browser`` use a real host, renderer, and sample scene. They do
not mock pick responses, and they fail if one of these is missing.

After you build the libraries, prepare the viewer's dependencies as shown in :ref:`Open a scene
<isaacsim-app-sim-viewer-open-scene>`. Complete the shared :ref:`test browser setup
<isaacsim-application-client-browser-setup>`. On Linux with an RTX-capable GPU, run the suite
from the repository root with a temporary host:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-test-browser-viewer --managed

The task builds the viewer once. For each test file, it starts OVRTX on a free loopback port
with a writable copy of the falling cube scene, connects Chromium and closes the host after
the test. It stops on the first failed file and removes the temporary workspace. The first frame
can take several minutes while the renderer compiles shaders.
If a test fails while its page is available, look in ``_build/viewer-browser/`` for a screenshot.

To manage the host yourself, start a dedicated instance with the default sample scene:

.. code-block:: bash

   ./isaacsim-cli.sh run applications.sim_viewer -- \
       --ui-backend web --renderer full.rtx --presentation http --content-writes --port 0

In another terminal, set ``SIM_VIEWER_TEST_URL`` to the complete ``client`` URL that the host
prints, including its token. Then run the tests:

.. code-block:: bash

   SIM_VIEWER_TEST_URL='<client URL>' ./tools/pixi.sh run --locked -e build-driver clients-test-browser-viewer

Stop the dedicated host after the tests.

``picking.test.ts``
   Needs OVRTX. It frames ``/World/Cube``, then clicks the cube and empty space on the displayed
   canvas, while paused and while playing. It checks the pick response, the stage selection, the
   property pane, and the orange outlines in the delivered pixels. It also checks that paused picks
   keep simulation time and that selection stays after a reset of the same scene.

``editing.test.ts``
   Checks authored transforms, local and world movement of a rotated cube, scene saves, viewport
   tool shortcuts, and attached-camera updates. To run it with OpenGL, start a host with
   ``--renderer lite.gl``, run
   ``./tools/pixi.sh run --locked -e build-driver clients-build``, and then run only
   ``node --test source/applications/apps/sim_viewer/client/tests/browser/editing.test.ts``. Set
   ``SIM_VIEWER_TEST_ELECTRON=1`` to run it in Electron.

``lifecycle.test.ts``
   Checks that Stop resets the world before Play restarts it. It also pauses, switches between
   bundled scenes, changes the selection, and reconnects. Run it against each renderer and
   presentation mode. Set
   ``SIM_VIEWER_TEST_PRESENTATION=webrtc`` to make it fail if video does not recover after scene
   changes and reconnects.

To test decoded-image pixels, use ``--presentation http``. With ``auto``, the client can select
native textures.

.. _isaacsim-app-sim-viewer-development-bindings:

Change input bindings
---------------------

:doc:`controls` is the canonical binding reference. When you change a binding, update
``CONTROLS.md`` and the input tests together.

The bindings follow the Kit defaults in ``omni.kit.manipulator.camera``
(``get_default_bindings()``) and ``omni.kit.manipulator.selection``
(``_SelectionGesture._get_selection_mode()``). The client adds Cmd as a selection alias, keeps its
flight speed and the Q/E vertical aliases, and uses list selection conventions in the Stage
browser.

The shared client in ``source/libraries/isaacsim/application/client`` implements the bindings:

* ``renderer/panes/viewport-camera.ts``: camera gestures and flight keys.
* ``renderer/panes/viewport-selection.ts``: selection modifiers.
* ``renderer/panes/viewports.ts``: keyboard routing to the focused viewport.
* ``renderer/panes/transform-tools.ts`` and ``renderer/panes/viewport-transform.ts``: transform
  tools and gizmo drags.
* ``electron/app-manifest.cts``: desktop accelerators. The viewer adds its own in
  ``client/renderer/menus.ts``.
