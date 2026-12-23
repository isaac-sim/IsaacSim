.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-client-development:

Develop the application client
==============================

This guide describes the shared client's build, tests, runtime compatibility, and source layout. Run
the commands below from the repository root. The pinned Pixi ``build-driver`` environment supplies
Node and npm. These tools are not necessary for installed-wheel users.

.. _isaacsim-application-client-npm-setup:

Install workspace dependencies
------------------------------

Use the pinned Node environment to install the dependencies recorded in the repository lockfile:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-install

Use this setup for the client and runtime npm workspaces and for application development.

.. _isaacsim-application-client-developing:

Build and run the checks
------------------------

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-build
   ./tools/pixi.sh run --locked -e build-driver clients-check

``clients-build`` installs dependencies and builds the shared client. Then it builds the viewer
client against the shared client.
``clients-check`` also checks test types, runs unit and build tests, and checks lint and formatting.
It installs and builds once for the whole sequence.

During development, use these more specific tasks:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-test   # build, check test types, run unit tests
   ./tools/pixi.sh run --locked -e build-driver clients-lint
   ./tools/pixi.sh run --locked -e build-driver clients-typecheck   # production types; no emitted assets

An Electron executable and a running host are not necessary for unit tests. Pixi controls the task
order. npm scripts do individual operations. They do not install dependencies or rebuild
implicitly. For a prepared build, ``npm run test:clients`` runs only tests and
``npm run typecheck:client-tests`` checks only test types.

Both ``npm test`` and ``npm run test:browser`` verify that ``dist`` matches the sources and build
configuration. If output is missing, out of date, or modified, run ``npm run build:clients`` before
you try again. The examples runner also uses source and output fingerprints to reject builds that
are out of date.

.. _isaacsim-application-client-browser-tests:

Test browser layouts
--------------------

.. _isaacsim-application-client-browser-setup:

Prepare the test browser
~~~~~~~~~~~~~~~~~~~~~~~~

Complete the :ref:`npm dependency setup <isaacsim-application-client-npm-setup>`. Then install
Chromium through the Playwright executable in the framework workspace. Both client workspaces use
the same pinned Playwright version. Run this command from the repository root:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver npm exec -w @isaacsim/application -- playwright install chromium

.. _isaacsim-application-client-browser-run:

Run framework tests
~~~~~~~~~~~~~~~~~~~

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-test-browser-framework

These tests build the client. They check layout persistence, instance cleanup, and viewport
visibility in Chromium.

To run only the independent stage/property panel test, prepare Chromium as above and build the
client first. This test mounts two service contexts and checks selection, edits, scrolling, and cleanup:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver clients-build
   ./tools/pixi.sh run --locked -e build-driver -- node --test \
     source/libraries/isaacsim/application/client/tests/browser/independent-panels.test.ts

Launch a desktop client
-----------------------

Prepare the Electron runtime. Then build the viewer and launch it:

.. code-block:: bash

   ./build.sh libraries -r
   ./tools/pixi.sh run --locked -e build-driver clients-start

The launcher finds Electron in ``.pixi/envs/build-driver/electron``. Set ``ISAACSIM_ELECTRON_DIST``
to select another distribution. For a custom app or a runtime test, use ``electron/launch.cjs`` from
the pinned Node environment:

.. code-block:: bash

   node source/libraries/isaacsim/application/client/dist/electron/launch.cjs /path/to/my-app/main.cjs

The Python desktop API and the ``clients-start`` task use this launcher too. It configures graphics
and monitors Electron and its host processes. If GPU teardown does not finish, the launcher applies
a shutdown deadline. A direct Electron launch bypasses this lifecycle and is not supported.

For Linux native texture presentation, use the :ref:`runtime bridge build instructions
<isaacsim-application-runtime-development>`. HTTP and WebRTC remain available with native texture
transport disabled.

A browser host must serve the same shell and ``app/`` layout as the Electron shell. The ``?entry=``
parameter selects the app's renderer entry module.

.. _isaacsim-application-client-typescript-builds:

Understand the build outputs
----------------------------

Production renderer and Electron modules use ``.ts`` and ``.cts``. Runtime import URLs use the
emitted ``.js`` and ``.cjs`` extensions. The build rejects untyped JavaScript implementation files.

``build:clients`` first runs ``tsc --noEmit`` for every renderer and Electron project. It then uses
``tsc --build --noCheck`` to emit those validated sources in project-reference order. A helper
copies assets, bundles the preload, and publishes the staged output only after success. Tests,
Electron, the HTTP host, and Python wheel staging share the generated ``dist`` resources.

Shared compiler settings live in ``tools/typescript/``. Each client defines its source files,
project references, output paths, and source maps with embedded source text. Renderer projects use
browser globals. Electron projects use Node and Electron types.

When npm dependencies are missing or the manifests change, the CMake build for the application
library installs them. The build then uses them again. For unrelated library targets, npm is not
necessary. Installed wheels already contain the compiled assets. An npm installation is not
necessary at runtime.

Runtime and type compatibility
------------------------------

Pixi's Node 26 runs build tools and tests. Electron 44 embeds Node 24. The ``@types/node`` package
and the preload's ``node24`` target match the embedded runtime. Tests use this same API baseline
even though they run on Node 26.

npm supplies TypeScript tools and Electron declarations. The pinned Electron npm package matches the
runtime supplied by Pixi. Electron 44 has no postinstall binary download, but its npm launcher can
download a binary on first use. Use the repository launchers to select the prepared runtime.

Production and test projects use strict TypeScript, exact optional properties, checked indexed
access, explicit return paths, and switch fallthrough detection. Optional fields represent protocol
variants or optional caller inputs.

``ApplicationStore``, ``HostClient``, ``WorldStateClient``, ``PanelRegistry``, and ``ViewportStream`` are
concrete classes with factory and module APIs. Renderer manifests are checked against
``RendererManifest``.

Test compilation and formatting
-------------------------------

Typed unit tests, fixtures, and Playwright tests have separate ``tsconfig.tests.json`` projects with
``noEmit``. They use emitted declarations in ``dist``, so build the production code before you check
test types. Missing declarations are errors. Tests do not fall back to production source files.
``clients-test`` and ``clients-check`` enforce this order.

Node runs ``.test.ts`` files with native type stripping. Compiler bootstrap scripts and tests with
synthetic Electron or DOM harnesses use ``.mjs``. Unit-test commands find both extensions.
Malformed-input tests use ``@ts-expect-error`` directives to check runtime validation. The
directives also keep the expected compile-time rejection.

TypeScript and CTS sources use the pinned workspace Prettier version: two spaces, single quotes, and
120-column wrapping. The formatter excludes generated assets. Use the first command to format the
sources and the second command to check them:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver npm run format:clients
   ./tools/pixi.sh run --locked -e build-driver npm run format:check:clients

.. _isaacsim-application-client-what-it-provides:

Source organization
-------------------

Paths in this section are relative to ``source/libraries/isaacsim/application/client``.

**Main process** (``electron/*.cts``, compiled to ``dist/electron/*.cjs``)

+-----------------------------------------------------+-----------------------------------------------------+
| File                                                | Role                                                |
+=====================================================+=====================================================+
| ``main.cts``                                        | ``startMain(manifest)`` starts the app host.        |
|                                                     | It passes a new launch token in                     |
|                                                     | ``ISAACSIM_APP_TOKEN`` and waits for                |
|                                                     | ``SERVICE_READY``. Alternatively, it attaches to    |
|                                                     | ``<PREFIX>_ATTACH_URL`` with                        |
|                                                     | ``<PREFIX>_ATTACH_TOKEN``. It serves the renderer   |
|                                                     | over ``app://`` and supplies application menus.     |
|                                                     | At quit, it stops the host process group.           |
+-----------------------------------------------------+-----------------------------------------------------+
| ``app-manifest.cts``                                | Validates the main-process manifest and builds the  |
|                                                     | shared desktop menu template from it.               |
+-----------------------------------------------------+-----------------------------------------------------+
| ``host-args.cts``                                   | The host argv: the app's launcher, then             |
|                                                     | ``--serve --port N --ui-backend web``, then the     |
|                                                     | app's extra arguments.                              |
+-----------------------------------------------------+-----------------------------------------------------+
| ``shutdown.cts``, ``host-teardown.cts``,            | Immediate window dismissal, bounded process         |
| ``startup-phase.cts``                               | cleanup, and startup-phase labels parsed from host  |
|                                                     | output.                                             |
+-----------------------------------------------------+-----------------------------------------------------+
| ``preload.cts``, ``preload-contract.cts``,          | The narrow ``window.simHost`` bridge and the        |
| ``main-process-contract.cts``                       | isolated ``BrowserWindow`` contract.                |
+-----------------------------------------------------+-----------------------------------------------------+

**Renderer** (``renderer/*.ts``, compiled to ``dist/renderer/*.js``)

- ``app.ts`` — ``startApp(manifest)``: session lifecycle, ``/state`` poll loop, dock layout, and the
  panes the manifest enables.
- ``host-client.ts`` — one HTTP connection, session, and simulation discovery cache.
- ``scene-services.ts`` — per-connection stage queries, property inspection, ordered edits, and
  receipt recovery. It uses ``worldstate-client.ts`` for simulation values and host extensions for
  metadata and inspection demand.
- ``panel-services.ts`` — named service contracts for stage and property panels. ``panels.ts``
  exposes standalone mounts; ``services.ts`` exposes the host-backed adapters without the shell.
- ``api.ts`` — the shared application's connection and extension routes, with compatibility
  delegates to scene services. ``panes/framed-images.ts`` reads the image stream. Apps add host
  routes with ``registerRoutes({name: {path, method, session}})`` and call them with ``call(name, …)``.
- ``worldstate-client.ts`` — ``WorldStateClient`` and its operation types for the supported OV Sim
  Data API read/write subset. ``worldstate.ts`` owns packed wire types and exact-value JSON encoding.
- ``services.worldState`` — a shared simulation data client for panels, with exact numeric values,
  timestamped snapshots, cancellation, and bounded reset retries. See :doc:`Reading data
  <data_client>`.
- ``commands.ts`` — ``register(verb, handler)`` for client-side verbs. ``dispatch(verb)`` runs a
  registered handler or submits the verb to the host.
- ``render-modes.ts`` — labels and menu keys for the render modes the host offers, read by the
  viewport and the status bar.
- ``state.ts``, ``selection.ts``, ``dock*.ts``, ``layout.ts``, ``storage.ts``, ``poll-policy.ts``,
  ``session-retry.ts``, ``host-bridge.ts``, ``context-menu.ts``, ``icons.ts``, ``escape.ts``,
  ``rate-meter.ts``, ``style.css``, ``index.html``, ``boot.ts``.
- ``panes/`` — stage tree, property inspector (with editing), content browser, viewports (framed
  JPEG/PNG, WebRTC video, or native GPU textures; ``chooseTransport`` selects the transport in
  ``viewport-stream.ts``), menu bar, toolbar and status bar.
