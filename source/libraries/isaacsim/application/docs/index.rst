.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application:

Build simulation applications
=============================

Build desktop and browser applications for a simulation with a reusable Python host and a
JavaScript client. Applications supply their own scene setup, renderer entry module,
and manifest. The ``isaacsim-application`` wheel contains the host and the client. The
necessary ``isaacsim-application-runtime`` package supplies Electron and the optional Linux texture
bridge. The applications in ``source/applications/apps`` use this library. To run the existing
viewer application, see :ref:`Isaac Sim Viewer <isaacsim-app-sim-viewer>`.

.. _isaacsim-application-install-and-use:

Install and choose an integration
---------------------------------

Install the application package in your Python 3.12 environment:

.. code-block:: bash

   pip install isaacsim-application

The package installs the matching Electron runtime for desktop, browser, and headless use. To
render with a renderer library, install its extra, ``lite-gl``, ``lite-vk`` or ``full-rtx``, such as
``isaacsim-application[lite-gl]``.

Choose the integration that matches who owns the simulation:

* Your Python program owns the simulation loop: install ``isaacsim-viewer`` and use the
  :ref:`attached viewer <isaacsim-viewer>`.
* The application runs the simulation and serves it over HTTP: use :ref:`the host guide
  <isaacsim-application-host>` for routes, sessions, simulation orchestration, and scene authoring.
* You serve browser assets or launch an Electron desktop: use :ref:`the application client
  <isaacsim-application-client>`. Importing the client does not load simulation or renderer
  dependencies.

.. _isaacsim-application-attach-to-an-existing-producer:

Attach to an existing producer
------------------------------

Use ``isaacsim.viewer.Viewer`` from the separate ``isaacsim-viewer`` wheel when your Python
program already owns its simulation loop and you want to show one or more viewports of it. The
viewer supplies the application shell, panels, and camera controls. When the viewer closes, your
viewports and simulation continue to run.
See the :ref:`attached viewer guide <isaacsim-viewer>` and the :ref:`USD file viewer
example <isaacsim-libraries-example-viewer.attached_viewer>`.

.. _isaacsim-application-add-javascript-ui:

Add JavaScript UI to a Python application
-----------------------------------------

Put your custom JavaScript in your own ``renderer/index.js`` and import the public SDK from
``@isaacsim/application/renderer``. The installed wheel supplies the SDK, so you do not need Node,
npm, or a JavaScript build. Register panels with ``startViewer`` for an attached viewer, or use
``startApp`` for a host that supplies a full application manifest.

The :ref:`custom JavaScript guide <isaacsim-application-client-custom-javascript>` shows the
installation and launch commands. The :ref:`custom panel guide
<isaacsim-viewer-custom-panels>` shows how to select the panel from Python, and the
:ref:`custom panel example <isaacsim-libraries-example-application.custom_panel>` connects panel
buttons to Python.

.. toctree::
   :maxdepth: 1

   development
