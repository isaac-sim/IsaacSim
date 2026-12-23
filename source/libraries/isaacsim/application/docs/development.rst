.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-development:

Develop the application library
===============================

This guide describes how to build and test the application library, its public interfaces, and its
source layout.

.. _isaacsim-application-build-and-test:

Build the package
-----------------

Build the host and compiled client assets together to check changes across the Python and JavaScript
boundary. Complete the shared :ref:`npm dependency setup <isaacsim-application-client-npm-setup>`.
Then build from the repository root:

.. code-block:: bash

   ./build.sh libraries -r --wheel --group isaacsim_application

.. _isaacsim-application-development-integration-tests:

Run integration tests
---------------------

The combined target runs host and client Python tests, plus client unit tests:

.. code-block:: bash

   ./build.sh libraries -r --target check-isaacsim-application

For browser validation, complete the shared :ref:`test browser setup
<isaacsim-application-client-browser-setup>`. Then run the browser target:

.. code-block:: bash

   ./build.sh libraries -r --target check-isaacsim-application-browser

For narrower TypeScript and browser checks, see :ref:`client development
<isaacsim-application-client-development>`.

.. _isaacsim-application-development-public-apis:

Public interfaces
-----------------

The library has two public Python packages:

- ``isaacsim.application.host``: the application host, HTTP router, and route access levels.
- ``isaacsim.application.client``: installed-resource lookup and the desktop launcher.

The separate ``isaacsim-viewer`` distribution provides ``isaacsim.viewer.Viewer`` and
``ViewerConfig`` for programs that own their simulation loop. See :ref:`isaacsim-viewer`.

The ``isaacsim.viewports`` packages supply viewport managers, viewport adapters, and visualizer
types.

.. _isaacsim-application-source-organization:

Source organization
-------------------

Paths in this section are relative to ``source/libraries/isaacsim/application``.

- ``host/python/impl``: host implementation behind the public Python facade.
- ``client/python``: lightweight installed-resource lookup and desktop launcher.
- ``client/electron``: shipping main-process, preload, and worker scripts.
- ``client/renderer``: browser UI, built-in panel definitions, and layout registry.
- ``client/tools``: development validation tooling, excluded from the wheel.
- ``client/tests/{python,javascript,browser,fixtures}``: client tests and their inputs.
- ``host/tests/python``: host tests.

Built-in and custom panels use the same registry; see :doc:`Panels and layouts
</libraries/isaacsim-application/isaacsim-application-client/panels_and_layouts>`.

The :ref:`application runtime <isaacsim-application-runtime>` supplies Electron and the native
texture bridge. Its documentation describes runtime builds and license information.
