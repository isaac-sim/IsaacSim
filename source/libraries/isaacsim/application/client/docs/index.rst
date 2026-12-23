.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-client:

Application client
==================

From Python, use ``renderer_directory()`` to serve the browser assets or ``launch_desktop()`` to
open an Electron window. The required ``isaacsim-application-runtime`` package includes Electron.
You can run the installed client without Node or npm.

.. _isaacsim-application-client-custom-javascript:

Custom JavaScript with an installed wheel
-----------------------------------------

Install the viewer in your Python 3.12 environment:

.. code-block:: bash

   pip install "isaacsim-viewer[lite-gl]"

Copy ``main.py`` and ``renderer/index.js`` from the ``application.custom_panel`` example into your own
application directory:

.. code-block:: text

   my_app/
     main.py
     renderer/
       index.js

From ``my_app``, start the browser host and open the URL it prints:

.. code-block:: bash

   python main.py --browser

Run ``python main.py`` to open the same UI in Electron. The example's Increment, Reset, and Say hello
buttons send requests to Python and display the results. The wheel supplies the framework assets;
your directory contains only your Python application and custom JavaScript.

Your ``renderer/index.js`` imports the public SDK as ``@isaacsim/application/renderer``. The
shell's import map resolves that name to the installed wheel's JavaScript, so you do not need an npm
package, a ``package.json``, or a JavaScript build. Pass the ``renderer`` directory to
``ViewerConfig(renderer=...)``. Desktop mode loads the entry in Electron; with
``ViewerConfig(desktop=False)``, open ``viewer.url`` in a browser. To register panels and select
them from Python, see :ref:`isaacsim-viewer-custom-panels`.

.. _isaacsim-application-client-launch-host:

Launch a separate application host
----------------------------------

.. literalinclude:: snippets/launch_host.py
   :language: python
   :start-after: # [start-launch]
   :end-before: # [end-launch]

The host runs with the current Python interpreter and must meet the :ref:`desktop launch
requirements <isaacsim-application-host-desktop-launch>`. Call ``desktop.close()`` when you are done
with the client, or use ``desktop.wait()`` to block until Electron exits and get its exit status.
You can also pass an existing application main script as a ``Path``.
The script receives ``ISAACSIM_APPLICATION_CLIENT`` to find the installed framework.

To attach to an existing host, omit ``host_module``. Pass ``MY_APPLICATION_ATTACH_URL`` and
``MY_APPLICATION_ATTACH_TOKEN`` through ``environment``. The host must come from the same build as
the client; a client refuses property metadata from an older host. You can also launch a JSON manifest with
absolute paths:
``python -m isaacsim.application.client manifest.json --host-module my_application.host``.

.. _isaacsim-application-client-desktop-ownership:

A desktop without a second simulation owner
-------------------------------------------

``start_desktop()`` returns a ``DesktopProcess`` immediately, so your Python program keeps its
simulation loop. Call ``close()`` before you release its host, or call ``wait()`` to block until
Electron exits. ``launch_desktop()`` is the blocking form: it calls ``start_desktop()`` and then
``wait()``. An :ref:`attached viewer <isaacsim-viewer>` manages this lifecycle for you.

.. toctree::
   :maxdepth: 1

   guide
   panels_and_layouts
   data_client
   api_python
   development
