.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-runtime-development:

Build and distribute the application runtime
============================================

The runtime contains the Electron distribution and its Linux texture bridge. It is a required
dependency of the ``isaacsim-application`` package. Standard library wheel builds include it. If
sandbox configuration is necessary for Electron in an installed wheel, see :doc:`setup`.

.. _isaacsim-application-runtime-build:

Build the wheel
---------------

Run from the repository root:

.. code-block:: bash

   ./build.sh libraries -r --wheel --group isaacsim_application_runtime

The launcher installs the checksum-pinned Electron distribution and Node headers through Pixi. CMake
finds Electron under the Pixi build prefix and builds the Linux texture bridge directly. For the
build, npm is not necessary. The recipe in ``deps/recipes/electron/recipe.yaml`` supports Linux
x86_64, Linux aarch64, and Windows x86_64. macOS packaging is not implemented.

Select a different Electron distribution
----------------------------------------

The standard payload is at ``.pixi/envs/build-driver/electron``. CMake caches
``ISAACSIM_ELECTRON_DIST`` after configuration. Pass ``-DISAACSIM_ELECTRON_DIST=/new/path`` to
select another distribution. An empty path is a configuration error for Python builds. Staging
refreshes the payload when its inputs change and otherwise reuses the staged files.

For Ubuntu sandbox configuration, use :doc:`setup` with the executable selected by this build. The
launcher prints the exact path when sandbox startup fails.

.. _isaacsim-application-runtime-relink:

Rebuild Electron with a modified Blink Base64 implementation
------------------------------------------------------------

Blink Base64 is compiled into Electron. To change it, rebuild and relink Electron for
your platform and architecture. Keep the original wheel so you can restore it.

1. Locate the source and commands in :doc:`licenses`. Follow the
   `Electron 44.11.4 build instructions <https://github.com/electron/electron/blob/af9413df5083513fbdead6432332991ac7740bd0/docs/development/build-instructions-gn.md>`_
   to install the prerequisites. Use the checkout commands in the notice to fetch the matching
   release. The ``gclient sync`` step fetches the dependencies specified by Electron's
   `DEPS file <https://github.com/electron/electron/blob/af9413df5083513fbdead6432332991ac7740bd0/DEPS>`_
   and applies its `patches <https://github.com/electron/electron/tree/af9413df5083513fbdead6432332991ac7740bd0/patches>`_.
2. Edit ``base64.cc`` or ``base64.h`` under
   ``src/third_party/blink/renderer/platform/wtf/text/``. From ``src``, generate the release
   configuration for your platform and run the two Ninja commands in the notice.
   Extract ``out/Release/dist.zip`` into an empty directory.
3. In a fresh Isaac Sim build, set the ``ISAACSIM_ELECTRON_DIST`` environment variable
   to the absolute path of the directory containing ``electron`` or ``electron.exe``.
   For an existing build, update the cached CMake path as described above.
   Keep the expected Electron version. If the license files differ, review and
   :ref:`refresh the snapshots <isaacsim-application-runtime-notices>` before packaging.
4. :ref:`Build the runtime wheel <isaacsim-application-runtime-build>`. Close the application
   and install the resulting wheel in the Python environment that runs Isaac Sim.
   Replace the example path with the wheel you built.

   .. code-block:: bash

      python -m pip install --force-reinstall --no-deps /path/to/runtime.whl

Restart the desktop application. The Python launcher uses the executable from the installed
runtime package and sets ``ISAACSIM_ELECTRON_EXECUTABLE`` itself. To restore the original
runtime, repeat the installation command with the original wheel.

Build the Linux texture bridge
------------------------------

The bridge allows Electron to display native GPU textures. CMake builds the ``runtime/src/`` sources
into its build directory. An enabled bridge build must succeed before packaging. Set
``ISAACSIM_APPLICATION_TEXTURE_TRANSPORT=OFF`` to disable native texture presentation. Windows omits
the Linux bridge.

For npm workspace development, first prepare the Pixi runtime with the library build above. Complete
the shared :ref:`npm dependency setup <isaacsim-application-client-npm-setup>`. Then run this
command from the repository root:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e build-driver npm run build:textures -w @isaacsim/application-runtime

On Linux, a C++17 compiler, Python, and make are necessary for this build. It writes bridge output
to ``source/libraries/isaacsim/application_runtime/.build/textures``. The application client
consumes that bridge during npm desktop development. See :ref:`client development
<isaacsim-application-client-development>` for launch commands and Node/TypeScript compatibility.

Runtime licenses and redistribution
-----------------------------------

The :doc:`licenses` page describes the platform notice snapshots, runtime-specific packaging, and
redistribution requirements.
