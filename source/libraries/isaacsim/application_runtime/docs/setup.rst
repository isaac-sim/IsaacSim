.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-runtime-setup:

Set up the Electron runtime
===========================

Use this guide if Electron fails to start because Ubuntu blocks its sandbox. The launcher reports
the original Chromium error, the executable it selected, and an available browser-mode alternative.
The same steps apply to installed wheels and source builds.

.. _isaacsim-application-runtime-ubuntu-sandbox-setup:

Confirm the sandbox failure
---------------------------

Ubuntu 24.04 and later may restrict unprivileged user namespaces through AppArmor. If Electron
reports that ``chrome-sandbox`` must have root ownership and mode ``4755``, examine the kernel log.
Look for an AppArmor denial for ``electron`` under ``unprivileged_userns``.

Find the executable
-------------------

Use the exact executable path printed in the launcher's failure message. For an installed wheel, you
can also find the bundled executable from the same Python environment that launches the app:

.. code-block:: bash

   python -c "from isaacsim.application_runtime.runtime import executable; print(executable())"

For a direct JavaScript ``launch.cjs`` invocation, ``ISAACSIM_ELECTRON_EXECUTABLE`` selects an
alternate executable. Python desktop launches select the bundled runtime and replace this variable.
Use the executable path printed by the failing launch.

Allow user namespaces for that executable
-----------------------------------------

An administrator can permit Chromium's user-namespace sandbox for that exact executable. Replace
``/absolute/path/to/electron`` below with the verified path. Then run these commands:

.. code-block:: bash

   electron_executable="/absolute/path/to/electron"
   cat > /tmp/isaacsim-electron.apparmor <<EOF
   abi <abi/4.0>,
   include <tunables/global>
   profile isaacsim-electron "${electron_executable}" flags=(unconfined) {
       userns,
   }
   EOF
   apparmor_parser --skip-kernel-load --skip-read-cache /tmp/isaacsim-electron.apparmor
   sudo install -o root -g root -m 0644 /tmp/isaacsim-electron.apparmor /etc/apparmor.d/isaacsim-electron
   sudo apparmor_parser --replace /etc/apparmor.d/isaacsim-electron

Retry the application
---------------------

Start the application again. The profile permits user namespaces for this executable path and keeps
Chromium's sandboxing. Because Electron can execute arbitrary Node.js code, this permission also
applies to code run through that executable. Before you install the profile, review the path. Use
the actual installed executable for your Python environment or source build. If you rebuild at the
same path, it is not necessary to install the profile again. The normal build never installs system
policy or changes ownership of the SUID helper.
