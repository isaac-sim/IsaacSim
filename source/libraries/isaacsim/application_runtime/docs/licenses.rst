.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-application-runtime-licenses:

Find licenses and maintain runtime notices
==========================================

Use this page to find the licenses shipped with your runtime. It also describes how to update the
notices when you maintain the Electron package. For shared wheel packaging policy, see
:ref:`the packaging guide <isaacsim-libraries-development-packaging>`.

.. _isaacsim-application-runtime-installed-licenses:

Find installed license texts
----------------------------

The Isaac Sim wrapper uses Apache-2.0. Electron uses MIT, and its bundled dependencies keep their
own license terms. Wheel metadata includes one complete copy of the license texts under
``.dist-info/licenses``. ``ELECTRON-LICENSES.txt`` beside the executable explains where to find
them. Run ``python -m pip show -f isaacsim-application-runtime`` to list the installed license
files. Direct CMake installations keep the original notices beside the executable.

Redistributors must review the terms for the components they ship, including any
corresponding-source requirements. Including notices does not by itself satisfy every redistribution
obligation.

Find the Blink Base64 source
----------------------------

For Electron 44.11.4, the Blink notice contains the unmodified ``base64.cc`` and
``base64.h`` files from Chromium 152.0.7977.169. Use the installed file list above to find
``share/licenses/isaacsim_application_runtime/THIRD-PARTY.txt`` under the installation prefix.
If the wheel omits this notice, as public source builds do by default, open
``source/libraries/chromium-blink-source-notice.txt`` in the matching Isaac Sim source checkout.

Search for ``Replace Blink Base64`` and save the lines between each file's BEGIN and END
markers. Each section includes a SHA-256 digest for checking the extracted file with LF
line endings. Rebuilding Electron also requires the Chromium and Electron source trees,
patches and dependencies identified in the notice.
See :ref:`isaacsim-application-runtime-relink` to build and use your changes.

.. _isaacsim-application-runtime-notices:

Maintain platform notices
-------------------------

The version-specific Electron notices are in
``source/libraries/isaacsim/application_runtime/licenses``. This location lets the wheel backend
include the full texts in its standard ``.dist-info/licenses`` directory and declare them using
``License-File`` metadata.

The inventory consists of:

- ``Electron-LICENSE.txt``: Electron's MIT copyright and license.
- ``LICENSES.chromium.html``: the Linux upstream third-party notice collection, including Node.js.
- ``windows/LICENSES.chromium.html``: the corresponding Windows collection. Both collections are
  included in the wheel.
- ``electron-version.txt``: the version from the binary distribution.
- ``LicenseRef-Electron-Third-Party.txt``: the definition of the aggregate license reference in
  wheel metadata.

Both application distributions include the repository's Apache license in their package roots. Build
tools such as npm, ESLint, and node-gyp are not included in these wheels.

When you update Electron, review the notices from each supported platform distribution. Refresh the
snapshots together with these versioned inputs:

- ``electronVersion`` in ``source/libraries/isaacsim/application_runtime/package.json``.
- The version and archive checksums in ``deps/recipes/electron/recipe.yaml``.
- ``pixi.lock``.

Snapshots cover Linux x86_64, Linux aarch64, and Windows x86_64. Configuration and runtime staging
reject missing, empty, or different notices. If platform notice collections differ, preserve and
package each platform's own collection. Do not disable the check. Do not substitute another
platform's notices.

.. _isaacsim-application-runtime-redistribution-review:

Review a runtime release
------------------------

Notice checks verify packaging, not fulfillment of every license obligation. Before publishing the
runtime:

1. Identify the components actually shipped for each platform. The upstream notice collection
   includes entries for multiple platforms, so an entry alone does not prove that its component is
   present.
2. Review applicable LGPL/MPL terms, including the FFmpeg and WebKit entries, against the actual
   build.
3. Prepare all necessary corresponding source, patches, build instructions, source delivery or
   offer, and relinking materials for that exact binary distribution.
4. Record the reviewed artifact versions and the location of those materials in the release records.

The upstream source links in the notice reference are provenance aids, not a substitute for this
review or a written source offer. The repository contains license snapshots, not a complete
corresponding-source bundle or a recorded legal clearance for the runtime.

.. _isaacsim-application-runtime-binary-preservation:

Check package size and binary preservation
------------------------------------------

The bundled runtime is larger than 100 MB. Public package-index publication must have an adequate
per-file size allowance. Removing the unused Electron sample app does not make this a small wheel.
The packaged upstream binaries keep their original bytes and are excluded from release stripping.
