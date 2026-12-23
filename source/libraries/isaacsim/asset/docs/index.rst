..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-asset-library:

==============
isaacsim-asset
==============

Use the Python tools in ``isaacsim-asset`` (CMake group ``isaacsim_asset``) to import URDF, MJCF,
and heightmap files into Universal Scene Description (USD) or to export USD assets to URDF. The
package includes shared importer utilities and an asset transformer with built-in rules and JSON
profiles.

You can install and use these tools without the legacy Isaac Sim extension APIs.

Logging and exceptions
----------------------

Asset modules emit diagnostics through ``isaacsim.common.logging.Logger``, using each module's
fully qualified name as its channel. Configure output and severity through
``isaacsim.common.logging.configure_global`` in the calling application. Debug diagnostics use the
``VERBOSE`` level; failed transformer rules include their traceback in an error message.

The authoring exceptions ``ValueEditError``, ``EditConflictError``, and ``SaveConflictError`` derive
from ``isaacsim.common.exceptions.IsaacSimException``. Existing catches for ``ValueEditError`` as
``ValueError`` and for the conflict exceptions as ``RuntimeError`` continue to work. Ordinary Python
argument and filesystem errors retain their existing types.

.. _isaacsim-asset-robot-conversion:

Importing and exporting robots
------------------------------

The URDF and MJCF importers can simplify visual meshes after optional mesh merging. Set
``decimate_meshes=True`` and select the maximum mean geometric error in millimeters:

.. literalinclude:: snippets/robot_conversion.py
   :language: python
   :start-after: # [start-import]
   :end-before: # [end-import]
   :dedent: 4

The URDF exporter writes URDF 1.2 by default. Select URDF 1.0 only for consumers that require it.
Compatibility output approximates capsules as cylinders, omits higher-order joint limits, and uses
finite placeholders for unavailable effort and velocity limits. You can also select variants
temporarily for export without changing the authored stage:

.. literalinclude:: snippets/robot_conversion.py
   :language: python
   :start-after: # [start-export]
   :end-before: # [end-export]
   :dedent: 4

.. _isaacsim-asset-authoring:

Authoring layered assets
------------------------

The ``isaacsim.asset.transformer.authoring`` namespace provides Kit-independent tools to inspect
composition, route property edits, preview changes, and persist only the affected layers. Targeted
saves validate layer revisions before writing and support injected persistence backends for local or
remote storage.

Use ``plan_targeted_save`` and ``validate_targeted_save`` before
``commit_targeted_save``. Keep the returned baseline and advance it after successful persistence so
subsequent saves can detect conflicting edits.

.. _isaacsim-asset-transformation-rules:

Using built-in transformation rules
-----------------------------------

Before you run a transformation, register the rules. The default profile ships with
``isaacsim-asset`` and works without an extension registry or Kit application:

.. literalinclude:: snippets/transformation_rules.py
   :language: python
   :start-after: # [start-register]
   :end-before: # [end-register]

Rule class import paths are unchanged, so existing JSON profiles continue to resolve. Host services
are not necessary for local asset processing. Remote file operations use an optional
``RemoteAssetClient`` supplied through
``isaacsim.asset.transformer.rules.services.set_remote_asset_client``. Without a client, remote
assets remain external references. The Kit adapter supplies its remote client and refreshes the
built-in MDL cache from Kit's material library.
