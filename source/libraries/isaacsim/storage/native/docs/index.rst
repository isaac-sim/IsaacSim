..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-storage-native:

=======================
isaacsim.storage.native
=======================

Use ``get_asset_root_path()`` to find the root directory or URL for Isaac Sim assets. Set
``ISAACSIM_ASSET_ROOT`` to use a local asset collection or a remote server. The function ignores
surrounding whitespace. If the variable is unset or blank, the function returns the public Isaac
asset collection that the examples use.

The function reads configuration on every call, so changes that you make after you import the module
take effect on the next call. The function removes trailing separators except those necessary for
filesystem roots. It does not check availability or download files.

.. literalinclude:: snippets/asset_root.py
   :language: python
   :start-after: # [start-join]
   :end-before: # [end-join]

Use forward-slash joins for asset URLs. ``posixpath.join`` also preserves absolute filesystem roots
when you append asset-relative paths. On Windows, prefer absolute forward-slash roots such as
``C:/assets``. A drive-relative value such as ``C:`` is not suitable for these joins.

The plural name ``get_assets_root_path()`` remains available as a deprecated compatibility wrapper.
It returns the same value and emits ``DeprecationWarning`` when called. Update imports and calls to
``get_asset_root_path()``.

.. _isaacsim-storage-native-migration:

Migrating from the 6.x extension
--------------------------------

The standalone function is a configuration lookup, not a drop-in replacement for the Kit extension.
It takes no arguments and always returns a string. It does not read Kit settings, check asset
availability, or raise errors for missing assets. Remove the 6.2 extension's ``skip_check`` and
``accept_unsupported`` arguments. Do any necessary availability checks in the consuming application.
There is no ``get_assets_root_path_async()`` variant. Use the synchronous function because it does
no filesystem or network I/O.

.. toctree::
    :maxdepth: 1

    api_python
