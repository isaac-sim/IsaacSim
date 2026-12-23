..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-visualizers:

isaacsim.viewports.visualizers
==============================

A ``VisualizerManager`` keeps a debug scene for each registered visualizer. Clients can edit the
objects in that scene. Only the client making an edit sees the preview until it commits or cancels
the edit. You can supply a callback to apply committed edits to your main scene.

.. toctree::
   :maxdepth: 1

   api_cpp
   api_python

.. _isaacsim-viewports-visualizers-debug-objects:

Publish debug objects
---------------------

Each registered visualizer is a source of a ``ViewportManager``. Its backend factory runs each
time the source connects, when its first viewport opens after all earlier viewports closed. The
backend then receives the complete scene each time it changes, except a scene that another
backend replaced from inside ``replace_scene`` before the delivery reached it. A reopened
viewport can connect before the previous connection is released, so two backends can receive
scenes for a while. A factory that returns the same backend each time gets each scene delivery
and ``close()`` once per connection, and must stay usable after ``close()`` while another
connection holds it.

Run the examples on this page in the same function. This keeps the managers available for
later edits and releases their Python callbacks before interpreter shutdown.

.. literalinclude:: snippets/publish_and_edit.py
   :language: python
   :start-after: # [start-publish]
   :end-before: # [end-publish]

An object is a JSON-compatible dictionary with finite numbers and a stable, application-defined
identifier. The backend decides how to draw it; this one prints it.
``EmbeddedVisualizer`` and ``GizmoOverlay`` in ``isaacsim.viewports.adapters`` forward the scene
to a local web viewer or draw handles over captured images. See
:ref:`isaacsim-viewports-adapters-lower-level`.

``remove_object`` deletes an object. ``unregister`` removes a visualizer that has no open
viewports.

A backend has ``describe()``, ``replace_scene(objects)``,
``set_demand(visible=..., width=..., height=...)``, and ``close()``. ``VisualizerBackend`` defines
this protocol: the viewport manager's ``ViewportConnection`` plus ``replace_scene``. A backend can
also have the optional viewport methods of ``ImageConnection`` (``read_frame()``) and
``PickingConnection`` (``picking_capabilities()`` and ``pick(request)``); without them, it provides
no image frames and supports no picking operation. Only an ``AttributeError`` while the manager
reads an optional method means that the backend does not have it; other exceptions propagate. The
manager calls ``replace_scene``, ``set_demand``, ``close``, and the optional methods of one
visualizer one at a time; ``describe()`` can run at the same time as them. Backend methods must
return quickly, and they must not wait for another thread that calls the same visualizer.

The manager reports errors with these exceptions:

- An unknown visualizer, object, or edit raises ``KeyError``, except in ``cancel_edit``, which
  ignores an unknown edit.
- An edit of another owner raises ``PermissionError``.
- An argument of the wrong type raises ``TypeError``, for example a factory or callback that is
  not callable, or a value that is not JSON-compatible or contains a non-finite number.
- Other invalid arguments and conflicting changes raise ``ValueError``.
- An exception from ``write_property``, ``generation``, or ``clock`` raises ``RuntimeError``.
- An exception that a backend raises on the caller's thread raises ``RuntimeError``: from
  ``replace_scene`` during ``put_object`` and ``remove_object``, and from ``read_frame`` and
  ``picking_capabilities`` through the viewport manager, including an exception raised while the
  manager reads one of these optional methods. An exception from a backend's ``pick``, or from
  reading it, keeps its type.
- Every connected backend receives each scene. When one backend's ``replace_scene`` raises, the
  other backends still receive the scene, and ``put_object`` and ``remove_object`` keep the change
  and raise the first error.
- A backend's ``replace_scene`` can change the scene itself. The backends after it then receive
  only the newer scene, and the outer call still raises the first error of all the nested
  deliveries.
- After a commit, an exception from ``replace_scene`` is not raised: ``commit_edit`` keeps the
  committed value and reports the error in the receipt's ``presentation_error``.
- The factory, ``describe``, ``set_demand``, and the first ``replace_scene`` run on a background
  thread when a viewport connects or its demand changes, so their exceptions are not raised to a
  caller. The viewport's phase becomes ``"failed"``, and its state reports the error. An exception
  from ``close`` is not raised to the caller of ``ViewportManager.close``.

.. _isaacsim-viewports-visualizers-edits:

Edit objects
------------

Clients edit an object in a transaction that belongs to one owner:

.. literalinclude:: snippets/publish_and_edit.py
   :language: python
   :start-after: # [start-edit]
   :end-before: # [end-edit]

``update_edit`` replaces the preview and does not change the shared scene. Only the owner sees it
through ``previews``. ``commit_edit`` writes the preview to the object's ``value`` and consumes the
edit. ``cancel_edit`` discards it. An edit expires after 60 seconds without an update. Each
visualizer allows 128 live edits, and each owner 16. Owner identifiers separate edits; they do not
authenticate callers.

.. _isaacsim-viewports-visualizers-bind:

Write edits to the scene
------------------------

To write committed edits to your scene, pass ``generation`` and ``write_property`` callbacks to the
manager, and bind the object to a property:

.. literalinclude:: snippets/publish_and_edit.py
   :language: python
   :start-after: # [start-bind]
   :end-before: # [end-bind]

For a bound object, ``commit_edit`` calls ``write_property`` with the prim path, the attribute, the
preview, and the generation in which the edit began, and returns its receipt. The manager updates
the debug object only when the receipt contains ``"applied": True``. The writer must check the
generation atomically with the write. Edits that began in an older generation are rejected, and you
must bind the properties again after you replace the scene. A rejected edit stays until it expires
or you cancel it. If ``write_property`` raises, the edit is consumed. ``put_object`` cannot change
a bound object; use an edit.

.. _isaacsim-viewports-visualizers-command-ledger:

Deduplicate scene commands
--------------------------

``CommandLedger`` keeps bounded, process-local receipts for scene commands, so that a host can
answer retries after a transport timeout without running a command twice:

.. literalinclude:: snippets/command_ledger.py
   :language: python
   :start-after: # [start-ledger]
   :end-before: # [end-ledger]

``reserve`` returns the same future for a repeated identifier and signature, and ``first`` is
``True`` only for the first call. Identifiers have 1 to 128 UTF-8 bytes. A different signature for
the same identifier raises ``ValueError``. When the ledger is full, a new reservation removes the
oldest completed receipt, and ``status`` then reports ``"unknown"`` for it; the client must then
synchronize its state again. If all receipts are pending, ``reserve`` raises ``ValueError``.
``status`` never reports ``"pending"`` for a command whose future has completed, even when a caller
reads it as soon as the future wakes it. The ledger does not survive a process restart.

The C++ API in ``isaacsim::viewports::visualizers`` has the same behavior. There, a
``CommandReceipt`` takes the place of each future. See :doc:`C++ guide <api_cpp>`.
