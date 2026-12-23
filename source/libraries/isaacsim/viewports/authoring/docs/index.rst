.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-viewports-authoring:

Shared scene authoring
======================

Use ``isaacsim.viewports.authoring`` to navigate cameras, move objects while the simulation runs,
inspect properties, and save scene edits. Renderers and visualizers can use these controllers
without owning scene changes. Object identifiers are opaque to the controllers: an adapter decides
whether they identify USD prims, physics bodies, or objects in another visualizer.

.. toctree::
   :maxdepth: 1

   development
   api_python
   api_cpp

.. _isaacsim-viewports-authoring-choose-the-controller:

Choose the controller
---------------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - API
     - Use it to
   * - ``OrbitCamera``, ``apply_navigation``, ``angles_for_forward``
     - Calculate orbit, look, pan, dolly, and fly camera moves without a stage.
   * - ``LiveManipulation``, ``PoseBackend``, ``ActivationView``, ``pose_values``
     - Hold object poses during a gesture, with leases, ordering, and cancellation, on the
       participant worker that owns the scene.
   * - ``GestureCommands``, ``CommandQueue``
     - Submit authenticated gesture commands to the application's participant queue and command
       ledger, and read their receipts with ``status``.
   * - ``PropertyInspection``
     - Collect property inspection demand from clients and publish immutable snapshots.
   * - ``read_capture_value``, ``world_matrix``, ``parent_world_matrix``
     - Read one prim attribute, or compose a prim's world transform, in a simulation activation.
   * - ``AuthoringSession``, ``scale_factors``
     - Author persistent USD edits in a session layer and export the result.

Live manipulation changes the current world pose. It does not change the authored starting
transform. Use ``AuthoringSession`` for persistent edits. The application owns authentication,
participant scheduling, and world teardown. When it closes a world, it must cancel the pending
commands of that world.

.. _isaacsim-viewports-authoring-navigate:

Navigate a camera
-----------------

``OrbitCamera`` is an immutable camera that orbits a target around the stage up axis. Each
operation returns a new camera:

.. literalinclude:: snippets/orbit_camera.py
   :language: python
   :start-after: # [start-orbit]
   :end-before: # [end-orbit]

The constructor rejects a target or up axis without three finite coordinates, an up axis that is
not a unit vector, a distance that is not finite and positive, and an elevation beyond
``MAX_ELEVATION_DEG`` (89 degrees), and raises ``TypeError`` for a field that is not a real
number, such as a string or a bool. It accepts a distance outside ``MIN_DISTANCE`` and
``MAX_DISTANCE``; ``dolly`` and ``framing_distance`` clamp the distance to that range. ``orbit``,
``look``, and ``from_matrix`` clamp the elevation to ``MAX_ELEVATION_DEG``.

``apply_navigation`` accepts the operations ``orbit``, ``look``, ``pan``, ``dolly``, and ``fly``,
applies them in that order, and rejects values that are not finite. ``standard_view_angles``
returns the angles of the ``perspective``, ``top``, ``front``, ``left``, and ``right`` views.
``framing_distance`` returns the distance that fits a sphere of a given radius in view.
``OrbitCamera.from_matrix`` creates a camera from an existing transform, and
``angles_for_forward`` returns the orbit angles of a viewing direction. These functions do not
read or write a stage; write the matrix to your camera prim.

In a simulation activation, ``world_matrix(view, path)`` composes a prim's world transform from
its authored transforms and the world poses of physics bodies. ``parent_world_matrix(view, path)``
returns the transform that the prim's local transform is relative to: the identity when the prim
resets the transform stack. Multiply a desired world matrix by its inverse to get the local
transform to write.

.. _isaacsim-viewports-authoring-persistent-edits:

Apply persistent edits
----------------------

``AuthoringSession(path)`` opens a USD file and sends all edits to its session layer. The source
layers do not change. ``edit()`` and ``edit_many()`` author attribute values. ``edit_many()``
validates all values before it authors them in one revision, and restores the layer if a write
fails. The values are converted to the attribute's USD type and accept what the application host
accepts for client values. Bool, numeric, and time code attributes take a value or a one-element
sequence, vector and matrix attributes a sequence of numbers (matrices in row-major order). Bool
attributes take 0 and 1, numeric attributes take bools as 0 and 1 and numeric text such as
``"3"``, and integer attributes take whole floats such as ``2.0``. Explicit NaN and infinity are
authored as given, and a number beyond a ``half`` or ``float`` attribute's range is stored as that
type stores it, such as infinity for ``1e6`` in a ``half``, as the application host's runtime
property write does.
``TypeError`` reports a value of the wrong type, including text that is not a number and a float
that is not whole for an integer attribute, and a path that is not a string or ``Sdf.Path`` or a
name that is not a string. ``ValueError`` reports a wrong number of components, a number other
than 0 or 1 for a bool, an integer out of the attribute's range or too large for any float, a
token that is not allowed, and a value that USD refuses. ``export()`` writes the composed scene
to a new file.

``transform()`` applies an ordered transform gesture with the actions ``begin``, ``update``,
``heartbeat``, ``end``, and ``cancel``. It accepts one ``path`` or a ``paths`` list. ``begin``
accepts a ``space`` of ``"Local"`` (the default) or ``"World"`` for the scale axes. An
``update`` carries a world ``position``, an xyzw ``orientation``, and an optional relative
``scale`` that ``scale_factors`` validates. ``cancel`` restores the layer from before the
gesture. A malformed field, such as a ``space`` other than ``"Local"`` or ``"World"``, raises
``ValueError``. A gesture that receives no command for 3 seconds expires and stops blocking
other edits. The session measures this lease on the monotonic ``clock`` passed to its
constructor, ``time.monotonic`` by default:

.. literalinclude:: snippets/session_edit.py
   :language: python
   :start-after: # [start-session]
   :end-before: # [end-session]

``selection_frame(paths)`` returns the effective transform roots and the pivot of a selection. A
single prim uses its origin. Several prims use the center of their combined world bounds and the
orientation of the last selected prim. A descendant that inherits the transform of a selected
ancestor moves once, with the ancestor. A descendant that resets its transform stack moves
independently.

.. _isaacsim-viewports-authoring-implement-a-pose-backend:

Move objects during simulation
------------------------------

``LiveManipulation`` applies gesture commands through a pose backend that you supply. A Python
backend implements the ``PoseBackend`` protocol:

- ``capture(path)`` returns the starting position, xyzw orientation, and optional adapter state
  for cancellation.
- ``hold(path, position, orientation, view)`` applies a pose. ``position`` has shape ``(1, 3)``
  and ``orientation`` has shape ``(1, 4)``, both float32. The arrays are borrowed and rewritten
  for each hold; copy them to keep them, and do not change their shape. A physics backend also
  clears the velocities. ``pose_values`` validates a pose and returns arrays of the same shape.
- ``restore(path, captured, view)`` restores the captured state when a gesture is cancelled.
- ``flush(view)`` publishes pending poses in one batch.

Call ``apply(owner, command, view)`` for each command in the participant activation. Commands
have the actions ``begin``, ``update``, ``heartbeat``, ``end``, and ``cancel``, and a ``sequence``
that increases within the gesture. After you apply the commands of an activation, call
``tick(view)``: it releases expired leases, holds each pose that no command of this activation
has held yet, and flushes the backend once. ``release_expired()`` releases expired leases without
publishing poses. Each command renews a lease of ``lease_seconds`` (3 seconds by default). When a
gesture ends or its lease expires, the object keeps its last pose. ``cancel`` restores the
captured state:

.. literalinclude:: snippets/live_manipulation.py
   :language: python
   :start-after: # [start-live]
   :end-before: # [end-live]

``apply``, ``tick``, and ``release_expired`` return dictionaries, where the C++ API returns a
``Pose`` or nothing: ``apply`` returns the held ``position`` and ``orientation`` lists, and ``tick``
and ``release_expired`` return the ``held`` object identifiers that C++ ``getHeld()`` lists. Python
takes the command as a dictionary; C++ takes a ``GestureCommand``. Leases run on a monotonic clock:
pass ``clock``, a callable that returns seconds, for example for tests; by default both languages
use a steady clock, so changes to the system time do not expire or extend a lease.
``PropertyInspection.request`` returns a ``(snapshot, wake)`` tuple for the C++
``InspectionResult``.

To submit commands from request handlers, ``GestureCommands`` copies each command and queues it
on the application's ``CommandQueue``, which runs it once in a participant activation. ``status``
reads a submitted command's receipt.

In C++, implement ``isaacsim::viewports::authoring::PoseBackend``. A native backend runs without
the Python GIL. See the
:doc:`C++ guide <api_cpp>` and :doc:`Python API <api_python>`.

.. _isaacsim-viewports-authoring-publish-property-snapshots:

Publish property snapshots
--------------------------

Clients renew their inspection demand with ``request(owner, paths, names)``. It returns the
latest snapshot of the client and whether a paused participant must run to sample it. The demand
expires two seconds after the last renewal on the registry's monotonic ``clock``, and an empty
``paths`` list releases it.

In a participant activation, call ``collect()`` to get the distinct selections. Read each
selection, for example with ``read_capture_value``, and publish the result with
``publish(demand, snapshot)``. A selection change makes earlier demands
out of date, so their snapshots do not reach the inspectors that changed.

The application controls the sampling schedule; the inspection controller does not advance the
simulation. For example, ``isaacsim.application.host`` samples properties at 10 Hz. See
:ref:`isaacsim-application-host-guide`.
