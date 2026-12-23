.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Read and write simulation data from a panel
===========================================

``HostClient.worldState`` exposes a ``WorldStateClient``; custom panels receive it as
``services.worldState``. Use it to read and write attributes without importing internal renderer
helpers or implementing the HTTP protocol. The built-in stage and property panels use the same client.

The client preserves numeric precision and array shapes. It does not format values for display,
truncate arrays, or hide viewer-owned prims. The panel controls these operations.

Read selected attributes
------------------------

Call ``worldState.read(paths, attributes, options)`` with a nonempty array of absolute prim paths and an
array of attribute names. By default, the client reads at the latest sealed owner time of the host.
Pass the panel's ``signal`` to cancel its requests when the panel closes.

.. code-block:: javascript

   export const cubeSize = {
     id: 'cube-size',
     title: 'Cube size',
     mount(container, { worldState, signal }) {
       const button = document.createElement('button');
       button.textContent = 'Read cube size';
       const output = document.createElement('output');
       container.append(button, output);

       button.addEventListener('click', async () => {
         button.disabled = true;
         try {
           const result = await worldState.read(['/World/Cube'], ['size'], { signal });
           if (!signal.aborted) {
             output.textContent = String(result.rows['/World/Cube']?.size ?? 'Unavailable');
           }
         } catch (error) {
           if (!signal.aborted) output.textContent = error.message;
         } finally {
           if (!signal.aborted) button.disabled = false;
         }
       }, { signal });
     },
   };

The service does not poll automatically or create an authoring session. Select when to read. Prevent
overlapping requests. While ``services.isVisible()`` is false, pause polling. A retained or hidden
panel remains alive until its normal disposal. Hiding the panel does not abort its signal.

The read result contains:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Field
     - Meaning
   * - ``simulationId``
     - Identity of the world that served the read. A world replacement or reset changes it.
   * - ``time``
     - Requested owner time in nanoseconds, including the watermark selected for a latest read.
   * - ``rows[path][attribute]``
     - Decoded attribute value. The client omits missing prims and attributes. It does not fill
       them with null.
   * - ``columnTypes[path][attribute]``
     - Packed wire type used to encode a replacement value.
   * - ``publicationTimes[path][attribute]``
     - The time in nanoseconds at which that prim's own value was published. It can be older than
       ``time``, and older than any state that can still be read. Unlike the OV Sim Data API
       specification (section 2.8), which keeps every value's latest write time exactly, a value
       that an untracked writer (a native engine, or authoring or population while the simulation
       is stopped) may have written before the native store's recent change history reports a
       later time that bounds its publication, never later than ``time``. Within that history
       too, a value written before an output the store's change reads may miss, such as a USD
       animation sample, reports such a bound.

The client returns integers outside JavaScript's safe integer range as ``BigInt``. Safe integers and
floating-point values are ``Number``. Strings stay strings. The client decodes half-precision
values, and nested arrays keep their shape.

If applicable, use ``String(value)`` for display. Do not convert a large integer to ``Number`` or
pass a result containing ``BigInt`` directly to ``JSON.stringify``. The client encodes outgoing
timestamps exactly.

Read a specific snapshot
------------------------

Use ``readSimulationTime()`` to get a resource identity and time together. Then pass both to
``read``. This prevents a later request from reading a replacement world without notification.

.. code-block:: javascript

   const snapshot = await worldState.readSimulationTime({ signal });
   const result = await worldState.read(
     ['/World/Cube'],
     ['size', 'xformOp:translate'],
     { ...snapshot, signal },
   );

The host retains only the latest values. It does not keep a historical archive. Even a recent
snapshot can expire while simulation continues. The host can reject it with ``OUT_OF_RANGE``.
Explicit-time reads never retry at a different time. For a fresh reading, make a new call without
``time``.

Available methods
-----------------

``worldState.describe({ signal } = {})``
   Return an independent copy of the simulation resource discovered through ``GET /simulations``.
   The supported descriptor field is ``simulation_id``. Discovery expects exactly one simulation
   and caches its identity until invalidation. This method does not return data capabilities or
   retention metadata from ``/state.data_api``. The identity can become stale immediately after
   discovery. Use ``simulationId`` to pin subsequent reads.

``worldState.readSimulationTime({ simulationId, signal } = {})``
   Return ``{ simulationId, time }`` for the current resource. Pass ``simulationId`` to require a
   particular identity. This operation does not retry across world resets.

``worldState.read(paths, attributes, { time, simulationId, signal } = {})``
   Project attributes for the given paths. The client automatically selects ``usd-path`` to
   correlate results. The default ``time`` is the latest watermark. An explicit value must be a
   nonnegative safe integer or ``BigInt`` in nanoseconds.

   ``simulationId`` optionally pins the world. ``signal`` cancels discovery, reads, and retries.
   Each HTTP request also retains the application's finite request timeout.

``worldState.write(updates, { simulationId, commandId, component, signal } = {})``
   Submit a typed batch to existing attributes at the next external participant activation.
   Resolve without a value after publication. See the write example and extension descriptions below.

To read the latest values, the client requests them without a separate time lookup. The host
reads the values at its latest sealed time and returns that time as ``read_watermark_ns``.
The client uses this field as the result's ``time`` and rejects the response if the field
is missing.

For a latest read, the client retries at most once after ``NOT_FOUND`` or ``OUT_OF_RANGE``. After
a reset, an unpinned read can follow the replacement world. A pinned read can retry only in the
original world.

The client does not retry explicit-time reads, canceled requests, or other failures. HTTP errors
preserve the host's ``code``, ``message``, and ``details`` fields. Aborts and timeouts reject with
their abort reason.

Scope and limits
----------------

The current host advertises a partial OV Sim Data implementation: ``read``,
``read-simulation-time``, and untimed ``write``, with owner time, latest-value retention, and
``conformant: false``. This client does not promise full schema conformance, historical queries,
arbitrary filters, subscriptions, or timestamped writes. Host request-size and supported-type
limits still apply; large selections may need separate calls.

Property metadata, authoring commands, inspection demand, value formatting, and stage-tree
visibility rules remain separate UI services. A raw read does not enable demand-driven data
production. It reads values already published by the simulation.

Write selected attributes
-------------------------

Call ``worldState.write(updates, options)`` to submit one untimed batch. Each update uses the OV Sim Data
schema's typed ``keys``, ``attributes``, and ``columns``. The host chooses its next available activation;
success resolves after publication. The existing client session must have write permission.

.. code-block:: javascript

   await worldState.write([{
     keys: { packed_string: { values: ['/World/Cube'] } },
     attributes: ['xformOp:translate'],
     columns: [{ packed_double3: { values: [[1, 2, 3]] } }],
   }], { simulationId: snapshot.simulationId, signal });

``simulationId`` pins the request to one world; a reset rejects it instead of editing the replacement.
``signal`` cancels waiting but cannot undo a submitted write. ``worldState.write`` never retries automatically.
Serialize overlapping edits in a custom panel; the built-in property editor does this per attribute,
including its preparation reads and receipt recovery.

On hosts that support authoring, the simulation state when the write executes determines what
changes. If the simulation is stopped, the write updates USD and runtime state. During Play or
Pause, the write changes only runtime state. A reset discards these changes.

Each batch can update up to 4096 prim/attribute pairs. The attributes must exist. Use ``BigInt``
for integers outside JavaScript's safe range. Half columns use unsigned 16-bit bit patterns.

Use ``columnTypes[path][attribute]`` from the read result to find the packed type for a write.
Normally the read and write types match. On a host without an authoring session, a ``uint64``
scalar (including interned text) reads as ``packed_uint64`` but requires ``packed_uint64_array``
for writes.

Use the optional ``component`` field to update one component of a single-column write. The host
preserves the other components as they are at activation. Supply the complete typed row. You can
set unused vector elements to zero.

For a scalar or text value, component ``0`` replaces the entire value. Vectors and one-dimensional
numeric or Boolean arrays have one component per element. Matrices, arrays of vectors, and text
arrays do not support component writes.

If encoding fails locally, the write failed. If the connection breaks after dispatch or the host
returns ``408 TIMEOUT``, the write might still be pending. Read the value back or check the
receipt before you retry. Include ``commandId`` in the write to look up the owner's receipt
through ``/prim/command?source=external``.


Built-in camera navigation uses the same write endpoint. For a bound scene camera,
``camera: { view }`` supplies the client-local viewport index. The client sends one ``omni:xform``
matrix in the camera's existing transform space: parent space when ``omni:resetXformStack`` is false,
or world space when it is true. The host checks the viewport binding and authoring rights before
publication. These navigation writes change runtime state, including while stopped; they do not
author USD. Orbit distance is viewport state and does not change the scene camera's focus distance
or lens attributes.

Each viewport owns a spectator camera for navigation independent of scene cameras. Observers can
write their own spectator pose. Each batch must contain exactly ``omni:xform`` as ``packed_matrix4d``,
``focusDistance`` as ``packed_float``, and ``omni:resetXformStack`` as ``packed_bool`` with value
``true``. The matrix is a row-major camera-to-world transform; the focus distance holds the orbit
radius in stage units. The host skips the physical reset-flag write when the stack is already reset.
For example, with a 16-number ``worldMatrix`` and a ``distance`` from 0.05 to 10000 stage units:

.. code-block:: javascript

   await worldState.write([{
     keys: { packed_string: { values: [spectatorPath] } },
     attributes: ['omni:xform', 'focusDistance', 'omni:resetXformStack'],
     columns: [
       { packed_matrix4d: { values: [worldMatrix] } },
       { packed_float: { values: [distance] } },
       { packed_bool: { values: [true] } },
     ],
   }], { simulationId });

``GET /viewport`` supplies the active camera path in ``cameras.active``, the viewport's spectator
path in ``cameras.free``, and the orbit up axis in ``cameras.world_up``. It does not enumerate scene
cameras. ``/state`` supplies the discovered camera list in each view's ``cameras.available``; custom
clients can also discover camera prims by reading ``usd-prim-type`` through the data API. ``POST /viewport`` accepts
``{ "camera": "/World/Camera" }`` to bind a scene camera, or ``{ "camera": null }`` to return to the
spectator camera. Both viewport requests use the client's ``session`` and ``view`` query parameters.
The client reads camera transforms and the optional ``usd-metadata:metersPerUnit`` at ``/`` through the
data API. It orbits around ``cameras.world_up`` rather than the stage's ``upAxis`` metadata, because the
host restores spectator poses around that axis. Orbit target and distance are computed and retained on the client. Selecting a scene
camera keeps the current orbit distance; returning to the spectator camera restores its saved distance.

Navigation locks are client-owned viewport preferences. Binding a scene camera starts navigation
locked. Unlocking permits this client's gestures; it does not change host authorization or prevent
other clients from editing the camera. Camera-state refreshes preserve the local lock.
