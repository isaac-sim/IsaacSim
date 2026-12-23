.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Panels and layouts
==================

Applications register their panels and select their arrangement. The application library manages
splits, tabs, resizing, dragging, and saved workspaces. Built-in and custom panels use the same
registration contract.

Register a panel
----------------

A panel definition has a stable ``id``, a ``title``, and a synchronous
``mount(container, services)`` function. The function creates the panel's content and can return a
cleanup function. Each instance receives a separate container and lifetime. This example exports a
panel from ``renderer/panels/simulation-summary.js``:

.. code-block:: javascript

   export const simulationSummary = {
     id: 'simulation-summary',
     title: 'Simulation',
     mount(container, { state, signal, instance }) {
       const output = document.createElement('output');
       container.append(output);
       const unsubscribe = state.subscribe('sim', simulation => {
         output.textContent = `${instance}: ${simulation?.run_state ?? 'Disconnected'}`;
       });
       // Pass signal to fetch() or addEventListener() for work owned by this panel.
       // Release subscriptions and other resources when this instance closes.
       return unsubscribe;
     },
   };

Services include ``worldState``, ``stage``, ``properties``, ``errors``, ``api``, ``state``, ``selection``,
``commands``, ``openPanel``,
``closePanel``, ``instance``, and an ``AbortSignal`` named ``signal``. When a panel closes, the
library aborts its signal and calls cleanup exactly once. The library does the same when a workspace
change removes the panel. Moving a panel, selecting another tab, and resizing do not remount it. A
hidden custom tab remains mounted. Its subscriptions continue until cleanup. Do not return a promise
from ``mount``. Start asynchronous work inside it. Use the signal to cancel that work.

Use ``services.worldState`` to read and write simulation attributes. See :doc:`data_client` for exact values,
snapshot times, cancellation, and reset handling.

Mount a stage tree or property inspector
----------------------------------------

Use ``mountStagePanel`` and ``mountPropertyPanel`` from ``@isaacsim/application/panels`` to add
these components to your own containers. They use the same implementations as the built-in panels.
They do not require docking, a renderer manifest, Electron, or the global application store.
Containers use scoped CSS classes, so several instances can share one document. Give the containers
a height to enable scrolling. The shared shell includes the panel styles. In a standalone page,
import the scoped stylesheet through a CSS-aware bundler:

.. code-block:: javascript

   import '@isaacsim/application/panels.css';

When serving the installed files directly, link to ``panels.css`` in the renderer directory.
The stylesheet supplies local theme defaults and does not require the shell's ``style.css``.

This custom panel puts the two components in one application-owned container:

.. code-block:: javascript

   import { mountStagePanel, mountPropertyPanel } from '@isaacsim/application/panels';

   export const inspector = {
     id: 'inspector',
     title: 'Inspector',
     mount(container, services) {
       const tree = container.ownerDocument.createElement('div');
       const properties = container.ownerDocument.createElement('div');
       tree.style.height = '300px';
       properties.style.height = '300px';
       container.append(tree, properties);
       const closeTree = mountStagePanel(tree, services);
       const closeProperties = mountPropertyPanel(properties, services);
       return () => {
         closeProperties();
         closeTree();
         tree.remove();
         properties.remove();
       };
     },
   };

Outside the shared shell, provide the same named services:

* ``stage`` implements ``StageService``: ``readHierarchy`` and ``setVisibility``.
* ``properties`` implements ``PropertyService``: ``inspect``, ``inspectLive``, ``write``, and
  ``isConnected``. Inspection separates metadata/value reads from demand for live simulation values.
* ``state`` implements ``PanelState``. It provides ``get`` and ``subscribe`` for ``session``,
  ``sim``, and ``capabilities``. Each subscription immediately delivers the current value.
* ``selection`` implements ``SelectionModel`` for the tree; the inspector needs only ``get`` and
  ``subscribe``. Related panels share one ordered selection.
* ``errors`` implements ``PanelErrors``: ``fail``, ``report``, and source-specific ``clearError``.

These interfaces and the mount option types are exported from the panels entry point. Different
service objects let instances read different hosts or use application-provided data. A stage tree
clears its shared selection when its world changes. Use a separate selection model for each world.
Share state and selection between a tree and inspector that should follow the same world and selection.

``PanelStateValues`` requires only these fields, rather than a complete application state. Each of
the three values can be ``null`` while unavailable:

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - State key
     - Required fields
   * - ``session``
     - ``session_id``
   * - ``sim``
     - ``generation``, ``run_state``, ``resetting``, and ``scene`` with ``loading``, ``path``,
       and ``error``
   * - ``capabilities``
     - ``renderer``, ``streams``, ``encodings``, ``history``, and ``verbs``

Both mount functions return an idempotent cleanup function. Call it before removing or replacing the
container. The optional ``signal`` also triggers cleanup. Cleanup removes the owned DOM, subscriptions,
listeners, and property inspection timer, cancels reads, and ignores late results. It does not clear
the shared selection or undo edits already submitted to the host. Pass ``isVisible`` to the property
inspector to pause its live inspection polling while hidden.

Connect the services to a host
------------------------------

Use one ``HostClient`` and one ``createSceneServices`` result per connection. The service factory does
not open a session or start polling. The embedding application owns connection setup, state updates,
selection, errors, and disconnection:

.. code-block:: javascript

   import { HostClient, createSceneServices } from '@isaacsim/application/services';

   const host = new HostClient();
   host.configure(hostUrl, launchToken);
   const connection = await host.connect();
   const { stage, properties } = createSceneServices(host);
   const hierarchy = await stage.readHierarchy('/World', 2);
   const values = await properties.inspect(['/World/Cube']);
   // Publish connection.session, connection.capabilities, and host.state() results
   // through your PanelState implementation before mounting connected panels.
   // Dispose the panels before disconnecting their host.
   host.disconnect();

The host adapter uses OV Sim Data reads for attribute values and host extensions for metadata and
live inspection demand. ``properties.write`` preserves edit ordering and receipt recovery. It uses
the host's next-activation editing policy; it is not a timestamped OV Sim Data write. Create the
services once and share them among panels that edit the same connection.

Hierarchy reads reuse capabilities advertised by the current connection, including when expanding
tree branches. ``host.capabilities()`` refreshes that advertisement from the host;
``host.capabilities({ refresh: false })`` reuses it, fetching only when none is available.
Changing or disconnecting the host clears the retained advertisement.

On a host configured with ``stage_writes=False``, ``capabilities.stage_writes`` is false. The host
marks property metadata as read-only, and the stage service disables visibility toggles. Selection,
inspection, and camera navigation remain available. Application-provided services can express the
same policy by setting ``Attribute.writable`` and ``TreeNode.can_hide`` to ``false``.

Live inspection currently keeps one request per host session. A request for a different selection
replaces that session's previous request. To show live values for different selections at the same
time, use separate connected ``HostClient`` instances and their corresponding state and services.

``HostClient`` currently connects with the constructor role and discovers exactly one simulation.
The browser SDK imports have no connection side effects. In a page outside the shared shell, use a
bundler or an import map that maps the panels and services names to the installed ``panels.js`` and
``services.js`` files in the renderer directory.

Choose a default layout
-----------------------

In the application's ``renderer/index.js``, import the shared bootstrap and your panel. Await
``startApp`` to load the enabled built-in panels and receive the application controller. Panels that
are not enabled do not load their implementation during startup.

.. code-block:: javascript

   import { startApp } from '@isaacsim/application/renderer';
   import { simulationSummary } from './panels/simulation-summary.js';

   const application = await startApp({
     id: 'my-tool',
     panels: ['stage', 'property', simulationSummary],
     layout: {
       type: 'split', direction: 'horizontal', children: [
         { panel: 'stage', size: 0.25 },
         { type: 'tabs', size: 0.75, panels: [
           'property', { panel: 'simulation-summary', instance: 'main' },
         ], active: 1 },
       ],
     },
   });

``panels`` accepts the built-in names ``stage``, ``property``, ``content``, and ``viewports``, as
well as imported custom definitions. Built-in stage, property, and content panels are singletons.
Custom panels support independently mounted instances.

A split uses ``horizontal`` or ``vertical`` and at least two children. Child ``size`` values are
positive relative weights. Omitted sizes default to one. A tab group contains panel references and
an optional zero-based ``active`` index. Every panel instance may appear only once in a layout.
Invalid declarations fail at startup with an error rather than rendering an empty dock.

Custom instances have keys such as ``simulation-summary@main``. Without an ``instance`` field, the
key is the panel definition's id. Use the returned controller to open, reveal, or close a custom
instance:

.. code-block:: javascript

   application.openPanel('simulation-summary@comparison');
   application.closePanel('simulation-summary@comparison');

The **Window > Panels** menu opens the default instance of a custom panel. The close button of
the dock releases a custom instance. You can open the instance again through the menu or application
code.

Managed viewports
-----------------

Enable ``viewports`` in ``panels``. In layouts, use ``{ panel: 'viewport:0' }``, ``viewport:1``, and
subsequent identifiers. These identifiers refer to managed viewport slots, rather than custom panel
instances. Layouts position viewports as those slots open. They do not create host views or set
their cameras. The viewport controls stay responsible for opening views and source selection. Hidden
viewport tabs release their active presentation subscriptions. Switching or resetting a workspace
keeps already-open viewports reachable in the new dock, even when the declared layout omits them.
Close their tabs explicitly to release their slots. Window teardown releases the live views without
changing the saved arrangement.

Named workspaces and saved layouts
----------------------------------

Use ``workspaces`` instead of ``layout`` to offer several arrangements:

.. code-block:: javascript

   await startApp({
     id: 'my-tool',
     panels: ['stage', 'property', simulationSummary],
     workspace: 'default',
     workspaces: {
       default: { title: 'Editing', layout: {
         type: 'tabs', panels: ['stage', 'property'],
       } },
       diagnostics: { title: 'Diagnostics', layout: {
         panel: 'simulation-summary', instance: 'diagnostics',
       } },
     },
   });

In both Electron and browser clients, **Window > Layouts** selects a workspace and marks the
current one with a check. **Window > Reset Layout** restores the current workspace's declared layout.
``application.switchWorkspace('diagnostics')`` selects a workspace through the API.
``application.resetLayout()`` resets the current one. Menu commands ``workspace:<id>`` and
``layout-reset`` give the same actions.

Set ``layoutEditing: false`` in the manifest to fix the declared layout. Users can still switch
tabs and workspaces, but cannot move, resize, close or open panels. The **Window > Panels** and
**Window > Reset Layout** menu items are hidden. A fixed layout neither restores nor writes saved
arrangements. The Python viewer sets it from ``ViewerConfig.layout_editing``.

Layout positions, split proportions, active tabs, and the selected workspace persist in local
browser storage, isolated by application id and workspace id. Keep these ids stable between
releases. Saved layouts use a version 1 envelope and a separate key for every workspace. The layout
API discards removed panels. For malformed data and unsupported formats, it uses the app default.
This layout API does not serialize panel content, cameras, or other application state.

Shared built-in panels remain mounted for the application's lifetime, including when a workspace
omits them. The library disposes custom instances that leave the workspace. To keep state after an
instance leaves the workspace, you should store that state outside the mounted instance.

Panel lifecycle policies
------------------------

Built-in panels and custom panels use the same registry. Set ``singleton: true`` on a definition to
reject named instances. Set ``retain: true`` to preserve its container and state while it is absent
from the workspace. At application disposal, the library aborts and cleans up retained instances.
The default is to dispose instances when they leave the layout.

``services.isVisible()`` reports whether the instance is in the active layout and selected tab. When
the instance is hidden, use this method to prevent expensive work. Use ``services.signal`` to
unsubscribe on disposal. The built-in property inspector uses this visibility policy to suspend its
polling while hidden. Viewport providers share registry lookup, visibility, and disposal, while
their provider manages opening and releasing host resources.

If a panel throws during mounting, its tab displays the error and remains closable. Other panels and
the workspace controls still load. Close the failed panel. Then open it again to retry the mount
operation.

Place panels around the workspace
---------------------------------

Panels use ``placement: 'dock'`` by default and participate in workspace layouts. Set ``placement``
to ``left``, ``right``, ``top``, or ``bottom`` to mount a panel along that edge instead. Edge panels
are single instances, remain visible across workspace changes, and use the same mount, abort signal,
and cleanup lifecycle as dock panels. They are not included in workspace trees or the dock's Open
panel menu.

The built-in ``toolbar`` is a left-edge panel. To enable it, include ``'toolbar'`` in ``panels``.
For a viewport without the control strip, omit it. ``sim_viewer`` includes it, while the attached
Python viewer defaults to ``ViewerConfig(panels=["viewports"])``. The toolbar shows the simulation
controls that the host supports. Selecting the toolbar does not add simulation services to an
image-only host.

Custom controls use the same contract::

   await startApp({
     panels: ['viewports', {
       id: 'tools', title: 'Tools', placement: 'left',
       mount(element, { signal }) {
         const button = document.createElement('button');
         button.textContent = 'Capture';
         button.addEventListener('click', capture, { signal });
         element.append(button);
       },
     }],
   });

List multiple panels for an edge in their desired display order. Empty edge regions consume no
space. For a Python application, register custom definitions with ``startViewer``. Select their IDs
with ``ViewerConfig(panels=[...])``.
