import { isSimulationState } from './contracts.js';
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Wiring only: `startApp(manifest)` is the whole renderer bootstrap.
//
// The renderer holds no engine handle and no simulation state of its own: every control
// submits a command and every readout comes from /state. This file mounts the panes the
// app's manifest names, owns the session lifecycle and the poll loop, and does nothing
// else -- the panes subscribe to state.ts and never see each other.
//
// Manifest schema (the renderer half; see app-manifest.cts for the main-process half):
//
//   id             string     short, stable app id; namespaces stored layout. Default 'app'
//   title          string     document title
//   panels         array      built-in names or custom {id, title, mount} definitions
//   layout         object?    declarative split/tab/panel tree
//   workspaces     object?    {id: {title, layout}} instead of layout
//   workspace      string?    initial workspace id (an editable layout's saved selection takes precedence)
//   layoutEditing  boolean?   false fixes the declared layout: no moving, resizing, closing or opening
//                             panels, and no saved arrangement. Default true
//   menus          object[]   [{label, items: [{label, verb}]}] for the in-page menu bar,
//                             shown only where there is no native menu
//   commands       object?    {verb: handler} handled in the client instead of the host
//   routes         object?    extra host routes for api.call(); see api.registerRoutes

import type { BuiltinPanel, HostState, RendererManifest, PanelDefinition } from './contracts.js';

import * as api from './api.js';
import * as state from './state.js';
import * as selection from './selection.js';
import * as commands from './commands.js';
import * as storage from './storage.js';
import * as viewports from './panes/viewports.js';
import { BUILTIN_PANELS, builtinPanels, revealContent } from './builtin-panels.js';
import * as statusbar from './panes/statusbar.js';
import { initDock, switchWorkspace, resetLayout, openPanel, closePanel, disposePanels } from './dock.js';
import { createPanelRegistry, validatePanels } from './panel-registry.js';
import { compileLayout, workspaceKey } from './workspaces.js';
import { createWorkspaceMenu } from './workspace-controls.js';
import * as menubar from './panes/menubar.js';
import { installHostBridge } from './host-bridge.js';
import { connectRefusal, nextAttemptAfter, shouldOpenSession } from './session-retry.js';
import { pollDecision, supervisionAction } from './poll-policy.js';

// Built-in definitions are registered through the same lifecycle as custom panels.
// `viewports` enables the dynamic provider and its source picker.
export const PANES = Object.freeze({ ...BUILTIN_PANELS, viewports: { id: 'viewports' } });

//: Verbs the framework handles in the client, and the pane that has to be enabled for
//: each (null for app-level commands). Any other menu verb is either the app's own (manifest `commands`) or a command
//: submitted to the host.
export const BUILTIN_COMMANDS = Object.freeze({
  browse: 'content',
  viewport: 'viewports',
  'viewport-source': 'viewports',
  'save-as': null,
});

const POLL_INTERVAL_MS = 200;

//: Set while the poll loop should keep running. Not a timer handle: the loop waits for
//: each reply before scheduling the next, so there is nothing to cancel, only a flag to
//: stop on.
let polling = false;
//: Bumped whenever polling starts or stops, so a reply that outlived its session is
//: dropped instead of published. See refresh().
let pollGeneration = 0;
let configured = false;
//: Earliest time another session attempt may be made. See session-retry.ts.
let nextConnectAt = 0;

//: Whether the last poll saw a scene switch in progress. A switch replaces every
//: View and stream, so its END is when the viewports have to rebind.
let seenSceneLoading: boolean | null = null;

async function refresh() {
  // `polling` is read again after the await: closeSession() can run while this request is
  // in flight, and publishing its answer afterwards puts a live sim payload next to a null
  // session -- the stage pane then re-fetches a tree from a host that is gone, and the
  // readouts show a run state for a host nobody is connected to.
  const generation = pollGeneration;
  const started = performance.now();
  state.set('hostLatency', { ...state.get('hostLatency'), pendingSince: started });
  try {
    const payload = await api.state();
    if (generation !== pollGeneration) return;
    state.set('hostLatency', { roundTripMs: performance.now() - started, pendingSince: null });
    const previousGeneration = state.get('sim')?.generation ?? null;
    const capabilities = state.get('capabilities');
    if (capabilities && JSON.stringify(capabilities.viewport_sources) !== JSON.stringify(payload.viewport_sources)) {
      state.set('capabilities', { ...capabilities, viewport_sources: payload.viewport_sources });
    }
    if (!isSimulationState(payload)) {
      state.set('sim', null);
      state.set('scene', null);
      state.clearError('state');
      return;
    }
    state.set('sim', payload);
    state.clearError('state');
    const loading = payload.scene.loading;
    const decision = pollDecision({
      loading,
      seenLoading: seenSceneLoading,
      generation: payload.generation,
      seenGeneration: previousGeneration,
    });
    // Published on the transitions only, not on every poll: this is an event the viewports
    // act on once each way, and re-announcing "still loading" five times a second would
    // have each of them tear down and rebuild a placeholder they are already showing.
    // A replacement between polls must release the previous stream before rebinding.
    if (decision.missedSwitch) state.set('scene', { ...payload.scene, loading: true });
    if (decision.announceScene) state.set('scene', payload.scene);
    seenSceneLoading = loading;
    if (decision.republish) {
      const capabilities = await api.capabilities();
      if (generation !== pollGeneration) return;
      // Republished, so every viewport re-binds. This is how a viewport recovers from a
      // scene switch, which tore its stream down.
      state.set('capabilities', capabilities);
    }
  } catch (error) {
    if (generation !== pollGeneration) return;
    state.set('hostLatency', null);
    state.fail('state', error);
  }
}

/**
 * Poll /state until told to stop, one request at a time.
 *
 * A `setInterval` fires on a schedule whether or not the previous reply has arrived, so a
 * slow host produced overlapping requests that could resolve out of order -- and each one
 * calls `state.set('sim', ...)` unconditionally, so an older payload landing second walks
 * the run state, sim time and step count backwards. This host has been measured taking
 * 38 s to answer under load, which is exactly when a viewer must not start lying about
 * where the simulation is.
 *
 * Waiting for each reply also means a struggling host is asked less often rather than
 * more, instead of accumulating a backlog of requests it is already failing to serve.
 */
async function pollState() {
  while (polling) {
    await refresh();
    if (!polling) return;
    // Retry a session we do not have. Under Electron the supervisor re-fires `ready` and
    // this rarely matters; a browser hears about supervision exactly ONCE, because
    // host-bridge.ts publishes an `onStatus` that never fires. So if that single
    // openSession() fails -- host not listening yet, a transient error, a CORS refusal --
    // `sessionId` stays null for the life of the page while /state polling keeps
    // succeeding, and every pane looks live. `commands.ts` returns early on a null
    // session, so every toolbar button and menu item is a no-op until someone reloads.
    //
    // Whether to try, and how long to wait after a refusal, are in session-retry.ts so
    // they can be asserted without running the whole client.
    if (shouldOpenSession({ hasSession: Boolean(api.session()), now: Date.now(), nextAttemptAt: nextConnectAt })) {
      const opened = await openSession();
      nextConnectAt = nextAttemptAfter(opened, Date.now(), Boolean(state.get('connectRefusal')));
      if (!polling) return;
    }
    await new Promise((resolve) => setTimeout(resolve, POLL_INTERVAL_MS));
  }
}

/**
 * Open a session, and report whether it took.
 *
 * The generation is captured BEFORE the request and checked before anything is
 * published, which is the only place it works. Checking it at the call site instead
 * looked equivalent and was not: `api.connect()` sets the session id and both
 * `state.set` calls run before control ever returns there, so a disconnect that landed
 * mid-flight left the store holding a live session for a host the client had already
 * left -- `commands.ts` would then submit verbs against it, and the host would leak the
 * session until it expired.
 *
 * @returns True when a session was opened and published.
 */
async function openSession() {
  const generation = pollGeneration;
  try {
    const { capabilities, session } = await api.connect();
    // Nothing before this line has touched the store; `api.connect()` has, so hand the
    // stale session back rather than leaving it as this client's current one.
    if (generation !== pollGeneration) {
      api.disconnect();
      return false;
    }
    state.set('capabilities', capabilities);
    state.set('session', session);
    state.set('connectRefusal', null);
    state.clearError('connect');
    return true;
  } catch (error) {
    if (generation !== pollGeneration) return false;
    // A refusal is about this page's URL, so say what to open instead of only the host's code.
    const refusal = connectRefusal(error);
    state.set('connectRefusal', refusal);
    if (refusal) state.report('connect', `connect: ${refusal}`);
    else state.fail('connect', error);
    return false;
  }
}

function closeSession() {
  api.disconnect();
  // The next host is a different host; it has refused nothing yet.
  nextConnectAt = 0;
  state.set('connectRefusal', null);
  state.set('session', null);
  state.set('capabilities', null);
  state.set('sim', null);
  state.set('hostLatency', null);
  selection.clear();
}

/**
 * React to the host's supervision state.
 *
 * Guarded on `configured`: the main process can report "ready" before it has told us the
 * URL, and connecting against a null base would fail for a reason that has nothing to do
 * with the host.
 */
function onHostStatus({ status, detail }: Pick<HostState, 'status'> & Partial<HostState>) {
  state.set('host', { status, detail: detail ?? '' });
  const action = supervisionAction(status, { configured, polling });
  if (action === 'open') {
    polling = true;
    pollGeneration += 1;
    openSession().then((opened) => {
      // Only a refusal changes the loop's first retry; it would be refused the same way.
      if (!opened && state.get('connectRefusal')) nextConnectAt = nextAttemptAfter(false, Date.now(), true);
      return pollState();
    });
  } else if (action === 'close') {
    polling = false;
    pollGeneration += 1;
    closeSession();
  }
}

/**
 * Validate the renderer manifest and fill in its defaults.
 */
export function normalizeAppManifest(manifest: RendererManifest) {
  if (!manifest || typeof manifest !== 'object') throw new TypeError('manifest must be an object');
  const list = <K extends 'panels' | 'initialSources' | 'menus'>(name: K): NonNullable<RendererManifest[K]> => {
    const value = manifest[name] ?? [];
    if (!Array.isArray(value)) throw new TypeError(`manifest.${name} must be an array`);
    return value as NonNullable<RendererManifest[K]>;
  };
  if (Object.hasOwn(manifest, 'panes')) throw new TypeError('Use manifest.panels; manifest.panes is not supported');
  const registered = list('panels');
  const panes = registered.filter((panel): panel is BuiltinPanel => typeof panel === 'string');
  if (new Set(panes).size !== panes.length) throw new Error('Duplicate built-in panel');
  const panels = validatePanels(
    registered.filter((panel) => typeof panel !== 'string'),
    Object.keys(PANES),
  );
  const panelDefinitions = new Map(panels.map((panel) => [panel.id, panel]));
  const known = (key: string) => {
    if (panes.some((pane) => pane === key) && key !== 'viewports') {
      return ((BUILTIN_PANELS as Record<string, PanelDefinition>)[key]?.placement ?? 'dock') === 'dock';
    }
    if (panes.includes('viewports') && /^viewport:\d+$/.test(key)) return true;
    const panel = panelDefinitions.get(key.split('@')[0] ?? '');
    return Boolean(
      panel &&
      (panel.placement ?? 'dock') === 'dock' &&
      /^[\w.-]+(?:@[\w.-]+)?$/.test(key) &&
      (!key.includes('@') || !panel.singleton),
    );
  };
  const workspaceDeclarations = manifest.workspaces ?? { default: { title: 'Default', layout: manifest.layout } };
  if (
    !workspaceDeclarations ||
    typeof workspaceDeclarations !== 'object' ||
    Array.isArray(workspaceDeclarations) ||
    !Object.keys(workspaceDeclarations).length
  )
    throw new TypeError('workspaces must be a nonempty object');
  if (manifest.workspaces && manifest.layout) throw new Error('Specify layout or workspaces, not both');
  const workspaces: Record<string, ReturnType<typeof compileLayout> | null> = Object.create(null);
  const workspaceTitles: Record<string, string> = Object.create(null);
  for (const [id, definition] of Object.entries(workspaceDeclarations)) {
    workspaceKey('', id);
    if (!definition || typeof definition !== 'object') throw new TypeError('Invalid workspace definition');
    workspaces[id] = definition.layout ? compileLayout(definition.layout, known) : null;
    workspaceTitles[id] = definition.title ?? id;
  }
  const workspace = manifest.workspace ?? Object.keys(workspaces)[0]!;
  if (manifest.layoutEditing !== undefined && typeof manifest.layoutEditing !== 'boolean')
    throw new TypeError('manifest.layoutEditing must be a boolean');
  if (!Object.hasOwn(workspaces, workspace)) throw new Error(`Unknown workspace '${workspace}'`);
  for (const pane of panes) {
    if (!Object.hasOwn(PANES, pane)) throw new Error(`unknown pane '${pane}'`);
  }
  for (const removed of ['toolbar', 'transport']) {
    if (Object.hasOwn(manifest, removed)) throw new TypeError(`Use panels; manifest.${removed} is not supported`);
  }
  const initialSources = list('initialSources');
  if (initialSources.some((id) => typeof id !== 'string' || !id))
    throw new TypeError('Invalid initial viewport source');
  const menus = list('menus');
  // A built-in verb whose pane is off would otherwise be submitted to the host as a
  // command, and fail only when someone clicks it.
  for (const item of menus.flatMap((menu) => menu.items ?? [])) {
    const pane = Object.hasOwn(BUILTIN_COMMANDS, item.verb)
      ? (BUILTIN_COMMANDS as Record<string, BuiltinPanel | null>)[item.verb]
      : null;
    if (pane && !panes.includes(pane)) {
      throw new Error(`menu verb '${item.verb}' needs the '${pane}' pane enabled`);
    }
  }
  return {
    id: manifest.id ?? 'app',
    title: manifest.title ?? '',
    builtinPanels: panes,
    initialSources,
    menus,
    commands: manifest.commands ?? {},
    routes: manifest.routes ?? {},
    panels,
    workspaces,
    workspaceTitles,
    workspace,
    layoutEditing: manifest.layoutEditing ?? true,
  };
}

/**
 * Start the renderer for one app. Call once, from the app's renderer entry.
 *
 * @param appManifest See the schema at the top of this file.
 */
export async function startApp(appManifest: RendererManifest) {
  const manifest = normalizeAppManifest(appManifest);
  if (manifest.title) document.title = manifest.title;
  storage.setNamespace(manifest.id);
  api.registerRoutes(manifest.routes);
  const enabled = new Set(manifest.builtinPanels);

  // Under Electron preload.cts has already published the real bridge and this is a
  // no-op; in a browser it supplies the fallback, without which the dereferences below
  // throw. No module touches window.simHost at import time, so this is early enough.
  //
  // Desktop menus expose Electron commands through the same in-page controls.
  const browserBridgeInstalled = installHostBridge();
  const menuCommands = commands.deferMenuCommands();
  window.simHost.onMenuCommand(menuCommands.dispatch);

  // BEFORE the panes mount, not after. viewports.ts opens slot 0 while it is mounting --
  // its capabilities subscription fires on registration -- and that open has to find a
  // dock to place itself in.
  //
  // Safe in the other direction because panes hold their ELEMENTS, not their positions:
  // each resolves by id at mount and does not care that the dock has since reparented it.
  const definitions = [...(await builtinPanels(manifest.builtinPanels)), ...manifest.panels];
  const panels = createPanelRegistry(definitions, {
    document,
    services: {
      api,
      worldState: api.worldState,
      stage: api.stage,
      properties: api.properties,
      errors: state,
      state,
      selection,
      commands,
      openPanel,
      closePanel,
    },
  });
  panels.mountRegions(document);
  const savedWorkspace = storage.read(`${storage.DOCK_KEY}.active`, null)?.workspace;
  // A fixed layout opens on its declared workspace and leaves the saved selection to editable sessions.
  const initialWorkspace =
    manifest.layoutEditing && typeof savedWorkspace === 'string' && Object.hasOwn(manifest.workspaces, savedWorkspace)
      ? savedWorkspace
      : manifest.workspace;
  let updateWorkspaceControl: (name: string) => void = () => {};
  initDock(document, {
    viewports: enabled.has('viewports'),
    editable: manifest.layoutEditing,
    panels,
    workspaces: manifest.workspaces,
    workspace: initialWorkspace,
    onWorkspace: (name: string) => {
      if (manifest.layoutEditing) storage.write(`${storage.DOCK_KEY}.active`, { workspace: name });
      updateWorkspaceControl(name);
    },
  });
  window.addEventListener('pagehide', (event) => {
    if (!event.persisted) disposePanels();
  });

  let viewportAvailability: (verb: string) => { canOpen: boolean; short?: string; hint?: string } | null = () => null;
  if (enabled.has('viewports')) {
    const viewportControls = viewports.mount(document, {
      initialSources: manifest.initialSources,
      // Keep native menus in sync with the page's current host/factory availability.
      onCapacity: ({ canOpen, short }: { canOpen: boolean; short: string }) =>
        window.simHost.reportViewports(canOpen, short),
    });
    // Native availability arrives over IPC; a click can race a host disconnect.
    commands.register('viewport', () => {
      if (!viewportControls.open()) {
        state.fail('viewport', new Error(viewportControls.capacity().hint));
      }
    });
    commands.register('viewport-source', viewportControls.chooseSource);
    //: Asked as the menu opens rather than when it is built: viewports come and go while
    //: the window is up, so a value captured at mount would be wrong by the first click.
    viewportAvailability = (verb) => (verb === 'viewport' ? viewportControls.capacity() : null);
  }
  const authoringExport = manifest.menus.some((menu) => menu.items.some((item) => item.verb === 'save-as'))
    ? (await import('./authoring.js')).mountAuthoringExport((canSave: boolean) =>
        window.simHost.reportAuthoring(canSave),
      )
    : null;
  if (authoringExport) commands.register('save-as', authoringExport.saveAs);
  const availability = (verb: string) => authoringExport?.availability(verb) ?? viewportAvailability(verb);
  statusbar.mount();
  if (enabled.has('content')) {
    commands.register('browse', () => {
      openPanel('content');
      revealContent();
    });
  }
  for (const [verb, handler] of Object.entries(manifest.commands)) {
    commands.register(verb, handler);
  }

  // The renderer draws the outline, so the selection has to reach it. Subscribed once
  // here rather than per viewport: the SDK replaces one renderer-owned selection shared
  // across views, so a subscription per pane would send N identical requests to say one
  // thing. Fire and forget: a missed one costs a stale outline until the next click.
  selection.subscribe(() => {
    if (!configured) return;
    api.selectInViewport(selection.get()).catch(() => {
      /* the outline is not the truth */
    });
  });

  // Two menus, one handler: commands.dispatch runs a registered client verb or submits
  // the verb to the host, whichever menu invoked it.
  const workspaceMenu = createWorkspaceMenu({
    editable: manifest.layoutEditing,
    titles: manifest.workspaceTitles,
    current: initialWorkspace,
    panels: definitions.filter((panel) => (panel.placement ?? 'dock') === 'dock'),
    switchWorkspace,
    resetLayout,
    openPanel,
  });
  updateWorkspaceControl = workspaceMenu.update;
  const desktopMenus = await window.simHost.menus();
  if (desktopMenus !== null) {
    const menuBar = menubar.createDesktopMenuBar(window.simHost);
    commands.register('menu-bar-toggle', menuBar.toggle);
    commands.register('menu-bar-focus', menuBar.focus);
    menuBar.mount(desktopMenus, workspaceMenu.menus);
  } else if (browserBridgeInstalled || workspaceMenu.menus.length) {
    menubar.mount({
      menus: manifest.menus,
      onCommand: commands.dispatch,
      availability,
      localMenus: workspaceMenu.menus,
    });
  }
  commands.register('layout-reset', resetLayout);
  for (const name of Object.keys(manifest.workspaces))
    commands.register(`workspace:${name}`, () => switchWorkspace(name));
  menuCommands.activate();
  window.simHost.onStatus(onHostStatus);

  (async () => {
    api.configure(await window.simHost.url(), await window.simHost.token());
    configured = true;
    onHostStatus({ status: await window.simHost.status() });
  })().catch((error) => state.fail('host', error));
  return { switchWorkspace, resetLayout, openPanel, closePanel };
}
