// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Application-wide compatibility facade and host extension routes.
// HostClient owns HTTP; scene-services adapts data and editing for stage/property panels.

import * as decode from './api-protocol.js';
import { rendererState } from './host-protocol.js';
import { record, type Decoder } from './protocol.js';
import type * as Protocol from './api-contracts.js';
import type { DataValue } from './desktop-contracts.js';
import { isSimulationAction, type RendererManifest, type SimulationAction } from './contracts.js';
import type { RequestOptions } from './host-client.js';
import { randomId } from './id.js';
import {
  HostClient,
  confirmReplaced,
  wasReplaced as clientWasReplaced,
  worldContext as clientWorldContext,
  type WorldContext,
} from './host-client.js';
import { ApiError, errorCode } from './errors.js';
export { REQUEST_TIMEOUT_MS } from './host-client.js';
import { createSceneServices } from './scene-services.js';
import { standardViewAngles, navigateCamera, writeCameraPose, readCameraPose } from './camera-navigation.js';

// Existing modules share one instance; embedded applications may own independent HostClients.
const client = new HostClient();
/** A Stop waiting for the host's answer; it settles after the client recorded whether the simulation was replaced. */
interface PendingStop {
  connection: number;
  session: string;
  simulationId: string;
  settled: Promise<void>;
  settle(): void;
}
const pendingStops = new Set<PendingStop>();
export function configure(...args: Parameters<HostClient['configure']>) {
  clearCameras();
  pendingStops.clear();
  client.configure(...args);
}
export const base = client.base.bind(client);
export const session = client.session.bind(client);
export const request = client.request.bind(client);
/** The connection, session and last discovered simulation a request starts with; see host-client.ts. */
export const worldContext = () => clientWorldContext(client);
/** Whether the connection and session of `context` are still current and confirmed `simulationId` replaced. */
export const wasReplaced = (context: WorldContext, simulationId: string) =>
  clientWasReplaced(client, context, simulationId);

/** The answer of a Stop of `simulationId` still in flight on the connection and session of `context`, if current. */
export function pendingStop(context: WorldContext, simulationId: string): Promise<void> | null {
  const now = worldContext();
  if (now.connection !== context.connection || now.session !== context.session) return null;
  for (const stop of pendingStops) {
    const sameSession = stop.connection === context.connection && stop.session === context.session;
    if (sameSession && stop.simulationId === simulationId) return stop.settled;
  }
  return null;
}
const authoring = client.authoring.bind(client);
export const connect = client.connect.bind(client);
export function disconnect() {
  clearCameras();
  pendingStops.clear();
  client.disconnect();
}
export const capabilities = client.capabilities.bind(client);
export const state = client.state.bind(client);
export const worldState = client.worldState;
export const { stage, properties } = createSceneServices(client);

/** Typed HTTP boundary; endpoint contracts describe the host's serialized responses. */
async function json<T>(path: string, decode: Decoder<T>, options?: RequestOptions): Promise<T> {
  return decode(await request(path, options), path.split('?')[0]!);
}

/** POST `body` as JSON. Every write route in this API has this shape. */
function post(path: string, body: unknown): Promise<unknown>;
function post<T>(path: string, body: unknown, decode: Decoder<T>): Promise<T>;
function post(path: string, body: unknown, decode: Decoder<unknown> = record): Promise<unknown> {
  return json(path, decode, { method: 'POST', body: JSON.stringify(body) });
}

/** Source-independent viewport subscriptions, scoped to the connected session. */
export function managedViewports() {
  return json(`/managed-viewports?session=${encodeURIComponent(authoring())}`, decode.managedViewports);
}

export function changeManagedViewport(action: string, body: Record<string, unknown>) {
  return post(`/managed-viewports/${action}?session=${encodeURIComponent(authoring())}`, body);
}

/** Submit an authoring interaction; the host enforces constructor rights. */
export function editVisualizer(action: string, body: Record<string, unknown>) {
  return post(`/visualizer/${action}?session=${encodeURIComponent(authoring())}`, body);
}

/**
 * Outline these prims in every viewport. Replaces the whole selection.
 *
 * The whole set every time, not a delta -- which is what the host takes and what
 * `selection.ts` already holds, so neither side diffs anything or can drift.
 */
export async function selectInViewport(paths: readonly string[]) {
  return post(`/selection?session=${session() || ''}`, { paths });
}

/**
 * Ask which prims are under a point in a viewport.
 *
 * `point` is normalized to the RENDERED FRAME, not to the pane -- see `contentPoint` in
 * panes/viewport-camera.ts for why those differ.
 *
 * Throws like every other call here, including on 409 `pick_superseded`, which the host
 * returns while the simulation is playing: the frame moved on before the provider could
 * answer. That is retryable rather than broken, and the caller decides.
 */
export async function pick(view: number | string, point: Protocol.PickRequest) {
  if (typeof view === 'string') {
    return post(`/managed-viewports/pick?session=${session() || ''}`, { id: view, request: point }, decode.pick);
  }
  return post(`/pick?view=${view}&session=${session() || ''}`, point, decode.pick);
}

/** Submit a simulation control action for the current world. */
export async function submit(verb: SimulationAction, args: Record<string, unknown> = {}) {
  const owner = session();
  if (!owner) throw new Error('not connected');
  if (!isSimulationAction(verb)) throw new TypeError(`Unknown simulation action: ${verb}`);
  if (Object.keys(args).some((key) => verb !== 'step' || key !== 'count'))
    throw new TypeError('Only step accepts a count argument');
  const host = base();
  const { connection } = worldContext();
  const { simulation_id: simulationId } = await worldState.describe();
  if (session() !== owner || base() !== host) throw new DOMException('The host connection changed', 'AbortError');
  const action = verb === 'play' ? 'resume' : verb;
  let stop: PendingStop | null = null;
  if (action === 'stop') {
    let settle = () => {};
    const settled = new Promise<void>((resolve) => (settle = () => resolve()));
    stop = { connection, session: owner, simulationId, settled, settle };
    pendingStops.add(stop);
  }
  // Keep the observed world identity. Never replay a mutation against a replacement world.
  try {
    const result = await request(
      `/simulations/${encodeURIComponent(simulationId)}:${action}?session=${encodeURIComponent(owner)}`,
      {
        method: 'POST',
        body: JSON.stringify(args),
      },
    );
    if (action === 'stop' && session() === owner && base() === host) {
      confirmReplaced(client, simulationId, connection);
      client.invalidateSimulation();
    }
    return result;
  } catch (error) {
    if (errorCode(error) === 'NOT_FOUND' && session() === owner && base() === host) {
      confirmReplaced(client, simulationId, connection);
      client.invalidateSimulation();
    }
    throw error;
  } finally {
    if (stop) {
      pendingStops.delete(stop);
      stop.settle();
    }
  }
}

/**
 * Admit a non-blocking switch to another render mode. Name the renderer when two renderers offer
 * a mode of the same name.
 */
export async function setRenderer(mode: string, view = 0, renderer?: string) {
  if (!session()) throw new Error('not connected');
  const body = renderer === undefined ? { mode } : { mode, renderer };
  return post(`/renderer?view=${view}&session=${session()}`, body, rendererState);
}

/**
 * Every AOV relevant to one viewport, with publication and displayability state.
 *
 * A report, never a request: reading this must not create a sensor or render product,
 * enable an output, or change any production rate.
 */
export async function renderVars(view = 0) {
  return json(`/rendervars?view=${view}&session=${encodeURIComponent(authoring())}`, decode.renderVars);
}

/** Explicitly open an authored color output; null restores the interactive viewport. */
export async function selectOutput(resultId: string | null, view = 0) {
  if (!session()) throw new Error('not connected');
  return post(`/rendervars?view=${view}&session=${session()}`, { result_id: resultId }, rendererState);
}

// Navigation locks are client preferences, scoped to a connection and viewport binding.
const cameraLocks = new Map<
  string,
  { active: string | null; locked: boolean; state: Omit<Protocol.CameraState, keyof Protocol.CameraLock> }
>();
function withCameraLock(
  key: string,
  value: Omit<Protocol.CameraState, keyof Protocol.CameraLock>,
): Protocol.CameraState {
  let lock = cameraLocks.get(key);
  if (!lock || lock.active !== value.active) {
    lock = { active: value.active, locked: Boolean(value.active), state: value };
    cameraLocks.set(key, lock);
  }
  lock.state = value;
  return { ...value, locked: lock.locked, lockable: Boolean(value.active) };
}

/** Apply the viewport's navigation lock to a state without remembering that state. */
function lockView(key: string, value: Omit<Protocol.CameraState, keyof Protocol.CameraLock>): Protocol.CameraState {
  const lock = cameraLocks.get(key);
  const locked = lock && lock.active === value.active ? lock.locked : Boolean(value.active);
  return { ...value, locked, lockable: Boolean(value.active) };
}

/** The simulation a camera-state read addressed, filled in once the read has discovered it. */
export interface CameraRead {
  simulationId?: string;
}

/** Read published camera state, joining pending navigation before refreshing it. */
export async function cameraState(view = 0, read: CameraRead = {}): Promise<Protocol.CameraState> {
  const owner = session(),
    host = base();
  const key = JSON.stringify([host, owner, view]);
  const pending = cameraQueues.get(key);
  if (pending) {
    // A failed gesture does not make a state read fail; rediscover if the failure invalidated the cache.
    await pending.catch(() => {});
    requireCameraConnection(owner, host);
    if (cameraQueues.has(key)) return cameraState(view, read);
    const cached = cameraStates.get(key);
    if (cached) {
      const { simulation_id: simulationId } = await worldState.describe();
      requireCameraConnection(owner, host);
      if (cached === cameraStates.get(key) && cached.simulationId === simulationId)
        return withCameraLock(key, cached.state);
    }
  }
  return readCameraState(view, key, owner, host, read);
}

function requireCameraConnection(owner: string | null, host: string | null) {
  if (session() !== owner || base() !== host) throw new DOMException('The host connection changed', 'AbortError');
}

async function readCameraState(
  view: number,
  key: string,
  owner: string | null,
  host: string | null,
  read: CameraRead = {},
) {
  const epoch = cameraEpoch(key);
  const previous = cameraStates.get(key);
  const previousState = previous?.state;
  const descriptor = await worldState.describe();
  read.simulationId = descriptor.simulation_id;
  requireCameraConnection(owner, host);
  const configuration = await json(
    `/viewport?view=${view}&session=${encodeURIComponent(authoring())}`,
    decode.viewportConfiguration,
  );
  const discovered = await readCameraPose(
    worldState,
    configuration,
    descriptor.simulation_id,
    previous?.simulationId === descriptor.simulation_id ? previousState : undefined,
  );
  requireCameraConnection(owner, host);
  if (epoch !== cameraEpoch(key)) {
    // Navigation, binding, or a failed write changed this camera during the read; never restore an older pose.
    const current = cameraStates.get(key);
    if (current?.simulationId === descriptor.simulation_id) return withCameraLock(key, current.state);
    return lockView(key, discovered);
  }
  const next = withCameraLock(key, discovered);
  setCameraState(key, { simulationId: descriptor.simulation_id, state: next });
  return next;
}

function validateNavigation(current: Protocol.CameraState, operations: Protocol.CameraOperations) {
  if (
    Object.keys(operations).some(
      (key) => !['orbit', 'look', 'pan', 'dolly', 'fly', 'standard_view', 'frame'].includes(key),
    )
  )
    throw new TypeError('Unsupported camera operation');
  if (operations.standard_view !== undefined) {
    standardViewAngles(operations.standard_view);
    return;
  }
  if (current.active && current.locked)
    throw new ApiError('Navigation is locked; unlock this viewport to move the camera', 'navigation_locked');
  if (operations.frame !== undefined) {
    if (!operations.frame.length) throw new Error('Nothing is selected to frame');
    if (operations.frame.some((path) => typeof path !== 'string' || !path.startsWith('/')))
      throw new TypeError('frame requires absolute prim paths');
  } else navigateCamera(current, operations);
}

async function bindCamera(
  path: string | null,
  view: number,
  owner: string,
  key: string,
  simulationId: string,
  previous: Protocol.CameraState,
) {
  const configuration = await post(
    `/viewport?view=${view}&session=${encodeURIComponent(owner)}`,
    { camera: path },
    decode.viewportConfiguration,
  );
  setCameraState(key, undefined);
  cameraLocks.delete(key);
  return withCameraLock(key, await readCameraPose(worldState, configuration, simulationId, previous));
}

const cameraQueues = new Map<string, Promise<Protocol.CameraState>>();
const cameraStates = new Map<string, { simulationId: string; state: Protocol.CameraState }>();
// Every queued change to a camera advances its epoch, so a refresh that overlapped one does not cache its read.
const cameraEpochs = new Map<string, number>();
let cameraResets = 0;

function cameraEpoch(key: string) {
  return `${cameraResets}:${cameraEpochs.get(key) ?? 0}`;
}

function setCameraState(key: string, entry: { simulationId: string; state: Protocol.CameraState } | undefined) {
  cameraEpochs.set(key, (cameraEpochs.get(key) ?? 0) + 1);
  if (entry) cameraStates.set(key, entry);
  else cameraStates.delete(key);
}

function clearCameras() {
  cameraResets++;
  cameraEpochs.clear();
  cameraStates.clear();
  cameraLocks.clear();
}

/** Serialize viewport navigation and publish camera poses through the data API. */
export function camera(operations: Protocol.CameraOperations, view = 0): Promise<Protocol.CameraState> {
  const owner = session(),
    host = base();
  if (!owner) return Promise.reject(new Error('not connected'));
  const key = JSON.stringify([host, owner, view]);
  const input = structuredClone(operations);
  let localRefusal = false;
  const pending = (cameraQueues.get(key)?.catch(() => {}) ?? Promise.resolve())
    .then(async () => {
      requireCameraConnection(owner, host);
      if (input.lock !== undefined && typeof input.lock !== 'boolean') {
        localRefusal = true;
        throw new TypeError('lock requires a boolean');
      }
      const local = cameraLocks.get(key);
      if (input.lock !== undefined && local) {
        local.locked = Boolean(local.active) && input.lock;
        const next = withCameraLock(key, local.state);
        const cached = cameraStates.get(key);
        if (cached) setCameraState(key, { ...cached, state: next });
        return next;
      }
      const descriptor = await worldState.describe();
      requireCameraConnection(owner, host);
      const cached = cameraStates.get(key);
      let current =
        cached?.simulationId === descriptor.simulation_id
          ? cached.state
          : await readCameraState(view, key, owner, host);
      requireCameraConnection(owner, host);
      if (input.lock !== undefined) {
        cameraLocks.set(key, { active: current.active, locked: Boolean(current.active) && input.lock, state: current });
        const next = withCameraLock(key, current);
        setCameraState(key, { simulationId: descriptor.simulation_id, state: next });
        return next;
      }
      if (input.bind !== undefined) {
        const next = await bindCamera(input.bind, view, owner, key, descriptor.simulation_id, current);
        setCameraState(key, { simulationId: descriptor.simulation_id, state: next });
        return next;
      }
      try {
        validateNavigation(current, input);
      } catch (error) {
        localRefusal = true;
        throw error;
      }
      if (input.standard_view !== undefined && current.active) {
        current = await bindCamera(null, view, owner, key, descriptor.simulation_id, current);
      }
      const entry = { simulationId: descriptor.simulation_id, state: current };
      setCameraState(key, entry);
      const written = await writeCameraPose(worldState, current, input, descriptor.simulation_id, view);
      requireCameraConnection(owner, host);
      // Store the result unconditionally; any refresh that read during the write sees the advanced epoch.
      const next = withCameraLock(key, written);
      setCameraState(key, { ...entry, state: next });
      return next;
    })
    .catch((error: unknown) => {
      if (!localRefusal) setCameraState(key, undefined);
      throw error;
    })
    .finally(() => {
      if (cameraQueues.get(key) === pending) cameraQueues.delete(key);
    });
  cameraQueues.set(key, pending);
  return pending;
}

/**
 * List one directory for the content browser.
 *
 * Served from the host, not read locally: the client holds no engine handle and a browser
 * client could never reach the host's disk, so a directory listing is a host capability
 * like every other. Returns `{path, parent, entries:[{name, is_dir, size, modified, kind,
 * openable}]}`.
 */
/**
 * Every path the content browser can start from.
 *
 * One on POSIX, one per drive on Windows. Asked for rather than derived, because a client
 * cannot know what is mounted -- and cannot even name a drive it has not been told about,
 * which is why the tree could previously only ever show the drive it happened to open on.
 */
export async function roots() {
  return json('/roots', decode.roots);
}

export async function browse(path: string, showHidden = false, dirsOnly = false) {
  const params = new URLSearchParams({ path });
  if (showHidden) params.set('show_hidden', '1');
  // The folder tree asks for directories only, so a folder holding thousands of files
  // does not send all of them across just to find its subfolders.
  if (dirsOnly) params.set('dirs_only', '1');
  return json(`/browse?${params}`, decode.directory);
}

/**
 * The content browser's writes.
 *
 * Grouped, and named for what they do to the machine rather than for the menu item that
 * calls them, because these are the only functions in this module that destroy anything.
 * Each resolves to `{path}` naming the result, or rejects with `error.code` set to one of
 * `not_found`, `exists`, `access_denied`, `refused` or `io_error` -- which the caller
 * distinguishes, since "that name is taken" and "the host broke" need different words.
 */

/** Create one folder named `name` inside `parent`. */
export async function createFolder(parent: string, name: string) {
  return post(`/content/mkdir?session=${authoring()}`, { parent, name }, decode.pathResult);
}

/** Rename `path` to `name`, in the directory it is already in. */
export async function renameEntry(path: string, name: string) {
  return post(`/content/rename?session=${authoring()}`, { path, name }, decode.pathResult);
}

/** Delete `path`. A directory goes with everything in it, and none of it is recoverable. */
export async function deleteEntry(path: string) {
  return post(`/content/delete?session=${authoring()}`, { path }, decode.pathResult);
}

/**
 * Copy `source` into the directory `destination`.
 *
 * `name` renames the copy. It exists for the paste into the folder something is already
 * in, where the source's own name is by definition taken -- omit it and that paste can
 * only collide. Omitted rather than sent as null, because the host distinguishes "no name
 * given" from a name it has to validate.
 */
export async function copyEntry(source: string, destination: string, name: string | null = null) {
  return post(
    `/content/copy?session=${authoring()}`,
    name ? { source, destination, name } : { source, destination },
    decode.pathResult,
  );
}

/** Move `source` into the directory `destination`. */
export async function moveEntry(source: string, destination: string) {
  return post(`/content/move?session=${authoring()}`, { source, destination }, decode.pathResult);
}

/** Write one property through the shared scene service and its ordered edit queue. */
export async function writeProperty(path: string, name: string, value: DataValue) {
  await properties.write([path], name, { kind: 'set', value });
  return { applied: true, path, name, lifecycle: 'applied', outcome: 'success' };
}

export const writeProperties = properties.write;

/** Inspect optional editing capabilities without acquiring a physics view. */
export function editing(paths: readonly string[] = []) {
  const params = new URLSearchParams();
  paths.forEach((value) => params.append('path', value));
  return json(`/editing?${params}`, decode.editing);
}

/** Submit once, accepting an inline receipt or polling the same owner-scoped command. */
async function editingCommand<T extends object>(
  route: string,
  body: object,
  resultDecode: Decoder<T>,
  receiptParams: Record<string, string> = {},
) {
  const session = authoring();
  const command = { ...body, command_id: randomId(), at_ns: null };
  const accepted = await post(`${route}?${new URLSearchParams({ session })}`, command, decode.admission(resultDecode));
  if ('state' in accepted) {
    if (accepted.state === 'applied') return accepted;
    if (accepted.state === 'failed') throw new Error(accepted.error);
    throw new TypeError(`${route}: unexpected initial receipt ${accepted.state}`);
  }
  const query = new URLSearchParams({ session, id: command.command_id, ...receiptParams });
  const receiptPath = `${route}/command?${query}`;
  const deadline = Date.now() + 10000;
  while (Date.now() < deadline) {
    const receipt = await json(receiptPath, decode.receipt(resultDecode));
    if (receipt.state === 'applied') return receipt;
    if (receipt.state === 'failed') throw new Error(receipt.error);
    if (receipt.state === 'unknown') throw new Error('The command receipt is unavailable; the scene may have changed');
    await new Promise((resolve) => setTimeout(resolve, 20));
  }
  const error = Object.assign(new Error('Command receipt timed out; check its status before retrying'), {
    command_id: command.command_id,
    receiptPath,
  });
  throw error;
}

/** One ordered transform operation, scoped to its scene generation and gesture. */
export function manipulate(body: Protocol.Manipulation) {
  return editingCommand('/manipulation', body, decode.livePose, {
    generation: String(body.generation),
    authoring: String(Boolean(body.authoring)),
  });
}

/** Export the stopped authored scene; live physics poses are excluded. */
export function saveScene(generation: number, path: string) {
  return editingCommand('/authoring', { action: 'save', generation, path }, record);
}

/**
 * Switch the world to `path`.
 *
 * Returns as soon as the switch is admitted (202), not when it has loaded -- reopening the
 * world is heavy and runs off the simulation loop host-side. Poll `/state`'s `scene` block
 * (surfaced on the store as `scene`) for loading -> done/error.
 */
export async function openScene(path: string) {
  return post(`/scene?session=${authoring()}`, { path }, decode.sceneAdmission);
}

// -- app routes ---------------------------------------------------------------
//
// The functions above are the routes every app built on this framework shares. An app
// whose host serves more registers them here by name, rather than calling fetch() itself,
// so this file stays the only place that talks to the host.

//: Registered app routes, by name: {method, path, session}.
const appRoutes = new Map<string, { method: string; path: string; session: boolean }>();

/**
 * Extend the route table with an app's own routes.
 *
 *   `session: true` appends the authoring session, and refuses the call before it is
 *   sent when there is none -- the same rule the built-in authoring routes follow.
 */
export function registerRoutes(table: RendererManifest['routes']) {
  for (const [name, route] of Object.entries(table ?? {})) {
    if (appRoutes.has(name)) throw new Error(`route '${name}' is already registered`);
    if (typeof route?.path !== 'string' || !route.path.startsWith('/')) {
      throw new Error(`route '${name}' needs a path starting with '/'`);
    }
    appRoutes.set(
      name,
      Object.freeze({
        method: (route.method ?? 'GET').toUpperCase(),
        path: route.path,
        session: Boolean(route.session),
      }),
    );
  }
}

/** Forget every registered app route. For tests and for an app being torn down. */
export function clearRoutes() {
  appRoutes.clear();
}

/**
 * Call a registered app route.
 *
 * @param name What it was registered as.
 * @param options
 * @param options.query Query parameters.
 * @param options.body JSON body, for anything but GET.
 */
export async function call(
  name: string,
  { query = {}, body }: { query?: Record<string, string | number>; body?: unknown } = {},
) {
  const route = appRoutes.get(name);
  if (!route) throw new Error(`unknown route '${name}'`);
  const params = new URLSearchParams(Object.entries(query).map(([k, v]) => [k, String(v)]));
  if (route.session) params.set('session', authoring());
  const search = params.toString();
  const path = search ? `${route.path}?${search}` : route.path;
  if (route.method === 'GET') return request(path);
  return request(path, { method: route.method, body: JSON.stringify(body ?? {}) });
}

/** Negotiate an authorized video presentation independently of the rendering backend. */
export function openPresentation(view: number, sdp: string) {
  return post(
    `/presentation/offer?view=${view}&session=${encodeURIComponent(authoring())}`,
    { sdp },
    decode.presentationAnswer,
  );
}

/** Release a video presentation owned by this client session. After a disconnect it rejects instead of throwing. */
export async function closePresentation(id: string) {
  return post(`/presentation/close?session=${encodeURIComponent(authoring())}`, { id });
}

// Give normal window/tab closure an immediate release path; leases cover crashes.
globalThis.addEventListener?.('pagehide', disconnect);

/** Read the latest CPU frame without moving producer work onto the HTTP thread. */
export function managedFrame(id: string, signal: AbortSignal, after: string | null = null) {
  return request(`/managed-frame?${new URLSearchParams({ id, session: authoring(), ...(after ? { after } : {}) })}`, {
    binary: true,
    signal,
  });
}

export function presentedManagedFrame(id: string, capture: string | null) {
  return post(
    `/managed-frame/presented?session=${encodeURIComponent(authoring())}`,
    { id, capture },
    decode.managedFramePresented,
  );
}

export function managedCamera(id: string, operations: Protocol.CameraOperations) {
  return post(`/managed-camera?session=${encodeURIComponent(authoring())}`, { id, operations }, decode.cameraLock);
}

/** Show another RenderVar of a managed source's product in every pane of that source. */
export function selectManagedOutput(id: string, renderVar: string) {
  return post(
    `/managed-output?session=${encodeURIComponent(authoring())}`,
    { id, render_var: renderVar },
    decode.managedOutputs,
  );
}

export function managedCameraState(id: string) {
  return json(`/managed-camera?${new URLSearchParams({ id, session: authoring() })}`, decode.cameraLock);
}
