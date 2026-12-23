// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { isSimulationState } from './contracts.js';
import { capabilities, hostState, simulations } from './host-protocol.js';
import { record, oneOf, text } from './protocol.js';
import { ApiError, errorCode, errorMessage } from './errors.js';
import { createWorldStateClient } from './worldstate-client.js';
import { parseDataJson } from './worldstate.js';
import type { ApplicationHostState, Capabilities, SimulationResource, Session } from './contracts.js';

export const REQUEST_TIMEOUT_MS = 60_000;
export interface RequestOptions extends RequestInit {
  binary?: boolean;
}
export type BinaryFrame = { capture: string | null } & (
  { unchanged: true; blob: null } | { unchanged: false; blob: Blob }
);

/** The host connection and session a request starts on, and the simulation this client last discovered on them. */
export interface WorldContext {
  readonly connection: number;
  readonly session: string | null;
  /** The simulation last discovered on the connection, kept while its replacement is being discovered. */
  readonly simulation: string | null;
}

let contextOf: (client: HostClient) => WorldContext;
let confirmOf: (client: HostClient, simulationId: string, connection: number) => void;
let replacedOf: (client: HostClient, context: WorldContext, simulationId: string) => boolean;

/** Internal to this package: the connection, session and last discovered simulation a request starts with. */
export function worldContext(client: HostClient): WorldContext {
  return contextOf(client);
}

/**
 * Internal to this package: whether the connection and session of `context` are still current and have confirmed
 * `simulationId` replaced.
 */
export function wasReplaced(client: HostClient, context: WorldContext, simulationId: string): boolean {
  return replacedOf(client, context, simulationId);
}

/**
 * Internal to this package: record that `simulationId` was replaced, as confirmed on `connection` by an accepted Stop
 * or a control action that found it gone. A confirmation from an earlier connection is dropped.
 */
export function confirmReplaced(client: HostClient, simulationId: string, connection: number): void {
  confirmOf(client, simulationId, connection);
}

/** Own one host connection, session, shared resource discovery, and cancellation generation. */
export class HostClient {
  private baseUrl: string | null = null;
  private sessionId: string | null = null;
  private launchToken: string | null = null;
  private connectionVersion = 0;
  private advertisedCapabilities: Capabilities | null = null;
  private capabilitiesVersion = 0;
  private simulationResource: SimulationResource | null = null;
  private discovery: Promise<SimulationResource> | null = null;
  private resourceVersion = 0;
  private observedGeneration: number | null = null;
  // Cleared with the connection: the simulations it confirmed replaced, and the last one it discovered.
  private replacedSimulations = new Set<string>();
  private lastDiscovered: string | null = null;

  static {
    contextOf = (client) => ({
      connection: client.connectionVersion,
      session: client.sessionId,
      simulation: client.lastDiscovered,
    });
    confirmOf = (client, simulationId, connection) => {
      if (connection === client.connectionVersion) client.replacedSimulations.add(simulationId);
    };
    replacedOf = (client, context, simulationId) =>
      context.connection === client.connectionVersion &&
      context.session === client.sessionId &&
      client.replacedSimulations.has(simulationId);
  }

  readonly worldState = createWorldStateClient({
    request: (path, options) => this.request(path, options),
    authoringSession: () => this.authoring(),
    describeResource: async (signal) => {
      if (!this.simulationResource) {
        if (!this.discovery) {
          const pending = this.discoverSimulation().finally(() => {
            if (this.discovery === pending) this.discovery = null;
          });
          this.discovery = pending;
        }
        await this.waitForDiscovery(this.discovery, signal);
      }
      return this.simulationResource;
    },
    invalidateResource: (simulationId) => {
      if (this.simulationResource?.simulation_id === simulationId) this.invalidateSimulation();
    },
  });

  configure(url: string | null, token: string | null = null): void {
    this.connectionVersion++;
    this.invalidateCapabilities();
    this.invalidateSimulation();
    this.forgetSimulations();
    this.observedGeneration = null;
    this.sessionId = null;
    this.baseUrl = url;
    this.launchToken = token || null;
  }
  base(): string | null {
    return this.baseUrl;
  }
  session(): string | null {
    return this.sessionId;
  }
  authoring(): string {
    if (!this.sessionId) throw new Error('not connected');
    return this.sessionId;
  }

  request(path: string, options: RequestOptions & { binary: true }): Promise<BinaryFrame>;
  request(path: string, options?: RequestOptions): Promise<unknown>;
  async request(path: string, options: RequestOptions = {}): Promise<unknown> {
    const endpoint = path.split('?')[0]!;
    if (this.baseUrl === null) throw new Error(`no host configured yet; cannot request ${endpoint}`);
    const version = this.connectionVersion;
    const requestBase = this.baseUrl;
    const requestSession = new URL(path, requestBase).searchParams.get('session');
    const unconfirmed = (error: unknown): never => {
      if (endpoint.endsWith(':write') && !errorCode(error))
        throw new ApiError(errorMessage(error), 'WRITE_UNCONFIRMED');
      throw error;
    };
    const response = await fetch(`${requestBase}${path}`, {
      headers: { 'Content-Type': 'application/json' },
      ...options,
      signal: options.signal
        ? AbortSignal.any([options.signal, AbortSignal.timeout(REQUEST_TIMEOUT_MS)])
        : AbortSignal.timeout(REQUEST_TIMEOUT_MS),
    }).catch(unconfirmed);
    if (options.binary && response.ok) {
      const frame: BinaryFrame =
        response.status === 204
          ? { unchanged: true, blob: null, capture: response.headers.get('X-Frame-capture') }
          : { unchanged: false, blob: await response.blob(), capture: response.headers.get('X-Frame-capture') };
      if (version !== this.connectionVersion || requestSession !== this.sessionId) {
        throw new DOMException('The host connection changed', 'AbortError');
      }
      return frame;
    }
    const text = await response.text().catch(unconfirmed);
    let payload: unknown;
    try {
      payload = text ? (path.startsWith('/simulations/') ? parseDataJson(text) : JSON.parse(text)) : null;
    } catch (error) {
      unconfirmed(error);
    }
    if (!response.ok) {
      const error = payload !== null && typeof payload === 'object' ? record(payload, endpoint) : {};
      if (
        version === this.connectionVersion &&
        error.code === 'unknown_session' &&
        requestSession &&
        requestSession === this.sessionId &&
        requestBase === this.baseUrl
      ) {
        this.sessionId = null;
        this.invalidateCapabilities();
      }
      throw new ApiError(
        typeof error.message === 'string' ? error.message : response.statusText,
        typeof error.code === 'string' ? error.code : undefined,
        error.details,
      );
    }
    return payload;
  }

  async connect(): Promise<{ capabilities: Capabilities; session: Session }> {
    const version = ++this.connectionVersion;
    this.invalidateCapabilities();
    this.invalidateSimulation();
    this.forgetSimulations();
    this.observedGeneration = null;
    const value = record(
      await this.request('/connect', {
        method: 'POST',
        body: JSON.stringify({
          role: 'constructor',
          client_info: { client: 'electron' },
          ...(this.launchToken ? { token: this.launchToken } : {}),
        }),
      }),
      '/connect',
    );
    const sessionId = text(value.session_id, '/connect.session_id');
    if (!sessionId) throw new TypeError('/connect.session_id: expected nonempty string');
    const role = oneOf('observer', 'operator', 'constructor')(value.role, '/connect.role');
    const advertised = capabilities(value.capabilities, '/connect.capabilities');
    if (version !== this.connectionVersion) throw new DOMException('The host connection changed', 'AbortError');
    this.sessionId = sessionId;
    this.capabilitiesVersion++;
    this.advertisedCapabilities = advertised;
    return { capabilities: advertised, session: { session_id: sessionId, role } };
  }

  disconnect(): void {
    this.connectionVersion++;
    this.invalidateCapabilities();
    this.invalidateSimulation();
    this.forgetSimulations();
    this.observedGeneration = null;
    const previous = this.sessionId;
    this.sessionId = null;
    if (previous)
      void this.request(`/disconnect?session=${encodeURIComponent(previous)}`, {
        method: 'POST',
        body: '{}',
        keepalive: true,
      }).catch(() => {});
  }

  /** Refresh host capabilities, or reuse the latest advertisement when refresh is false. */
  async capabilities({
    signal,
    refresh = true,
  }: { signal?: AbortSignal; refresh?: boolean } = {}): Promise<Capabilities> {
    signal?.throwIfAborted();
    if (!refresh && this.advertisedCapabilities) return this.advertisedCapabilities;
    const connection = this.connectionVersion;
    const session = this.sessionId;
    const version = ++this.capabilitiesVersion;
    const payload = await this.request(
      `/capabilities${session ? `?session=${encodeURIComponent(session)}` : ''}`,
      signal ? { signal } : {},
    );
    signal?.throwIfAborted();
    if (connection !== this.connectionVersion || session !== this.sessionId)
      throw new DOMException('The host capabilities changed', 'AbortError');
    const advertised = capabilities(payload, '/capabilities');
    if (version === this.capabilitiesVersion) this.advertisedCapabilities = advertised;
    return advertised;
  }

  async state({ signal }: { signal?: AbortSignal } = {}): Promise<ApplicationHostState> {
    const version = this.connectionVersion;
    const currentSession = this.sessionId;
    const payload = await this.request(
      `/state${this.sessionId ? `?session=${encodeURIComponent(this.sessionId)}` : ''}`,
      signal ? { signal } : {},
    );
    if (version !== this.connectionVersion || currentSession !== this.sessionId) {
      throw new DOMException('The host connection changed', 'AbortError');
    }
    const state = hostState(payload, '/state');
    const generation = isSimulationState(state) ? state.generation : null;
    if (generation !== this.observedGeneration) {
      this.observedGeneration = generation;
      this.invalidateSimulation();
    }
    return state;
  }

  /** Forget a replaced world without replaying any mutation. */
  invalidateSimulation(): void {
    this.resourceVersion++;
    this.simulationResource = null;
    this.discovery = null;
  }

  private forgetSimulations(): void {
    this.replacedSimulations = new Set();
    this.lastDiscovered = null;
  }

  private invalidateCapabilities(): void {
    this.capabilitiesVersion++;
    this.advertisedCapabilities = null;
  }

  private async discoverSimulation(): Promise<SimulationResource> {
    const connection = this.connectionVersion;
    const resource = this.resourceVersion;
    const response = simulations(await this.request('/simulations'), '/simulations');
    if (connection !== this.connectionVersion || resource !== this.resourceVersion)
      throw new DOMException('The host or simulation changed', 'AbortError');
    if (response.total === 0 && response.simulations.length === 0)
      throw new ApiError('No simulation is available', 'UNAVAILABLE');
    if (response.total !== 1 || response.simulations.length !== 1)
      throw new ApiError('Expected one simulation from this host', 'NOT_SUPPORTED');
    const descriptor = response.simulations[0]!;
    if (!descriptor.simulation_id) throw new TypeError('/simulations: expected a nonempty simulation ID');
    // Discovery naming another simulation confirms that the one discovered before on this connection was replaced.
    if (this.lastDiscovered !== null && this.lastDiscovered !== descriptor.simulation_id)
      this.replacedSimulations.add(this.lastDiscovered);
    this.lastDiscovered = descriptor.simulation_id;
    this.simulationResource = descriptor;
    return descriptor;
  }

  private waitForDiscovery(pending: Promise<SimulationResource>, signal?: AbortSignal): Promise<SimulationResource> {
    if (!signal) return pending;
    signal.throwIfAborted();
    return new Promise((resolve, reject) => {
      const abort = () => reject(signal.reason);
      signal.addEventListener('abort', abort, { once: true });
      pending.then(resolve, reject).finally(() => signal.removeEventListener('abort', abort));
    });
  }
}
