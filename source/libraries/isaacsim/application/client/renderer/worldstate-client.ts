// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { resultRows, stringifyDataJson } from './worldstate.js';
import type { WorldStateRows, WorldStateReadResponse, WorldStatePackedColumn } from './worldstate.js';
import type { SimulationResource, Nanoseconds } from './contracts.js';
import { ApiError, errorCode } from './errors.js';

export interface WorldStateReadOptions {
  time?: Nanoseconds | null;
  simulationId?: string | null;
  signal?: AbortSignal;
}
export interface WorldStateWriteOptions extends Omit<WorldStateReadOptions, 'time'> {
  commandId?: string;
  component?: number;
  // Host extension: authorize a scene-camera pose against this viewport's ownership and binding.
  camera?: { view: number };
}
export interface WorldStateUpdate {
  keys: Record<string, WorldStatePackedColumn>;
  attributes: string[];
  columns: Record<string, WorldStatePackedColumn>[];
}
export interface WorldStateReadResult {
  simulationId: string;
  time: Nanoseconds;
  rows: WorldStateRows;
  publicationTimes: Record<string, Record<string, Nanoseconds>>;
  columnTypes?: Record<string, Record<string, string>>;
}
export interface WorldStateTransport {
  request(path: string, options: RequestInit): Promise<unknown>;
  describeResource(signal?: AbortSignal): Promise<SimulationResource | null>;
  invalidateResource(simulationId: string): void;
  authoringSession?(): string;
}

function readTime(payload: unknown): Nanoseconds {
  if (typeof payload !== 'object' || payload === null || !('simulation_time_ns' in payload)) {
    throw new Error('Invalid simulation time response');
  }
  const time = payload.simulation_time_ns;
  if ((typeof time === 'bigint' && time >= 0n) || (typeof time === 'number' && Number.isSafeInteger(time) && time >= 0))
    return time;
  throw new Error('Invalid simulation timestamp');
}

function readResponse(payload: unknown): WorldStateReadResponse {
  if (
    typeof payload !== 'object' ||
    payload === null ||
    !('result_sets' in payload) ||
    !Array.isArray(payload.result_sets)
  ) {
    throw new Error('Invalid world-state response');
  }
  for (const set of payload.result_sets) {
    if (
      !set ||
      !Array.isArray(set.attributes) ||
      set.attributes.some((name: unknown) => typeof name !== 'string') ||
      !Array.isArray(set.columns) ||
      set.columns.length !== set.attributes.length
    ) {
      throw new Error('Invalid world-state result set');
    }
    const paths = set.columns[set.attributes.indexOf('usd-path')]?.packed_string?.values;
    if (!Array.isArray(paths) || paths.some((path: unknown) => typeof path !== 'string')) {
      throw new Error('Invalid world-state response: missing usd-path string column');
    }
    readTime(set);
    for (const column of set.columns) {
      if (
        !column ||
        typeof column !== 'object' ||
        Object.keys(column).length !== 1 ||
        !Object.values(column).every(
          (value) => value !== null && typeof value === 'object' && 'values' in value && Array.isArray(value.values),
        )
      )
        throw new Error('Invalid packed column');
    }
  }
  return payload as WorldStateReadResponse;
}

/**
 * Build the panel-facing read service over the application's transport and resource discovery.
 * Transport callbacks are internal wiring; panels receive the returned service as services.worldState.
 */
export class WorldStateClient {
  readonly #transport: WorldStateTransport;

  constructor(transport: WorldStateTransport) {
    this.#transport = transport;
    this.describe = this.describe.bind(this);
    this.read = this.read.bind(this);
    this.write = this.write.bind(this);
    this.readSimulationTime = this.readSimulationTime.bind(this);
  }
  async describe({ signal }: Pick<WorldStateReadOptions, 'signal'> = {}): Promise<SimulationResource> {
    signal?.throwIfAborted();
    const descriptor = await this.#transport.describeResource(signal);
    signal?.throwIfAborted();
    if (!descriptor?.simulation_id) throw new Error('The host does not advertise an OV Sim Data resource');
    return structuredClone(descriptor);
  }

  private async resource({ simulationId, signal }: WorldStateReadOptions): Promise<string> {
    let descriptor = await this.describe(signal ? { signal } : {});
    if (simulationId != null && simulationId !== descriptor.simulation_id) {
      // A caller may already know the new world while discovery still caches the old one.
      this.#transport.invalidateResource(descriptor.simulation_id);
      descriptor = await this.describe(signal ? { signal } : {});
    }
    if (simulationId != null && simulationId !== descriptor.simulation_id) {
      throw new ApiError('The scene changed while reading its data', 'NOT_FOUND');
    }
    return descriptor.simulation_id;
  }

  private async post(
    simulationId: string,
    operation: string,
    body: unknown,
    signal?: AbortSignal,
    metadata: Record<string, string> = {},
  ): Promise<unknown> {
    signal?.throwIfAborted();
    const owner = metadata.session ?? (operation === 'write' ? this.#transport.authoringSession?.() : undefined);
    const query = new URLSearchParams(metadata);
    if (owner) query.set('session', owner);
    const path = `/simulations/${encodeURIComponent(simulationId)}/world-state:${operation}${query.size ? `?${query}` : ''}`;
    try {
      const result = await this.#transport.request(path, {
        method: 'POST',
        body: stringifyDataJson(body),
        ...(signal ? { signal } : {}),
      });
      signal?.throwIfAborted();
      return result;
    } catch (error) {
      if (errorCode(error) === 'NOT_FOUND') this.#transport.invalidateResource(simulationId);
      throw error;
    }
  }

  /** Publish one untimed batch. Never resubmit after a timeout or follow a replacement world. */
  async write(updates: readonly WorldStateUpdate[], options: WorldStateWriteOptions = {}): Promise<void> {
    const body = { write: structuredClone(updates).map((update) => ({ update })) };
    const owner = this.#transport.authoringSession?.();
    const metadata: Record<string, string> = owner ? { session: owner } : {};
    if (options.commandId !== undefined) metadata.command_id = options.commandId;
    if (options.component !== undefined) metadata.component = String(options.component);
    if (options.camera !== undefined) {
      const { view } = options.camera;
      if (!Number.isSafeInteger(view) || view < 0) throw new TypeError('Invalid camera navigation context');
      metadata.camera_view = String(view);
    }
    const id = await this.resource(options);
    await this.post(id, 'write', body, options.signal, metadata);
  }

  /** Read one resource's sealed owner time, in nanoseconds. Does not retry across resets. */
  async readSimulationTime({ simulationId = null, signal }: WorldStateReadOptions = {}): Promise<{
    simulationId: string;
    time: Nanoseconds;
  }> {
    const id = await this.resource({ simulationId, ...(signal ? { signal } : {}) });
    const result = await this.post(id, 'read-simulation-time', {}, signal);
    return { simulationId: id, time: readTime(result) };
  }

  /**
   * Read selected attributes by absolute prim path. Latest reads retry once after reset or expiry;
   * explicit times never retry, and a supplied simulationId never follows a replacement world.
   */
  async read(
    paths: readonly string[],
    attributes: readonly string[],
    { time = null, simulationId = null, signal }: WorldStateReadOptions = {},
  ): Promise<WorldStateReadResult> {
    if (
      !Array.isArray(paths) ||
      !paths.length ||
      paths.some((path) => typeof path !== 'string' || !path.startsWith('/'))
    ) {
      throw new TypeError('paths must be a nonempty array of absolute prim paths');
    }
    if (!Array.isArray(attributes) || attributes.some((name) => typeof name !== 'string' || !name)) {
      throw new TypeError('attributes must be an array of nonempty names');
    }
    if (time !== null && !((typeof time === 'bigint' && time >= 0n) || (Number.isSafeInteger(time) && time >= 0))) {
      throw new TypeError('time must be a nonnegative safe integer or BigInt in nanoseconds');
    }
    // Snapshot caller-owned inputs before any asynchronous discovery or retry.
    const selected = [...new Set(['usd-path', ...attributes])];
    const selectedPaths = [...new Set(paths)];
    for (let attempt = 0; ; attempt++) {
      const id = await this.resource({ simulationId, ...(signal ? { signal } : {}) });
      try {
        // A busy renderer can finish a frame between every pair of HTTP requests, so a latest read
        // omits the time range and the host selects and reads its latest sealed time in one request.
        const response = readResponse(
          await this.post(
            id,
            'read',
            {
              read: {
                select: selected,
                filter: {
                  predicates: [
                    {
                      attribute: 'usd-path',
                      op: 'IN',
                      values: { packed_string: { values: selectedPaths } },
                    },
                  ],
                },
                ...(time === null ? {} : { simulation_time_range: { simulation_time_ns: time } }),
              },
            },
            signal,
          ),
        );
        let at: Nanoseconds;
        if (time !== null) at = time;
        else if (response.read_watermark_ns === undefined)
          throw new Error('Invalid world-state response: a latest read requires read_watermark_ns');
        else at = readTime({ simulation_time_ns: response.read_watermark_ns });
        const publicationTimes: WorldStateReadResult['publicationTimes'] = Object.create(null);
        const columnTypes: NonNullable<WorldStateReadResult['columnTypes']> = Object.create(null);
        for (const set of response.result_sets) {
          const paths = set.columns[set.attributes.indexOf('usd-path')]?.packed_string?.values;
          if (!Array.isArray(paths)) throw new Error('Invalid world-state response: missing usd-path string column');
          for (const path of paths) {
            if (typeof path !== 'string') throw new Error('Invalid usd-path');
            const times = (publicationTimes[path] ??= Object.create(null));
            const types = (columnTypes[path] ??= Object.create(null));
            for (const name of set.attributes) {
              if (name !== 'usd-path') {
                times[name] = set.simulation_time_ns;
                types[name] = Object.keys(set.columns[set.attributes.indexOf(name)]!)[0]!;
              }
            }
          }
        }
        return { simulationId: id, time: at, rows: resultRows(response), publicationTimes, columnTypes };
      } catch (error) {
        signal?.throwIfAborted();
        if (time !== null || attempt || !['NOT_FOUND', 'OUT_OF_RANGE'].includes(errorCode(error) ?? '')) throw error;
        if (errorCode(error) === 'NOT_FOUND' && simulationId !== null) throw error;
      }
    }
  }
}

export function createWorldStateClient(transport: WorldStateTransport): WorldStateClient {
  const client = new WorldStateClient(transport);
  Object.freeze(client);
  return client;
}
