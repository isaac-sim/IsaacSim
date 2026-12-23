// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import * as decode from './api-protocol.js';
import { record, type Decoder } from './protocol.js';
import type * as Protocol from './api-contracts.js';
import type { DataValue } from './desktop-contracts.js';
import { isSimulationState } from './contracts.js';
import type { HostClient, RequestOptions } from './host-client.js';
import type { PanelReadOptions, StageService, PropertyService } from './panel-services.js';
import { randomId } from './id.js';
import { ApiError, errorCode, errorMessage } from './errors.js';
import { displayValue, treeNode } from './viewer-data.js';
import { sharedValues } from './property-values.js';
import { propertyUpdates } from './property-writes.js';

/**
 * Adapt one host connection to panel services. Each instance owns its property-write queue.
 * Reads use OV Sim Data for values and host extensions for metadata and inspection demand.
 * Writes preserve next-activation editing and uncertain-write receipt recovery.
 */
export function createSceneServices(client: HostClient): { stage: StageService; properties: PropertyService } {
  const worldState = client.worldState;
  const state = client.state.bind(client);
  const session = client.session.bind(client);
  const authoring = client.authoring.bind(client);
  const request = client.request.bind(client);

  async function json<T>(path: string, decode: Decoder<T>, options?: RequestOptions): Promise<T> {
    return decode(await request(path, options), path.split('?')[0]!);
  }
  function post<T>(path: string, body: unknown, decode: Decoder<T>, options: PanelReadOptions = {}): Promise<T> {
    return json(path, decode, { ...options, method: 'POST', body: JSON.stringify(body) });
  }

  /** Split path operands by UTF-8 JSON size, leaving room for the read's fixed fields. */
  function* hierarchyPathBatches(paths: readonly string[]) {
    // transport.py caps request bodies at 1 MiB. The hierarchy projection, filter wrapper,
    // and int64 timestamp take less than 1 KiB; reserve that space outside the path array.
    const budget = (1 << 20) - 1024;
    const encoder = new TextEncoder();
    let batch: string[] = [];
    let bytes = 2; // Array brackets.
    for (const path of paths) {
      const size = encoder.encode(JSON.stringify(path)).length;
      if (size + 2 > budget) throw new Error('A prim path exceeds the hierarchy request size limit');
      if (bytes + size + (batch.length ? 1 : 0) > budget) {
        yield batch;
        batch = [];
        bytes = 2;
      }
      bytes += size + (batch.length ? 1 : 0);
      batch.push(path);
    }
    if (batch.length) yield batch;
  }

  /**
   * Fetch the hierarchy under `root`.
   *
   * Shallow by default and fetched again per expanded row, rather than pulling the whole
   * stage up front -- a production stage is far larger than a pane can show.
   */
  async function readHierarchy(root: string | null = null, depth = 2, options: PanelReadOptions = {}) {
    if (!Number.isInteger(depth) || depth < 0 || depth > 8) throw new Error('Invalid tree depth');
    const viewerState = await state(options);
    const capabilities = await client.capabilities({ ...options, refresh: false });
    const hiddenRoots = isSimulationState(viewerState) ? viewerState.data_api.hidden_roots : [];
    const { simulation_id: simulationId } = await worldState.describe(options);
    const build = async (paths: readonly string[], remaining: number): Promise<Protocol.TreeNode[]> => {
      const rows: Record<string, Record<string, DataValue>> = Object.create(null);
      for (const batch of hierarchyPathBatches(paths)) {
        Object.assign(
          rows,
          (await worldState.read(batch, ['usd-children', 'usd-prim-type', 'visibility'], { ...options, simulationId }))
            .rows,
        );
      }
      const nodes: Protocol.TreeNode[] = [];
      const branches: { node: Protocol.TreeNode; paths: string[] }[] = [];
      for (const path of paths) {
        const row = rows[path];
        if (!row) continue;
        const rawChildren = row['usd-children'];
        const children = (Array.isArray(rawChildren) ? rawChildren : [])
          .filter((child): child is string => typeof child === 'string')
          .filter(
            (child) =>
              !child.split('/').at(-1)?.startsWith('__') && (root || path !== '/' || !hiddenRoots.includes(child)),
          )
          .sort();
        const node = treeNode(path, row, children);
        node.can_hide &&= capabilities.stage_writes;
        if (remaining > 0 && children.length) branches.push({ node, paths: children });
        nodes.push(node);
      }
      if (branches.length) {
        // Discover one level at a time, batching siblings before reading the next level.
        const children = await build(
          branches.flatMap((branch) => branch.paths),
          remaining - 1,
        );
        const byPath = new Map(children.map((node) => [node.path, node]));
        for (const branch of branches) {
          branch.node.children = branch.paths
            .map((path) => byPath.get(path))
            .filter((node): node is Protocol.TreeNode => node !== undefined);
        }
      }
      return nodes;
    };
    return { root: (await build([root || '/'], depth))[0] || null };
  }

  /**
   * Fetch the attributes of one or more prims.
   *
   * Multiple paths are a multi-selection: compare shared scalar/vector properties,
   * retaining array metadata without requesting or comparing array values.
   */
  async function inspect(paths: readonly string[], options: PanelReadOptions = {}): Promise<Protocol.PrimInspection> {
    const params = new URLSearchParams();
    for (const path of paths) params.append('path', path);
    const metadata = await json(`/prim/metadata?${params}`, decode.primMetadata, options);
    if (!metadata.valid || !paths.length) return { ...metadata, attributes: [] };
    const attributes = metadata.attributes.filter((row) => paths.length === 1 || !row.is_array);
    const { rows } = await worldState.read(
      paths,
      attributes.filter((row) => row.readable).map((row) => row.name),
      { ...options, simulationId: metadata.simulation_id },
    );
    return {
      ...metadata,
      attributes: metadata.attributes.map((row) => {
        if (paths.length > 1 && row.is_array)
          return { ...row, value: null, readable: false, ambiguous: false, mixed_lanes: [] };
        const values = paths.map((path) => displayValue(rows[path]?.[row.name]));
        // A value the read leaves out everywhere, such as engine data not published at the time, still takes a typed
        // edit; a value left out on some prims only is unreadable.
        if (row.readable && row.writable && values.every((value) => value === undefined))
          return {
            ...row,
            value: null,
            ambiguous: false,
            mixed_lanes: Array<boolean>(row.lanes).fill(false),
            omitted: true,
          };
        return {
          ...row,
          ...sharedValues(values, row.lanes),
        };
      }),
    };
  }

  /** Renew selected-property demand and read the inspection participant's snapshot. */
  async function inspectLive(
    paths: readonly string[],
    names: readonly string[],
    generation: number,
    refresh = false,
    options: PanelReadOptions = {},
  ) {
    const snapshot = await post(
      `/prim/inspection?session=${authoring()}`,
      { paths, generation, refresh },
      decode.inspection,
      options,
    );
    if (snapshot.state !== 'ready') return snapshot;
    if (!paths.length) return { ...snapshot, objects: {} };
    const descriptor = await worldState.describe(options);
    const viewerState = await state(options);
    if (!isSimulationState(viewerState) || viewerState.generation !== generation)
      throw new Error('The inspected scene changed');
    const { rows } = await worldState.read(paths, names, { ...options, simulationId: descriptor.simulation_id });
    const objects: Record<string, Protocol.InspectionObject> = {};
    for (const path of paths) {
      const inspected = snapshot.objects[path];
      if (!inspected) throw new TypeError(`/prim/inspection: missing requested object ${path}`);
      objects[path] = {
        ...inspected,
        values: {
          ...Object.fromEntries(Object.entries(rows[path] || {}).map(([name, value]) => [name, displayValue(value)])),
          // Participant snapshots supply live equivalents for USD initial-condition attributes.
          ...inspected.values,
        },
      };
    }
    return { ...snapshot, objects };
  }

  /** Writes to one attribute retain invocation order through reads, submission, and recovery. */
  const propertyWrites = new Map<string, Promise<unknown>>();

  function queuePropertyWrite(
    paths: readonly string[],
    name: string,
    operation: Protocol.PropertyOperation,
    generation?: number,
  ) {
    const owner = authoring();
    const targets = [...new Set(paths)],
      edit = structuredClone(operation);
    const key = JSON.stringify([owner, name]);
    const previous = propertyWrites.get(key) ?? Promise.resolve();
    const result = previous.catch(() => {}).then(() => submitPropertyWrite(owner, targets, name, edit, generation));
    propertyWrites.set(key, result);
    const release = () => {
      if (propertyWrites.get(key) === result) propertyWrites.delete(key);
    };
    void result.then(release, release);
    return result;
  }

  /** Write a property using the server's persistence policy. */
  async function writeProperty(path: string, name: string, value: DataValue) {
    await queuePropertyWrite([path], name, { kind: 'set', value });
    return { applied: true, path, name, lifecycle: 'applied', outcome: 'success' };
  }

  /** Write shared values once; recover only requests whose submission is uncertain. */
  function writeProperties(
    paths: readonly string[],
    name: string,
    operation: Protocol.PropertyOperation,
    generation?: number,
  ) {
    return queuePropertyWrite(paths, name, operation, generation);
  }

  async function submitPropertyWrite(
    owner: string,
    targets: string[],
    name: string,
    edit: Protocol.PropertyOperation,
    generation?: number,
  ) {
    if (session() !== owner) throw new ApiError('The editing session changed', 'UNAUTHENTICATED');
    const command_id = randomId();
    const descriptor = await worldState.describe();
    const current = await state();
    if (
      !isSimulationState(current) ||
      (generation !== undefined && current.generation !== generation) ||
      (await worldState.describe()).simulation_id !== descriptor.simulation_id
    )
      throw new ApiError('The edited scene changed', 'NOT_FOUND');
    const snapshot = await worldState.read(targets, [name], { simulationId: descriptor.simulation_id });
    let omitted: Protocol.AttributeMetadata | undefined;
    if (targets.some((path) => snapshot.rows[path]?.[name] === undefined)) {
      // The read left the value out, so the host's metadata names the packed type to write.
      const params = new URLSearchParams();
      for (const path of targets) params.append('path', path);
      const metadata = await json(`/prim/metadata?${params}`, decode.primMetadata);
      if (metadata.simulation_id !== descriptor.simulation_id)
        throw new ApiError('The edited scene changed', 'NOT_FOUND');
      omitted = metadata.attributes.find((row) => row.name === name && row.compatible);
    }
    const updates = propertyUpdates(snapshot, targets, name, edit, omitted);
    if (session() !== owner) throw new ApiError('The editing session changed', 'UNAUTHENTICATED');
    const receiptPath = `/prim/command?${new URLSearchParams({ session: owner, id: command_id, generation: String(current.generation), source: 'external' })}`;
    const success = { applied: true, paths: targets, name, outcome: 'success' };
    try {
      await worldState.write(updates, {
        simulationId: descriptor.simulation_id,
        commandId: command_id,
        ...(edit.kind === 'set_component' ? { component: edit.component } : {}),
      });
      return success;
    } catch (error) {
      if (!['TIMEOUT', 'WRITE_UNCONFIRMED'].includes(errorCode(error) ?? '')) throw error;
      const deadline = Date.now() + 10000;
      while (Date.now() < deadline) {
        const receipt = await json(receiptPath, decode.receipt(record));
        if (receipt.state === 'applied') return success;
        if (receipt.state === 'failed') throw new Error(receipt.error || 'The shared edit failed');
        if (receipt.state === 'unknown') break;
        await new Promise((resolve) => setTimeout(resolve, 100));
      }
      throw Object.assign(
        new Error(`Shared edit could not be confirmed; refresh before retrying. ${errorMessage(error)}`),
        { command_id, receiptPath },
      );
    }
  }

  return {
    stage: Object.freeze({
      readHierarchy,
      setVisibility: (path: string, value: string) => writeProperty(path, 'visibility', value),
    }),
    properties: Object.freeze({ isConnected: () => session() !== null, inspect, inspectLive, write: writeProperties }),
  };
}
