// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { PropertyOperation } from './api-contracts.js';
import type { WorldStateReadResult, WorldStateUpdate } from './worldstate-client.js';
import type { DataValue } from './desktop-contracts.js';

function halfBits(value: number): number {
  if (!Number.isFinite(value) || Math.abs(value) > 65504) throw new RangeError('Value exceeds the finite half range');
  const sign = value < 0 || Object.is(value, -0) ? 0x8000 : 0;
  const magnitude = Math.abs(value);
  if (!magnitude) return sign;
  const roundEven = (value: number) => {
    const integer = Math.floor(value),
      fraction = value - integer;
    return fraction === 0.5 ? integer + (integer % 2) : Math.round(value);
  };
  if (magnitude < 2 ** -14) return sign | roundEven(magnitude * 2 ** 24);
  let exponent = Math.floor(Math.log2(magnitude));
  let mantissa = roundEven(magnitude / 2 ** (exponent - 10));
  if (mantissa === 2048) {
    exponent++;
    mantissa = 1024;
  }
  return sign | ((exponent + 15) << 10) | (mantissa - 1024);
}

/** What `/prim/metadata` says about an attribute the read left out. */
export interface OmittedValue {
  kind: string | null;
  lanes: number;
  is_array: boolean;
}

/**
 * Encode edits using the actual packed type returned by the data service.
 *
 * A prim the read left out takes the packed type of `omitted`, from `/prim/metadata`; a component edit then sends the
 * edited component among zero placeholders, and the host keeps the stored value's other components. A component edit
 * follows the value's shape: lane 0 of a scalar or text, or an element of a flat numeric vector or array.
 */
export function propertyUpdates(
  snapshot: WorldStateReadResult,
  paths: readonly string[],
  name: string,
  operation: PropertyOperation,
  omitted?: OmittedValue,
): WorldStateUpdate[] {
  if (operation.kind !== 'set' && operation.kind !== 'set_component') throw new TypeError('Invalid property operation');
  paths = [...new Set(paths)];
  let type: string | undefined;
  const values: DataValue[] = [];
  for (const path of paths) {
    let current = snapshot.rows[path]?.[name];
    let actualType = snapshot.columnTypes?.[path]?.[name];
    if (current === undefined && omitted?.kind && !omitted.is_array) {
      actualType = omitted.kind;
      current = omitted.lanes > 1 ? Array<number>(omitted.lanes).fill(0) : null;
    }
    if (current === undefined || !actualType) throw new Error(`${path} has no value for ${name}`);
    if (type && actualType !== type) throw new Error('Selected prims have incompatible attribute types');
    type = actualType;
    let value = structuredClone(operation.value);
    if (operation.kind === 'set_component') {
      const index = operation.component;
      // The host's rule: a scalar or text has lane 0 alone; a flat numeric or Boolean vector or array has one per element.
      if (!Number.isInteger(index) || index < 0 || type.startsWith('packed_matrix'))
        throw new Error('Invalid property component');
      if (Array.isArray(current)) {
        if (index >= current.length || !current.every((lane) => ['number', 'bigint', 'boolean'].includes(typeof lane)))
          throw new Error('Invalid property component');
        // The server merges the selected component. Unedited half values may include
        // NaN/Infinity; placeholders avoid re-encoding values that will not be written.
        const vector: DataValue[] = /^packed_(half|quath)/.test(type) ? current.map(() => 0) : structuredClone(current);
        vector[index] = value;
        value = vector;
      } else if (index !== 0) throw new Error('Invalid property component');
    }
    const encode = (value: DataValue): DataValue => {
      if (Array.isArray(value)) return value.map(encode);
      if (/^packed_(half|quath)/.test(actualType) && typeof value === 'number') return halfBits(value);
      if (/^packed_u?int64/.test(actualType)) {
        if (typeof value === 'string' && /^[+-]?\d+$/.test(value)) return BigInt(value);
        if (typeof value === 'number') {
          if (!Number.isSafeInteger(value)) throw new RangeError('Use decimal text or BigInt for large integer edits');
          return BigInt(value);
        }
      }
      return value;
    };
    values.push(encode(value));
  }
  if (!type) throw new Error('Property edits require at least one prim');
  return [{ keys: { packed_string: { values: [...paths] } }, attributes: [name], columns: [{ [type]: { values } }] }];
}
