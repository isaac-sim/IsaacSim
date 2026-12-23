// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { DataValue, Nanoseconds } from './contracts.js';

export interface WorldStatePackedColumn {
  values: DataValue[];
}
export interface WorldStateResultSet {
  attributes: string[];
  columns: Record<string, WorldStatePackedColumn>[];
  simulation_time_ns: Nanoseconds;
}
export interface WorldStateReadResponse {
  read_watermark_ns?: Nanoseconds;
  result_sets: WorldStateResultSet[];
}
export type WorldStateRows = Record<string, Record<string, DataValue>>;

// OV Sim Data JSON encoding and result decoding, preserving exact numeric values.

/** Parse JSON without rounding int64/uint64 values outside JavaScript's safe integer range. */
export function parseDataJson(text: string): DataValue {
  let offset = 0;
  const space = () => {
    while (/\s/.test(text[offset] || '') && offset < text.length) offset++;
  };
  const parse = (): DataValue => {
    space();
    const start = offset;
    if (text[offset] === '"') {
      offset++;
      while (offset < text.length) {
        if (text[offset++] === '"') return JSON.parse(text.slice(start, offset));
        if (text[offset - 1] === '\\') offset++;
      }
      throw new SyntaxError('Unterminated JSON string');
    }
    if (text[offset] === '[' || text[offset] === '{') {
      const array = text[offset++] === '[';
      const end = array ? ']' : '}';
      const result: DataValue[] | Record<string, DataValue> = array ? [] : Object.create(null);
      space();
      if (text[offset] === end) {
        offset++;
        return result;
      }
      while (offset < text.length) {
        let key: string = '';
        if (!array) {
          space();
          if (text[offset] !== '"') throw new SyntaxError('Expected a JSON object key');
          const parsedKey = parse();
          if (typeof parsedKey !== 'string') throw new SyntaxError('Expected a string key');
          key = parsedKey;
          space();
          if (text[offset++] !== ':') throw new SyntaxError('Expected a colon');
        }
        const item = parse();
        if (Array.isArray(result)) result.push(item);
        else result[key] = item;
        space();
        const separator = text[offset++];
        if (separator === end) return result;
        if (separator !== ',') throw new SyntaxError('Expected a comma');
      }
      throw new SyntaxError('Unterminated JSON container');
    }
    const token = /^(?:-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?|true|false|null)/.exec(text.slice(offset))?.[0];
    if (!token) throw new SyntaxError('Expected a JSON value');
    offset += token.length;
    const value = JSON.parse(token);
    return typeof value === 'number' && !/[.eE]/.test(token) && !Number.isSafeInteger(value) ? BigInt(token) : value;
  };
  const result = parse();
  space();
  if (offset !== text.length) throw new SyntaxError('Unexpected trailing JSON');
  return result;
}

/** Serialize exact integers as JSON numbers, including BigInt timestamps. */
export function stringifyDataJson(value: unknown): string {
  if (typeof value === 'bigint') return value.toString();
  if (Array.isArray(value)) return `[${Array.from(value, stringifyDataJson).join(',')}]`;
  if (value && typeof value === 'object') {
    return `{${Object.entries(value)
      .filter(([, item]) => item !== undefined)
      .map(([key, item]) => `${JSON.stringify(key)}:${stringifyDataJson(item)}`)
      .join(',')}}`;
  }
  if (
    typeof value === 'number' &&
    (!Number.isFinite(value) || (Number.isInteger(value) && !Number.isSafeInteger(value)))
  ) {
    throw new Error('Use BigInt for integers outside the JavaScript safe range');
  }
  const encoded = JSON.stringify(value);
  if (encoded === undefined) throw new TypeError('Unsupported JSON value');
  return encoded;
}

function half(bits: number): number {
  const sign = bits & 0x8000 ? -1 : 1;
  const exponent = (bits >> 10) & 31;
  const fraction = bits & 1023;
  return (
    sign *
    (exponent === 0
      ? (2 ** -14 * fraction) / 1024
      : exponent === 31
        ? fraction
          ? NaN
          : Infinity
        : 2 ** (exponent - 15) * (1 + fraction / 1024))
  );
}

/** Assemble projected result sets by usd-path; retain exact integer values for API consumers. */
export function resultRows(response: WorldStateReadResponse): WorldStateRows {
  const rows: WorldStateRows = Object.create(null);
  for (const set of response.result_sets) {
    const key = set.attributes.indexOf('usd-path');
    if (key < 0) throw new Error('The read must select usd-path to correlate result rows');
    const paths = set.columns[key]?.packed_string?.values;
    if (!paths || paths.some((value) => typeof value !== 'string')) throw new Error('Invalid usd-path column');
    for (const [index, name] of set.attributes.entries()) {
      if (name === 'usd-path') continue;
      const packed = set.columns[index];
      const entry = packed && Object.entries(packed)[0];
      if (!entry) throw new Error('Missing world-state column');
      const [type, column] = entry;
      const decode = (value: DataValue): DataValue =>
        Array.isArray(value)
          ? value.map(decode)
          : typeof value === 'number' && (type.startsWith('packed_half') || type.startsWith('packed_quath'))
            ? half(value)
            : value;
      paths.forEach((path, row) => {
        if (typeof path !== 'string') throw new Error('Invalid usd-path');
        const value = column.values[row];
        if (value === undefined) throw new Error('Missing world-state row');
        (rows[path] ??= Object.create(null))[name] = decode(value);
      });
    }
    paths.forEach((path) => {
      if (typeof path !== 'string') throw new Error('Invalid usd-path');
      rows[path] ??= Object.create(null);
    });
  }
  return rows;
}
