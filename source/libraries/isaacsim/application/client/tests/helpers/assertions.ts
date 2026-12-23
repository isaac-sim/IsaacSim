// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { parseDataJson } from '../../dist/renderer/worldstate.js';
import assert from 'node:assert/strict';
import { record, object, array, text, optional } from '../../dist/renderer/protocol.js';
import type { EditResult } from '../../dist/renderer/panes/property-edit.js';

export function present<T>(value: T): NonNullable<T> {
  assert.ok(value !== null && value !== undefined, 'Expected a value');
  return value;
}
export function jsonBody(options: RequestInit | undefined): Record<string, unknown> {
  const body = options?.body;
  assert.ok(typeof body === 'string', 'Expected a JSON request body');
  return record(JSON.parse(body), 'request body');
}
export function editValue(result: EditResult) {
  assert.ok('value' in result, 'Expected a successful edit');
  return result.value;
}
export function editError(result: EditResult) {
  assert.ok('error' in result, 'Expected an edit error');
  return result.error;
}

export function requestText(options: RequestInit): string {
  assert.ok(typeof options.body === 'string', 'Expected a request body');
  return options.body;
}
const readRequest = object({
  select: array(text),
  filter: object({ predicates: array(object({ values: object({ packed_string: object({ values: array(text) }) }) })) }),
  simulation_time_range: optional(
    object({
      simulation_time_ns(value: unknown) {
        assert.ok(typeof value === 'bigint' || typeof value === 'number');
        return value;
      },
    }),
  ),
});
export function readBody(options: RequestInit) {
  const body = record(parseDataJson(requestText(options)), 'request body');
  return readRequest(body.read, 'request.read');
}
