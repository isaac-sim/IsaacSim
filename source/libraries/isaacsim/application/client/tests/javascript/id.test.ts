// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomId } from '../../dist/renderer/id.js';

test('IDs use all 128 random bits and do not require secure-context randomUUID', (t) => {
  t.mock.method(globalThis.crypto, 'getRandomValues', (values: Uint32Array) => {
    values.set([0, 1, 0xabcdef01, 0xffffffff]);
    return values;
  });
  t.mock.method(globalThis.crypto, 'randomUUID', () => {
    throw Error('Unavailable on HTTP');
  });
  assert.equal(randomId(), '0000000000000001abcdef01ffffffff');
});
