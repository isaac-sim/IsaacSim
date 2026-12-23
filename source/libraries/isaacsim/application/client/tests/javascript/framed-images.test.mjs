// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { capture } from '../helpers/host-fixtures.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFrames, createFramedImages } from '../../dist/renderer/panes/framed-images.js';

function packet(metadata, image = Buffer.from([1, 2, 3])) {
  const json = Buffer.from(JSON.stringify(metadata));
  const header = Buffer.alloc(8);
  header.writeUInt32BE(json.length, 0);
  header.writeUInt32BE(image.length, 4);
  return Buffer.concat([header, json, image]);
}
function reader(chunks) {
  return { async read() { return chunks.length ? { value: chunks.shift(), done: false } : { done: true }; } };
}
const metadata = { encoding: 'jpeg', width: 2, height: 1, capture: capture({ sequence: '1152921504606846976' }) };

test('frame metadata survives arbitrary HTTP fragmentation and coalescing', async () => {
  const bytes = Buffer.concat([packet(metadata), packet({ ...metadata, frame_id: 2 })]);
  const frames = [];
  for await (const frame of readFrames(reader([...bytes].map((byte) => Uint8Array.of(byte))))) frames.push(frame);
  assert.equal(frames.length, 2);
  assert.deepEqual(frames[0].metadata, metadata);
  assert.deepEqual([...frames[0].pixels], [1, 2, 3]);
});

test('reject truncated and oversized frames before decoding', async () => {
  await assert.rejects(async () => { for await (const _ of readFrames(reader([packet(metadata).subarray(0, 10)]))) void _; }, /Truncated/);
  const invalid = Buffer.alloc(8, 255);
  await assert.rejects(async () => { for await (const _ of readFrames(reader([invalid]))) void _; }, /size/);
});

test('a decode completing after teardown cannot paint or publish stale metadata', async () => {
  const previousFetch = globalThis.fetch;
  const previousDecode = globalThis.createImageBitmap;
  let finishDecode;
  let closed = false;
  globalThis.fetch = async () => ({ ok: true, body: { getReader: () => ({ ...reader([packet(metadata)]), async cancel() {}, releaseLock() {} }) } });
  globalThis.createImageBitmap = () => new Promise((resolve) => { finishDecode = resolve; });
  const canvas = Object.assign(new globalThis.EventTarget(), { hidden: false, frameMetadata: metadata, getContext() { return { drawImage() { assert.fail('Painted after close'); } }; } });
  const presentation = createFramedImages({ url: 'test', canvas, onFrame() { assert.fail('Published after close'); }, onError(error) { throw error; } });
  try {
    while (!finishDecode) await new Promise((resolve) => setImmediate(resolve));
    presentation.close();
    finishDecode({ close() { closed = true; } });
    await new Promise((resolve) => setImmediate(resolve));
    assert.equal(closed, true);
    assert.equal(canvas.frameMetadata, null);
  } finally { globalThis.fetch = previousFetch; globalThis.createImageBitmap = previousDecode; }
});

test('coalesced packets borrow image bytes and respect nonzero header offsets', async () => {
  const bytes = Buffer.concat([packet(metadata), packet({ ...metadata, frame_id: 2 })]);
  const frames = [];
  for await (const frame of readFrames(reader([bytes]))) frames.push(frame);
  assert.equal(frames[1].metadata.frame_id, 2);
  assert.equal(frames[0].pixels.buffer, bytes.buffer);
  assert.equal(frames[1].pixels.buffer, bytes.buffer);
});

test('slow decoding retains only the latest waiting capture', async () => {
  const previousFetch = globalThis.fetch;
  const previousDecode = globalThis.createImageBitmap;
  const decodes = [];
  const painted = [];
  let consumed = 0;
  let released = 0;
  const packets = Array.from({ length: 20 }, (_, frame_id) => packet({ ...metadata, frame_id }));
  globalThis.fetch = async () => ({ ok: true, body: { getReader: () => ({
    async read() { consumed++; return packets.length ? { value: packets.shift() } : { done: true }; },
    async cancel() {}, releaseLock() {},
  }) } });
  globalThis.createImageBitmap = () => new Promise(resolve => decodes.push(() => resolve({
    width: 2, height: 1, close() { released++; },
  })));
  const canvas = Object.assign(new globalThis.EventTarget(), { getContext: () => ({ drawImage() {} }) });
  const errors = [];
  const presentation = createFramedImages({ url: 'test', canvas, image: {},
    onFrame: frame => painted.push(frame.frame_id), onError: error => errors.push(error.message) });
  try {
    while (consumed < 21) await new Promise(resolve => setImmediate(resolve));
    assert.equal(decodes.length, 1);
    decodes.shift()();
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(decodes.length, 1);
    decodes.shift()();
    await new Promise(resolve => setImmediate(resolve));
    assert.deepEqual(painted, [0, 19]);
    assert.equal(released, 2);
    assert.deepEqual(errors, ['Image stream ended']);
  } finally {
    presentation.close();
    globalThis.fetch = previousFetch;
    globalThis.createImageBitmap = previousDecode;
  }
});

test('a restored canvas context repaints the shown image without reporting a new frame', async () => {
  const previousFetch = globalThis.fetch;
  const previousDecode = globalThis.createImageBitmap;
  const drawn = [];
  const published = [];
  let consumed = 0;
  const packets = [packet({ ...metadata, frame_id: 1 }, Buffer.from([7]))];
  // The stream stays open without newer images, as for a stopped scene.
  globalThis.fetch = async () => ({ ok: true, body: { getReader: () => ({
    async read() { consumed++; return packets.length ? { value: packets.shift() } : new Promise(() => {}); },
    async cancel() {}, releaseLock() {},
  }) } });
  globalThis.createImageBitmap = async (blob) => ({ width: 2, height: 1, bytes: [...new Uint8Array(await blob.arrayBuffer())], close() {} });
  const canvas = Object.assign(new globalThis.EventTarget(), { width: 2, height: 1, getContext: () => ({ drawImage: (bitmap) => drawn.push(bitmap.bytes) }) });
  const presentation = createFramedImages({ url: 'test', canvas,
    onFrame: (frame) => published.push(frame.frame_id), onError: (error) => assert.fail(error) });
  const settle = async () => { for (let i = 0; i < 20; i++) await new Promise((resolve) => setImmediate(resolve)); };
  try {
    while (consumed < 2) await new Promise((resolve) => setImmediate(resolve));
    await settle();
    assert.deepEqual(drawn, [[7]]);
    canvas.dispatchEvent(new globalThis.Event('contextlost'));
    canvas.dispatchEvent(new globalThis.Event('contextrestored'));
    await settle();
    assert.deepEqual(drawn, [[7], [7]], 'the restored canvas shows the image again');
    assert.deepEqual(published, [1], 'a repaint is not a new frame');
    assert.equal(canvas.frameMetadata.frame_id, 1);
    presentation.close();
    canvas.dispatchEvent(new globalThis.Event('contextrestored'));
    await settle();
    assert.equal(drawn.length, 2, 'a closed presentation leaves the canvas to its successor');
  } finally {
    presentation.close();
    globalThis.fetch = previousFetch;
    globalThis.createImageBitmap = previousDecode;
  }
});
