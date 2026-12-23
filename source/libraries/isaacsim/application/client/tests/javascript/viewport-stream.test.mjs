// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { connection, capture as captureFixture } from '../helpers/host-fixtures.ts';

import { beforeEach, test } from 'node:test';
import assert from 'node:assert/strict';
import { ReadableStream } from 'node:stream/web';
import { chooseTransport, createStream } from '../../dist/renderer/panes/viewport-stream.js';
import * as api from '../../dist/renderer/api.js';
import * as state from '../../dist/renderer/state.js';

beforeEach(() => {
  globalThis.document = Object.assign(new globalThis.EventTarget(), { hidden: false });
});

const STREAM = '/Render/Viewport2:LdrColor';
function surfaces() {
  const element = () => ({ hidden: true, dataset: {}, getContext: () => ({ drawImage() {} }), removeAttribute() {}, addEventListener() {}, removeEventListener() {} });
  return { imageCanvas: element(), placeholder: element(), overlay: element(), fpsLabel: element() };
}
function setup(t, onStreamLost, extra = {}) {
  const requests = [];
  t.mock.method(globalThis, 'fetch', (url, options) => {
    requests.push({ url: new URL(url), signal: options.signal });
    return new Promise((resolve, reject) => options.signal.addEventListener('abort', () => reject(Error('aborted'))));
  });
  api.configure('http://host.test');
  const elements = surfaces();
  const stream = createStream({ index: 1, ...elements, ...extra, onStreamLost });
  t.after(() => { stream.detach(); api.configure(null); });
  return { stream, elements, requests };
}

test('current capabilities select framed images, video, or no stream', () => {
  const capabilities = { view_streams: [{ index: 1, stream: STREAM }] };
  assert.deepEqual(chooseTransport(capabilities, 1), { kind: 'framed-images', stream: STREAM });
  assert.deepEqual(chooseTransport({ ...capabilities, webrtc: [{ index: 1 }] }, 1),
    { kind: 'webrtc', stream: STREAM, webrtcOffered: true });
  assert.deepEqual(chooseTransport(null, 0), { kind: null, stream: null });
  assert.deepEqual(chooseTransport(capabilities, 0), { kind: null, stream: null });
});

for (const hostname of ['localhost', '127.0.0.1', '127.0.0.2', '[::1]', 'viewer.example', '192.168.1.20']) {
  test(`automatic presentation chooses by host URL: ${hostname}`, t => {
    api.configure(`http://${hostname}:8214`);
    t.after(() => api.configure(null));
    const local = ['localhost', '127.0.0.1', '127.0.0.2', '[::1]'].includes(hostname);
    for (const native_textures of [false, true]) {
      const capabilities = { view_streams: [{ index: 1, stream: STREAM }], native_textures,
        webrtc: [{ index: 1, remote_only: true }] };
      const choice = chooseTransport(capabilities, 1);
      assert.equal(choice.kind, local ? 'framed-images' : 'webrtc');
      assert.equal(Boolean(choice.gpuPossible), local && native_textures);
      capabilities.webrtc[0].remote_only = false;
      assert.equal(chooseTransport(capabilities, 1).kind, 'webrtc', 'explicit video overrides locality');
      assert.equal(chooseTransport(capabilities, 1, { output: '/Other/Color', stream_id: STREAM }).kind,
        'framed-images', 'authored outputs retain their image route');
      capabilities.webrtc = [];
      assert.equal(chooseTransport(capabilities, 1).kind, 'framed-images', 'missing video falls back to images');
    }
  });
}

test('the presentation choice of a view overrides the loopback rule', t => {
  t.after(() => { api.configure(null); state.set('presentationChoices', {}); });
  const capabilities = { view_streams: [{ index: 1, stream: STREAM }], native_textures: true,
    webrtc: [{ index: 1, remote_only: true }] };
  for (const [url, choice, kind] of [['http://127.0.0.1:8214', 'auto', 'framed-images'],
    ['http://127.0.0.1:8214', 'webrtc', 'webrtc'], ['http://viewer.example:8214', 'images', 'framed-images']]) {
    api.configure(url);
    state.setPresentationChoice(0, 'webrtc');
    state.setPresentationChoice(1, choice);
    const selected = chooseTransport(capabilities, 1);
    assert.equal(selected.kind, kind, `${choice} at ${url}`);
    assert.equal(Boolean(selected.gpuPossible), choice === 'auto', 'only Auto can select native GPU frames');
  }
});

test('transport preferences use the dock identity without changing the host view', t => {
  t.after(() => state.set('presentationChoices', {}));
  const capabilities = { view_streams: [{ index: 7, stream: STREAM }], native_textures: true,
    webrtc: [{ index: 7 }] };
  state.setPresentationChoice(42, 'images');
  const selected = chooseTransport(capabilities, 7, null, 42);
  assert.equal(selected.kind, 'framed-images');
  assert.equal(selected.gpuPossible, undefined);
  state.setPresentationChoice(42, 'webrtc');
  assert.equal(chooseTransport(capabilities, 7, null, 42).kind, 'webrtc');
});

test('subscriptions declare demand, reuse a live stream, and reopen after scene changes', t => {
  const { stream, requests } = setup(t);
  const choice = { kind: 'framed-images', stream: STREAM };
  assert.equal(stream.attach(choice), true);
  assert.equal(requests[0].url.pathname, '/stream');
  assert.equal(requests[0].url.searchParams.get('id'), STREAM);
  assert.equal(requests[0].url.searchParams.get('max_rate_hz'), '60');
  stream.attach(choice);
  assert.equal(requests.length, 1);
  stream.clear();
  assert.equal(requests[0].signal.aborted, true);
  assert.equal(stream.stream(), null);
  assert.equal(stream.displayedStream(), STREAM);
  stream.attach(choice);
  assert.equal(requests.length, 2);
  stream.detach();
  assert.equal(requests[1].signal.aborted, true);
  assert.equal(stream.attach(choice), false);
});

test('HTTP failure reports a lost stream once', async t => {
  const lost = [];
  const { stream } = setup(t, () => lost.push(true));
  t.mock.method(globalThis, 'fetch', async () => ({ ok: false, status: 503 }));
  stream.attach({ stream: STREAM, kind: 'framed-images' });
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(lost, [true]);
  stream.clear();
  assert.deepEqual(lost, [true]);
});

test('status follows the actual codec, names the image codec beside a WebRTC offer, and disposal removes it', t => {
  const { stream } = setup(t);
  stream.attach({ stream: STREAM, kind: 'framed-images' });
  stream.sampleFromHost({ completed: 1 }, { encoding: 'jpeg' });
  assert.deepEqual(state.get('viewportTransports')[1], { method: 'framed-images', encoding: 'jpeg' });
  stream.sampleFromHost({ completed: 2 }, { encoding: 'png' });
  assert.deepEqual(state.get('viewportTransports')[1], { method: 'framed-images', encoding: 'png' });
  stream.attach({ stream: STREAM, kind: 'framed-images', webrtcOffered: true });
  stream.sampleFromHost({ completed: 3 }, { encoding: 'jpeg' });
  assert.deepEqual(state.get('viewportTransports')[1], { method: 'framed-images', encoding: 'jpeg', webrtcOffered: true, imageCodec: 'jpeg' });
  stream.detach();
  assert.equal(state.get('viewportTransports')[1], undefined);
});

test('FPS counts decoded images instead of producer publications or sparse identities', async t => {
  let frames = 0;
  const { stream, elements } = setup(t, null, { onFrame: () => frames++ });
  let now = 0;
  let producer;
  t.mock.method(performance, 'now', () => now);
  t.mock.method(globalThis, 'fetch', async () => new Response(new ReadableStream({
    start(controller) { producer = controller; },
  })));
  globalThis.createImageBitmap = async () => ({ width: 2, height: 2, close() {} });
  t.after(() => { delete globalThis.createImageBitmap; });
  elements.imageCanvas.getContext = () => ({ drawImage() {} });
  state.set('sim', { run_state: 'playing' });
  stream.attach({ stream: STREAM, kind: 'framed-images' });
  async function paint(sequence) {
    const metadata = new TextEncoder().encode(JSON.stringify({ encoding: 'jpeg', width: 2, height: 2, frame_id: sequence, capture: captureFixture({ sequence: String(sequence) }) }));
    const packet = new Uint8Array(8 + metadata.length + 1);
    const header = new DataView(packet.buffer);
    header.setUint32(0, metadata.length);
    header.setUint32(4, 1);
    packet.set(metadata, 8);
    producer.enqueue(packet);
    await new Promise(resolve => setImmediate(resolve));
  }
  state.setViewportError(1, 'previous stream failed');
  assert.equal(frames, 0, 'subscribing is not a shown frame');
  await paint(33_333_336);
  assert.equal(state.get('viewportErrors')[1], undefined, 'a decoded frame clears the transport failure');
  assert.equal(frames, 1);
  now = 1000;
  await paint(2_000_000_000);
  stream.sampleFromHost({ completed: 1000 });
  assert.equal(elements.fpsLabel.textContent, '1 fps');
  for (now = 2000; now <= 5000; now += 1000) stream.sampleFromHost({ completed: 1000 + now });
  assert.equal(elements.fpsLabel.textContent, 'stalled');
  producer.close();
});

test('live authored output selection overrides stale capabilities and uses HTTP previews', () => {
  const capabilities = { native_textures: true, webrtc: [{ index: 1 }], view_streams: [{ index: 1, stream: STREAM }] };
  const authored = { stream_id: '/Render/Product:DepthSD', output: { source_name: 'DepthSD' } };
  assert.deepEqual(chooseTransport(capabilities, 1, authored), { kind: 'framed-images', stream: authored.stream_id });
  assert.deepEqual(chooseTransport(capabilities, 1, { stream_id: null }), { kind: null, stream: null });
  assert.equal(chooseTransport(capabilities, 1, { stream_id: STREAM, output: null }).kind, 'webrtc');
});

test('a camera without a supported output clears the previous subscription', t => {
  const { stream, requests } = setup(t);
  stream.attach({ kind: 'framed-images', stream: STREAM });
  assert.equal(stream.attach({ kind: null, stream: null }), false);
  assert.equal(requests[0].signal.aborted, true);
  assert.equal(stream.displayedStream(), null);
});

for (const failure of ['constructor', 'signaling', 'connection']) {
  test(`WebRTC ${failure} failure falls back to framed HTTP without repeated negotiation`, async t => {
    let attempts = 0, peer;
    const previous = globalThis.RTCPeerConnection;
    globalThis.RTCPeerConnection = class {
      constructor() {
        attempts++;
        if (failure === 'constructor') throw Error('Video unavailable');
        peer = this;
        this.iceGatheringState = 'complete';
      }
      createDataChannel() { return { close() {} }; }
      addTransceiver() {}
      async createOffer() {
        if (failure === 'signaling') throw Error('Video unavailable');
        return { type: 'offer', sdp: 'offer' };
      }
      async setLocalDescription(description) { this.localDescription = description; }
      async setRemoteDescription() {}
      close() { this.closed = true; }
    };
    const requests = [];
    t.mock.method(globalThis, 'fetch', async (url, options) => {
      if (new URL(url).pathname === '/stream') {
        requests.push(url);
        return new Promise((resolve, reject) => options.signal.addEventListener('abort', () => reject(Error('aborted'))));
      }
      return { ok: true, text: async () => JSON.stringify(connection({ session_id: 'test', id: 'test', sdp: 'answer', codec: 'vp8' })) };
    });
    api.configure('http://host.test');
    await api.connect();
    const stream = createStream({ index: 1, ...surfaces(), videoSurface: { hidden: true, srcObject: null } });
    t.after(() => { stream.detach(); globalThis.RTCPeerConnection = previous; api.configure(null); });
    const choice = { kind: 'webrtc', stream: STREAM };
    stream.attach(choice);
    await new Promise(resolve => setImmediate(resolve));
    if (failure === 'connection') { peer.connectionState = 'failed'; peer.onconnectionstatechange(); }
    assert.equal(stream.presentation(), 'framed-images');
    assert.equal(new URL(requests[0]).searchParams.get('id'), STREAM);
    assert.match(state.get('viewportTransports')[1].fallback, /Video/);
    stream.attach(choice);
    assert.equal(requests.length, 1);
    assert.equal(attempts, 1);
    if (peer) assert.equal(peer.closed, true);
    stream.clear(); // A scene reload must retry video, even if its stream id is unchanged.
    stream.attach(choice);
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(attempts, 2);
  });
}

test('gizmos consume the displayed image capture and discard it on rebind', t => {
  const { stream, elements } = setup(t);
  const metadata = { capture: { capture_id: '42', transforms: { cube: Array(16).fill(0) } } };
  assert.equal(stream.frameMetadata(), null);
  stream.attach({ stream: STREAM, kind: 'framed-images' });
  elements.imageCanvas.frameMetadata = metadata;
  elements.imageCanvas.hidden = false;
  assert.equal(stream.frameMetadata(), metadata);
  elements.imageCanvas.hidden = true;
  assert.equal(stream.frameMetadata(), null);
  elements.imageCanvas.hidden = false;
  stream.clear();
  assert.equal(stream.frameMetadata(), null);
  stream.attach({ stream: '/new:color', kind: 'framed-images' });
  assert.equal(stream.frameMetadata(), null);
});

test('CPU-only GPU probe closes its lease and keeps the current image subscription', async t => {
  const gpuSurface = { hidden: true, dataset: {} };
  const reason = 'This renderer published pixels without a native texture';
  const closed = [];
  const original = globalThis.simHost;
  globalThis.simHost = {
    gpuOpen: async () => 'lease',
    gpuFrame: async () => ({ imageFallback: reason }),
    gpuClose: async (...args) => closed.push(args),
  };
  t.after(() => { globalThis.simHost = original; });
  const { stream, requests } = setup(t, null, { gpuSurface });
  const choice = { stream: STREAM, kind: 'framed-images', gpuPossible: true };
  stream.attach(choice);
  await new Promise(resolve => setImmediate(resolve));
  stream.attach(choice);
  assert.equal(stream.presentation(), 'framed-images');
  assert.equal(requests.length, 1);
  assert.equal(requests[0].signal.aborted, false);
  assert.equal(state.get('viewportTransports')[1].fallback, reason);
  assert.equal(gpuSurface.hidden, true);
  assert.deepEqual(closed, [[1, 'lease']]);
});

test('gizmos switch to the GPU capture and discard it after fallback', async t => {
  const gpuSurface = { hidden: true, dataset: {} };
  const capture = captureFixture({ capture_id: '42', transforms: { cube: Array(16).fill(0) } });
  let callback, fail = false;
  const original = globalThis.simHost;
  globalThis.simHost = {
    gpuOpen: async () => 'lease',
    gpuFrame: async () => {
      if (fail) throw new Error('Device lost');
      gpuSurface.dataset.frameCapture = JSON.stringify(capture);
      return { sequence: 42 };
    },
    gpuClose: async () => {},
  };
  globalThis.requestAnimationFrame = fn => { callback = fn; return 1; };
  globalThis.cancelAnimationFrame = () => {};
  t.after(() => {
    globalThis.simHost = original;
    delete globalThis.requestAnimationFrame;
    delete globalThis.cancelAnimationFrame;
  });
  const { stream, elements } = setup(t, null, { gpuSurface });
  stream.attach({ stream: STREAM, kind: 'framed-images', gpuPossible: true });
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(stream.presentation(), 'shared_gpu');
  assert.deepEqual(stream.frameMetadata().capture, capture);
  fail = true;
  await callback();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(stream.presentation(), 'framed-images');
  assert.equal(stream.frameMetadata(), null);
  elements.imageCanvas.hidden = false;
  elements.imageCanvas.frameMetadata = { capture: { capture_id: 'http-43' } };
  assert.equal(stream.frameMetadata().capture.capture_id, 'http-43');
});

for (const codec of ['h264', 'vp8']) {
  test(`video status reports negotiated ${codec} and clears it for a new stream`, async t => {
    const previous = globalThis.RTCPeerConnection;
    globalThis.RTCPeerConnection = class {
      constructor() { this.iceGatheringState = 'complete'; }
      createDataChannel() { return { close() {} }; }
      addTransceiver() {}
      async createOffer() { return { type: 'offer', sdp: 'offer' }; }
      async setLocalDescription(description) { this.localDescription = description; }
      async setRemoteDescription() {}
      close() {}
    };
    t.mock.method(globalThis, 'fetch', async (url) => ({
      ok: true,
      text: async () => JSON.stringify(url.includes('/connect') ? connection({ session_id: 'test' }) :
        { id: 'presentation', sdp: 'answer', codec }),
    }));
    api.configure('http://host.test');
    await api.connect();
    const stream = createStream({ index: 1, ...surfaces(), videoSurface: { hidden: true, srcObject: null } });
    t.after(() => { stream.detach(); globalThis.RTCPeerConnection = previous; api.configure(null); });
    stream.attach({ kind: 'webrtc', stream: STREAM });
    assert.deepEqual(state.get('viewportTransports')[1], { method: 'webrtc', encoding: null });
    await new Promise(resolve => setImmediate(resolve));
    assert.deepEqual(state.get('viewportTransports')[1], { method: 'webrtc', encoding: codec });
    stream.attach({ kind: 'webrtc', stream: '/new:color' });
    assert.deepEqual(state.get('viewportTransports')[1], { method: 'webrtc', encoding: null });
    stream.detach();
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(state.get('viewportTransports')[1], undefined);
  });
}
