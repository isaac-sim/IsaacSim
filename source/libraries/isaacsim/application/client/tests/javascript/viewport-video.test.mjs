// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { connection, capture } from '../helpers/host-fixtures.ts';

import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import { createVideoPresentation } from '../../dist/renderer/panes/viewport-video.js';

test.beforeEach((t) => {
  const previous = globalThis.document;
  globalThis.document = Object.assign(new globalThis.EventTarget(), { hidden: false });
  t.after(() => { globalThis.document = previous; });
});

test('closing while an offer is pending releases the late server presentation', async (t) => {
  const previousFetch = globalThis.fetch;
  const previousPeer = globalThis.RTCPeerConnection;
  let resolveOffer;
  let notifyOffer;
  const offered = new Promise((resolve) => { notifyOffer = resolve; });
  const pending = new Promise((resolve) => { resolveOffer = resolve; });
  const released = [];
  let peer;
  globalThis.RTCPeerConnection = class {
    constructor() { peer = this; this.iceGatheringState = 'complete'; }
    createDataChannel() { return { close() {} }; }
    addTransceiver() {}
    async createOffer() { return { type: 'offer', sdp: 'offer' }; }
    async setLocalDescription(description) { this.localDescription = description; }
    async setRemoteDescription() { assert.fail('a closed peer must not receive the late answer'); }
    close() { this.closed = true; }
  };
  globalThis.fetch = async (url, options) => {
    let body = {};
    if (url.includes('/connect')) body = connection({ session_id: 'test-session' });
    if (url.includes('/presentation/offer')) { notifyOffer(); body = await pending; }
    if (url.includes('/presentation/close')) released.push(JSON.parse(options.body).id);
    return { ok: true, text: async () => JSON.stringify(body) };
  };
  t.after(() => {
    globalThis.fetch = previousFetch;
    globalThis.RTCPeerConnection = previousPeer;
    api.configure(null);
  });
  api.configure('http://host.test');
  await api.connect();
  const video = { hidden: true, srcObject: null };
  const errors = [];
  const presentation = createVideoPresentation({
    index: 0, video, onCodec() {}, onFrame() {}, onError(error) { errors.push(error); },
  });
  await offered;
  presentation.close();
  presentation.close();
  resolveOffer({ id: 'late-presentation', sdp: 'answer', codec: 'vp8' });
  await new Promise((resolve) => setImmediate(resolve));
  assert.equal(peer.closed, true);
  assert.equal(video.hidden, true);
  assert.deepEqual(released, ['late-presentation']);
  assert.deepEqual(errors, []);
});

test('metadata arriving after video updates only the matching displayed capture', async (t) => {
  const previousPeer = globalThis.RTCPeerConnection;
  const previousStream = globalThis.MediaStream;
  let peer;
  const channel = { close() {} };
  globalThis.RTCPeerConnection = class {
    constructor() { peer = this; }
    createDataChannel() { return channel; }
    addTransceiver() {}
    createOffer() { return new Promise(() => {}); }
    close() {}
  };
  globalThis.MediaStream = class { getTracks() { return []; } };
  t.after(() => {
    globalThis.RTCPeerConnection = previousPeer;
    globalThis.MediaStream = previousStream;
  });
  let sample;
  let frames = 0;
  const video = {
    play: async () => {},
    requestVideoFrameCallback(callback) { sample = callback; return 1; },
    cancelVideoFrameCallback() {},
  };
  const presentation = createVideoPresentation({
    index: 0, video, onCodec() {}, onFrame() { frames++; }, onError: assert.fail,
  });
  peer.ontrack({ track: {} });
  const deliver = (timestamp) => channel.onmessage({
    data: JSON.stringify({ rtp_timestamp: timestamp, capture: capture({ source: 'test', sequence: String(timestamp) }) }),
  });
  sample(0, { rtpTimestamp: 10, presentedFrames: 1 });
  assert.equal(video.frameMetadata, null);
  deliver(10);
  assert.equal(video.frameMetadata.capture.sequence, '10');
  assert.equal(frames, 1, 'metadata must not count as another video frame');
  sample(1, { rtpTimestamp: 11, presentedFrames: 2 });
  deliver(10);
  assert.equal(video.frameMetadata, null, 'late metadata cannot label a different capture');
  deliver(12);
  assert.equal(video.frameMetadata, null, 'future metadata cannot label the displayed capture');
  for (const data of ['{', '{}', JSON.stringify({ rtp_timestamp: 2 ** 32, capture: capture() }),
    JSON.stringify({ rtp_timestamp: 12, capture: {} })]) {
    channel.onmessage({ data });
  }
  sample(2, { rtpTimestamp: 12, presentedFrames: 3 });
  assert.equal(video.frameMetadata.capture.sequence, '12');
  presentation.close();
  deliver(12);
  assert.equal(video.frameMetadata, null);
});

for (const outcome of ['timeout', 'ice', 'pending-offer', 'hidden', 'frame', 'close', 'no-frame-callback']) {
  test(`first video frame deadline: ${outcome}`, async (t) => {
    t.mock.timers.enable({ apis: ['setTimeout'] });
    const previousPeer = globalThis.RTCPeerConnection;
    const previousFetch = globalThis.fetch;
    const previousStream = globalThis.MediaStream;
    let peer;
    let sample;
    globalThis.RTCPeerConnection = class extends globalThis.EventTarget {
      constructor() { super(); peer = this; this.iceGatheringState = outcome === 'ice' ? 'gathering' : 'complete'; }
      createDataChannel() { return { close() {} }; }
      addTransceiver() {}
      async createOffer() {
        if (outcome === 'pending-offer') return new Promise(() => {});
        return { type: 'offer', sdp: 'offer' };
      }
      async setLocalDescription(description) { this.localDescription = description; }
      async setRemoteDescription() {}
      close() {}
    };
    globalThis.MediaStream = class { getTracks() { return []; } };
    globalThis.fetch = async (url) => ({
      ok: true,
      text: async () => JSON.stringify(url.includes('/connect') ? connection() : { id: 'peer', sdp: 'answer', codec: 'vp8' }),
    });
    t.after(() => {
      globalThis.RTCPeerConnection = previousPeer;
      globalThis.fetch = previousFetch;
      globalThis.MediaStream = previousStream;
      api.configure(null);
    });
    api.configure('http://host.test');
    await api.connect();
    const errors = [];
    const video = {
      play: async () => {},
      requestVideoFrameCallback(callback) { sample = callback; return 1; },
      cancelVideoFrameCallback() {},
    };
    if (outcome === 'no-frame-callback') delete video.requestVideoFrameCallback;
    const presentation = createVideoPresentation({
      index: 0,
      video,
      onFrame() {},
      onCodec() {},
      onError(error) { errors.push(error); },
    });
    await new Promise((resolve) => setImmediate(resolve));
    if (outcome === 'ice') {
      t.mock.timers.tick(9999);
      peer.iceGatheringState = 'complete';
      peer.dispatchEvent(new globalThis.Event('icegatheringstatechange'));
      await new Promise((resolve) => setImmediate(resolve));
      t.mock.timers.tick(9999);
      assert.equal(errors.length, 0, 'ICE gathering does not consume the first-frame deadline');
    }
    if (outcome === 'frame') {
      peer.ontrack({ track: {} });
      sample(0, { presentedFrames: 1 });
    }
    if (outcome === 'no-frame-callback') {
      peer.ontrack({ track: {} });
      assert.equal(video.hidden, false);
    }
    if (outcome === 'hidden') {
      peer.ontrack({ track: {} });
      globalThis.document.hidden = true;
      globalThis.document.dispatchEvent(new globalThis.Event('visibilitychange'));
    }
    if (outcome === 'close') presentation.close();
    t.mock.timers.tick(10000);
    assert.equal(errors.length, ['timeout', 'ice'].includes(outcome) ? 1 : 0);
    if (errors.length) assert.match(errors[0].message, /WebRTC received no video/);
    if (outcome === 'hidden') {
      globalThis.document.hidden = false;
      globalThis.document.dispatchEvent(new globalThis.Event('visibilitychange'));
      t.mock.timers.tick(9999);
      assert.equal(errors.length, 0);
      sample(0, { presentedFrames: 1 });
      t.mock.timers.tick(1);
      assert.equal(errors.length, 0, 'a visible decoded frame cancels the rearmed deadline');
    }
    presentation.close();
  });
}
