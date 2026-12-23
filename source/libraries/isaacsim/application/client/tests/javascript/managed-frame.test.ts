// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { connection, capabilities } from '../helpers/host-fixtures.ts';

import test from 'node:test';
import assert from 'node:assert/strict';
import * as api from '../../dist/renderer/api.js';
import { createManagedImage } from '../../dist/renderer/panes/managed-image.js';
import * as selection from '../../dist/renderer/selection.js';
import * as state from '../../dist/renderer/state.js';
import { describeHostStatus } from '../../dist/renderer/panes/statusbar.js';
import { present } from '../helpers/assertions.ts';

test('binary frame reads discard replies from an earlier host connection', async (t) => {
  const previous = globalThis.fetch;
  t.after(() => {
    globalThis.fetch = previous;
    api.configure(null);
  });
  let resolveFrame!: (blob: Blob) => void;
  globalThis.fetch = async (input) => {
    const url = String(input);
    if (url.includes('/connect')) return Response.json(connection({ session_id: 'client' }));
    const response = new Response(null, { headers: { 'X-Frame-capture': '9007199254740993' } });
    t.mock.method(
      response,
      'blob',
      () =>
        new Promise<Blob>((resolve) => {
          resolveFrame = resolve;
        }),
    );
    return response;
  };
  api.configure('http://127.0.0.1:1234', 'token');
  await api.connect();
  const pending = api.managedFrame('pane', new AbortController().signal);
  await new Promise((resolve) => setImmediate(resolve));
  api.configure('http://127.0.0.1:5678', 'new-token');
  resolveFrame(new Blob(['old image']));
  await assert.rejects(pending, { name: 'AbortError' });
});

test('Image polling is bounded independently of display refresh and skips unchanged decoding', async (t) => {
  const previousDocument = globalThis.document;
  const previousBitmap = globalThis.createImageBitmap;
  let draws = 0;
  let decodes = 0;
  globalThis.document = {
    createElement: () => ({
      dataset: {},
      classList: { toggle() {} },
      append() {},
      addEventListener() {},
      removeEventListener() {},
      getContext: () => ({
        drawImage() {
          draws++;
        },
      }),
    }),
  } as unknown as Document;
  globalThis.createImageBitmap = async () => {
    decodes++;
    return { width: 4, height: 3, close() {} };
  };
  let scheduled: (() => void | Promise<void>) | undefined;
  const timer = 42 as unknown as ReturnType<typeof setTimeout>;
  t.mock.method(globalThis, 'setTimeout', (callback: () => void | Promise<void>, delay: number) => {
    assert.equal(delay, 33);
    scheduled = callback;
    return timer;
  });
  const clear = t.mock.method(globalThis, 'clearTimeout', () => {});
  const token = '1:9007199254740993:5:0';
  let requests = 0;
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const parsed = new URL(url);
    if (parsed.pathname === '/connect') return Response.json(connection({ session_id: 'client' }));
    if (parsed.pathname.endsWith('/presented')) return Response.json({ ready: true });
    assert.equal(parsed.pathname, '/managed-frame');
    requests++;
    if (requests === 1) return new Response('png', { headers: { 'X-Frame-capture': token } });
    assert.equal(parsed.searchParams.get('after'), token);
    const response = new Response(null, { status: 204, headers: { 'X-Frame-capture': token } });
    t.mock.method(response, 'blob', () => {
      assert.fail('unchanged frames must not read a blob');
    });
    return response;
  });
  t.after(() => {
    api.configure(null);
    globalThis.document = previousDocument;
    globalThis.createImageBitmap = previousBitmap;
  });
  api.configure('http://viewer.test');
  await api.connect();
  const pane = createManagedImage({ type: 'managed-image', id: 'pane', navigation: false }, { focusIndex: 0 });
  t.after(() => pane.dispose());
  await pane.bind(capabilities());
  await new Promise((resolve) => setImmediate(resolve));
  assert.equal(requests, 1);
  assert.equal(decodes, 1);
  assert.equal(draws, 1);
  assert.equal(typeof scheduled, 'function');
  for (let index = 0; index < 5; index++) {
    await present(scheduled)();
    assert.equal(requests, index + 2);
    assert.equal(decodes, 1);
    assert.equal(draws, 1);
  }
  await pane.bind(null);
  assert.equal(present(clear.mock.calls.at(-1)).arguments[0], timer);
});

test('a restored canvas context reads and draws the shown frame again', async (t) => {
  const previousDocument = globalThis.document;
  const previousBitmap = globalThis.createImageBitmap;
  let draws = 0;
  const restoreListeners: (() => void)[] = [];
  globalThis.document = {
    createElement: () => ({
      dataset: {},
      classList: { toggle() {} },
      append() {},
      addEventListener(type: string, listener: () => void) {
        if (type === 'contextrestored') restoreListeners.push(listener);
      },
      removeEventListener() {},
      getContext: () => ({
        drawImage() {
          draws++;
        },
      }),
    }),
  } as unknown as Document;
  globalThis.createImageBitmap = async () => ({ width: 4, height: 3, close() {} }) as unknown as ImageBitmap;
  let scheduled: (() => void | Promise<void>) | undefined;
  t.mock.method(globalThis, 'setTimeout', (callback: () => void | Promise<void>) => {
    scheduled = callback;
    return 42 as unknown as ReturnType<typeof setTimeout>;
  });
  t.mock.method(globalThis, 'clearTimeout', () => {});
  const token = '1:9007199254740993:5:0';
  const afters: (string | null)[] = [];
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const parsed = new URL(url);
    if (parsed.pathname === '/connect') return Response.json(connection({ session_id: 'client' }));
    if (parsed.pathname.endsWith('/presented')) return Response.json({ ready: true });
    const after = parsed.searchParams.get('after');
    afters.push(after);
    // A stopped producer keeps the same frame: it is sent in full only to a reader that does not have it.
    if (after === token) return new Response(null, { status: 204, headers: { 'X-Frame-capture': token } });
    return new Response('png', { headers: { 'X-Frame-capture': token } });
  });
  t.after(() => {
    api.configure(null);
    globalThis.document = previousDocument;
    globalThis.createImageBitmap = previousBitmap;
  });
  api.configure('http://viewer.test');
  await api.connect();
  const pane = createManagedImage({ type: 'managed-image', id: 'pane', navigation: false }, { focusIndex: 0 });
  t.after(() => pane.dispose());
  await pane.bind(capabilities());
  await new Promise((resolve) => setImmediate(resolve));
  await present(scheduled)();
  assert.deepEqual(afters, [null, token]);
  assert.equal(draws, 1);
  assert.equal(restoreListeners.length, 1, 'only the image canvas repaints on restore');
  present(restoreListeners[0])();
  await present(scheduled)();
  assert.deepEqual(afters, [null, token, null]);
  assert.equal(draws, 2, 'the restored canvas shows the frame again');
  await pane.bind(null);
});

test('failed image reads mark the viewport failed while the host is ready, and a frame clears it', async (t) => {
  const previous = { document: globalThis.document, createImageBitmap: globalThis.createImageBitmap };
  const children: HTMLElement[] = [];
  globalThis.document = {
    createElement: () => ({
      dataset: {},
      classList: { toggle() {} },
      append(...elements: HTMLElement[]) {
        children.push(...elements);
      },
      addEventListener() {},
      removeEventListener() {},
      getContext: () => ({ drawImage() {} }),
    }),
  } as unknown as Document;
  globalThis.createImageBitmap = async () => ({ width: 4, height: 3, close() {} }) as unknown as ImageBitmap;
  let scheduled: (() => Promise<void>) | undefined;
  t.mock.method(globalThis, 'setTimeout', (callback: () => Promise<void>) => {
    scheduled = callback;
    return 1;
  });
  t.mock.method(globalThis, 'clearTimeout', () => {});
  let reply: () => Response = () => Response.json({ code: 'no_frame', message: 'Nothing presented' }, { status: 409 });
  let acknowledgement = Promise.resolve();
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const path = new URL(url).pathname;
    if (path === '/connect') return Response.json(connection({ session_id: 'client' }));
    if (path === '/managed-frame/presented') {
      await acknowledgement;
      return Response.json({ ready: false });
    }
    return reply();
  });
  t.after(() => {
    api.configure(null);
    state.set('viewportErrors', {});
    state.set('presentationChoices', {});
    Object.assign(globalThis, previous);
  });
  api.configure('http://viewer.test');
  await api.connect();
  const shown = t.mock.fn();
  const pane = createManagedImage(
    { type: 'managed-image', id: 'pane', navigation: false },
    { focusIndex: 4, onShown: shown },
  );
  t.after(() => pane.dispose());
  const explanation = present(children.find((element) => element.className?.includes('managed-image-error')));
  assert.equal(pane.reportsContent, true);
  const read = async () => {
    await present(scheduled)();
    await new Promise((resolve) => setImmediate(resolve));
  };
  await pane.bind(capabilities());
  await new Promise((resolve) => setImmediate(resolve));
  // A source with nothing presented yet is still starting, not failed.
  assert.equal(state.get('viewportErrors')[4], undefined);
  assert.equal(shown.mock.callCount(), 0);
  assert.equal(explanation.hidden, true);
  reply = () => Response.json({ code: 'stream_stopped', message: 'Frame delivery stopped' }, { status: 503 });
  await read();
  assert.equal(state.get('viewportErrors')[4], 'Frame delivery stopped');
  assert.equal(shown.mock.callCount(), 1, 'the parent can uncover the explanation before the first frame');
  assert.equal(explanation.hidden, false);
  assert.equal(explanation.textContent, 'Frame delivery stopped');
  assert.equal(
    describeHostStatus({ status: 'ready', detail: '' }, { viewportErrors: state.get('viewportErrors') }).text,
    'host: viewport 5 failed',
  );
  reply = () => new Response('png', { headers: { 'X-Frame-capture': '1:1:1:0', 'Content-Type': 'image/png' } });
  let acknowledge!: () => void;
  acknowledgement = new Promise((resolve) => (acknowledge = resolve));
  const drawing = present(scheduled)();
  for (let index = 0; index < 5; index++) await new Promise((resolve) => setImmediate(resolve));
  // The image is on screen; its acknowledgement does not decide whether the viewport works.
  assert.equal(state.get('viewportErrors')[4], undefined);
  assert.equal(shown.mock.callCount(), 2);
  assert.equal(explanation.hidden, true);
  acknowledge();
  await drawing;
  reply = () => Response.json({ code: 'stream_stopped', message: 'Frame delivery stopped' }, { status: 503 });
  await read();
  assert.equal(state.get('viewportErrors')[4], 'Frame delivery stopped');
  assert.equal(explanation.hidden, false, 'surface an error after the first frame, too');
  // The host replies "unchanged" only when its newest frame is the one already drawn, so the picture is current.
  reply = () => new Response(null, { status: 204, headers: { 'X-Frame-capture': '1:1:1:0' } });
  await read();
  assert.equal(state.get('viewportErrors')[4], undefined, 'an unchanged reply proves the drawn frame is current');
  assert.equal(explanation.hidden, true, 'an unchanged reply uncovers the current picture');
  assert.equal(shown.mock.callCount(), 3, 'an unchanged reply draws nothing');
  reply = () => Response.json({ code: 'stream_stopped', message: 'Frame delivery stopped' }, { status: 503 });
  await read();
  assert.equal(state.get('viewportErrors')[4], 'Frame delivery stopped');
  // Switching presentation re-subscribes; that alone does not prove the viewport recovered.
  state.setPresentationChoice(4, 'images');
  assert.equal(state.get('viewportErrors')[4], 'Frame delivery stopped');
  await pane.bind(null);
  assert.equal(state.get('viewportErrors')[4], undefined, 'releasing the transport clears its failure');
  assert.equal(explanation.hidden, true);
});

test('a failed acknowledgement of a drawn image reports the error without marking the viewport failed', async (t) => {
  const previous = { document: globalThis.document, createImageBitmap: globalThis.createImageBitmap };
  globalThis.document = {
    createElement: () => ({
      dataset: {},
      classList: { toggle() {} },
      append() {},
      addEventListener() {},
      removeEventListener() {},
      getContext: () => ({ drawImage() {} }),
    }),
  } as unknown as Document;
  globalThis.createImageBitmap = async () => ({ width: 4, height: 3, close() {} }) as unknown as ImageBitmap;
  t.mock.method(globalThis, 'setTimeout', () => 1);
  t.mock.method(globalThis, 'clearTimeout', () => {});
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const path = new URL(url).pathname;
    if (path === '/connect') return Response.json(connection({ session_id: 'client' }));
    if (path === '/managed-frame/presented') {
      return Response.json({ code: 'internal', message: 'acknowledgement failed' }, { status: 500 });
    }
    return new Response('png', { headers: { 'X-Frame-capture': '1:1:1:0', 'Content-Type': 'image/png' } });
  });
  t.after(() => {
    api.configure(null);
    state.set('viewportErrors', {});
    state.clearError();
    Object.assign(globalThis, previous);
  });
  api.configure('http://viewer.test');
  await api.connect();
  // A failure left by an earlier read must also clear once the picture is current.
  state.setViewportError(2, 'Frame delivery stopped');
  let shown = 0;
  const pane = createManagedImage(
    { type: 'managed-image', id: 'pane', navigation: false },
    { focusIndex: 2, onShown: () => shown++ },
  );
  await pane.bind(capabilities());
  for (let index = 0; index < 6; index++) await new Promise((resolve) => setImmediate(resolve));
  assert.equal(shown, 1);
  assert.equal(state.get('viewportErrors')[2], undefined, 'the drawn image is on screen');
  assert.match(state.get('error')?.message ?? '', /^frame:pane: .*acknowledgement failed/);
  state.setViewportError(2, 'Frame delivery stopped');
  pane.dispose();
  assert.equal(state.get('viewportErrors')[2], undefined, 'a disposed pane reports nothing');
});

test('an acknowledgement from a released binding leaves the new binding unchanged', async (t) => {
  const previous = { document: globalThis.document, createImageBitmap: globalThis.createImageBitmap };
  globalThis.document = {
    createElement: () => ({
      dataset: {},
      classList: { toggle() {} },
      append() {},
      addEventListener() {},
      removeEventListener() {},
      getContext: () => ({ drawImage() {} }),
    }),
  } as unknown as Document;
  globalThis.createImageBitmap = async () => ({ width: 4, height: 3, close() {} }) as unknown as ImageBitmap;
  let scheduled: (() => Promise<void>) | undefined;
  t.mock.method(globalThis, 'setTimeout', (callback: () => Promise<void>) => {
    scheduled = callback;
    return 1;
  });
  t.mock.method(globalThis, 'clearTimeout', () => {});
  let release!: () => void;
  const delayed = new Promise<void>((resolve) => (release = resolve));
  let acknowledgements = 0;
  let capture = 0;
  const image = () =>
    new Response('png', { headers: { 'X-Frame-capture': `1:1:${++capture}:0`, 'Content-Type': 'image/png' } });
  let reply: () => Response = image;
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    const path = new URL(url).pathname;
    if (path === '/connect') return Response.json(connection({ session_id: 'client' }));
    if (path === '/managed-frame/presented') {
      acknowledgements++;
      await delayed;
      return Response.json({ ready: true });
    }
    return reply();
  });
  t.after(() => {
    release();
    api.configure(null);
    state.set('viewportErrors', {});
    Object.assign(globalThis, previous);
  });
  const flush = async () => {
    for (let index = 0; index < 5; index++) await new Promise((resolve) => setImmediate(resolve));
  };
  api.configure('http://viewer.test');
  await api.connect();
  const pane = createManagedImage({ type: 'managed-image', id: 'pane', navigation: false }, { focusIndex: 4 });
  t.after(() => pane.dispose());
  await pane.bind(capabilities());
  await flush();
  assert.equal(acknowledgements, 1, 'the first binding drew a frame and waits for its acknowledgement');
  await pane.bind(null);
  reply = () => Response.json({ code: 'stream_stopped', message: 'New connection failed' }, { status: 503 });
  await pane.bind(capabilities());
  await flush();
  assert.equal(state.get('viewportErrors')[4], 'New connection failed');
  release();
  await flush();
  assert.equal(state.get('viewportErrors')[4], 'New connection failed');
  // The new binding still has to acknowledge its own first frame.
  reply = image;
  await present(scheduled)();
  await flush();
  assert.equal(acknowledgements, 2);
  assert.equal(state.get('viewportErrors')[4], undefined);
});

for (const navigation of [true, false])
  test(`a click on a picking managed image posts its normalized point and keeps the selection (navigation: ${navigation})`, async (t) => {
    const previousDocument = globalThis.document;
    const canvases: Array<{ fire(type: string): void }> = [];
    globalThis.document = {
      addEventListener() {},
      removeEventListener() {},
      createElement: (tag: string) => {
        const listeners = new Map<string, (event: object) => void>();
        const element = {
          dataset: {},
          width: 640,
          height: 360,
          classList: { add() {}, remove() {}, toggle() {} },
          append() {},
          addEventListener: (name: string, listener: (event: object) => void) => listeners.set(name, listener),
          removeEventListener() {},
          getBoundingClientRect: () => ({ left: 0, top: 0, width: 640, height: 360 }),
          setPointerCapture() {},
          hasPointerCapture: () => false,
          getContext: () => ({ drawImage() {} }),
          fire: (type: string) =>
            listeners.get(type)?.({
              type,
              button: 0,
              pointerId: 1,
              clientX: 160,
              clientY: 270,
              preventDefault() {},
              stopPropagation() {},
            }),
        };
        if (tag === 'canvas') canvases.push(element);
        return element;
      },
    } as unknown as Document;
    const clicks: unknown[] = [];
    t.mock.method(globalThis, 'fetch', async (url: string, init?: RequestInit) => {
      const path = new URL(url).pathname;
      if (path === '/connect') return Response.json(connection({ session_id: 'client' }));
      if (path === '/managed-camera') {
        if (init?.method === 'POST') clicks.push(JSON.parse(String(init.body)));
        return Response.json({ locked: false, lockable: false });
      }
      return new Promise<Response>(() => {});
    });
    t.after(() => {
      api.configure(null);
      globalThis.document = previousDocument;
    });
    api.configure('http://viewer.test');
    await api.connect();
    const pane = createManagedImage(
      { type: 'managed-image', id: 'pane', navigation, picking: true },
      { focusIndex: 0 },
    );
    t.after(() => pane.dispose());
    await pane.bind(capabilities());
    selection.set(['/World/A']);
    t.after(() => selection.set([]));
    const canvas = present(canvases[0]);
    canvas.fire('pointerdown');
    canvas.fire('pointerup');
    await new Promise((resolve) => setImmediate(resolve));
    assert.deepEqual(clicks, [{ id: 'pane', operations: { click: [0.25, 0.75] } }]);
    // Clicks belong to the application; they must not clear what custom panels selected.
    assert.deepEqual(selection.get(), ['/World/A']);
  });

for (const imageCodec of ['png', 'jpeg'])
  test(`browser panes keep ${imageCodec} until video starts, fall back, and follow the choice`, async (t) => {
    const previous = { document: globalThis.document, createImageBitmap: globalThis.createImageBitmap };
    const elements: Record<string, Array<{ hidden: boolean }>> = {};
    let sample: ((now: number, metadata: object) => void) | undefined;
    globalThis.document = {
      addEventListener() {},
      removeEventListener() {},
      createElement: (tag: string) => {
        const element = {
          hidden: false,
          dataset: {},
          classList: { add() {}, remove() {}, toggle() {} },
          append() {},
          addEventListener() {},
          removeEventListener() {},
          getContext: () => ({ drawImage() {} }),
          play: async () => {},
          requestVideoFrameCallback: (callback: typeof sample) => ((sample = callback), 1),
          cancelVideoFrameCallback() {},
        };
        (elements[tag] ??= []).push(element);
        return element;
      },
    } as unknown as Document;
    let decodes = 0;
    globalThis.createImageBitmap = async () => {
      decodes++;
      return { width: 4, height: 3, close() {} } as unknown as ImageBitmap;
    };
    let peer: { ontrack(event: object): void; onconnectionstatechange(): void; connectionState: string } | undefined;
    let peerClosed = false;
    let peers = 0;
    let rejectPeer = false;
    Object.assign(globalThis, {
      RTCPeerConnection: class {
        iceGatheringState = 'complete';
        localDescription = { type: 'offer', sdp: 'offer' };
        constructor() {
          if (rejectPeer) throw new Error('WebRTC unavailable');
          peer = this as never;
          peers++;
        }
        createDataChannel = () => ({ close() {} });
        addTransceiver() {}
        createOffer = async () => this.localDescription;
        async setLocalDescription() {}
        async setRemoteDescription() {}
        close = () => (peerClosed = true);
      },
      MediaStream: class {
        getTracks = () => [];
      },
    });
    let scheduled: (() => Promise<void>) | undefined;
    t.mock.method(globalThis, 'setTimeout', (callback: () => Promise<void>, delay?: number) => {
      if (delay === 33) scheduled = callback;
      return 1;
    });
    let reads = 0;
    let acks = 0;
    let pendingFrame: Promise<void> | null = null;
    let pendingAcknowledgement: Promise<void> | null = null;
    const closed: string[] = [];
    let responseCodec = imageCodec;
    let unchanged = false;
    let after: string | null = null;
    t.mock.method(globalThis, 'fetch', async (url: string, init?: RequestInit) => {
      const path = new URL(url).pathname;
      if (path === '/connect') return Response.json(connection({ session_id: 'client' }));
      if (path === '/presentation/offer') return Response.json({ id: 'peer', sdp: 'answer', codec: 'vp8' });
      if (path === '/presentation/close') {
        closed.push(JSON.parse(String(init?.body)).id);
        return Response.json({});
      }
      // Only the second image acknowledgement makes the viewer ready.
      if (path === '/managed-frame/presented') {
        await pendingAcknowledgement;
        return Response.json({ ready: ++acks > 1 });
      }
      after = new URL(url).searchParams.get('after');
      if (unchanged) {
        reads++;
        return new Response(null, { status: 204 });
      }
      const response = new Response(responseCodec, {
        headers: { 'X-Frame-capture': `1:1:${++reads}:0`, 'Content-Type': `image/${responseCodec}` },
      });
      await pendingFrame;
      return response;
    });
    t.after(() => {
      api.configure(null);
      state.set('presentationChoices', {});
      Object.assign(globalThis, previous);
      Reflect.deleteProperty(globalThis, 'RTCPeerConnection');
      Reflect.deleteProperty(globalThis, 'MediaStream');
    });
    api.configure('http://viewer.test');
    await api.connect();
    const pane = createManagedImage(
      { type: 'managed-image', id: 'pane', navigation: false, gpu_view: 3, video_view: 3 },
      { focusIndex: 0 },
    );
    t.after(() => pane.dispose());
    await pane.bind(capabilities());
    for (let index = 0; index < 5; index++) await new Promise((resolve) => setImmediate(resolve));
    const [image, video] = [present(elements.canvas?.[0]), present(elements.video?.[0])];
    assert.equal(reads, 1, 'images poll while video negotiates');
    assert.deepEqual(state.get('viewportTransports')[0], {
      method: 'framed-images',
      encoding: imageCodec,
      webrtcOffered: true,
      imageCodec,
    });
    present(peer).ontrack({ track: {} });
    assert.equal(video.hidden, true, 'a track without a decoded frame keeps the image visible');
    present(sample)(0, { presentedFrames: 1 });
    assert.deepEqual([video.hidden, image.hidden], [false, true]);
    assert.deepEqual(state.get('viewportTransports')[0], {
      method: 'webrtc',
      encoding: 'vp8',
      webrtcOffered: true,
      imageCodec,
    });
    const finishAcknowledgement = present(scheduled);
    scheduled = undefined;
    responseCodec = 'png';
    await finishAcknowledgement();
    assert.deepEqual(
      state.get('viewportTransports')[0],
      {
        method: 'webrtc',
        encoding: 'vp8',
        webrtcOffered: true,
        imageCodec: 'png',
      },
      'an image response updates the fallback codec while video stays visible',
    );
    assert.deepEqual([reads, acks], [2, 2], 'images continue until one makes the viewer ready');
    assert.equal(scheduled, undefined, 'acknowledged video leaves no image polling timer');
    unchanged = true;
    const retainedDecodes = decodes;
    present(peer).connectionState = 'failed';
    present(peer).onconnectionstatechange();
    await new Promise((resolve) => setImmediate(resolve));
    assert.equal(after, '1:1:2:0', 'video failure retains the last image capture token');
    assert.equal(decodes, retainedDecodes, 'unchanged fallback reuses the retained canvas');
    unchanged = false;
    assert.deepEqual([video.hidden, image.hidden, peerClosed, closed], [true, false, true, ['peer']]);
    assert.equal(reads, 3, 'images resume directly after video fails');
    assert.match(state.get('error')?.message ?? '', /Video connection failed/);
    let gpuOpened = false;
    Object.assign(globalThis, {
      simHost: {
        gpuOpen: async () => {
          gpuOpened = true;
          return 'lease';
        },
      },
    });
    t.after(() => Reflect.deleteProperty(globalThis, 'simHost'));
    state.setPresentationChoice(0, 'images');
    assert.equal(state.get('error'), null, 'changing transport clears the video error');
    assert.equal(gpuOpened, false, 'the image choice skips an available GPU bridge');
    let releaseFrame: (() => void) | undefined;
    pendingFrame = new Promise((resolve) => {
      releaseFrame = resolve;
    });
    state.setPresentationChoice(0, 'webrtc');
    assert.equal(peers, 2, 'a new choice restarts the pane, and only Auto or WebRTC negotiates video');
    await new Promise((resolve) => setImmediate(resolve));
    present(peer).ontrack({ track: {} });
    present(sample)(0, { presentedFrames: 1 });
    const pendingReads = reads;
    present(peer).connectionState = 'failed';
    present(peer).onconnectionstatechange();
    assert.equal(reads, pendingReads, 'video failure does not duplicate a pending image read');
    assert.equal(
      state.get('viewportTransports')[0]?.method,
      'waiting',
      'failed video is no longer reported as visible',
    );
    pendingFrame = null;
    present(releaseFrame)();
    await new Promise((resolve) => setImmediate(resolve));
    assert.equal(state.get('viewportTransports')[0]?.method, 'framed-images');
    let releaseAcknowledgement: (() => void) | undefined;
    pendingAcknowledgement = new Promise((resolve) => {
      releaseAcknowledgement = resolve;
    });
    state.setPresentationChoice(0, 'webrtc');
    assert.equal(peers, 3, 'reselecting the same method retries the focused pane');
    await new Promise((resolve) => setImmediate(resolve));
    present(peer).ontrack({ track: {} });
    present(sample)(0, { presentedFrames: 1 });
    const readsBeforeAcknowledgement = reads;
    present(peer).connectionState = 'failed';
    present(peer).onconnectionstatechange();
    assert.equal(reads, readsBeforeAcknowledgement, 'failure during acknowledgement keeps a single polling chain');
    assert.equal(
      state.get('viewportTransports')[0]?.method,
      'framed-images',
      'fallback reports the retained image immediately',
    );
    pendingAcknowledgement = null;
    present(releaseAcknowledgement)();
    await new Promise((resolve) => setImmediate(resolve));
    assert.equal(reads, readsBeforeAcknowledgement);
    state.setPresentationChoice(42, 'webrtc');
    assert.equal(peers, 3, 'another pane choice does not restart this pane');
    state.setPresentationChoice(0, 'images');
    const previousReads = reads;
    rejectPeer = true;
    state.setPresentationChoice(0, 'webrtc');
    for (let i = 0; i < 5; i++) await new Promise((resolve) => setImmediate(resolve));
    assert.ok(reads > previousReads, 'images keep polling after a synchronous video startup error');
    assert.match(state.get('error')?.message ?? '', /WebRTC unavailable/);
    rejectPeer = false;
    state.setPresentationChoice(0, 'webrtc');
    assert.equal(peers, 4, 'the same choice retries after a startup failure');
    const choice = state.get('presentationChoices')[0];
    pane.dispose();
    assert.equal(state.get('presentationChoices')[0], choice, 'presenter replacement keeps the pane preference');
  });

test('a managed image with several outputs offers them and asks the host to switch', async (t) => {
  const previousDocument = globalThis.document;
  const created: Array<Record<string, unknown>> = [];
  globalThis.document = {
    createElement: (tag: string) => {
      const listeners = new Map<string, () => void>();
      const children: unknown[] = [];
      const element: Record<string, unknown> = {
        tag,
        dataset: {},
        children,
        classList: { add() {}, remove() {}, toggle() {} },
        append: (...items: unknown[]) => children.push(...items),
        addEventListener: (name: string, listener: () => void) => listeners.set(name, listener),
        removeEventListener() {},
        getContext: () => ({ drawImage() {} }),
        fire: (name: string) => listeners.get(name)?.(),
      };
      created.push(element);
      return element;
    },
  } as unknown as Document;
  const posts: Array<{ path: string; body: unknown }> = [];
  t.mock.method(globalThis, 'fetch', async (url: string, init?: RequestInit) => {
    const parsed = new URL(url);
    if (parsed.pathname === '/connect') return Response.json(connection({ session_id: 'client' }));
    posts.push({ path: parsed.pathname, body: init?.body ? JSON.parse(String(init.body)) : null });
    return Response.json({ outputs: [] });
  });
  t.after(() => {
    api.configure(null);
    globalThis.document = previousDocument;
  });
  api.configure('http://viewer.test');
  await api.connect();
  const output = (name: string, active: boolean, selectable = true) => ({
    path: `/Render/Front/${name}`,
    name,
    source_name: name,
    active,
    selectable,
    preview: null,
    reason: selectable ? null : 'no color preview',
  });
  const single = createManagedImage(
    { type: 'managed-image', id: 'one', navigation: false, outputs: [output('LdrColor', true)] },
    { focusIndex: 0 },
  );
  single.dispose();
  assert.equal(
    created.some((element) => element.tag === 'select'),
    false,
    'a single output needs no menu',
  );
  const pane = createManagedImage(
    {
      type: 'managed-image',
      id: 'pane',
      navigation: false,
      outputs: [output('LdrColor', true), output('DistanceToImagePlaneSD', false), output('Id', false, false)],
    },
    { focusIndex: 0 },
  );
  t.after(() => pane.dispose());
  const picker = present(created.find((element) => element.tag === 'select'));
  const options = picker.children as Array<Record<string, unknown>>;
  assert.deepEqual(
    options.map((option) => [option.value, option.selected, option.disabled]),
    [
      ['/Render/Front/LdrColor', true, false],
      ['/Render/Front/DistanceToImagePlaneSD', false, false],
      ['/Render/Front/Id', false, true],
    ],
  );
  picker.value = '/Render/Front/DistanceToImagePlaneSD';
  (picker.fire as (name: string) => void)('change');
  await new Promise((resolve) => setImmediate(resolve));
  assert.deepEqual(posts, [
    { path: '/managed-output', body: { id: 'pane', render_var: '/Render/Front/DistanceToImagePlaneSD' } },
  ]);
  assert.equal(picker.disabled, false);
});

test('a refused output switch shows the output the host still has', async (t) => {
  const previousDocument = globalThis.document;
  const created: Array<Record<string, unknown>> = [];
  globalThis.document = {
    createElement: (tag: string) => {
      const listeners = new Map<string, () => void>();
      const children: unknown[] = [];
      const element: Record<string, unknown> = {
        tag,
        dataset: {},
        children,
        classList: { add() {}, remove() {}, toggle() {} },
        append: (...items: unknown[]) => children.push(...items),
        addEventListener: (name: string, listener: () => void) => listeners.set(name, listener),
        removeEventListener() {},
        getContext: () => ({ drawImage() {} }),
        fire: (name: string) => listeners.get(name)?.(),
      };
      created.push(element);
      return element;
    },
  } as unknown as Document;
  const posts: Array<{ path: string; body: unknown }> = [];
  t.mock.method(globalThis, 'fetch', async (url: string, init?: RequestInit) => {
    const parsed = new URL(url);
    if (parsed.pathname === '/connect') return Response.json(connection({ session_id: 'client' }));
    posts.push({ path: parsed.pathname, body: init?.body ? JSON.parse(String(init.body)) : null });
    return Response.json({ error: { code: 'bad_output', message: 'refused' } }, { status: 400 });
  });
  t.after(() => {
    api.configure(null);
    globalThis.document = previousDocument;
  });
  api.configure('http://viewer.test');
  await api.connect();
  const output = (name: string, active: boolean, selectable = true) => ({
    path: `/Render/Front/${name}`,
    name,
    source_name: name,
    active,
    selectable,
    preview: null,
    reason: selectable ? null : 'no color preview',
  });
  const pane = createManagedImage(
    {
      type: 'managed-image',
      id: 'pane',
      navigation: false,
      outputs: [output('LdrColor', true), output('DistanceToImagePlaneSD', false), output('Id', false, false)],
    },
    { focusIndex: 0 },
  );
  t.after(() => pane.dispose());
  const picker = present(created.find((element) => element.tag === 'select'));
  picker.value = '/Render/Front/DistanceToImagePlaneSD';
  (picker.fire as (name: string) => void)('change');
  await new Promise((resolve) => setTimeout(resolve, 10));
  assert.equal(posts.length, 1);
  assert.equal(picker.value, '/Render/Front/LdrColor');
  assert.equal(picker.disabled, false);
});
