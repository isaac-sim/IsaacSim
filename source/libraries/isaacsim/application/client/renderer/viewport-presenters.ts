// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { PresentationDescriptor } from './api-contracts.js';
import type { PresenterContext, ViewportPresenter } from './presenter-types.js';
import * as decode from './api-protocol.js';
import * as p from './protocol.js';
import { required } from './dom.js';
type Factory = (
  descriptor: PresentationDescriptor,
  context: PresenterContext,
) => ViewportPresenter | Promise<ViewportPresenter>;

import * as api from './api.js';

const presenters = new Map<string, Factory>();

/** Register a trusted application presenter; sources never supply executable client code. */
export function registerViewportPresenter(type: string, factory: Factory) {
  if (!type || typeof factory !== 'function') throw new TypeError('A presenter needs a type and factory');
  if (presenters.has(type)) throw new Error(`Presenter ${type} is already registered`);
  presenters.set(type, factory);
}

/** Resolve local media URLs without giving an embedded viewer the host's authoring token. */
export function presentationUrl(value: string, base: string | null) {
  const url = new URL(value, required(base, 'configured host URL'));
  if (url.protocol !== 'http:' || url.hostname !== '127.0.0.1' || url.username || url.password) {
    throw new Error('Viewport media must use a local http://127.0.0.1 URL');
  }
  return url.href;
}

export async function createViewportPresenter(
  descriptor: PresentationDescriptor,
  context: PresenterContext = {},
): Promise<ViewportPresenter> {
  const factory = presenters.get(descriptor?.type);
  if (!factory) throw new Error(`Unsupported viewport presentation: ${descriptor?.type}`);
  return factory(descriptor, context);
}

registerViewportPresenter('renderer', async (descriptor, context) => {
  const view = p.integer(descriptor.view, 'renderer presentation.view');
  const { create } = await import('./panes/viewport.js');
  return create(view, context);
});

registerViewportPresenter('image', (descriptor) => {
  const element = document.createElement('img');
  element.className = 'viewport-image';
  element.alt = 'Viewport output';
  const url = presentationUrl(p.text(descriptor.url, 'presentation.url'), api.base());
  return {
    element,
    bind: async (capabilities) => {
      if (capabilities) element.src = url;
      else element.removeAttribute('src');
    },
    dispose: () => element.removeAttribute('src'),
  };
});

registerViewportPresenter('embedded', (descriptor) => {
  const element = document.createElement('iframe');
  element.className = 'viewport-embedded';
  element.title = 'Interactive visualizer';
  // Cross-origin local viewers keep their WebSocket origin, but receive no Node access,
  // top navigation, popups or application tokens. Never allow a same-origin shell frame.
  const url = presentationUrl(p.text(descriptor.url, 'presentation.url'), api.base());
  if (new URL(url).origin === globalThis.location?.origin) {
    throw new Error('Embedded viewers must run on a separate origin from the application shell');
  }
  element.setAttribute('sandbox', 'allow-scripts allow-same-origin');
  element.referrerPolicy = 'no-referrer';
  let mounted = false;
  return {
    element,
    bind: async (capabilities) => {
      if (capabilities && !mounted) {
        element.src = url;
        mounted = true;
      }
      // Keep a hidden viewer's camera/session intact; the producer decides how to idle.
    },
    dispose: () => {
      element.src = 'about:blank';
    },
  };
});

registerViewportPresenter('managed-image', async (descriptor, context) => {
  const { createManagedImage } = await import('./panes/managed-image.js');
  return createManagedImage(
    p.object({
      type: p.oneOf('managed-image'),
      id: p.text,
      navigation: p.boolean,
      picking: p.optional(p.boolean),
      gpu_view: p.optional(p.integer),
      video_view: p.optional(p.integer),
      outputs: p.optional(p.array(decode.managedOutput)),
    })(descriptor, 'presentation'),
    context,
  );
});
