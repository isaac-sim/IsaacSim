// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
interface Size {
  width: number;
  height: number;
}

import * as state from '../state.js';

/** Coalesce pane dimensions into manager demand, remembering requested rather than clamped sizes. */
export function createResize({ element, submit }: { element: HTMLElement; submit(size: Size): Promise<unknown> }) {
  let timer: ReturnType<typeof setTimeout> | undefined;
  let pending: Size | null = null;
  let sent: Size | null = null;
  let sending = false;
  let disposed = false;
  const equal = (a: Size | null, b: Size | null) =>
    a && b && Math.abs(a.width - b.width) < 8 && Math.abs(a.height - b.height) < 8;

  async function flush() {
    if (disposed || sending || !pending || equal(pending, sent)) return;
    sending = true;
    const wanted = pending;
    let delay = 180;
    try {
      await submit(wanted);
      sent = wanted;
      state.clearError('viewport');
    } catch (error) {
      state.fail('viewport', error);
      delay = 1000;
    } finally {
      sending = false;
      if (!disposed && !equal(pending, sent)) timer = setTimeout(flush, delay);
    }
  }

  function request(width: number, height: number) {
    if (disposed || width < 1 || height < 1) return;
    pending = { width: Math.min(8192, width), height: Math.min(8192, height) };
    clearTimeout(timer);
    if (!equal(pending, sent)) timer = setTimeout(flush, 180);
  }

  const observer = new ResizeObserver((entries) => {
    for (const { contentRect } of entries) request(Math.round(contentRect.width), Math.round(contentRect.height));
  });
  observer.observe(element);
  return {
    request,
    dispose() {
      disposed = true;
      observer.disconnect();
      clearTimeout(timer);
    },
  };
}
