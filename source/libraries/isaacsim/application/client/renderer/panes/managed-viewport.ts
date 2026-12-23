// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capabilities, ViewportSource } from '../contracts.js';
import type { ViewportPresenter } from '../presenter-types.js';
import type { FlightModifiers } from './viewport-camera.js';
import { errorMessage } from '../errors.js';
import { required } from '../dom.js';

import { randomId } from '../id.js';
import * as api from '../api.js';
import * as state from '../state.js';
import { createViewportPresenter } from '../viewport-presenters.js';
import { createResize } from './viewport-resize.js';

//: How long a first frame may take before the placeholder says why it can take much longer.
export const SLOW_START_MS = 30_000;

/**
 * Placeholder text while a source has not produced its first frame.
 *
 * The elapsed time shows the wait is still progressing; a cold first launch compiles renderer shaders and has
 * been measured at over two minutes, which a static "Starting…" made indistinguishable from a hang.
 */
export function startingText(label: string, loading: boolean, elapsedMs: number, hostPhase: string | null = null) {
  const seconds = Math.floor(Math.max(0, elapsedMs) / 1000);
  const phase = loading ? 'Loading scene…' : hostPhase || `Starting ${label}…`;
  const text = seconds > 0 ? `${phase} ${seconds} s` : phase;
  return elapsedMs >= SLOW_START_MS
    ? `${text}. The first launch compiles renderer shaders and can take several minutes.`
    : text;
}

/** A docked pane whose content and lifetime come from a registered source. */
export function create(index: number, source: ViewportSource) {
  const id = randomId();
  const element = document.createElement('section');
  element.className = 'viewport-pane managed-viewport';
  element.tabIndex = 0;
  element.addEventListener('pointerdown', () => state.set('focusedView', index), true);
  const placeholder = document.createElement('div');
  placeholder.className = 'placeholder';
  placeholder.textContent = `Starting ${source.label}…`;
  element.append(placeholder);
  let disposed = false;
  let visible = true;
  let presenter: ViewportPresenter | null = null;
  let boundCapabilities: Capabilities | null = null;
  let presentation: string | null = null;
  let needsBind = true;
  let timer: ReturnType<typeof setTimeout> | undefined;
  let opened = false;
  let width = 1280;
  let height = 720;
  let sending = false;
  let dirty = true;

  function report(phase: string) {
    state.set('managedViewportStatus', {
      ...state.get('managedViewportStatus'),
      [index]: { label: source.label, phase },
    });
  }
  report('starting');

  let failed = false;
  //: Whether the current binding has shown a frame or an explanation; binding only starts its reads.
  let contentShown = false;
  //: When this pane began waiting for content from its presenter.
  let waitingSince = performance.now();

  /** Keep waiting until a presenter reports content; presenters without that callback are ready on binding. */
  function showing() {
    return Boolean(presenter && (contentShown || !presenter.reportsContent));
  }

  function showError(error: unknown) {
    failed = true;
    placeholder.textContent = `${source.label}: ${errorMessage(error)}`;
    placeholder.hidden = false;
    report('failed');
  }

  /** Leave the error state once no refused demand is pending, and start a new wait. */
  function recover() {
    // A demand the host refused is retried on each refresh; keep its error until one is accepted.
    if (!failed || dirty) return;
    failed = false;
    waitingSince = performance.now();
  }

  /** Count up while the presenter has not shown content; an error stays until the source recovers. */
  function showStarting(loading: boolean) {
    if (showing()) return;
    recover();
    if (failed) return;
    // While the host starts, its own phase detail says more than "Starting…".
    const host = state.get('host');
    const phase = host.status === 'starting' ? host.detail : null;
    placeholder.textContent = startingText(source.label, loading, performance.now() - waitingSince, phase);
  }

  /** A released presenter must show new content before it can hide the wait again. */
  function waitForContent() {
    if (contentShown) waitingSince = performance.now();
    contentShown = false;
    if (!failed && !showing()) {
      showStarting(Boolean(state.get('scene')?.loading));
      placeholder.hidden = false;
    }
  }

  // Network requests can take longer than the hint threshold; keep the UI clock independent.
  const waitingTimer = setInterval(() => {
    if (!disposed && !failed) showStarting(Boolean(state.get('scene')?.loading));
  }, 1000);

  async function sendDemand() {
    dirty = true;
    if (!opened || disposed || sending) return;
    sending = true;
    try {
      while (dirty && !disposed) {
        dirty = false;
        await api.changeManagedViewport('update', { id, visible, width, height });
      }
    } catch (error) {
      dirty = true;
      if (!disposed) showError(error);
    } finally {
      sending = false;
    }
  }

  async function refresh() {
    try {
      if (state.get('scene')?.loading) {
        showStarting(true);
        // A cold renderer can load for longer than a managed pane's lease. Renewal is best effort: a failed
        // renewal, including one that throws before its request because the session is gone, is retried on
        // the next refresh, and the pane reports the source's state once loading ends.
        if (opened) {
          try {
            await api.managedViewports();
          } catch {
            // Best effort; see above.
          }
        }
        return;
      }
      if (!opened) {
        await api.changeManagedViewport('open', { id, source: source.id });
        opened = true;
        needsBind = true;
        if (disposed) {
          await api.changeManagedViewport('close', { id });
          return;
        }
        await sendDemand();
      }
      if (dirty) await sendDemand();
      const result = await api.managedViewports();
      if (disposed || state.get('scene')?.loading) return;
      const view = result.viewports.find((entry) => entry.id === id);
      if (!view) {
        opened = false;
        return;
      }
      report(view.phase);
      if (view.phase === 'failed') throw new Error(view.error || 'Source failed');
      if (view.phase !== 'ready') {
        showStarting(false);
        return;
      }
      const key = JSON.stringify(view.presentation);
      if (key !== presentation) {
        const next = await createViewportPresenter(view.presentation, {
          focusIndex: index,
          onShown: () => {
            if (disposed || presenter !== next) return;
            contentShown = true;
            if (!failed) placeholder.hidden = true;
          },
        });
        if (disposed) {
          next.dispose();
          return;
        }
        if (showing()) waitingSince = performance.now();
        presenter?.dispose();
        presenter = next;
        contentShown = false;
        element.replaceChildren(presenter.element, placeholder);
        presentation = key;
        needsBind = true;
      }
      if (needsBind) {
        // Renderer capabilities change when a managed subscription activates its output.
        const capabilities = await api.capabilities();
        if (disposed) return;
        const offersStream = (caps: Capabilities | null) =>
          caps?.view_streams.some((entry) => entry.index === view.presentation.view);
        const streamAvailable = view.presentation.type === 'renderer' && offersStream(capabilities);
        // A no-stream explanation belongs to the previous binding. Wait for the newly offered stream's first frame.
        if (streamAvailable && !offersStream(boundCapabilities)) waitForContent();
        boundCapabilities = visible ? capabilities : null;
        await required(presenter, 'ready viewport presenter').bind(boundCapabilities);
        needsBind = view.presentation.type === 'renderer' && !streamAvailable;
      }
      recover();
      if (!showing()) showStarting(false);
      placeholder.hidden = showing();
    } catch (error) {
      if (!disposed) showError(error);
    } finally {
      if (!disposed) timer = setTimeout(refresh, 500);
    }
  }

  const resize = createResize({
    element,
    submit: async (size) => {
      width = size.width;
      height = size.height;
      await sendDemand();
    },
  });
  void refresh();

  return {
    index,
    element,
    title: source.label,
    bind: async (capabilities: Capabilities | null) => {
      needsBind = true;
      // A new world can reuse the same stream id; release the previous transport first.
      waitForContent();
      boundCapabilities = null;
      await presenter?.bind(null);
      if (capabilities && visible && !disposed) {
        boundCapabilities = capabilities;
        await presenter?.bind(capabilities);
      }
    },
    setVisible: (value: boolean) => {
      if (value && !visible) waitingSince = performance.now();
      visible = value;
      needsBind = true;
      void sendDemand();
      if (!value) {
        waitForContent();
        boundCapabilities = null;
        presenter?.releaseKeys?.();
        void presenter?.bind(null)?.catch(showError);
      }
    },
    setFocused: (value: boolean) => element.classList.toggle('focused', value),
    setWaiting: (text: string) => {
      placeholder.textContent = text;
      presenter?.setWaiting?.(text);
    },
    keyDown: (key: string, modifiers: FlightModifiers) => presenter?.keyDown?.(key, modifiers) ?? false,
    keyUp: (key: string, modifiers: FlightModifiers) => presenter?.keyUp?.(key, modifiers) ?? false,
    releaseKeys: () => presenter?.releaseKeys?.(),
    endFlightMode: () => presenter?.endFlightMode?.(),
    frameSelection: () => presenter?.frameSelection?.(),
    dispose: () => {
      disposed = true;
      clearTimeout(timer);
      clearInterval(waitingTimer);
      resize.dispose();
      presenter?.dispose();
      state.setPresentationChoice(index, null);
      const statuses = { ...state.get('managedViewportStatus') };
      delete statuses[index];
      state.set('managedViewportStatus', statuses);
      if (opened) void api.changeManagedViewport('close', { id }).catch((error) => state.fail('viewport', error));
    },
  };
}
