// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { ApplicationState, DisplayTransport, RendererState, SimulationState } from '../contracts.js';
import { openContextMenu } from '../context-menu.js';
import { element } from '../dom.js';
//
// The status bar: viewport transport and its presentation choice, host supervision state, pointer capture and errors.

import * as state from './../state.js';
import { rendererLabel, rendererViewState } from './../render-modes.js';

/** Describe what is carrying the focused viewport's pixels right now. */
export function describeViewportTransport(
  transport: DisplayTransport | null | undefined,
  index = 0,
  renderer: RendererState | null | undefined = null,
) {
  const prefix = `viewport ${index + 1}: `;
  const renderState = renderer ? rendererViewState({ renderer }) : null;
  let mode = '';
  if (renderState) {
    const label = renderState.requested
      ? rendererLabel(renderState.requested, renderer, renderState.requested_renderer)
      : rendererLabel(renderState.current, renderer, renderState.renderer);
    const progress = renderState.pending ? (renderState.phase === 'loading' ? 'loading ' : 'preparing ') : '';
    mode = `${progress}${label} · `;
  }
  if (!transport) return { text: `${prefix}${mode}—`, level: 'warn' };
  if (['framed-images', 'webrtc', 'shared_gpu'].includes(transport.method)) {
    const encoding =
      transport.method === 'shared_gpu'
        ? 'GPU texture'
        : transport.encoding
          ? transport.encoding.toUpperCase()
          : 'image stream';
    return {
      text: `${prefix}${mode}${encoding}`,
      level: renderState?.pending ? 'warn' : 'ok',
    };
  }
  return { text: `${prefix}${mode}waiting for stream…`, level: 'warn' };
}

/**
 * Describe the host chip: its supervision status, unless something it reports stops the viewer from working.
 *
 * A ready host only means the process answers. Without this a refused session, a failed simulation or a
 * failed viewport read as "host: ready" while the viewport stayed blank.
 *
 * A view's `renderer.error` is deliberately not a failure here: the host sets it when a renderer switch
 * fails, and the viewport keeps rendering its previous mode. The error chip reports it instead.
 */
export function describeHostStatus(
  host: ApplicationState['host'],
  {
    refusal = null,
    sim = null,
    managed = {},
    viewportErrors = {},
  }: {
    refusal?: string | null;
    sim?: Pick<SimulationState, 'failure' | 'scene'> | null;
    managed?: ApplicationState['managedViewportStatus'];
    viewportErrors?: ApplicationState['viewportErrors'];
  } = {},
) {
  if (host.status !== 'ready') {
    return { text: `host: ${host.status}${host.detail ? ` (${host.detail})` : ''}`, status: host.status, reason: '' };
  }
  const failedViewport = Object.values(managed).find((entry) => entry.phase === 'failed');
  const transportFailure = Object.entries(viewportErrors)[0];
  const problem = refusal
    ? { text: 'refused this page', reason: refusal }
    : sim?.failure
      ? { text: 'simulation failed', reason: `${sim.failure}. Press Stop to reset the simulation.` }
      : sim?.scene.error
        ? { text: 'scene failed to open', reason: sim.scene.error }
        : transportFailure
          ? { text: `viewport ${Number(transportFailure[0]) + 1} failed`, reason: transportFailure[1] }
          : failedViewport
            ? { text: `${failedViewport.label} failed`, reason: 'See the viewport for the error.' }
            : null;
  if (!problem) return { text: 'host: ready', status: 'ready', reason: '' };
  return { text: `host: ${problem.text}`, status: 'failed', reason: problem.reason };
}

/** Host response time, including transport and processing, measured on the client clock. */
export function describeHostLatency(sample: ApplicationState['hostLatency'], now = performance.now()) {
  const waiting = sample?.pendingSince == null ? 0 : now - sample.pendingSince;
  if (waiting >= 1000) return `Host RTT: waiting ${(waiting / 1000).toFixed(1)} s`;
  return sample?.roundTripMs != null ? `Host RTT: ${Math.round(sample.roundTripMs)} ms` : 'Host RTT: —';
}

export function mount(root = document) {
  state.subscribe(
    'sim',
    (sim) => {
      element(root, 'run-state').textContent = sim?.resetting ? 'rewinding…' : (sim?.run_state ?? '—');
      element(root, 'sim-time').textContent = sim !== null ? `${(sim.sim_time_ns / 1e9).toFixed(3)} s` : '';
      element(root, 'step-count').textContent = sim !== null ? `${sim.step_count} steps` : '';
    },
    (sim) => sim && [sim.run_state, sim.resetting, sim.sim_time_ns, sim.step_count],
  );
  const errorChip = element(root, 'error-chip');
  const transportChip = element(root, 'transport-chip');
  const captureChip = element(root, 'capture-chip');
  const hostStatus = element(root, 'host-status');
  const latencyChip = element(root, 'latency-chip');
  const renderLatency = () => {
    latencyChip.textContent = describeHostLatency(state.get('hostLatency'));
  };
  state.subscribe('hostLatency', renderLatency);
  // A stalled request cannot publish a new sample; keep its elapsed wait visible.
  setInterval(renderLatency, 1000);
  let focusedView = 0;
  let viewportTransports: ApplicationState['viewportTransports'] = {};
  let viewportRenderers: Record<number, RendererState> = {};
  let managedStatus: ApplicationState['managedViewportStatus'] = {};

  function renderTransport() {
    const transport = viewportTransports[focusedView];
    // Only a viewport with a WebRTC offer has a presentation menu.
    if (transport?.webrtcOffered) {
      transportChip.setAttribute('aria-haspopup', 'menu');
      transportChip.setAttribute('aria-disabled', 'false');
    } else {
      transportChip.removeAttribute('aria-haspopup');
      transportChip.setAttribute('aria-disabled', 'true');
    }
    const managed = managedStatus[focusedView];
    if (managed && (managed.phase !== 'ready' || !transport)) {
      transportChip.textContent = `${managed.label}: ${managed.phase}`;
      transportChip.className = managed.phase === 'ready' ? 'freshness-ok' : 'freshness-warn';
      return;
    }
    const { text, level } = describeViewportTransport(
      viewportTransports[focusedView],
      focusedView,
      viewportRenderers[focusedView],
    );
    transportChip.textContent = text;
    transportChip.className = `freshness-${level}`;
  }

  transportChip.addEventListener('click', () => {
    const view = focusedView;
    const transport = viewportTransports[view];
    if (!transport?.webrtcOffered) return;
    const choices = [
      ['auto', 'Auto'],
      ['webrtc', 'WebRTC'],
      ['images', transport.imageCodec?.toUpperCase() ?? 'Images'],
    ] as const;
    const current = state.get('presentationChoices')[view]?.method ?? 'auto';
    const box = transportChip.getBoundingClientRect();
    // The status bar is the bottom row, so the menu flips to open above the chip.
    const menu = openContextMenu({
      x: box.left,
      y: box.top,
      items: choices.map(([choice, label]) => ({
        label,
        run: () => state.setPresentationChoice(view, choice),
      })),
    });
    menu.setAttribute('aria-label', 'Viewport presentation preference');
    menu.querySelectorAll('button').forEach((item, i) => {
      item.setAttribute('role', 'menuitemradio');
      item.setAttribute('aria-checked', String(choices[i]![0] === current));
    });
  });

  state.subscribe('managedViewportStatus', (value) => {
    managedStatus = value;
    renderTransport();
  });

  state.subscribe('focusedView', (index) => {
    focusedView = index;
    renderTransport();
  });
  state.subscribe('viewportTransports', (transports) => {
    viewportTransports = transports;
    renderTransport();
  });

  state.subscribe(
    'sim',
    (sim) => {
      if (!sim) {
        viewportRenderers = {};
        renderTransport();
        return;
      }
      viewportRenderers = Object.fromEntries(sim.views.flatMap((view) => (view ? [[view.index, view.renderer]] : [])));
      renderTransport();
    },
    (sim) => sim?.views.map((view) => view?.renderer),
  );

  const renderHostStatus = () => {
    const { text, status, reason } = describeHostStatus(state.get('host'), {
      refusal: state.get('connectRefusal'),
      sim: state.get('sim'),
      managed: state.get('managedViewportStatus'),
      viewportErrors: state.get('viewportErrors'),
    });
    hostStatus.textContent = text;
    hostStatus.className = `status status-${status}`;
    if (reason) hostStatus.title = reason;
    else hostStatus.removeAttribute('title');
  };
  state.subscribe('host', renderHostStatus);
  state.subscribe('connectRefusal', renderHostStatus);
  state.subscribe('sim', renderHostStatus, (sim) => sim && [sim.failure, sim.scene.error]);
  state.subscribe('managedViewportStatus', renderHostStatus);
  state.subscribe('viewportErrors', renderHostStatus);

  state.subscribe('error', (error) => {
    errorChip.textContent = error ? error.message : '';
    // The chip is ellipsized to one line, because the status bar is a grid row and a
    // wrapped message resizes the viewport above it. Nothing is lost: the full text is
    // the element's title, and it is removed with the error so a stale tooltip cannot
    // outlive what it described.
    if (error) errorChip.title = error.message;
    else errorChip.removeAttribute('title');
  });

  // Mouse-capture state. While a gesture runs the viewport has the pointer captured and
  // is consuming input the rest of the UI would otherwise see; a user who cannot tell
  // has no way to explain why their clicks stopped landing elsewhere.
  state.subscribe('navigating', (gesture) => {
    captureChip.textContent = gesture ? `pointer captured · ${gesture}` : '';
    captureChip.className = gesture ? 'freshness-warn' : '';
  });
}
