// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// A renderer presenter owns its image stream and camera controls. The enclosing managed
// pane owns its source subscription, visibility, and requested resolution.

import type { Capabilities, SimulationState, RendererState } from '../contracts.js';
import type { Cameras, RenderVars, ViewState } from '../api-contracts.js';
import type { PresenterContext } from '../presenter-types.js';
import type { FrameSurface } from './viewport-stream.js';
import type { FlightModifiers } from './viewport-camera.js';
import { errorMessage } from '../errors.js';
import { required } from '../dom.js';

import * as api from './../api.js';
import * as state from './../state.js';
import { icon } from './../icons.js';
import { STANDARD_VIEWS, cameraLabel, createCameraSwitch, sceneCameras, selectedOption } from './viewport-cameras.js';
import { createStream, chooseTransport } from './viewport-stream.js';
import { createCamera } from './viewport-camera.js';
import { rendererLabel, rendererModeKey, rendererViewState } from './../render-modes.js';
import { groupedOutputs, optionState } from './viewport-render-vars.js';
import { createTransformControls } from './viewport-transform.js';
import { createMarqueeOverlay } from './viewport-selection.js';

//: How often a viewport re-reads the render-var inventory. Availability changes as frames
//: land, so the labels have to track it; this rides the /state poll rather than adding a
//: timer, and is throttled so several viewports do not each ask every tick.
const RENDER_VAR_REFRESH_MS = 1500;

const FRAME_IDENTITY_TITLE = 'Simulation time of the latest frame acknowledged by the host';

function presentedFrame(sim: SimulationState | null, index: number) {
  const view = sim?.scene?.loading || sim?.resetting ? null : sim?.views.find((view) => view?.index === index);
  const frame = view?.presented_frame;
  const time = view?.presented_sim_time_ns;
  return frame == null || time == null || frame < 0 || time < 0 ? null : { frame, time };
}

/**
 * Latest host-acknowledged frame for one viewport, independent of its transport.
 *
 * Only its simulation time is shown. The frame number is the renderer's own frame id, which
 * is not a count from zero (ovrtx ids are 12 digits), so it stays in the tooltip.
 */
export function frameIdentityText(sim: SimulationState | null, index: number) {
  const presented = presentedFrame(sim, index);
  return presented ? `Sim ${(presented.time / 1e9).toFixed(3)} s` : 'Sim —';
}

/** Tooltip for the frame identity, with the renderer frame id when there is one. */
export function frameIdentityTitle(sim: SimulationState | null, index: number) {
  const presented = presentedFrame(sim, index);
  return presented ? `${FRAME_IDENTITY_TITLE} (renderer frame ${presented.frame})` : FRAME_IDENTITY_TITLE;
}

/**
 * Create a viewport bound to interactive View `index`.
 *
 * @returns an object with `element` (attach it to the DOM), `bind(capabilities)`,
 *   `setFocused(bool)`, `keyDown(key, mods)`, `keyUp(key, mods)`,
 *   `releaseKeys()` and `dispose()`.
 */
export function create(index: number, { focusIndex = index, onShown }: PresenterContext = {}) {
  const element = document.createElement('section');
  element.className = 'viewport-pane';
  element.dataset.view = String(index);
  element.tabIndex = 0; // focusable, so keyboard routing has something to target

  //: What to show while there is nothing to show. Replaced as the host reports phases,
  //: and only used before a stream is bound.
  let waiting = 'Waiting for the host…';

  const placeholder = document.createElement('div');
  placeholder.className = 'placeholder';
  const reason = document.createElement('p');
  placeholder.appendChild(reason);

  const imageCanvas: FrameSurface<HTMLCanvasElement> = document.createElement('canvas');
  imageCanvas.className = 'viewport-image';
  imageCanvas.hidden = true;

  const video: FrameSurface<HTMLVideoElement> = document.createElement('video');
  video.className = 'viewport-image';
  video.autoplay = true;
  video.muted = true;
  video.playsInline = true;
  video.hidden = true;

  const canvas: FrameSurface<HTMLCanvasElement> = document.createElement('canvas');
  canvas.className = 'viewport-image';
  canvas.dataset.gpuViewport = String(index);
  canvas.hidden = true;

  const overlay = document.createElement('div');
  overlay.className = 'viewport-overlay';
  overlay.hidden = true;
  const rendererSelect = document.createElement('select');
  rendererSelect.className = 'renderer-select';
  // The host publishes each viewport's modes; the menu stays hidden until it offers some.
  rendererSelect.hidden = true;
  rendererSelect.title = 'Renderer for this viewport';
  // Discovery is read-only. Explicit selection opens the exact authored output View.
  const picker = document.createElement('select');
  picker.className = 'render-var-picker';
  picker.title = 'Render result shown in this viewport';
  const loadingAov = document.createElement('option');
  loadingAov.textContent = 'AOV: loading…';
  loadingAov.disabled = true;
  loadingAov.selected = true;
  picker.append(loadingAov);
  // Frames actually reaching this pane, so a slow viewport can be told apart from a slow
  // simulation without reading the host's counters.
  const fpsLabel = document.createElement('span');
  fpsLabel.className = 'fps-readout';
  fpsLabel.title = 'frames per second reaching this viewport';
  const frameIdentity = document.createElement('span');
  frameIdentity.className = 'frame-identity';
  frameIdentity.title = frameIdentityTitle(null, index);
  frameIdentity.textContent = frameIdentityText(null, index);

  // What this viewport looks through: built-in views, then the scene's own cameras.
  // See panes/viewport-cameras.ts for why the runtime's cameras are not offered.
  const cameraSelect = document.createElement('select');
  cameraSelect.className = 'camera-select';
  cameraSelect.setAttribute('aria-label', 'Camera for this viewport');
  const cameraControl = document.createElement('label');
  cameraControl.className = 'camera-control';
  cameraControl.append(icon('camera'), cameraSelect);

  const lockButton = document.createElement('button');
  lockButton.className = 'nav-lock';
  lockButton.hidden = true;
  lockButton.replaceChildren(icon('lock-open'));

  // Keep camera and output controls available even when there are no pixels, so users
  // can recover by choosing another output. Closing lives on the pane's dock tab.
  overlay.append(fpsLabel, frameIdentity, rendererSelect, cameraControl, picker, lockButton);

  element.append(placeholder, imageCanvas, video, canvas, overlay);

  let disposed = false;
  let boundCapabilities: Capabilities | null = null;

  const stream = createStream({
    index,
    focusIndex,
    imageCanvas,
    videoSurface: video,
    gpuSurface: canvas,
    placeholder,
    overlay,
    fpsLabel,
    onFrame: onShown ?? null,
    onStreamLost: (error) =>
      explain(
        `View ${index + 1} stopped delivering frames: ${errorMessage(error)}. ` +
          'Reconnecting automatically; you can also choose another camera or output.',
      ),
  });
  const transformControls = createTransformControls(
    element,
    focusIndex,
    () => [canvas, video, imageCanvas].find((surface) => !surface.hidden)?.frameMetadata,
  );
  const camera = createCamera({
    index,
    focusIndex,
    element,
    imageCanvas,
    video,
    canvas,
    lockButton,
    cameraSelect,
    marquee: createMarqueeOverlay(element),
  });

  /** The HUD belongs on screen whenever the pane is showing pixels. */
  function revealOverlay() {
    overlay.hidden = false;
    placeholder.hidden = true;
  }

  function show(text: string) {
    stream.clear();
    frameIdentity.textContent = frameIdentityText(null, index);
    frameIdentity.title = frameIdentityTitle(null, index);
    placeholder.hidden = false;
    overlay.hidden = !boundCapabilities;
    reason.textContent = text;
  }

  /** Show why this pane cannot display a picture; a managed pane stops covering it with its startup wait. */
  function explain(text: string) {
    show(text);
    onShown?.();
  }

  /**
   * Fill the picker from the host's render-var inventory.
   *
   * Authored definitions are not evidence of existing frames. Supported color outputs
   * may be opened explicitly; other formats remain visible and disabled.
   */
  let renderVarsAt = 0;
  let renderVarsInFlight = false;
  let outputContext = '';
  let outputSubmitting = false;
  let outputPending = false;
  let renderVarReport: RenderVars | null = null;
  let renderVarsError: string | null = null;

  function updateStream(sim: SimulationState | null) {
    const view = sim?.views.find((view) => view?.index === index);
    if (!sim || !boundCapabilities || !view?.active || sim.scene.loading || sim.resetting) return;
    if (sim.failure) {
      // Stop reopens the scene, which clears the failure; the client has no other recovery command.
      explain(`Rendering stopped: ${sim.failure}. Press Stop to reset the simulation.`);
      return;
    }
    if (stream.attach(chooseTransport(boundCapabilities, index, view, focusIndex))) {
      revealOverlay();
      return;
    }
    const error = rendererViewState(view).error || renderVarsError;
    if (error) {
      explain(`Unable to display this camera: ${error}. Choose another camera or output.`);
    } else if (!renderVarReport) {
      show('Checking outputs for this camera…');
    } else if (!renderVarReport.vars.length) {
      explain('This camera has no authored render outputs. Choose another camera, such as Perspective.');
    } else if (!renderVarReport.vars.some((entry) => entry.selectable)) {
      const reasons = [...new Set(renderVarReport.vars.map((entry) => entry.unsupported_reason).filter(Boolean))];
      explain(
        `No usable render outputs for this camera. ${reasons.join('; ')}. Choose another camera, such as Perspective.`,
      );
    } else {
      explain('No render output selected. Choose an AOV from the output menu.');
    }
  }
  const cameraSwitch = createCameraSwitch({
    restoreOutput: () => api.selectOutput(null, index),
    applyCamera: (request) => api.camera(request, index),
    onApplied: () => {
      renderVarsAt = 0;
      state.clearError('camera');
      return camera.refresh();
    },
    onError: (error) => state.fail('camera', error),
  });

  async function refreshRenderVars() {
    // Availability is a live property -- a result that was unavailable a moment ago is
    // current once a frame lands -- so this re-reads rather than labelling once at bind
    // time. Throttled because it rides the /state poll, and re-asking the host keeps the
    // classification in one place instead of reimplementing it here.
    const now = performance.now();
    if (renderVarsInFlight || now - renderVarsAt < RENDER_VAR_REFRESH_MS) return;
    renderVarsInFlight = true;
    renderVarsAt = now;
    const context = outputContext;
    let report;
    try {
      report = await api.renderVars(index);
    } catch (error) {
      if (!disposed && context === outputContext) {
        renderVarsError = errorMessage(error);
        updateStream(state.get('sim'));
      }
      return;
    } finally {
      renderVarsInFlight = false;
    }
    if (disposed || context !== outputContext) return;
    renderVarReport = report;
    renderVarsError = null;
    updateStream(state.get('sim'));
    // Keep the user's open menu alone; replacing options mid-interaction closes it.
    if (document.activeElement === picker) return;
    picker.replaceChildren();
    const groups = groupedOutputs(report);
    for (const [heading, entries] of [
      ['Viewport output', groups.presentation],
      ['Camera outputs', groups.stage],
    ] as const) {
      if (!entries.length) continue;
      const group = document.createElement('optgroup');
      group.label = heading;
      for (const entry of entries) {
        const option = document.createElement('option');
        const state = optionState(entry, entries);
        option.value =
          entry.source === 'presentation' ? 'viewport' : required(entry.result_id, 'stage render result ID');
        option.textContent = state.label;
        option.disabled = !state.enabled;
        option.title = state.title;
        group.append(option);
      }
      picker.append(group);
    }
    // Follow the committed output, not the pending request or stable transport ID.
    const active = report.vars.find((entry) => entry.active);
    picker.value =
      active?.source === 'stage' ? required(active.result_id, 'active stage render result ID') : 'viewport';
    const empty = !groups.presentation.length && !groups.stage.length;
    picker.dataset.empty = String(empty);
    if (empty) {
      const option = document.createElement('option');
      option.textContent = 'No camera outputs';
      picker.append(option);
    }
    picker.disabled =
      empty || outputPending || outputSubmitting || Boolean(report.pending) || cameraSwitch.value() !== null;
    // Its disabled entries communicate which AOVs exist without pretending every numeric
    // format has an RGBA preview.
    picker.hidden = false;
    picker.title = 'Outputs for this camera at their authored resolution.';
  }

  picker.addEventListener('change', async () => {
    if (outputSubmitting || outputPending) return;
    const selected = picker.value === 'viewport' ? null : picker.value;
    outputSubmitting = true;
    picker.disabled = true;
    cameraSelect.disabled = true;
    rendererSelect.disabled = true;
    camera.setEnabled(false);
    element.classList.add('renderer-switching');
    try {
      const renderer = await api.selectOutput(selected, index);
      outputPending = Boolean(renderer.pending);
      state.clearError(`output ${index + 1}`);
    } catch (error) {
      state.fail(`output ${index + 1}`, error);
    } finally {
      outputSubmitting = false;
      picker.blur();
      renderVarsAt = 0;
    }
  });

  /** Bind to a stream, or explain why there is none. */
  async function bind(capabilities: Capabilities | null) {
    boundCapabilities = capabilities;
    outputContext = '';
    renderVarReport = null;
    renderVarsError = null;
    renderVarsAt = 0;
    if (!capabilities) {
      // An unbound pane has no transport, so it no longer reports that transport's failure.
      state.setViewportError(focusIndex, null);
      // The host names its startup phase, and `waiting` carries the latest one. A static
      // "Waiting for the host…" for eleven seconds is what made this read as hung rather
      // than loading, which is the entire point of the phase markers.
      show(waiting);
      return;
    }
    const choice = chooseTransport(
      capabilities,
      index,
      state.get('sim')?.views.find((view) => view?.index === index) ?? null,
      focusIndex,
    );
    if (!choice.kind) {
      // No stream is on the way, so no frame will clear an earlier transport failure.
      state.setViewportError(focusIndex, null);
      explain(
        capabilities.renderer
          ? `The host has a renderer but no stream for view ${index + 1}.`
          : 'No renderer attached, so this host publishes no viewport stream. ' +
              'Simulation control and inspection still work.',
      );
      return;
    }
    // Show something immediately -- but only if there IS something: hiding the
    // placeholder over a surface with nothing on the way shows nothing at all.
    if (stream.attach(choice)) revealOverlay();
    refreshRenderVars();
    camera.refresh();
  }

  /** Stop the stream and release observers. The element is the caller's to remove. */
  function dispose() {
    disposed = true;
    cameraSwitch.cancel();
    unsubscribe();
    unsubscribePresentation();
    camera.dispose();
    transformControls.dispose();
    // One teardown for the picture.
    stream.detach();
  }

  //: Signature of the scene-camera set the options were last built from. NOT '' --
  //: that is exactly what an empty set produces, so a scene with no authored cameras
  //: matched on the first poll and the options were never built at all, leaving even the
  //: built-in views missing.
  let renderedCameras: string | null = null;

  function renderCameras(cameras: Cameras | null) {
    const scene = sceneCameras(cameras);
    // Rebuilt only when the set changes: a scene switch replaces it, a poll does not,
    // and replacing the options every 200 ms would fight the user's open menu.
    const signature = `${scene.join('|')}`;
    if (signature !== renderedCameras) {
      renderedCameras = signature;
      cameraSelect.replaceChildren();
      for (const name of STANDARD_VIEWS) {
        const option = document.createElement('option');
        option.value = `view:${name}`;
        option.textContent = name.charAt(0).toUpperCase() + name.slice(1);
        cameraSelect.append(option);
      }
      if (scene.length) {
        const group = document.createElement('optgroup');
        group.label = 'Scene cameras';
        for (const path of scene) {
          const option = document.createElement('option');
          option.value = `camera:${path}`;
          option.textContent = cameraLabel(path);
          option.title = path;
          group.append(option);
        }
        cameraSelect.append(group);
      }
    }
    const wanted = cameraSwitch.value() ?? selectedOption(cameras);
    if (cameraSelect.value !== wanted) cameraSelect.value = wanted;
  }

  cameraSelect.addEventListener('change', () => {
    if (cameraSelect.disabled) return;
    const view = state.get('sim')?.views.find((view) => view?.index === index) ?? null;
    void cameraSwitch.choose(cameraSelect.value, view);
    renderRenderer(view);
  });

  let rendererSubmitting = false;
  let renderedRendererError: string | null = null;
  let offeredModes: RendererState['modes'] = [];

  function renderRenderer(view: { renderer: RendererState; output: ViewState['output'] } | null | undefined) {
    if (!view?.renderer) {
      rendererSelect.disabled = true;
      cameraSelect.disabled = true;
      picker.disabled = true;
      camera.setEnabled(false);
      element.classList.remove('renderer-switching');
      return;
    }
    const availableModes = view.renderer.modes;
    offeredModes = availableModes;
    const modeKey = JSON.stringify(availableModes);
    if (rendererSelect.dataset.modes !== modeKey) {
      rendererSelect.replaceChildren();
      for (const entry of availableModes) {
        const option = document.createElement('option');
        option.value = rendererModeKey(entry.renderer, entry.mode);
        // The world must reopen to run another renderer, which resets the simulation.
        option.textContent = entry.loaded === false ? `${entry.label} (restarts simulation)` : entry.label;
        rendererSelect.append(option);
      }
      rendererSelect.dataset.modes = modeKey;
      rendererSelect.hidden = availableModes.length === 0;
    }
    const renderer = rendererViewState(view);
    const pending = renderer.pending || rendererSubmitting || outputSubmitting || cameraSwitch.value() !== null;
    outputPending = renderer.pending;
    const authored = Boolean(view.output);
    const shown = renderer.requested ?? renderer.current;
    const shownRenderer = renderer.requested ? renderer.requested_renderer : renderer.renderer;
    const shownKey = rendererModeKey(shownRenderer, shown);
    if (rendererSelect.value !== shownKey) rendererSelect.value = shownKey;
    rendererSelect.disabled = pending || authored || availableModes.length < 2;
    cameraSelect.disabled = pending;
    picker.disabled = pending || picker.dataset.empty === 'true';
    camera.setEnabled(!pending, {
      picking: !pending && view.renderer.picking !== false,
      region: !pending && view.renderer.pick_capabilities.region,
    });
    element.classList.toggle('renderer-switching', pending);
    rendererSelect.title = pending
      ? renderer.phase === 'loading'
        ? `Loading ${rendererLabel(shown, view.renderer, shownRenderer)}; the simulation restarts`
        : `Preparing ${rendererLabel(shown, view.renderer, shownRenderer)}; current pixels remain visible`
      : authored
        ? 'Renderer for this camera output'
        : `Renderer: ${rendererLabel(renderer.current, view.renderer, renderer.renderer)}`;
    if (renderer.error && renderer.error !== renderedRendererError) {
      renderedRendererError = renderer.error;
      state.report(`renderer ${index + 1}`, renderer.error);
    } else if (!renderer.error) {
      renderedRendererError = null;
    }
  }

  rendererSelect.addEventListener('change', async () => {
    if (rendererSubmitting) return;
    rendererSubmitting = true;
    rendererSelect.disabled = true;
    camera.setEnabled(false);
    element.classList.add('renderer-switching');
    try {
      const choice = offeredModes.find((entry) => rendererModeKey(entry.renderer, entry.mode) === rendererSelect.value);
      if (!choice) throw new Error(`Unknown renderer mode: ${rendererSelect.value}`);
      const renderer = await api.setRenderer(choice.mode, index, choice.renderer);
      const view = state.get('sim')?.views.find((view) => view?.index === index);
      if (!view) throw new Error(`Renderer changed but viewport ${index} is missing from state`);
      renderRenderer({ ...view, renderer });
      state.clearError(`renderer ${index + 1}`);
    } catch (error) {
      state.fail(`renderer ${index + 1}`, error);
    } finally {
      rendererSubmitting = false;
    }
  });

  // Availability is live, so the picker re-reads as the world advances. Subscribing here
  // rather than polling on a timer means an idle host costs nothing.
  const unsubscribe = state.subscribe('sim', (sim) => {
    if (disposed) return;
    frameIdentity.textContent =
      stream.presentation() === 'webrtc'
        ? 'Live video'
        : stream.presentation() === 'shared_gpu'
          ? 'Live GPU'
          : frameIdentityText(sim, index);
    frameIdentity.title = frameIdentityTitle(sim, index);
    if (!sim) {
      cameraSwitch.cancel();
      renderRenderer(null);
      return;
    }
    const view = sim.views.find((view) => view?.index === index) ?? null;
    // AOV selection can replace the stream without replacing the world or capabilities.
    // Follow the committed stream on every poll; attach leaves an unchanged subscription alone.
    if (sim.scene?.loading || !view?.active) cameraSwitch.cancel();
    else cameraSwitch.observe(view);
    const context = JSON.stringify([view?.cameras?.active, view?.output?.result_id]);
    if (context !== outputContext) {
      outputContext = context;
      renderVarsAt = 0;
      renderVarReport = null;
      renderVarsError = null;
    }
    updateStream(sim);
    // Camera output discovery must also run before that camera has produced its first frame, or when all its
    // outputs are unsupported. Neither case has a stream yet.
    if (boundCapabilities && view?.active && !sim.scene?.loading && !sim.resetting) refreshRenderVars();
    const streamId = stream.stream();
    stream.sampleFromHost(view, streamId === null ? null : (sim.streams[streamId] ?? null));
    renderCameras(view && view.cameras);
    renderRenderer(view);
  });

  const unsubscribePresentation = state.subscribe(
    'presentationChoices',
    () => {
      stream.clear();
      updateStream(state.get('sim'));
    },
    (choices) => choices[focusIndex],
  );

  function setFocused(focused: boolean) {
    element.classList.toggle('focused', focused);
  }

  return {
    index,
    element,
    reportsContent: true,
    bind,
    setFocused,
    keyDown: (key: string, modifiers: FlightModifiers) => camera.keyDown(key, modifiers),
    keyUp: (key: string, modifiers: FlightModifiers) => camera.keyUp(key, modifiers),
    releaseKeys: () => camera.releaseKeys(),
    endFlightMode: () => camera.endFlightMode(),
    frameSelection: () => camera.frameSelection(),
    /** Update the pre-bind message. Ignored once this pane is showing pixels. */
    setWaiting: (text: string) => {
      if (!text) return;
      waiting = text;
      // Only paint it if this pane is actually still waiting. Once a stream is bound the
      // placeholder is hidden and a late phase must not overwrite a live picture.
      if (!boundCapabilities && !placeholder.hidden) reason.textContent = text;
    },
    dispose,
  };
}
