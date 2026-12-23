// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { ManagedImageDescriptor } from '../api-contracts.js';
import type { Capabilities } from '../contracts.js';
import type { PresenterContext, ViewportPresenter } from '../presenter-types.js';
import { errorCode, errorMessage } from '../errors.js';
import { required } from '../dom.js';

import * as api from '../api.js';
import * as state from '../state.js';
import { createCamera } from './viewport-camera.js';
import { createGpuPresentation } from './viewport-gpu.js';
import { managedOutputState } from './viewport-render-vars.js';
import { usesVideo } from './viewport-stream.js';
import { createVideoPresentation } from './viewport-video.js';

/** GPU, video or CPU images from an externally stepped producer, using shared navigation controls. */
export function createManagedImage(
  descriptor: ManagedImageDescriptor,
  { focusIndex, onShown }: PresenterContext = {},
): ViewportPresenter {
  const index = required(focusIndex, 'managed viewport focus index');
  const element = document.createElement('section');
  element.className = 'viewport-pane';
  const canvas = document.createElement('canvas');
  canvas.className = 'viewport-image';
  const context = required(canvas.getContext('2d'), '2D canvas context');
  // Restoring a lost context, as after a GPU process failure, clears the canvas; read the shown frame again.
  canvas.addEventListener('contextrestored', () => {
    lastCapture = null;
  });
  const gpuCanvas = document.createElement('canvas');
  gpuCanvas.className = 'viewport-image';
  gpuCanvas.hidden = true;
  if (descriptor.gpu_view !== undefined) gpuCanvas.dataset.gpuViewport = String(descriptor.gpu_view);
  const video = document.createElement('video');
  video.className = 'viewport-image';
  video.muted = video.playsInline = true;
  video.hidden = true;
  const lockButton = document.createElement('button');
  lockButton.hidden = true;
  const frameError = document.createElement('div');
  frameError.className = 'placeholder managed-image-error';
  frameError.hidden = true;
  element.append(canvas);
  if (descriptor.gpu_view !== undefined) element.append(gpuCanvas);
  if (descriptor.video_view !== undefined) element.append(video);
  element.append(lockButton, frameError);
  // A product with several RenderVars, such as color, depth and normals, offers them; the host switches every pane
  // of the source, and the new descriptor replaces this presenter.
  if (descriptor.outputs && descriptor.outputs.length > 1) {
    const overlay = document.createElement('div');
    overlay.className = 'viewport-overlay';
    const picker = document.createElement('select');
    picker.className = 'render-var-picker';
    picker.title = 'Render result shown in this viewport';
    for (const entry of descriptor.outputs) {
      const option = document.createElement('option');
      const optionState = managedOutputState(entry);
      option.value = entry.path;
      option.textContent = optionState.label;
      option.disabled = !optionState.enabled;
      option.title = optionState.title;
      option.selected = entry.active;
      picker.append(option);
    }
    picker.addEventListener('change', () => {
      picker.disabled = true;
      api
        .selectManagedOutput(descriptor.id, picker.value)
        .then(() => state.clearError(`output:${descriptor.id}`))
        .catch((error) => {
          // The host still shows its active output, so show that rather than the refused choice.
          picker.value = descriptor.outputs?.find((entry) => entry.active)?.path ?? picker.value;
          state.fail(`output:${descriptor.id}`, error);
        })
        .finally(() => {
          picker.disabled = false;
        });
    });
    overlay.append(picker);
    element.append(overlay);
  }
  const camera = createCamera({
    index: descriptor.id,
    focusIndex: index,
    element,
    imageCanvas: canvas,
    canvas: gpuCanvas,
    video,
    lockButton,
    navigation: {
      camera: (operations) => api.managedCamera(descriptor.id, operations),
      cameraState: () => api.managedCameraState(descriptor.id),
      // Clicks go to the application's on_click; they never change the client selection.
      click: async (_, { x, y }) => {
        await api.managedCamera(descriptor.id, { click: [x, y] });
      },
    },
  });
  let controller: AbortController | null = null;
  let timer: ReturnType<typeof setTimeout> | undefined;
  let reading: AbortSignal | null = null;
  let disposed = false;
  let lastCapture: string | null = null;
  let acknowledged = false;
  let gpu: ReturnType<typeof createGpuPresentation> | null = null;
  let nativeDrawn = false;
  let stream: ReturnType<typeof createVideoPresentation> | null = null;
  let codec: string | null = null;
  let bound: Capabilities | null = null;

  const videoView =
    'RTCPeerConnection' in globalThis && 'requestVideoFrameCallback' in video ? descriptor.video_view : undefined;
  let imageCodec: string | null = null;
  const report = (method: string, encoding: string | null) =>
    state.setViewportTransport(index, {
      method,
      encoding,
      ...(videoView !== undefined ? { webrtcOffered: true } : {}),
      ...(imageCodec ? { imageCodec } : {}),
    });

  function clearFrameError() {
    frameError.hidden = true;
    state.setViewportError(index, null);
  }

  /** A shown frame proves the transport works again and ends the pane's wait. */
  function shown() {
    clearFrameError();
    onShown?.();
  }

  /** Report a shown frame; a reply for a released binding must not change the current one. */
  async function acknowledge(capture: string | null, signal: AbortSignal) {
    if (acknowledged) return;
    const result = await api.presentedManagedFrame(descriptor.id, capture);
    if (!signal.aborted) acknowledged = Boolean(result.ready);
  }

  async function read(signal: AbortSignal) {
    if (signal.aborted || reading === signal) return;
    reading = signal;
    try {
      // Stop polling images only after one is acknowledged, so the viewer still becomes ready.
      if (!video.hidden && acknowledged) return;
      const frame = await api.managedFrame(descriptor.id, signal, lastCapture);
      if (signal.aborted) return;
      if (!frame.unchanged && frame.capture !== lastCapture) {
        const bitmap = await globalThis.createImageBitmap(frame.blob);
        try {
          if (signal.aborted) return;
          if (canvas.width !== bitmap.width) canvas.width = bitmap.width;
          if (canvas.height !== bitmap.height) canvas.height = bitmap.height;
          context.drawImage(bitmap, 0, 0);
          lastCapture = frame.capture;
          imageCodec = frame.blob.type.slice('image/'.length);
          if (!canvas.hidden) report('framed-images', imageCodec);
          else if (!video.hidden) report('webrtc', codec);
        } finally {
          bitmap.close();
        }
        shown();
      } else {
        // The host's newest frame is already drawn, so it is a recovery too.
        clearFrameError();
      }
      try {
        await acknowledge(frame.capture, signal);
      } catch (error) {
        // The frame is on screen; as on the GPU path, its acknowledgement does not decide whether the viewport works.
        if (!signal.aborted) state.fail(`frame:${descriptor.id}`, error);
        return;
      }
      if (signal.aborted) return;
      state.clearError(`frame:${descriptor.id}`);
    } catch (error) {
      // A source that has not presented yet is still starting; the pane counts that wait.
      if (!signal.aborted && errorCode(error) !== 'no_frame') {
        state.fail(`frame:${descriptor.id}`, error);
        const message = errorMessage(error);
        state.setViewportError(index, message);
        if (frameError.hidden || frameError.textContent !== message) {
          frameError.textContent = message;
          frameError.hidden = false;
          onShown?.();
        }
      }
    } finally {
      if (reading === signal) reading = null;
      if (!signal.aborted && !nativeDrawn && (video.hidden || !acknowledged))
        timer = setTimeout(() => read(signal), 33);
    }
  }

  /** Negotiate video while images stay visible; show it from the first decoded frame until it fails. */
  function startVideo(view: number) {
    stream = createVideoPresentation({
      index: view,
      video,
      showOnTrack: false,
      onFrame: () => {
        video.hidden = false;
        canvas.hidden = true;
        report('webrtc', codec);
        shown();
      },
      onCodec: (value) => (codec = value),
      onError: (error) => {
        const displayed = !video.hidden;
        state.fail(`video:${descriptor.id}`, error);
        stream?.close();
        canvas.hidden = false;
        const hasImage = lastCapture !== null;
        report(hasImage ? 'framed-images' : 'waiting', hasImage ? imageCodec : null);
        if (displayed && controller) {
          clearTimeout(timer);
          void read(controller.signal);
        }
      },
    });
  }

  function stop() {
    gpu?.close();
    gpu = null;
    stream?.close();
    nativeDrawn = false;
    canvas.hidden = false;
    controller?.abort();
    controller = null;
    clearTimeout(timer);
    lastCapture = null;
    acknowledged = false;
    camera.setEnabled(false, { picking: false });
    camera.endFlightMode();
    state.clearError(`video:${descriptor.id}`);
  }

  const presenter: ViewportPresenter = {
    element,
    reportsContent: true,
    bind: async (capabilities) => {
      bound = capabilities;
      if (!capabilities) {
        stop();
        // An unbound pane has no transport; a presentation switch re-subscribes and keeps the failure.
        clearFrameError();
        return;
      }
      if (disposed || controller) return;
      controller = new AbortController();
      camera.setEnabled(Boolean(descriptor.navigation), { picking: Boolean(descriptor.picking) });
      if (descriptor.navigation) void camera.refresh();
      const signal = controller.signal;
      // Viewer video is for remote browsers by default; local Electron shows native GPU frames.
      if (videoView !== undefined && usesVideo(index, true)) {
        try {
          startVideo(videoView);
        } catch (error) {
          state.fail(`video:${descriptor.id}`, error);
        }
      } else if (descriptor.gpu_view !== undefined && state.get('presentationChoices')[index]?.method !== 'images') {
        gpu = createGpuPresentation({
          index: descriptor.gpu_view,
          canvas: gpuCanvas,
          onFrame: (_count, _time, capture) => {
            nativeDrawn = true;
            gpuCanvas.hidden = false;
            canvas.hidden = true;
            report('shared_gpu', 'rgba');
            shown();
            void acknowledge(capture.offer_id ?? null, signal).catch((error) => {
              if (!signal.aborted) state.fail(`frame:${descriptor.id}`, error);
            });
          },
          onFallback: () => {
            if (signal.aborted) return;
            nativeDrawn = false;
            canvas.hidden = false;
            void read(signal);
          },
        });
        return;
      }
      void read(signal);
    },
    keyDown: camera.keyDown,
    keyUp: camera.keyUp,
    releaseKeys: camera.releaseKeys,
    endFlightMode: camera.endFlightMode,
    // Selection framing requires a stage service; a manager alone supplies no bounds.
    frameSelection: () => false,
    dispose: () => {
      disposed = true;
      unsubscribe();
      stop();
      state.setViewportError(index, null);
      camera.dispose();
      state.setViewportTransport(index, null);
      state.clearError(`frame:${descriptor.id}`);
    },
  };
  const unsubscribe = state.subscribe(
    'presentationChoices',
    () => {
      if (!controller) return;
      stop();
      void presenter.bind(bound);
    },
    (choices) => choices[index],
  );
  return presenter;
}
