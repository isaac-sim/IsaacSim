// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capabilities, DisplayTransport } from '../contracts.js';
import type { FrameMetadata } from '../geometry-types.js';
export type { FrameMetadata } from '../geometry-types.js';
import { required } from '../dom.js';
import { errorMessage } from '../errors.js';

import { createFramedImages } from './framed-images.js';

import { createGpuPresentation } from './viewport-gpu.js';

import { createVideoPresentation } from './viewport-video.js';

import * as api from './../api.js';
import * as state from './../state.js';
import { createRateMeter, describeFrameRate } from './../rate-meter.js';

export type TransportChoice =
  | { kind: null; stream: null }
  | {
      kind: 'webrtc' | 'framed-images';
      stream: string;
      gpuPossible?: boolean;
      webrtcOffered?: boolean;
    };
export type StreamView = Pick<import('../api-contracts.js').ViewState, 'stream_id' | 'output' | 'fallback_encoding'>;
export type FrameSurface<T extends HTMLElement> = T & { frameMetadata?: FrameMetadata | null };
export interface StreamOptions {
  index: number;
  focusIndex?: number;
  imageCanvas: FrameSurface<HTMLCanvasElement>;
  videoSurface?: FrameSurface<HTMLVideoElement> | null;
  gpuSurface?: FrameSurface<HTMLCanvasElement> | null;
  placeholder: HTMLElement;
  overlay: HTMLElement;
  fpsLabel: HTMLElement;
  onStreamLost?: ((error: unknown) => void) | null;
  onFrame?: (() => void) | null;
}
interface Closable {
  close(): void;
}

//: Makes each image subscription URL distinct. See `subscribe`.
let subscriptionSerial = 0;

//: Ceiling this viewport's subscription declares. Display rate, not simulation rate: the
//: host coalesces down to this and no further, so a 200 Hz sim does not push 200 frames a
//: second at a screen that can only show 60.
const VIEWPORT_MAX_RATE_HZ = 60;

/** Whether View `index` uses a host WebRTC offer; with the `auto` choice, `remoteOnly` offers skip loopback host URLs. */
export function usesVideo(index: number, remoteOnly: boolean): boolean {
  const choice = state.get('presentationChoices')[index]?.method ?? 'auto';
  if (choice !== 'auto') return choice === 'webrtc';
  // A simple URL heuristic, not an authorization check. Tunnels using loopback need the WebRTC choice.
  const base = api.base();
  const hostname = base ? new URL(base).hostname : 'localhost';
  return !remoteOnly || !(hostname === 'localhost' || hostname === '[::1]' || /^127\.\d+\.\d+\.\d+$/.test(hostname));
}

/**
 * What this viewport should show.
 *
 * @param capabilities The host's advertised capabilities.
 * @param index Which view this pane is bound to.
 * @param view Latest /state report for this view; its stream supersedes the initial capabilities.
 * @returns `kind` names the transport; null when the
 *   host offers nothing for this view.
 */
export function chooseTransport(
  capabilities: Capabilities | null,
  index: number,
  view: StreamView | null = null,
  focusIndex = index,
): TransportChoice {
  if (!capabilities) return { kind: null, stream: null };
  const mapped = capabilities.view_streams?.find((entry) => entry.index === index)?.stream ?? null;
  const stream = view && Object.hasOwn(view, 'stream_id') ? view.stream_id : mapped;
  const native = !view?.output;
  const offer = native && capabilities.webrtc?.find((entry) => entry.index === index);
  const video = offer && usesVideo(focusIndex, offer.remote_only);
  if (!stream) return { kind: null, stream: null };
  return {
    kind: video ? 'webrtc' : 'framed-images',
    stream,
    ...(offer ? { webrtcOffered: true } : {}),
    ...(native &&
    capabilities.native_textures &&
    !video &&
    state.get('presentationChoices')[focusIndex]?.method !== 'images'
      ? { gpuPossible: true }
      : {}),
  };
}

/**
 * Own one viewport's transport.
 *
 * @param options
 * @param options.index View slot this pane is bound to.
 * @param options.imageCanvas Decoded image surface.
 * @param options.videoSurface Surface carrying decoded WebRTC video.
 * @param options.placeholder Shown when there is no picture.
 * @param options.overlay The HUD.
 * @param options.fpsLabel Rate readout.
 * @param options.onStreamLost Called when the stream fails.
 * @param options.onFrame Called for every frame shown, from any transport.
 */
export class ViewportStream {
  readonly attach: (choice: TransportChoice | null) => boolean;
  readonly detach: () => void;
  readonly clear: () => void;
  readonly sampleFromHost: (view: StreamView | null, publishedStream?: { encoding: string | null } | null) => void;
  readonly stream: () => string | null;
  readonly frameMetadata: () => FrameMetadata | null;
  readonly presentation: () => string | null;
  readonly displayedStream: () => string | null;

  constructor({
    index,
    focusIndex = index,
    imageCanvas,
    videoSurface = null,
    gpuSurface = null,
    placeholder,
    overlay,
    fpsLabel,
    onStreamLost = null,
    onFrame = null,
  }: StreamOptions) {
    //: The last stream this pane was offered, kept ACROSS `clear()`. `boundStream` is
    //: deliberately forgotten there so a switch re-subscribes rather than reusing a dead
    //: connection, but a caller asking what the pane displays must not be told "nothing".
    let lastOfferedStream: string | null = null;
    //: Stream this viewport currently displays. Defaults to its own View's output, but a
    //: user can point it at any other discovered RGB result.
    let boundStream: string | null = null;
    let framed: Closable | null = null;
    // Count displayed frames independently of producer publication and capture identities.
    let painted = 0;
    const meter = createRateMeter();
    let detached = false;
    let encoding: string | null = null;
    let video: Closable | null = null;
    let videoCodec: string | null = null;
    let videoFailed = false;
    let gpu: Closable | null = null;
    let gpuActive = false;
    let gpuAttempted = false;
    let fallbackReason: string | null = null;
    let boundKind: string | null = null;
    let webrtcOffered = false;

    function reportTransport(transport: DisplayTransport | null) {
      if (!detached) state.setViewportTransport(focusIndex, transport);
    }

    function reportCurrent() {
      if (boundStream)
        reportTransport({
          method: gpuActive ? 'shared_gpu' : boundKind || 'framed-images',
          encoding: gpuActive ? 'rgba' : boundKind === 'webrtc' ? videoCodec : encoding,
          ...(fallbackReason ? { fallback: fallbackReason } : {}),
          ...(webrtcOffered ? { webrtcOffered: true } : {}),
          ...(webrtcOffered && encoding ? { imageCodec: encoding } : {}),
        });
      else reportTransport({ method: 'waiting', encoding: null });
    }

    function drawRate() {
      const { text, level } = describeFrameRate({
        fps: meter.fps(),
        runState: state.get('sim')?.run_state ?? null,
      });
      fpsLabel.textContent = text;
      fpsLabel.dataset.rate = level;
      const measures = 'frames displayed per second in this viewport';
      // The word needs the explanation more than the number does: "idle" is easily read as
      // a failure.
      fpsLabel.title =
        text === 'idle'
          ? `${measures} -- nothing is being rendered, so no frames are arriving`
          : text === 'stalled'
            ? `${measures} -- the simulation is running but no frames are arriving`
            : measures;
    }

    /** Subscribe to encoded images at this viewport's declared rate. */
    function subscribe(stream: string, kind: 'framed-images' | 'webrtc' = 'framed-images') {
      framed?.close();
      framed = null;
      gpu?.close();
      gpu = null;
      gpuActive = false;
      video?.close();
      video = null;
      videoCodec = null;
      boundKind = kind;
      boundStream = stream;
      placeholder.hidden = true;
      overlay.hidden = false;
      // The subscription DECLARES its policy rather than inheriting the host's: newest-wins
      // at a stated ceiling, so the host coalesces down to this rate and no further. Each
      // viewport declares its own, so one can watch slowly while another watches at speed.
      const subscription = new URLSearchParams({
        id: stream,
        session: api.session() ?? '',
        policy: 'newest-wins',
        max_rate_hz: String(VIEWPORT_MAX_RATE_HZ),
        // Give every rebind an independent stream request.
        subscription: String(++subscriptionSerial),
      });
      framed = createFramedImages({
        url: `${api.base()}/stream?${subscription}`,
        canvas: imageCanvas,
        onFrame(metadata) {
          state.setViewportError(focusIndex, null);
          onFrame?.();
          encoding = metadata.encoding;
          meter.sample(++painted, performance.now());
          drawRate();
          reportCurrent();
        },
        onError(error: unknown) {
          if (detached) return;
          state.setViewportError(focusIndex, errorMessage(error));
          framed?.close();
          framed = null;
          onStreamLost?.(error);
        },
      });
      reportCurrent();
    }

    /**
     * Show `choice`.
     *
     * Re-entrant: the host republishes capabilities, so this runs many times for one pane,
     * and re-subscribes only when the offered stream differs from the bound one.
     *
     * @returns Whether the pane has something to show now. False means the
     *   caller must keep its placeholder up.
     */
    function attach(choice: TransportChoice | null) {
      if (detached) return false;
      if (videoFailed && choice?.kind === 'webrtc') choice = { ...choice, kind: 'framed-images' };
      if (!choice?.stream) {
        // With no stream offered, no frame will arrive to clear an earlier transport failure.
        state.setViewportError(focusIndex, null);
        if (boundStream) clear();
        lastOfferedStream = null;
        placeholder.hidden = false;
        return false;
      }
      lastOfferedStream = choice.stream;
      webrtcOffered = Boolean(choice.webrtcOffered);
      if (boundStream !== choice.stream || boundKind !== choice.kind) {
        clear();
        if (choice.kind === 'webrtc') {
          framed?.close();
          framed = null;
          boundStream = choice.stream;
          boundKind = choice.kind;
          placeholder.hidden = true;
          overlay.hidden = false;
          meter.reset();
          const offeredStream = choice.stream;
          const fallback = (error: unknown) => {
            videoFailed = true;
            fallbackReason = errorMessage(error);
            subscribe(offeredStream, 'framed-images');
          };
          try {
            video = createVideoPresentation({
              index,
              video: required(videoSurface, 'WebRTC video surface'),
              onFrame(count: number, now: number) {
                state.setViewportError(focusIndex, null);
                onFrame?.();
                meter.sample(count, now);
                drawRate();
              },
              onCodec(codec) {
                videoCodec = codec;
                reportCurrent();
              },
              onError: fallback,
            });
          } catch (error) {
            fallback(error);
          }
          reportCurrent();
        } else subscribe(choice.stream, choice.kind);
      }
      if (choice.kind === 'framed-images' && choice.gpuPossible && gpuSurface && !gpuAttempted) {
        gpuAttempted = true;
        gpu = createGpuPresentation({
          index,
          canvas: gpuSurface,
          onFrame(count: number, now: number) {
            state.setViewportError(focusIndex, null);
            onFrame?.();
            if (!gpuActive) {
              gpuActive = true;
              framed?.close();
              framed = null;
              gpuSurface.hidden = false;
              meter.reset();
              reportCurrent();
            }
            meter.sample(count, now);
            drawRate();
          },
          onFallback(error: unknown) {
            fallbackReason = errorMessage(error);
            const stream = boundStream;
            if (gpuActive && stream) subscribe(stream, 'framed-images');
            else reportCurrent();
          },
        });
      }
      return true;
    }

    /**
     * Tear this viewport's picture down. The single teardown path.
     *
     * Close transport resources and release the host subscription.
     */
    function detach() {
      detached = true;
      state.setViewportError(focusIndex, null);
      framed?.close();
      framed = null;
      gpu?.close();
      gpu = null;
      gpuActive = false;
      video?.close();
      video = null;
      videoCodec = null;
      state.setViewportTransport(focusIndex, null);
    }

    /**
     * Hide the surface and FORGET what this pane was bound to.
     *
     * Forgetting is the point, and dropping the src was not enough. `attach` re-subscribes
     * only when the stream it is offered differs from `boundStream`, which is right for the
     * capabilities republishes that happen while a pane is working -- and exactly wrong
     * after a scene switch, because a View's stream id is a property of the presentation
     * layout, not of the scene, and so is byte-identical across the switch.
     */
    function clear() {
      videoFailed = false;
      framed?.close();
      framed = null;
      gpu?.close();
      gpu = null;
      gpuActive = false;
      gpuAttempted = false;
      fallbackReason = null;
      video?.close();
      video = null;
      videoCodec = null;
      boundKind = null;
      boundStream = null;
      meter.reset();
      painted = 0;
      reportTransport({ method: 'waiting', encoding: null });
    }

    /** Refresh encoding and decay the displayed-frame rate when no new image arrives. */
    function sampleFromHost(view: StreamView | null, publishedStream: { encoding: string | null } | null = null) {
      const next = publishedStream?.encoding ?? view?.fallback_encoding ?? null;
      if (next !== encoding) {
        encoding = next;
        reportCurrent();
      }
      if (!view || boundKind === 'webrtc' || gpuActive) return;
      meter.sample(painted, performance.now());
      drawRate();
    }

    this.attach = attach;
    this.detach = detach;
    this.clear = clear;
    this.sampleFromHost = sampleFromHost;
    this.stream = () => boundStream;
    this.frameMetadata = () => {
      const surface = gpuActive ? gpuSurface : boundKind === 'webrtc' ? videoSurface : imageCanvas;
      return boundStream && !surface?.hidden ? (surface?.frameMetadata ?? null) : null;
    };
    this.presentation = () => (gpuActive ? 'shared_gpu' : boundKind);
    this.displayedStream = () => boundStream ?? lastOfferedStream;
  }
}

export function createStream(options: StreamOptions): ViewportStream {
  return new ViewportStream(options);
}
