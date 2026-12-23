// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { Capture } from '../geometry-types.js';
import type { FrameSurface } from './viewport-stream.js';
import { capture } from '../frame-protocol.js';
import { integer, object } from '../protocol.js';
import { required } from '../dom.js';

import * as api from './../api.js';

/** Own one video element, peer connection, and authorized server presentation. */
export function createVideoPresentation({
  index,
  video,
  showOnTrack = true,
  onFrame,
  onCodec,
  onError,
}: {
  index: number;
  video: FrameSurface<HTMLVideoElement>;
  /** Unhide the video when its track arrives; otherwise the caller shows it, for example on the first frame. */
  showOnTrack?: boolean;
  onFrame(count: number, now: number): void;
  onCodec?(codec: 'h264' | 'vp8'): void;
  onError(error: unknown): void;
}) {
  const peer = new RTCPeerConnection({ iceServers: [] });
  let closed = false;
  let media: MediaStream | null = null;
  let identifier: string | null = null;
  let callback: number | null = null;
  let firstFrameTimer: ReturnType<typeof setTimeout> | undefined;
  let awaitingFrame = false;
  function waitForFrame() {
    clearTimeout(firstFrameTimer);
    if (closed || !awaitingFrame || document.hidden) return;
    firstFrameTimer = setTimeout(
      () => onError(new Error('WebRTC received no video within 10 seconds. Using images.')),
      10000,
    );
  }
  document.addEventListener('visibilitychange', waitForFrame);
  let displayedTimestamp: number | undefined;
  const captures = new Map<number, Capture>();
  const channel = peer.createDataChannel('captures', { ordered: false, maxRetransmits: 0 });
  channel.onmessage = ({ data }) => {
    if (closed || typeof data !== 'string' || data.length > 65536) return;
    try {
      const message = object({ rtp_timestamp: integer, capture })(JSON.parse(data), 'video metadata');
      if (message.rtp_timestamp >= 2 ** 32) throw new TypeError('Video timestamp exceeds uint32');
      if (message.rtp_timestamp === displayedTimestamp) {
        video.frameMetadata = { capture: message.capture };
      } else {
        captures.set(message.rtp_timestamp, message.capture);
      }
      while (captures.size > 128) captures.delete(captures.keys().next().value!);
    } catch {
      // Metadata is a lossy side channel. Drop an invalid packet, not the video connection.
    }
  };

  function sample(now: number, metadata: VideoFrameCallbackMetadata) {
    if (closed) return;
    awaitingFrame = false;
    clearTimeout(firstFrameTimer);
    displayedTimestamp = metadata.rtpTimestamp;
    const capture = metadata.rtpTimestamp === undefined ? undefined : captures.get(metadata.rtpTimestamp);
    video.frameMetadata = capture ? { capture } : null;
    if (metadata.rtpTimestamp !== undefined) captures.delete(metadata.rtpTimestamp);
    onFrame(metadata.presentedFrames, now);
    callback = video.requestVideoFrameCallback(sample);
  }

  peer.ontrack = ({ track }) => {
    if (closed) return;
    video.frameMetadata = null;
    media = new MediaStream([track]);
    video.srcObject = media;
    if (showOnTrack) video.hidden = false;
    video.play().catch((error) => {
      if (!closed) onError(error);
    });
    if (video.requestVideoFrameCallback) {
      callback = video.requestVideoFrameCallback(sample);
      awaitingFrame = true;
      waitForFrame();
    }
  };
  peer.onconnectionstatechange = () => {
    if (!closed && ['failed', 'disconnected'].includes(peer.connectionState)) {
      onError(new Error(`Video connection ${peer.connectionState}`));
    }
  };

  async function start() {
    peer.addTransceiver('video', { direction: 'recvonly' });
    await peer.setLocalDescription(await peer.createOffer());
    if (peer.iceGatheringState !== 'complete') {
      await new Promise<void>((resolve, reject) => {
        const timer = setTimeout(() => finish(new Error('Video candidate gathering timed out')), 10000);
        function finish(error?: Error) {
          clearTimeout(timer);
          peer.removeEventListener('icegatheringstatechange', changed);
          peer.removeEventListener('connectionstatechange', changed);
          if (error) reject(error);
          else resolve();
        }
        function changed() {
          if (closed) finish(new Error('Video presentation closed'));
          else if (peer.iceGatheringState === 'complete') finish();
        }
        peer.addEventListener('icegatheringstatechange', changed);
        peer.addEventListener('connectionstatechange', changed);
        changed();
      });
    }
    if (closed) return;
    const answer = await api.openPresentation(index, required(peer.localDescription, 'local video offer').sdp);
    identifier = answer.id;
    if (closed) {
      await api.closePresentation(identifier);
      return;
    }
    await peer.setRemoteDescription({ type: 'answer', sdp: answer.sdp });
    if (closed) return;
    onCodec?.(answer.codec);
    if (typeof video.requestVideoFrameCallback === 'function') {
      if (callback === null) awaitingFrame = true;
      waitForFrame();
    }
  }

  start().catch((error) => {
    if (!closed) onError(error);
  });
  return {
    close() {
      if (closed) return;
      closed = true;
      clearTimeout(firstFrameTimer);
      document.removeEventListener('visibilitychange', waitForFrame);
      if (callback !== null) video.cancelVideoFrameCallback(callback);
      channel.close();
      captures.clear();
      video.frameMetadata = null;
      peer.close();
      if (media) for (const track of media.getTracks()) track.stop();
      media = null;
      video.srcObject = null;
      video.hidden = true;
      if (identifier !== null) api.closePresentation(identifier).catch(() => {});
    },
  };
}
