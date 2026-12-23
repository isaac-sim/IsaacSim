// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { ImageFrameMetadata } from '../geometry-types.js';
import type { FrameSurface } from './viewport-stream.js';
import { imageFrame } from '../frame-protocol.js';
import { required } from '../dom.js';
interface ImagePacket {
  metadata: ImageFrameMetadata;
  pixels: Uint8Array;
}

/** Read bounded length-prefixed metadata/image pairs, independent of HTTP chunk boundaries. */
export async function* readFrames(reader: ReadableStreamDefaultReader<Uint8Array>): AsyncGenerator<ImagePacket> {
  let chunk: Uint8Array = new Uint8Array();
  let offset = 0;
  function take(size: number): Promise<Uint8Array>;
  function take(size: number, allowEnd: true): Promise<Uint8Array | null>;
  async function take(size: number, allowEnd = false): Promise<Uint8Array | null> {
    if (chunk.length - offset >= size) {
      const result = chunk.subarray(offset, offset + size);
      offset += size;
      return result;
    }
    const result = new Uint8Array(size);
    let written = 0;
    while (written < size) {
      if (offset === chunk.length) {
        const next = await reader.read();
        if (next.done) {
          if (allowEnd && written === 0) return null;
          throw new Error('Truncated image frame');
        }
        chunk = next.value;
        offset = 0;
        if (!chunk.length) continue;
      }
      const count = Math.min(size - written, chunk.length - offset);
      result.set(chunk.subarray(offset, offset + count), written);
      written += count;
      offset += count;
    }
    return result;
  }
  for (;;) {
    const header = await take(8, true);
    if (!header) return;
    const lengths = new DataView(header.buffer, header.byteOffset, header.byteLength);
    const metadataSize = lengths.getUint32(0);
    const imageSize = lengths.getUint32(4);
    if (!metadataSize || metadataSize > 65536 || !imageSize || imageSize > 64 * 1024 * 1024) {
      throw new Error('Invalid framed image size');
    }
    const metadata = imageFrame(JSON.parse(new TextDecoder().decode(await take(metadataSize))), '/stream.metadata');
    yield { metadata, pixels: await take(imageSize) };
  }
}

/** Paint an image and publish its metadata in the same task, retaining at most one decode. */
export function createFramedImages({
  url,
  canvas,
  onFrame,
  onError,
}: {
  url: string;
  canvas: FrameSurface<HTMLCanvasElement>;
  onFrame(metadata: ImageFrameMetadata): void;
  onError(error: unknown): void;
}) {
  const context = required(canvas.getContext('2d'), '2D canvas context');
  const controller = new AbortController();
  let closed = false;
  let reader: ReadableStreamDefaultReader<Uint8Array> | null = null;
  let pending: (ImagePacket & { repeat?: boolean }) | null = null;
  let shown: ImagePacket | null = null;
  let painting: Promise<void> | null = null;
  async function paint() {
    while (!closed && pending) {
      const { metadata, pixels, repeat } = pending;
      pending = null;
      const bitmap = await globalThis.createImageBitmap(
        new Blob(
          [
            pixels.buffer instanceof ArrayBuffer
              ? new Uint8Array(pixels.buffer, pixels.byteOffset, pixels.byteLength)
              : new Uint8Array(pixels),
          ],
          { type: `image/${metadata.encoding}` },
        ),
      );
      try {
        if (closed) return;
        if (bitmap.width !== metadata.width || bitmap.height !== metadata.height) {
          throw new Error('Decoded image dimensions do not match metadata');
        }
        if (canvas.width !== bitmap.width) canvas.width = bitmap.width;
        if (canvas.height !== bitmap.height) canvas.height = bitmap.height;
        context.drawImage(bitmap, 0, 0);
        canvas.frameMetadata = metadata;
        canvas.hidden = false;
        shown = { metadata, pixels };
        if (!repeat) onFrame(metadata);
      } finally {
        bitmap.close();
      }
    }
  }
  function schedulePaint() {
    if (closed || painting || !pending) return;
    painting = paint()
      .catch(fail)
      .finally(() => {
        painting = null;
        schedulePaint();
      });
  }
  // Restoring a lost context, as after a GPU process failure, clears the canvas. A stopped scene sends no
  // newer image, so paint the shown one again unless a newer one is already on its way.
  function restored() {
    if (closed || pending || painting || !shown) return;
    pending = { ...shown, repeat: true };
    schedulePaint();
  }
  canvas.addEventListener('contextrestored', restored);
  function fail(error: unknown) {
    if (closed) return;
    closed = true;
    pending = null;
    controller.abort();
    onError(error);
  }
  async function run() {
    try {
      const response = await fetch(url, { signal: controller.signal });
      if (!response.ok || !response.body) throw new Error(`Image stream failed: ${response.status}`);
      reader = response.body.getReader();
      for await (const frame of readFrames(reader)) {
        if (closed) break;
        // Drain independently of decoding: retain one newest packet and one bitmap.
        pending = frame;
        schedulePaint();
      }
      await painting;
      if (!closed) throw new Error('Image stream ended');
    } catch (error) {
      fail(error);
    } finally {
      if (reader) {
        await reader.cancel().catch(() => {});
        reader.releaseLock();
      }
    }
  }
  void run();
  return {
    close() {
      closed = true;
      pending = null;
      shown = null;
      canvas.removeEventListener('contextrestored', restored);
      controller.abort();
      canvas.hidden = true;
      canvas.frameMetadata = null;
    },
  };
}
