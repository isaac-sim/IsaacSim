// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { parentPort } from 'node:worker_threads';
import { closeSync } from 'node:fs';
import type { NativeTextureTransport, TexturePacket, TextureWorkerRequest } from './texture-contracts.cjs';
const transport: NativeTextureTransport = require(
  process.env.ISAACSIM_TEXTURE_TRANSPORT || require('@isaacsim/application-runtime').textureTransport(),
);
if (!parentPort) throw new Error('Texture receiver must run in a worker');
const port = parentPort;
port.on('message', ({ serial, path, request }: TextureWorkerRequest) => {
  let packet: TexturePacket | undefined;
  try {
    packet = transport.receive(path, JSON.stringify(request));
    port.postMessage({ serial, packet });
  } catch (error) {
    if (packet) for (const fd of packet.fds) closeSync(fd);
    port.postMessage({ serial, error: error instanceof Error ? error.message : String(error) });
  }
});
