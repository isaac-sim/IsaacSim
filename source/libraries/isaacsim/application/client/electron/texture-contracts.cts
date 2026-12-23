// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

export interface TexturePacket {
  fds: number[];
  json: string;
}
export interface TextureRequest {
  id: string;
  probe: boolean;
  after?: string;
  releases?: string[];
}
export interface TextureWorkerRequest {
  serial: number;
  path: string;
  request: TextureRequest;
}
export interface TextureWorkerReply {
  serial: number;
  packet?: TexturePacket;
  error?: string;
}
export interface NativeTextureTransport {
  receive(path: string, request: string): TexturePacket;
}
export interface TextureSession {
  path: string;
  id: string;
  session: string;
  probe: boolean;
  busy: boolean;
  closed: boolean;
  outstanding: number;
  releases: string[];
  identity?: string;
  layout?: string;
  blockedAt?: number | null;
  pendingAt?: number | null;
}
export interface Pending<T> {
  resolve(value: T): void;
  reject(error: Error): void;
  timer: ReturnType<typeof setTimeout>;
}
