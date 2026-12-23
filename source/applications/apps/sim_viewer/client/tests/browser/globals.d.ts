// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { FrameMetadata } from '../framework.ts';
declare global {
  interface HTMLCanvasElement {
    frameMetadata?: FrameMetadata | null;
  }
  interface HTMLVideoElement {
    frameMetadata?: FrameMetadata | null;
  }
  interface HTMLImageElement {
    frameMetadata?: FrameMetadata | null;
  }
  interface Window {
    testPresent<T>(value: T): NonNullable<T>;
    orangeOutlinePixels(): number;
  }
}
