// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import * as p from './protocol.js';
import type { Capture, ImageFrameMetadata } from './geometry-types.js';
export const vector2 = p.tuple(p.number, p.number);
export const vector3 = p.tuple(p.number, p.number, p.number);
export const quaternion = p.tuple(p.number, p.number, p.number, p.number);
export const matrix4 = p.tuple(quaternion, quaternion, quaternion, quaternion);
export const transform = p.tuple(
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
  p.number,
);
export const capture: p.Decoder<Capture> = p.object({
  offer_id: p.optional(p.text),
  source: p.text,
  generation: p.decimal,
  sequence: p.decimal,
  capture_id: p.decimal,
  time_ns: p.timestamp,
  timeline: p.text,
  input_ordinal: p.nullable(p.decimal),
  output_ordinal: p.nullable(p.decimal),
  camera: p.nullable(
    p.object({
      width: p.integer,
      height: p.integer,
      view: matrix4,
      projection: matrix4,
      meters_per_unit: p.number,
      image_origin: p.oneOf('top-left'),
      clip_depth: p.oneOf('minus-one-to-one'),
      camera_forward: p.oneOf('negative-z'),
      vectors: p.oneOf('column'),
    }),
  ),
  transforms: p.dictionary(transform),
  depth: p.nullable(
    p.object({
      capture_id: p.decimal,
      encoding: p.oneOf('camera-forward-meters'),
      invalid: p.oneOf('nonpositive-or-nonfinite'),
      memory: p.text,
    }),
  ),
});
export const imageFrame: p.Decoder<ImageFrameMetadata> = p.object({
  capture,
  encoding: p.oneOf('jpeg', 'png'),
  width: p.integer,
  height: p.integer,
});
