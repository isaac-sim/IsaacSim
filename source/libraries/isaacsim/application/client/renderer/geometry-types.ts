// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

export type Vector2 = [number, number];
export type Vector3 = [number, number, number];
export type Quaternion = [number, number, number, number];
export type Matrix4 = [Quaternion, Quaternion, Quaternion, Quaternion];
export type Transform = [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];
export interface CameraCapture {
  width: number;
  height: number;
  view: Matrix4;
  projection: Matrix4;
  meters_per_unit: number;
  image_origin: 'top-left';
  clip_depth: 'minus-one-to-one';
  camera_forward: 'negative-z';
  vectors: 'column';
}
/** Frame.cpp serializes identities as decimal strings to preserve uint64 precision. */
export interface Capture {
  offer_id?: string;
  source: string;
  generation: string;
  sequence: string;
  capture_id: string;
  time_ns: string;
  timeline: string;
  input_ordinal: string | null;
  output_ordinal: string | null;
  camera: CameraCapture | null;
  transforms: Record<string, Transform>;
  depth: {
    capture_id: string;
    encoding: 'camera-forward-meters';
    invalid: 'nonpositive-or-nonfinite';
    memory: string;
  } | null;
}
export interface FrameMetadata {
  capture: Capture;
}
export interface ImageFrameMetadata extends FrameMetadata {
  encoding: 'jpeg' | 'png';
  width: number;
  height: number;
}
