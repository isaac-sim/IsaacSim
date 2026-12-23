// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

export type ElementRoot = Pick<Document, 'getElementById'>;
/** A missing element is a broken shell template, not an optional feature. */
export function required<T>(value: T | null | undefined, description: string): T {
  if (value == null) throw new Error(`Missing ${description}`);
  return value;
}
export function element<T extends HTMLElement = HTMLElement>(root: ElementRoot, id: string): T {
  return required(root.getElementById(id), `element #${id}`) as T;
}
