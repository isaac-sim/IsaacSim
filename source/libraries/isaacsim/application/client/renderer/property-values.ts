// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { Attribute } from './api-contracts.js';
import type { DataValue } from './desktop-contracts.js';

/** Aggregate selected values without treating missing data as a mixed editable value. */
export function sharedValues(
  values: (DataValue | undefined)[],
  lanes = 1,
): Pick<Attribute, 'value' | 'readable' | 'ambiguous' | 'mixed_lanes'> {
  const readable = values.length > 0 && values.every((value) => value !== undefined);
  const first = values[0];
  const mixed = Array.from({ length: lanes }, (_, lane) => {
    const at = (value: DataValue | undefined) =>
      JSON.stringify(lanes === 1 ? value : Array.isArray(value) ? value[lane] : undefined);
    return values.some((value) => at(value) !== at(first));
  });
  return { value: first ?? null, readable, ambiguous: mixed.some(Boolean), mixed_lanes: mixed };
}
