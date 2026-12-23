// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** Decode untrusted data once, at its boundary. Never substitute missing required fields. */
export type Decoder<T> = (value: unknown, path: string) => T;
export function invalid(path: string, expected: string): never {
  throw new TypeError(`${path}: expected ${expected}`);
}
export function record(value: unknown, path: string): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) return invalid(path, 'object');
  return value as Record<string, unknown>;
}
export const text: Decoder<string> = (value, path) => (typeof value === 'string' ? value : invalid(path, 'string'));
export const boolean: Decoder<boolean> = (value, path) =>
  typeof value === 'boolean' ? value : invalid(path, 'boolean');
export const number: Decoder<number> = (value, path) =>
  typeof value === 'number' && Number.isFinite(value) ? value : invalid(path, 'finite number');
export const integer: Decoder<number> = (value, path) =>
  Number.isSafeInteger(value) && Number(value) >= 0 ? Number(value) : invalid(path, 'nonnegative safe integer');
export function nullable<T>(decode: Decoder<T>): Decoder<T | null> {
  return (value, path) => (value === null ? null : decode(value, path));
}
export function array<T>(decode: Decoder<T>): Decoder<T[]> {
  return (value, path) => {
    if (!Array.isArray(value)) return invalid(path, 'array');
    return value.map((entry: unknown, index) => decode(entry, `${path}[${index}]`));
  };
}
export function oneOf<const T extends readonly (string | boolean | number | null)[]>(...values: T): Decoder<T[number]> {
  return (value, path) =>
    values.some((entry) => entry === value) ? (value as T[number]) : invalid(path, values.map(String).join(' | '));
}
type ObjectResult<S extends Record<string, Decoder<unknown>>> = {
  [K in keyof S as undefined extends ReturnType<S[K]> ? never : K]: ReturnType<S[K]>;
} & { [K in keyof S as undefined extends ReturnType<S[K]> ? K : never]?: Exclude<ReturnType<S[K]>, undefined> };
export function object<S extends Record<string, Decoder<unknown>>>(shape: S): Decoder<ObjectResult<S>> {
  return (value, path) => {
    const input = record(value, path);
    const result = { ...input };
    for (const [key, decode] of Object.entries(shape)) {
      const decoded = decode(input[key], `${path}.${key}`);
      if (decoded === undefined) delete result[key];
      else result[key] = decoded;
    }
    // Every mapped property is populated by its decoder above; extra host fields are retained.
    return result as ObjectResult<S>;
  };
}
export function dictionary<T>(decode: Decoder<T>): Decoder<Record<string, T>> {
  return (value, path) =>
    Object.fromEntries(
      Object.entries(record(value, path)).map(([key, entry]) => [key, decode(entry, `${path}.${key}`)]),
    );
}
export function tuple<S extends Decoder<unknown>[]>(...shape: S): Decoder<{ [K in keyof S]: ReturnType<S[K]> }> {
  return (value, path) => {
    if (!Array.isArray(value) || value.length !== shape.length) return invalid(path, `array of length ${shape.length}`);
    return shape.map((decode, index) => decode(value[index], `${path}[${index}]`)) as {
      [K in keyof S]: ReturnType<S[K]>;
    };
  };
}
export function optional<T>(decode: Decoder<T>): Decoder<T | undefined> {
  return (value, path) => (value === undefined ? undefined : decode(value, path));
}
export const decimal: Decoder<string> = (value, path) =>
  typeof value === 'string' && /^\d+$/.test(value) ? value : invalid(path, 'unsigned decimal identity string');

/** Simulation timestamps are signed int64; identities and ordinals are unsigned. */
export const timestamp: Decoder<string> = (value, path) =>
  typeof value === 'string' && /^-?\d+$/.test(value) ? value : invalid(path, 'signed decimal timestamp string');
