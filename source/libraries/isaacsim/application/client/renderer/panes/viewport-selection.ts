// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

export interface Point {
  x: number;
  y: number;
}
export interface Bounds {
  left: number;
  top: number;
  width: number;
  height: number;
}
export interface Region {
  left: number;
  top: number;
  right: number;
  bottom: number;
}
export type SelectionMode = 'replace' | 'add' | 'subtract' | 'toggle';
type SelectionPointer = Pick<PointerEvent, 'button' | 'altKey' | 'shiftKey' | 'ctrlKey' | 'metaKey'>;

/** Bounds of an object-fit:contain frame in client coordinates. */
export function contentBounds(box: Bounds, content: { width: number; height: number }): Bounds | null {
  if (!(content.width > 0 && content.height > 0 && box.width > 0 && box.height > 0)) return null;
  const scale = Math.min(box.width / content.width, box.height / content.height);
  const width = content.width * scale,
    height = content.height * scale;
  return { left: box.left + (box.width - width) / 2, top: box.top + (box.height - height) / 2, width, height };
}

/** Clip either drag direction to the frame; empty rectangles never become point picks. */
export function marqueeRegion(start: Point, end: Point, bounds: Bounds | null): Region | null {
  if (!bounds) return null;
  const clamp = (value: number) => Math.min(1, Math.max(0, value));
  const left = clamp((Math.min(start.x, end.x) - bounds.left) / bounds.width);
  const right = clamp((Math.max(start.x, end.x) - bounds.left) / bounds.width);
  const top = clamp((Math.min(start.y, end.y) - bounds.top) / bounds.height);
  const bottom = clamp((Math.max(start.y, end.y) - bounds.top) / bounds.height);
  return left < right && top < bottom ? { left, top, right, bottom } : null;
}

/** Kit selection: Shift adds, Ctrl/Cmd removes; Shift takes precedence when combined. */
export function marqueeMode(event: SelectionPointer, supported: boolean): SelectionMode | null {
  if (!supported || event.button !== 0 || event.altKey) return null;
  if (event.shiftKey) return 'add';
  return event.ctrlKey || event.metaKey ? 'subtract' : 'replace';
}

/** Stable ordered set operations: retained prims keep their active-order relationship. */
export function mergeSelection(current: readonly string[], hits: readonly string[], mode: SelectionMode): string[] {
  const found = new Set(hits);
  if (mode === 'subtract') return current.filter((path) => !found.has(path));
  if (mode === 'toggle') {
    const selected = new Set(current);
    return [...current.filter((path) => !found.has(path)), ...found].filter(
      (path) => !found.has(path) || !selected.has(path),
    );
  }
  return [...new Set(mode === 'add' ? [...current, ...hits] : hits)];
}

/** Transport-independent rectangle overlay; pointer ownership stays with the camera controller. */
export function createMarqueeOverlay(element: HTMLElement) {
  const overlay = document.createElement('div');
  overlay.className = 'viewport-marquee';
  overlay.hidden = true;
  overlay.setAttribute('aria-hidden', 'true');
  element.append(overlay);
  return {
    show(region: Region | null, bounds: Bounds) {
      overlay.hidden = !region;
      if (!region) return;
      const pane = element.getBoundingClientRect();
      Object.assign(overlay.style, {
        left: `${bounds.left - pane.left + region.left * bounds.width}px`,
        top: `${bounds.top - pane.top + region.top * bounds.height}px`,
        width: `${(region.right - region.left) * bounds.width}px`,
        height: `${(region.bottom - region.top) * bounds.height}px`,
      });
    },
    hide() {
      overlay.hidden = true;
    },
    dispose() {
      overlay.remove();
    },
  };
}
