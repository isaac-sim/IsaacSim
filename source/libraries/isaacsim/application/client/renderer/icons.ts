// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// One small line-icon set, so no UI element carries an emoji.
//
// Every icon is a 16x16 stroke drawing in `currentColor`, so it inherits the colour of
// whatever it sits in -- an openable USD row is green, a disabled button is dimmed -- with
// no per-icon colour wiring. Filled marks (the media transport glyphs) set their own fill.
// Built with the SVG DOM rather than innerHTML: the paths are static and trusted, but
// createElementNS keeps this obviously injection-free and matches the CSP the page runs
// under.

const SVG_NS = 'http://www.w3.org/2000/svg';

//: name -> array of [tag, attributes]. Stroke by default; a `fill` attribute opts a shape
//: into a solid glyph (the transport controls).
const ICONS: Record<string, readonly (readonly [string, Record<string, string | number>])[]> = {
  select: [['path', { d: 'M3 2l9 6-4 .8-2 4z' }]],
  translate: [
    [
      'path',
      { d: 'M8 1.5v13M1.5 8h13M5.5 4 8 1.5 10.5 4M5.5 12 8 14.5 10.5 12M4 5.5 1.5 8 4 10.5M12 5.5 14.5 8 12 10.5' },
    ],
  ],
  rotate: [['path', { d: 'M12.5 5A5.2 5.2 0 1 0 13 10M12.5 1.8V5H9.3' }]],
  scale: [
    ['path', { d: 'M3 13 12 4M7 3h6v6' }],
    ['rect', { x: 2, y: 10, width: 4, height: 4 }],
  ],
  // transport
  play: [['path', { d: 'M5 3.4v9.2l7.5-4.6z', fill: 'currentColor', stroke: 'none' }]],
  pause: [
    ['rect', { x: 4.5, y: 3.5, width: 2.3, height: 9, rx: 0.6, fill: 'currentColor', stroke: 'none' }],
    ['rect', { x: 9.2, y: 3.5, width: 2.3, height: 9, rx: 0.6, fill: 'currentColor', stroke: 'none' }],
  ],
  step: [
    ['path', { d: 'M4.5 3.5v9l6-4.5z', fill: 'currentColor', stroke: 'none' }],
    ['rect', { x: 10.7, y: 3.5, width: 1.8, height: 9, rx: 0.5, fill: 'currentColor', stroke: 'none' }],
  ],
  stop: [['rect', { x: 4.3, y: 4.3, width: 7.4, height: 7.4, rx: 1.2, fill: 'currentColor', stroke: 'none' }]],
  // navigation
  camera: [
    ['path', { d: 'M2 4.5h3l1-2h4l1 2h3v9H2z' }],
    ['circle', { cx: 8, cy: 8.5, r: 2.5 }],
  ],
  back: [['path', { d: 'M10 3.5 5.5 8l4.5 4.5' }]],
  forward: [['path', { d: 'M6 3.5 10.5 8 6 12.5' }]],
  up: [['path', { d: 'M8 12.5V4M4.6 7.4 8 4l3.4 3.4' }]],
  'lock-closed': [
    ['rect', { x: 3.5, y: 7, width: 9, height: 6.4, rx: 1.1 }],
    ['path', { d: 'M5.5 7V5.4a2.5 2.5 0 0 1 5 0V7' }],
  ],
  'lock-open': [
    ['rect', { x: 3.5, y: 7, width: 9, height: 6.4, rx: 1.1 }],
    ['path', { d: 'M5.5 7V5.4a2.5 2.5 0 0 1 5 0' }],
  ],
  add: [['path', { d: 'M8 3.5v9M3.5 8h9' }]],
  close: [['path', { d: 'M4.5 4.5l7 7M11.5 4.5l-7 7' }]],
  // file kinds
  folder: [
    ['path', { d: 'M1.8 4.6a1 1 0 0 1 1-1h2.6l1.3 1.6h6.5a1 1 0 0 1 1 1v6.2a1 1 0 0 1-1 1H2.8a1 1 0 0 1-1-1z' }],
  ],
  file: [
    ['path', { d: 'M4 2.3h4.5L12 5.7V13a.8.8 0 0 1-.8.8H4a.8.8 0 0 1-.8-.8V3.1a.8.8 0 0 1 .8-.8z' }],
    ['path', { d: 'M8.4 2.3v3.4H12' }],
  ],
  usd: [
    ['path', { d: 'M4 2.3h4.5L12 5.7V13a.8.8 0 0 1-.8.8H4a.8.8 0 0 1-.8-.8V3.1a.8.8 0 0 1 .8-.8z' }],
    ['path', { d: 'M8.4 2.3v3.4H12' }],
    ['path', { d: 'M6 9.4c0 1.4 4 1.4 4 0 0-1.3-4-1-4-2.2 0-1.2 4-1.2 4 0.1' }],
  ],
  image: [
    ['rect', { x: 2.5, y: 3.5, width: 11, height: 9, rx: 1 }],
    ['circle', { cx: 5.8, cy: 6.4, r: 1 }],
    ['path', { d: 'M3 11.2 6 8.4l2.4 2.3L11 8l2.5 2.4' }],
  ],
  material: [
    ['circle', { cx: 8, cy: 8, r: 5 }],
    ['path', { d: 'M3.6 6.4c2.4 1.6 6.4 1.6 8.8 0' }],
  ],
  model: [
    ['path', { d: 'M8 2.4 13 5.2v5.6L8 13.6 3 10.8V5.2z' }],
    ['path', { d: 'M3 5.2 8 8l5-2.8M8 8v5.6' }],
  ],
  script: [
    ['path', { d: 'M4 2.3h4.5L12 5.7V13a.8.8 0 0 1-.8.8H4a.8.8 0 0 1-.8-.8V3.1a.8.8 0 0 1 .8-.8z' }],
    ['path', { d: 'M8.4 2.3v3.4H12' }],
    ['path', { d: 'M6.4 8.8 5.3 9.9l1.1 1.1M9.6 8.8l1.1 1.1-1.1 1.1' }],
  ],
  text: [
    ['path', { d: 'M4 2.3h4.5L12 5.7V13a.8.8 0 0 1-.8.8H4a.8.8 0 0 1-.8-.8V3.1a.8.8 0 0 1 .8-.8z' }],
    ['path', { d: 'M8.4 2.3v3.4H12' }],
    ['path', { d: 'M5.3 8.4h5.4M5.3 10.2h5.4M5.3 12h3.4' }],
  ],
  archive: [
    ['path', { d: 'M2.5 5.5h11V13a1 1 0 0 1-1 1H3.5a1 1 0 0 1-1-1z' }],
    ['path', { d: 'M2 3.5h12v2H2zM6.6 8h2.8' }],
  ],
};

//: The kinds the host reports map straight onto icon names; anything unlisted is a file.
const KIND_ICON: Record<string, string> = {
  folder: 'folder',
  usd: 'usd',
  image: 'image',
  material: 'material',
  model: 'model',
  script: 'script',
  text: 'text',
  archive: 'archive',
  unknown: 'file',
};

/**
 * Build an SVG icon element.
 *
 * @param name one of the keys above (or a file kind via {@link kindIcon})
 * @param size pixel size; the icon is square
 * @returns an <svg> element, or a plain file icon for an unknown name
 */
export function icon(name: string, size = 16) {
  const svg = document.createElementNS(SVG_NS, 'svg');
  svg.setAttribute('viewBox', '0 0 16 16');
  svg.setAttribute('width', String(size));
  svg.setAttribute('height', String(size));
  svg.setAttribute('fill', 'none');
  svg.setAttribute('stroke', 'currentColor');
  svg.setAttribute('stroke-width', '1.4');
  svg.setAttribute('stroke-linecap', 'round');
  svg.setAttribute('stroke-linejoin', 'round');
  svg.setAttribute('class', 'icon');
  svg.setAttribute('aria-hidden', 'true');
  for (const [tag, attrs] of ICONS[name] || ICONS.file!) {
    const node = document.createElementNS(SVG_NS, tag);
    for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, String(value));
    svg.appendChild(node);
  }
  return svg;
}

/** The icon for a host-reported file kind. */
export function kindIcon(kind: string, size = 16) {
  return icon(KIND_ICON[kind] || 'file', size);
}
