// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The property pane displays runtime values with declared USD types and authoring metadata.
// The host decides writability and reports refusal reasons. Completed editing gestures
// create one durable edit; live physics manipulation uses the separate viewport controls.
// Hosts without an authoring capability retain their existing runtime property interface.

import type { Attribute, InspectionObject, PrimInspection } from '../api-contracts.js';
import type { DataValue } from '../contracts.js';
import type { PanelStateValues, PropertyPanelOptions } from '../panel-services.js';
import { element, required, type ElementRoot } from '../dom.js';
interface EditTarget {
  attr: HTMLElement;
  row: Attribute;
  context: EditContext;
  lane: number;
  element: HTMLElement;
}
interface EditContext {
  paths: string[];
  generation: number;
  ticket: number;
}

import { escapeHtml } from './../escape.js';
import { exactText, formatNumber } from './number-format.js';
import { sharedValues } from '../property-values.js';
import {
  allowedTokens,
  editorFor,
  laneValue,
  parseTyped,
  rowClasses,
  scrubOffset,
  scrubValue,
  scrubbable,
  mixedLane,
  toggledValue,
  writeFailureText,
} from './property-edit.js';

//: Tiny inline markers matching icons.ts's line style. Strings, not DOM nodes, because
//: this pane builds its rows through innerHTML.
const _MARK =
  'viewBox="0 0 16 16" width="11" height="11" fill="none" stroke="currentColor"' +
  ' stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"';
const LOCK_SVG =
  `<svg ${_MARK}><rect x="3.5" y="7" width="9" height="6.4" rx="1.1"/>` +
  '<path d="M5.5 7V5.4a2.5 2.5 0 0 1 5 0V7"/></svg>';
const CLOCK_SVG = `<svg ${_MARK}><circle cx="8" cy="8" r="5.2"/><path d="M8 4.8v3.4l2.2 1.3"/></svg>`;

//: Groups shown collapsed. PhysX puts dozens of tuning attributes on every body; opening
//: on them would bury the transform the user came to look at.
//:
//: Matched on a normalised key, because the adapter supplies a *display* group ("PhysX
//: Collision") while an attribute with no group falls back to its USD namespace prefix
//: ("physxCollision"). Comparing raw strings silently matches neither.
const COLLAPSED_BY_DEFAULT = new Set(['physxcollision', 'physxrigidbody', 'physxscene']);

/** Lowercased and stripped of separators, so display and namespace forms compare equal. */
function groupKey(name: string) {
  return String(name)
    .toLowerCase()
    .replace(/[\s_:-]/g, '');
}

/** Read-only simulation values, independent of the authored attribute rows. */
function transformRows(paths: readonly string[], objects: Record<string, InspectionObject> = {}): Attribute[] {
  const fields: [string, string, string, (object?: InspectionObject) => DataValue | undefined][] = [
    ['position', 'Position', 'stage units', (object) => object?.transform?.position],
    ['rotation', 'Rotation', 'XYZ · degrees', (object) => object?.transform?.rotation],
    ['scale', 'Scale', '', (object) => object?.transform?.scale],
    [
      'linear-velocity',
      'Linear velocity',
      'stage units/s',
      (object) => object?.values['physics:velocity'] ?? undefined,
    ],
    [
      'angular-velocity',
      'Angular velocity',
      'degrees/s',
      (object) => object?.values['physics:angularVelocity'] ?? undefined,
    ],
    ['matrix', 'Raw world matrix', '', (object) => object?.transform?.matrix],
  ];
  return fields.map(([name, label, units, read]) => ({
    name,
    display_name: label,
    type_name: name === 'matrix' ? 'matrix4d' : 'double3',
    value_type: 'number',
    writable: false,
    write_reason: 'Simulation values are read-only',
    kind: null,
    compatible: true,
    is_array: false,
    lanes: name === 'matrix' ? 16 : 3,
    group: 'Simulation',
    authored: false,
    semantic: units,
    total_value_count: name === 'matrix' ? 16 : 3,
    truncated: false,
    time_sampled: false,
    allowed_values: null,
    soft_range: [null, null],
    hard_range: [null, null],
    ...sharedValues(
      paths.map((path) => read(objects[path])),
      name === 'matrix' ? 16 : 3,
    ),
  }));
}

/**
 * What a render pass should show, and the ticket it must carry.
 *
 * Pulled out because the ordering here is the whole bug: the ticket is taken for EVERY
 * pass, including the one that clears. Clearing the selection is a state change like any
 * other and has to invalidate whatever is in flight -- with the bump below the empty
 * check, deselecting left the outstanding /prim ticket still current, and its reply
 * repainted the pane the user had just cleared.
 *
 * `issue` is injected so that ordering can be asserted without a DOM: the pane needs one,
 * and anything left inside it is untested by construction.
 *
 * @param paths The current selection.
 * @param issue Takes the next ticket.
 */
export function renderRequest(paths: readonly string[], issue: () => number) {
  const ticket = issue();
  return { ticket, show: paths.length ? 'attributes' : 'capabilities' };
}

export function mount(
  root: ElementRoot,
  { properties, state, selection, errors, signal: externalSignal, isVisible = () => true }: PropertyPanelOptions,
): () => void {
  if (externalSignal?.aborted) return () => {};
  const lifetime = new AbortController();
  const signal = lifetime.signal;
  let connectionReads = new AbortController();
  let readSignal = AbortSignal.any([signal, connectionReads.signal]);
  const cleanups: (() => void)[] = [];
  let disposed = false;
  let cancelEdit = () => {};
  const subscribeState = <K extends keyof PanelStateValues>(...args: [K, (value: PanelStateValues[K]) => void]) => {
    if (disposed) return;
    const [key, listener] = args;
    const unsubscribe = state.subscribe(key, (value) => {
      if (!disposed) listener(value);
    });
    // Immediate delivery may synchronously dispose the panel before subscribe returns.
    if (disposed) unsubscribe();
    else cleanups.push(unsubscribe);
  };

  const subscribeSelection = (listener: (paths: readonly string[]) => void) => {
    if (disposed) return;
    const unsubscribe = selection.subscribe((paths) => {
      if (!disposed) listener(paths);
    });
    if (disposed) unsubscribe();
    else cleanups.push(unsubscribe);
  };
  const body = element(root, 'property-body');
  const document = body.ownerDocument;
  const window = document.defaultView;
  const listen = <K extends keyof HTMLElementEventMap>(type: K, listener: (event: HTMLElementEventMap[K]) => void) => {
    body.addEventListener(type, listener);
    cleanups.push(() => body.removeEventListener(type, listener));
  };
  const collapsed = new Set(COLLAPSED_BY_DEFAULT); // holds normalised keys
  let request = 0;
  let inspectionPayload: PrimInspection | null = null;
  let inspectionTime: string | null = null;
  let liveTransforms: Attribute[] = [];
  let rawMatrixOpen = false;
  let inspecting = false,
    refreshInspection = false;
  //: The rows currently on screen, by attribute name. The change handler needs a row's
  //: kind and lanes to encode what was typed, and rebuilding it per edit would read a
  //: payload that may already have been replaced by a newer selection.
  const attributeByName = new Map<string, Attribute>();

  //: Below this length a string sits inline next to the name; above it, it wraps on its
  //: own full-width line (asset paths, shader ids).
  const INLINE_STRING_MAX = 22;
  //: Head of a long non-matrix array shown before the "+N" tail.
  const ARRAY_HEAD = 16;

  /** One right-aligned monospace cell (bare number, for matrices and long arrays). */
  /** ` title="..."` carrying the exact value, or nothing when none was lost. */
  function exact(value: DataValue) {
    const text = exactText(value);
    return text ? ` title="${escapeHtml(text)}"` : '';
  }

  function cell(value: DataValue, index = 0) {
    return `<span class="cell" data-lane="${index}"${exact(value)}>` + `${escapeHtml(formatNumber(value))}</span>`;
  }

  /**
   * A value classified for layout: `inline` sits on the header line, `block` takes its
   * own full-width line below it (everything multi-valued -- matrices, vectors, colours,
   * quaternions, ranges, long strings and arrays).
   */
  function formatValue(attribute: Attribute, selectionCount = 1) {
    if (selectionCount > 1 && attribute.is_array)
      return block('<span class="ambiguous">Not visualized for multiple selections</span>');
    const { value } = attribute;
    const type = String(attribute.type_name || '').toLowerCase();
    if (
      attribute.ambiguous &&
      attribute.readable &&
      attribute.compatible !== false &&
      !attribute.is_array &&
      attribute.lanes > 1 &&
      Array.isArray(value)
    ) {
      const labels = value.length <= 4 ? componentLabels(attribute, type, value.length) : null;
      const cells = value.map(
        (item, lane) =>
          `<span class="cell" data-lane="${lane}" title="Component ${lane + 1}">` +
          `${labels ? labels[lane] + ': ' : ''}` +
          `${mixedLane(attribute, lane) ? '<span class="ambiguous">mixed</span>' : escapeHtml(formatNumber(item))}</span>`,
      );
      return block(`<div class="cells cols-${Math.min(value.length, 4)}">${cells.join('')}</div>`);
    }
    if (attribute.ambiguous) return inline('<span class="ambiguous">mixed</span>');
    if (!attribute.readable) return inline('<span class="ambiguous">unreadable</span>');
    if (attribute.omitted) {
      // No value was read; each lane is still a target for typed entry.
      if (attribute.lanes <= 1) return inline('<span class="ambiguous">—</span>');
      const cells = Array.from(
        { length: attribute.lanes },
        (_, lane) => `<span class="cell" data-lane="${lane}" title="Component ${lane + 1}">—</span>`,
      );
      return block(`<div class="cells cols-${Math.min(attribute.lanes, 4)}">${cells.join('')}</div>`);
    }
    if (value === null) return inline('<span class="ambiguous">none</span>');
    if (typeof value === 'boolean') return inline(String(value));
    if (typeof value === 'number') {
      const text = exactText(value);
      return inline(
        text
          ? `<span title="${escapeHtml(text)}">${escapeHtml(formatNumber(value))}</span>`
          : escapeHtml(formatNumber(value)),
      );
    }
    if (typeof value === 'string') {
      return value.length <= INLINE_STRING_MAX
        ? inline(escapeHtml(value))
        : block(`<div class="attr-text">${escapeHtml(value)}</div>`);
    }
    if (typeof value === 'object' && !Array.isArray(value) && value.elided === true) {
      if (!Array.isArray(value.head) || typeof value.length !== 'number')
        return inline('<span class="ambiguous">invalid value</span>');
      // The host summarises oversized arrays rather than send millions of elements.
      return block(
        `<div class="attr-count"><span class="ambiguous">${value.length} values</span> — first ${value.head.length}</div>` +
          grid(value.head, 4),
      );
    }
    if (Array.isArray(value)) {
      // An array of tuples -- color3f[], point3f[]: each row is one colour (with a patch)
      // or one point. displayColor arrives this way, as [[r, g, b]].
      if (value.length && Array.isArray(value[0])) {
        if (!value.every((entry): entry is DataValue[] => Array.isArray(entry)))
          return inline('<span class="ambiguous">invalid value</span>');
        return block(tupleArray(value, attribute, type));
      }
      const cols = matrixColumns(value.length, type);
      if (cols) return block(grid(value, cols, 'matrix'));
      // 2- to 4-component values -- vectors, colours, quaternions, ranges -- get one
      // labelled cell each, so a reader sees X/Y/Z or R/G/B rather than counting commas.
      if (value.length >= 2 && value.length <= 4) {
        return block(labelledCells(value, attribute, type));
      }
      // A flat run that is really a few tuples -- extent is two float3 min/max corners --
      // reads as a labelled row per tuple rather than one long line.
      const rows = flatTupleRows(value, attribute);
      if (rows) return block(rows);
      // Otherwise a long plain array: a wrapped grid with a counted tail.
      const many = value.length % 4 === 0 ? 4 : value.length % 3 === 0 ? 3 : 4;
      const head = grid(value.slice(0, ARRAY_HEAD), many);
      const tail =
        value.length > ARRAY_HEAD
          ? `<div class="attr-count"><span class="ambiguous">+${value.length - ARRAY_HEAD} more</span></div>`
          : '';
      return block(head + tail);
    }
    return inline(escapeHtml(String(value)));
  }

  /** Render an array of tuples: colours as patches + R/G/B, points as X/Y/Z rows. */
  function tupleArray(value: DataValue[][], attribute: Attribute, type: string) {
    const name = String(attribute.name || '').toLowerCase();
    const width = value[0]!.length;
    const rows = value.slice(0, 8).map((tuple) => tuple.slice(0, 4));
    if (isColour(type, name) && width >= 3) {
      return tupleGrid(rows, { axis: ['R', 'G', 'B', 'A'].slice(0, width), colour: true });
    }
    const axis = ['X', 'Y', 'Z', 'W'].slice(0, Math.min(width, 4));
    const rowLabels =
      name.includes('extent') && rows.length === 2 ? ['min', 'max'] : rows.map((_, index) => String(index));
    const tail =
      value.length > rows.length
        ? `<div class="attr-count"><span class="ambiguous">+${value.length - rows.length} more</span></div>`
        : '';
    return tupleGrid(rows, { axis, rowLabels }) + tail;
  }

  /** A flat array that is a small number of same-width tuples (extent = 2x float3), or
   * null when it is not cleanly divisible into 2-6 tuples of 3 or 4. */
  function flatTupleRows(value: DataValue[], attribute: Attribute) {
    const name = String(attribute.name || '').toLowerCase();
    const width = value.length % 3 === 0 ? 3 : value.length % 4 === 0 ? 4 : null;
    if (!width) return null;
    const count = value.length / width;
    if (count < 2 || count > 6) return null;
    const rows = [];
    for (let index = 0; index < value.length; index += width) rows.push(value.slice(index, index + width));
    const axis = ['X', 'Y', 'Z', 'W'].slice(0, width);
    const rowLabels = name.includes('extent') && count === 2 ? ['min', 'max'] : rows.map((_, index) => String(index));
    return tupleGrid(rows, { axis, rowLabels });
  }

  /**
   * A framed table of tuples: an optional axis header (X/Y/Z or R/G/B), then one row per
   * tuple with a lead column that is either a colour patch or a row label.
   */
  function tupleGrid(
    rows: DataValue[][],
    { axis, rowLabels = null, colour = false }: { axis: string[]; rowLabels?: string[] | null; colour?: boolean },
  ) {
    const width = rows[0]!.length;
    const cols = 1 + width; // lead column (label or swatch) + one per component
    let html = `<div class="tuple-grid cols-${cols}">`;
    if (axis) {
      html += '<span class="thead"></span>'; // spacer over the lead column
      html += axis.map((label) => `<span class="thead">${label}</span>`).join('');
    }
    rows.forEach((tuple, index) => {
      html += colour ? swatchSvg(tuple) : `<span class="rlabel">${rowLabels ? rowLabels[index] : index}</span>`;
      html += tuple.map((component) => `<span class="cell">${escapeHtml(formatNumber(component))}</span>`).join('');
    });
    html += '</div>';
    return `<div class="value-cells">${html}</div>`;
  }

  function inline(html: string) {
    return { mode: 'inline', html: `<span class="attr-inline">${html}</span>` };
  }

  function block(html: string) {
    return { mode: 'block', html: `<div class="attr-block">${html}</div>` };
  }

  /** A grid of bare cells: `kind==='matrix'` gets the framed matrix styling.
   *
   * Column count travels as a class, not an inline `style="--cols"`: the page's CSP has no
   * `unsafe-inline` for styles, so an inline style attribute is dropped and the grid would
   * collapse to one column. The `.cols-N` rules live in the stylesheet where CSP allows
   * them. */
  function grid(values: DataValue[], cols: number, kind = 'array') {
    const cls = kind === 'matrix' ? 'grid matrix' : 'grid';
    return `<div class="${cls} cols-${cols}">${values.map((v, i) => cell(v, i)).join('')}</div>`;
  }

  /** A framed row of labelled cells (component name over value), with a colour swatch for
   * colour-typed values. */
  function labelledCells(values: DataValue[], attribute: Attribute, type: string) {
    const labels = componentLabels(attribute, type, values.length);
    const cells = values
      .map(
        (component, index) =>
          '<div class="vcell">' +
          `<span class="vlabel">${labels ? labels[index] : index}</span>` +
          `<span class="vnum" data-lane="${index}"${exact(component)}>` +
          `${escapeHtml(formatNumber(component))}</span></div>`,
      )
      .join('');
    const cols = Math.min(values.length, 4);
    return (
      `<div class="value-cells">${colourSwatch(values, attribute, type)}` +
      `<div class="cells cols-${cols}">${cells}</div></div>`
    );
  }

  /** Component labels for a 2-4 element value, or null when it has no meaningful axes. */
  function componentLabels(attribute: Attribute, type: string, length: number) {
    const name = String(attribute.name || '').toLowerCase();
    if (type.includes('quat')) return ['W', 'X', 'Y', 'Z'].slice(0, length);
    if (isColour(type, name)) return ['R', 'G', 'B', 'A'].slice(0, length);
    if (name.includes('clippingrange') || (length === 2 && name.includes('range'))) {
      return ['near', 'far'];
    }
    // Points, normals, vectors, and any bare float/double/int N read as X/Y/Z/W.
    return ['X', 'Y', 'Z', 'W'].slice(0, length);
  }

  function isColour(type: string, name: string) {
    return type.includes('color') || name.includes('color') || name.endsWith(':diffuse');
  }

  /** A colour patch for a colour-typed value, or '' otherwise. */
  function colourSwatch(values: DataValue[], attribute: Attribute, type: string) {
    const name = String(attribute.name || '').toLowerCase();
    if (!isColour(type, name) || values.length < 3) return '';
    return swatchSvg(values);
  }

  /** A tiny SVG colour patch for an ``[r, g, b]`` triple.
   *
   * SVG `fill` is a presentation *attribute*, not CSS, so it renders a per-value colour
   * without an inline `style` the CSP would drop -- the same reason the icons are SVG. */
  function swatchSvg(rgb: DataValue[]) {
    const byte = (component: DataValue | undefined) => Math.max(0, Math.min(255, Math.round(Number(component) * 255)));
    const fill = `rgb(${byte(rgb[0])},${byte(rgb[1])},${byte(rgb[2])})`;
    return (
      '<svg class="swatch" viewBox="0 0 16 16" width="16" height="16" aria-hidden="true">' +
      `<rect x="1" y="1" width="14" height="14" rx="3" fill="${fill}" stroke="rgba(255,255,255,.25)"/></svg>`
    );
  }

  /**
   * Columns to lay a value out as a matrix, or null when it is a vector/array.
   *
   * USD names the type (`matrix4d`, `matrix3d`), which is authoritative -- a 4-element
   * value is a 2x2 matrix or a vec4 depending on it. Falls back to a perfect square only
   * for 9 and 16, where a vector of that length is not a thing USD publishes.
   */
  function matrixColumns(length: number, type: string) {
    if (/matrix4/.test(type) || length === 16) return 4;
    if (/matrix3/.test(type) || length === 9) return 3;
    if (/matrix2/.test(type)) return 2;
    return null;
  }

  /** Attributes bucketed by their namespace prefix, which is how USD groups them. */
  function group(attributes: Attribute[]) {
    const groups = new Map<string, Attribute[]>();
    for (const attribute of attributes) {
      const prefix = attribute.name.startsWith('xformOp:')
        ? 'Authored transform'
        : attribute.group || (attribute.name.includes(':') ? attribute.name.split(':')[0]! : 'general');
      if (!groups.has(prefix)) groups.set(prefix, []);
      groups.get(prefix)!.push(attribute);
    }
    return groups;
  }

  /** A token with known values, as the same kind of dropdown the viewport toolbar uses.
   *
   * A real `<select>` at rest rather than a value that turns into one: the platform draws
   * the arrow, the keyboard already works, and it is the control this app uses everywhere
   * else a value comes from a fixed list. Sized to its content -- a dropdown is as wide as
   * the word in it, and forcing the value column's width onto it would leave `inherited`
   * swimming in a box built for numbers.
   */
  function choiceHtml(attribute: Attribute) {
    // A boolean the read left out is a choice of both values: toggling a value never read would always send true.
    const choices = String(attribute.value_type) === 'boolean' ? ['true', 'false'] : allowedTokens(attribute) || [];
    const options = choices
      .map((choice) => {
        const selected =
          !attribute.ambiguous && !attribute.omitted && String(attribute.value) === choice ? ' selected' : '';
        return `<option value="${escapeHtml(choice)}"${selected}>${escapeHtml(choice)}</option>`;
      })
      .join('');
    // Without a current value, no option is chosen, so choosing any of them is a change.
    const placeholder = attribute.ambiguous ? 'mixed' : attribute.omitted ? '—' : null;
    const unset = placeholder ? `<option value="" disabled selected>${placeholder}</option>` : '';
    return `<select class="attr-choice" data-lane="0">${unset}${options}</select>`;
  }

  function rowHtml(attribute: Attribute, selectionCount: number) {
    // Non-writable is shown, not hidden. A user who cannot see that localMatrix is
    // computed will keep trying to edit it. Inline SVG rather than an emoji, matching the
    // line-icon set the rest of the UI uses (icons.ts); these build innerHTML so they are
    // strings here rather than DOM nodes.
    const lock = attribute.writable
      ? ''
      : `<span class="mark lock" title="${escapeHtml(attribute.write_reason || 'not writable')}">${LOCK_SVG}</span>`;
    const sampled = attribute.time_sampled ? `<span class="mark sampled" title="time sampled">${CLOCK_SVG}</span>` : '';
    // The value is rendered exactly as it is when read-only -- no input, no field, no
    // spinners. What marks it editable is the cursor and what the gestures do; see
    // property-edit.ts. So `formatValue` is unconditional and the row simply declares
    // itself editable for the delegated handlers below.
    const edit = editorFor(attribute);
    // A chooser is a control at rest, not a value that becomes one: the platform draws
    // the arrow, so the row says it has options without anyone having to guess.
    // A boolean is a checkbox, drawn at rest rather than after a gesture. `true`/`false`
    // as text is a value you have to read; a box is a value you can see, and the row is
    // one click from changing it either way. Locked booleans get a disabled box rather
    // than falling back to text, so the column stays a column.
    const isBool =
      String(attribute.value_type) === 'boolean' &&
      !attribute.is_array &&
      attribute.readable !== false &&
      !attribute.omitted &&
      attribute.lanes === 1;
    const value = isBool
      ? {
          mode: 'inline',
          html:
            `<input type="checkbox" class="attr-check" data-lane="0"` +
            `${attribute.value && !attribute.ambiguous ? ' checked' : ''}${edit === 'toggle' ? '' : ' disabled'}` +
            `${attribute.ambiguous ? ' data-mixed="true" aria-checked="mixed"' : ''}` +
            ` title="${attribute.ambiguous ? 'mixed' : attribute.value ? 'true' : 'false'}">`,
        }
      : edit === 'choice' || (edit === 'toggle' && attribute.omitted && attribute.lanes === 1)
        ? { mode: 'inline', html: choiceHtml(attribute) }
        : formatValue(attribute, selectionCount);
    const editable =
      edit === null
        ? ''
        : ` data-edit-name="${escapeHtml(attribute.name)}" data-edit-kind="${edit}"` +
          (scrubbable(attribute) ? ' data-edit-scrub="1"' : '');
    // Scalars sit on the header line beside the name; matrices, vectors, long strings and
    // arrays get their own full-width line below, so they have room to lay out and wrap.
    return (
      `<div class="${rowClasses(attribute)}" data-attribute-name="${escapeHtml(attribute.name)}"${editable}>` +
      '<div class="attr-head">' +
      `<span class="attr-name" title="${escapeHtml(attribute.name)}">` +
      `${escapeHtml(attribute.display_name)}${lock}${sampled}</span>` +
      `<span class="attr-type" title="${escapeHtml(attribute.type_name)}">${escapeHtml(attribute.type_name)}</span>` +
      (value.mode === 'inline' ? value.html : '') +
      '</div>' +
      (value.mode === 'block' ? value.html : '') +
      '</div>'
    );
  }

  function renderAttributes(payload: PrimInspection) {
    const runState = state.get('sim')?.run_state;
    const attributes = payload.attributes;
    rawMatrixOpen = body.querySelector<HTMLDetailsElement>('[data-raw-transform]')?.open ?? rawMatrixOpen;
    attributeByName.clear();
    for (const attribute of attributes) {
      attributeByName.set(attribute.name, attribute);
    }
    if (!payload.valid) {
      body.innerHTML = '<p class="muted">this prim no longer resolves</p>';
      return;
    }
    if (!attributes.length && runState !== 'playing' && runState !== 'paused') {
      body.innerHTML = '<p class="muted">no attributes</p>';
      return;
    }
    const header =
      payload.paths.length === 1
        ? `<p class="hint mono">${escapeHtml(payload.paths[0])}</p>`
        : `<p class="hint">${payload.paths.length} prims — shared attributes, ` +
          '<span class="ambiguous">mixed</span> where they differ</p>';
    // Applied schemas are shown above the attributes: they say what the prim *is* in API
    // terms, which is the context for reading the rows below. For a multi-selection the
    // host reports the intersection, matching the shared-attribute rule.
    // Three states, not two: schemas applied, none applied, or the host cannot say.
    // Rendering the third as "no applied schemas" would assert something false, so it
    // draws nothing at all.
    const schemas = payload.schemas || [];
    const noSchemas = payload.paths.length > 1 ? 'no schemas common to the selection' : 'no applied schemas';
    let schemaBlock = '';
    if (schemas.length) {
      schemaBlock = `<div class="schemas">${schemas
        .map((name) => `<span class="schema-chip">${escapeHtml(name)}</span>`)
        .join('')}</div>`;
    } else if (payload.schemas_available) {
      schemaBlock = `<p class="hint muted-schemas">${noSchemas}</p>`;
    }
    // Explicit, never `.map(rowHtml)`: map passes the array INDEX as the second
    // argument, so row 1 onwards would each think a different number of prims
    // was selected.
    const groups = [...group(attributes).entries()].sort(([a], [b]) =>
      a === 'general' ? -1 : b === 'general' ? 1 : a.localeCompare(b),
    );
    body.innerHTML =
      header +
      (runState === 'playing' || runState === 'paused' ? simulationHtml(runState) : '') +
      schemaBlock +
      groups
        .map(([name, attributes]) => {
          const open = !collapsed.has(groupKey(name));
          return (
            `<section class="attr-group"><h3 data-group="${escapeHtml(name)}">` +
            `<span class="twisty">${open ? '▾' : '▸'}</span>${escapeHtml(name)}</h3>` +
            (open
              ? `<div class="attr-rows">${attributes.map((row) => rowHtml(row, payload.paths.length)).join('')}</div>`
              : '') +
            '</section>'
          );
        })
        .join('');
    syncCheckboxStates();
  }

  function syncCheckboxStates() {
    // The mixed appearance is a DOM property; parsing the row's HTML cannot set it.
    body.querySelectorAll<HTMLInputElement>('input.attr-check').forEach((input) => {
      input.indeterminate = input.dataset.mixed === 'true';
    });
  }

  function simulationHtml(runState: 'playing' | 'paused') {
    const open = !collapsed.has(groupKey('Simulation'));
    const rows = liveTransforms.filter((row) => row.name !== 'matrix');
    const matrix = liveTransforms.find((row) => row.name === 'matrix');
    return (
      '<section class="attr-group simulation-properties">' +
      '<h3 data-group="Simulation">' +
      `<span class="twisty">${open ? '▾' : '▸'}</span>Simulation` +
      `<span class="simulation-status" data-running="${runState === 'playing'}">${runState === 'playing' ? 'Live' : 'Paused'}</span></h3>` +
      (open
        ? '<div class="simulation-content"><div class="simulation-space">World space</div>' +
          rows
            .map(
              (row) =>
                `<div class="simulation-value" data-simulation-field="${row.name}">` +
                `<div class="simulation-label">${row.display_name}<span>${row.semantic}</span></div>` +
                `<div data-simulation-value="${row.name}">${simulationValueHtml(row)}</div>` +
                '</div>',
            )
            .join('') +
          (matrix
            ? `<details class="simulation-matrix" data-raw-transform${rawMatrixOpen ? ' open' : ''}><summary>Raw world matrix</summary>` +
              `<div data-simulation-value="matrix">${simulationValueHtml(matrix)}</div>` +
              '</details>'
            : '') +
          '</div>'
        : '') +
      '</section>'
    );
  }

  function simulationValueHtml(row: Attribute) {
    return row.readable ? formatValue(row).html : '<span class="simulation-unavailable">Unavailable</span>';
  }

  /** Polling must not replace headings or details controls under an in-progress click. */
  function refreshValues(payload: PrimInspection) {
    const values = new Map(liveTransforms.map((row) => [row.name, row]));
    body.querySelectorAll<HTMLElement>('[data-simulation-value]').forEach((element) => {
      const row = values.get(element.dataset.simulationValue ?? '');
      if (!row) return;
      const html = simulationValueHtml(row);
      if (element.innerHTML !== html) element.innerHTML = html;
    });
    const attributes = new Map(payload.attributes.map((row) => [row.name, row]));
    body.querySelectorAll<HTMLElement>('.attr[data-attribute-name]').forEach((element) => {
      const row = attributes.get(element.dataset.attributeName ?? '');
      if (!row) return;
      const template = document.createElement('template');
      template.innerHTML = rowHtml(row, payload.paths.length);
      const replacement = required(template.content.firstElementChild, 'property row');
      if (!element.isEqualNode(replacement)) element.replaceWith(replacement);
    });
    syncCheckboxStates();
  }

  function renderCapabilities(capabilities: PanelStateValues['capabilities']) {
    if (!capabilities) {
      body.innerHTML = '<p class="muted">not connected</p>';
      return;
    }
    const rows = [
      ['viewport source', capabilities.renderer ?? 'none'],
      ['streams', capabilities.streams.length || '0'],
      ['encodings', capabilities.encodings.join(', ') || 'none'],
      ['history', String(capabilities.history)],
      ['verbs', capabilities.verbs.join(', ')],
    ];
    body.innerHTML =
      '<p class="hint">Nothing selected — showing host capabilities.</p>' +
      `<dl>${rows.map(([k, v]) => `<dt>${k}</dt><dd>${escapeHtml(v)}</dd>`).join('')}</dl>`;
  }

  async function render() {
    if (disposed) return;
    cancelEdit();
    const paths = selection.get();
    inspectionPayload = null;
    inspectionTime = null;
    liveTransforms = transformRows(paths);
    errors.clearError('inspection');
    const { ticket, show } = renderRequest(paths, () => ++request);
    if (!state.get('session')) {
      body.innerHTML = '<p class="muted">not connected</p>';
      return;
    }
    if (show === 'capabilities') {
      renderCapabilities(state.get('capabilities'));
      return;
    }
    try {
      const payload = await properties.inspect(paths, { signal: readSignal });
      if (disposed || ticket !== request) return;
      // Live refresh mutates rows; providers may share their metadata snapshot across panels.
      inspectionPayload = { ...payload, attributes: payload.attributes.map((row) => ({ ...row })) };
      refreshInspection = true;
      renderAttributes(inspectionPayload);
      errors.clearError('prim');
    } catch (error) {
      if (disposed || ticket !== request) return;
      errors.fail('prim', error);
      body.innerHTML = '<p class="muted">could not read this prim</p>';
    }
  }

  // -- editing ---------------------------------------------------------------
  //
  // Two gestures, no chrome: double-click to type a value, middle-drag to scrub a number.
  // Both are delegated, so a re-render never leaves a stale listener behind, and both read
  // which component was touched from the `data-lane` the value elements carry.

  /** The row and lane an event landed on, or null when it was not on an editable value. */
  function target(event: Event): EditTarget | null {
    if (disposed) return null;
    const attr = (event.target as Element).closest<HTMLElement>('.attr.editable[data-edit-name]');
    if (!attr) return null;
    const paths = selection.get();
    const inspected = inspectionPayload;
    const sim = state.get('sim');
    if (
      !sim ||
      !paths.length ||
      !inspected ||
      paths.some((path, i) => path !== inspected.paths[i]) ||
      paths.length !== inspected.paths.length
    )
      return null;
    const row = attributeByName.get(required(attr.dataset.editName, 'editable attribute name'));
    if (!row) return null;
    const held = (event.target as Element).closest<HTMLElement>('[data-lane]');
    const element = held || attr.querySelector<HTMLElement>('.attr-inline');
    if (!element) return null; // A vector label has no editable lane.
    return {
      attr,
      row,
      context: { paths: [...paths], generation: sim.generation, ticket: request },
      lane: held ? Number(held.dataset.lane) || 0 : 0,
      element,
    };
  }

  async function write(row: Attribute, context: EditContext, lane: number, value: DataValue) {
    if (disposed || context.ticket !== request || context.generation !== state.get('sim')?.generation) return;
    const connection = connectionReads;
    try {
      await properties.write(
        context.paths,
        row.name,
        { kind: 'set_component', component: lane, value },
        context.generation,
      );
      if (disposed || connection !== connectionReads) return;
      errors.clearError('property');
    } catch (error) {
      if (disposed || connection !== connectionReads) return;
      errors.report('property', `${row.name}: ${writeFailureText(error)}`);
    }
    // Re-read either way rather than trust the echo: the Stage may have clamped or
    // composed the value, and showing what we sent would hide that.
    render();
  }

  listen('change', (event) => {
    const control = (event.target as Element).closest<HTMLInputElement | HTMLSelectElement>(
      'input.attr-check, select.attr-choice',
    );
    if (!control) return;
    const found = target(event);
    if (!found) return;
    const value =
      'checked' in control
        ? control.checked
        : String(found.row.value_type) === 'boolean'
          ? control.value === 'true'
          : control.value;
    write(found.row, found.context, found.lane, value);
  });

  listen('dblclick', (event) => {
    const found = target(event);
    if (!found || !found.element) return;
    // The checkbox and the dropdown are controls in their own right; they handle their
    // own input and must not also be treated as a value to open an editor over.
    if ((event.target as Element).closest<HTMLInputElement | HTMLSelectElement>('input.attr-check, select.attr-choice'))
      return;
    if (found.attr.dataset.editKind === 'toggle' && found.row.omitted) return; // its chooser sets either value
    if (found.attr.dataset.editKind === 'toggle') {
      // Two values: typing one would be slower than the gesture that sets it.
      write(found.row, found.context, found.lane, toggledValue(found.row, found.lane));
      return;
    }
    beginTyping(found);
  });

  /** Swap one value for an input that looks like it, until Enter, Escape or blur.
   *
   * Only free values come here now. A token with known values is a `<select>` drawn at
   * rest by `choiceHtml`, and a boolean is a checkbox, so neither needs opening.
   */
  function beginTyping(found: EditTarget) {
    const { element, row, lane, context } = found;
    if (element.querySelector('input')) return; // already editing
    cancelEdit();
    const before = element.textContent;
    const input = document.createElement('input');
    input.type = 'text'; // never `number`: no spinner arrows
    input.className = 'attr-typing';
    input.value = mixedLane(row, lane) ? '' : String(laneValue(row, lane) ?? '');
    input.placeholder = mixedLane(row, lane) ? 'mixed' : '';
    let changed = false;
    const change = () => {
      changed = true;
    };
    element.textContent = '';
    element.appendChild(input);
    input.focus();
    input.select();

    let settled = false;
    const finish = () => {
      settled = true;
      input.removeEventListener('input', change);
      input.removeEventListener('keydown', keydown);
      input.removeEventListener('blur', commit);
      if (cancelEdit === cancel) cancelEdit = () => {};
    };
    const cancel = () => {
      if (settled) return;
      finish();
      element.textContent = before;
    };
    const commit = () => {
      if (settled || disposed) return;
      finish();
      if (!changed) {
        element.textContent = before;
        return;
      }
      const parsed = parseTyped(row, input.value);
      if ('error' in parsed) {
        errors.report('property', `${row.name}: ${parsed.error}`);
        element.textContent = before;
        return;
      }
      write(row, context, lane, parsed.value);
    };
    const keydown = (event: KeyboardEvent) => {
      if (event.key === 'Enter') {
        event.preventDefault();
        commit();
      } else if (event.key === 'Escape') {
        event.preventDefault();
        cancel();
      }
    };
    cancelEdit = cancel;
    input.addEventListener('input', change);
    input.addEventListener('keydown', keydown);
    input.addEventListener('blur', commit);
  }

  // Drag to scrub, with the LEFT button. `preventDefault` matters: without it the press
  // begins a text selection and the drag paints the pane blue instead of moving a number.
  //
  // The threshold in scrubOffset is what makes this safe on the left button, which is also
  // how you click and how you begin a double-click. Nothing is written until the press has
  // travelled far enough to be a drag, so a click still selects and a double-click still
  // opens the editor.
  listen('pointerdown', (event) => {
    if (event.button !== 0) return;
    const found = target(event);
    if (!found || !found.attr.dataset.editScrub || !found.element) return;
    cancelEdit();
    event.preventDefault();
    const base = Number(laneValue(found.row, found.lane));
    if (!Number.isFinite(base)) return;
    const startX = event.clientX;
    const before = found.element.textContent;
    let latest = base;
    //: Only set once the press has passed the threshold. Until then this is a click, and
    //: releasing must not write -- nor add the scrubbing highlight to a row being clicked.
    let scrubbing = false;
    let finished = false;
    found.element.setPointerCapture(event.pointerId);

    const move = (moved: PointerEvent) => {
      const travelled = scrubOffset(moved.clientX - startX);
      if (travelled === 0 && latest === base) return; // still a click, not a drag
      if (!scrubbing) found.attr.classList.add('scrubbing');
      scrubbing = true;
      latest = scrubValue(base, travelled, found.row, moved);
      // Shown live, written once. A transaction per pixel would commit hundreds of Stage
      // edits for one gesture; the value on screen is what will be written on release.
      found.element.textContent = formatNumber(latest);
    };
    const done = (committed: boolean) => {
      if (finished) return;
      finished = true;
      found.element.removeEventListener('pointermove', move);
      found.element.removeEventListener('pointerup', up);
      found.element.removeEventListener('pointercancel', abort);
      found.element.removeEventListener('lostpointercapture', abort);
      window?.removeEventListener('blur', abort);
      if (cancelEdit === abort) cancelEdit = () => {};
      if (found.element.hasPointerCapture(event.pointerId)) found.element.releasePointerCapture(event.pointerId);
      found.attr.classList.remove('scrubbing');
      if (committed && scrubbing && latest !== base) write(found.row, found.context, found.lane, latest);
      else if (scrubbing) found.element.textContent = before;
    };
    const abort = () => done(false);
    // Named, because `done` removes it by reference: an inline arrow was added and never
    // removed, so every plain click on a scrubbable value left another live listener --
    // and its closure -- on that cell.
    const up = () => done(true);
    cancelEdit = abort;
    found.element.addEventListener('pointermove', move);
    found.element.addEventListener('pointerup', up);
    found.element.addEventListener('pointercancel', abort);
    found.element.addEventListener('lostpointercapture', abort);
    window?.addEventListener('blur', abort);
  });

  listen('click', (event) => {
    if (disposed) return;
    const heading = (event.target as Element).closest<HTMLElement>('h3[data-group]');
    if (!heading) return;
    const key = groupKey(required(heading.dataset.group, 'property group'));
    if (collapsed.has(key)) collapsed.delete(key);
    else collapsed.add(key);
    if (inspectionPayload) renderAttributes(inspectionPayload);
    else render();
  });

  async function inspect() {
    const payload = inspectionPayload,
      sim = state.get('sim');
    if (
      disposed ||
      inspecting ||
      !payload?.valid ||
      !sim ||
      sim.run_state === 'stopped' ||
      !properties.isConnected() ||
      document.hidden ||
      !body.isConnected ||
      !body.getClientRects().length
    )
      return;
    if (payload.paths.length > 32) return;
    inspecting = true;
    const connection = connectionReads;
    const ticket = request,
      generation = sim.generation;
    const refresh = refreshInspection || sim.run_state === 'paused';
    refreshInspection = false;
    try {
      const names = payload.attributes
        .filter((row) => row.readable && !row.is_array)
        .map((row) => row.name)
        .slice(0, 256);
      const snapshot = await properties.inspectLive(payload.paths, names, generation, refresh, { signal: readSignal });
      if (disposed || ticket !== request || generation !== state.get('sim')?.generation) return;
      if (snapshot.state === 'error') {
        errors.report('inspection', `Inspection unavailable: ${snapshot.message}`);
        refreshInspection = true;
        return;
      }
      if (snapshot.state !== 'ready' || snapshot.generation !== generation || inspectionTime === snapshot.time_ns)
        return;
      const transforms = transformRows(payload.paths, snapshot.objects);
      let changed = JSON.stringify(transforms) !== JSON.stringify(liveTransforms);
      liveTransforms = transforms;
      for (const row of payload.attributes) {
        // Arrays are excluded from periodic inspection requests.
        if (row.is_array) continue;
        const values = payload.paths.map((path) => snapshot.objects[path]?.values?.[row.name]);
        if (values.some((value) => value === undefined)) continue;
        const shared = sharedValues(values, row.lanes);
        changed ||=
          JSON.stringify(row.value) !== JSON.stringify(shared.value) ||
          row.readable !== shared.readable ||
          row.ambiguous !== shared.ambiguous ||
          JSON.stringify(row.mixed_lanes) !== JSON.stringify(shared.mixed_lanes);
        // A live value for every selected prim replaces the read's omission.
        changed ||= row.omitted === true;
        Object.assign(row, shared, { omitted: false });
      }
      // Preserve an active edit while inspection refreshes the runtime values.
      if (changed && !body.querySelector('.attr-typing, .scrubbing')) refreshValues(payload);
      inspectionTime = snapshot.time_ns;
      errors.clearError('inspection');
    } catch (error) {
      if (!disposed && ticket === request && generation === state.get('sim')?.generation) {
        errors.fail('inspection', error);
      }
    } finally {
      if (connection === connectionReads) inspecting = false;
    }
  }
  // Metadata loads on selection; only participant snapshots are sampled at 10 Hz.
  const inspectionTimer = setInterval(() => {
    if (!disposed && isVisible()) inspect();
  }, 100);
  const dispose = () => {
    if (disposed) return;
    disposed = true;
    request++;
    lifetime.abort();
    clearInterval(inspectionTimer);
    cancelEdit();
    for (const cleanup of cleanups) cleanup();
    externalSignal?.removeEventListener('abort', dispose);
  };
  externalSignal?.addEventListener('abort', dispose, { once: true });

  try {
    let sessionId = state.get('session')?.session_id ?? null;
    subscribeState('session', (session) => {
      const nextSession = session?.session_id ?? null;
      if (nextSession === sessionId) return;
      sessionId = nextSession;
      // A new connection may have the same paths and simulation generation.
      // Cancel its predecessor's reads and gestures before accepting new metadata.
      connectionReads.abort();
      connectionReads = new AbortController();
      readSignal = AbortSignal.any([signal, connectionReads.signal]);
      inspecting = false;
      cancelEdit();
      attributeByName.clear();
      body.innerHTML = '<p class="muted">loading properties...</p>';
      render();
    });
    subscribeState('capabilities', () => {
      if (!selection.get().length) render();
    });
    let inspectionContext = '';
    subscribeState('sim', (sim) => {
      // Stop advances the generation before the replacement world is open, so a read then
      // fails; re-read once loading ends, or that error outlives the reset.
      const context = `${sim?.generation}:${sim?.run_state}:${sim?.scene.loading}`;
      if (context !== inspectionContext) {
        inspectionContext = context;
        render();
      }
    });
    subscribeSelection(render);
  } catch (error) {
    dispose();
    throw error;
  }
  return dispose;
}
