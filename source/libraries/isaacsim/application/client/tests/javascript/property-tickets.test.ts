// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Which /prim reply is allowed to paint the property pane.
//
// The pane reads on selection, and a read is a round trip. Only the newest may paint, or a
// slow reply for a prim the user has moved on from overwrites the pane. The bug these pin
// is narrower and easier to miss: the ticket was taken AFTER the early return for an empty
// selection, so clearing the selection did not invalidate anything. The in-flight reply
// was still current when it landed, and it repainted the pane the user had just cleared.

import { test } from 'node:test';
import assert from 'node:assert/strict';

import { renderRequest } from '../../dist/renderer/panes/property.js';

/** A ticket counter shaped like the pane's own. */
function counter() {
  let issued = 0;
  return {
    issue: () => ++issued,
    get issued() {
      return issued;
    },
  };
}

test('a selection asks for attributes and takes a ticket', () => {
  const tickets = counter();
  const plan = renderRequest(['/World/Cube'], tickets.issue);
  assert.equal(plan.show, 'attributes');
  assert.equal(plan.ticket, 1);
});

test('an empty selection shows capabilities', () => {
  assert.equal(renderRequest([], counter().issue).show, 'capabilities');
});

test('clearing the selection still takes a ticket', () => {
  // The defect, stated directly. No request is made for an empty selection, but one must
  // still be INVALIDATED -- the reply already in flight has to be told it is stale.
  const tickets = counter();
  renderRequest([], tickets.issue);
  assert.equal(tickets.issued, 1, 'clearing must invalidate work in flight');
});

test('a reply issued before a clear is no longer current after it', () => {
  // The sequence that used to repaint a cleared pane: select, request goes out, clear,
  // reply lands. The pane compares the reply's ticket against the newest one.
  const tickets = counter();
  const selected = renderRequest(['/World/Cube'], tickets.issue);
  const cleared = renderRequest([], tickets.issue);
  assert.notEqual(selected.ticket, cleared.ticket);
  assert.equal(cleared.ticket, tickets.issued, 'the clear owns the pane now');
});

test('every pass takes exactly one ticket, whatever it shows', () => {
  const tickets = counter();
  renderRequest(['/a'], tickets.issue);
  renderRequest([], tickets.issue);
  renderRequest(['/b', '/c'], tickets.issue);
  assert.equal(tickets.issued, 3);
});
