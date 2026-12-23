// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The pointer bookkeeping every drag handle in this app shares.
//
// This file used to also wire three specific splitters -- the side column, the content
// browser, the property pane -- against a fixed two-column skeleton. That skeleton is
// gone: dock-view.ts builds the containers now, from a tree the user can rearrange, and it
// creates its own handles as it goes. What is left here is the part that was always
// general, and it has three callers: the dock's splitters, the splitter between viewports
// in panes/viewports.ts, and the one inside the content browser in panes/content.ts.

/**
 * Turn an element into a drag handle.
 *
 * The pointer bookkeeping is the same wherever a splitter appears -- capture so a drag
 * that leaves the handle keeps steering it, a body class so the resize cursor survives
 * crossing other elements, and teardown on release or cancel -- while what a drag *means*
 * differs (writing a grid template, trading flex-grow between neighbours). So the
 * bookkeeping lives here once and callers supply only the meaning.
 *
 * @param handle element to drag
 * @param axis 'x' | 'y'
 * @param onStart () => state captured at grab time
 * @param onMove (state, delta) => void, delta in pixels along `axis`
 * @param onEnd () => void, once per drag, on release OR cancel
 */
export function dragHandle<S>(
  handle: HTMLElement | null,
  {
    axis,
    onStart,
    onMove,
    onEnd = null,
  }: { axis: 'x' | 'y'; onStart(): S; onMove(state: S, delta: number): void; onEnd?: (() => void) | null },
) {
  if (!handle) return;
  const bodyClass = axis === 'x' ? 'col' : 'row';
  handle.addEventListener('pointerdown', (event) => {
    event.preventDefault();
    const start = onStart();
    const origin = axis === 'x' ? event.clientX : event.clientY;
    handle.setPointerCapture(event.pointerId);
    handle.classList.add('dragging');
    document.body.classList.add('resizing', bodyClass);

    const move = (event2: PointerEvent) => {
      const now = axis === 'x' ? event2.clientX : event2.clientY;
      onMove(start, now - origin);
    };
    const end = () => {
      handle.removeEventListener('pointermove', move);
      handle.classList.remove('dragging');
      document.body.classList.remove('resizing', bodyClass);
      //: Committing here rather than per move: a drag is hundreds of pointermove events,
      //: and what they write is cheap while what a commit does is not. Cancel counts as
      //: an end because the state it leaves behind is the one on screen.
      if (onEnd) onEnd();
    };
    handle.addEventListener('pointermove', move);
    handle.addEventListener('pointerup', end, { once: true });
    handle.addEventListener('pointercancel', end, { once: true });
  });
}
