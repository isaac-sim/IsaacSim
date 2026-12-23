// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { startViewer } from '@isaacsim/application/renderer';

await startViewer({ panels: [{
  id: 'controls', title: 'Controls', singleton: true,
  mount(container, { api, signal, isVisible }) {
    container.innerHTML = `
      <h2>Controls</h2>
      <fieldset disabled>
        <button type="button" data-action="increment">Increment</button>
        <button type="button" data-action="reset">Reset</button>
        <button type="button" data-action="hello">Say hello</button>
      </fieldset>
      <output aria-live="polite"></output>
      <p role="alert"></p>`;
    Object.assign(container.style, { padding: '16px', display: 'grid', alignContent: 'start', gap: '12px' });
    const buttons = container.querySelector('fieldset');
    Object.assign(buttons.style, { border: '0', margin: '0', padding: '0', display: 'grid', gap: '8px' });
    const output = container.querySelector('output');
    const error = container.querySelector('[role="alert"]');
    let timer;
    let busy = false;
    let ready = false;
    const request = (path, options = {}) => api.request(
      `/example/${path}?session=${encodeURIComponent(api.session())}`, { ...options, signal },
    );
    const failures = { action: '', poll: '' };
    const report = (source, message = '') => {
      if (signal.aborted) return;
      failures[source] = message;
      error.textContent = failures.action || failures.poll;
    };
    for (const button of buttons.querySelectorAll('button')) button.addEventListener('click', async () => {
      if (busy || !api.session() || !isVisible()) return;
      busy = true;
      buttons.disabled = true;
      try {
        await request('action', { method: 'POST', body: JSON.stringify({ action: button.dataset.action }) });
        report('action');
      } catch (failure) { report('action', failure.message); }
      finally {
        busy = false;
        if (!signal.aborted) buttons.disabled = !ready || !api.session();
      }
    }, { signal });
    const refresh = async () => {
      try {
        if (!isVisible()) return;
        buttons.disabled = busy || !ready || !api.session();
        if (!api.session()) return;
        const state = await request('state');
        if (signal.aborted) return;
        output.textContent = state.message;
        ready = true;
        report('poll');
        buttons.disabled = busy;
      } catch (failure) {
        ready = false;
        buttons.disabled = true;
        report('poll', failure.message);
      } finally { if (!signal.aborted) timer = setTimeout(refresh, 250); }
    };
    void refresh();
    return () => clearTimeout(timer);
  },
}] });
