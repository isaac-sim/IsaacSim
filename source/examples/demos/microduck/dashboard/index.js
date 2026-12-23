// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import { startViewer } from '@isaacsim/application/renderer';

await startViewer({
  panels: [
    {
      id: 'navigation',
      title: 'Navigation',
      singleton: true,
      mount(container, { api, signal, isVisible }) {
        container.innerHTML = `
      <h2>Navigation</h2>
      <p>Click the floor or press a goal.</p>
      <fieldset disabled><div class="goals"></div><button type="button" data-action="restart">Restart robot</button></fieldset>
      <output aria-live="polite"></output>
      <p role="alert"></p>`;
        Object.assign(container.style, { padding: '16px', display: 'grid', alignContent: 'start', gap: '12px' });
        const buttons = container.querySelector('fieldset');
        Object.assign(buttons.style, { border: '0', margin: '0', padding: '0', display: 'grid', gap: '8px' });
        const goalButtons = container.querySelector('.goals');
        Object.assign(goalButtons.style, { display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '8px' });
        const output = container.querySelector('output');
        output.style.whiteSpace = 'pre-line';
        const error = container.querySelector('[role="alert"]');
        const request = (path, options = {}) =>
          api.request(`/navigation/${path}?session=${encodeURIComponent(api.session())}`, { ...options, signal });
        const send = async (body) => {
          try {
            await request('request', { method: 'POST', body: JSON.stringify(body) });
            error.textContent = '';
          } catch (failure) {
            if (!signal.aborted) error.textContent = failure.message;
          }
        };
        buttons
          .querySelector('[data-action="restart"]')
          .addEventListener('click', () => void send({ action: 'restart' }), { signal });
        let timer;
        const refresh = async () => {
          try {
            if (!isVisible() || !api.session()) return;
            const state = await request('state');
            if (signal.aborted) return;
            if (!goalButtons.childElementCount) {
              for (const name of Object.keys(state.goals)) {
                const button = document.createElement('button');
                button.type = 'button';
                button.textContent = name;
                button.addEventListener('click', () => void send({ goal: name }), { signal });
                goalButtons.append(button);
              }
            }
            if (buttons.disabled) error.textContent = '';
            buttons.disabled = false;
            output.textContent = [
              `Goal: ${state.goal_name ?? 'none'}`,
              `Mode: ${state.mode ?? '-'}${state.notice ? ` (${state.notice})` : ''}`,
              `Reached: ${state.reached ?? 0}   Restarts: ${state.restarts ?? 0}`,
            ].join('\n');
          } catch (failure) {
            buttons.disabled = true;
            if (!signal.aborted) error.textContent = failure.message;
          } finally {
            if (!signal.aborted) timer = setTimeout(refresh, 250);
          }
        };
        void refresh();
        return () => clearTimeout(timer);
      },
    },
  ],
});
