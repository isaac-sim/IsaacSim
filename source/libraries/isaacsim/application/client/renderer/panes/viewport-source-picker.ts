// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { element } from '../dom.js';

import * as state from './../state.js';

/** Choose a registered source from the viewport menu without occupying toolbar space. */
export function mount(root: Document, { onOpen }: { onOpen(id: string): boolean }) {
  const dialog = element<HTMLDialogElement>(root, 'viewport-source-dialog');
  const picker = element<HTMLSelectElement>(root, 'viewport-source');
  const submit = element<HTMLButtonElement>(root, 'viewport-source-open');
  const form = element<HTMLFormElement>(root, 'viewport-source-form');
  const cancel = element<HTMLButtonElement>(root, 'viewport-source-cancel');

  state.subscribe('capabilities', (capabilities) => {
    const previous = picker.value;
    const sources = capabilities?.viewport_sources ?? [];
    picker.replaceChildren();
    for (const source of sources) {
      const option = root.createElement('option');
      option.value = source.id;
      option.textContent = source.label;
      picker.append(option);
    }
    if (sources.some((source) => source.id === previous)) picker.value = previous;
    if (!sources.length) {
      const option = root.createElement('option');
      option.textContent = 'No viewport sources available';
      option.value = '';
      picker.append(option);
    }
    picker.disabled = submit.disabled = sources.length === 0;
  });

  form.addEventListener('submit', (event) => {
    event.preventDefault();
    if (picker.value && onOpen(picker.value)) dialog.close();
  });
  cancel.addEventListener('click', () => dialog.close());

  return {
    open() {
      if (!dialog.open) dialog.showModal();
    },
  };
}
