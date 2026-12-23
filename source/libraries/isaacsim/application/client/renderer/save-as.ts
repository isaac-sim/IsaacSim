// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import type { DirectoryListing } from './api-contracts.js';
import { required } from './dom.js';
import { errorMessage } from './errors.js';

import * as api from './api.js';
import { baseName, dirNameOf } from './panes/content.js';

/** Pick a new USD destination on the simulation host in either browser or Electron. */
export function showSaveAs(scene: string, save: (path: string) => Promise<void>) {
  const dialog = document.createElement('dialog');
  dialog.className = 'save-as-dialog';
  dialog.setAttribute('aria-label', 'Save As');
  dialog.innerHTML = `
    <form class="save-as-form">
      <h2>Save As</h2>
      <label>Folder on simulation host<input name="folder" required></label>
      <div class="save-as-navigation"><button type="button" data-action="up">Up</button>
        <button type="button" data-action="browse">Open folder</button></div>
      <select class="save-as-files" size="8" aria-label="Files and folders"></select>
      <label>File name<input name="filename" required></label>
      <p class="save-as-error" role="alert"></p>
      <div class="dialog-actions"><button type="button" data-action="cancel">Cancel</button>
        <button type="submit">Save</button></div>
    </form>`;
  const form = required(dialog.querySelector('form'), 'Save As form');
  const folder = required(form.querySelector<HTMLInputElement>('[name=folder]'), 'Save As folder');
  const filename = required(form.querySelector<HTMLInputElement>('[name=filename]'), 'Save As filename');
  const files = required(dialog.querySelector('select'), 'Save As file list');
  const error = required(dialog.querySelector<HTMLElement>('[role="alert"]'), 'Save As error display');
  const submit = required(dialog.querySelector<HTMLButtonElement>('[type="submit"]'), 'Save As submit');
  const up = required(dialog.querySelector<HTMLButtonElement>('[data-action="up"]'), 'Save As parent');
  const browse = required(dialog.querySelector<HTMLButtonElement>('[data-action="browse"]'), 'Save As browse');
  const cancel = required(dialog.querySelector<HTMLButtonElement>('[data-action="cancel"]'), 'Save As cancel');
  let current: DirectoryListing | null = null;
  let loading = false,
    saving = false;
  folder.value = dirNameOf(scene) || '';
  const name = baseName(scene) || 'scene.usda';
  filename.value = name.replace(/\.(usd|usda|usdc)$/i, '-edited.$1');
  const join = (directory: string, leaf: string) => `${directory.replace(/[\\/]$/, '')}/${leaf}`;
  function update() {
    submit.disabled = saving || loading || !current || folder.value !== current.path;
    up.disabled = saving || loading || !current?.parent;
    browse.disabled = saving || loading;
    folder.disabled = filename.disabled = files.disabled = saving || loading;
    cancel.disabled = saving;
  }
  async function load(path: string) {
    if (loading || saving) return;
    loading = true;
    error.textContent = '';
    update();
    try {
      current = await api.browse(path);
      folder.value = current.path;
      files.replaceChildren();
      for (const entry of current.entries) {
        const option = document.createElement('option');
        option.value = entry.name;
        option.dataset.directory = String(entry.is_dir);
        option.textContent = entry.is_dir ? `${entry.name}/` : entry.name;
        files.append(option);
      }
    } catch (cause) {
      current = null;
      error.textContent = errorMessage(cause);
    } finally {
      loading = false;
      update();
    }
  }
  folder.addEventListener('input', update);
  folder.addEventListener('keydown', (event) => {
    if (event.key === 'Enter') {
      event.preventDefault();
      void load(folder.value);
    }
  });
  browse.addEventListener('click', () => void load(folder.value));
  up.addEventListener('click', () => void load(required(current?.parent, 'parent folder')));
  files.addEventListener('change', () => {
    if (files.selectedOptions[0]?.dataset.directory === 'false') filename.value = files.value;
  });
  function openSelected() {
    if (files.selectedOptions[0]?.dataset.directory === 'true')
      void load(join(required(current, 'current folder').path, files.value));
  }
  files.addEventListener('dblclick', openSelected);
  files.addEventListener('keydown', (event) => {
    if (event.key === 'Enter') {
      event.preventDefault();
      openSelected();
    }
  });
  cancel.addEventListener('click', () => dialog.close());
  dialog.addEventListener('cancel', (event) => {
    if (saving) event.preventDefault();
  });
  dialog.addEventListener('close', () => dialog.remove());
  form.addEventListener('submit', async (event) => {
    event.preventDefault();
    if (submit.disabled) return;
    const name = filename.value.trim();
    if (!/\.(usd|usda|usdc)$/i.test(name) || /[\\/]/.test(name)) {
      error.textContent = 'Enter a file name ending in .usd, .usda, or .usdc.';
      return;
    }
    saving = true;
    error.textContent = '';
    update();
    try {
      await save(join(required(current, 'current folder').path, name));
      dialog.close();
    } catch (cause) {
      error.textContent = errorMessage(cause);
    } finally {
      saving = false;
      update();
    }
  });
  document.body.append(dialog);
  dialog.showModal();
  void load(folder.value);
  return dialog;
}
