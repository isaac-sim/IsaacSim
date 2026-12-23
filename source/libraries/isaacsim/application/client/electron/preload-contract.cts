// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { IpcRenderer } from 'electron';
import type { HostBridge } from '../renderer/desktop-contracts.js';

const HOST_BRIDGE_METHODS = Object.freeze([
  'menus',
  'runMenuCommand',
  'url',
  'token',
  'status',
  'onStatus',
  'onMenuCommand',
  'reportViewports',
  'reportAuthoring',
  'gpuOpen',
  'gpuFrame',
  'gpuClose',
] as const satisfies readonly (keyof HostBridge)[]);

/** Build the complete renderer-visible bridge over Electron's IPC renderer. */
function createHostBridge(ipcRenderer: Pick<IpcRenderer, 'invoke' | 'on' | 'removeListener' | 'send'>): HostBridge {
  return {
    menus: () => ipcRenderer.invoke('menu:list'),
    runMenuCommand: (id) => ipcRenderer.invoke('menu:run', id),
    /** Base URL of the supervised host, e.g. "http://127.0.0.1:8214". */
    url: () => ipcRenderer.invoke('host:url'),

    /** The host's launch token, which /connect needs for the authoring role; null when there is none. */
    token: () => ipcRenderer.invoke('host:token'),

    /** Current supervision state: 'starting' | 'ready' | 'stopped' | 'failed'. */
    status: () => ipcRenderer.invoke('host:status'),

    /** Subscribe to supervision changes. Returns an unsubscribe function. */
    onStatus: (callback) => {
      const listener = (
        _event: Electron.IpcRendererEvent,
        payload: Parameters<Parameters<HostBridge['onStatus']>[0]>[0],
      ) => callback(payload);
      ipcRenderer.on('host:status-changed', listener);
      return () => ipcRenderer.removeListener('host:status-changed', listener);
    },

    /** Subscribe to menu-driven commands (File -> Open Scene…, Viewport -> New Viewport). */
    onMenuCommand: (callback) => {
      const listener = (_event: Electron.IpcRendererEvent, verb: string) => callback(verb);
      ipcRenderer.on('menu:command', listener);
      return () => ipcRenderer.removeListener('menu:command', listener);
    },

    /**
     * Tell the main process whether another viewport can be opened.
     *
     * One way, and data only: the page sends a boolean and a short reason, and gets
     * nothing back. That is what makes it a safe addition to a surface whose rule is
     * "no filesystem, no child_process, no arbitrary IPC" -- those are about what the
     * PAGE can reach, and this grants it nothing it did not already have.
     *
     * The page reports current host/factory availability to keep the native and browser
     * menus consistent. Hidden panes retain their allocated resources.
     */
    reportViewports: (canOpen, reason) => ipcRenderer.send('viewport:capacity', Boolean(canOpen), String(reason ?? '')),
    reportAuthoring: (canSave) => ipcRenderer.send('authoring:export', Boolean(canSave)),
    gpuOpen: (view, session) => ipcRenderer.invoke('gpu:open', view, session),
    gpuFrame: (view, lease) => ipcRenderer.invoke('gpu:frame', view, lease),
    gpuClose: (view, lease) => ipcRenderer.invoke('gpu:close', view, lease),
  };
}

export { HOST_BRIDGE_METHODS, createHostBridge };
