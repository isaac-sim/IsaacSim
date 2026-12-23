// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Integration tests inspect framework internals. Keep that repository dependency here;
// application code consumes only the public @isaacsim/application SDK entry points.
export { present } from '../../../../../libraries/isaacsim/application/client/tests/helpers/assertions.ts';
export {
  renderer,
  renderVar,
} from '../../../../../libraries/isaacsim/application/client/tests/helpers/host-fixtures.ts';
export {
  normalizeAppManifest,
  BUILTIN_COMMANDS,
} from '../../../../../libraries/isaacsim/application/client/dist/renderer/app.js';
export {
  normalizeManifest,
  menuTemplate,
} from '../../../../../libraries/isaacsim/application/client/dist/electron/app-manifest.cjs';
export { hostArgs } from '../../../../../libraries/isaacsim/application/client/dist/electron/host-args.cjs';
export { itemsFor } from '../../../../../libraries/isaacsim/application/client/dist/renderer/panes/menubar.js';
export { describeViewportTransport } from '../../../../../libraries/isaacsim/application/client/dist/renderer/panes/statusbar.js';
export { transform } from '../../../../../libraries/isaacsim/application/client/dist/renderer/frame-protocol.js';
export type { MenuDefinition } from '../../../../../libraries/isaacsim/application/client/dist/renderer/contracts.js';
export type {
  Capture,
  FrameMetadata,
} from '../../../../../libraries/isaacsim/application/client/dist/renderer/geometry-types.js';
export type * as API from '../../../../../libraries/isaacsim/application/client/dist/renderer/api.js';
export type * as HostProtocol from '../../../../../libraries/isaacsim/application/client/dist/renderer/host-protocol.js';
export type * as Selection from '../../../../../libraries/isaacsim/application/client/dist/renderer/selection.js';
export type * as State from '../../../../../libraries/isaacsim/application/client/dist/renderer/state.js';
export type * as Commands from '../../../../../libraries/isaacsim/application/client/dist/renderer/commands.js';
