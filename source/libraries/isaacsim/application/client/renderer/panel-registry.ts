// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import type { PanelDefinition, PanelServices, Unsubscribe } from './contracts.js';
import { errorMessage } from './errors.js';

/** Application-owned panel definitions and independently mounted instances. */
export function panelKey(panel: string, instance?: string): string {
  if (typeof panel !== 'string' || !/^[\w.-]+$/.test(panel)) throw new TypeError('Invalid panel id');
  if (instance === undefined) return panel;
  if (typeof instance !== 'string' || !/^[\w.-]+$/.test(instance)) throw new TypeError('Invalid panel instance');
  return `${panel}@${instance}`;
}

export function validatePanels(definitions: readonly PanelDefinition[], reserved: readonly string[] = []) {
  if (!Array.isArray(definitions)) throw new TypeError('panels must be an array');
  const seen = new Set(reserved);
  for (const definition of definitions) {
    panelKey(definition?.id);
    if (seen.has(definition.id)) throw new Error(`Duplicate or reserved panel '${definition.id}'`);
    if (typeof definition.title !== 'string' || typeof definition.mount !== 'function') {
      throw new TypeError(`Panel '${definition.id}' needs a title and mount function`);
    }
    for (const policy of ['singleton', 'retain'] as const) {
      if (definition[policy] !== undefined && typeof definition[policy] !== 'boolean') {
        throw new TypeError(`Panel '${definition.id}' ${policy} must be boolean`);
      }
    }
    if (!['dock', 'left', 'right', 'top', 'bottom'].includes(definition.placement ?? 'dock')) {
      throw new TypeError(`Invalid placement for panel '${definition.id}'`);
    }
    seen.add(definition.id);
  }
  return definitions;
}

export interface ManagedPanel {
  element(): HTMLElement | null;
  title(): string;
  closable(): boolean;
  close(): void;
  setVisible(visible: boolean): void;
}
interface MountedPanel {
  element: HTMLElement;
  abort: AbortController;
  cleanup?: Unsubscribe;
}
interface RegistryOptions {
  document: Document;
  services: PanelServices;
}

/** Own panel instances, their cancellation lifetimes, and managed viewport surfaces. */
export class PanelRegistry {
  private readonly types: Map<string, PanelDefinition>;
  private readonly mounted = new Map<string, MountedPanel>();
  private readonly managed = new Map<string, ManagedPanel>();
  private readonly fixed: readonly PanelDefinition[];
  private readonly fixedIds: Set<string>;
  private readonly parking: HTMLElement;
  private visible = new Set<string>();
  readonly dockIds: string[];

  constructor(
    definitions: readonly PanelDefinition[],
    private readonly options: RegistryOptions,
  ) {
    validatePanels(definitions);
    this.types = new Map(definitions.map((definition) => [definition.id, definition]));
    this.fixed = definitions.filter((definition) => (definition.placement ?? 'dock') !== 'dock');
    this.fixedIds = new Set(this.fixed.map((definition) => definition.id));
    this.dockIds = definitions
      .filter((definition) => !this.fixedIds.has(definition.id))
      .map((definition) => definition.id);
    this.parking = options.document.createElement('div');
    this.parking.hidden = true;
  }

  private describe(key: string) {
    if (typeof key !== 'string') return null;
    const [id, instance, extra] = key.split('@');
    const definition = id === undefined ? undefined : this.types.get(id);
    if (!definition || extra !== undefined) return null;
    if ((definition.singleton || this.fixedIds.has(definition.id)) && instance !== undefined) return null;
    try {
      panelKey(definition.id, instance);
    } catch {
      return null;
    }
    return { definition, instance, key };
  }

  close(key: string): void {
    const entry = this.mounted.get(key);
    if (!entry) return;
    this.mounted.delete(key);
    entry.abort.abort();
    try {
      entry.cleanup?.();
    } finally {
      entry.element.remove();
    }
  }

  mount(key: string): HTMLElement | null {
    const managed = this.managed.get(key);
    if (managed) return managed.element();
    const mounted = this.mounted.get(key);
    if (mounted) return mounted.element;
    const descriptor = this.describe(key);
    if (!descriptor) throw new Error(`Unknown panel '${key}'`);
    const element = this.options.document.createElement('section');
    element.className = 'application-panel';
    element.dataset.panel = key;
    const abort = new AbortController();
    try {
      const cleanup = descriptor.definition.mount(element, {
        ...this.options.services,
        instance: descriptor.instance ?? descriptor.definition.id,
        signal: abort.signal,
        isVisible: () => this.visible.has(key),
      });
      if (cleanup !== undefined && typeof cleanup !== 'function') {
        throw new TypeError(`Panel '${key}' mount must return a cleanup function or undefined`);
      }
      this.mounted.set(key, { element, abort, ...(cleanup ? { cleanup } : {}) });
    } catch (error) {
      abort.abort();
      element.textContent = `Unable to load ${descriptor.definition.title}: ${errorMessage(error)}`;
      element.setAttribute('role', 'alert');
      this.mounted.set(key, { element, abort });
    }
    return element;
  }

  dockable(key: string): boolean {
    return (
      typeof key === 'string' &&
      !this.fixedIds.has(key.split('@')[0] ?? '') &&
      (this.managed.has(key) || Boolean(this.describe(key)))
    );
  }

  mountRegions(root: ParentNode): void {
    for (const definition of this.fixed) {
      const region = root.querySelector<HTMLElement>(`[data-panel-region="${definition.placement}"]`);
      if (!region) throw new Error(`Missing panel region '${definition.placement}'`);
      this.visible.add(definition.id);
      const element = this.mount(definition.id);
      if (element) region.append(element);
      region.hidden = false;
    }
  }

  has(key: string): boolean {
    return this.managed.has(key) || Boolean(this.describe(key));
  }
  title(key: string): string | undefined {
    const managed = this.managed.get(key);
    if (managed) return managed.title();
    const descriptor = this.describe(key);
    if (!descriptor) return undefined;
    return descriptor.instance === undefined
      ? descriptor.definition.title
      : `${descriptor.definition.title} (${descriptor.instance})`;
  }
  element(key: string): HTMLElement | null {
    return this.managed.get(key)?.element() ?? this.mounted.get(key)?.element ?? null;
  }
  registerManaged(key: string, provider: ManagedPanel): void {
    this.managed.set(key, provider);
    this.visible.add(key);
  }
  unregisterManaged(key: string): void {
    this.managed.delete(key);
    this.visible.delete(key);
  }
  closable(key: string): boolean {
    return this.managed.get(key)?.closable() ?? Boolean(this.describe(key));
  }
  requestClose(key: string): void {
    const managed = this.managed.get(key);
    if (managed) managed.close();
    else this.close(key);
  }
  setVisible(keys: Iterable<string>, { force = false } = {}): void {
    const next = new Set([...keys, ...this.fixedIds]);
    for (const [key, provider] of this.managed) {
      if (force || this.visible.has(key) !== next.has(key)) provider.setVisible(next.has(key));
    }
    this.visible = next;
  }
  reconcile(keys: Iterable<string>, { dispose = false } = {}): void {
    const keep = new Set(dispose ? keys : [...keys, ...this.fixedIds]);
    const errors: unknown[] = [];
    for (const [key, entry] of this.mounted) {
      if (!keep.has(key)) {
        if (!dispose && this.describe(key)?.definition.retain) {
          if (!this.parking.isConnected) this.options.document.body.append(this.parking);
          this.parking.append(entry.element);
        } else
          try {
            this.close(key);
          } catch (error) {
            errors.push(error);
          }
      }
    }
    if (errors.length) throw new AggregateError(errors, 'Panel cleanup failed');
  }
  dispose(): void {
    const errors: unknown[] = [];
    try {
      this.reconcile([], { dispose: true });
    } catch (error) {
      errors.push(error);
    }
    for (const provider of [...this.managed.values()]) {
      try {
        provider.close();
      } catch (error) {
        errors.push(error);
      }
    }
    this.managed.clear();
    this.parking.remove();
    if (errors.length) throw new AggregateError(errors, 'Panel disposal failed');
  }
}

/** Compatibility entry point for existing application bootstraps. */
export function createPanelRegistry(definitions: readonly PanelDefinition[], options: RegistryOptions): PanelRegistry {
  return new PanelRegistry(definitions, options);
}
