// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { closeMenu, openContextMenu } from '../../dist/renderer/context-menu.js';

class Element {
    children = [];
    style = {};
    listeners = new Map();
    constructor(tagName = '') {
        this.tagName = tagName;
    }
    appendChild(child) {
        this.children.push(child);
        child.parent = this;
    }
    append(child) {
        this.appendChild(child);
    }
    remove() {
        this.parent.children = this.parent.children.filter((child) => child !== this);
    }
    contains(child) {
        return child === this || this.children.some((node) => node.contains(child));
    }
    setAttribute() {}
    getBoundingClientRect() {
        return { width: 120, height: 100 };
    }
    querySelector() {
        return this.children.flatMap((child) => child.children).find((child) => child.tagName === 'button');
    }
    focus(options) {
        this.focusOptions = options;
    }
    addEventListener(type, listener) {
        this.listeners.set(type, listener);
    }
    removeEventListener(type) {
        this.listeners.delete(type);
    }
    emit(type, event) {
        this.listeners.get(type)?.(event);
    }
}

test('menus survive unrelated pane scrolling and dismiss when their anchor moves', (t) => {
    const oldDocument = globalThis.document,
        oldWindow = globalThis.window;
    const anchor = new Element(),
        pane = new Element(),
        sibling = new Element();
    pane.append(anchor);
    const document = new Element();
    document.body = new Element();
    document.createElement = (tag) => new Element(tag);
    document.elementFromPoint = () => anchor;
    const window = new Element();
    Object.assign(window, { innerWidth: 800, innerHeight: 600 });
    globalThis.document = document;
    globalThis.window = window;
    t.after(() => {
        closeMenu();
        globalThis.document = oldDocument;
        globalThis.window = oldWindow;
    });
    const menu = openContextMenu({ x: 20, y: 20, items: [{ label: 'Rename', run() {} }] });
    assert.deepEqual(menu.querySelector().focusOptions, { preventScroll: true });
    document.emit('scroll', { target: sibling });
    assert.equal(document.body.contains(menu), true);
    document.emit('scroll', { target: pane });
    assert.equal(document.body.contains(menu), false);
    assert.equal(document.listeners.has('scroll'), false);
});
