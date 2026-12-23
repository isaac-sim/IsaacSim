// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// The content browser pane: browse the host's filesystem, edit it, and open a scene.
//
// A local reimplementation of ovui's Content Browser essentials -- breadcrumb path bar,
// back/forward/up history, a folder tree beside a list view with type icons, a filter, and
// double-click-to-drill / double-click-to-open. Listing comes from the host (GET /browse),
// never from Electron's Node fs, so a browser client would work identically and the pane
// stays a pure HTTP peer like every other.
//
// Both panes navigate, and they stay in step because every route -- a tree click, a row
// double-click, back/forward, up, or File > Open Scene -- goes through one load(), which
// then reveals the landing directory in the tree. Nothing navigates by touching the tree
// or the list directly, so there is no second path for the two to disagree along.
//
// The context menu also writes: new folder, rename, cut/copy/paste and delete. Those go
// to the host too, for the same reason -- and they are the only actions in this app that
// destroy something, so the rule they are built on is that nothing is offered which the
// host is going to refuse. `planPaste` and `pasteAvailability` hold that rule, and they
// are exported so it can be tested without a filesystem in the loop.
//
// Opening a scene is a whole-world switch, not a sim command: POST /scene returns as soon
// as the switch is admitted and /state's scene block (surfaced on the `sim` store key)
// reports loading -> done/error, which this pane reflects.

import type { ApplicationState } from '../contracts.js';
import type { ContentEntry, DirectoryListing } from '../api-contracts.js';
import { element, required, type ElementRoot } from '../dom.js';
import { errorCode, errorMessage } from '../errors.js';
interface Clipboard {
  path: string;
  mode: 'copy' | 'cut';
  name: string;
}

import * as api from './../api.js';
import * as state from './../state.js';
import { icon, kindIcon } from './../icons.js';
import { dragHandle } from './../layout.js';
import { openContextMenu, copyText } from './../context-menu.js';

//: Set during mount so File > Open Scene can jump the browser to the scene's directory.
let revealFn: (() => void) | null = null;

/** Navigate the content browser to the current scene's directory. */
export function reveal() {
  revealFn?.();
}

//: 1024-based, matching ovui's size formatting.
function formatSize(bytes: number, isDir: boolean) {
  if (isDir) return '';
  let size = bytes;
  for (const unit of ['B', 'KB', 'MB', 'GB', 'TB']) {
    if (size < 1024 || unit === 'TB') {
      return unit === 'B' ? `${size} B` : `${size.toFixed(1)} ${unit}`;
    }
    size /= 1024;
  }
  return `${bytes} B`;
}

function formatDate(epochSeconds: number) {
  if (!epochSeconds) return '';
  const date = new Date(epochSeconds * 1000);
  const pad = (n: number) => String(n).padStart(2, '0');
  return (
    `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())} ` +
    `${pad(date.getHours())}:${pad(date.getMinutes())}`
  );
}

/**
 * True when `path` is a Windows path -- a drive letter, then a separator or nothing.
 *
 * Read off the path itself, never off the client's own platform: the renderer reaches the
 * host over HTTP precisely so a browser can be a peer, and that browser may be running on
 * a different OS than the host whose disk it is listing. `navigator.platform` would be
 * answering a question about the wrong machine.
 */
export function isWindowsPath(path: unknown): boolean {
  return typeof path === 'string' && /^[A-Za-z]:(?:[\\/]|$)/.test(path);
}

//: The separator the host uses for this path.
function sepOf(path: string) {
  return isWindowsPath(path) ? '\\' : '/';
}

/**
 * The root `path` descends from: 'D:\' on Windows, '/' on POSIX, '' if it has no root.
 *
 * Windows has no single filesystem root, so the tree cannot be anchored at one fixed node
 * the way a POSIX tree can -- it is anchored at the drive of whatever is being browsed.
 * Exported so both edges are tested rather than assumed.
 */
export function rootOf(path: string | null | undefined) {
  if (typeof path === 'string' && isWindowsPath(path)) return `${path[0]}:\\`;
  return typeof path === 'string' && path.startsWith('/') ? '/' : '';
}

/** The last segment of `path`, under either separator. */
export function baseName(path: string) {
  if (typeof path !== 'string') return '';
  const cut = Math.max(path.lastIndexOf('/'), path.lastIndexOf('\\'));
  return cut < 0 ? path : path.slice(cut + 1);
}

/**
 * `path`'s parent directory, or null if it has no root to stop at.
 *
 * Stops at the root rather than walking past it: the parent of 'D:\tower.usda' is 'D:\',
 * not 'D:', which is not a directory the host can list.
 */
export function dirNameOf(path: string | null | undefined) {
  const root = rootOf(path);
  if (!root || !path) return null;
  const cut = Math.max(path.lastIndexOf('/'), path.lastIndexOf('\\'));
  if (cut < 0) return root;
  const parent = path.slice(0, cut);
  return parent.length < root.length ? root : parent || root;
}

/**
 * Every ancestor of `path`, root first, ending with `path` itself.
 *
 * The folder tree reveals the current directory by expanding this chain, so it has to be
 * exact at the root: '/a' must yield ['/', '/a'] and not a leading '' that matches no
 * node, and 'D:\a' must yield ['D:\', 'D:\a'] rather than treating 'D:' as a level of its
 * own. Pure, and exported so those edges are tested rather than assumed.
 */
export function ancestorsOf(path: string) {
  const root = rootOf(path);
  if (!root) return [];
  const sep = sepOf(path);
  // The drive prefix is part of the root, not a segment, so it is not walked.
  const rest = isWindowsPath(path) ? path.slice(2) : path;
  const chain = [root];
  let at = root;
  for (const part of rest.split(/[\\/]/)) {
    if (!part) continue;
    at = at.endsWith(sep) ? `${at}${part}` : `${at}${sep}${part}`;
    chain.push(at);
  }
  return chain;
}

/**
 * A path the user typed or pasted, cleaned up enough to send, or '' if there is nothing.
 *
 * Windows Explorer's "Copy as path" wraps the path in double quotes, and a path dragged
 * out of a terminal or a chat message arrives with whitespace around it; both are what a
 * user will actually paste, and neither is a path the host can open. A trailing separator
 * is dropped because 'D:\a\' and 'D:\a' are the same directory and the tree keys on the
 * latter -- except at a root, where the separator IS the path.
 *
 * Deliberately no more than that: guessing at relative paths or expanding '~' would be
 * inventing a location the user did not type, and the host answers a wrong path with a
 * precise error anyway.
 *
 * @param raw What was typed.
 * @returns A path to try, or '' to leave the bar alone.
 */
export function normalisePathInput(raw: string) {
  if (typeof raw !== 'string') return '';
  let text = raw.trim();
  if (text.length >= 2 && text.startsWith('"') && text.endsWith('"')) {
    text = text.slice(1, -1).trim();
  }
  if (!text) return '';
  const root = rootOf(text);
  if (text.length > root.length && /[\\/]$/.test(text)) {
    let end = text.length;
    while (end > 0 && (text[end - 1] === '/' || text[end - 1] === '\\')) end--;
    text = text.slice(0, end);
    // Stripping left a bare drive: 'D:' is not a directory, 'D:\' is.
    if (isWindowsPath(text) && text.length === 2) text += '\\';
  }
  return text;
}

//: Join under the separator the host used, so a key built here matches one it sent back.
function join(dir: string, name: string) {
  const sep = sepOf(dir);
  return dir.endsWith(sep) || dir.endsWith('/') ? `${dir}${name}` : `${dir}${sep}${name}`;
}

/** Whether `child` lies under `parent`. Both come from the host, so they agree on case. */
function isInside(child: string, parent: string) {
  const sep = sepOf(parent);
  const base = parent.endsWith(sep) || parent.endsWith('/') ? parent : `${parent}${sep}`;
  return child.startsWith(base);
}

/**
 * What pasting `clipboard` into `destination` would do, or null if it would not work.
 *
 * Pure and exported because the interesting half is the refusals, and a running app is
 * the worst place to reach them. A menu item offered for something the host will reject
 * is worse than no item at all: the user has to try it to find out, and with these verbs
 * "try it and see" is not a reasonable thing to ask.
 *
 * @param clipboard What Cut or Copy last put there.
 * @param destination Absolute path of the directory being pasted into.
 */
export function planPaste(clipboard: Pick<Clipboard, 'path' | 'mode'> | null, destination: string | null) {
  if (!clipboard || !destination) return null;
  const { path, mode } = clipboard;
  if (!path || (mode !== 'copy' && mode !== 'cut')) return null;
  // Into itself or its own subtree: copying a directory inside itself walks what it is
  // writing, and the host refuses it for that reason.
  if (destination === path || isInside(destination, path)) return null;
  // A cut into the folder it is already in moves nothing, and would come back as a
  // collision. A COPY there is a real request -- it needs a free name, which is what the
  // copy route's optional `name` is for.
  if (mode === 'cut' && dirNameOf(path) === destination) return null;
  return { operation: mode === 'cut' ? 'move' : 'copy', source: path, destination };
}

/**
 * Which of the two paste items a menu should enable.
 *
 * They are complementary, and the reason is the no-overwrite rule. A plain Paste carries
 * the source's own name, so pasting into the folder the source is already in can only
 * collide -- there, and only there, Paste as… takes over and asks for a name. Offering
 * both would put an item that always fails next to the one that works.
 *
 * @param clipboard What Cut or Copy last put there.
 * @param destination The directory this menu would paste into.
 * @param currentPath The directory on screen, which is where a name can be typed.
 */
export function pasteAvailability(
  clipboard: Pick<Clipboard, 'path' | 'mode'> | null,
  destination: string | null,
  currentPath: string | null,
) {
  const plan = planPaste(clipboard, destination);
  if (!plan || !clipboard) return { paste: false, pasteAs: false };
  const sameFolder = dirNameOf(clipboard.path) === destination;
  const duplicating = plan.operation === 'copy' && sameFolder;
  return {
    paste: !duplicating,
    // The name is typed into the listing on screen, so this can only be offered for the
    // folder that listing is showing.
    pasteAs: duplicating && destination === currentPath,
  };
}

/**
 * How much of `name` to preselect when renaming: the stem, not the extension.
 *
 * A rename almost always keeps the type, so selecting `.usda` too would make the common
 * case a deliberate re-type of the part nobody wanted to change.
 */
export function stemLength(name: string) {
  const dot = name.lastIndexOf('.');
  // A leading dot is a hidden file, not an extension: `.gitignore` is all stem.
  return dot > 0 ? dot : name.length;
}

/**
 * A name for a copy that has to land beside its source.
 *
 * `tower.usda` -> `tower (copy).usda`, and again past anything already there. Nothing in
 * this app overwrites, so a suggestion that is taken would simply be refused -- which is
 * a worse first impression than counting.
 */
export function suggestCopyName(name: string, taken: readonly string[] = []) {
  const cut = stemLength(name);
  const stem = name.slice(0, cut);
  const extension = name.slice(cut);
  let candidate = `${stem} (copy)${extension}`;
  for (let n = 2; taken.includes(candidate); n += 1) {
    candidate = `${stem} (copy ${n})${extension}`;
  }
  return candidate;
}

/**
 * What to tell the user about a failed write.
 *
 * Keyed on the code rather than the host's message, because that message names paths and
 * internals -- and because the difference between "that name is taken" and "the host
 * broke" is the difference between trying again and filing a bug.
 */
export function messageFor(error: unknown) {
  switch (errorCode(error)) {
    case 'exists':
      return 'that name is already taken';
    case 'not_found':
      return 'it is not there any more';
    case 'access_denied':
      return 'permission denied';
    case 'no_content_edit':
      return 'this host serves the content browser read-only';
    // `refused` is the host explaining a rule of its own -- a name with a separator in
    // it, a folder asked into itself -- so its own words are the useful ones.
    case 'refused':
      return errorMessage(error);
    default:
      return error === null || (typeof error === 'object' && !('message' in error))
        ? 'that did not work'
        : errorMessage(error);
  }
}

export function mount(root: ElementRoot = document, { signal }: { signal?: AbortSignal } = {}) {
  const subscribeState = <K extends keyof ApplicationState>(...args: [K, (value: ApplicationState[K]) => void]) => {
    const unsubscribe = state.subscribe(...args);
    signal?.addEventListener('abort', unsubscribe, { once: true });
    return unsubscribe;
  };
  const crumbs = element(root, 'content-crumbs');
  const listEl = element(root, 'content-list');
  const treeEl = element(root, 'content-tree');
  const bodyEl = element(root, 'content-body');
  const status = element(root, 'content-status');
  const upBtn = element<HTMLButtonElement>(root, 'content-up');
  const backBtn = element<HTMLButtonElement>(root, 'content-back');
  const fwdBtn = element<HTMLButtonElement>(root, 'content-forward');
  const filterBtn = element<HTMLButtonElement>(root, 'content-filter');
  backBtn.append(icon('back'));
  fwdBtn.append(icon('forward'));
  upBtn.append(icon('up'));

  // Linear visited history with a cursor: navigating truncates the forward tail, back and
  // forward move the cursor without re-pushing. The same shape ovui's VisitedHistory uses.
  const history: string[] = [];
  let cursor = -1;
  let current: DirectoryListing | null = null; // {path, parent, entries}
  let filterUsd = false;
  let inFlight = false;
  //: What Cut or Copy last put there: `{path, name, mode}`, or null. Deliberately this
  //: pane's own and not the system clipboard -- pasting a file the user copied in
  //: Explorer would mean reading their clipboard on every menu open, and a cut that
  //: another application could consume is a file that moves for reasons the app cannot
  //: explain.
  let clipboard: Clipboard | null = null;

  //: Folder tree state. `children` caches each expanded directory's subfolders so
  //: collapsing and re-expanding costs nothing; `expanded` is what the user has opened.
  const children = new Map<string, ContentEntry[]>();
  // Seeded by the first reveal rather than with a literal root: which node is the root
  // depends on the host's platform, and on Windows on which drive is being browsed.
  const expanded = new Set<string>();
  //: Roots the host reports -- one on POSIX, one per drive on Windows. Empty until the
  //: first /roots answers; the tree falls back to the browsed path's own root until then.
  let drives: { path: string; name: string }[] = [];

  /** Fetch a directory's subfolders once, then serve from cache. */
  async function subfolders(path: string) {
    if (children.has(path)) return children.get(path);
    try {
      const listing = await api.browse(path, false, true);
      const dirs = listing.entries.filter((entry) => entry.is_dir);
      children.set(path, dirs);
      return dirs;
    } catch (error) {
      // Do not cache failed requests as empty directories; allow the next expansion to retry.
      state.fail('content', error);
      return [];
    }
  }

  /** Expand the chain down to `path` so the tree reveals the current directory. */
  async function revealInTree(path: string) {
    const chain = ancestorsOf(path);
    for (const ancestor of chain) expanded.add(ancestor);
    // Fetched in parallel: revealing a deep path is otherwise one round trip per level.
    await Promise.all(chain.map(subfolders));
    renderTree();
  }

  function renderTree() {
    const rows: HTMLLIElement[] = [];
    const walk = (path: string, label: string, depth: number): void => {
      const row = document.createElement('li');
      row.className = 'tree-row';
      row.dataset.path = path;
      row.style.paddingLeft = `${6 + depth * 14}px`;
      if (current?.path === path) row.classList.add('selected');

      const kids = children.get(path);
      const isOpen = expanded.has(path);
      const twisty = document.createElement('span');
      twisty.className = 'twisty';
      // Unfetched folders get an expander: whether they have children is unknown until
      // opened, and refusing one would make an unopened folder look like a leaf.
      twisty.textContent = kids && !kids.length ? '' : isOpen ? '▾' : '▸';
      if (!kids || kids.length) twisty.dataset.twisty = path;

      const name = document.createElement('span');
      name.className = 'tree-name';
      name.appendChild(kindIcon('folder'));
      name.append(label);
      row.append(twisty, name);
      rows.push(row);

      // Entries carry a name, not a path -- the same reason the list pane joins. Using
      // kid.path here left every child undefined, so nothing below the root could expand.
      if (isOpen && kids) {
        for (const kid of kids) walk(join(path, kid.name), kid.name, depth + 1);
      }
    };
    // Every root the host reports, not just the one being browsed. Anchoring on the
    // current path's own root -- its drive, on Windows -- meant the other drives had no
    // node to click and no name to navigate to: a browser opened on D: could not reach C:
    // at all. POSIX reports one root, so this is the same single anchor it always was.
    //
    // Falls back to the current path's root until /roots answers, so the tree draws
    // immediately rather than staying blank for a round trip.
    const anchors: [string, string][] = drives.length
      ? drives.map((drive): [string, string] => [drive.path, drive.name])
      : [[rootOf(current?.path), rootOf(current?.path)]];
    for (const [path, label] of anchors) {
      if (path) walk(path, label, 0);
    }
    treeEl.replaceChildren(...rows);
    // Scroll the selection into view. The pane is short and a revealed path can be many
    // levels down, so without this the tree expands the whole chain and still shows the
    // top of the filesystem -- a reveal the user cannot see is not a reveal. `nearest`
    // rather than `center` so an already-visible selection does not jump.
    treeEl.querySelector('.tree-row.selected')?.scrollIntoView({ block: 'nearest' });
  }

  // One click handler for the whole tree: the twisty expands, the row navigates. Reading
  // the target rather than binding per row keeps this O(1) as the tree grows.
  treeEl.addEventListener('click', async (event) => {
    const twisty = (event.target as Element).closest<HTMLElement>('[data-twisty]');
    if (twisty) {
      const path = required(twisty.dataset.twisty, 'folder expander path');
      if (expanded.has(path)) expanded.delete(path);
      else {
        expanded.add(path);
        await subfolders(path);
      }
      renderTree();
      return;
    }
    const row = (event.target as Element).closest<HTMLElement>('.tree-row');
    if (row && row.dataset.path !== current?.path) load(required(row.dataset.path, 'folder row path'));
  });

  dragHandle(element(root, 'split-content-tree'), {
    axis: 'x',
    onStart: () => treeEl.getBoundingClientRect().width,
    onMove: (start, delta) =>
      bodyEl.style.setProperty('--content-tree-w', `${Math.max(120, Math.min(480, start + delta))}px`),
  });

  function setStatus(text: string, kind = '') {
    status.textContent = text || '';
    status.className = kind ? `content-status ${kind}` : 'content-status';
  }

  /** Start a listing. Returns false when one is already in flight and this was refused. */
  //: True once /roots has answered. Not a "tried once" flag: the pane mounts before the
  //: host is up, so the first ask usually fails, and a single attempt left the tree stuck
  //: on one drive for the rest of the session.
  let rootsKnown = false;

  /** Learn what the host can be browsed from, retrying until it can answer. */
  function ensureRoots() {
    if (rootsKnown) return;
    api
      .roots()
      .then((report) => {
        rootsKnown = true;
        drives = report.roots;
        // Whatever is already open stays open; this only adds anchors.
        if (current) renderTree();
      })
      .catch((error) => {
        if (api.session()) state.fail('content', error);
      });
  }

  function load(path: string, { push = true } = {}) {
    if (inFlight) return false;
    // Every navigation is another chance to learn the roots, and the first successful one
    // is proof the host is answering. Cheap: it stops asking as soon as it knows.
    ensureRoots();
    void loadNow(path, { push });
    return true;
  }

  async function loadNow(path: string, { push = true } = {}) {
    inFlight = true;
    setStatus('loading…');
    try {
      const listing = await api.browse(path);
      current = listing;
      if (push) {
        history.splice(cursor + 1); // drop the forward tail
        history.push(listing.path);
        cursor = history.length - 1;
      }
      render();
      // Both panes follow one route, which is what keeps them in step whichever side the
      // user navigated from -- tree click, row double-click, back/forward or up.
      revealInTree(listing.path);
      setStatus('');
      state.clearError('content');
    } catch (error) {
      // A refused directory is a message in the pane, not a torn UI: keep whatever was
      // showing and say why.
      setStatus(errorMessage(error) || 'could not open directory', 'bad');
      state.fail('content', error);
    } finally {
      inFlight = false;
      updateNav();
    }
  }

  function updateNav() {
    backBtn.disabled = cursor <= 0;
    fwdBtn.disabled = cursor < 0 || cursor >= history.length - 1;
    upBtn.disabled = !current?.parent;
  }

  function renderCrumbs(path: string) {
    crumbs.replaceChildren();
    const add = (label: string, target: string) => {
      const chip = document.createElement('button');
      chip.className = 'crumb';
      chip.textContent = label;
      chip.addEventListener('click', () => load(target));
      crumbs.appendChild(chip);
    };
    // Built from the same chain the tree expands, so the two agree on where the root is
    // and what a segment is. Splitting on '/' here instead put the whole of 'D:\a\b' in
    // one chip hung under a '/' root that does not exist on that host.
    const chain = ancestorsOf(path);
    if (!chain.length) return;
    add(chain[0]!, chain[0]!);
    for (const ancestor of chain.slice(1)) add(baseName(ancestor), ancestor);
  }

  /**
   * Turn the breadcrumb strip into a text field holding the current path.
   *
   * Chips can only reach places that are already on the way to somewhere the user has
   * been. Typing reaches anywhere -- another drive, a UNC share, a path pasted out of
   * Explorer -- which is the only way to get somewhere the tree cannot yet name.
   *
   * Enter navigates, Escape and blur put the chips back. The host already answers a bad
   * path with a distinct code, so a typo reports what was wrong with it rather than
   * silently doing nothing.
   */
  function editPath() {
    if (crumbs.querySelector('.crumb-input')) return; // already editing
    const input = document.createElement('input');
    input.className = 'crumb-input';
    input.type = 'text';
    input.spellcheck = false;
    input.value = current?.path ?? '';
    input.setAttribute('aria-label', 'Path');
    crumbs.replaceChildren(input);
    input.focus();
    input.select();

    const restore = () => {
      if (current) renderCrumbs(current.path);
    };
    input.addEventListener('keydown', (event) => {
      // Not letting these reach the window: the app routes bare keys to the focused
      // viewport, so typing a path would otherwise also fly the camera.
      event.stopPropagation();
      if (event.key === 'Enter') {
        const wanted = normalisePathInput(input.value);
        if (wanted) load(wanted);
        else restore();
      } else if (event.key === 'Escape') {
        restore();
      }
    });
    // A click elsewhere means the user went somewhere else, not that they meant to
    // navigate to a half-typed path.
    input.addEventListener('blur', restore);
  }

  crumbs.addEventListener('click', (event) => {
    // Only the empty strip, so a chip still navigates. Clicking the bar to type is what
    // every file manager does, and it costs nothing to keep the chips as they were.
    if (event.target === crumbs) editPath();
  });

  function render() {
    const directory = required(current, 'displayed directory');
    renderCrumbs(directory.path);
    listEl.replaceChildren();
    const entries = directory.entries.filter((entry) => !filterUsd || entry.is_dir || entry.kind === 'usd');
    if (!entries.length) {
      const empty = document.createElement('li');
      empty.className = 'muted';
      empty.textContent = filterUsd ? 'no folders or USD files here' : 'empty folder';
      listEl.appendChild(empty);
      return;
    }
    for (const entry of entries) {
      const row = document.createElement('li');
      row.className = 'content-row';
      if (entry.is_dir) row.classList.add('is-folder');
      if (entry.openable) row.classList.add('is-openable');

      const glyph = document.createElement('span');
      glyph.className = 'content-icon';
      glyph.appendChild(kindIcon(entry.kind));
      const name = document.createElement('span');
      name.className = 'content-name';
      name.textContent = entry.name;
      const size = document.createElement('span');
      size.className = 'content-size';
      size.textContent = formatSize(entry.size, entry.is_dir);
      const date = document.createElement('span');
      date.className = 'content-date';
      date.textContent = formatDate(entry.modified);

      row.append(glyph, name, size, date);
      row.addEventListener('dblclick', () => activate(entry));
      row.addEventListener('contextmenu', (event) => {
        event.preventDefault();
        showEntryMenu(event, entry, row);
      });
      listEl.appendChild(row);
    }
  }

  /**
   * Right-click on a row.
   *
   * Ordered so that the destructive end is nowhere near the top: Open is where the
   * pointer already is, and Delete is the last item, past a separator, because the cost
   * of the two is not symmetric.
   */
  function showEntryMenu(event: MouseEvent, entry: ContentEntry, row: HTMLLIElement) {
    const directory = required(current, 'displayed directory');
    const full = join(directory.path, entry.name);
    // A folder takes a paste; a file cannot, so the paste goes to the folder it is in.
    const destination = entry.is_dir ? full : directory.path;
    openContextMenu({
      x: event.clientX,
      y: event.clientY,
      items: [
        {
          label: entry.is_dir ? 'Open' : 'Open scene',
          // A non-USD file has nothing to open it with, so the row says so rather than
          // offering an action that would be refused.
          enabled: entry.is_dir || Boolean(entry.openable),
          run: () => activate(entry),
        },
        { separator: true },
        {
          label: 'Cut',
          run: () => {
            clipboard = { path: full, name: entry.name, mode: 'cut' };
            setStatus(`cut ${entry.name} -- paste it somewhere to move it`);
          },
        },
        {
          label: 'Copy',
          run: () => {
            clipboard = { path: full, name: entry.name, mode: 'copy' };
            setStatus(`copied ${entry.name}`);
          },
        },
        ...transferItems(destination),
        { separator: true },
        { label: 'Rename…', run: () => beginRename(entry, row) },
        { label: 'New folder…', run: () => beginNewFolder() },
        { separator: true },
        { label: 'Copy full path', run: () => copyToClipboard(full) },
        { label: 'Copy name', run: () => copyToClipboard(entry.name) },
        {
          label: 'Copy containing folder path',
          run: () => copyToClipboard(directory.path),
        },
        { label: 'Refresh', run: () => load(directory.path, { push: false }) },
        { separator: true },
        { label: 'Delete', run: () => confirmDelete(entry) },
      ],
    });
  }

  /** Right-click on the empty part of the list: the folder itself. */
  listEl.addEventListener('contextmenu', (event) => {
    if ((event.target as Element).closest('.content-row') || !current) return;
    const directory = current;
    event.preventDefault();
    openContextMenu({
      x: event.clientX,
      y: event.clientY,
      items: [
        { label: 'New folder…', run: () => beginNewFolder() },
        ...transferItems(directory.path),
        { separator: true },
        { label: 'Copy folder path', run: () => copyToClipboard(directory.path) },
        { label: 'Refresh', run: () => load(directory.path, { push: false }) },
        { separator: true },
        {
          label: 'Go up',
          enabled: Boolean(directory.parent),
          run: () => {
            const parent = directory.parent;
            if (parent) load(parent);
          },
        },
      ],
    });
  });

  /**
   * Run one write, then put the pane back in step with the disk.
   *
   * Reloading afterwards is not politeness: every one of these changes what the listing
   * says, and the folder tree caches subfolders, so a new or deleted directory would
   * otherwise stay visible until something else happened to evict it.
   *
   * @returns Whether it worked, so a caller can spend a cut.
   */
  async function runEdit<T>(action: () => Promise<T>, describe: (result: T) => string, ...touched: (string | null)[]) {
    try {
      const result = await action();
      for (const path of touched) if (path !== null) children.delete(path);
      await loadNow(required(current, 'displayed directory').path, { push: false });
      renderTree();
      setStatus(describe(result));
      return true;
    } catch (error) {
      setStatus(messageFor(error), 'warn');
      // Back to the truth on screen: a failed rename leaves an input where a name goes.
      render();
      return false;
    }
  }

  /**
   * A one-line name editor, in place.
   *
   * `window.prompt` would be the obvious thing and Electron does not implement it -- it
   * returns without asking, so a "New folder" built on it silently does nothing. In place
   * is also simply better: the name is typed where the name will be.
   */
  function nameInput(initial: string, commit: (name: string) => unknown, { commitUnchanged = false } = {}) {
    const input = document.createElement('input');
    input.className = 'name-input';
    input.value = initial;
    let settled = false;
    const settle = (value: string) => {
      if (settled) return;
      settled = true;
      // Leaving a rename at the name it already had means "never mind", and sending it
      // would come back as a collision with itself. But a SUGGESTED name -- the one
      // Paste as… fills in -- is unchanged precisely when the user accepted it, which is
      // the common path and must not be read as a cancel.
      if (value && (commitUnchanged || value !== initial)) commit(value);
      else render();
    };
    input.addEventListener('keydown', (event) => {
      // Escape here means "stop naming this", not whatever Escape means to the pane.
      event.stopPropagation();
      if (event.key === 'Enter') {
        event.preventDefault();
        settle(input.value.trim());
      } else if (event.key === 'Escape') {
        event.preventDefault();
        settle('');
      }
    });
    // Clicking away abandons it, which is what every file manager does and therefore what
    // a user who has changed their mind will try first.
    input.addEventListener('blur', () => settle(''));
    return input;
  }

  function beginRename(entry: ContentEntry, row: HTMLLIElement) {
    const directory = required(current, 'displayed directory');
    const cell = row.querySelector('.content-name');
    if (!cell) return;
    const full = join(directory.path, entry.name);
    const input = nameInput(entry.name, (value) =>
      runEdit(
        () => api.renameEntry(full, value),
        () => `renamed to ${value}`,
        directory.path,
      ),
    );
    cell.replaceChildren(input);
    input.focus();
    input.setSelectionRange(0, entry.is_dir ? entry.name.length : stemLength(entry.name));
  }

  function beginNewFolder() {
    if (!current) return;
    const directory = current;
    const row = document.createElement('li');
    row.className = 'content-row is-folder';
    const glyph = document.createElement('span');
    glyph.className = 'content-icon';
    glyph.appendChild(kindIcon('folder'));
    const cell = document.createElement('span');
    cell.className = 'content-name';
    const input = nameInput('', (value) =>
      runEdit(
        () => api.createFolder(directory.path, value),
        () => `created ${value}`,
        directory.path,
      ),
    );
    cell.appendChild(input);
    row.append(glyph, cell, document.createElement('span'), document.createElement('span'));
    listEl.prepend(row);
    input.focus();
  }

  function confirmDelete(entry: ContentEntry) {
    const directory = required(current, 'displayed directory');
    const full = join(directory.path, entry.name);
    // A link is `is_dir` too, and calling one "the folder X and everything inside it"
    // describes the wrong thing: what goes is the link, and what is inside it belongs to
    // somewhere else and stays there.
    let what = `"${entry.name}"`;
    if (entry.is_link) what = `the link "${entry.name}" (what it points at is left alone)`;
    else if (entry.is_dir) what = `the folder "${entry.name}" and everything inside it`;
    // The host has no recycle bin -- rmtree and unlink do not use the platform trash --
    // so this dialog is the only thing between the menu and the file being gone. It says
    // "permanently" for that reason and not as a formality.
    if (!window.confirm(`Permanently delete ${what}?\n\nThis cannot be undone.`)) return;
    runEdit(
      () => api.deleteEntry(full),
      () => `deleted ${entry.name}`,
      directory.path,
    );
  }

  /** Paste into `destination`, asking for a name if the obvious one is taken. */
  function paste(destination: string) {
    const plan = planPaste(clipboard, destination);
    if (!plan || !clipboard) return;
    const spent = clipboard;
    const done =
      plan.operation === 'move'
        ? runEdit(
            () => api.moveEntry(plan.source, plan.destination),
            (result) => `moved to ${result.path}`,
            plan.destination,
            dirNameOf(plan.source),
          )
        : runEdit(
            () => api.copyEntry(plan.source, plan.destination),
            (result) => `copied to ${result.path}`,
            plan.destination,
          );
    done.then((ok) => {
      // A cut is spent once it lands; a copy stays, so the same file can go to several
      // places without going back to the menu each time.
      if (ok && spent.mode === 'cut' && clipboard === spent) clipboard = null;
    });
  }

  /**
   * Paste into the folder on screen, under a name the user picks.
   *
   * Only reachable when the plain paste would collide, which is exactly the "duplicate
   * this file" case: the source name is by definition taken, so the copy needs another.
   */
  function pasteAs() {
    const directory = required(current, 'displayed directory');
    const plan = planPaste(clipboard, directory.path);
    if (!plan || !clipboard || plan.operation !== 'copy') return;
    const taken = directory.entries.map((entry) => entry.name);
    const row = document.createElement('li');
    row.className = 'content-row';
    const glyph = document.createElement('span');
    glyph.className = 'content-icon';
    glyph.appendChild(kindIcon('unknown'));
    const cell = document.createElement('span');
    cell.className = 'content-name';
    const input = nameInput(
      suggestCopyName(clipboard.name, taken),
      (value) =>
        runEdit(
          () => api.copyEntry(plan.source, plan.destination, value),
          () => `copied as ${value}`,
          plan.destination,
        ),
      { commitUnchanged: true },
    );
    cell.appendChild(input);
    row.append(glyph, cell, document.createElement('span'), document.createElement('span'));
    listEl.prepend(row);
    input.focus();
    input.setSelectionRange(0, stemLength(input.value));
  }

  /** The Paste block, shared by both menus so they cannot drift apart. */
  function transferItems(destination: string) {
    const offer = pasteAvailability(clipboard, destination, required(current, 'displayed directory').path);
    return [
      { label: 'Paste', enabled: offer.paste, run: () => paste(destination) },
      { label: 'Paste as…', enabled: offer.pasteAs, run: () => pasteAs() },
    ];
  }

  async function copyToClipboard(text: string) {
    // Reported either way: a clipboard write can be refused, and a menu item that appears
    // to work while copying nothing is worse than one that says it could not.
    const copied = await copyText(text);
    setStatus(copied ? `copied ${text}` : 'could not copy to the clipboard', copied ? '' : 'warn');
  }

  function activate(entry: ContentEntry) {
    const full = join(required(current, 'displayed directory').path, entry.name);
    if (entry.is_dir) {
      load(full);
    } else if (entry.openable) {
      openScene(full);
    }
  }

  async function openScene(path: string) {
    try {
      const result = await api.openScene(path);
      if (!result.accepted) {
        setStatus(result.reason || 'scene switch was refused', 'warn');
        return;
      }
      setStatus(`opening ${baseName(path)}…`, 'warn');
      state.clearError('scene');
    } catch (error) {
      setStatus(errorMessage(error) || 'could not open scene', 'bad');
      state.fail('scene', error);
    }
  }

  // -- history buttons -------------------------------------------------------

  // The cursor moves only if the load was actually started. `load` refuses while another
  // is in flight, and moving first meant a second Back click walked the cursor without
  // navigating -- so Forward then went to the entry already on screen, and the button
  // states, updated in a `finally` the early return skips, were stale as well.
  backBtn.addEventListener('click', () => {
    if (cursor > 0 && load(history[cursor - 1]!, { push: false })) cursor -= 1;
  });
  fwdBtn.addEventListener('click', () => {
    if (cursor < history.length - 1 && load(history[cursor + 1]!, { push: false })) cursor += 1;
  });
  upBtn.addEventListener('click', () => {
    const parent = current?.parent;
    if (parent) load(parent);
  });
  filterBtn.addEventListener('click', () => {
    filterUsd = !filterUsd;
    filterBtn.textContent = filterUsd ? 'USD' : 'All';
    filterBtn.classList.toggle('active', filterUsd);
    if (current) render();
  });

  function sceneDir() {
    // The host reports a native path, so on Windows the separator is a backslash. Looking
    // for '/' alone found nothing there and `slice(0, -1)` then dropped the last CHARACTER
    // rather than the basename, so the browser asked to list a directory named after the
    // scene with its final letter missing and opened on "no such directory".
    return dirNameOf(state.get('sim')?.scene?.path);
  }

  // The browser is always open, so it loads itself the moment the host reports where the
  // scene lives -- once -- so the shipped scenes are one double-click away without any
  // reveal step. Scene-switch progress is reflected here too, since a switch this pane
  // (or the File menu, or another client) started should show rather than pass silently.
  let seeded = false;
  subscribeState('sim', (sim) => {
    const scene = sim?.scene;
    if (!scene) return;
    const directory = sceneDir();
    if (!seeded && directory) {
      seeded = true;
      load(directory);
    }
    if (scene.error) setStatus(`scene failed: ${scene.error}`, 'bad');
    else if (scene.loading) setStatus('switching scene…', 'warn');
    else if (status.classList.contains('warn')) setStatus('');
  });

  // File > Open Scene jumps the always-open browser to the current scene's directory.
  revealFn = () => {
    const dir = sceneDir();
    if (dir) load(dir);
  };
  signal?.addEventListener(
    'abort',
    () => {
      revealFn = null;
    },
    { once: true },
  );

  // Ask once what the host can be browsed from. Not awaited and not fatal: the tree draws
  // on the browsed path's own root until this lands, and a host that serves no browsing
  // simply keeps the single anchor it already had.
  // Deliberately NOT asked for here. `api` does not know the host's URL until the session
  // is established, and asking at mount produced a request to `app://renderer/null/roots`
  // -- a relative URL against the page's own origin, which can only 404. The first
  // navigation is both later and proof the host is answering, so that is where it asks.
}
