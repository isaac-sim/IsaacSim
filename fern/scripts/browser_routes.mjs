// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/** Map preview URLs to Fern routes and anchors for the browser audit. */

/** Return a base URL ending in one slash, or throw for non-HTTP(S) or credentialed URLs. */
export function normalizeBase(value) {
  const base = new URL(value);
  if (!['http:', 'https:'].includes(base.protocol) || base.username || base.password) {
    throw new Error('Use an HTTP(S) base URL without credentials.');
  }
  base.pathname = base.pathname.replace(/\/+$/, '') + '/';
  base.search = '';
  base.hash = '';
  return base;
}

/** Drop trailing slashes from a URL path, keeping the root as `/`. */
export function normalizePath(value) {
  return value.replace(/\/+$/, '') || '/';
}

/** Return the preview URL for an absolute site route. */
export function pageUrl(route, base) {
  return new URL(route.replace(/^\//, ''), base);
}

/** Return the site route for a same-origin URL under the base path, otherwise undefined. */
export function routeForUrl(url, base) {
  if (url.origin !== base.origin) return undefined;
  const pathname = normalizePath(url.pathname);
  const prefix = normalizePath(base.pathname);
  if (prefix !== '/' && pathname !== prefix && !pathname.startsWith(prefix + '/')) return undefined;
  return normalizePath(prefix === '/' ? pathname : pathname.slice(prefix.length));
}

/** Return the element ID a URL hash targets, ignoring a text fragment directive; throws on bad escapes. */
export function fragmentId(hash) {
  return decodeURIComponent(hash.slice(1)).split(':~:text=')[0];
}

/** Return the screenshot category for a manifest page, or undefined when it is not representative. */
export function screenshotCategory(entry) {
  if (entry.docname === 'index' || entry.route === '/overview') return 'overview';
  if (/tutorials\//.test(entry.docname)) return 'tutorial';
  if (/applications\/.*\/docs\/(guide|index)$/.test(entry.docname)) return 'application';
  if (/development\//.test(entry.docname)) return 'development';
  if (/examples\/items\//.test(entry.docname)) return 'example';
  if (/api_python|python_api/.test(entry.docname)) return 'python-api';
  if (/c_api\//.test(entry.docname)) return 'c-api';
  if (/cpp_api\//.test(entry.docname)) return 'cpp-api';
  return undefined;
}
