// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/**
 * Validate every page in the generated Fern site against a running preview.
 * Usage: node fern/scripts/browser_check.mjs [http://localhost:3005[/isaacsim]]
 * FERN_BROWSER_ARTIFACTS selects the report/screenshot directory; FERN_BROWSER_MANIFEST
 * selects the manifest; FERN_BROWSER_CONCURRENCY (1–8, default 3) bounds browser load.
 * PLAYWRIGHT_CHROMIUM_EXECUTABLE selects an existing Chromium installation.
 * External links are recorded but are not fetched. No site content is changed.
 */
import assert from 'node:assert/strict';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from '@playwright/test';
import * as routing from './browser_routes.mjs';

const fernRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const artifactRoot = path.resolve(process.env.FERN_BROWSER_ARTIFACTS ?? path.join(fernRoot, 'artifacts/browser'));
const manifestPath = path.resolve(process.env.FERN_BROWSER_MANIFEST ?? path.join(fernRoot, 'site/manifest.json'));
const base = routing.normalizeBase(process.argv[2] ?? 'http://localhost:3005');
const concurrency = Number(process.env.FERN_BROWSER_CONCURRENCY ?? 3);
assert(Number.isInteger(concurrency) && concurrency >= 1 && concurrency <= 8,
  'FERN_BROWSER_CONCURRENCY must be an integer from 1 to 8.');
await mkdir(artifactRoot, { recursive: true });
const report = {
  baseUrl: base.href, manifestPath, startedAt: new Date().toISOString(),
  scope: 'Every manifest page, its expected anchors, rendered same-origin links and images, and content interactions. External links are not fetched.',
  pages: [], links: [], failures: [], browserErrors: [], consoleErrors: [], failedResources: [],
  screenshots: [], interactions: { tabs: 0, dropdowns: 0, crossLinks: 0 },
};
const routes = new Map();
const rendered = new Map();
const links = new Map();
const observedErrors = new Set();
const externalLinks = new Set();
let browser;
let expectedPages = 0;
let linkOccurrences = 0;

const { normalizePath, fragmentId, screenshotCategory } = routing;
const pageUrl = route => routing.pageUrl(route, base);
const routeForUrl = url => routing.routeForUrl(url, base);

function observe(page) {
  function record(kind, value) {
    const key = kind + JSON.stringify(value);
    if (!observedErrors.has(key)) {
      observedErrors.add(key);
      report[kind].push(value);
    }
  }
  page.on('pageerror', error => record('browserErrors', { page: page.url(), message: error.message }));
  page.on('console', message => {
    if (message.type() === 'error') record('consoleErrors', { page: page.url(), message: message.text(), location: message.location() });
  });
  page.on('response', response => {
    if (response.status() >= 400) record('failedResources', {
      page: page.url(), url: response.url(), status: response.status(), type: response.request().resourceType(),
    });
  });
  page.on('requestfailed', request => record('failedResources', {
    page: page.url(), url: request.url(), message: request.failure()?.errorText,
    type: request.resourceType(),
  }));
}

function recordLinks(snapshot, from, actualUrl) {
  for (const { href, download } of snapshot.links) {
    let url;
    try { url = new URL(href, actualUrl); } catch {
      report.failures.push({ kind: 'invalid-link', from, href });
      continue;
    }
    if (!['http:', 'https:'].includes(url.protocol)) continue;
    if (url.origin !== base.origin) {
      externalLinks.add(url.href);
      continue;
    }
    linkOccurrences++;
    const key = url.href;
    const value = links.get(key) ?? {
      url: url.href, target: routeForUrl(url), hash: url.hash, download, occurrences: 0, from: [],
    };
    value.occurrences++;
    if (!value.from.includes(from) && value.from.length < 5) value.from.push(from);
    links.set(key, value);
  }
}

async function capture(page, result) {
  const snapshot = await page.evaluate(async () => {
    const imageResults = await Promise.all([...document.images].map(async image => {
      image.loading = 'eager';
      let timer;
      try {
        await Promise.race([
          image.decode(),
          new Promise((_, reject) => { timer = setTimeout(() => reject(new Error('Image timeout')), 15000); }),
        ]);
      } catch { /* Record the actual loading state below. */ }
      finally { clearTimeout(timer); }
      return { src: image.currentSrc || image.src, loaded: image.complete && image.naturalWidth > 0 };
    }));
    return {
      headings: [...document.querySelectorAll('h1')].map(node => node.textContent),
      ids: [...document.querySelectorAll('[id], a[name]')].flatMap(node => [node.id, node.getAttribute('name')]).filter(Boolean),
      links: [...document.querySelectorAll('a[href]')].map(node => ({
        href: node.getAttribute('href'), download: node.hasAttribute('download'),
      })),
      images: imageResults,
    };
  });
  result.headings = snapshot.headings;
  for (const id of snapshot.ids) result.ids.add(id);
  for (const image of snapshot.images) result.images.set(image.src, image);
  recordLinks(snapshot, result.route, page.url());
}

async function exerciseControls(page, result) {
  const main = await page.locator('main').first().elementHandle();
  assert(main, 'Page has no main content landmark.');
  // Fern defers MDX hydration until idle or first focus. Focus a visible content
  // control before clicking so a slow first hydration cannot consume the click.
  for (const island of await main.$$('astro-island[ssr]')) {
    for (const control of await island.$$('summary, [role="tab"], button.fern-accordion-trigger')) {
      if (!await control.isVisible()) continue;
      await control.focus();
      await page.waitForFunction(element => !element.hasAttribute('ssr'), island);
      break;
    }
  }

  async function openDropdowns(scope) {
    let opened;
    do {
      opened = false;
      // Fern renders Accordion as details/summary. The scoped button selector
      // covers alternate Fern accordion markup and excludes feedback dialogs.
      const controls = await scope.$$('details > summary, button.fern-accordion-trigger[aria-controls]:not([aria-haspopup])');
      for (const control of controls) {
        if (!await control.isVisible() || !await control.isEnabled()) continue;
        const state = await control.evaluate(element => {
          const detail = element.tagName === 'SUMMARY' ? element.parentElement : null;
          const panel = document.getElementById(element.getAttribute('aria-controls'));
          return {
            native: Boolean(detail),
            valid: Boolean(detail) || panel?.getAttribute('role') === 'region',
            open: detail ? detail.open : element.getAttribute('aria-expanded') === 'true',
          };
        });
        if (!state.valid || state.open) continue;
        await control.click();
        await page.waitForFunction(element => element.tagName === 'SUMMARY'
          ? element.parentElement.open : element.getAttribute('aria-expanded') === 'true', control);
        const panelId = await control.getAttribute('aria-controls');
        if (panelId) {
          await page.waitForFunction(id => {
            const panel = document.getElementById(id);
            return panel && panel.getClientRects().length > 0 && getComputedStyle(panel).visibility !== 'hidden';
          }, panelId);
        }
        result.interactions.dropdowns++;
        opened = true;
      }
    } while (opened);
  }

  async function visit(scope) {
    await openDropdowns(scope);
    await capture(page, result);
    // Process only this scope's tabs. Visit each selected panel recursively
    // before switching its parent to a sibling, including tabs inside accordions.
    // Fern's tabs do not always have a role=tablist wrapper.
    for (const tab of await scope.$$('[role="tab"]')) {
      const direct = await tab.evaluate((element, ancestor) => {
        const panel = element.parentElement.closest('[role="tabpanel"]');
        return !panel || panel === ancestor || !ancestor.contains(panel);
      }, scope);
      if (!direct || !await tab.isVisible() || !await tab.isEnabled()) continue;
      const panelId = await tab.getAttribute('aria-controls');
      assert(panelId, 'Content tab has no controlled panel.');
      await tab.click();
      await page.waitForFunction(element => element.getAttribute('aria-selected') === 'true', tab);
      await page.waitForFunction(id => {
        const panel = document.getElementById(id);
        return panel && panel.getClientRects().length > 0 && getComputedStyle(panel).visibility !== 'hidden';
      }, panelId);
      const panel = await page.locator(`[id=${JSON.stringify(panelId)}]`).elementHandle();
      assert(panel, `Missing tab panel: ${panelId}`);
      result.interactions.tabs++;
      await visit(panel);
    }
  }
  await visit(main);
}

async function auditPage(context, entry, screenshot) {
  const page = await context.newPage();
  observe(page);
  const result = {
    route: entry.route, docname: entry.docname, title: entry.title,
    ids: new Set(), images: new Map(), interactions: { tabs: 0, dropdowns: 0 }, complete: false,
  };
  rendered.set(entry.route, result);
  try {
    const response = await page.goto(pageUrl(entry.route).href, { waitUntil: 'domcontentloaded', timeout: 60000 });
    result.status = response?.status();
    result.finalUrl = page.url();
    assert(response?.ok(), `Page returned HTTP ${response?.status()}`);
    assert.equal(routeForUrl(new URL(page.url())), entry.route, 'Page redirected to a different route.');
    await page.locator('main h1').first().waitFor({ state: 'visible', timeout: 30000 });
    await capture(page, result);
    const normalized = text => String(text).replace(/\s+/g, ' ').trim();
    assert(result.headings.some(title => normalized(title) === normalized(entry.title)),
      `Expected H1 ${JSON.stringify(entry.title)}; received ${JSON.stringify(result.headings)}`);
    await exerciseControls(page, result);
    for (const anchor of entry.anchors) {
      if (!result.ids.has(anchor)) report.failures.push({ kind: 'missing-anchor', route: entry.route, anchor });
    }
    for (const image of result.images.values()) {
      if (!image.loaded) report.failures.push({ kind: 'image', route: entry.route, src: image.src });
    }
    if (screenshot) {
      await page.screenshot({ path: path.join(artifactRoot, screenshot + '.png'), fullPage: false });
      report.screenshots.push({ category: screenshot, route: entry.route, file: screenshot + '.png' });
    }
    result.complete = true;
  } catch (error) {
    result.error = error.message;
    report.failures.push({ kind: 'page', route: entry.route, message: error.message });
  } finally {
    report.interactions.tabs += result.interactions.tabs;
    report.interactions.dropdowns += result.interactions.dropdowns;
    await page.close();
  }
}

async function validateLinks(context) {
  const fetched = new Map();
  for (const link of links.values()) {
    let target = rendered.get(link.target);
    if (!target) {
      const url = new URL(link.url);
      url.hash = '';
      if (!fetched.has(url.href)) {
        try {
          const response = await context.request.get(url.href, { timeout: 30000, maxRedirects: 5 });
          fetched.set(url.href, {
            ok: response.ok(), status: response.status(), url: response.url(),
            contentType: response.headers()['content-type'] ?? '',
          });
          await response.dispose();
        } catch (error) { fetched.set(url.href, { ok: false, error: error.message }); }
      }
      const response = fetched.get(url.href);
      if (!response.ok) {
        report.failures.push({ kind: 'link', ...link, response });
        continue;
      }
      target = rendered.get(routeForUrl(new URL(response.url)));
      if (!target && !link.download && /text\/html/i.test(response.contentType)) {
        report.failures.push({ kind: 'unlisted-page', ...link, response });
        continue;
      }
      if (!target) continue; // A verified download or other non-HTML resource.
    }
    if (!target.complete) {
      report.failures.push({ kind: 'incomplete-link-target', ...link });
      continue;
    }
    let fragment;
    try { fragment = fragmentId(link.hash); } catch {
      report.failures.push({ kind: 'invalid-fragment', ...link });
      continue;
    }
    if (fragment && !target.ids.has(fragment)) report.failures.push({ kind: 'fragment', ...link });
  }
}

async function exerciseCrossLink(context, entry) {
  const page = await context.newPage();
  observe(page);
  try {
    await page.goto(pageUrl(entry.route).href, { waitUntil: 'domcontentloaded' });
    const candidates = page.locator('main a[href]');
    for (let index = 0; index < await candidates.count(); index++) {
      const candidate = candidates.nth(index);
      if (!await candidate.isVisible() || await candidate.getAttribute('target') === '_blank') continue;
      const url = new URL(await candidate.getAttribute('href'), page.url());
      const route = routeForUrl(url);
      if (!rendered.get(route)?.complete || route === entry.route) continue;
      await candidate.click();
      await page.waitForURL(actual => routeForUrl(actual) === route && actual.hash === url.hash);
      await page.locator('main h1').first().waitFor({ state: 'visible' });
      if (url.hash) {
        const id = fragmentId(url.hash);
        if (id) await page.waitForFunction(anchor => Boolean(document.getElementById(anchor)), id);
      }
      report.interactions.crossLinks++;
      return;
    }
  } catch (error) { report.failures.push({ kind: 'cross-link', route: entry.route, message: error.message }); }
  finally { await page.close(); }
}

try {
  const manifest = JSON.parse(await readFile(manifestPath, 'utf8'));
  assert(Array.isArray(manifest.pages) && manifest.pages.length, 'Manifest must contain a nonempty pages array.');
  for (const entry of manifest.pages) {
    assert(typeof entry.docname === 'string' && typeof entry.title === 'string' && entry.title.trim(),
      'Each manifest page needs a docname and title.');
    assert(typeof entry.route === 'string' && entry.route.startsWith('/') && !entry.route.startsWith('//'),
      `Invalid manifest route: ${entry.route}`);
    assert(Array.isArray(entry.anchors) && entry.anchors.every(anchor => typeof anchor === 'string'),
      `Invalid manifest anchors: ${entry.docname}`);
    assert.equal(normalizePath(entry.route), entry.route, `Noncanonical route: ${entry.route}`);
    assert(!/[?#]/.test(entry.route), `Manifest route must not contain a query or fragment: ${entry.route}`);
    assert(!routes.has(entry.route), `Duplicate manifest route: ${entry.route}`);
    routes.set(entry.route, entry);
  }
  expectedPages = routes.size;
  browser = await chromium.launch({ executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE, headless: true });
  const context = await browser.newContext({ viewport: { width: 1440, height: 1000 } });
  context.setDefaultTimeout(15000);
  const screenshots = new Map();
  for (const entry of routes.values()) {
    const category = screenshotCategory(entry);
    if (category && !screenshots.has(category)) screenshots.set(category, entry);
  }
  const screenshotRoutes = new Map([...screenshots].map(([category, entry]) => [entry.route, category]));
  const entries = [...routes.values()];
  let next = 0;
  let attempted = 0;
  await Promise.all(Array.from({ length: Math.min(concurrency, entries.length) }, async () => {
    while (next < entries.length) {
      const entry = entries[next++];
      await auditPage(context, entry, screenshotRoutes.get(entry.route));
      attempted++;
      if (attempted % 10 === 0 || attempted === entries.length) {
        const count = [...rendered.values()].filter(result => result.complete).length;
        console.log(`Attempted ${attempted}/${expectedPages} manifest pages; ${count} completed successfully.`);
      }
    }
  }));
  await validateLinks(context);
  for (const entry of screenshots.values()) await exerciseCrossLink(context, entry);
  assert(report.interactions.crossLinks > 0 || routes.size === 1, 'No representative internal cross-link could be exercised.');
} catch (error) { report.failures.push({ kind: 'audit', message: error.stack ?? error.message }); }
finally {
  await browser?.close();
  report.pages = [...rendered.values()].map(result => ({
    ...result, ids: [...result.ids], images: [...result.images.values()],
  }));
  report.links = [...links.values()];
  const completePages = report.pages.filter(page => page.complete).length;
  if (completePages !== expectedPages || expectedPages === 0) {
    report.failures.push({ kind: 'incomplete-crawl', expected: expectedPages, completed: completePages });
  }
  report.finishedAt = new Date().toISOString();
  report.summary = {
    expectedPages, attemptedPages: report.pages.length, completePages,
    expectedAnchors: [...routes.values()].reduce((count, page) => count + page.anchors.length, 0),
    renderedAnchors: report.pages.reduce((count, page) => count + page.ids.length, 0),
    uniqueInternalLinks: links.size, internalLinkOccurrences: linkOccurrences,
    externalLinksNotFetched: externalLinks.size, screenshots: report.screenshots.length,
    interactions: report.interactions, failures: report.failures.length,
    browserErrors: report.browserErrors.length, consoleErrors: report.consoleErrors.length,
    failedResources: report.failedResources.length,
    passed: completePages === expectedPages && expectedPages > 0 && report.failures.length === 0
      && report.browserErrors.length === 0 && report.consoleErrors.length === 0 && report.failedResources.length === 0,
  };
  await writeFile(path.join(artifactRoot, 'browser.json'), JSON.stringify(report, null, 2) + '\n');
  console.log(JSON.stringify(report.summary));
  console.log(`Report: ${path.join(artifactRoot, 'browser.json')}`);
  process.exitCode = report.summary.passed ? 0 : 1;
}
