// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
import { present, transform } from '../framework.ts';
import type { API, HostProtocol, State, Selection, Commands } from '../framework.ts';
import { closeAfterTest, firstFrameTimeout, installBrowserAssertions, waitForFirstFrame } from './assertions.ts';
import { browserAPI, inspectPrims } from './api.ts';
import type { Page } from 'playwright';
declare const _pageEvaluate: Page['evaluate'];
type PageFunction<T, R> = Parameters<typeof _pageEvaluate<R, T>>[0];

import test from 'node:test';
import assert from 'node:assert/strict';
import { join } from 'node:path';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { chromium, _electron as electron } from 'playwright';
import { createRequire } from 'node:module';

test(
  'Viewer authors, routes tool shortcuts, manipulates physics, and updates an attached camera while stopped',
  { timeout: 240_000 + firstFrameTimeout },
  async (t) => {
    const url = process.env.SIM_VIEWER_TEST_URL;
    assert.ok(url, 'Use a dedicated falling-cube host with --presentation http --content-writes');
    const native = process.env.SIM_VIEWER_TEST_ELECTRON === '1';
    const address = new URL(url);
    const browser = native
      ? await electron.launch({
          executablePath: createRequire(import.meta.url)('electron'),
          args: ['--no-sandbox', join(process.cwd(), 'source/applications/apps/sim_viewer/client')],
          env: {
            ...process.env,
            SIM_VIEWER_ATTACH_URL: address.origin,
            SIM_VIEWER_ATTACH_TOKEN: address.searchParams.get('token') ?? '',
          },
        })
      : await chromium.launch();
    closeAfterTest(
      t,
      'editing',
      () => page,
      () => browser.close(),
    );
    const page =
      'firstWindow' in browser
        ? await browser.firstWindow()
        : await browser.newPage({ viewport: { width: 1400, height: 900 } });
    await installBrowserAssertions(page);
    if ('evaluate' in browser)
      await browser.evaluate(({ BrowserWindow }) => BrowserWindow.getAllWindows()[0]!.setSize(1400, 900));
    const exportDir = await mkdtemp(join(tmpdir(), 'sim-viewer-save-as-'));
    t.after(() => rm(exportDir, { recursive: true, force: true }));
    page.setDefaultTimeout(30_000);
    const errors: string[] = [];
    page.on('pageerror', (error) => errors.push(error.message));
    // Await asynchronous predicates in Node; some bundled browser runtimes treat their Promise as truthy.
    const waitFor = async <T = undefined>(
      predicate: PageFunction<T, unknown>,
      argument?: T,
      { timeout = 30_000 } = {},
    ) => {
      const deadline = Date.now() + timeout;
      while (Date.now() < deadline) {
        try {
          if (await page.evaluate(predicate, argument as T)) return;
        } catch (error) {
          if (!(error instanceof Error) || !error.message.includes('world is loading')) throw error;
        }
        await page.waitForTimeout(50);
      }
      const inspection = await page.evaluate(() => document.querySelector<HTMLElement>('#property-body')?.innerText);
      assert.fail(`Timed out waiting for ${predicate.toString()}; live inspection: ${inspection}`);
    };
    if (!native) await page.goto(url);
    await waitForFirstFrame(page);
    await waitFor(async () => Boolean(((await import('/' + 'api.js')) as typeof API).session()));
    await page.locator('.viewport-pane[data-view="0"] canvas.viewport-image:not([hidden])').waitFor();
    const call = browserAPI(page);
    const waitState = (runState: string) =>
      waitFor(async (expected) => {
        const sim = ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
          await ((await import('/' + 'api.js')) as typeof API).state(),
          'simulation state',
        );
        const displayed = ((await import('/' + 'state.js')) as typeof State).get('sim');
        return (
          sim.run_state === expected &&
          !sim.resetting &&
          !sim.scene.loading &&
          displayed?.generation === sim.generation &&
          displayed?.run_state === expected
        );
      }, runState);
    await waitState('stopped');
    assert.equal(await page.locator('.authoring-controls').count(), 0);
    assert.equal(await page.getByRole('button', { name: 'Edit', exact: true }).count(), 0);
    assert.equal(Object.hasOwn(await call('editing'), 'history'), false);
    await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).set(['/World/Cube']));
    assert.equal(
      await page.getByRole('button', { name: 'Selection', exact: true }).getAttribute('aria-pressed'),
      'true',
    );
    assert.equal(await page.locator('.transform-gizmo:not([hidden])').count(), 0);
    assert.equal(
      await page.locator('canvas.viewport-image:not([hidden])').evaluate((node) => getComputedStyle(node).cursor),
      'default',
    );
    await page.getByRole('button', { name: 'Translate — Local', exact: true }).click();
    assert.equal(
      await page.getByRole('button', { name: 'Selection', exact: true }).getAttribute('aria-pressed'),
      'false',
    );
    const prim = await inspectPrims(page, ['/World/Cube']);
    assert.equal(present(prim.attributes.find((row) => row.name === 'xformOp:translate')).type_name, 'double3');
    await call('writeProperty', '/World/Cube', 'xformOp:translate', [0, 0, 2]);
    await waitFor(
      () =>
        document.querySelector<HTMLCanvasElement>('canvas.viewport-image:not([hidden])')?.frameMetadata?.capture
          ?.transforms?.['/World/Cube']?.[14] === 2,
    );
    const settledCubeX = async () => {
      let value,
        changed = Date.now();
      const deadline = Date.now() + 10_000;
      while (Date.now() < deadline) {
        const next = present((await call('editing', ['/World/Cube'])).world_matrix)[12];
        if (next !== value) {
          value = next;
          changed = Date.now();
        } else if (Date.now() - changed >= 200) return value;
        await page.waitForTimeout(50);
      }
      assert.fail('The drag pose did not settle before the next modifier transition');
    };
    const dragAxis = async (axis: 0 | 1, distance: number, checkFine = false) => {
      const handle = page
        .locator(`.transform-gizmo:not([hidden]) [data-axis="${axis}"][data-kind="axis"][data-mode="Move"]`)
        .last();
      try {
        await handle.waitFor();
      } catch (error) {
        const detail = await page.evaluate(async () => ({
          selection: ((await import('/' + 'selection.js')) as typeof Selection).get(),
          editing: await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube']),
          overlay: document.querySelector<HTMLElement>('.live-transform')?.textContent,
          capture: document.querySelector<HTMLCanvasElement>('canvas.viewport-image:not([hidden])')?.frameMetadata
            ?.capture,
        }));
        throw new Error(`Gizmo did not appear: ${JSON.stringify(detail)}`, { cause: error });
      }
      await waitFor(
        () =>
          window.testPresent(document.querySelector<SVGSVGElement>('.transform-gizmo svg')).dataset.captureId ===
          window.testPresent(
            window.testPresent(document.querySelector<HTMLCanvasElement>('canvas.viewport-image:not([hidden])'))
              .frameMetadata,
          ).capture.capture_id,
      );
      const { start, end } = await handle.evaluate((node: SVGGeometryElement, distance) => {
        const a = node.getPointAtLength(node.getTotalLength() * 0.65);
        const b = node.getPointAtLength(node.getTotalLength() * 0.9);
        const rect = window
          .testPresent(document.querySelector<SVGSVGElement>('.transform-gizmo svg'))
          .getBoundingClientRect();
        const length = Math.hypot(b.x - a.x, b.y - a.y);
        return {
          start: [rect.left + a.x, rect.top + a.y] as [number, number],
          end: [
            rect.left + a.x + ((b.x - a.x) / length) * distance,
            rect.top + a.y + ((b.y - a.y) / length) * distance,
          ] as [number, number],
        };
      }, distance);
      // A foreshortened axis can project behind another handle. Verify what a user actually hits.
      const hit = await page.evaluate(
        ([x, y]) => document.elementFromPoint(x, y)?.closest('[data-kind="axis"]')?.getAttribute('data-axis'),
        start,
      );
      assert.equal(hit, String(axis), 'The requested axis must be visible at the drag point');
      await page.mouse.move(...start);
      await page.mouse.down();
      assert.match(
        present(await page.locator('.live-transform').textContent()),
        /Mouse captured/,
        'Dragging must hit the projected handle',
      );
      if (checkFine) {
        const midpoint: [number, number] = [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2];
        const direction: [number, number] = [(end[0] - start[0]) / distance, (end[1] - start[1]) / distance];
        await page.mouse.move(...midpoint, { steps: 6 });
        await waitFor(
          async () =>
            window.testPresent(
              (await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube'])).world_matrix,
            )[12] > 0.1,
        );
        const beforeFine = await settledCubeX();
        await page.keyboard.down('Shift');
        await page.mouse.move(midpoint[0] + direction[0] * 10, midpoint[1] + direction[1] * 10, { steps: 2 });
        await waitFor(
          async (before) =>
            Math.abs(
              window.testPresent(
                (await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube'])).world_matrix,
              )[12] - before,
            ) > 1e-5,
          beforeFine,
        );
        const fine = await settledCubeX();
        assert.ok(
          fine > beforeFine && fine - beforeFine < beforeFine / 5,
          `Pressing Shift must preserve the pose and slow only new movement: ${beforeFine} -> ${fine}`,
        );
        await page.keyboard.up('Shift');
        await page.mouse.move(midpoint[0] + direction[0] * 11, midpoint[1] + direction[1] * 11);
        await waitFor(
          async (before) =>
            Math.abs(
              window.testPresent(
                (await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube'])).world_matrix,
              )[12] - before,
            ) > 1e-5,
          fine,
        );
        const released = await settledCubeX();
        assert.ok(
          released > fine && released - fine < beforeFine / 5,
          `Releasing Shift must not rescale prior movement: ${fine} -> ${released}`,
        );
      }
      await page.mouse.move(...end, { steps: 12 });
      await page.mouse.up();
      await waitFor(() => window.testPresent(document.querySelector<HTMLElement>('.live-transform')).hidden);
      const error = await page.evaluate(async () => ((await import('/' + 'state.js')) as typeof State).get('error'));
      assert.notEqual(error?.source, 'manipulation', error?.message);
    };
    const stoppedTime = await page.evaluate(
      async () =>
        ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
          await ((await import('/' + 'api.js')) as typeof API).state(),
          'simulation state',
        ).sim_time_ns,
    );
    const stoppedOrdinal = await page
      .locator('canvas.viewport-image:not([hidden])')
      .evaluate((c: HTMLCanvasElement) => window.testPresent(c.frameMetadata).capture.capture_id);
    await dragAxis(0, 90, true);
    await page.getByRole('button', { name: 'Rotate — Local', exact: true }).click();
    const ring = page.locator('.transform-gizmo [data-axis="2"][data-mode="Rotate"]').last();
    await ring.waitFor();
    const points = await ring.evaluate((node: SVGGeometryElement) => {
      const rect = window
        .testPresent(document.querySelector<SVGSVGElement>('.transform-gizmo svg'))
        .getBoundingClientRect();
      return [0.1, 0.22].map((fraction) => {
        const point = node.getPointAtLength(node.getTotalLength() * fraction);
        return [rect.left + point.x, rect.top + point.y] as [number, number];
      });
    });
    await page.mouse.move(...present(points[0]));
    await page.mouse.down();
    await page.mouse.move(...present(points[1]), { steps: 12 });
    await page.mouse.up();
    await waitFor(() => window.testPresent(document.querySelector<HTMLElement>('.live-transform')).hidden);
    if (process.env.SIM_VIEWER_TEST_SCREENSHOT) await page.screenshot({ path: process.env.SIM_VIEWER_TEST_SCREENSHOT });
    await page.getByRole('button', { name: 'Translate — Local', exact: true }).click();
    const authored = await inspectPrims(page, ['/World/Cube']);
    const authoredMatrix = transform(
      present(authored.attributes.find((row) => row.name === 'xformOp:transform')).value,
      'authored matrix',
    );
    assert.ok(authoredMatrix[12] > 0.5, JSON.stringify(authoredMatrix));
    assert.ok(Math.abs(authoredMatrix[1]) > 0.1, 'The 3D rotation ring must author rotation');
    assert.equal(
      await page.evaluate(
        async () =>
          ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
            await ((await import('/' + 'api.js')) as typeof API).state(),
            'simulation state',
          ).sim_time_ns,
      ),
      stoppedTime,
    );
    assert.notEqual(
      await page
        .locator('canvas.viewport-image:not([hidden])')
        .evaluate((c: HTMLCanvasElement) => window.testPresent(c.frameMetadata).capture.capture_id),
      stoppedOrdinal,
    );
    assert.equal(await page.getByLabel('Save authored scene as').count(), 0);
    await page.getByRole('button', { name: 'Scale', exact: true }).click();
    const uniform = page.locator('.transform-gizmo [data-kind="uniform"]');
    await uniform.waitFor();
    const box = await uniform.boundingBox();
    await page.mouse.move(present(box).x + present(box).width / 2, present(box).y + present(box).height / 2);
    await page.mouse.down();
    await page.mouse.move(present(box).x + present(box).width / 2 + 40, present(box).y + present(box).height / 2 - 40, {
      steps: 12,
    });
    await page.mouse.up();
    await waitFor(() => window.testPresent(document.querySelector<HTMLElement>('.live-transform')).hidden);
    const scaled = await inspectPrims(page, ['/World/Cube']);
    const scaledMatrix = transform(
      present(scaled.attributes.find((row) => row.name === 'xformOp:transform')).value,
      'scaled matrix',
    );
    assert.ok(Math.hypot(...scaledMatrix.slice(0, 3)) > Math.hypot(...authoredMatrix.slice(0, 3)) * 1.5);
    // Restore the unscaled authored pose through a normal property edit.
    await call('writeProperty', '/World/Cube', 'xformOp:transform', authoredMatrix);
    // Start in a text field: clicking the picture must transfer actual keyboard focus,
    // even though the camera/picking handler prevents the pointer event's default action.
    await page.locator('#stage-filter').focus();
    await page.keyboard.press('q');
    assert.equal(await page.locator('#stage-filter').inputValue(), 'q');
    await page.locator('#stage-filter').fill('');
    await page.locator('canvas.viewport-image:not([hidden])').click({ button: 'right' });
    assert.equal(
      await page.evaluate(() => Boolean(window.testPresent(document.activeElement).closest('.viewport-pane'))),
      true,
    );
    for (const [key, tool] of [
      ['q', 'Selection'],
      ['w', 'Translate — Local'],
      ['e', 'Rotate — Local'],
      ['r', 'Scale'],
      ['q', 'Selection'],
      ['w', 'Translate — Local'],
    ] as const) {
      await page.keyboard.press(key);
      assert.equal(await page.getByRole('button', { name: tool, exact: true }).getAttribute('aria-pressed'), 'true');
    }
    const viewportTab = page.locator('.dock-leaf:has(.viewport-pane[data-view="0"]) .dock-tab.active');
    await page.locator('#stage-filter').focus();
    await viewportTab.click();
    assert.equal(await viewportTab.evaluate((tab) => document.activeElement === tab), true);
    await page.keyboard.press('e');
    assert.equal(
      await page.getByRole('button', { name: 'Rotate — Local', exact: true }).getAttribute('aria-pressed'),
      'true',
    );
    await page.keyboard.press('w');
    assert.equal(
      await page.getByRole('button', { name: 'Translate — Local', exact: true }).getAttribute('aria-pressed'),
      'true',
    );
    await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).clear());
    await page.locator('li[data-path="/World/Cube"] .prim-name').click();
    await page.locator('#property-body .attr').first().waitFor();
    assert.equal(await page.locator('[data-live-pose]').count(), 0);
    await call('submit', 'play');
    await waitState('playing');
    // Playing authored edits rebuilds the world; the hierarchy drops the old generation's selection.
    await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).set(['/World/Cube']));
    await waitFor(async () => {
      const sim = ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
        await ((await import('/' + 'api.js')) as typeof API).state(),
        'simulation state',
      );
      return sim.sim_time_ns > 0 && !sim.resetting && !sim.scene.loading;
    });
    // Exercise live drag-and-release on the isolated falling cube.
    const block = '/World/Cube';
    let body;
    for (let attempt = 0; attempt < 100; attempt++) {
      try {
        body = await call('editing', [block]);
      } catch {
        /* A world replacement rejects nonblocking reads. */
      }
      if (body?.live) break;
      await page.waitForTimeout(100);
    }
    assert.equal(body?.live, true, JSON.stringify(body));
    const gesture = {
      paths: [block],
      space: 'Local' as const,
      generation: body.generation,
      gesture: 'falling-cube-browser-drag',
      authoring: false,
    };
    const captured = await call('manipulate', { ...gesture, action: 'begin', sequence: 0 });
    const lifted: [number, number, number] = [...captured.position];
    lifted[2] += 4;
    await call('manipulate', {
      ...gesture,
      action: 'update',
      sequence: 1,
      position: lifted,
      orientation: captured.orientation,
    });
    // Keep the lease alive until the body reaches its target, just as a held UI drag does.
    let sequence = 2;
    const liftedDeadline = Date.now() + 30_000;
    while (true) {
      await call('manipulate', { ...gesture, action: 'heartbeat', sequence: sequence++ });
      if (present((await call('editing', [block])).world_matrix)[14] > lifted[2] - 0.1) break;
      assert.ok(Date.now() < liftedDeadline, 'The held block must reach its requested height');
      await page.waitForTimeout(50);
    }
    await call('manipulate', { ...gesture, action: 'end', sequence });
    await waitFor(
      async ({ block, height }) => {
        const pose = await ((await import('/' + 'api.js')) as typeof API).editing([block]);
        return window.testPresent(pose.world_matrix)[14] < height - 0.5;
      },
      { block, height: lifted[2] },
    );
    await call('submit', 'pause');
    await waitState('paused');
    // Reset the drag-and-release motion and step once before testing handles at a known visible pose.
    await call('submit', 'stop');
    await waitState('stopped');
    await call('submit', 'step');
    await waitState('paused');
    await waitFor(
      () => window.testPresent(document.querySelector<HTMLButtonElement>('[data-transform-tool="Scale"]')).disabled,
    );
    await page.evaluate(async () => ((await import('/' + 'selection.js')) as typeof Selection).set(['/World/Cube']));
    await waitFor(async () => {
      try {
        return (await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube'])).live;
      } catch {
        return false;
      }
    });
    // Local X can project onto Z from this camera. Drag the unobstructed Y handle instead.
    // The second row of the USD transform gives the local Y axis in world coordinates.
    const start = present((await call('editing', ['/World/Cube'])).world_matrix);
    assert.ok(Math.abs(start[4]) > 0.1, 'The cube must still be rotated');
    await dragAxis(1, 25);
    const before = present((await call('editing', ['/World/Cube'])).world_matrix);
    const dx = before[12] - start[12];
    const dy = before[13] - start[13];
    assert.ok(dx * start[4] + dy * start[5] > 0.1, 'Local Y must advance along the rotated cube');
    assert.ok(Math.abs(dx * start[5] - dy * start[4]) < 0.001, 'Local Y must follow the rotated axis');
    assert.ok(Math.abs(before[14] - start[14]) < 0.001, 'Local Y must preserve height');
    const canvas = page.locator('.viewport-pane[data-view="0"] canvas.viewport-image:not([hidden])');
    const pixelsBefore = await canvas.evaluate((canvas: HTMLCanvasElement) => canvas.toDataURL());
    const captureBefore = await canvas.evaluate(
      (canvas: HTMLCanvasElement) => window.testPresent(canvas.frameMetadata).capture.capture_id,
    );
    const time = await page.evaluate(
      async () =>
        ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
          await ((await import('/' + 'api.js')) as typeof API).state(),
          'simulation state',
        ).sim_time_ns,
    );
    // The cube was rotated above. Re-select Translate to drag along the world X axis.
    await page.getByRole('button', { name: 'Translate — Local', exact: true }).click();
    await page.getByRole('button', { name: 'Translate — World', exact: true }).waitFor();
    await dragAxis(0, 90);
    await waitFor(async (x) => {
      const data = await ((await import('/' + 'api.js')) as typeof API).editing(['/World/Cube']);
      return window.testPresent(data.world_matrix)[12] > x + 0.5;
    }, before[12]);
    const after = present((await call('editing', ['/World/Cube'])).world_matrix);
    assert.ok(Math.abs(after[13] - before[13]) < 0.001, 'World X must preserve Y');
    assert.ok(Math.abs(after[14] - before[14]) < 0.001, 'World X must preserve height');
    assert.equal(
      await page.evaluate(
        async () =>
          ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
            await ((await import('/' + 'api.js')) as typeof API).state(),
            'simulation state',
          ).sim_time_ns,
      ),
      time,
    );
    await waitFor((capture) => {
      const canvas = document.querySelector<HTMLCanvasElement>(
        '.viewport-pane[data-view="0"] canvas.viewport-image:not([hidden])',
      );
      return window.testPresent(window.testPresent(canvas).frameMetadata).capture.capture_id !== capture;
    }, captureBefore);
    await waitFor((before) => {
      const canvas = document.querySelector<HTMLCanvasElement>(
        '.viewport-pane[data-view="0"] canvas.viewport-image:not([hidden])',
      );
      return window.testPresent(canvas).toDataURL() !== before;
    }, pixelsBefore);
    const stopGeneration = (await call('editing')).generation;
    await call('submit', 'stop');
    await waitState('stopped');
    await waitFor(async (generation) => {
      const sim = ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
        await ((await import('/' + 'api.js')) as typeof API).state(),
        'simulation state',
      );
      return sim.generation > generation && !sim.resetting && !sim.scene.loading;
    }, stopGeneration);
    const reset = await inspectPrims(page, ['/World/Cube']);
    assert.deepEqual(present(reset.attributes.find((row) => row.name === 'xformOp:transform')).value, authoredMatrix);
    const fileMenu = page.getByRole('button', { name: 'File', exact: true });
    const save = page.getByRole('menuitem', { name: 'Save As…', exact: true });
    const deadline = Date.now() + 30_000;
    await fileMenu.click();
    // Menus sample availability when opened; authoring refresh finishes after the state poll.
    while (!(await save.isEnabled()) && Date.now() < deadline) {
      await page.keyboard.press('Escape');
      await page.waitForTimeout(50);
      await fileMenu.click();
    }
    await save.click();
    const saveDialog = page.getByRole('dialog', { name: 'Save As', exact: true });
    await saveDialog.getByLabel('Folder on simulation host').fill(exportDir);
    await saveDialog.getByRole('button', { name: 'Open folder', exact: true }).click();
    const exported = join(exportDir, 'edited.usda');
    await writeFile(exported, 'existing file');
    await saveDialog.getByLabel('File name', { exact: true }).fill('edited.usda');
    await saveDialog.getByRole('button', { name: 'Save', exact: true }).click();
    await waitFor(() => document.querySelector<HTMLElement>('.save-as-error')?.textContent.includes('existing files'));
    assert.equal(await readFile(exported, 'utf8'), 'existing file');
    await rm(exported);
    await saveDialog.getByRole('button', { name: 'Save', exact: true }).click();
    await saveDialog.waitFor({ state: 'detached' });
    assert.match(await readFile(exported, 'utf8'), /xformOp:transform/);
    await call('openScene', exported);
    await waitFor(async (exported) => {
      const sim = ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
        await ((await import('/' + 'api.js')) as typeof API).state(),
        'simulation state',
      );
      return sim.scene.path === exported && !sim.scene.loading && !sim.resetting && !sim.failure;
    }, exported);
    const savedPrim = await inspectPrims(page, ['/World/Cube']);
    assert.deepEqual(
      present(savedPrim.attributes.find((row) => row.name === 'xformOp:transform')).value,
      authoredMatrix,
    );
    await call('openScene', join(process.cwd(), 'source/applications/apps/sim_viewer/host/scenes/pyramid.usda'));
    await waitFor(
      async () => {
        const sim = ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
          await ((await import('/' + 'api.js')) as typeof API).state(),
          'simulation state',
        );
        return sim.scene.path.endsWith('/pyramid.usda') && !sim.scene.loading && !sim.resetting && !sim.failure;
      },
      null,
      { timeout: 90_000 },
    );
    await page.evaluate(async () => ((await import('/' + 'commands.js')) as typeof Commands).dispatch('viewport'));
    const attachedView = page.locator('.viewport-pane[data-view="1"]');
    await attachedView.locator('canvas.viewport-image:not([hidden])').waitFor();
    await attachedView.locator('.camera-select').selectOption('camera:/World/Projectile/Camera');
    const attachedCanvas = attachedView.locator('canvas.viewport-image:not([hidden])');
    await waitFor(
      () =>
        window.testPresent(document.querySelector<HTMLSelectElement>('.viewport-pane[data-view="1"] .camera-select'))
          .value === 'camera:/World/Projectile/Camera' &&
        document
          .querySelector<HTMLCanvasElement>('.viewport-pane[data-view="1"] canvas.viewport-image:not([hidden])')
          ?.frameMetadata?.capture?.source?.includes('/Render/Product'),
    );
    const attachedBefore = await attachedCanvas.evaluate((canvas: HTMLCanvasElement) => ({
      pixels: Array.from(
        window.testPresent(canvas.getContext('2d')).getImageData(0, 0, canvas.width, canvas.height).data,
      ),
      capture: window.testPresent(canvas.frameMetadata).capture,
    }));
    const projectile = await call('editing', ['/World/Projectile']);
    const stoppedPyramidTime = await page.evaluate(
      async () =>
        ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
          await ((await import('/' + 'api.js')) as typeof API).state(),
          'simulation state',
        ).sim_time_ns,
    );
    const authoredGesture = {
      paths: ['/World/Projectile'],
      space: 'Local' as const,
      generation: projectile.generation,
      gesture: 'attached-camera',
      authoring: true,
    };
    const projectilePose = await call('manipulate', { ...authoredGesture, action: 'begin', sequence: 0 });
    await call('manipulate', {
      ...authoredGesture,
      action: 'update',
      sequence: 1,
      position: [5, -12, 4],
      orientation: projectilePose.orientation,
    });
    await call('manipulate', { ...authoredGesture, action: 'end', sequence: 2 });
    // A new frame or a few changed pixels is insufficient: the projectile can move
    // through a frozen camera image. Moving this far must change the view substantially.
    await waitFor((before) => {
      const canvas = document.querySelector<HTMLCanvasElement>(
        '.viewport-pane[data-view="1"] canvas.viewport-image:not([hidden])',
      );
      const pixels = window
        .testPresent(window.testPresent(canvas).getContext('2d'))
        .getImageData(0, 0, window.testPresent(canvas).width, window.testPresent(canvas).height).data;
      let difference = 0;
      for (let i = 0; i < pixels.length; i += 4) {
        for (let channel = 0; channel < 3; channel++)
          difference += Math.abs(
            window.testPresent(pixels[i + channel]) - window.testPresent(before.pixels[i + channel]),
          );
      }
      return (
        window.testPresent(window.testPresent(canvas).frameMetadata).capture.capture_id !== before.capture.capture_id &&
        difference / (pixels.length * 0.75) > 10
      );
    }, attachedBefore);
    assert.equal(
      await page.evaluate(
        async () =>
          ((await import('/' + 'host-protocol.js')) as typeof HostProtocol).simulationState(
            await ((await import('/' + 'api.js')) as typeof API).state(),
            'simulation state',
          ).sim_time_ns,
      ),
      stoppedPyramidTime,
    );
    // Close the extra view before the remaining single-viewport navigation checks.
    await page.locator('.dock-leaf:has(.viewport-pane[data-view="1"]) .dock-tab.active .dock-tab-close').click();
    await page.getByRole('button', { name: 'Selection', exact: true }).click();
    const surface = await page.locator('canvas.viewport-image:not([hidden])').boundingBox();
    await page.mouse.move(
      present(surface).x + present(surface).width / 2,
      present(surface).y + present(surface).height / 2,
    );
    await page.mouse.down({ button: 'right' });
    await page.keyboard.press('w');
    assert.equal(
      await page.getByRole('button', { name: 'Selection', exact: true }).getAttribute('aria-pressed'),
      'true',
      'W during mouse-look must navigate instead of selecting Translate',
    );
    await page.mouse.up({ button: 'right' });
    assert.deepEqual(errors, []);
  },
);
