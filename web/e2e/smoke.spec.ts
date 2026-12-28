import { expect, test, type Page } from '@playwright/test';

interface CapturedGlWindow extends Window {
  __capturedWebGL2?: WebGL2RenderingContext;
  __capturedLoseCtx?: WEBGL_lose_context | null;
  __capturedGlErrors?: number[];
}

interface CanvasPixelStats {
  width: number;
  height: number;
  contextLost: boolean;
  glError: number;
  nonBackdropCount: number;
  substrateCount: number;
  copperRedCount: number;
  copperBlueCount: number;
  outlineYellowCount: number;
  hash: number;
}

/**
 * Test-only init script that wraps `HTMLCanvasElement.prototype.getContext` to capture the
 * `WebGL2RenderingContext` and inject `preserveDrawingBuffer: true` — enabling zero-backdoor
 * `gl.readPixels` inspection without production test flags or golden PNGs.
 */
async function installWebGL2Capture(page: Page): Promise<void> {
  await page.addInitScript(() => {
    const origGetContext = HTMLCanvasElement.prototype.getContext;
    HTMLCanvasElement.prototype.getContext = function (
      this: HTMLCanvasElement,
      contextId: string,
      options?: unknown,
    ): RenderingContext | null {
      if (contextId === 'webgl2') {
        const merged =
          options && typeof options === 'object'
            ? { ...(options as Record<string, unknown>), preserveDrawingBuffer: true }
            : { preserveDrawingBuffer: true };
        const ctx = origGetContext.call(this, contextId, merged) as WebGL2RenderingContext | null;
        if (ctx) {
          (window as CapturedGlWindow).__capturedWebGL2 = ctx;
        }
        return ctx;
      }
      return origGetContext.call(
        this,
        contextId as Parameters<typeof origGetContext>[0],
        options as Parameters<typeof origGetContext>[1],
      );
    } as typeof HTMLCanvasElement.prototype.getContext;
  });
}

async function readCanvasStats(page: Page): Promise<CanvasPixelStats> {
  return page.evaluate(() => {
    const gl = (window as CapturedGlWindow).__capturedWebGL2;
    if (!gl) {
      throw new Error('No captured WebGL2RenderingContext on window.__capturedWebGL2');
    }
    if (gl.isContextLost()) {
      return {
        width: 0,
        height: 0,
        contextLost: true,
        glError: 0,
        nonBackdropCount: 0,
        substrateCount: 0,
        copperRedCount: 0,
        copperBlueCount: 0,
        outlineYellowCount: 0,
        hash: 0,
      };
    }

    const width = gl.drawingBufferWidth;
    const height = gl.drawingBufferHeight;
    const pixels = new Uint8Array(width * height * 4);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.readPixels(0, 0, width, height, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
    const glError = gl.getError();
    if (glError !== 0) {
      const win = window as CapturedGlWindow;
      win.__capturedGlErrors = win.__capturedGlErrors ?? [];
      win.__capturedGlErrors.push(glError);
    }

    let nonBackdropCount = 0;
    let substrateCount = 0;
    let copperRedCount = 0;
    let copperBlueCount = 0;
    let outlineYellowCount = 0;
    let hash = 2166136261 >>> 0;

    // Backdrop: #0f172a (15, 23, 42); Substrate: #0d2219 (13, 34, 25)
    for (let i = 0; i < pixels.length; i += 4) {
      const r = pixels[i]!;
      const g = pixels[i + 1]!;
      const b = pixels[i + 2]!;

      const backdropDist = Math.abs(r - 15) + Math.abs(g - 23) + Math.abs(b - 42);
      if (backdropDist > 8) {
        nonBackdropCount++;
      }

      if (Math.abs(r - 13) <= 6 && Math.abs(g - 34) <= 6 && Math.abs(b - 25) <= 6) {
        substrateCount++;
      } else if (r > 160 && r - g > 55 && r - b > 55) {
        copperRedCount++;
      } else if (b > 140 && b - r > 50) {
        copperBlueCount++;
      } else if (r > 180 && g > 140 && b < 80) {
        outlineYellowCount++;
      }

      // Strided FNV-1a fingerprint (every 4th pixel) keeps readback fast while catching local diffs.
      if ((i & 15) === 0) {
        hash ^= r;
        hash = Math.imul(hash, 16777619) >>> 0;
        hash ^= g;
        hash = Math.imul(hash, 16777619) >>> 0;
        hash ^= b;
        hash = Math.imul(hash, 16777619) >>> 0;
      }
    }

    return {
      width,
      height,
      contextLost: false,
      glError,
      nonBackdropCount,
      substrateCount,
      copperRedCount,
      copperBlueCount,
      outlineYellowCount,
      hash,
    };
  });
}

async function waitForRenderedBoard(page: Page): Promise<CanvasPixelStats> {
  let lastStats: CanvasPixelStats | null = null;
  await expect
    .poll(
      async () => {
        lastStats = await readCanvasStats(page);
        return (
          !lastStats.contextLost &&
          lastStats.glError === 0 &&
          lastStats.nonBackdropCount > 1000 &&
          lastStats.substrateCount > 500
        );
      },
      { timeout: 20_000 },
    )
    .toBe(true);
  return lastStats!;
}

test.describe('WebGL2 PCB Viewer smoke suite', () => {
  let consoleErrors: string[] = [];
  let pageErrors: string[] = [];

  test.beforeEach(async ({ page }) => {
    consoleErrors = [];
    pageErrors = [];
    page.on('console', (msg) => {
      if (msg.type() === 'error') {
        consoleErrors.push(msg.text());
      }
    });
    page.on('pageerror', (err) => {
      pageErrors.push(err.message);
    });
    await installWebGL2Capture(page);
  });

  test.afterEach(async ({ page }) => {
    const glErrors = await page.evaluate(() => {
      const win = window as CapturedGlWindow;
      const recorded = [...(win.__capturedGlErrors ?? [])];
      const gl = win.__capturedWebGL2;
      if (gl && !gl.isContextLost()) {
        const err = gl.getError();
        if (err !== 0) recorded.push(err);
      }
      return recorded;
    });
    expect(glErrors, 'WebGL2 gl.getError() should never report a non-zero error').toEqual([]);
    expect(consoleErrors, 'No console.error messages expected').toEqual([]);
    expect(pageErrors, 'No uncaught pageerror exceptions expected').toEqual([]);
  });

  test('1. kick_drum default boot + rendered copper/substrate color probe + strict /viewer/ mount', async ({
    page,
    request,
  }) => {
    const rootRes = await request.get('/');
    expect(rootRes.status()).toBe(404);

    await page.goto('/viewer/');

    const fixtureSelect = page.getByLabel('Fixture');
    await expect(fixtureSelect).toHaveValue('kick_drum');

    const statusBadge = page.locator('.status-badge');
    await expect(statusBadge).toHaveAttribute('data-status', 'idle');
    await expect(statusBadge).toContainText('Idle · KiCad Reference');

    const stats = await waitForRenderedBoard(page);
    expect(stats.width).toBeGreaterThan(200);
    expect(stats.height).toBeGreaterThan(200);
    expect(stats.substrateCount).toBeGreaterThan(500);
    expect(stats.copperRedCount + stats.copperBlueCount).toBeGreaterThan(100);
    expect(stats.outlineYellowCount).toBeGreaterThan(20);
  });

  test('2. drum_sequencer_riser deep-link + pcb-bench mode alias auto-route + invalid-fixture fallback banner', async ({
    page,
  }) => {
    await page.goto('/viewer/?fixture=drum_sequencer_riser&mode=shape-pathfinder');

    const fixtureSelect = page.getByLabel('Fixture');
    await expect(fixtureSelect).toHaveValue('drum_sequencer_riser');

    const shapeBtn = page.getByRole('button', { name: 'ShapeRouter' });
    await expect(shapeBtn).toHaveAttribute('aria-pressed', 'true');

    const statusBadge = page.locator('.status-badge');
    await expect(statusBadge).toHaveAttribute('data-status', 'finished', { timeout: 45_000 });
    await expect(page).toHaveURL(/\/viewer\/\?fixture=drum_sequencer_riser&mode=shape$/);

    const routedStats = await waitForRenderedBoard(page);
    expect(routedStats.copperRedCount + routedStats.copperBlueCount).toBeGreaterThan(50);

    await page.goto('/viewer/?fixture=does_not_exist');

    await expect(fixtureSelect).toHaveValue('kick_drum');
    await expect(statusBadge).toHaveAttribute('data-status', 'idle');

    const errorBanner = page.getByRole('alert');
    await expect(errorBanner).toBeVisible();
    await expect(errorBanner).toContainText('Unknown fixture "does_not_exist"');

    await page.getByRole('button', { name: 'Dismiss' }).click();
    await expect(errorBanner).toBeHidden();
  });

  test('3. post-run timeline scrubbing (<, >, slider) updates frame counter, EventMeta label, and pixels', async ({
    page,
  }) => {
    await page.goto('/viewer/?fixture=drum_sequencer_riser&mode=shape');

    const statusBadge = page.locator('.status-badge');
    await expect(statusBadge).toHaveAttribute('data-status', 'finished', { timeout: 45_000 });
    const finalStats = await waitForRenderedBoard(page);

    const prevBtn = page.getByRole('button', { name: 'Previous event' });
    const nextBtn = page.getByRole('button', { name: 'Next event' });
    const slider = page.getByLabel('Timeline frame');
    const counter = page.locator('.frame-counter');
    const eventLabel = page.locator('.event-label');

    await expect(prevBtn).toBeEnabled();
    await expect(slider).toBeEnabled();

    const finalCounterText = (await counter.textContent())?.trim() ?? '';
    const match = /^(\d+)\s*\/\s*(\d+)$/.exec(finalCounterText);
    expect(match, `Expected "<n> / <total>" counter, got "${finalCounterText}"`).not.toBeNull();
    const totalEvents = Number.parseInt(match![2]!, 10);
    expect(totalEvents).toBeGreaterThan(2);
    expect(Number.parseInt(match![1]!, 10)).toBe(totalEvents);

    const finalEventText = (await eventLabel.textContent())?.trim() ?? '';
    expect(finalEventText.length).toBeGreaterThan(0);

    // Step backward with '<'
    await prevBtn.click();
    await expect(counter).toHaveText(`${totalEvents - 1} / ${totalEvents}`);
    await expect(nextBtn).toBeEnabled();

    // Scrub slider to frame 0
    await slider.fill('0');
    await expect(counter).toHaveText(`1 / ${totalEvents}`);
    await expect(prevBtn).toBeDisabled();

    const firstEventText = (await eventLabel.textContent())?.trim() ?? '';
    expect(firstEventText.length).toBeGreaterThan(0);
    expect(firstEventText).not.toBe(finalEventText);

    await expect.poll(async () => (await readCanvasStats(page)).hash).not.toBe(finalStats.hash);

    // Step forward with '>'
    await nextBtn.click();
    await expect(counter).toHaveText(`2 / ${totalEvents}`);
  });

  test('4. layer checkbox and 1 keyboard shortcut toggle rendered layer pixels', async ({
    page,
  }) => {
    await page.goto('/viewer/');
    const statusBadge = page.locator('.status-badge');
    await expect(statusBadge).toHaveAttribute('data-status', 'idle');

    const initialStats = await waitForRenderedBoard(page);

    const firstLayerCheckbox = page.getByRole('checkbox', { name: /\[1\]/ });
    await expect(firstLayerCheckbox).toBeChecked();

    // Uncheck via checkbox
    await firstLayerCheckbox.uncheck();
    await expect(firstLayerCheckbox).not.toBeChecked();

    let hiddenStats: CanvasPixelStats | null = null;
    await expect
      .poll(async () => {
        hiddenStats = await readCanvasStats(page);
        return hiddenStats.hash;
      })
      .not.toBe(initialStats.hash);

    // Toggle back on via '1' keyboard shortcut
    await page.keyboard.press('1');
    await expect(firstLayerCheckbox).toBeChecked();

    await expect.poll(async () => (await readCanvasStats(page)).hash).toBe(initialStats.hash);
    expect(hiddenStats!.hash).not.toBe(initialStats.hash);
  });

  test('5. kick_drum mid-run Stop hard-cancel freezes canvas in Cancelled state and recovers on drum_sequencer_riser', async ({
    page,
  }) => {
    await page.goto('/viewer/?fixture=kick_drum&mode=grid');

    const statusBadge = page.locator('.status-badge');
    const stopBtn = page.getByRole('button', { name: 'Stop' });

    await expect(stopBtn).toBeVisible({ timeout: 20_000 });
    await expect(statusBadge).toHaveAttribute('data-status', 'running');

    // Ensure at least the loaded board is rendered before hard-cancelling.
    await waitForRenderedBoard(page);

    await stopBtn.click();

    await expect(statusBadge).toHaveAttribute('data-status', 'cancelled');
    await expect(page.getByRole('button', { name: 'Run' })).toBeVisible();

    // Canvas must remain frozen on the last rendered frame (non-empty).
    const frozenStats = await readCanvasStats(page);
    expect(frozenStats.nonBackdropCount).toBeGreaterThan(1000);
    expect(frozenStats.substrateCount).toBeGreaterThan(500);

    // Switch fixture to drum_sequencer_riser and verify clean recovery to Finished.
    await page.getByLabel('Fixture').selectOption('drum_sequencer_riser');
    await expect(statusBadge).toHaveAttribute('data-status', 'finished', { timeout: 45_000 });

    const recoveredStats = await waitForRenderedBoard(page);
    expect(recoveredStats.copperRedCount + recoveredStats.copperBlueCount).toBeGreaterThan(50);
  });

  test('6. WEBGL_lose_context context-loss and restoration recovery restores rendered pixels', async ({
    page,
  }) => {
    await page.goto('/viewer/');
    const statusBadge = page.locator('.status-badge');
    await expect(statusBadge).toHaveAttribute('data-status', 'idle');

    const beforeStats = await waitForRenderedBoard(page);

    const extAvailable = await page.evaluate(() => {
      const win = window as CapturedGlWindow;
      const gl = win.__capturedWebGL2;
      if (!gl) return false;
      const ext = gl.getExtension('WEBGL_lose_context');
      win.__capturedLoseCtx = ext;
      if (!ext) return false;
      ext.loseContext();
      return true;
    });
    expect(extAvailable, 'WEBGL_lose_context extension must be available').toBe(true);

    await expect.poll(async () => (await readCanvasStats(page)).contextLost).toBe(true);

    await page.evaluate(() => {
      const win = window as CapturedGlWindow;
      win.__capturedLoseCtx?.restoreContext();
    });

    await expect
      .poll(async () => {
        const stats = await readCanvasStats(page);
        return !stats.contextLost && stats.glError === 0 && stats.hash === beforeStats.hash;
      })
      .toBe(true);
  });
});
