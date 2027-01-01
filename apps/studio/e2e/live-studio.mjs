#!/usr/bin/env node
/**
 * Real-Browser End-to-End Verification for Actua Web Studio + Native `actua serve` (WS 0.3.0).
 *
 * Launches:
 *  1. Native Rust `actua serve examples/scenario_c_grasp.actua --port <wsPort>`
 *  2. Built Vite preview server for `apps/studio/dist` on `http://127.0.0.1:<webPort>`
 *  3. Real Headless Chromium via `playwright` / `playwright-core` (WebGL SwiftShader ANGLE)
 *
 * Usage:
 *   node e2e/live-studio.mjs [--capture-showcase] [--ws-port 17310] [--web-port 4173]
 *
 * CI-safe: resolves `playwright` / `playwright-core` lazily at runtime without bloating
 * `apps/studio/package.json` or `npm ci`.
 */

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn, spawnSync } from 'node:child_process';
import { createRequire } from 'node:module';
import { fileURLToPath, pathToFileURL } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const STUDIO_DIR = path.resolve(__dirname, '..');
const REPO_ROOT = path.resolve(STUDIO_DIR, '..', '..');

function parseArgs(argv) {
  const opts = {
    captureShowcase: false,
    wsPort: 17310,
    webPort: 4173,
    actuaBin: process.env.ACTUA_BIN || path.join(REPO_ROOT, 'target', 'release', 'actua'),
    scenePath: path.join(REPO_ROOT, 'examples', 'scenario_c_grasp.actua'),
    showcaseDir: path.join(REPO_ROOT, 'docs', 'showcase'),
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '--capture-showcase') opts.captureShowcase = true;
    else if (a === '--ws-port' && argv[i + 1]) opts.wsPort = Number(argv[++i]);
    else if (a === '--web-port' && argv[i + 1]) opts.webPort = Number(argv[++i]);
    else if (a === '--actua-bin' && argv[i + 1]) opts.actuaBin = path.resolve(argv[++i]);
    else if (a === '--scene' && argv[i + 1]) opts.scenePath = path.resolve(argv[++i]);
    else if (a === '--showcase-dir' && argv[i + 1]) opts.showcaseDir = path.resolve(argv[++i]);
  }
  return opts;
}

function assert(cond, message) {
  if (!cond) {
    throw new Error(`ASSERTION FAILED: ${message}`);
  }
  console.log(`  [PASS] ${message}`);
}

async function loadPlaywright() {
  const candidates = [];
  if (process.env.PLAYWRIGHT_MODULE_PATH) {
    candidates.push(process.env.PLAYWRIGHT_MODULE_PATH);
  }
  const userCachePkg = path.join(os.homedir(), '.cache', 'actua-playwright', 'package.json');
  if (fs.existsSync(userCachePkg)) {
    const req = createRequire(userCachePkg);
    for (const mod of ['playwright', 'playwright-core']) {
      try {
        return req(mod);
      } catch {
        // continue
      }
    }
  }
  const localReq = createRequire(path.join(STUDIO_DIR, 'package.json'));
  for (const mod of ['playwright', 'playwright-core']) {
    try {
      return localReq(mod);
    } catch {
      // continue
    }
  }
  for (const p of candidates) {
    try {
      return await import(pathToFileURL(p).href);
    } catch {
      // continue
    }
  }
  throw new Error(
    'Unable to locate playwright or playwright-core. Install in user-space (~/.cache/actua-playwright) or set PLAYWRIGHT_MODULE_PATH.'
  );
}

function findChromiumExecutable() {
  if (process.env.CHROMIUM_EXECUTABLE_PATH && fs.existsSync(process.env.CHROMIUM_EXECUTABLE_PATH)) {
    return process.env.CHROMIUM_EXECUTABLE_PATH;
  }
  const msCache = path.join(os.homedir(), '.cache', 'ms-playwright');
  if (fs.existsSync(msCache)) {
    const entries = fs.readdirSync(msCache).sort().reverse();
    for (const entry of entries) {
      if (entry.startsWith('chromium-')) {
        const p = path.join(msCache, entry, 'chrome-linux64', 'chrome');
        if (fs.existsSync(p)) return p;
      }
    }
    for (const entry of entries) {
      if (entry.startsWith('chromium_headless_shell-')) {
        const p = path.join(msCache, entry, 'chrome-headless-shell-linux64', 'chrome-headless-shell');
        if (fs.existsSync(p)) return p;
      }
    }
  }
  for (const cmd of ['chromium', 'chromium-browser', 'google-chrome', 'google-chrome-stable']) {
    const r = spawnSync('which', [cmd], { encoding: 'utf8' });
    if (r.status === 0 && r.stdout.trim()) return r.stdout.trim();
  }
  return undefined;
}

function buildBrowserEnv() {
  const env = { ...process.env };
  const extraLibDirs = [
    process.env.CHROMIUM_LD_LIBRARY_PATH,
    path.join(os.homedir(), '.cache', 'actua-chromium-libs', 'usr', 'lib', 'x86_64-linux-gnu'),
  ].filter((d) => d && fs.existsSync(d));
  if (extraLibDirs.length > 0) {
    env.LD_LIBRARY_PATH = [extraLibDirs.join(':'), env.LD_LIBRARY_PATH].filter(Boolean).join(':');
  }
  return env;
}

async function waitForHttpOk(url, timeoutMs = 15000) {
  const deadline = Date.now() + timeoutMs;
  let lastErr = '';
  while (Date.now() < deadline) {
    try {
      const res = await fetch(url);
      if (res.ok) return res;
      lastErr = `HTTP ${res.status}`;
    } catch (err) {
      lastErr = err instanceof Error ? err.message : String(err);
    }
    await new Promise((r) => setTimeout(r, 200));
  }
  throw new Error(`Timed out waiting for ${url} (${lastErr})`);
}

async function measureCanvasVariance(page, selector) {
  return page.evaluate((sel) => {
    const canvas = document.querySelector(sel);
    if (!canvas) return { found: false };
    const rect = canvas.getBoundingClientRect();
    // For 2D canvases we can read pixels directly; for WebGL we also return dimensions.
    const ctx2d = canvas.getContext('2d');
    if (ctx2d) {
      const data = ctx2d.getImageData(0, 0, canvas.width, canvas.height).data;
      let sum = 0;
      let sumSq = 0;
      let count = 0;
      const hashParts = [];
      for (let i = 0; i < data.length; i += 16) {
        const lum = 0.299 * data[i] + 0.587 * data[i + 1] + 0.114 * data[i + 2];
        sum += lum;
        sumSq += lum * lum;
        count += 1;
        if (hashParts.length < 24) hashParts.push(Math.round(lum));
      }
      const mean = count > 0 ? sum / count : 0;
      const variance = count > 0 ? Math.max(0, sumSq / count - mean * mean) : 0;
      return {
        found: true,
        kind: '2d',
        width: canvas.width,
        height: canvas.height,
        cssWidth: Math.round(rect.width),
        cssHeight: Math.round(rect.height),
        mean,
        stddev: Math.sqrt(variance),
        sampleSig: hashParts.join(','),
      };
    }
    return {
      found: true,
      kind: 'webgl',
      width: canvas.width,
      height: canvas.height,
      cssWidth: Math.round(rect.width),
      cssHeight: Math.round(rect.height),
    };
  }, selector);
}

async function measurePngVariance(page, pngBuffer) {
  const b64 = pngBuffer.toString('base64');
  return page.evaluate(async (imgB64) => {
    const img = await new Promise((resolve, reject) => {
      const el = new Image();
      el.onload = () => resolve(el);
      el.onerror = reject;
      el.src = `data:image/png;base64,${imgB64}`;
    });
    const c = document.createElement('canvas');
    c.width = img.width;
    c.height = img.height;
    const ctx = c.getContext('2d');
    ctx.drawImage(img, 0, 0);
    const data = ctx.getImageData(0, 0, c.width, c.height).data;
    let sum = 0;
    let sumSq = 0;
    let count = 0;
    const distinct = new Set();
    for (let i = 0; i < data.length; i += 32) {
      const r = data[i];
      const g = data[i + 1];
      const b = data[i + 2];
      const lum = 0.299 * r + 0.587 * g + 0.114 * b;
      sum += lum;
      sumSq += lum * lum;
      count += 1;
      distinct.add(((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4));
    }
    const mean = sum / Math.max(1, count);
    const stddev = Math.sqrt(Math.max(0, sumSq / Math.max(1, count) - mean * mean));
    return { width: img.width, height: img.height, mean, stddev, distinctBins: distinct.size };
  }, b64);
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  assert(fs.existsSync(opts.actuaBin), `actua binary exists at ${opts.actuaBin}`);
  assert(fs.existsSync(opts.scenePath), `scenario file exists at ${opts.scenePath}`);
  assert(
    fs.existsSync(path.join(STUDIO_DIR, 'dist', 'index.html')),
    'apps/studio/dist/index.html exists (run `npm run build` first)'
  );

  const exportRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'actua-e2e-export-'));
  const children = [];
  let browser = null;

  const cleanup = async () => {
    if (browser) {
      await browser.close().catch(() => {});
      browser = null;
    }
    for (const child of children) {
      if (!child.killed) {
        child.kill('SIGTERM');
      }
    }
    fs.rmSync(exportRoot, { recursive: true, force: true });
  };

  try {
    console.log('\n1. Starting native actua serve & Vite preview...');
    const actuaProc = spawn(
      opts.actuaBin,
      ['serve', opts.scenePath, '--host', '127.0.0.1', '--port', String(opts.wsPort), '--root', exportRoot],
      { cwd: REPO_ROOT, stdio: ['ignore', 'pipe', 'pipe'] }
    );
    children.push(actuaProc);
    let actuaLogs = '';
    actuaProc.stdout.on('data', (d) => { actuaLogs += d.toString(); });
    actuaProc.stderr.on('data', (d) => { actuaLogs += d.toString(); });

    const healthRes = await waitForHttpOk(`http://127.0.0.1:${opts.wsPort}/health`, 15000);
    const health = await healthRes.json();
    assert(health.status === 'ok', `actua-server /health status=ok`);
    assert(health.authority === 'native', `actua-server authority=native`);
    assert(
      typeof health.platform_tag === 'string' && health.platform_tag.includes('mj4.2'),
      `actua-server platform_tag=${health.platform_tag}`
    );
    assert(health.protocol_ver === '0.3.0', `actua-server protocol_ver=${health.protocol_ver}`);

    const viteBin = path.join(STUDIO_DIR, 'node_modules', '.bin', 'vite');
    const viteProc = spawn(
      fs.existsSync(viteBin) ? viteBin : 'npx',
      fs.existsSync(viteBin)
        ? ['preview', '--host', '127.0.0.1', '--port', String(opts.webPort), '--strictPort']
        : ['vite', 'preview', '--host', '127.0.0.1', '--port', String(opts.webPort), '--strictPort'],
      { cwd: STUDIO_DIR, stdio: ['ignore', 'pipe', 'pipe'] }
    );
    children.push(viteProc);
    await waitForHttpOk(`http://127.0.0.1:${opts.webPort}/`, 15000);
    assert(true, `Vite preview serving apps/studio/dist on http://127.0.0.1:${opts.webPort}/`);

    console.log('\n2. Launching real Headless Chromium with WebGL SwiftShader...');
    const pw = await loadPlaywright();
    const chromium = pw.chromium ?? pw.default?.chromium;
    const executablePath = findChromiumExecutable();
    console.log(`  Chromium executable: ${executablePath ?? '(playwright default)'}`);

    browser = await chromium.launch({
      executablePath,
      headless: true,
      env: buildBrowserEnv(),
      args: [
        '--no-sandbox',
        '--use-gl=angle',
        '--use-angle=swiftshader',
        '--enable-webgl',
        '--ignore-gpu-blocklist',
      ],
    });

    const context = await browser.newContext({
      viewport: { width: 1440, height: 900 },
      acceptDownloads: true,
    });
    const page = await context.newPage();

    const consoleErrors = [];
    const pageErrors = [];
    const droppedWsWarnings = [];

    page.on('console', (msg) => {
      const txt = msg.text();
      if (msg.type() === 'error') consoleErrors.push(txt);
      if (txt.includes('Dropped WS message')) droppedWsWarnings.push(txt);
    });
    page.on('pageerror', (err) => {
      pageErrors.push(err instanceof Error ? err.message : String(err));
    });

    const studioUrl = `http://127.0.0.1:${opts.webPort}/?mode=C&ws=${encodeURIComponent(
      `ws://127.0.0.1:${opts.wsPort}/ws/studio`
    )}`;
    console.log(`\n3. Opening Web Studio: ${studioUrl}`);
    await page.goto(studioUrl, { waitUntil: 'load' });

    const expectedAuthLabel = `Native · ${health.platform_tag}`;
    try {
      await page.waitForFunction(
        (expected) => document.querySelector('#authLabel')?.textContent?.trim() === expected,
        expectedAuthLabel,
        { polling: 250, timeout: 30000 }
      );
    } catch (waitErr) {
      const diag = await page.evaluate(() => ({
        authLabel: document.querySelector('#authLabel')?.textContent?.trim(),
        wsStatus: document.querySelector('#wsStatusText')?.textContent?.trim(),
        wsAuth: document.querySelector('#wsAuthorityText')?.textContent?.trim(),
        pipProv: document.querySelector('#pipProvenanceBadge')?.textContent?.trim(),
        ctrl: document.querySelector('#viewportWrap')?.getAttribute('data-control-state'),
      })).catch(() => ({}));
      console.error('  [DIAG on wait timeout]', JSON.stringify({ diag, consoleErrors, pageErrors, droppedWsWarnings, actuaLogs: actuaLogs.slice(-400) }));
      throw waitErr;
    }
    const authLabel = await page.locator('#authLabel').textContent();
    assert(authLabel?.trim() === expectedAuthLabel, `Topbar authority badge shows "${authLabel?.trim()}"`);

    const wsAuthText = await page.locator('#wsAuthorityText').textContent();
    assert(
      wsAuthText?.includes(`native · ${health.platform_tag}`),
      `Authority popover shows "${wsAuthText?.trim()}"`
    );

    // Wait for real live camera PiP frame & joint telemetry to arrive and decode
    await page.waitForFunction(
      (expected) => document.querySelector('#pipProvenanceBadge')?.textContent?.trim() === expected,
      expectedAuthLabel,
      { polling: 200, timeout: 30000 }
    );
    const pipProv = await page.locator('#pipProvenanceBadge').textContent();
    assert(pipProv?.trim() === expectedAuthLabel, `Camera PiP provenance badge shows "${pipProv?.trim()}"`);

    const jointTag = await page.locator('#jointSourceTag').textContent();
    assert(
      jointTag?.includes('LIVE WS'),
      `Joint telemetry panel connected live ("${jointTag?.trim()}")`
    );

    // WebGL 3D canvas non-blank check
    console.log('\n4. Verifying WebGL 3D viewport & live playback...');
    const glCanvasMeta = await measureCanvasVariance(page, '#viewportCanvasHost canvas');
    assert(
      glCanvasMeta.found && glCanvasMeta.cssWidth >= 600 && glCanvasMeta.cssHeight >= 400,
      `WebGL 3D canvas mounted (${glCanvasMeta.cssWidth}x${glCanvasMeta.cssHeight})`
    );
    const viewportShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const glStats = await measurePngVariance(page, viewportShot);
    assert(
      glStats.stddev > 5 && glStats.distinctBins >= 8,
      `WebGL 3D canvas non-blank (stddev=${glStats.stddev.toFixed(1)}, distinctBins=${glStats.distinctBins})`
    );

    // Click Step Forward and verify real sim step advances
    const clockBefore = (await page.locator('#clockReadout').textContent()) ?? '';
    await page.locator('#btnStepFwd').click();
    await page.waitForFunction(
      (prev) => (document.querySelector('#clockReadout')?.textContent ?? '') !== prev,
      clockBefore,
      { polling: 200, timeout: 15000 }
    );
    const clockAfterStep = (await page.locator('#clockReadout').textContent()) ?? '';
    assert(clockAfterStep !== clockBefore, `Step Forward advanced live MuJoCo clock ("${clockBefore.trim()}" -> "${clockAfterStep.trim()}")`);

    // Click Play, let live server stream poses, then Pause
    await page.locator('#btnPlayPause').click();
    await page.waitForTimeout(1600);
    await page.locator('#btnPlayPause').click();
    await page.waitForTimeout(1200);
    const clockAfterPlay = (await page.locator('#clockReadout').textContent()) ?? '';
    assert(
      clockAfterPlay !== clockAfterStep,
      `Live Play/Pause streamed MuJoCo poses ("${clockAfterStep.trim()}" -> "${clockAfterPlay.trim()}")`
    );

    // Verify Robot Camera PiP live tabs: Wrist RGB, 3rd View, Depth (Turbo/Viridis)
    console.log('\n5. Verifying Mode C Robot Camera PiP live channels...');
    const wristStats = await measureCanvasVariance(page, '#pipCanvas');
    assert(
      wristStats.found && wristStats.stddev > 3,
      `PiP Wrist RGB live frame non-blank (stddev=${wristStats.stddev.toFixed(1)})`
    );

    await page.locator('[data-pip-cam="third"]').click();
    await page.waitForFunction(
      ({ prevSig, expected }) => {
        if (document.querySelector('#pipProvenanceBadge')?.textContent?.trim() !== expected) return false;
        const c = document.querySelector('#pipCanvas');
        const ctx = c?.getContext('2d');
        if (!c || !ctx) return false;
        const d = ctx.getImageData(0, 0, c.width, c.height).data;
        const parts = [];
        for (let i = 0; i < d.length && parts.length < 24; i += 16) {
          parts.push(Math.round(0.299 * d[i] + 0.587 * d[i + 1] + 0.114 * d[i + 2]));
        }
        return parts.join(',') !== prevSig;
      },
      { prevSig: wristStats.sampleSig, expected: expectedAuthLabel },
      { polling: 200, timeout: 15000 }
    );
    const thirdStats = await measureCanvasVariance(page, '#pipCanvas');
    const thirdProv = (await page.locator('#pipProvenanceBadge').textContent())?.trim();
    assert(
      thirdStats.found && thirdStats.stddev > 5 && thirdStats.sampleSig !== wristStats.sampleSig,
      `PiP 3rd View live frame rendered & distinct from Wrist (stddev=${thirdStats.stddev.toFixed(1)}, prov="${thirdProv}")`
    );
    assert(thirdProv === expectedAuthLabel, `PiP 3rd View retains honest "${expectedAuthLabel}" provenance`);

    await page.locator('[data-pip-cam="depth"]').click();
    await page.waitForFunction(
      ({ prevSig, expected }) => {
        if (document.querySelector('#pipProvenanceBadge')?.textContent?.trim() !== expected) return false;
        const c = document.querySelector('#pipCanvas');
        const ctx = c?.getContext('2d');
        if (!c || !ctx) return false;
        const d = ctx.getImageData(0, 0, c.width, c.height).data;
        const parts = [];
        for (let i = 0; i < d.length && parts.length < 24; i += 16) {
          parts.push(Math.round(0.299 * d[i] + 0.587 * d[i + 1] + 0.114 * d[i + 2]));
        }
        return parts.join(',') !== prevSig;
      },
      { prevSig: thirdStats.sampleSig, expected: expectedAuthLabel },
      { polling: 200, timeout: 15000 }
    );
    const depthStats = await measureCanvasVariance(page, '#pipCanvas');
    const depthProv = (await page.locator('#pipProvenanceBadge').textContent())?.trim();
    assert(
      depthStats.found && depthStats.stddev > 5 && depthStats.sampleSig !== thirdStats.sampleSig,
      `PiP Depth16 Turbo live frame rendered & distinct (stddev=${depthStats.stddev.toFixed(1)}, prov="${depthProv}")`
    );
    assert(depthProv === expectedAuthLabel, `PiP Depth retains honest "${expectedAuthLabel}" provenance`);

    // Switch back to 3rd View for crisp live Dark/Light Studio showcase screenshots (arm + mug clearly visible!)
    await page.locator('[data-pip-cam="third"]').click();
    await page.waitForTimeout(1400);

    // Fork branch & adjust live physics parameter slider
    console.log('\n6. Verifying Branch Fork, Parameter Slider & Theme Toggle...');
    const branchesBefore = await page.locator('#branchLabels .branch-row-label').count();
    await page.locator('#btnForkNow').click();
    await page.waitForFunction(
      (prevCount) => document.querySelectorAll('#branchLabels .branch-row-label').length > prevCount,
      branchesBefore,
      { polling: 200, timeout: 15000 }
    );
    const branchesAfter = await page.locator('#branchLabels .branch-row-label').count();
    const activeBranchText = (await page.locator('#activeBranchText').textContent())?.trim();
    assert(
      branchesAfter > branchesBefore,
      `Forked branch on live actua-server (${branchesBefore} -> ${branchesAfter} lanes, active="${activeBranchText}")`
    );

    // Drag first physics parameter slider (friction) and wait for debounce commit
    const firstSlider = page.locator('#paramList input[type="range"]').first();
    await firstSlider.evaluate((el) => {
      el.value = '0.35';
      el.dispatchEvent(new Event('input', { bubbles: true }));
      el.dispatchEvent(new Event('change', { bubbles: true }));
    });
    await page.waitForTimeout(750);
    const eventCountAfterParam = await page.locator('#eventList .event-card').count();
    assert(eventCountAfterParam >= 1, `Parameter slider commit recorded event (${eventCountAfterParam} events in feed)`);

    // Capture Dark Studio live screenshot
    if (opts.captureShowcase) {
      fs.mkdirSync(opts.showcaseDir, { recursive: true });
      await page.screenshot({ path: path.join(opts.showcaseDir, 'studio_live_dark.png') });
      console.log(`  [SHOT] Saved docs/showcase/studio_live_dark.png`);
    }

    // Switch to Light theme, verify, capture screenshot, then switch back to Dark
    await page.locator('#btnToggleTheme').click();
    await page.waitForTimeout(1400);
    const lightTheme = await page.evaluate(() => document.documentElement.dataset.theme);
    assert(lightTheme === 'light', `Theme toggled to light (data-theme="${lightTheme}")`);
    if (opts.captureShowcase) {
      await page.screenshot({ path: path.join(opts.showcaseDir, 'studio_live_light.png') });
      console.log(`  [SHOT] Saved docs/showcase/studio_live_light.png`);
    }
    await page.locator('#btnToggleTheme').click();
    await page.waitForTimeout(1200);
    const darkTheme = await page.evaluate(() => document.documentElement.dataset.theme);
    assert(darkTheme === 'dark', `Theme toggled back to dark (data-theme="${darkTheme}")`);

    // Verify HUMAN_TAKEOVER via 'T', 2px cyan border, 6-DoF Drag-IK keyboard control, and Intervention Diff card
    console.log('\n7. Verifying HUMAN_TAKEOVER (T), 6-DoF Drag-IK & Intervention Diff...');
    await page.locator('#viewportCanvasHost').click({ position: { x: 80, y: 80 } });
    await page.keyboard.press('t');
    await page.waitForFunction(
      () => document.querySelector('#viewportWrap')?.getAttribute('data-control-state') === 'HUMAN_TAKEOVER',
      null,
      { polling: 200, timeout: 15000 }
    );
    const takeoverState = await page.locator('#viewportWrap').getAttribute('data-control-state');
    assert(takeoverState === 'HUMAN_TAKEOVER', `Pressed 'T' -> viewport entered HUMAN_TAKEOVER`);

    const bannerVisible = await page.locator('#takeoverBanner').isVisible();
    assert(bannerVisible, 'HUMAN TAKEOVER banner visible');

    // Send real 6-DoF Drag-IK nudges via keyboard (D, E, Space gripper) -> live MuJoCo DLS IK!
    await page.keyboard.press('KeyD');
    await page.waitForTimeout(150);
    await page.keyboard.press('KeyD');
    await page.waitForTimeout(150);
    await page.keyboard.press('KeyE');
    await page.waitForTimeout(150);
    await page.keyboard.press('Space');
    await page.waitForTimeout(1200);

    const ikHint = (await page.locator('#takeoverIkHint').textContent())?.trim();
    assert(ikHint?.includes('KB'), `6-DoF Drag-IK keyboard nudges applied ("${ikHint}")`);

    // Ensure Intervention Diff card is visible alongside HUMAN_TAKEOVER
    const diffCardVisible = await page.locator('[data-testid="intervention-diff-card"]').isVisible();
    assert(diffCardVisible, 'Intervention Diff & Dataset Export card visible during HUMAN_TAKEOVER');

    // Trigger real Send Diff to Agent so live <300-token HumanDiffReady arrives from actua-server
    await page.locator('[data-testid="btn-send-diff"]').click();
    await page.waitForFunction(
      () => document.querySelector('[data-testid="diff-header-label"]')?.textContent?.includes('Live WS'),
      null,
      { polling: 200, timeout: 15000 }
    );
    const diffHeader = (await page.locator('[data-testid="diff-header-label"]').textContent())?.trim();
    const diffTok = (await page.locator('[data-testid="diff-outcome-label"]').textContent())?.trim();
    assert(
      diffHeader?.includes('Live WS'),
      `Received real actua-server HumanDiffReady ("${diffHeader}", "${diffTok}")`
    );

    // Keep PiP on Depth during Takeover screenshot to showcase live depth + Drag-IK gizmo + 2px cyan border + Diff card!
    await page.locator('[data-pip-cam="depth"]').click();
    await page.waitForTimeout(1600);
    if (opts.captureShowcase) {
      await page.screenshot({ path: path.join(opts.showcaseDir, 'studio_takeover_ik.png') });
      console.log(`  [SHOT] Saved docs/showcase/studio_takeover_ik.png`);
    }

    // Hand back via button -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS
    await page.locator('#btnHandBack').click();
    await page.waitForTimeout(1600);
    const postHandoffState = await page.locator('#viewportWrap').getAttribute('data-control-state');
    assert(
      postHandoffState === 'POLICY_AUTONOMOUS' || postHandoffState === 'HANDOFF_BLENDING',
      `Takeover handback transitioned cleanly (state="${postHandoffState}")`
    );

    // Export Standalone Interactive HTML Viewer & verify in real Chromium tab
    console.log('\n8. Verifying Standalone HTML Viewer export & interactive playback...');
    const downloadPromise = page.waitForEvent('download');
    await page.locator('#btnExportHtml').click();
    const download = await downloadPromise;
    const standalonePath = opts.captureShowcase
      ? path.join(opts.showcaseDir, 'demo_standalone_viewer.html')
      : path.join(exportRoot, 'demo_standalone_viewer.html');
    await download.saveAs(standalonePath);
    const htmlSize = fs.statSync(standalonePath).size;
    assert(htmlSize > 4000, `Exported standalone HTML viewer (${htmlSize} bytes)`);

    // Verify Mode A / B / C switching in main workspace
    console.log('\n9. Verifying Mode A / B / C switching...');
    for (const mode of ['A', 'B', 'C']) {
      await page.locator(`[data-set-mode="${mode}"]`).click();
      await page.waitForTimeout(1400);
      const curMode = await page.evaluate(() => document.documentElement.dataset.mode);
      assert(curMode === mode, `Switched Studio to Mode ${mode}`);
      const modeShot = await page.locator('#viewportCanvasHost canvas').screenshot();
      const modeStats = await measurePngVariance(page, modeShot);
      assert(
        modeStats.stddev > 4,
        `Mode ${mode} WebGL viewport non-blank (stddev=${modeStats.stddev.toFixed(1)})`
      );
    }

    // Check Studio page errors & close heavy WebGL tab before opening Standalone Viewer
    console.log('\n10. Checking zero console/page/protocol errors on Studio...');
    assert(consoleErrors.length === 0, `Studio zero console.error (got ${consoleErrors.length}: ${consoleErrors.join('; ')})`);
    assert(pageErrors.length === 0, `Studio zero pageerror (got ${pageErrors.length}: ${pageErrors.join('; ')})`);
    assert(
      droppedWsWarnings.length === 0,
      `Studio zero dropped WS protocol frames (got ${droppedWsWarnings.length})`
    );
    await page.close();

    // Open exported Standalone HTML Viewer in a fresh Chromium tab and verify zero-error interactive replay
    console.log('\n11. Opening exported Standalone Viewer HTML in fresh Chromium tab...');
    const viewerPage = await context.newPage();
    const viewerConsoleErrors = [];
    const viewerPageErrors = [];
    viewerPage.on('console', (m) => { if (m.type() === 'error') viewerConsoleErrors.push(m.text()); });
    viewerPage.on('pageerror', (e) => viewerPageErrors.push(e instanceof Error ? e.message : String(e)));

    await viewerPage.goto(pathToFileURL(standalonePath).href, { waitUntil: 'load' });
    await viewerPage.waitForTimeout(600);

    const viewerShot = await viewerPage.locator('#c').screenshot();
    const viewerStats = await measurePngVariance(viewerPage, viewerShot);
    assert(
      viewerStats.stddev > 3 && viewerStats.distinctBins >= 4,
      `Standalone viewer canvas non-blank (stddev=${viewerStats.stddev.toFixed(1)}, distinctBins=${viewerStats.distinctBins})`
    );
    const viewerProv = (await viewerPage.locator('[data-provenance]').getAttribute('data-provenance')) ?? '';
    assert(
      viewerProv === expectedAuthLabel,
      `Standalone viewer carries honest "${viewerProv}" provenance`
    );

    // Interactive branch switching, ghost toggle, scrubber seek, and theme toggle
    await viewerPage.locator('#bMain').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bBranch').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bGhost').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bGhost').click();
    await viewerPage.locator('#bPlay').click(); // pause
    const clkBeforeScrub = (await viewerPage.locator('#clk').textContent())?.trim();
    const trkBox = await viewerPage.locator('#trk').boundingBox();
    assert(trkBox && trkBox.width > 100, 'Standalone viewer scrubber track rendered');
    await viewerPage.locator('#trk').click({
      position: { x: Math.round(trkBox.width * 0.9), y: Math.max(1, Math.round(trkBox.height * 0.5)) },
    });
    await viewerPage.waitForTimeout(150);
    const clkAfterScrub = (await viewerPage.locator('#clk').textContent())?.trim();
    assert(
      clkAfterScrub !== clkBeforeScrub,
      `Standalone viewer scrubber updated clock ("${clkBeforeScrub}" -> "${clkAfterScrub}")`
    );
    assert(viewerConsoleErrors.length === 0, `Standalone viewer zero console.error (${viewerConsoleErrors.length})`);
    assert(viewerPageErrors.length === 0, `Standalone viewer zero pageerror (${viewerPageErrors.length})`);
    await viewerPage.close();

    console.log('\nALL LIVE BROWSER E2E ASSERTIONS PASSED!');
  } finally {
    await cleanup();
  }
}

main().catch((err) => {
  console.error('\n[E2E FAILED]', err);
  process.exit(1);
});
