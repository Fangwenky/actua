#!/usr/bin/env node
/**
 * Real-Browser End-to-End Verification for Actua Web Studio v0.2 + Native `actua serve` (WS 0.4.0).
 *
 * Launches:
 *  1. Native Rust `actua serve examples/scenario_c_grasp.actua --port <wsPort>`
 *  2. Built Vite preview server for `apps/studio/dist` on `http://127.0.0.1:<webPort>`
 *  3. Real Headless Chromium via `playwright` / `playwright-core` (WebGL 2.0 SwiftShader ANGLE)
 *
 * Verifies the full v0.2 real-robot loop:
 *  - WS 0.4.0 + `GET /api/scene-graph` real 7-DoF Franka Emika Panda (>55,000 triangles) + `Native · MJ 4.2`
 *  - Right `Controls` Tab dynamic 9-DoF joint sliders (`set_joint_targets` + `reset_home`)
 *  - Left `SceneTreePanel` hierarchy expand, body selection highlight & camera Focus
 *  - Viewport inspect bar: `Visual` / `Collision` (cyan hull overlay) / `Wire` / `Joints` / `Fit (F)`
 *  - `HUMAN_TAKEOVER` (`T`) + 6-DoF Drag-IK + bottom-left PiP (`Wrist RGB` / `3rd View` / `Depth` + honest `Native · ...`)
 *    + `Send Diff to Agent` live `HumanDiffReady` + clean `Hand Back`
 *  - Live `POST /api/load` preset hot-swapping: `so_arm100` (6-DoF) -> `so100_urdf` (6-DoF) ->
 *    `iso_flange_cad` (0-DoF) -> `franka_panda` (9-DoF) with `scene_graph_invalidated` reload
 *  - Standalone Interactive HTML Viewer export & zero-error replay in a fresh Chromium tab
 *  - Strictly 0 `console.error`, 0 `pageerror`, 0 dropped WS protocol frames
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

async function measurePngDiffPct(page, pngA, pngB) {
  return page.evaluate(async ([b64A, b64B]) => {
    const loadImg = (b64) =>
      new Promise((resolve, reject) => {
        const img = new Image();
        img.onload = () => resolve(img);
        img.onerror = reject;
        img.src = `data:image/png;base64,${b64}`;
      });
    const [imgA, imgB] = await Promise.all([loadImg(b64A), loadImg(b64B)]);
    const w = Math.min(imgA.width, imgB.width);
    const h = Math.min(imgA.height, imgB.height);
    const cA = document.createElement('canvas');
    const cB = document.createElement('canvas');
    cA.width = cB.width = w;
    cA.height = cB.height = h;
    const ctxA = cA.getContext('2d');
    const ctxB = cB.getContext('2d');
    ctxA.drawImage(imgA, 0, 0);
    ctxB.drawImage(imgB, 0, 0);
    const dA = ctxA.getImageData(0, 0, w, h).data;
    const dB = ctxB.getImageData(0, 0, w, h).data;
    let changed = 0;
    let total = 0;
    for (let i = 0; i < dA.length; i += 16) {
      const diff =
        Math.abs(dA[i] - dB[i]) +
        Math.abs(dA[i + 1] - dB[i + 1]) +
        Math.abs(dA[i + 2] - dB[i + 2]);
      if (diff > 18) changed += 1;
      total += 1;
    }
    return total > 0 ? (changed / total) * 100 : 0;
  }, [pngA.toString('base64'), pngB.toString('base64')]);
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
    console.log('\n1. Starting native actua serve (WS 0.4.0) & Vite preview...');
    const actuaEnv = { ...process.env };
    delete actuaEnv.LD_LIBRARY_PATH;
    const actuaProc = spawn(
      opts.actuaBin,
      ['serve', opts.scenePath, '--host', '127.0.0.1', '--port', String(opts.wsPort), '--root', exportRoot],
      { cwd: REPO_ROOT, env: actuaEnv, stdio: ['ignore', 'pipe', 'pipe'] }
    );
    children.push(actuaProc);
    let actuaLogs = '';
    actuaProc.stdout.on('data', (d) => { actuaLogs += d.toString(); });
    actuaProc.stderr.on('data', (d) => { actuaLogs += d.toString(); });

    const healthRes = await waitForHttpOk(`http://127.0.0.1:${opts.wsPort}/health`, 15000);
    const health = await healthRes.json();
    assert(health.status === 'ok', 'actua-server /health status=ok');
    assert(health.authority === 'native', 'actua-server authority=native');
    assert(
      typeof health.platform_tag === 'string' && health.platform_tag.includes('mj4.2'),
      `actua-server platform_tag=${health.platform_tag}`
    );
    assert(health.protocol_ver === '0.4.0', `actua-server protocol_ver=${health.protocol_ver}`);

    // Verify GET /api/scene-graph returns real high-poly Franka Panda meshes
    const sgRes = await waitForHttpOk(`http://127.0.0.1:${opts.wsPort}/api/scene-graph`, 10000);
    const initialSg = await sgRes.json();
    const backendTriangles = initialSg.meshes.reduce((acc, m) => acc + m.triangle_count, 0);
    assert(
      backendTriangles >= 55000,
      `GET /api/scene-graph serves real 7-DoF Franka Panda meshes (${initialSg.meshes.length} meshes, ${backendTriangles} triangles, ${initialSg.joints.length} DoF)`
    );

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

    console.log('\n2. Launching real Headless Chromium with WebGL 2.0 SwiftShader ANGLE...');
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
      viewport: { width: 1600, height: 960 },
      acceptDownloads: true,
    });
    const page = await context.newPage();

    const consoleErrors = [];
    const pageErrors = [];
    const droppedWsWarnings = [];
    const invalidatedMessages = [];

    // Spy on WS messages to verify scene_graph_invalidated reception
    await page.addInitScript(() => {
      const OrigWS = window.WebSocket;
      window.__actuaWsEvents = [];
      window.WebSocket = class extends OrigWS {
        constructor(url, protocols) {
          super(url, protocols);
          this.addEventListener('message', (ev) => {
            if (typeof ev.data === 'string') {
              try {
                const parsed = JSON.parse(ev.data);
                if (parsed && parsed.type === 'scene_graph_invalidated') {
                  window.__actuaWsEvents.push(parsed);
                }
              } catch {
                // ignore
              }
            }
          });
        }
      };
    });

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
    console.log(`\n3. Opening Web Studio v0.2: ${studioUrl}`);
    await page.goto(studioUrl, { waitUntil: 'load' });

    const expectedCompactAuth = 'Native · MJ 4.2';
    const expectedFullAuth = `Native · ${health.platform_tag}`;
    try {
      await page.waitForFunction(
        ({ expectedAuth, expectedTris }) => {
          const auth = document.querySelector('#authLabel')?.textContent?.trim();
          const wrap = document.querySelector('#viewportWrap');
          const isLive = wrap?.getAttribute('data-scene-live') === 'true';
          const tris = Number(wrap?.getAttribute('data-scene-triangles') || '0');
          return auth === expectedAuth && isLive && tris >= expectedTris;
        },
        { expectedAuth: expectedCompactAuth, expectedTris: 55000 },
        { polling: 250, timeout: 30000 }
      );
    } catch (waitErr) {
      const diag = await page.evaluate(() => ({
        authLabel: document.querySelector('#authLabel')?.textContent?.trim(),
        wsStatus: document.querySelector('#wsStatusText')?.textContent?.trim(),
        wsAuth: document.querySelector('#wsAuthorityText')?.textContent?.trim(),
        sceneLive: document.querySelector('#viewportWrap')?.getAttribute('data-scene-live'),
        sceneTris: document.querySelector('#viewportWrap')?.getAttribute('data-scene-triangles'),
        sceneDof: document.querySelector('#viewportWrap')?.getAttribute('data-scene-dof'),
      })).catch(() => ({}));
      console.error('  [DIAG on wait timeout]', JSON.stringify({ diag, consoleErrors, pageErrors, droppedWsWarnings, actuaLogs: actuaLogs.slice(-400) }));
      throw waitErr;
    }

    const authLabel = (await page.locator('#authLabel').textContent())?.trim();
    const wsAuthText = (await page.locator('#wsAuthorityText').textContent())?.trim();
    const loadedTris = Number(await page.locator('#viewportWrap').getAttribute('data-scene-triangles'));
    const loadedDof = Number(await page.locator('#viewportWrap').getAttribute('data-scene-dof'));
    assert(authLabel === expectedCompactAuth, `Topbar authority badge honestly shows "${authLabel}"`);
    assert(
      wsAuthText?.includes(`native · ${health.platform_tag}`),
      `Authority popover shows full tag "${wsAuthText}"`
    );
    assert(
      loadedTris === backendTriangles && loadedDof === 9,
      `Studio loaded live 7-DoF Franka Panda SceneGraph (${loadedTris} triangles, ${loadedDof} DoF)`
    );

    // WebGL 3D canvas non-blank check
    await page.waitForTimeout(800);
    const glCanvasMeta = await measureCanvasVariance(page, '#viewportCanvasHost canvas');
    assert(
      glCanvasMeta.found && glCanvasMeta.cssWidth >= 700 && glCanvasMeta.cssHeight >= 500,
      `WebGL 3D canvas mounted (${glCanvasMeta.cssWidth}x${glCanvasMeta.cssHeight})`
    );
    const initialGlShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const glStats = await measurePngVariance(page, initialGlShot);
    assert(
      glStats.stddev > 5 && glStats.distinctBins >= 8,
      `WebGL 3D PBR canvas non-blank (stddev=${glStats.stddev.toFixed(1)}, distinctBins=${glStats.distinctBins})`
    );

    // 4. Right Controls Tab: verify 9-DoF sliders, drive set_joint_targets & reset_home
    console.log('\n4. Verifying Controls Tab 9-DoF sliders, live set_joint_targets & reset_home...');
    const sliderCount = await page.locator('[data-testid="ndof-slider-list"] input[type="range"]').count();
    assert(sliderCount === 9, `Controls tab dynamically rendered ${sliderCount} real Franka Panda joint sliders`);

    const jointNames = await page.locator('[data-testid="ndof-slider-list"] .ndof-joint-row').evaluateAll((rows) =>
      rows.map((r) => r.getAttribute('data-joint-name') || '')
    );
    assert(
      jointNames.some((n) => n.includes('joint1')) && jointNames.some((n) => n.includes('finger_joint1')),
      `Controls tab lists real Panda joints (${jointNames.slice(0, 3).join(', ')} ... ${jointNames.slice(-2).join(', ')})`
    );

    const firstJointName = jointNames[0];
    const firstJointSlider = page.locator(`input[data-joint-slider="${firstJointName}"]`);
    const firstJointValEl = page.locator(`[data-testid="joint-val-${firstJointName}"]`);
    const homeValText = (await firstJointValEl.textContent())?.trim() ?? '';

    const shotBeforeJointMove = await page.locator('#viewportCanvasHost canvas').screenshot();
    await firstJointSlider.evaluate((el) => {
      el.value = '0.85';
      el.dispatchEvent(new Event('input', { bubbles: true }));
      el.dispatchEvent(new Event('change', { bubbles: true }));
    });
    // Advance real MuJoCo physics via Step Forward (each click = 10 steps = 20ms) so PD actuator visibly moves arm
    for (let s = 0; s < 8; s++) {
      await page.locator('#btnStepFwd').click();
      await page.waitForTimeout(120);
    }
    await page.waitForTimeout(350);

    const movedValText = (await firstJointValEl.textContent())?.trim() ?? '';
    const shotAfterJointMove = await page.locator('#viewportCanvasHost canvas').screenshot();
    const moveDiffPct = await measurePngDiffPct(page, shotBeforeJointMove, shotAfterJointMove);
    assert(
      movedValText !== homeValText && moveDiffPct > 0.2,
      `set_joint_targets drove real MuJoCo arm motion (${firstJointName}: "${homeValText}" -> "${movedValText}", canvas diff=${moveDiffPct.toFixed(2)}%)`
    );

    // Click Home Pose -> sends reset_home -> arm returns cleanly to home
    await page.locator('[data-testid="btn-joint-home"]').click();
    await page.waitForTimeout(600);
    const resetValText = (await firstJointValEl.textContent())?.trim() ?? '';
    assert(
      resetValText === homeValText,
      `reset_home returned live MuJoCo arm cleanly to Home Pose ("${movedValText}" -> "${resetValText}")`
    );

    // 5. Left SceneTreePanel: expand, select Panda link, focus camera
    console.log('\n5. Verifying Left SceneTreePanel hierarchy, highlight & Focus...');
    const leftCollapsed = await page.locator('#leftRail').evaluate((el) => el.classList.contains('collapsed'));
    if (leftCollapsed) {
      await page.locator('#btnToggleLeftRail').click();
      await page.waitForTimeout(350);
    }
    const treeRowsCount = await page.locator('[data-testid="scene-tree-list"] .sg-tree-row').count();
    assert(treeRowsCount >= 10, `SceneTreePanel rendered ${treeRowsCount} real MuJoCo body nodes`);

    const handRow = page.locator('[data-testid="scene-tree-list"] .sg-tree-row[data-body-name*="hand"]').first();
    assert((await handRow.count()) === 1, 'SceneTreePanel contains real Panda hand link');
    const handBodyId = await handRow.getAttribute('data-body-id');
    await handRow.click();
    await page.waitForTimeout(200);
    const isSelected = await handRow.evaluate((el) => el.classList.contains('selected'));
    assert(isSelected, `Clicking Panda hand row (body_id=${handBodyId}) highlighted node & mesh`);

    const beforeFocusShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    await page.locator(`[data-testid="tree-focus-${handBodyId}"]`).click();
    await page.waitForTimeout(550);
    const afterFocusShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const focusDiffPct = await measurePngDiffPct(page, beforeFocusShot, afterFocusShot);
    assert(focusDiffPct > 1.0, `SceneTree Focus crosshair smoothly zoomed onto hand (diff=${focusDiffPct.toFixed(2)}%)`);

    // Restore Fit View
    await page.locator('#btnFitView').click();
    await page.waitForTimeout(550);

    // 6. Viewport Inspect Bar: Visual / Collision / Wire / Joints / Fit (F)
    console.log('\n6. Verifying Viewport Inspect Bar (Visual / Collision / Wire / Joints / Fit)...');
    const cleanVisualShot = await page.locator('#viewportCanvasHost canvas').screenshot();

    await page.locator('[data-sg-layer="collision"]').click();
    await page.waitForTimeout(450);
    const collisionOn = await page.locator('[data-sg-layer="collision"]').evaluate((el) => el.classList.contains('on'));
    const collisionShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const colDiffPct = await measurePngDiffPct(page, cleanVisualShot, collisionShot);
    assert(
      collisionOn && colDiffPct > 0.3,
      `Collision overlay toggled ON with translucent cyan hulls (diff=${colDiffPct.toFixed(2)}%)`
    );

    await page.locator('[data-sg-layer="wireframe"]').click();
    await page.waitForTimeout(350);
    assert(
      await page.locator('[data-sg-layer="wireframe"]').evaluate((el) => el.classList.contains('on')),
      'Wireframe overlay toggled ON'
    );

    await page.locator('[data-sg-layer="joints"]').click();
    await page.waitForTimeout(350);
    assert(
      await page.locator('[data-sg-layer="joints"]').evaluate((el) => el.classList.contains('on')),
      'Joint axes & limit arcs overlay toggled ON'
    );

    // Toggle Visual OFF then back ON, and turn off Collision/Wire/Joints for clean framing
    await page.locator('[data-sg-layer="visual"]').click();
    await page.waitForTimeout(250);
    assert(
      !(await page.locator('[data-sg-layer="visual"]').evaluate((el) => el.classList.contains('on'))),
      'Visual layer toggled OFF cleanly'
    );
    await page.locator('[data-sg-layer="visual"]').click();
    await page.locator('[data-sg-layer="collision"]').click();
    await page.locator('[data-sg-layer="wireframe"]').click();
    await page.locator('[data-sg-layer="joints"]').click();
    await page.locator('#btnFitView').click();
    await page.waitForTimeout(550);

    // Capture Dark Studio Showcase (if requested)
    if (opts.captureShowcase) {
      fs.mkdirSync(opts.showcaseDir, { recursive: true });
      await page.screenshot({ path: path.join(opts.showcaseDir, 'studio_live_dark.png') });
      console.log('  [SHOT] Saved studio_live_dark.png');
    }

    // 7. HUMAN_TAKEOVER ('T'), 6-DoF Drag-IK, PiP Wrist/3rd/Depth & Send Diff to Agent
    console.log('\n7. Verifying HUMAN_TAKEOVER (T), 6-DoF Drag-IK, PiP Wrist/3rd/Depth & HumanDiffReady...');
    // First expand PiP and verify real live Wrist RGB, 3rd View, and Depth channels
    await page.locator('#btnPipCollapse').click();
    await page.waitForTimeout(500);
    // Advance 1 step so fresh PiP frames are guaranteed pushed
    await page.locator('#btnStepFwd').click();
    await page.waitForFunction(
      (expected) => document.querySelector('#pipProvenanceBadge')?.textContent?.trim() === expected,
      expectedFullAuth,
      { polling: 200, timeout: 20000 }
    );

    // Check PiP anti-occlusion geometry (strictly bottom-left, not overlapping viewport center)
    const pipLayout = await page.evaluate(() => {
      const vp = document.querySelector('#viewportWrap').getBoundingClientRect();
      const pip = document.querySelector('#pipWindow').getBoundingClientRect();
      return {
        vpCenterX: vp.left + vp.width * 0.5,
        vpCenterY: vp.top + vp.height * 0.5,
        pipRight: pip.right,
        pipTop: pip.top,
        pipLeft: pip.left - vp.left,
        pipBottomGap: vp.bottom - pip.bottom,
      };
    });
    assert(
      pipLayout.pipRight < pipLayout.vpCenterX && pipLayout.pipLeft <= 24 && pipLayout.pipBottomGap <= 24,
      `PiP anchored cleanly at bottom-left without occluding center subject (left=${Math.round(pipLayout.pipLeft)}px, right=${Math.round(pipLayout.pipRight)}px < centerX=${Math.round(pipLayout.vpCenterX)}px)`
    );

    const wristStats = await measureCanvasVariance(page, '#pipCanvas');
    const wristProv = (await page.locator('#pipProvenanceBadge').textContent())?.trim();
    assert(
      wristStats.found && wristStats.stddev > 3 && wristProv === expectedFullAuth,
      `PiP Wrist RGB live frame rendered with honest provenance (stddev=${wristStats.stddev.toFixed(1)}, prov="${wristProv}")`
    );

    await page.locator('[data-pip-cam="third"]').click();
    await page.waitForTimeout(600);
    const thirdStats = await measureCanvasVariance(page, '#pipCanvas');
    const thirdProv = (await page.locator('#pipProvenanceBadge').textContent())?.trim();
    assert(
      thirdStats.found && thirdStats.stddev > 5 && thirdStats.sampleSig !== wristStats.sampleSig && thirdProv === expectedFullAuth,
      `PiP 3rd View live frame distinct from Wrist (stddev=${thirdStats.stddev.toFixed(1)}, prov="${thirdProv}")`
    );

    await page.locator('[data-pip-cam="depth"]').click();
    await page.waitForTimeout(600);
    const depthStats = await measureCanvasVariance(page, '#pipCanvas');
    const depthProv = (await page.locator('#pipProvenanceBadge').textContent())?.trim();
    assert(
      depthStats.found && depthStats.stddev > 5 && depthStats.sampleSig !== thirdStats.sampleSig && depthProv === expectedFullAuth,
      `PiP Depth16 Turbo live frame distinct (stddev=${depthStats.stddev.toFixed(1)}, prov="${depthProv}")`
    );

    // Fork a branch so Intervention Diff card is active alongside HUMAN_TAKEOVER
    await page.locator('#btnForkNow').click();
    await page.waitForTimeout(450);

    // Engage HUMAN_TAKEOVER via 'T'
    await page.locator('#viewportCanvasHost').click({ position: { x: 100, y: 120 } });
    await page.keyboard.press('t');
    await page.waitForFunction(
      () => document.querySelector('#viewportWrap')?.getAttribute('data-control-state') === 'HUMAN_TAKEOVER',
      null,
      { polling: 200, timeout: 15000 }
    );
    assert(await page.locator('#takeoverBanner').isVisible(), 'Pressed T -> entered HUMAN_TAKEOVER with 2px cyan border & banner');

    // Drive real 6-DoF Drag-IK via keyboard (each drag_ik_target safely clamps to 5mm/msg -> 19 presses moves >= 3cm!)
    const beforeIkShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const ikKeys = [
      'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ', 'KeyQ',
      'KeyW', 'KeyW', 'KeyW', 'KeyW', 'KeyD', 'KeyD', 'KeyD', 'KeyD', 'Space',
    ];
    for (const key of ikKeys) {
      await page.keyboard.press(key);
      await page.waitForTimeout(105);
      await page.evaluate(() => document.querySelector('#btnStepFwd')?.click());
      await page.waitForTimeout(85);
    }
    for (let s = 0; s < 12; s++) {
      await page.evaluate(() => document.querySelector('#btnStepFwd')?.click());
      await page.waitForTimeout(75);
    }
    await page.waitForTimeout(300);

    const ikHint = (await page.locator('#takeoverIkHint').textContent())?.trim();
    const afterIkShot = await page.locator('#viewportCanvasHost canvas').screenshot();
    const ikDiffPct = await measurePngDiffPct(page, beforeIkShot, afterIkShot);
    assert(
      Boolean(ikHint?.includes('KB')) && ikDiffPct >= 0.05,
      `6-DoF Drag-IK drove live Franka Panda IK ("${ikHint}", diff=${ikDiffPct.toFixed(2)}%)`
    );

    // Complete handoff so actua-server records a real non-zero human_takeover causal diff, then poll Send Diff to Agent
    await page.locator('#btnHandBack').click();
    await page.waitForTimeout(550);
    await page.evaluate(() => {
      const btn = document.querySelector('#btnPlayPause');
      if (btn && btn.querySelector('svg') && btn.innerHTML.includes('rect')) {
        btn.click();
      }
    });
    await page.waitForTimeout(250);

    // Switch right rail to Events & Diff tab, click Send Diff to Agent -> live HumanDiffReady with non-zero ee_displacement_m
    await page.locator('[data-right-tab="events"]').click();
    await page.waitForTimeout(300);
    assert(
      await page.locator('[data-testid="intervention-diff-card"]').isVisible(),
      'Events & Diff tab displays Intervention Diff card'
    );
    await page.locator('[data-testid="btn-send-diff"]').click();
    await page.waitForFunction(
      () => document.querySelector('[data-testid="diff-header-label"]')?.textContent?.includes('Live WS'),
      null,
      { polling: 200, timeout: 15000 }
    );
    const diffHeader = (await page.locator('[data-testid="diff-header-label"]').textContent())?.trim();
    const diffOutcome = (await page.locator('[data-testid="diff-outcome-label"]').textContent())?.trim();
    const diffSummaryText = (await page.locator('[data-testid="diff-summary-text"]').textContent())?.trim() ?? '';
    const diffCardText = (await page.locator('[data-testid="intervention-diff-card"]').textContent()) ?? '';
    const dispMatch = diffSummaryText.match(/"ee_displacement_m"\s*:\s*\[\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\]/);
    const eeDispNorm = dispMatch
      ? Math.hypot(Number(dispMatch[1]), Number(dispMatch[2]), Number(dispMatch[3]))
      : 0;
    assert(
      Boolean(diffHeader?.includes('Live WS')) && eeDispNorm >= 0.03,
      `Received real non-zero actua-server HumanDiffReady ("${diffHeader}", "${diffOutcome}", |ee_disp|=${eeDispNorm.toFixed(3)}m >= 0.03m, summary=${diffCardText.slice(0, 80)})`
    );

    if (opts.captureShowcase) {
      // Re-engage HUMAN_TAKEOVER so showcase displays 2px cyan frame + IK gizmo + Wrist PiP + non-zero Live WS Diff, and wait for toast fadeout
      await page.locator('[data-pip-cam="wrist"]').click();
      await page.locator('#viewportCanvasHost').click({ position: { x: 100, y: 120 } });
      await page.keyboard.press('t');
      await page.waitForFunction(
        () => document.querySelector('#viewportWrap')?.getAttribute('data-control-state') === 'HUMAN_TAKEOVER',
        null,
        { polling: 200, timeout: 15000 }
      );
      await page.waitForTimeout(3300);
      await page.waitForFunction(
        () => !document.querySelector('#toast')?.classList.contains('show'),
        null,
        { polling: 200, timeout: 5000 }
      ).catch(() => {});
      await page.waitForTimeout(250);
      await page.screenshot({ path: path.join(opts.showcaseDir, 'studio_takeover_ik.png') });
      console.log('  [SHOT] Saved studio_takeover_ik.png');
      await page.locator('#btnHandBack').click();
      await page.waitForTimeout(500);
      await page.evaluate(() => {
        const btn = document.querySelector('#btnPlayPause');
        if (btn && btn.querySelector('svg') && btn.innerHTML.includes('rect')) btn.click();
      });
    }

    const postHandoffState = await page.locator('#viewportWrap').getAttribute('data-control-state');
    assert(
      postHandoffState === 'POLICY_AUTONOMOUS' ||
        postHandoffState === 'HANDOFF_BLENDING' ||
        postHandoffState === 'HUMAN_PAUSED_EDIT',
      `Takeover handback transitioned cleanly (state="${postHandoffState}")`
    );

    // Export Standalone Interactive HTML Viewer from live Franka Panda session
    console.log('\n8. Exporting Standalone HTML Viewer from live Franka Panda session...');
    const downloadPromise = page.waitForEvent('download');
    await page.locator('#btnExportHtml').click();
    const download = await downloadPromise;
    const standalonePath = opts.captureShowcase
      ? path.join(opts.showcaseDir, 'demo_standalone_viewer.html')
      : path.join(exportRoot, 'demo_standalone_viewer.html');
    await download.saveAs(standalonePath);
    const htmlSize = fs.statSync(standalonePath).size;
    assert(htmlSize > 4000, `Exported standalone HTML viewer (${htmlSize} bytes)`);

    // 9. Hot-swap presets via Model Switcher -> POST /api/load -> scene_graph_invalidated
    console.log('\n9. Verifying live POST /api/load hot-swapping across SO-ARM100, SO-100 URDF, ISO Flange & Franka Panda...');
    await page.locator('[data-right-tab="controls"]').click();
    await page.waitForTimeout(200);

    const presetChecks = [
      { id: 'so_arm100', expectedDof: 6, minTris: 50000, expectCameras: true },
      { id: 'so100_urdf', expectedDof: 6, minTris: 50000, expectCameras: true },
      { id: 'iso_flange_cad', expectedDof: 0, minTris: 5000, expectCameras: false },
      { id: 'franka_panda', expectedDof: 9, minTris: 55000, expectCameras: true },
    ];

    let prevInvCount = await page.evaluate(() => window.__actuaWsEvents.length);

    for (const check of presetChecks) {
      await page.locator('#btnModelSwitcher').click();
      await page.waitForTimeout(200);
      await page.locator(`.model-preset-item[data-preset-id="${check.id}"]`).click();

      await page.waitForFunction(
        ({ targetId, targetDof, minTris, prevCount }) => {
          const wrap = document.querySelector('#viewportWrap');
          const sid = wrap?.getAttribute('data-scene-id');
          const dof = Number(wrap?.getAttribute('data-scene-dof') || '-1');
          const tris = Number(wrap?.getAttribute('data-scene-triangles') || '0');
          const live = wrap?.getAttribute('data-scene-live') === 'true';
          const invCount = window.__actuaWsEvents.length;
          return live && sid === targetId && dof === targetDof && tris >= minTris && invCount > prevCount;
        },
        { targetId: check.id, targetDof: check.expectedDof, minTris: check.minTris, prevCount: prevInvCount },
        { polling: 200, timeout: 25000 }
      );

      prevInvCount = await page.evaluate(() => window.__actuaWsEvents.length);
      const actualTris = Number(await page.locator('#viewportWrap').getAttribute('data-scene-triangles'));
      const actualSliders = await page.locator('[data-testid="ndof-slider-list"] input[type="range"]').count();
      assert(
        actualSliders === check.expectedDof,
        `Hot-swapped preset "${check.id}" via POST /api/load + scene_graph_invalidated (${actualTris} tris, ${actualSliders} DoF sliders)`
      );

      if (!check.expectCameras) {
        const pipHidden = await page.locator('#pipWindow').evaluate((el) => el.classList.contains('no-cameras'));
        assert(pipHidden, `0-camera CAD preset "${check.id}" auto-hid Robot Camera PiP`);
      }

      // Verify WebGL canvas renders real non-blank geometry for each preset
      await page.waitForTimeout(450);
      const presetShot = await page.locator('#viewportCanvasHost canvas').screenshot();
      const presetStats = await measurePngVariance(page, presetShot);
      assert(
        presetStats.stddev > 4 && presetStats.distinctBins >= 6,
        `Preset "${check.id}" rendered non-blank PBR viewport (stddev=${presetStats.stddev.toFixed(1)})`
      );
    }

    // Check zero console/page/protocol errors on Studio
    console.log('\n10. Checking zero console/page/protocol errors on Studio...');
    assert(consoleErrors.length === 0, `Studio zero console.error (got ${consoleErrors.length}: ${consoleErrors.join('; ')})`);
    assert(pageErrors.length === 0, `Studio zero pageerror (got ${pageErrors.length}: ${pageErrors.join('; ')})`);
    assert(
      droppedWsWarnings.length === 0,
      `Studio zero dropped WS protocol frames (got ${droppedWsWarnings.length})`
    );
    await page.close();

    // 11. Open exported Standalone HTML Viewer in a fresh Chromium tab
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
      viewerProv === expectedFullAuth,
      `Standalone viewer carries honest "${viewerProv}" provenance`
    );

    await viewerPage.locator('#bMain').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bBranch').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bGhost').click();
    await viewerPage.waitForTimeout(120);
    await viewerPage.locator('#bGhost').click();
    await viewerPage.locator('#bPlay').click();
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

    console.log('\nALL v0.2 LIVE BROWSER E2E ASSERTIONS PASSED!');
  } finally {
    await cleanup();
  }
}

main().catch((err) => {
  console.error('\n[E2E FAILED]', err);
  process.exit(1);
});
