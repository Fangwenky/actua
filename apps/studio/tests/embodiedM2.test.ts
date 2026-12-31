import { describe, expect, it } from 'vitest';
import {
  CameraPipFrameMsg,
  JointTelemetryFrameMsg,
  PolicyStatusMsg,
  makeCameraPipChannelKey,
} from '../src/protocol/types';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_C_TABLETOP_GRASP } from '../src/sim/scenes';
import {
  JointTelemetryPanel,
  classifyTorqueSaturation,
  computeJointLimitMargin,
  formatEeErrorMm,
} from '../src/telemetry/jointTelemetry';
import {
  RobotCameraPipController,
  buildSafeCameraDataUrl,
  clampPipPosition,
  colorizeDepth16Buffer,
  formatPipPolicyBadges,
  formatPipProvenance,
  getDepthColormapLut,
  renderRobotCameraPiP,
  sampleDepthColormap,
  selectLiveCameraFrame,
} from '../src/viewport/cameraPip';

class MockClassList {
  private set = new Set<string>();
  toggle(name: string, force?: boolean): boolean {
    const add = force === undefined ? !this.set.has(name) : force;
    if (add) this.set.add(name);
    else this.set.delete(name);
    return add;
  }
  contains(name: string): boolean {
    return this.set.has(name);
  }
  setFromString(s: string): void {
    this.set = new Set(s.split(/\s+/).filter(Boolean));
  }
}

class MockNode {
  tagName: string;
  children: MockNode[] = [];
  dataset: Record<string, string> = {};
  attrs: Record<string, string> = {};
  style: Record<string, string> = {};
  classList = new MockClassList();
  listeners = new Map<string, Array<{ fn: (e: unknown) => void; signal?: AbortSignal }>>();
  title = '';
  rect = { left: 0, top: 0, width: 282, height: 196 };
  private _text = '';
  ownerDocument: MockDoc;

  constructor(tag: string, doc: MockDoc) {
    this.tagName = tag.toUpperCase();
    this.ownerDocument = doc;
  }

  set className(v: string) {
    this.classList.setFromString(v);
  }

  get textContent(): string {
    return this._text;
  }

  set textContent(v: string) {
    this._text = v;
    if (v === '') this.children = [];
  }

  setAttribute(k: string, v: string): void {
    this.attrs[k] = v;
  }

  getAttribute(k: string): string | null {
    return this.attrs[k] ?? null;
  }

  getBoundingClientRect() {
    return this.rect;
  }

  appendChild(child: MockNode): MockNode {
    this.children.push(child);
    return child;
  }

  append(...nodes: MockNode[]): void {
    for (const n of nodes) this.children.push(n);
  }

  addEventListener(type: string, fn: (e: unknown) => void, opts?: { signal?: AbortSignal }): void {
    const arr = this.listeners.get(type) ?? [];
    arr.push({ fn, signal: opts?.signal });
    this.listeners.set(type, arr);
  }

  dispatch(type: string, event: unknown = {}): void {
    for (const entry of this.listeners.get(type) ?? []) {
      if (!entry.signal?.aborted) entry.fn(event);
    }
  }

  findByTestId(id: string): MockNode | null {
    if (this.dataset.testid === id) return this;
    for (const c of this.children) {
      const f = c.findByTestId(id);
      if (f) return f;
    }
    return null;
  }

  findByJointName(name: string): MockNode | null {
    if (this.dataset.jointName === name) return this;
    for (const c of this.children) {
      const f = c.findByJointName(name);
      if (f) return f;
    }
    return null;
  }
}

class MockDoc {
  createElement(tag: string): MockNode {
    return new MockNode(tag, this);
  }
}

function createMockCanvas() {
  const ops: string[] = [];
  const drawnImages: unknown[] = [];
  const putImageDataCalls: unknown[] = [];
  const texts: string[] = [];
  const ctx = {
    fillStyle: '',
    strokeStyle: '',
    lineWidth: 1,
    lineCap: 'butt',
    font: '',
    textAlign: 'left',
    clearRect: () => ops.push('clearRect'),
    fillRect: () => ops.push('fillRect'),
    strokeRect: () => ops.push('strokeRect'),
    beginPath: () => ops.push('beginPath'),
    moveTo: () => ops.push('moveTo'),
    lineTo: () => ops.push('lineTo'),
    arc: () => ops.push('arc'),
    ellipse: () => ops.push('ellipse'),
    stroke: () => ops.push('stroke'),
    fill: () => ops.push('fill'),
    save: () => ops.push('save'),
    restore: () => ops.push('restore'),
    setLineDash: () => ops.push('setLineDash'),
    measureText: (txt: string) => ({ width: txt.length * 5 }),
    fillText: (txt: string) => {
      ops.push('fillText');
      texts.push(txt);
    },
    drawImage: (img: unknown) => {
      ops.push('drawImage');
      drawnImages.push(img);
    },
    putImageData: (data: unknown) => {
      ops.push('putImageData');
      putImageDataCalls.push(data);
    },
    createLinearGradient: () => ({
      addColorStop: () => ops.push('addColorStop'),
    }),
  };
  return {
    width: 282,
    height: 132,
    ops,
    drawnImages,
    putImageDataCalls,
    texts,
    getContext: () => ctx,
  };
}

describe('Mode C Robot Camera PiP (Drag Clamping, Collapse, Colormaps & Provenance)', () => {
  it('clamps PiP position strictly inside viewport bounds and handles collapse/expand/dispose', () => {
    expect(clampPipPosition(-40, -10, 282, 196, 900, 620, 8)).toEqual({ x: 8, y: 8 });
    expect(clampPipPosition(850, 590, 282, 196, 900, 620, 8)).toEqual({
      x: 900 - 282 - 8,
      y: 620 - 196 - 8,
    });
    expect(clampPipPosition(Number.NaN, Number.POSITIVE_INFINITY, 282, 196, 900, 620, 8)).toEqual({
      x: 8,
      y: 8,
    });

    const doc = new MockDoc();
    const pipWindow = doc.createElement('div');
    pipWindow.rect = { left: 400, top: 300, width: 282, height: 196 };
    const dragHandle = doc.createElement('div');
    const viewportWrap = doc.createElement('div');
    viewportWrap.rect = { left: 0, top: 0, width: 900, height: 620 };
    const canvas = createMockCanvas();
    const tagEl = doc.createElement('div');
    const collapseBtn = doc.createElement('button');
    const colormapBtn = doc.createElement('button');
    const tabWrist = doc.createElement('button');
    tabWrist.dataset.pipCam = 'wrist';
    const tabThird = doc.createElement('button');
    tabThird.dataset.pipCam = 'third';
    const tabDepth = doc.createElement('button');
    tabDepth.dataset.pipCam = 'depth';

    const ctrl = new RobotCameraPipController({
      pipWindow: pipWindow as unknown as HTMLElement,
      dragHandle: dragHandle as unknown as HTMLElement,
      viewportWrap: viewportWrap as unknown as HTMLElement,
      canvas: canvas as unknown as HTMLCanvasElement,
      tagEl: tagEl as unknown as HTMLElement,
      collapseBtn: collapseBtn as unknown as HTMLButtonElement,
      colormapBtn: colormapBtn as unknown as HTMLButtonElement,
      policyNameEl: doc.createElement('span') as unknown as HTMLElement,
      policyMetricsEl: doc.createElement('span') as unknown as HTMLElement,
      chunkBadgeEl: doc.createElement('span') as unknown as HTMLElement,
      clockBadgeEl: doc.createElement('span') as unknown as HTMLElement,
      stateBadgeEl: doc.createElement('span') as unknown as HTMLElement,
      provenanceBadgeEl: doc.createElement('span') as unknown as HTMLElement,
      viewTabs: [tabWrist, tabThird, tabDepth] as unknown as HTMLButtonElement[],
    });

    // Drag beyond bottom-right boundary -> clamped to (610, 416)
    dragHandle.dispatch('pointerdown', { clientX: 420, clientY: 310, pointerId: 1, target: { closest: () => null } });
    dragHandle.dispatch('pointermove', { clientX: 1200, clientY: 1000 });
    dragHandle.dispatch('pointerup', {});
    expect(pipWindow.style.left).toBe('610px');
    expect(pipWindow.style.top).toBe('416px');

    // Viewport shrinks -> re-clamps inside new bounds
    viewportWrap.rect = { left: 0, top: 0, width: 600, height: 420 };
    ctrl.clampCurrentPositionToViewport();
    expect(pipWindow.style.left).toBe('310px');
    expect(pipWindow.style.top).toBe('216px');

    // Collapse & expand toggle
    collapseBtn.dispatch('click');
    expect(ctrl.isCollapsed()).toBe(true);
    expect(pipWindow.classList.contains('collapsed')).toBe(true);
    expect(collapseBtn.getAttribute('aria-expanded')).toBe('false');
    collapseBtn.dispatch('click');
    expect(ctrl.isCollapsed()).toBe(false);
    expect(pipWindow.classList.contains('collapsed')).toBe(false);

    // View switch to Depth exposes Turbo/Viridis colormap toggle
    tabDepth.dispatch('click');
    expect(ctrl.getView()).toBe('depth');
    expect(colormapBtn.style.display).toBe('inline-flex');
    expect(ctrl.getColormap()).toBe('turbo');
    colormapBtn.dispatch('click');
    expect(ctrl.getColormap()).toBe('viridis');

    // Dispose aborts listeners cleanly so subsequent clicks have no effect
    ctrl.dispose();
    collapseBtn.dispatch('click');
    expect(ctrl.isCollapsed()).toBe(false);
  });

  it('renders Wrist, 3rd Person, and Turbo/Viridis Depth colormaps (standard metric polarity) and selects coexisting RGB+Depth channels', () => {
    // P2-2: Precomputed 256-entry RGB LUTs
    expect(getDepthColormapLut('turbo').length).toBe(256 * 3);
    expect(getDepthColormapLut('viridis').length).toBe(256 * 3);

    const turboNear = sampleDepthColormap(0.0, 'turbo');
    const turboFar = sampleDepthColormap(1.0, 'turbo');
    expect(turboNear).not.toEqual(turboFar);

    const viridisMid = sampleDepthColormap(0.5, 'viridis');
    expect(viridisMid[1]).toBeGreaterThan(100);

    // P2-5: Standard metric Depth16 polarity (near=depth_min_m -> norm 0.0, far=depth_max_m -> norm 1.0)
    const depthBuf = new Uint16Array([30, 765, 1500, 0]);
    const rgbaTurbo = colorizeDepth16Buffer(depthBuf, 2, 2, 'turbo', 0.03, 1.5);
    const rgbaViridis = colorizeDepth16Buffer(depthBuf, 2, 2, 'viridis', 0.03, 1.5);
    expect(rgbaTurbo.length).toBe(16);
    expect(rgbaTurbo[3]).toBe(255);
    expect(Array.from(rgbaTurbo)).not.toEqual(Array.from(rgbaViridis));

    // Pixel 0 (30mm == depth_min_m) -> sampleDepthColormap(0, 'turbo')
    expect([rgbaTurbo[0], rgbaTurbo[1], rgbaTurbo[2]]).toEqual(turboNear);
    // Pixel 2 (1500mm == depth_max_m) -> sampleDepthColormap(1, 'turbo')
    expect([rgbaTurbo[8], rgbaTurbo[9], rgbaTurbo[10]]).toEqual(turboFar);

    const engine = new OfflineReplayEngine();
    const frame = engine.sampleAt(SCENE_C_TABLETOP_GRASP, SCENE_C_TABLETOP_GRASP.initialBranches[1]!, 2.0);
    const doc = new MockDoc();
    const tagEl = doc.createElement('div');
    const canvas = createMockCanvas();

    renderRobotCameraPiP(
      canvas as unknown as HTMLCanvasElement,
      tagEl as unknown as HTMLElement,
      frame,
      'depth',
      'POLICY_AUTONOMOUS',
      'viridis'
    );
    expect(tagEl.textContent).toContain('VIRIDIS');
    // P2-3: Legend renders min/max metric labels with pill framing
    expect(canvas.texts).toContain('0.03m');
    expect(canvas.texts).toContain('1.50m');
    expect(canvas.ops.length).toBeGreaterThan(20);

    expect(buildSafeCameraDataUrl('rgb8_png_b64', 'AAAA')).toBe('data:image/png;base64,AAAA');
    expect(buildSafeCameraDataUrl('jpeg_b64', 'AAAA')).toBe('data:image/jpeg;base64,AAAA');

    // P1-1: Same camera ('wrist') coexisting color + depth channels via composite keys
    const wristRgb: CameraPipFrameMsg = {
      type: 'camera_pip_frame',
      camera_id: 'wrist',
      encoding: 'rgb8_png_b64',
      width: 224,
      height: 224,
      sim_step: 1,
      sim_time_ns: 1000,
      data_b64: 'AAAA',
    };
    const wristDepth: CameraPipFrameMsg = {
      type: 'camera_pip_frame',
      camera_id: 'wrist',
      encoding: 'depth16_png_b64',
      width: 224,
      height: 224,
      sim_step: 1,
      sim_time_ns: 1000,
      data_b64: 'BBBB',
      depth_min_m: 0.03,
      depth_max_m: 1.5,
    };
    const thirdRgb: CameraPipFrameMsg = {
      type: 'camera_pip_frame',
      camera_id: 'third_person',
      encoding: 'jpeg_b64',
      width: 320,
      height: 240,
      sim_step: 1,
      sim_time_ns: 1000,
      data_b64: 'CCCC',
    };
    const map = new Map<string, CameraPipFrameMsg>([
      [makeCameraPipChannelKey('wrist', 'color'), wristRgb],
      [makeCameraPipChannelKey('wrist', 'depth'), wristDepth],
      [makeCameraPipChannelKey('third_person', 'color'), thirdRgb],
    ]);
    expect(selectLiveCameraFrame(map, 'wrist')?.encoding).toBe('rgb8_png_b64');
    expect(selectLiveCameraFrame(map, 'depth')?.encoding).toBe('depth16_png_b64');
    expect(selectLiveCameraFrame(map, 'depth')?.camera_id).toBe('wrist');
    expect(selectLiveCameraFrame(map, 'third')?.camera_id).toBe('third_person');
  });

  it('P1-2 & P1-3 & P2-2: double-buffers async live frames without flicker, enforces honest PiP provenance, and caches colorized depth frames', () => {
    const createdImages: Array<{
      src: string;
      onload: (() => void) | null;
      onerror: (() => void) | null;
    }> = [];
    const origImage = (globalThis as Record<string, unknown>).Image;
    const origDocument = (globalThis as Record<string, unknown>).document;

    class MockAsyncImage {
      src = '';
      onload: (() => void) | null = null;
      onerror: (() => void) | null = null;
      constructor() {
        createdImages.push(this);
      }
    }

    let getImageDataCalls = 0;
    const mockScratchCtx = {
      drawImage: () => {},
      getImageData: (_x: number, _y: number, w: number, h: number) => {
        getImageDataCalls += 1;
        const data = new Uint8ClampedArray(w * h * 4);
        data[0] = 0; // near
        data[4] = 255; // far
        return { data, width: w, height: h };
      },
    };
    const mockScratchCanvas = {
      width: 0,
      height: 0,
      getContext: () => mockScratchCtx,
    };

    (globalThis as Record<string, unknown>).Image = MockAsyncImage;
    (globalThis as Record<string, unknown>).document = {
      createElement: () => mockScratchCanvas,
    };

    try {
      const doc = new MockDoc();
      const pipWindow = doc.createElement('div');
      const dragHandle = doc.createElement('div');
      const viewportWrap = doc.createElement('div');
      const canvas = createMockCanvas();
      canvas.width = 4;
      canvas.height = 2;
      const tagEl = doc.createElement('div');
      const provenanceBadgeEl = doc.createElement('span');
      const tabWrist = doc.createElement('button');
      tabWrist.dataset.pipCam = 'wrist';
      const tabDepth = doc.createElement('button');
      tabDepth.dataset.pipCam = 'depth';

      const ctrl = new RobotCameraPipController({
        pipWindow: pipWindow as unknown as HTMLElement,
        dragHandle: dragHandle as unknown as HTMLElement,
        viewportWrap: viewportWrap as unknown as HTMLElement,
        canvas: canvas as unknown as HTMLCanvasElement,
        tagEl: tagEl as unknown as HTMLElement,
        collapseBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        colormapBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        policyNameEl: doc.createElement('span') as unknown as HTMLElement,
        policyMetricsEl: doc.createElement('span') as unknown as HTMLElement,
        chunkBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        clockBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        stateBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        provenanceBadgeEl: provenanceBadgeEl as unknown as HTMLElement,
        viewTabs: [tabWrist, tabDepth] as unknown as HTMLButtonElement[],
      });

      const engine = new OfflineReplayEngine();
      const simFrame = engine.sampleAt(SCENE_C_TABLETOP_GRASP, SCENE_C_TABLETOP_GRASP.initialBranches[0]!, 1.0);
      const makeRgb = (step: number, data_b64: string): CameraPipFrameMsg => ({
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'rgb8_png_b64',
        width: 224,
        height: 224,
        sim_step: step,
        sim_time_ns: step * 50_000_000,
        data_b64,
      });

      // Step 1: pending decode -> falls back to procedural Canvas 2D -> MUST show Preview (P1-3)
      const framesStep1 = new Map([[makeCameraPipChannelKey('wrist', 'color'), makeRgb(1, 'AAAA')]]);
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep1,
      });
      expect(createdImages.length).toBe(1);
      expect(canvas.drawnImages.length).toBe(0);
      expect(provenanceBadgeEl.textContent).toBe('Preview');
      expect(provenanceBadgeEl.classList.contains('native')).toBe(false);

      // Step 1 finishes decoding -> renders live ready image and shows Native provenance
      createdImages[0]!.onload?.();
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep1,
      });
      expect(canvas.drawnImages.length).toBe(1);
      expect(canvas.drawnImages[0]).toBe(createdImages[0]);
      expect(tagEl.textContent).toContain('STEP 1');
      expect(provenanceBadgeEl.textContent).toBe('Native · linux-x86_64-mj4.2.0');
      expect(provenanceBadgeEl.classList.contains('native')).toBe(true);

      // P1-2: Step 2 arrives while async decoding is still pending -> MUST keep drawing Step 1 ready image without flicker!
      const framesStep2 = new Map([[makeCameraPipChannelKey('wrist', 'color'), makeRgb(2, 'BBBB')]]);
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep2,
      });
      expect(createdImages.length).toBe(2);
      expect(canvas.drawnImages.length).toBe(2);
      expect(canvas.drawnImages[1]).toBe(createdImages[0]);
      expect(tagEl.textContent).toContain('STEP 1');
      expect(provenanceBadgeEl.textContent).toBe('Native · linux-x86_64-mj4.2.0');

      // Step 3 supersedes Step 2 before Step 2 finishes -> Step 2 handlers detached (no stale swap!)
      const framesStep3 = new Map([[makeCameraPipChannelKey('wrist', 'color'), makeRgb(3, 'CCCC')]]);
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep3,
      });
      expect(createdImages.length).toBe(3);
      expect(createdImages[1]!.onload).toBeNull();
      expect(createdImages[1]!.onerror).toBeNull();

      // Step 3 completes decode -> atomically swaps ready to Step 3
      createdImages[2]!.onload?.();
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep3,
      });
      expect(canvas.drawnImages.at(-1)).toBe(createdImages[2]);
      expect(tagEl.textContent).toContain('STEP 3');

      // P1-3: Switch to Depth view while server only sends RGB -> falls back to procedural -> MUST show Preview!
      ctrl.setView('depth');
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep3,
      });
      expect(provenanceBadgeEl.textContent).toBe('Preview');
      expect(provenanceBadgeEl.classList.contains('native')).toBe(false);

      // P2-2: Live depth frame rendered twice reuses colorized ImageData cache (getImageData called once)
      const depthMsg: CameraPipFrameMsg = {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'depth16_png_b64',
        width: 224,
        height: 224,
        sim_step: 4,
        sim_time_ns: 200_000_000,
        data_b64: 'DDDD',
        depth_min_m: 0.03,
        depth_max_m: 1.5,
      };
      const framesWithDepth = new Map<string, CameraPipFrameMsg>([
        [makeCameraPipChannelKey('wrist', 'color'), makeRgb(3, 'CCCC')],
        [makeCameraPipChannelKey('wrist', 'depth'), depthMsg],
      ]);
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesWithDepth,
      });
      createdImages.at(-1)!.onload?.();
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesWithDepth,
      });
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesWithDepth,
      });
      expect(getImageDataCalls).toBe(1);
      expect(canvas.putImageDataCalls.length).toBe(2);
      expect(provenanceBadgeEl.textContent).toBe('Native · linux-x86_64-mj4.2.0');

      // Queue Step 5 pending and dispose() -> pending Image handlers detached cleanly
      const framesStep5 = new Map([[makeCameraPipChannelKey('wrist', 'color'), makeRgb(5, 'EEEE')]]);
      ctrl.setView('wrist');
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: framesStep5,
      });
      const pendingStep5 = createdImages.at(-1)!;
      ctrl.dispose();
      expect(pendingStep5.onload).toBeNull();
      expect(pendingStep5.onerror).toBeNull();
    } finally {
      (globalThis as Record<string, unknown>).Image = origImage;
      (globalThis as Record<string, unknown>).document = origDocument;
    }
  });

  it('P2-R2-1: deduplicates failed corrupt frame decode via lastFailedSignature at 60Hz and recovers on new frame or clearDecodedFrames()', () => {
    const createdImages: Array<{
      src: string;
      onload: (() => void) | null;
      onerror: (() => void) | null;
    }> = [];
    const origImage = (globalThis as Record<string, unknown>).Image;

    class MockAsyncImage {
      src = '';
      onload: (() => void) | null = null;
      onerror: (() => void) | null = null;
      constructor() {
        createdImages.push(this);
      }
    }

    (globalThis as Record<string, unknown>).Image = MockAsyncImage;

    try {
      const doc = new MockDoc();
      const canvas = createMockCanvas();
      const tagEl = doc.createElement('div');
      const provenanceBadgeEl = doc.createElement('span');
      const tabWrist = doc.createElement('button');
      tabWrist.dataset.pipCam = 'wrist';

      const ctrl = new RobotCameraPipController({
        pipWindow: doc.createElement('div') as unknown as HTMLElement,
        dragHandle: doc.createElement('div') as unknown as HTMLElement,
        viewportWrap: doc.createElement('div') as unknown as HTMLElement,
        canvas: canvas as unknown as HTMLCanvasElement,
        tagEl: tagEl as unknown as HTMLElement,
        collapseBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        colormapBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        policyNameEl: doc.createElement('span') as unknown as HTMLElement,
        policyMetricsEl: doc.createElement('span') as unknown as HTMLElement,
        chunkBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        clockBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        stateBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        provenanceBadgeEl: provenanceBadgeEl as unknown as HTMLElement,
        viewTabs: [tabWrist] as unknown as HTMLButtonElement[],
      });

      const engine = new OfflineReplayEngine();
      const simFrame = engine.sampleAt(SCENE_C_TABLETOP_GRASP, SCENE_C_TABLETOP_GRASP.initialBranches[0]!, 1.0);
      const corruptFrame: CameraPipFrameMsg = {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'rgb8_png_b64',
        width: 224,
        height: 224,
        sim_step: 10,
        sim_time_ns: 200_000_000,
        data_b64: 'CORRUPTPAYLOAD==',
      };
      const corruptMap = new Map([[makeCameraPipChannelKey('wrist', 'color'), corruptFrame]]);

      // First render schedules 1 Image decode, which fails with onerror
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: corruptMap,
      });
      expect(createdImages.length).toBe(1);
      createdImages[0]!.onerror?.();

      // 15 subsequent 60Hz RAF renders with the SAME corrupt signature MUST NOT create any new Image!
      for (let i = 0; i < 15; i++) {
        ctrl.render({
          frame: simFrame,
          controlState: 'POLICY_AUTONOMOUS',
          authority: 'native',
          platformTag: 'linux-x86_64-mj4.2.0',
          isLiveConnected: true,
          liveFrames: corruptMap,
        });
      }
      expect(createdImages.length).toBe(1);
      expect(provenanceBadgeEl.textContent).toBe('Preview');

      // When a new frame with a new sim_step / data_b64 arrives, decoding resumes cleanly
      const recoveredFrame: CameraPipFrameMsg = {
        ...corruptFrame,
        sim_step: 11,
        sim_time_ns: 220_000_000,
        data_b64: 'GOODPNGPAYLOAD==',
      };
      const recoveredMap = new Map([[makeCameraPipChannelKey('wrist', 'color'), recoveredFrame]]);
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: recoveredMap,
      });
      expect(createdImages.length).toBe(2);
      createdImages[1]!.onload?.();

      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: recoveredMap,
      });
      expect(canvas.drawnImages.at(-1)).toBe(createdImages[1]);
      expect(provenanceBadgeEl.textContent).toBe('Native · linux-x86_64-mj4.2.0');

      // clearDecodedFrames() clears lastFailedSignature so a reconnect can retry cleanly
      ctrl.clearDecodedFrames();
      ctrl.render({
        frame: simFrame,
        controlState: 'POLICY_AUTONOMOUS',
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        isLiveConnected: true,
        liveFrames: corruptMap,
      });
      expect(createdImages.length).toBe(3);

      ctrl.dispose();
    } finally {
      (globalThis as Record<string, unknown>).Image = origImage;
    }
  });

  it('enforces Risk R1 honest provenance and tabular-nums policy status formatting', () => {
    expect(formatPipProvenance('native', 'linux-x86_64-mj4.2.0', false, true)).toEqual({
      label: 'Preview',
      isNative: false,
    });
    expect(formatPipProvenance('native', 'linux-x86_64-mj4.2.0', true, false)).toEqual({
      label: 'Preview',
      isNative: false,
    });
    expect(formatPipProvenance('native', '', true, true)).toEqual({
      label: 'Preview',
      isNative: false,
    });
    expect(formatPipProvenance('native', 'linux-x86_64-mj4.2.0', true, true)).toEqual({
      label: 'Native · linux-x86_64-mj4.2.0',
      isNative: true,
    });

    const status: PolicyStatusMsg = {
      type: 'policy_status',
      policy_name: 'pi0-fast',
      connected: true,
      control_hz: 20,
      p99_latency_ms: 16.4,
      clock_mode: 'lockstep',
      action_chunk_len: 16,
      action_chunk_idx: 4,
      reset_action_chunk_count: 1,
    };
    const badges = formatPipPolicyBadges(status, 'HANDOFF_BLENDING');
    expect(badges.policyName).toBe('pi0-fast');
    expect(badges.hzText).toBe('20 Hz');
    expect(badges.latencyText).toBe('16.4 ms');
    expect(badges.chunkText).toBe('Chunk 04/16');
    expect(badges.clockMode).toBe('LOCKSTEP');
    expect(badges.stateLabel).toBe('BLENDING');
  });
});

describe('Mode C Joint & Grasp Telemetry Thresholds & In-Place DOM Panel', () => {
  it('P2-4: classifies torque saturation thresholds (<85% normal, >=85% Amber, >=100% Crimson) and EE mm error', () => {
    expect(classifyTorqueSaturation(8.49, 10)).toMatchObject({
      severity: 'normal',
      colorVar: '--sem-policy-ok',
    });
    // Exact 85.0% boundary must classify as warn Amber (--sem-force)
    expect(classifyTorqueSaturation(8.5, 10)).toMatchObject({
      severity: 'warn',
      colorVar: '--sem-force',
    });
    expect(classifyTorqueSaturation(-8.5, 10)).toMatchObject({
      severity: 'warn',
      colorVar: '--sem-force',
    });
    expect(classifyTorqueSaturation(9.99, 10)).toMatchObject({
      severity: 'warn',
      colorVar: '--sem-force',
    });
    expect(classifyTorqueSaturation(10.0, 10)).toMatchObject({
      severity: 'overload',
      colorVar: '--sem-alert',
    });
    expect(classifyTorqueSaturation(-12.5, 10)).toMatchObject({
      severity: 'overload',
      colorVar: '--sem-alert',
    });

    expect(formatEeErrorMm(0.0185)).toBeCloseTo(18.5, 4);
    expect(formatEeErrorMm(-0.02)).toBe(0);
    expect(formatEeErrorMm(Number.NaN)).toBe(0);

    expect(computeJointLimitMargin(0, -1, 1)).toMatchObject({
      normalizedPos: 0.5,
      nearLimit: false,
      outOfLimit: false,
    });
    expect(computeJointLimitMargin(0.95, -1, 1)).toMatchObject({
      nearLimit: true,
      outOfLimit: false,
    });
    expect(computeJointLimitMargin(1.2, -1, 1)).toMatchObject({
      nearLimit: true,
      outOfLimit: true,
    });
  });

  it('updates joint rows in-place without rebuilding DOM nodes and highlights Grasp Slip safely', () => {
    const doc = new MockDoc();
    const container = doc.createElement('div');
    const panel = new JointTelemetryPanel(container as unknown as HTMLElement);

    const frame1: JointTelemetryFrameMsg = {
      type: 'joint_telemetry_frame',
      sim_step: 10,
      sim_time_ns: 20_000_000,
      joints: [
        {
          name: 'shoulder_lift',
          pos_rad: 0.4,
          vel_rad_s: 0.1,
          torque_nm: 6.0,
          torque_limit_nm: 10.0,
          limit_min_rad: -1.5,
          limit_max_rad: 1.5,
        },
        {
          name: 'gripper<script>',
          pos_rad: 0.9,
          vel_rad_s: 0.0,
          torque_nm: 9.0,
          torque_limit_nm: 10.0,
          limit_min_rad: 0.0,
          limit_max_rad: 1.0,
        },
      ],
      ee_pos_err_m: 0.012,
      grasp_slip_detected: false,
      stage_progress: 0.4,
    };

    panel.update(frame1);
    const row1Before = container.findByJointName('shoulder_lift');
    const row2Before = container.findByJointName('gripper<script>');
    expect(row1Before?.dataset.torqueSeverity).toBe('normal');
    expect(row2Before?.dataset.torqueSeverity).toBe('warn');
    expect(container.findByTestId('joint-ee-err-mm')?.textContent).toBe('12.0 mm');
    expect(container.findByTestId('grasp-slip-chip')?.classList.contains('ok')).toBe(true);
    expect(container.findByTestId('stage-progress-val')?.textContent).toBe('40%');

    // Second update: overload torque + grasp slip active -> same DOM nodes reused in-place
    const frame2: JointTelemetryFrameMsg = {
      ...frame1,
      sim_step: 11,
      joints: [
        { ...frame1.joints[0]!, torque_nm: 10.4 },
        { ...frame1.joints[1]!, torque_nm: 5.0 },
      ],
      ee_pos_err_m: 0.0385,
      grasp_slip_detected: true,
      stage_progress: 0.72,
    };
    panel.update(frame2);

    expect(container.findByJointName('shoulder_lift')).toBe(row1Before);
    expect(container.findByJointName('gripper<script>')).toBe(row2Before);
    expect(row1Before?.dataset.torqueSeverity).toBe('overload');
    expect(row2Before?.dataset.torqueSeverity).toBe('normal');
    expect(container.findByTestId('joint-ee-err-mm')?.textContent).toBe('38.5 mm');
    expect(container.findByTestId('grasp-slip-chip')?.classList.contains('alert')).toBe(true);
    expect(container.findByTestId('stage-progress-val')?.textContent).toBe('72%');
  });
});

describe('P2-6: Light & Dark Theme CSS Token Compliance for Takeover Banner & Camera PiP', () => {
  it('defines light and dark tokens and avoids hardcoded dark colors in takeover-banner and PiP CSS', async () => {
    const fsModName = 'node:fs';
    const fsMod = (await import(/* @vite-ignore */ fsModName)) as {
      readFileSync: (path: URL, encoding: string) => string;
    };
    const tokensCss = fsMod.readFileSync(
      new URL('../src/styles/tokens.css', import.meta.url),
      'utf-8'
    );
    const studioCss = fsMod.readFileSync(
      new URL('../src/styles/studio.css', import.meta.url),
      'utf-8'
    );

    const requiredTokens = [
      '--banner-takeover-bg',
      '--banner-takeover-text',
      '--banner-blending-bg',
      '--banner-fault-bg',
      '--on-sem-human',
      '--pip-canvas-bg-top',
      '--pip-canvas-bg-bot',
      '--pip-tag-bg',
      '--pip-tag-text',
    ];
    const lightBlock = tokensCss.split('[data-theme="light"]')[1] ?? '';
    for (const token of requiredTokens) {
      expect(tokensCss).toContain(token);
      expect(lightBlock).toContain(token);
    }

    // Ensure old hardcoded dark colors are completely removed from studio.css
    expect(studioCss).not.toContain('rgba(8, 25, 34, 0.90)');
    expect(studioCss).not.toContain('rgba(24, 18, 42, 0.92)');
    expect(studioCss).not.toContain('rgba(42, 12, 16, 0.92)');
    expect(studioCss).not.toContain('background: #090B0E');
    expect(studioCss).not.toContain('color: #061318');

    // P2-6: Standalone Viewer mode lifts PiP above bottom scrubber to avoid 1280px overlap
    expect(studioCss).toMatch(/\[data-view="export"\]\s+\.pip-window\s*\{[^}]*bottom:\s*84px;/);
  });
});
