import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import {
  buildFrankaPandaSceneGraph,
  buildIso9409FlangeSceneGraph,
} from '../src/protocol/sceneGraphFixtures';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_C_TABLETOP_GRASP } from '../src/sim/scenes';
import { resolveExportTitleText } from '../src/ui/controller';
import { createSvgIcon, svgIconMarkup } from '../src/ui/icons';
import {
  JointControlPanel,
  classifyJointControlLimit,
  formatJointControlValue,
} from '../src/ui/jointControlPanel';
import { computeResponsiveWorkspaceLayout } from '../src/ui/layout';
import { formatCompactProvenanceLabel } from '../src/ui/sanitize';
import {
  SceneTreePanel,
  computeSceneTreeFilterMatches,
} from '../src/ui/sceneTreePanel';
import { generateStandaloneHtmlSnapshot } from '../src/viewer/exporter';
import {
  PIP_CAPSULE_HEIGHT_PX,
  PIP_CAPSULE_WIDTH_PX,
  PIP_EXPANDED_HEIGHT_PX,
  PIP_EXPANDED_WIDTH_PX,
  RobotCameraPipController,
} from '../src/viewport/cameraPip';
import {
  COMPASS_SIZE_PX,
  OrientationCompass,
} from '../src/viewport/orientationCompass';
import {
  PBR_ENV_INTENSITY_DARK,
  PBR_ENV_INTENSITY_LIGHT,
  PBR_EXPOSURE_DARK,
  PBR_EXPOSURE_LIGHT,
  STUDIO_CAMERA_FOV_DEG,
  smoothstep,
} from '../src/viewport/threeViewport';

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

class MockEl {
  tagName: string;
  children: MockEl[] = [];
  dataset: Record<string, string> = {};
  attrs: Record<string, string> = {};
  style: Record<string, string> = {};
  classList = new MockClassList();
  listeners = new Map<string, Array<{ fn: (e: unknown) => void; signal?: AbortSignal }>>();
  value = '';
  type = '';
  min = '';
  max = '';
  step = '';
  title = '';
  placeholder = '';
  disabled = false;
  rect = { left: 0, top: 0, width: 220, height: 30 };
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

  appendChild(child: MockEl): MockEl {
    this.children.push(child);
    return child;
  }

  append(...nodes: MockEl[]): void {
    for (const n of nodes) this.children.push(n);
  }

  addEventListener(type: string, fn: (e: unknown) => void, opts?: { signal?: AbortSignal }): void {
    const arr = this.listeners.get(type) ?? [];
    arr.push({ fn, signal: opts?.signal });
    this.listeners.set(type, arr);
  }

  dispatch(type: string, event: Record<string, unknown> = {}): void {
    const ev = { stopPropagation: () => {}, ...event };
    for (const entry of this.listeners.get(type) ?? []) {
      if (!entry.signal?.aborted) entry.fn(ev);
    }
  }

  findByTestId(id: string): MockEl | null {
    if (this.dataset.testid === id) return this;
    for (const c of this.children) {
      const f = c.findByTestId(id);
      if (f) return f;
    }
    return null;
  }

  findByJointSlider(name: string): MockEl | null {
    if (this.dataset.jointSlider === name) return this;
    for (const c of this.children) {
      const f = c.findByJointSlider(name);
      if (f) return f;
    }
    return null;
  }

  collectAll(predicate: (el: MockEl) => boolean, out: MockEl[] = []): MockEl[] {
    if (predicate(this)) out.push(this);
    for (const c of this.children) c.collectAll(predicate, out);
    return out;
  }
}

class MockDoc {
  createElement(tag: string): MockEl {
    return new MockEl(tag, this);
  }
}

describe('v0.2 Dynamic N-DoF JointControlPanel (deg/rad, Limit Warnings, In-Place Updates, Throttle & Read-Only Guard)', () => {
  it('generates 9-DoF Franka sliders, toggles deg/rad, flags near/out limits, updates in-place during drag, and throttles WS commands', () => {
    vi.useFakeTimers();
    try {
      const doc = new MockDoc();
      const container = doc.createElement('div');
      const sentTargets: Array<Record<string, number>> = [];
      let homeCount = 0;
      let zeroCount = 0;

      const panel = new JointControlPanel(
        container as unknown as HTMLElement,
        {
          onJointTargetChange: (t) => sentTargets.push(t),
          onResetHome: () => {
            homeCount += 1;
          },
          onResetZero: () => {
            zeroCount += 1;
          },
          onSelectIkTarget: () => {},
          onToggleDragIk: () => {},
        },
        { throttleMs: 30 }
      );

      const franka = buildFrankaPandaSceneGraph();
      panel.setSceneGraph(franka);

      const sliders = container.collectAll((el) => el.tagName === 'INPUT' && el.type === 'range');
      expect(sliders).toHaveLength(9);
      expect(container.findByTestId('controls-dof-label')?.textContent).toContain('9 DoF');

      // Format checks: deg vs rad & linear slide meters
      expect(formatJointControlValue(Math.PI / 2, 'hinge', 'deg')).toBe('+90.0°');
      expect(formatJointControlValue(Math.PI / 2, 'hinge', 'rad')).toBe('+1.57r');
      expect(formatJointControlValue(0.032, 'slide', 'deg')).toBe('+0.032m');

      // Toggle unit button deg -> rad
      expect(panel.getUnit()).toBe('deg');
      container.findByTestId('btn-joint-unit-toggle')?.dispatch('click');
      expect(panel.getUnit()).toBe('rad');
      expect(container.findByTestId('joint-val-panda_joint6')?.textContent).toContain('r');

      // Limit classification (<8% near, outside out)
      expect(classifyJointControlLimit(0, -1, 1, true)).toBe('normal');
      expect(classifyJointControlLimit(0.92, -1, 1, true)).toBe('near');
      expect(classifyJointControlLimit(1.1, -1, 1, true)).toBe('out');

      // In-place update guarantee while dragging panda_joint2
      const j2Input = container.findByJointSlider('panda_joint2')!;
      j2Input.dispatch('pointerdown');
      expect(panel.getDraggingJointName()).toBe('panda_joint2');
      j2Input.value = '1.68'; // near +1.7628 limit -> near-limit amber
      j2Input.dispatch('input');

      // Live WS sync arrives mid-drag: MUST NOT recreate input or clobber dragged slider
      panel.syncLiveJointPositions(new Float32Array([0.1, -0.5, 0, -1.65, 0, 1.57, 0.78, 0.03, 0.03]));
      expect(container.findByJointSlider('panda_joint2')).toBe(j2Input);
      expect(j2Input.value).toBe('1.68');
      expect(container.findByTestId('joint-ctrl-panda_joint2')?.classList.contains('near-limit')).toBe(true);

      // Throttled send flushes after 30ms
      vi.advanceTimersByTime(35);
      expect(sentTargets).toEqual([{ panda_joint2: 1.68 }]);

      // Home & Zero buttons
      container.findByTestId('btn-joint-home')?.dispatch('click');
      container.findByTestId('btn-joint-zero')?.dispatch('click');
      expect(homeCount).toBe(1);
      expect(zeroCount).toBe(1);

      // Read-only Standalone Viewer mode disables all write controls
      panel.setReadOnly(true);
      expect(j2Input.disabled).toBe(true);
      container.findByTestId('btn-joint-home')?.dispatch('click');
      expect(homeCount).toBe(1);

      // 0-DoF CAD assembly renders graceful empty state
      panel.setSceneGraph(buildIso9409FlangeSceneGraph());
      expect(container.findByTestId('ndof-empty-state')).not.toBeNull();
      panel.dispose();
    } finally {
      vi.useRealTimers();
    }
  });
});

describe('v0.2 Real Recursive SceneTreePanel (Search Filter, Focus, Visibility, Alt+Click Isolate & XSS Safety)', () => {
  it('renders nested hierarchy, filters matching ancestor chains, isolates subtrees on Alt+Click, and keeps XSS names in textContent', () => {
    const doc = new MockDoc();
    const container = doc.createElement('div');
    const countBadge = doc.createElement('span');

    const selected: number[] = [];
    const focused: number[] = [];
    const hiddenCalls: Array<{ id: number; visible: boolean }> = [];
    const isolatedCalls: Array<number | null> = [];

    const tree = new SceneTreePanel(
      container as unknown as HTMLElement,
      {
        onSelectBody: (id) => selected.push(id),
        onFocusBody: (id) => focused.push(id),
        onToggleVisibility: (id, v) => hiddenCalls.push({ id, visible: v }),
        onIsolateBody: (id) => isolatedCalls.push(id),
      },
      countBadge as unknown as HTMLElement
    );

    const franka = buildFrankaPandaSceneGraph();
    const xssName = 'evil<script>alert(1)</script>"link';
    const graphWithXss = {
      ...franka,
      bodies: franka.bodies.map((b) => (b.body_id === 13 ? { ...b, name: xssName } : b)),
    };

    tree.setGraph(graphWithXss);
    expect(countBadge.textContent).toContain('9 DoF');

    // XSS payload stored strictly in textContent
    const mugRow = container.findByTestId('tree-body-13');
    expect(mugRow).not.toBeNull();
    expect(mugRow!.dataset.bodyName).toBe(xssName);

    // Search filter for "finger" retains ancestor chain (world -> link0 -> ... -> hand -> left/right_finger)
    const matches = computeSceneTreeFilterMatches(graphWithXss, 'finger');
    expect(matches).not.toBeNull();
    expect(matches!.has(0)).toBe(true);
    expect(matches!.has(10)).toBe(true);
    expect(matches!.has(11)).toBe(true);
    expect(matches!.has(14)).toBe(false);

    tree.setFilterQuery('finger');
    expect(container.findByTestId('tree-body-11')).not.toBeNull();
    expect(container.findByTestId('tree-body-14')).toBeNull();
    tree.setFilterQuery('');

    // Select, Focus, Hide, and Alt+Click Isolate + Restore All
    container.findByTestId('tree-body-10')?.dispatch('click');
    container.findByTestId('tree-focus-10')?.dispatch('click');
    container.findByTestId('tree-eye-10')?.dispatch('click');
    container.findByTestId('tree-eye-10')?.dispatch('click', { altKey: true });

    expect(selected).toContain(10);
    expect(focused).toEqual([10]);
    expect(hiddenCalls).toEqual([{ id: 10, visible: false }]);
    expect(isolatedCalls).toEqual([10]);

    // Restore All button exits isolate mode
    container.findByTestId('scene-tree-restore-isolate')?.dispatch('click');
    expect(isolatedCalls).toEqual([10, null]);

    tree.dispose();
  });
});

describe('v0.2 Anti-Occlusion PiP Capsule/Dock, 68x68 XYZ Compass, Compact Provenance & Exporter', () => {
  it('supports default-collapsed 220x30px PiP capsule, 268x166px expanded, and right-rail docking', () => {
    expect(PIP_CAPSULE_WIDTH_PX).toBe(220);
    expect(PIP_CAPSULE_HEIGHT_PX).toBe(30);
    expect(PIP_EXPANDED_WIDTH_PX).toBe(268);
    expect(PIP_EXPANDED_HEIGHT_PX).toBe(166);

    const doc = new MockDoc();
    const pipWindow = doc.createElement('div');
    const viewportWrap = doc.createElement('div');
    const dockHost = doc.createElement('div');
    const dockBtn = doc.createElement('button');
    const collapseBtn = doc.createElement('button');
    const dockStates: boolean[] = [];

    const ctrl = new RobotCameraPipController(
      {
        pipWindow: pipWindow as unknown as HTMLElement,
        dragHandle: doc.createElement('div') as unknown as HTMLElement,
        viewportWrap: viewportWrap as unknown as HTMLElement,
        canvas: { width: 236, height: 110, getContext: () => null } as unknown as HTMLCanvasElement,
        tagEl: doc.createElement('div') as unknown as HTMLElement,
        collapseBtn: collapseBtn as unknown as HTMLButtonElement,
        colormapBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        policyNameEl: doc.createElement('span') as unknown as HTMLElement,
        policyMetricsEl: doc.createElement('span') as unknown as HTMLElement,
        chunkBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        clockBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        stateBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        provenanceBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        viewTabs: [],
        dockBtn: dockBtn as unknown as HTMLButtonElement,
        dockHost: dockHost as unknown as HTMLElement,
      },
      {
        defaultCollapsed: true,
        onDockChange: (d) => dockStates.push(d),
      }
    );

    expect(ctrl.isCollapsed()).toBe(true);
    expect(pipWindow.classList.contains('collapsed')).toBe(true);

    // Dock to right rail expands PiP and mounts inside dockHost
    dockBtn.dispatch('click');
    expect(ctrl.isDocked()).toBe(true);
    expect(ctrl.isCollapsed()).toBe(false);
    expect(dockHost.children).toContain(pipWindow);
    expect(dockStates).toEqual([true]);

    // Undock returns to viewportWrap
    dockBtn.dispatch('click');
    expect(ctrl.isDocked()).toBe(false);
    expect(viewportWrap.children).toContain(pipWindow);
    expect(dockStates).toEqual([true, false]);

    ctrl.dispose();
  });

  it('formats compact topbar provenance honestly (Native · MJ 4.2 vs Preview) and updates 68x68px XYZ Compass', () => {
    expect(formatCompactProvenanceLabel('native', 'linux-x86_64-mj4.2.0')).toBe('Native · MJ 4.2');
    expect(formatCompactProvenanceLabel('native', 'darwin-arm64-mj4.2.1')).toBe('Native · MJ 4.2');
    expect(formatCompactProvenanceLabel('native', '')).toBe('Preview');
    expect(formatCompactProvenanceLabel('preview', 'linux-x86_64-mj4.2.0')).toBe('Preview');

    // OrientationCompass 68x68px projection + click callback + dispose
    expect(COMPASS_SIZE_PX).toBe(68);
    const ops: string[] = [];
    const mockCtx = {
      clearRect: () => ops.push('clear'),
      beginPath: () => ops.push('begin'),
      arc: () => ops.push('arc'),
      moveTo: () => ops.push('move'),
      lineTo: () => ops.push('line'),
      stroke: () => ops.push('stroke'),
      fill: () => ops.push('fill'),
      fillText: () => ops.push('text'),
      fillStyle: '',
      strokeStyle: '',
      lineWidth: 1,
      globalAlpha: 1,
      font: '',
      textAlign: 'center',
      textBaseline: 'middle',
    };
    const doc = new MockDoc();
    const canvas = doc.createElement('canvas');
    (canvas as unknown as { width: number; height: number; getContext: () => unknown }).width = 68;
    (canvas as unknown as { width: number; height: number; getContext: () => unknown }).height = 68;
    (canvas as unknown as { getContext: () => unknown }).getContext = () => mockCtx;
    canvas.rect = { left: 0, top: 0, width: 68, height: 68 };

    const selectedAxes: string[] = [];
    const compass = new OrientationCompass(canvas as unknown as HTMLCanvasElement, (axis) =>
      selectedAxes.push(axis)
    );
    compass.update(new THREE.Quaternion(), false);
    expect(ops.length).toBeGreaterThan(20);

    // Clicking +X ball at (34 + 22, 34) = (56, 34) triggers '+x'
    canvas.dispatch('click', { clientX: 56, clientY: 34 });
    expect(selectedAxes).toEqual(['+x']);

    compass.dispose();
    canvas.dispatch('click', { clientX: 56, clientY: 34 });
    expect(selectedAxes).toEqual(['+x']);
  });

  it('embeds compact SceneGraph snapshot & PBR palette in Standalone HTML export with XSS protection and verifies v0.2 PBR constants & layout ratios', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_C_TABLETOP_GRASP.initialBranches[0]!;
    const human = SCENE_C_TABLETOP_GRASP.initialBranches[1]!;
    const franka = buildFrankaPandaSceneGraph();

    const html = generateStandaloneHtmlSnapshot({
      scene: SCENE_C_TABLETOP_GRASP,
      theme: 'dark',
      authority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
      activeBranchName: human.name,
      baselineBranchName: main.name,
      activeFrames: engine.getTrajectory(SCENE_C_TABLETOP_GRASP, human),
      baselineFrames: engine.getTrajectory(SCENE_C_TABLETOP_GRASP, main),
      diff: engine.computeBranchDiff(SCENE_C_TABLETOP_GRASP, human, main),
      sceneGraph: { ...franka, scene_name: 'Franka <script>xss</script>' },
    });

    expect(html).toContain('data-provenance="Native · linux-x86_64-mj4.2.0"');
    expect(html).toContain('DATA.sceneGraph');
    expect(html).not.toContain('<script>xss</script>');
    expect(html).toContain('Franka &lt;script&gt;xss&lt;/script&gt;');
    expect(html).toContain('createRadialGradient');

    // Verify SimDesigner v0.2 exact PBR constants & smoothstep
    expect(STUDIO_CAMERA_FOV_DEG).toBe(36);
    expect(PBR_EXPOSURE_DARK).toBe(1.08);
    expect(PBR_EXPOSURE_LIGHT).toBe(1.02);
    expect(PBR_ENV_INTENSITY_DARK).toBe(0.78);
    expect(PBR_ENV_INTENSITY_LIGHT).toBe(0.95);
    expect(smoothstep(3.0, 0.75, 0.0)).toBe(1);
    expect(smoothstep(3.0, 0.75, 3.0)).toBe(0);

    // Responsive net 3D viewport >= 60% at 1920x1080, 1600x960, 1440x900, 1280x800
    for (const [w, h] of [
      [1920, 1080],
      [1600, 960],
      [1440, 900],
      [1280, 800],
    ] as const) {
      for (const mode of ['A', 'B', 'C'] as const) {
        expect(computeResponsiveWorkspaceLayout(w, h, mode).viewportAreaRatio).toBeGreaterThanOrEqual(0.6);
      }
    }
  });

  it('P1-2 & P2-3 & P2-5: enforces collapsed PiP non-overlap CSS/metrics, export-mode PiP hiding, preserved SceneGraph title, crisp SVG icons, and viewer startup read-only sync', async () => {
    const fsModName = 'node:fs';
    const fsMod = (await import(/* @vite-ignore */ fsModName)) as {
      readFileSync: (path: URL, encoding: string) => string;
    };
    const studioCss = fsMod.readFileSync(
      new URL('../src/styles/studio.css', import.meta.url),
      'utf-8'
    );
    const controllerSrc = fsMod.readFileSync(
      new URL('../src/ui/controller.ts', import.meta.url),
      'utf-8'
    );
    const sceneTreeSrc = fsMod.readFileSync(
      new URL('../src/ui/sceneTreePanel.ts', import.meta.url),
      'utf-8'
    );
    const jointCtrlSrc = fsMod.readFileSync(
      new URL('../src/ui/jointControlPanel.ts', import.meta.url),
      'utf-8'
    );

    // P1-2: Collapsed PiP CSS rules hide #btnPipDock, use auto/min/max width, and ellipsize .pip-status
    expect(studioCss).toMatch(/\.pip-window\.collapsed\s*\{[^}]*width:\s*auto;[^}]*min-width:\s*220px;[^}]*max-width:\s*290px;/);
    expect(studioCss).toMatch(/\.pip-window\.collapsed\s+#btnPipDock\s*\{[^}]*display:\s*none;/);
    expect(studioCss).toMatch(/\.pip-status\s*\{[^}]*min-width:\s*0;[^}]*overflow:\s*hidden;[^}]*text-overflow:\s*ellipsis;[^}]*white-space:\s*nowrap;/);

    // P1-2: Collapsed PiP renders compact Hz-only metric (no verbose p99 text overlap) and expands cleanly
    const doc = new MockDoc();
    const policyMetricsEl = doc.createElement('span');
    const pipCtrl = new RobotCameraPipController(
      {
        pipWindow: doc.createElement('div') as unknown as HTMLElement,
        viewportWrap: doc.createElement('div') as unknown as HTMLElement,
        dragHandle: doc.createElement('div') as unknown as HTMLElement,
        canvas: { width: 236, height: 110, getContext: () => null } as unknown as HTMLCanvasElement,
        tagEl: doc.createElement('div') as unknown as HTMLElement,
        collapseBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        colormapBtn: doc.createElement('button') as unknown as HTMLButtonElement,
        policyNameEl: doc.createElement('span') as unknown as HTMLElement,
        policyMetricsEl: policyMetricsEl as unknown as HTMLElement,
        chunkBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        clockBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        stateBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        provenanceBadgeEl: doc.createElement('span') as unknown as HTMLElement,
        viewTabs: [],
      },
      { defaultCollapsed: true }
    );
    const engine = new OfflineReplayEngine();
    const sampleFrame = engine.getTrajectory(
      SCENE_C_TABLETOP_GRASP,
      SCENE_C_TABLETOP_GRASP.initialBranches[0]!
    )[0]!;
    pipCtrl.render({
      frame: sampleFrame,
      controlState: 'POLICY_AUTONOMOUS',
      authority: 'preview',
      platformTag: null,
      isLiveConnected: false,
      policyStatus: {
        type: 'policy_status',
        policy_name: 'pi0-fast',
        connected: true,
        control_hz: 20,
        p99_latency_ms: 14.2,
        clock_mode: 'lockstep',
        action_chunk_len: 16,
        action_chunk_idx: 3,
        reset_action_chunk_count: 0,
      },
    });
    expect(policyMetricsEl.textContent).toBe('20 Hz');
    pipCtrl.setCollapsed(false);
    expect(policyMetricsEl.textContent).toBe('20 Hz · 14.2 ms');
    pipCtrl.dispose();

    // P2-3b: resolveExportTitleText preserves active v0.2 SceneGraph preset title
    const franka = buildFrankaPandaSceneGraph();
    expect(resolveExportTitleText(franka, SCENE_C_TABLETOP_GRASP)).toBe(franka.scene_name);
    expect(resolveExportTitleText(null, SCENE_C_TABLETOP_GRASP)).toBe(
      SCENE_C_TABLETOP_GRASP.exportTitle
    );

    // P2-3c: Export/Standalone Viewer mode hides #pipWindow cleanly
    expect(studioCss).toMatch(/\[data-view="export"\]\s+#pipWindow\s*\{[^}]*display:\s*none\s*!important;/);

    // P2-3d: Zero raw tofu-prone Unicode symbols (⌖, 📌, 🔗, ◧, ◨, ⊞, 👁) remain in UI controls
    for (const badGlyph of ['⌖', '📌', '🔗', '◧', '◨', '⊞', '👁']) {
      expect(controllerSrc).not.toContain(badGlyph);
      expect(sceneTreeSrc).not.toContain(badGlyph);
      expect(jointCtrlSrc).not.toContain(badGlyph);
    }
    const fitSvgMarkup = svgIconMarkup('fit', 14);
    expect(fitSvgMarkup).toContain('<svg');
    expect(fitSvgMarkup).toContain('stroke="currentColor"');
    const pinIconEl = createSvgIcon(doc as unknown as Document, 'pin', 12);
    expect(pinIconEl).toBeTruthy();

    // P2-5: Direct `?mode=viewer` startup immediately calls syncReadOnlyWriteControls() disabling #btnImportLocalModel
    expect(controllerSrc).toContain('this.syncReadOnlyWriteControls();');
    expect(controllerSrc).toContain("this.q<HTMLButtonElement>('#btnImportLocalModel').disabled = isReadOnly;");
  });
});
