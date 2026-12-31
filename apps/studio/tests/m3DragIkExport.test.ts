import { describe, expect, it } from 'vitest';
import { DatasetExportFormat, ExportResultMsg, HumanDiffReadyMsg } from '../src/protocol/types';
import { ActuaWsClient, WebSocketLike } from '../src/protocol/wsClient';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_C_TABLETOP_GRASP } from '../src/sim/scenes';
import { buildInterventionDiffExportCard, formatMetricDeltaValue } from '../src/ui/diffExportPanel';
import { buildOfflineDatasetPreviewExport } from '../src/viewer/exporter';
import {
  DragIkController,
  GamepadLike,
  applyGamepadDeadzone,
  readConnectedGamepads,
} from '../src/viewport/dragIk';
import { interpolateForceArrowColor } from '../src/viewport/threeViewport';

class MockDomNode {
  tagName: string;
  children: MockDomNode[] = [];
  dataset: Record<string, string> = {};
  style: Record<string, string> = {};
  listeners = new Map<string, Array<() => void>>();
  className = '';
  type = '';
  disabled = false;
  checked = false;
  tabIndex = 0;
  textContent = '';

  constructor(tag: string) {
    this.tagName = tag.toUpperCase();
  }

  appendChild(child: MockDomNode): MockDomNode {
    this.children.push(child);
    return child;
  }

  append(...nodes: MockDomNode[]): void {
    for (const n of nodes) this.children.push(n);
  }

  addEventListener(type: string, fn: () => void): void {
    const arr = this.listeners.get(type) ?? [];
    arr.push(fn);
    this.listeners.set(type, arr);
  }

  dispatch(type: string): void {
    for (const fn of this.listeners.get(type) ?? []) fn();
  }

  findByTestId(id: string): MockDomNode | null {
    if (this.dataset.testid === id) return this;
    for (const c of this.children) {
      const f = c.findByTestId(id);
      if (f) return f;
    }
    return null;
  }
}

class MockDomDoc {
  createElement(tag: string): MockDomNode {
    return new MockDomNode(tag);
  }
}

class SimpleMockSocket implements WebSocketLike {
  readyState = 1;
  onopen: ((ev: unknown) => void) | null = null;
  onclose: ((ev: unknown) => void) | null = null;
  onerror: ((ev: unknown) => void) | null = null;
  onmessage: ((ev: { data: unknown }) => void) | null = null;
  sent: string[] = [];

  open(): void {
    this.readyState = 1;
    this.onopen?.({});
  }

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
    this.readyState = 3;
  }
}

describe('M3: 6-DoF Drag-IK Controller (Mouse Gizmo, WASDQE/Space, Gamepad & Read-Only Guard)', () => {
  it('generates normalized drag_ik_target commands from mouse gizmo, WASDQE, Shift+WASDQE rotation, and debounced Space gripper toggle', () => {
    let fakeNow = 1000;
    const ik = new DragIkController({ now: () => fakeNow });

    // Inactive before takeover activation
    expect(ik.applyKeyboardInput({ key: 'w' })).toBeNull();

    expect(ik.activate([0.2, 0.3, 0.0], 0.8)).toBe(true);

    // 1. Mouse Gizmo translation + rotation -> normalized unit quaternion
    const gizmoCmd = ik.applyGizmoDelta([0.05, -0.02, 0.03], [0.1, 0.25, -0.05]);
    expect(gizmoCmd).not.toBeNull();
    expect(gizmoCmd!.type).toBe('drag_ik_target');
    expect(gizmoCmd!.source).toBe('mouse_gizmo');
    expect(gizmoCmd!.target_pos[0]).toBeCloseTo(0.25, 5);
    expect(gizmoCmd!.target_pos[1]).toBeCloseTo(0.28, 5);
    expect(gizmoCmd!.target_pos[2]).toBeCloseTo(0.03, 5);
    expect(Math.hypot(...gizmoCmd!.target_quat)).toBeCloseTo(1.0, 6);

    // 2. Keyboard WASDQE translation
    const kbW = ik.applyKeyboardInput({ key: 'w' });
    expect(kbW?.source).toBe('keyboard');
    expect(kbW!.target_pos[2]).toBeLessThan(gizmoCmd!.target_pos[2]);

    const kbE = ik.applyKeyboardInput({ key: 'e' });
    expect(kbE!.target_pos[1]).toBeGreaterThan(kbW!.target_pos[1]);

    // 3. Keyboard Shift+A rotation updates unit quaternion
    const kbRot = ik.applyKeyboardInput({ key: 'A', shiftKey: true });
    expect(kbRot?.source).toBe('keyboard');
    expect(Math.hypot(...kbRot!.target_quat)).toBeCloseTo(1.0, 6);
    expect(kbRot!.target_quat).not.toEqual(kbE!.target_quat);

    // 4. Space gripper toggle with repeat & cooldown anti-bounce guard
    const gripClose = ik.applyKeyboardInput({ key: ' ', code: 'Space', repeat: false });
    expect(gripClose?.gripper_open).toBe(0);
    // Repeat event ignored
    expect(ik.applyKeyboardInput({ key: ' ', code: 'Space', repeat: true })).toBeNull();
    // Within cooldown (< 120ms) ignored
    fakeNow += 50;
    expect(ik.applyKeyboardInput({ key: ' ', code: 'Space', repeat: false })).toBeNull();
    // After cooldown (>= 120ms) toggles back to 1
    fakeNow += 100;
    const gripOpen = ik.applyKeyboardInput({ key: ' ', code: 'Space', repeat: false });
    expect(gripOpen?.gripper_open).toBe(1);

    const stats = ik.getSessionStats();
    expect(stats.gripperToggles).toBe(2);
    expect(stats.commandCount).toBe(6);
    expect(stats.maxDisplacementM).toBeGreaterThan(0.04);
  });

  it('filters Gamepad deadzone cleanly, maps sticks/triggers to drag_ik_target, and works safely without navigator.getGamepads', () => {
    expect(applyGamepadDeadzone(0.08, 0.14)).toBe(0);
    expect(applyGamepadDeadzone(-0.14, 0.14)).toBe(0);
    expect(applyGamepadDeadzone(1.0, 0.14)).toBeCloseTo(1.0, 5);
    expect(applyGamepadDeadzone(-0.57, 0.14)).toBeCloseTo(-0.5, 4);

    // Safe in Node environment without browser navigator.getGamepads
    expect(readConnectedGamepads()).toEqual([]);

    const ik = new DragIkController({ gamepadDeadzone: 0.15 });
    ik.activate([0.1, 0.3, 0.0], 0.7);

    // Inside deadzone -> returns null (no spam)
    const idlePad: GamepadLike = {
      connected: true,
      axes: [0.05, -0.1, 0.02, 0.12],
      buttons: [{ pressed: false }],
    };
    expect(ik.pollGamepad(1 / 60, () => [idlePad])).toBeNull();

    // Outside deadzone + gripper button press -> valid normalized gamepad drag_ik_target
    const activePad: GamepadLike = {
      connected: true,
      axes: [0.8, -0.6, 0.5, -0.5],
      buttons: [{ pressed: true }],
    };
    const cmd = ik.pollGamepad(0.05, () => [activePad]);
    expect(cmd).not.toBeNull();
    expect(cmd!.source).toBe('gamepad');
    expect(cmd!.target_pos[0]).toBeGreaterThan(0.1);
    expect(cmd!.target_pos[1]).toBeGreaterThan(0.3);
    expect(cmd!.target_pos[2]).toBeLessThan(0.0);
    expect(cmd!.gripper_open).toBe(0);
    expect(Math.hypot(...cmd!.target_quat)).toBeCloseTo(1.0, 6);
  });

  it('strictly blocks all Drag-IK mouse/keyboard/gamepad actions when readOnly (Standalone Viewer export mode)', () => {
    const ik = new DragIkController();
    ik.setReadOnly(true);
    expect(ik.activate([0.2, 0.3, 0.0], 0.6)).toBe(false);
    expect(ik.isActive()).toBe(false);
    expect(ik.applyGizmoDelta([0.05, 0, 0])).toBeNull();
    expect(ik.applyKeyboardInput({ key: 'w' })).toBeNull();
    expect(ik.applyKeyboardInput({ key: ' ', code: 'Space' })).toBeNull();
    expect(
      ik.pollGamepad(0.05, () => [{ connected: true, axes: [1, 1, 1, 1], buttons: [{ pressed: true }] }])
    ).toBeNull();

    // Activating in workspace then switching to readOnly immediately deactivates
    ik.setReadOnly(false);
    expect(ik.activate([0.2, 0.3, 0.0], 0.6)).toBe(true);
    ik.setReadOnly(true);
    expect(ik.isActive()).toBe(false);
    expect(ik.applyKeyboardInput({ key: 'd' })).toBeNull();
  });
});

describe('M3: Force Arrow Amber -> Crimson Color Gradient', () => {
  it('interpolates smoothly from --sem-force (Amber) to --sem-alert (Crimson)', () => {
    expect(interpolateForceArrowColor(0, '#F59E0B', '#EF4444').toLowerCase()).toBe('#f59e0b');
    expect(interpolateForceArrowColor(1, '#F59E0B', '#EF4444').toLowerCase()).toBe('#ef4444');
    const mid = interpolateForceArrowColor(0.5, '#F59E0B', '#EF4444');
    expect(mid).toMatch(/^#[0-9a-f]{6}$/i);
    expect(mid.toLowerCase()).not.toBe('#f59e0b');
    expect(mid.toLowerCase()).not.toBe('#ef4444');
    expect(interpolateForceArrowColor(Number.NaN, '#F59E0B', '#EF4444').toLowerCase()).toBe('#f59e0b');
  });
});

describe('M3: Intervention Diff & Dataset Export UI (Live WS, XSS Safety, Read-Only Guard & Handoff Focus)', () => {
  const engine = new OfflineReplayEngine();
  const mainBranch = SCENE_C_TABLETOP_GRASP.initialBranches[0]!;
  const pushBranch = SCENE_C_TABLETOP_GRASP.initialBranches[1]!;
  const localDiff = engine.computeBranchDiff(
    SCENE_C_TABLETOP_GRASP,
    pushBranch,
    mainBranch,
    SCENE_C_TABLETOP_GRASP.initialBranches
  );

  it('dispatches export_dataset on Export LeRobot/RLDS/Bundle click and safely renders XSS-hardened human_diff_ready & export_result', () => {
    let socket: SimpleMockSocket | null = null;
    const ws = new ActuaWsClient({
      wsFactory: () => {
        socket = new SimpleMockSocket();
        return socket;
      },
    });
    ws.connect();
    socket!.open();

    const doc = new MockDomDoc();
    const xssDiff: HumanDiffReadyMsg = {
      type: 'human_diff_ready',
      diff_id: 'diff_xss_01',
      intervention_kind: 'human_takeover<script>alert(1)</script>',
      entity: 'robot_arm" onmouseover="evil()',
      step_range: [270, 366],
      delta_summary: '<img src=x onerror=alert(2)> ΔEE +54mm',
      metric_deltas: { ee_disp_mm: 54.3 },
      token_estimate: 175,
      cause_summary: '<b>Causal</b> slip resolved by human teleop.',
    };

    const xssExportRes: ExportResultMsg = {
      type: 'export_result',
      format: 'lerobot',
      ok: true,
      output_path: '/tmp/<script>evil</script>/ep001.parquet',
      episode_steps: 600,
      human_intervention_steps: 96,
      sha256: 'a1b2c3d4e5f60718'.repeat(4),
    };

    const exportedCalls: Array<{ format: DatasetExportFormat; includeCameras: boolean }> = [];
    let sendDiffCount = 0;

    const card = buildInterventionDiffExportCard(
      doc as unknown as Document,
      {
        viewMode: 'workspace',
        branchId: pushBranch.id,
        branchName: pushBranch.name,
        origin: 'human',
        localDiff,
        liveHumanDiff: xssDiff,
        exportResult: xssExportRes,
        exportPendingFormat: null,
        includeCameras: true,
        isLiveConnected: true,
        authority: 'native',
        platformTag: 'linux-x86_64-mj4.2.0',
        diffSentConfirmed: false,
        highlightFocus: true,
      },
      {
        onSendDiff: () => {
          sendDiffCount += 1;
        },
        onCopyJson: () => {},
        onToggleIncludeCameras: () => {},
        onExportDataset: (format, includeCameras) => {
          exportedCalls.push({ format, includeCameras });
          ws.sendExportDataset({ format, branch_id: pushBranch.id, include_cameras: includeCameras });
        },
      }
    ) as unknown as MockDomNode;

    // Verify all untrusted WS strings are stored in textContent (never HTML-parsed)
    expect(card.className).toContain('diff-focus-pulse');
    expect(card.findByTestId('diff-kind')?.textContent).toBe(xssDiff.intervention_kind);
    expect(card.findByTestId('diff-entity')?.textContent).toBe(xssDiff.entity);
    expect(card.findByTestId('diff-step-range')?.textContent).toBe('steps 270–366');
    expect(card.findByTestId('diff-summary-text')?.textContent).toBe(xssDiff.delta_summary);
    expect(card.findByTestId('diff-cause-text')?.textContent).toBe(xssDiff.cause_summary);
    expect(card.findByTestId('export-result-path')?.textContent).toBe(xssExportRes.output_path);
    expect(card.findByTestId('export-result-steps')?.textContent).toBe('600 steps (96 human)');
    expect(card.findByTestId('export-result-sha')?.textContent).toBe(`sha256: ${xssExportRes.sha256}`);

    // Clicking Send Diff & all 3 Export buttons fires callbacks & sends WS export_dataset
    card.findByTestId('btn-send-diff')?.dispatch('click');
    expect(sendDiffCount).toBe(1);

    card.findByTestId('btn-export-lerobot')?.dispatch('click');
    card.findByTestId('btn-export-rlds')?.dispatch('click');
    card.findByTestId('btn-export-bundle')?.dispatch('click');

    expect(exportedCalls).toEqual([
      { format: 'lerobot', includeCameras: true },
      { format: 'rlds', includeCameras: true },
      { format: 'actuabundle', includeCameras: true },
    ]);

    const sentExports = socket!.sent.map((s) => JSON.parse(s)).filter((m) => m.type === 'export_dataset');
    expect(sentExports).toHaveLength(3);
    expect(sentExports.map((m) => m.format)).toEqual(['lerobot', 'rlds', 'actuabundle']);

    expect(formatMetricDeltaValue(3.5)).toBe('+3.50');
    expect(formatMetricDeltaValue(-1.2)).toBe('-1.20');
    expect(formatMetricDeltaValue(Number.NaN)).toBe('0.00');
  });

  it('strictly disables and blocks Send Diff and Export LeRobot/RLDS/Bundle in Standalone Viewer (export) mode', () => {
    const doc = new MockDomDoc();
    let writeCount = 0;

    const card = buildInterventionDiffExportCard(
      doc as unknown as Document,
      {
        viewMode: 'export',
        branchId: pushBranch.id,
        branchName: pushBranch.name,
        origin: 'human',
        localDiff,
        liveHumanDiff: null,
        exportResult: null,
        exportPendingFormat: null,
        includeCameras: true,
        isLiveConnected: false,
        authority: 'preview',
        platformTag: null,
        diffSentConfirmed: false,
      },
      {
        onSendDiff: () => {
          writeCount += 1;
        },
        onCopyJson: () => {},
        onToggleIncludeCameras: () => {
          writeCount += 1;
        },
        onExportDataset: () => {
          writeCount += 1;
        },
      }
    ) as unknown as MockDomNode;

    for (const id of [
      'btn-send-diff',
      'chk-include-cameras',
      'btn-export-lerobot',
      'btn-export-rlds',
      'btn-export-bundle',
    ]) {
      const btn = card.findByTestId(id);
      expect(btn).not.toBeNull();
      expect(btn!.disabled).toBe(true);
      btn!.dispatch('click');
      btn!.dispatch('change');
    }
    expect(writeCount).toBe(0);
  });

  it('produces honest Preview offline dataset exports and triggers auto-focus transition after 200ms HANDOFF_BLENDING', () => {
    const frames = engine.getTrajectory(
      SCENE_C_TABLETOP_GRASP,
      pushBranch,
      SCENE_C_TABLETOP_GRASP.initialBranches
    );
    const preview = buildOfflineDatasetPreviewExport({
      format: 'actuabundle',
      scene: SCENE_C_TABLETOP_GRASP,
      branch: pushBranch,
      frames,
      diff: localDiff,
      includeCameras: true,
    });
    expect(preview.filename).toContain('.actuabundle.json');
    expect(preview.result.output_path).toMatch(/^preview:\/\//);
    expect(preview.result.episode_steps).toBe(frames.length);
    expect(preview.result.human_intervention_steps).toBeGreaterThan(0);
    const parsed = JSON.parse(preview.jsonText);
    expect(parsed.provenance).toBe('preview');
    expect(parsed.authority).toBe('preview');

    // Verify 200ms takeover handoff completion lifecycle that activates Intervention Diff focus
    let fakeNow = 5000;
    let handoffFinished = false;
    const ws = new ActuaWsClient({ now: () => fakeNow });
    ws.setListeners({
      onStatusChange: (snap) => {
        if (!snap.handoff.active && snap.controlState === 'POLICY_AUTONOMOUS') {
          handoffFinished = true;
        }
      },
    });
    ws.setLocalControlState('HUMAN_TAKEOVER');
    ws.beginHandoff({
      fromBodies: frames[0]!.bodies,
      fromAuthority: 'preview',
      toAuthority: 'preview',
      durationMs: 200,
      resetActionChunk: true,
      simulated: true,
    });
    expect(ws.getSnapshot().controlState).toBe('HANDOFF_BLENDING');
    expect(handoffFinished).toBe(false);

    fakeNow += 200;
    ws.blendBodies(frames[10]!.bodies);
    expect(ws.getSnapshot().controlState).toBe('POLICY_AUTONOMOUS');
    expect(handoffFinished).toBe(true);
  });
});
