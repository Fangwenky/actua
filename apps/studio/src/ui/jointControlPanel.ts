import {
  JointTelemetrySample,
  SceneGraphPayload,
  SceneJointNode,
} from '../protocol/types';
import { setButtonIconAndLabel } from './icons';

export type JointAngleUnit = 'deg' | 'rad';

export interface JointControlCallbacks {
  onJointTargetChange: (targets: Record<string, number>) => void;
  onResetHome: () => void;
  onResetZero: () => void;
  onSelectIkTarget: (targetName: string) => void;
  onToggleDragIk: () => void;
}

export interface JointControlPanelOptions {
  throttleMs?: number;
}

interface BoundJointSlider {
  spec: SceneJointNode;
  rowEl: HTMLElement;
  inputEl: HTMLInputElement;
  valEl: HTMLElement;
  loadEl: HTMLElement;
  min: number;
  max: number;
}

const RAD_TO_DEG = 180 / Math.PI;
const NEAR_LIMIT_THRESHOLD = 0.08;

export function formatJointControlValue(
  value: number,
  jointType: SceneJointNode['joint_type'],
  unit: JointAngleUnit
): string {
  const safe = Number.isFinite(value) ? value : 0;
  if (jointType === 'slide') {
    return `${safe >= 0 ? '+' : ''}${safe.toFixed(3)}m`;
  }
  if (unit === 'deg') {
    const deg = safe * RAD_TO_DEG;
    return `${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°`;
  }
  return `${safe >= 0 ? '+' : ''}${safe.toFixed(2)}r`;
}

export function classifyJointControlLimit(
  val: number,
  min: number,
  max: number,
  limited: boolean
): 'normal' | 'near' | 'out' {
  if (!limited || !Number.isFinite(val) || !Number.isFinite(min) || !Number.isFinite(max) || max <= min) {
    return 'normal';
  }
  if (val < min - 1e-4 || val > max + 1e-4) return 'out';
  const norm = (val - min) / (max - min);
  const margin = Math.min(norm, 1 - norm);
  return margin < NEAR_LIMIT_THRESHOLD ? 'near' : 'normal';
}

/**
 * Dynamic N-DoF Joint Control & End-Effector Panel (Actua Studio v0.2 Right Rail `Controls` Tab).
 *
 * - Builds interactive sliders dynamically from `sceneGraph.joints[]` (0-DoF empty state, 6-DoF, 7+2 DoF, 30+ DoF).
 * - Updates slider values in-place without destroying DOM nodes during active drags.
 * - Supports `deg` / `rad` unit toggle, real limit warning highlights (<8% amber, out crimson),
 *   throttled WS `set_joint_targets` emission, `Home Pose`, `Zero`, `IK Target`, and `Drag-IK (T)`.
 * - Strictly disables & blocks all write interactions when `readOnly` (Standalone Viewer mode).
 */
export class JointControlPanel {
  private container: HTMLElement;
  private callbacks: JointControlCallbacks;
  private throttleMs: number;

  private graph: SceneGraphPayload | null = null;
  private unit: JointAngleUnit = 'deg';
  private readOnly = false;
  private dragIkActive = false;
  private selectedIkTarget = '';
  private currentValues: Record<string, number> = {};
  private draggingJointName: string | null = null;

  private boundSliders = new Map<string, BoundJointSlider>();
  private unitBtnEl: HTMLButtonElement | null = null;
  private dofCountEl: HTMLElement | null = null;
  private homeBtnEl: HTMLButtonElement | null = null;
  private zeroBtnEl: HTMLButtonElement | null = null;
  private dragIkBtnEl: HTMLButtonElement | null = null;
  private ikSelectEl: HTMLSelectElement | null = null;
  private sliderListEl: HTMLElement | null = null;

  private pendingTargets: Record<string, number> = {};
  private throttleTimer: ReturnType<typeof setTimeout> | null = null;

  constructor(
    container: HTMLElement,
    callbacks: JointControlCallbacks,
    options: JointControlPanelOptions = {}
  ) {
    this.container = container;
    this.callbacks = callbacks;
    this.throttleMs = options.throttleMs ?? 33;
    this.buildShell();
  }

  private buildShell(): void {
    const doc = this.container.ownerDocument;
    this.container.textContent = '';

    // Section 1: Robot & End-Effector Actions
    const eeCard = doc.createElement('div');
    eeCard.className = 'controls-ee-card';

    const eeHead = doc.createElement('div');
    eeHead.className = 'micro-label';
    eeHead.textContent = 'ROBOT & END-EFFECTOR CONTROLS';

    const btnRow = doc.createElement('div');
    btnRow.className = 'controls-action-row';

    const homeBtn = doc.createElement('button');
    homeBtn.type = 'button';
    homeBtn.className = 'btn-subtle controls-action-btn';
    homeBtn.dataset.testid = 'btn-joint-home';
    setButtonIconAndLabel(homeBtn, 'reset', 'Home Pose', 12);
    homeBtn.addEventListener('click', () => {
      if (this.readOnly) return;
      this.applyHomeLocal();
      this.callbacks.onResetHome();
    });

    const zeroBtn = doc.createElement('button');
    zeroBtn.type = 'button';
    zeroBtn.className = 'btn-subtle controls-action-btn';
    zeroBtn.dataset.testid = 'btn-joint-zero';
    zeroBtn.textContent = 'Zero';
    zeroBtn.addEventListener('click', () => {
      if (this.readOnly) return;
      this.applyZeroLocal();
      this.callbacks.onResetZero();
    });

    const ikBtn = doc.createElement('button');
    ikBtn.type = 'button';
    ikBtn.className = 'btn-accent controls-action-btn';
    ikBtn.dataset.testid = 'btn-controls-drag-ik';
    setButtonIconAndLabel(ikBtn, 'spark', 'Drag-IK (T)', 12);
    ikBtn.addEventListener('click', () => {
      if (this.readOnly) return;
      this.callbacks.onToggleDragIk();
    });

    btnRow.append(homeBtn, zeroBtn, ikBtn);

    const ikTargetRow = doc.createElement('div');
    ikTargetRow.className = 'controls-ik-row';
    const ikLabel = doc.createElement('span');
    ikLabel.className = 'controls-ik-label';
    ikLabel.textContent = 'IK Target';

    const ikSelect = doc.createElement('select');
    ikSelect.className = 'controls-ik-select mono';
    ikSelect.setAttribute('aria-label', 'End-Effector IK Target');
    ikSelect.dataset.testid = 'select-ik-target';
    ikSelect.addEventListener('change', () => {
      this.selectedIkTarget = ikSelect.value;
      this.callbacks.onSelectIkTarget(this.selectedIkTarget);
    });

    ikTargetRow.append(ikLabel, ikSelect);
    eeCard.append(eeHead, btnRow, ikTargetRow);

    // Section 2: Dynamic N-DoF Joint Sliders Header
    const jointsHeader = doc.createElement('div');
    jointsHeader.className = 'controls-joints-header';

    const dofCount = doc.createElement('span');
    dofCount.className = 'micro-label';
    dofCount.dataset.testid = 'controls-dof-label';
    dofCount.textContent = 'JOINTS (0 DoF)';

    const unitBtn = doc.createElement('button');
    unitBtn.type = 'button';
    unitBtn.className = 'unit-toggle-btn mono';
    unitBtn.dataset.testid = 'btn-joint-unit-toggle';
    unitBtn.textContent = 'deg | rad';
    unitBtn.title = 'Toggle angle display unit (deg / rad)';
    unitBtn.addEventListener('click', () => {
      this.setUnit(this.unit === 'deg' ? 'rad' : 'deg');
    });

    jointsHeader.append(dofCount, unitBtn);

    const sliderList = doc.createElement('div');
    sliderList.className = 'ndof-slider-list';
    sliderList.dataset.testid = 'ndof-slider-list';

    this.container.append(eeCard, jointsHeader, sliderList);

    this.homeBtnEl = homeBtn;
    this.zeroBtnEl = zeroBtn;
    this.dragIkBtnEl = ikBtn;
    this.ikSelectEl = ikSelect;
    this.dofCountEl = dofCount;
    this.unitBtnEl = unitBtn;
    this.sliderListEl = sliderList;
    this.syncUnitButtonUi();
  }

  getUnit(): JointAngleUnit {
    return this.unit;
  }

  setUnit(unit: JointAngleUnit): void {
    this.unit = unit;
    this.syncUnitButtonUi();
    for (const bound of this.boundSliders.values()) {
      const val = this.currentValues[bound.spec.name] ?? bound.spec.home_qpos;
      bound.valEl.textContent = formatJointControlValue(val, bound.spec.joint_type, this.unit);
    }
  }

  private syncUnitButtonUi(): void {
    if (!this.unitBtnEl) return;
    this.unitBtnEl.textContent = this.unit === 'deg' ? '[deg] | rad' : 'deg | [rad]';
    this.unitBtnEl.dataset.unit = this.unit;
  }

  setReadOnly(readOnly: boolean): void {
    this.readOnly = readOnly;
    if (this.homeBtnEl) this.homeBtnEl.disabled = readOnly;
    if (this.zeroBtnEl) this.zeroBtnEl.disabled = readOnly;
    if (this.dragIkBtnEl) this.dragIkBtnEl.disabled = readOnly;
    if (this.ikSelectEl) this.ikSelectEl.disabled = readOnly;
    for (const bound of this.boundSliders.values()) {
      bound.inputEl.disabled = readOnly;
    }
  }

  isDragIkActive(): boolean {
    return this.dragIkActive;
  }

  setDragIkActive(active: boolean): void {
    this.dragIkActive = active;
    if (this.dragIkBtnEl) {
      this.dragIkBtnEl.classList.toggle('active', active);
      setButtonIconAndLabel(
        this.dragIkBtnEl,
        'spark',
        active ? 'Drag-IK ON' : 'Drag-IK (T)',
        12
      );
    }
  }

  getSelectedIkTarget(): string {
    return this.selectedIkTarget;
  }

  getCurrentValues(): Record<string, number> {
    return { ...this.currentValues };
  }

  getDraggingJointName(): string | null {
    return this.draggingJointName;
  }

  /**
   * Rebuilds N-DoF controls when a new `SceneGraphPayload` is loaded.
   */
  setSceneGraph(graph: SceneGraphPayload | null): void {
    this.clearThrottleTimer();
    this.graph = graph;
    this.draggingJointName = null;
    this.currentValues = {};
    this.boundSliders.clear();

    const doc = this.container.ownerDocument;

    // Populate IK Target dropdown from sites[] and leaf robot bodies
    if (this.ikSelectEl) {
      this.ikSelectEl.textContent = '';
      const targets: Array<{ value: string; label: string }> = [];
      if (graph) {
        for (const s of graph.sites) {
          targets.push({
            value: s.name,
            label: s.is_ee ? `${s.name} (EE)` : s.name,
          });
        }
        const robotBodies = graph.bodies.filter((b) => b.is_robot_link);
        if (robotBodies.length > 0) {
          const leaf = robotBodies[robotBodies.length - 1]!;
          if (!targets.some((t) => t.value === leaf.name)) {
            targets.push({ value: leaf.name, label: `${leaf.name} (link)` });
          }
        }
      }
      if (targets.length === 0) {
        const opt = doc.createElement('option');
        opt.value = '';
        opt.textContent = 'No EE Site / Link';
        this.ikSelectEl.appendChild(opt);
        this.selectedIkTarget = '';
      } else {
        for (const t of targets) {
          const opt = doc.createElement('option');
          opt.value = t.value;
          opt.textContent = t.label;
          this.ikSelectEl.appendChild(opt);
        }
        this.selectedIkTarget = targets[0]!.value;
        this.ikSelectEl.value = this.selectedIkTarget;
      }
    }

    const joints = graph?.joints ?? [];
    if (this.dofCountEl) {
      this.dofCountEl.textContent = `JOINTS (${joints.length} DoF${joints.length > 0 ? ' · LIVE' : ''})`;
    }

    if (!this.sliderListEl) return;
    this.sliderListEl.textContent = '';

    if (joints.length === 0) {
      const empty = doc.createElement('div');
      empty.className = 'ndof-empty-state';
      empty.dataset.testid = 'ndof-empty-state';
      empty.textContent =
        '0-DoF rigid-body / CAD assembly loaded. Use Live Physics Params below or Drag/Impulse tools in the 3D viewport.';
      this.sliderListEl.appendChild(empty);
      this.setReadOnly(this.readOnly);
      return;
    }

    for (const joint of joints) {
      const min = joint.limited && joint.range[1] > joint.range[0] ? joint.range[0] : -Math.PI;
      const max = joint.limited && joint.range[1] > joint.range[0] ? joint.range[1] : Math.PI;
      const initial = Math.max(min, Math.min(max, joint.home_qpos));
      this.currentValues[joint.name] = initial;

      const row = doc.createElement('div');
      row.className = 'ndof-joint-row';
      row.dataset.jointName = joint.name;
      row.dataset.testid = `joint-ctrl-${joint.name}`;

      const head = doc.createElement('div');
      head.className = 'ndof-joint-head';

      const nameEl = doc.createElement('span');
      nameEl.className = 'ndof-joint-name mono';
      nameEl.textContent = joint.name;
      nameEl.title = `${joint.name} [${min.toFixed(2)}, ${max.toFixed(2)}]`;

      const rightWrap = doc.createElement('span');
      rightWrap.className = 'ndof-joint-right';

      const loadEl = doc.createElement('span');
      loadEl.className = 'ndof-load-pill mono';
      loadEl.textContent = '0%';

      const valEl = doc.createElement('span');
      valEl.className = 'ndof-joint-val mono';
      valEl.dataset.testid = `joint-val-${joint.name}`;
      valEl.textContent = formatJointControlValue(initial, joint.joint_type, this.unit);

      rightWrap.append(loadEl, valEl);
      head.append(nameEl, rightWrap);

      const input = doc.createElement('input');
      input.type = 'range';
      input.className = 'actua-slider ndof-slider';
      input.dataset.jointSlider = joint.name;
      input.min = String(min);
      input.max = String(max);
      input.step = joint.joint_type === 'slide' ? '0.001' : '0.01';
      input.value = String(initial);
      input.disabled = this.readOnly;

      const onBeginDrag = () => {
        this.draggingJointName = joint.name;
      };
      const onEndDrag = () => {
        if (this.draggingJointName === joint.name) {
          this.draggingJointName = null;
        }
      };

      input.addEventListener('pointerdown', onBeginDrag);
      input.addEventListener('pointerup', onEndDrag);
      input.addEventListener('pointercancel', onEndDrag);
      input.addEventListener('blur', onEndDrag);
      input.addEventListener('input', () => {
        if (this.readOnly) return;
        const nextVal = parseFloat(input.value);
        if (!Number.isFinite(nextVal)) return;
        this.currentValues[joint.name] = nextVal;
        this.updateBoundVisual(bound, nextVal);
        this.queueTargetSend(joint.name, nextVal);
      });
      input.addEventListener('change', () => {
        onEndDrag();
        if (this.readOnly) return;
        const nextVal = parseFloat(input.value);
        if (!Number.isFinite(nextVal)) return;
        this.currentValues[joint.name] = nextVal;
        this.updateBoundVisual(bound, nextVal);
        this.pendingTargets[joint.name] = nextVal;
        this.flushPendingTargets();
      });

      const bound: BoundJointSlider = {
        spec: joint,
        rowEl: row,
        inputEl: input,
        valEl,
        loadEl,
        min,
        max,
      };
      this.updateBoundVisual(bound, initial);

      row.append(head, input);
      this.sliderListEl.appendChild(row);
      this.boundSliders.set(joint.name, bound);
    }

    this.setReadOnly(this.readOnly);
  }

  /**
   * High-frequency in-place sync from WS `joint_qpos_f32_b64` or `JointTelemetrySample[]`.
   * NEVER recreates `<input>` elements and skips overwriting the currently dragged slider!
   */
  syncLiveJointPositions(
    qposArray?: Float32Array | null,
    telemetrySamples?: ReadonlyArray<JointTelemetrySample> | null
  ): void {
    if (!this.graph || this.boundSliders.size === 0) return;

    if (qposArray && qposArray.length > 0) {
      const count = Math.min(this.graph.joints.length, qposArray.length);
      for (let i = 0; i < count; i++) {
        const j = this.graph.joints[i]!;
        const val = qposArray[i]!;
        if (!Number.isFinite(val)) continue;
        if (this.draggingJointName === j.name) continue;
        const bound = this.boundSliders.get(j.name);
        if (!bound) continue;
        this.currentValues[j.name] = val;
        bound.inputEl.value = String(Math.max(bound.min, Math.min(bound.max, val)));
        this.updateBoundVisual(bound, val);
      }
    }

    if (telemetrySamples && telemetrySamples.length > 0) {
      for (const sample of telemetrySamples) {
        const bound = this.boundSliders.get(sample.name);
        if (!bound) continue;
        if (this.draggingJointName !== sample.name && Number.isFinite(sample.pos_rad)) {
          this.currentValues[sample.name] = sample.pos_rad;
          bound.inputEl.value = String(
            Math.max(bound.min, Math.min(bound.max, sample.pos_rad))
          );
          this.updateBoundVisual(bound, sample.pos_rad);
        }
        if (Number.isFinite(sample.torque_nm) && Number.isFinite(sample.torque_limit_nm) && sample.torque_limit_nm > 0) {
          const pct = Math.round((Math.abs(sample.torque_nm) / sample.torque_limit_nm) * 100);
          bound.loadEl.textContent = `${pct}%`;
          bound.loadEl.classList.toggle('warn', pct >= 85 && pct < 100);
          bound.loadEl.classList.toggle('alert', pct >= 100);
        }
      }
    }
  }

  applyHomeLocal(): Record<string, number> {
    if (!this.graph) return {};
    for (const bound of this.boundSliders.values()) {
      const home = Math.max(bound.min, Math.min(bound.max, bound.spec.home_qpos));
      this.currentValues[bound.spec.name] = home;
      bound.inputEl.value = String(home);
      this.updateBoundVisual(bound, home);
    }
    return this.getCurrentValues();
  }

  applyZeroLocal(): Record<string, number> {
    if (!this.graph) return {};
    for (const bound of this.boundSliders.values()) {
      const zero = Math.max(bound.min, Math.min(bound.max, 0));
      this.currentValues[bound.spec.name] = zero;
      bound.inputEl.value = String(zero);
      this.updateBoundVisual(bound, zero);
    }
    return this.getCurrentValues();
  }

  private updateBoundVisual(bound: BoundJointSlider, val: number): void {
    bound.valEl.textContent = formatJointControlValue(val, bound.spec.joint_type, this.unit);
    const limState = classifyJointControlLimit(val, bound.min, bound.max, bound.spec.limited);
    bound.rowEl.classList.toggle('near-limit', limState === 'near');
    bound.rowEl.classList.toggle('out-limit', limState === 'out');
    bound.rowEl.dataset.limitState = limState;
  }

  private queueTargetSend(jointName: string, val: number): void {
    this.pendingTargets[jointName] = val;
    if (this.throttleTimer !== null) return;
    if (this.throttleMs <= 0) {
      this.flushPendingTargets();
      return;
    }
    this.throttleTimer = setTimeout(() => {
      this.throttleTimer = null;
      this.flushPendingTargets();
    }, this.throttleMs);
  }

  private flushPendingTargets(): void {
    this.clearThrottleTimer();
    const keys = Object.keys(this.pendingTargets);
    if (keys.length === 0) return;
    const payload = { ...this.pendingTargets };
    this.pendingTargets = {};
    this.callbacks.onJointTargetChange(payload);
  }

  private clearThrottleTimer(): void {
    if (this.throttleTimer !== null) {
      clearTimeout(this.throttleTimer);
      this.throttleTimer = null;
    }
  }

  dispose(): void {
    this.clearThrottleTimer();
    this.pendingTargets = {};
    this.boundSliders.clear();
    this.graph = null;
    this.container.textContent = '';
  }
}
