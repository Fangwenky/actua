import { JointTelemetryFrameMsg, JointTelemetrySample } from '../protocol/types';

export type TorqueSeverity = 'normal' | 'warn' | 'overload';

export interface TorqueSaturationInfo {
  ratio: number;
  percent: number;
  severity: TorqueSeverity;
  colorVar: string;
}

export interface JointLimitMarginInfo {
  normalizedPos: number;
  marginRatio: number;
  nearLimit: boolean;
  outOfLimit: boolean;
}

export const TORQUE_WARN_RATIO = 0.85;
export const TORQUE_OVERLOAD_RATIO = 1.0;

/**
 * Classifies joint torque saturation against torque_limit_nm:
 * - < 85%: normal (--sem-policy-ok)
 * - >= 85% and < 100%: warn Amber (--sem-force)
 * - >= 100%: overload Crimson (--sem-alert)
 */
export function classifyTorqueSaturation(
  torqueNm: number,
  torqueLimitNm: number
): TorqueSaturationInfo {
  if (!Number.isFinite(torqueNm) || !Number.isFinite(torqueLimitNm) || torqueLimitNm <= 0) {
    return {
      ratio: 0,
      percent: 0,
      severity: 'normal',
      colorVar: '--sem-policy-ok',
    };
  }
  const ratio = Math.abs(torqueNm) / torqueLimitNm;
  const percent = ratio * 100;
  if (ratio >= TORQUE_OVERLOAD_RATIO) {
    return { ratio, percent, severity: 'overload', colorVar: '--sem-alert' };
  }
  if (ratio >= TORQUE_WARN_RATIO) {
    return { ratio, percent, severity: 'warn', colorVar: '--sem-force' };
  }
  return { ratio, percent, severity: 'normal', colorVar: '--sem-policy-ok' };
}

/**
 * Computes normalized joint position within [limit_min_rad, limit_max_rad] and
 * remaining limit margin ratio in [0, 0.5].
 */
export function computeJointLimitMargin(
  posRad: number,
  limitMinRad: number,
  limitMaxRad: number
): JointLimitMarginInfo {
  if (
    !Number.isFinite(posRad) ||
    !Number.isFinite(limitMinRad) ||
    !Number.isFinite(limitMaxRad) ||
    limitMaxRad <= limitMinRad
  ) {
    return { normalizedPos: 0.5, marginRatio: 0.5, nearLimit: false, outOfLimit: false };
  }
  const span = limitMaxRad - limitMinRad;
  const rawNorm = (posRad - limitMinRad) / span;
  const normalizedPos = Math.max(0, Math.min(1, rawNorm));
  const outOfLimit = posRad < limitMinRad || posRad > limitMaxRad;
  const marginRatio = outOfLimit ? 0 : Math.min(normalizedPos, 1 - normalizedPos);
  return {
    normalizedPos,
    marginRatio,
    nearLimit: outOfLimit || marginRatio < 0.1,
    outOfLimit,
  };
}

/**
 * Converts end-effector tracking error from meters to millimeters (non-negative finite).
 */
export function formatEeErrorMm(eePosErrM: number): number {
  if (!Number.isFinite(eePosErrM)) return 0;
  return Math.max(0, eePosErrM * 1000);
}

interface BoundJointRow {
  rowEl: HTMLElement;
  angleEl: HTMLElement;
  limitChipEl: HTMLElement;
  limitThumbEl: HTMLElement;
  torquePctEl: HTMLElement;
  torqueFillEl: HTMLElement;
}

/**
 * Mode C Embodied Joint & Grasp Telemetry Panel.
 * Uses strictly safe DOM APIs (createElement / textContent) and in-place DOM updates
 * so high-frequency 20-60Hz updates never rebuild DOM nodes or risk XSS.
 */
export class JointTelemetryPanel {
  private container: HTMLElement;
  private slipChipEl: HTMLElement | null = null;
  private eeErrEl: HTMLElement | null = null;
  private stageValEl: HTMLElement | null = null;
  private stageFillEl: HTMLElement | null = null;
  private jointsListEl: HTMLElement | null = null;
  private jointRows = new Map<string, BoundJointRow>();
  private renderedJointSig = '';

  constructor(container: HTMLElement) {
    this.container = container;
    this.buildShell();
  }

  private buildShell(): void {
    const doc = this.container.ownerDocument;
    this.container.textContent = '';

    // Summary row: EE Tracking Error + Stage Progress + Grasp Slip chip
    const diagGrid = doc.createElement('div');
    diagGrid.className = 'joint-diag-grid';

    const eeStat = doc.createElement('div');
    eeStat.className = 'joint-diag-card';
    const eeLbl = doc.createElement('div');
    eeLbl.className = 'joint-diag-label';
    eeLbl.textContent = 'EE Track Err';
    const eeVal = doc.createElement('div');
    eeVal.className = 'joint-diag-val mono';
    eeVal.dataset.testid = 'joint-ee-err-mm';
    eeVal.textContent = '0.0 mm';
    eeStat.append(eeLbl, eeVal);

    const slipStat = doc.createElement('div');
    slipStat.className = 'joint-diag-card';
    const slipLbl = doc.createElement('div');
    slipLbl.className = 'joint-diag-label';
    slipLbl.textContent = 'Grasp Health';
    const slipChip = doc.createElement('div');
    slipChip.className = 'slip-chip ok mono';
    slipChip.dataset.testid = 'grasp-slip-chip';
    slipChip.textContent = 'GRIP OK';
    slipStat.append(slipLbl, slipChip);

    diagGrid.append(eeStat, slipStat);

    const stageWrap = doc.createElement('div');
    stageWrap.className = 'stage-progress-wrap';
    const stageHead = doc.createElement('div');
    stageHead.className = 'stage-progress-head';
    const stageTitle = doc.createElement('span');
    stageTitle.className = 'joint-diag-label';
    stageTitle.textContent = 'Task Stage Progress';
    const stageVal = doc.createElement('span');
    stageVal.className = 'mono stage-progress-val';
    stageVal.dataset.testid = 'stage-progress-val';
    stageVal.textContent = '0%';
    stageHead.append(stageTitle, stageVal);

    const stageTrack = doc.createElement('div');
    stageTrack.className = 'joint-bar-track';
    const stageFill = doc.createElement('div');
    stageFill.className = 'joint-bar-fill stage';
    stageTrack.appendChild(stageFill);
    stageWrap.append(stageHead, stageTrack);

    const jointsList = doc.createElement('div');
    jointsList.className = 'joint-rows';

    this.container.append(diagGrid, stageWrap, jointsList);

    this.eeErrEl = eeVal;
    this.slipChipEl = slipChip;
    this.stageValEl = stageVal;
    this.stageFillEl = stageFill;
    this.jointsListEl = jointsList;
  }

  private rebuildJointRows(joints: readonly JointTelemetrySample[]): void {
    if (!this.jointsListEl) return;
    const doc = this.container.ownerDocument;
    this.jointsListEl.textContent = '';
    this.jointRows.clear();

    for (const j of joints) {
      const row = doc.createElement('div');
      row.className = 'joint-row';
      row.dataset.jointName = j.name;

      const head = doc.createElement('div');
      head.className = 'joint-row-head';

      const nameWrap = doc.createElement('span');
      nameWrap.className = 'joint-name mono';
      nameWrap.textContent = j.name;

      const rightWrap = doc.createElement('span');
      rightWrap.className = 'joint-readout-wrap';

      const limitChip = doc.createElement('span');
      limitChip.className = 'joint-limit-chip mono';
      limitChip.textContent = '';

      const angleEl = doc.createElement('span');
      angleEl.className = 'joint-angle mono';
      angleEl.textContent = '0.00 rad · 0.0°';

      rightWrap.append(limitChip, angleEl);
      head.append(nameWrap, rightWrap);

      // Dual bars: limit position track + torque saturation bar
      const bars = doc.createElement('div');
      bars.className = 'joint-bars';

      const limitTrack = doc.createElement('div');
      limitTrack.className = 'joint-limit-track';
      limitTrack.title = `Range [${j.limit_min_rad.toFixed(2)}, ${j.limit_max_rad.toFixed(2)}] rad`;
      const limitThumb = doc.createElement('div');
      limitThumb.className = 'joint-limit-thumb';
      limitTrack.appendChild(limitThumb);

      const torqueWrap = doc.createElement('div');
      torqueWrap.className = 'joint-torque-wrap';
      const torqueTrack = doc.createElement('div');
      torqueTrack.className = 'joint-bar-track torque';
      const torqueFill = doc.createElement('div');
      torqueFill.className = 'joint-bar-fill normal';
      torqueTrack.appendChild(torqueFill);

      const torquePct = doc.createElement('span');
      torquePct.className = 'joint-torque-pct mono';
      torquePct.textContent = '0%';

      torqueWrap.append(torqueTrack, torquePct);
      bars.append(limitTrack, torqueWrap);

      row.append(head, bars);
      this.jointsListEl.appendChild(row);

      this.jointRows.set(j.name, {
        rowEl: row,
        angleEl,
        limitChipEl: limitChip,
        limitThumbEl: limitThumb,
        torquePctEl: torquePct,
        torqueFillEl: torqueFill,
      });
    }
  }

  update(frame: JointTelemetryFrameMsg | null): void {
    if (!frame) return;

    const eeMm = formatEeErrorMm(frame.ee_pos_err_m);
    if (this.eeErrEl) {
      this.eeErrEl.textContent = `${eeMm.toFixed(1)} mm`;
      this.eeErrEl.classList.toggle('warn', eeMm >= 20 && eeMm < 35);
      this.eeErrEl.classList.toggle('alert', eeMm >= 35);
    }

    if (this.slipChipEl) {
      const slip = Boolean(frame.grasp_slip_detected);
      this.slipChipEl.textContent = slip ? 'SLIP ALERT ⚠' : 'GRIP OK';
      this.slipChipEl.classList.toggle('alert', slip);
      this.slipChipEl.classList.toggle('ok', !slip);
    }

    const stagePct = Math.round(
      Math.max(0, Math.min(1, Number.isFinite(frame.stage_progress) ? frame.stage_progress : 0)) * 100
    );
    if (this.stageValEl) {
      this.stageValEl.textContent = `${stagePct}%`;
    }
    if (this.stageFillEl) {
      this.stageFillEl.style.width = `${stagePct}%`;
    }

    const sig = frame.joints.map((j) => j.name).join('|');
    if (sig !== this.renderedJointSig) {
      this.rebuildJointRows(frame.joints);
      this.renderedJointSig = sig;
    }

    for (const j of frame.joints) {
      const bound = this.jointRows.get(j.name);
      if (!bound) continue;

      const deg = (j.pos_rad * 180) / Math.PI;
      bound.angleEl.textContent = `${j.pos_rad >= 0 ? '+' : ''}${j.pos_rad.toFixed(2)}r · ${deg.toFixed(0)}°`;

      const limit = computeJointLimitMargin(j.pos_rad, j.limit_min_rad, j.limit_max_rad);
      bound.limitThumbEl.style.left = `${(limit.normalizedPos * 100).toFixed(1)}%`;
      bound.limitThumbEl.classList.toggle('warn', limit.nearLimit && !limit.outOfLimit);
      bound.limitThumbEl.classList.toggle('alert', limit.outOfLimit);
      bound.limitChipEl.textContent = limit.outOfLimit ? 'LIM!' : limit.nearLimit ? 'NEAR' : '';
      bound.limitChipEl.classList.toggle('visible', limit.nearLimit || limit.outOfLimit);
      bound.limitChipEl.classList.toggle('alert', limit.outOfLimit);

      const torque = classifyTorqueSaturation(j.torque_nm, j.torque_limit_nm);
      bound.torquePctEl.textContent = `${Math.round(torque.percent)}%`;
      bound.torquePctEl.classList.toggle('warn', torque.severity === 'warn');
      bound.torquePctEl.classList.toggle('alert', torque.severity === 'overload');

      bound.torqueFillEl.style.width = `${Math.min(100, torque.percent).toFixed(1)}%`;
      bound.torqueFillEl.classList.toggle('normal', torque.severity === 'normal');
      bound.torqueFillEl.classList.toggle('warn', torque.severity === 'warn');
      bound.torqueFillEl.classList.toggle('overload', torque.severity === 'overload');
      bound.rowEl.dataset.torqueSeverity = torque.severity;
    }
  }
}
