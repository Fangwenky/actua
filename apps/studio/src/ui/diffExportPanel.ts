import {
  AuthoritySource,
  DatasetExportFormat,
  ExportResultMsg,
  HumanDiffReadyMsg,
} from '../protocol/types';
import { BranchDiffSummary } from '../sim/types';
import { setButtonIconAndLabel } from './icons';
import { canExecuteWriteAction, formatProvenanceLabel, sanitizeOrigin } from './sanitize';

export interface DiffExportCardInput {
  viewMode: 'workspace' | 'export';
  branchId: string;
  branchName: string;
  origin: 'baseline' | 'human' | 'agent';
  localDiff: BranchDiffSummary;
  liveHumanDiff: HumanDiffReadyMsg | null;
  exportResult: ExportResultMsg | null;
  exportPendingFormat: DatasetExportFormat | null;
  includeCameras: boolean;
  isLiveConnected: boolean;
  authority: AuthoritySource;
  platformTag: string | null;
  diffSentConfirmed: boolean;
  highlightFocus?: boolean;
}

export interface DiffExportCardCallbacks {
  onSendDiff: () => void;
  onCopyJson: () => void;
  onToggleIncludeCameras: (includeCameras: boolean) => void;
  onExportDataset: (format: DatasetExportFormat, includeCameras: boolean) => void;
}

/**
 * Formats a finite metric delta value safely with tabular-nums sign prefix.
 */
export function formatMetricDeltaValue(val: unknown): string {
  if (typeof val !== 'number' || !Number.isFinite(val)) return '0.00';
  const sign = val > 0 ? '+' : '';
  return `${sign}${val.toFixed(2)}`;
}

/**
 * Renders the Phase 3 Intervention Diff & Dataset Export card strictly using DOM APIs
 * (`createElement` / `textContent` / `dataset`) for zero DOM XSS exposure.
 *
 * - Displays either live WS `human_diff_ready` payload or synthesized local `BranchDiffSummary`.
 * - Provides `Send Diff to Agent`, `Copy JSON`, `Include Cameras` toggle, and
 *   `Export LeRobot` / `Export RLDS` / `Export Bundle` buttons.
 * - Strictly disables & blocks all write actions in Standalone Viewer (`viewMode === 'export'`).
 * - Enforces Risk R1 honest provenance (`Preview` vs `Native · <platform_tag>`).
 */
export function buildInterventionDiffExportCard(
  doc: Document,
  input: DiffExportCardInput,
  callbacks: DiffExportCardCallbacks
): HTMLElement {
  const origin = sanitizeOrigin(input.origin);
  const canWrite = canExecuteWriteAction(input.viewMode);
  const provenanceLabel = formatProvenanceLabel(
    input.isLiveConnected ? input.authority : 'preview',
    input.isLiveConnected ? input.platformTag : null
  );

  const card = doc.createElement('div');
  card.className = [
    'diff-card',
    origin === 'agent' ? 'agent-branch' : '',
    input.highlightFocus ? 'diff-focus-pulse' : '',
  ]
    .filter(Boolean)
    .join(' ');
  card.dataset.testid = 'intervention-diff-card';
  card.tabIndex = -1;

  // Header
  const head = doc.createElement('div');
  head.className = 'diff-head';

  const headLabel = doc.createElement('span');
  headLabel.className = 'micro-label';
  headLabel.style.color = `var(${origin === 'agent' ? '--sem-agent' : '--sem-human'})`;
  headLabel.dataset.testid = 'diff-header-label';
  headLabel.textContent = input.liveHumanDiff
    ? input.isLiveConnected
      ? 'Intervention Diff · Live WS'
      : 'Intervention Diff · Preview'
    : 'Intervention Diff · vs main';

  const outcome = doc.createElement('span');
  outcome.className = 'mono';
  outcome.style.fontSize = '10px';
  outcome.style.color = 'var(--text-muted)';
  outcome.dataset.testid = 'diff-outcome-label';
  outcome.textContent = input.liveHumanDiff
    ? `~${input.liveHumanDiff.token_estimate} tok`
    : input.localDiff.outcomeLabel;
  head.append(headLabel, outcome);
  card.appendChild(head);

  // Optional WS human_diff_ready metadata row (diff_id, kind, entity, step_range)
  if (input.liveHumanDiff) {
    const metaRow = doc.createElement('div');
    metaRow.className = 'diff-meta-chips';

    const kindChip = doc.createElement('span');
    kindChip.className = 'diff-chip mono';
    kindChip.dataset.testid = 'diff-kind';
    kindChip.textContent = input.liveHumanDiff.intervention_kind;

    const entityChip = doc.createElement('span');
    entityChip.className = 'diff-chip mono';
    entityChip.dataset.testid = 'diff-entity';
    entityChip.textContent = input.liveHumanDiff.entity;

    const rangeChip = doc.createElement('span');
    rangeChip.className = 'diff-chip mono';
    rangeChip.dataset.testid = 'diff-step-range';
    rangeChip.textContent = `steps ${input.liveHumanDiff.step_range[0]}–${input.liveHumanDiff.step_range[1]}`;

    metaRow.append(kindChip, entityChip, rangeChip);
    card.appendChild(metaRow);
  }

  // Metric stats grid
  const grid = doc.createElement('div');
  grid.className = 'diff-grid';

  if (input.liveHumanDiff && Object.keys(input.liveHumanDiff.metric_deltas).length > 0) {
    const entries = Object.entries(input.liveHumanDiff.metric_deltas).slice(0, 4);
    for (const [k, v] of entries) {
      const stat = doc.createElement('div');
      stat.className = 'diff-stat';
      const lbl = doc.createElement('div');
      lbl.className = 'diff-stat-label';
      lbl.textContent = k;
      const val = doc.createElement('div');
      val.className = 'diff-stat-val';
      val.style.color = 'var(--sem-human)';
      val.textContent = formatMetricDeltaValue(v);
      stat.append(lbl, val);
      grid.appendChild(stat);
    }
  } else {
    const stat1 = doc.createElement('div');
    stat1.className = 'diff-stat';
    const s1Label = doc.createElement('div');
    s1Label.className = 'diff-stat-label';
    s1Label.textContent = 'Max ΔPos';
    const s1Val = doc.createElement('div');
    s1Val.className = 'diff-stat-val';
    s1Val.style.color = 'var(--sem-human)';
    s1Val.textContent = `+${input.localDiff.maxDisplacementCm.toFixed(1)} cm`;
    stat1.append(s1Label, s1Val);

    const stat2 = doc.createElement('div');
    stat2.className = 'diff-stat';
    const s2Label = doc.createElement('div');
    s2Label.className = 'diff-stat-label';
    s2Label.textContent = 'Peak Force Δ';
    const s2Val = doc.createElement('div');
    s2Val.className = 'diff-stat-val';
    s2Val.style.color = 'var(--sem-force)';
    s2Val.textContent = `${input.localDiff.peakContactDeltaN >= 0 ? '+' : ''}${input.localDiff.peakContactDeltaN.toFixed(1)} N`;
    stat2.append(s2Label, s2Val);
    grid.append(stat1, stat2);
  }
  card.appendChild(grid);

  // Delta & causal summary
  const summary = doc.createElement('div');
  summary.className = 'diff-summary';
  summary.dataset.testid = 'diff-summary-text';
  summary.textContent = input.liveHumanDiff
    ? input.liveHumanDiff.delta_summary
    : input.localDiff.summary;
  card.appendChild(summary);

  if (input.liveHumanDiff && input.liveHumanDiff.cause_summary.trim().length > 0) {
    const cause = doc.createElement('div');
    cause.className = 'diff-cause';
    cause.dataset.testid = 'diff-cause-text';
    cause.textContent = input.liveHumanDiff.cause_summary;
    card.appendChild(cause);
  }

  // Primary Diff Actions (Send Diff to Agent + Copy JSON)
  const actions = doc.createElement('div');
  actions.className = 'diff-actions';

  const btnSend = doc.createElement('button');
  btnSend.className = input.diffSentConfirmed ? 'diff-btn primary confirmed' : 'diff-btn primary';
  btnSend.type = 'button';
  btnSend.dataset.testid = 'btn-send-diff';
  btnSend.disabled = !canWrite;
  setButtonIconAndLabel(
    btnSend,
    input.diffSentConfirmed ? 'check' : 'spark',
    input.diffSentConfirmed ? 'Sent to Agent' : 'Send Diff to Agent',
    12,
    doc
  );
  btnSend.addEventListener('click', () => {
    if (!canWrite) return;
    callbacks.onSendDiff();
  });

  const btnCopy = doc.createElement('button');
  btnCopy.className = 'diff-btn secondary';
  btnCopy.type = 'button';
  btnCopy.dataset.testid = 'btn-copy-diff';
  btnCopy.textContent = 'Copy JSON';
  btnCopy.addEventListener('click', () => {
    callbacks.onCopyJson();
  });

  actions.append(btnSend, btnCopy);
  card.appendChild(actions);

  // Dataset Export Action Bar (LeRobot / RLDS / ActuaBundle + include_cameras)
  const exportSection = doc.createElement('div');
  exportSection.className = 'diff-export-bar';

  const exportHead = doc.createElement('div');
  exportHead.className = 'diff-export-head';

  const exportTitle = doc.createElement('span');
  exportTitle.className = 'micro-label';
  exportTitle.textContent = `Dataset Export · ${provenanceLabel}`;

  const camToggleLabel = doc.createElement('label');
  camToggleLabel.className = 'export-cam-toggle';
  const camCheckbox = doc.createElement('input');
  camCheckbox.type = 'checkbox';
  camCheckbox.checked = input.includeCameras;
  camCheckbox.disabled = !canWrite;
  camCheckbox.dataset.testid = 'chk-include-cameras';
  camCheckbox.addEventListener('change', () => {
    if (!canWrite) return;
    callbacks.onToggleIncludeCameras(camCheckbox.checked);
  });
  const camText = doc.createElement('span');
  camText.textContent = 'Cameras';
  camToggleLabel.append(camCheckbox, camText);

  exportHead.append(exportTitle, camToggleLabel);
  exportSection.appendChild(exportHead);

  const exportBtnRow = doc.createElement('div');
  exportBtnRow.className = 'diff-export-btns';

  const formats: Array<{ format: DatasetExportFormat; label: string; testId: string }> = [
    { format: 'lerobot', label: 'Export LeRobot', testId: 'btn-export-lerobot' },
    { format: 'rlds', label: 'Export RLDS', testId: 'btn-export-rlds' },
    { format: 'actuabundle', label: 'Export Bundle', testId: 'btn-export-bundle' },
  ];

  for (const item of formats) {
    const btn = doc.createElement('button');
    btn.className =
      input.exportPendingFormat === item.format ? 'diff-export-btn pending' : 'diff-export-btn';
    btn.type = 'button';
    btn.dataset.exportFormat = item.format;
    btn.dataset.testid = item.testId;
    btn.disabled = !canWrite || input.exportPendingFormat !== null;
    btn.textContent = input.exportPendingFormat === item.format ? 'Exporting…' : item.label;
    btn.addEventListener('click', () => {
      if (!canWrite) return;
      callbacks.onExportDataset(item.format, camCheckbox.checked);
    });
    exportBtnRow.appendChild(btn);
  }
  exportSection.appendChild(exportBtnRow);

  // Export Result Status Box (strictly textContent, zero XSS)
  if (input.exportResult) {
    const res = input.exportResult;
    const resBox = doc.createElement('div');
    resBox.className = res.ok ? 'export-result-box ok' : 'export-result-box error';
    resBox.dataset.testid = 'export-result-box';

    const resTop = doc.createElement('div');
    resTop.className = 'export-result-head';
    const badge = doc.createElement('span');
    badge.className = 'mono';
    badge.dataset.testid = 'export-result-status';
    badge.textContent = res.ok
      ? `${res.format.toUpperCase()} · ${input.isLiveConnected ? 'EXPORTED' : 'PREVIEW'}`
      : `${res.format.toUpperCase()} · FAILED`;

    const stepsEl = doc.createElement('span');
    stepsEl.className = 'mono';
    stepsEl.dataset.testid = 'export-result-steps';
    stepsEl.textContent = `${res.episode_steps} steps (${res.human_intervention_steps} human)`;
    resTop.append(badge, stepsEl);
    resBox.appendChild(resTop);

    if (res.ok) {
      const pathEl = doc.createElement('div');
      pathEl.className = 'export-result-path mono';
      pathEl.dataset.testid = 'export-result-path';
      pathEl.textContent = res.output_path;

      const shaEl = doc.createElement('div');
      shaEl.className = 'export-result-sha mono';
      shaEl.dataset.testid = 'export-result-sha';
      shaEl.textContent = `sha256: ${res.sha256}`;
      resBox.append(pathEl, shaEl);
    } else {
      const errEl = doc.createElement('div');
      errEl.className = 'export-result-error';
      errEl.dataset.testid = 'export-result-error';
      errEl.textContent = res.error ?? 'Export failed';
      resBox.appendChild(errEl);
    }

    exportSection.appendChild(resBox);
  }

  card.appendChild(exportSection);
  return card;
}
