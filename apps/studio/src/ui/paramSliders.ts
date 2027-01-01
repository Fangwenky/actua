import { PhysicsParamSpec } from '../sim/types';
import { createSvgIcon } from './icons';

export const DEFAULT_PARAM_COMMIT_DEBOUNCE_MS = 600;

export interface ParamSliderCallbacks {
  onPreview: (key: string, value: number) => void;
  onCommit: (key: string, fromValue: number, toValue: number) => void;
  onReset: (key: string, currentValue: number, defaultValue: number) => void;
}

export interface ParamSliderPanelOptions {
  debounceMs?: number;
}

interface BoundParamRow {
  spec: PhysicsParamSpec;
  row: HTMLElement;
  valEl: HTMLElement;
  input: HTMLInputElement;
  resetBtn: HTMLButtonElement;
  startVal: number;
}

interface PendingParamTransaction {
  fromVal: number;
  toVal: number;
}

/**
 * Manages the Live Physics Params slider list using DOM APIs and in-place updates.
 *
 * Implements Phase 3 anti-branch-explosion 600ms transaction debouncing:
 * - Never tears down `<input data-slider-param>` elements during active pointer drags.
 * - Opens a transaction on pointerdown or first keyboard/input nudge, recording initial `fromVal`.
 * - Rapid adjustments within 600ms reset the debounce timer and merge into a single transaction.
 * - After 600ms idle (post-release or last keyboard nudge), commits once with initial `fromVal` and final `toVal`.
 * - Scene switches, read-only transitions, resets, and `dispose()` cancel timers cleanly to prevent ghost commits.
 */
export class ParamSliderPanel {
  private container: HTMLElement;
  private callbacks: ParamSliderCallbacks;
  private debounceMs: number;
  private renderedSignature = '';
  private rows = new Map<string, BoundParamRow>();
  private draggingKey: string | null = null;
  private latestValues: Record<string, number> = {};
  private pendingTransactions = new Map<string, PendingParamTransaction>();
  private debounceTimer: ReturnType<typeof setTimeout> | null = null;
  private disposed = false;

  constructor(
    container: HTMLElement,
    callbacks: ParamSliderCallbacks,
    options: ParamSliderPanelOptions = {}
  ) {
    this.container = container;
    this.callbacks = callbacks;
    this.debounceMs =
      typeof options.debounceMs === 'number' && Number.isFinite(options.debounceMs) && options.debounceMs >= 0
        ? options.debounceMs
        : DEFAULT_PARAM_COMMIT_DEBOUNCE_MS;
  }

  getDraggingKey(): string | null {
    return this.draggingKey;
  }

  hasPendingCommits(): boolean {
    return this.pendingTransactions.size > 0;
  }

  /**
   * Cancels any active 600ms debounce timer and pending uncommitted transactions.
   * Must be called on scene switch, read-only mode switch, or dispose() to prevent ghost commits.
   */
  cancelPendingCommits(): void {
    if (this.debounceTimer !== null) {
      clearTimeout(this.debounceTimer);
      this.debounceTimer = null;
    }
    this.pendingTransactions.clear();
    this.draggingKey = null;
  }

  /**
   * Immediately flushes all pending parameter transactions as single consolidated commits.
   */
  flushPendingCommits(): void {
    if (this.debounceTimer !== null) {
      clearTimeout(this.debounceTimer);
      this.debounceTimer = null;
    }
    if (this.disposed || this.pendingTransactions.size === 0) {
      this.pendingTransactions.clear();
      return;
    }

    const entries = Array.from(this.pendingTransactions.entries());
    this.pendingTransactions.clear();

    for (const [key, tx] of entries) {
      const bound = this.rows.get(key);
      if (bound) {
        bound.startVal = tx.toVal;
      }
      if (Math.abs(tx.toVal - tx.fromVal) > 1e-6) {
        this.callbacks.onCommit(key, tx.fromVal, tx.toVal);
      }
    }
  }

  sync(params: PhysicsParamSpec[], values: Record<string, number>, forceRebuild = false): void {
    if (this.disposed) return;
    this.latestValues = { ...values };
    const signature = params.map((p) => `${p.key}:${p.min}:${p.max}:${p.step}:${p.defaultValue}`).join('|');

    if (forceRebuild || signature !== this.renderedSignature) {
      this.cancelPendingCommits();
      this.rebuildDom(params, values);
      this.renderedSignature = signature;
      return;
    }

    // In-place update: preserve DOM nodes, active drags, and open 600ms transactions
    for (const spec of params) {
      const bound = this.rows.get(spec.key);
      if (!bound) continue;
      const val = this.resolveValue(spec, values);
      const modified = Math.abs(val - spec.defaultValue) > 1e-4;
      bound.row.classList.toggle('modified', modified);
      bound.valEl.textContent = val.toFixed(spec.precision);
      if (this.draggingKey !== spec.key && !this.pendingTransactions.has(spec.key)) {
        bound.input.value = String(val);
        bound.startVal = val;
      }
    }
  }

  dispose(): void {
    this.disposed = true;
    this.cancelPendingCommits();
    this.rows.clear();
    this.renderedSignature = '';
  }

  private scheduleDebouncedCommit(): void {
    if (this.disposed) return;
    if (this.debounceTimer !== null) {
      clearTimeout(this.debounceTimer);
      this.debounceTimer = null;
    }
    if (this.pendingTransactions.size === 0) return;

    if (this.debounceMs === 0) {
      this.flushPendingCommits();
      return;
    }

    this.debounceTimer = setTimeout(() => {
      this.debounceTimer = null;
      this.flushPendingCommits();
    }, this.debounceMs);
  }

  private openOrUpdateTransaction(key: string, fallbackFromVal: number, nextVal: number): void {
    const existing = this.pendingTransactions.get(key);
    if (!existing) {
      this.pendingTransactions.set(key, {
        fromVal: fallbackFromVal,
        toVal: nextVal,
      });
    } else {
      existing.toVal = nextVal;
    }
  }

  private resolveValue(spec: PhysicsParamSpec, values: Record<string, number>): number {
    const raw = values[spec.key];
    return typeof raw === 'number' && Number.isFinite(raw) ? raw : spec.defaultValue;
  }

  private rebuildDom(params: PhysicsParamSpec[], values: Record<string, number>): void {
    this.container.textContent = '';
    this.rows.clear();
    this.draggingKey = null;

    const doc = this.container.ownerDocument;
    for (const spec of params) {
      const val = this.resolveValue(spec, values);
      const modified = Math.abs(val - spec.defaultValue) > 1e-4;

      const row = doc.createElement('div');
      row.className = modified ? 'param-row modified' : 'param-row';
      row.dataset.param = spec.key;

      const head = doc.createElement('div');
      head.className = 'param-head';

      const nameSpan = doc.createElement('span');
      nameSpan.className = 'param-name';
      const dot = doc.createElement('span');
      dot.className = 'mod-dot';
      nameSpan.appendChild(dot);
      nameSpan.appendChild(
        doc.createTextNode(`${spec.label}${spec.unit ? ` (${spec.unit})` : ''}`)
      );

      const right = doc.createElement('div');
      right.className = 'param-right';

      const resetBtn = doc.createElement('button');
      resetBtn.className = 'reset-param';
      resetBtn.type = 'button';
      resetBtn.dataset.resetParam = spec.key;
      resetBtn.title = `Reset to baseline ${spec.defaultValue}`;
      if (typeof resetBtn.setAttribute === 'function') {
        resetBtn.setAttribute('aria-label', `Reset ${spec.label}`);
      }
      resetBtn.appendChild(createSvgIcon(doc, 'reset', 12));

      const valEl = doc.createElement('span');
      valEl.className = 'param-val';
      valEl.textContent = val.toFixed(spec.precision);

      right.appendChild(resetBtn);
      right.appendChild(valEl);
      head.appendChild(nameSpan);
      head.appendChild(right);

      const input = doc.createElement('input');
      input.type = 'range';
      input.className = 'actua-slider';
      input.dataset.sliderParam = spec.key;
      input.min = String(spec.min);
      input.max = String(spec.max);
      input.step = String(spec.step);
      input.value = String(val);

      row.appendChild(head);
      row.appendChild(input);
      this.container.appendChild(row);

      const bound: BoundParamRow = {
        spec,
        row,
        valEl,
        input,
        resetBtn,
        startVal: val,
      };
      this.rows.set(spec.key, bound);

      input.addEventListener('pointerdown', () => {
        if (this.disposed) return;
        this.draggingKey = spec.key;
        const curVal = parseFloat(input.value);
        const start = Number.isFinite(curVal) ? curVal : bound.startVal;
        if (!this.pendingTransactions.has(spec.key)) {
          bound.startVal = start;
          this.pendingTransactions.set(spec.key, { fromVal: start, toVal: start });
        }
        // Pause debounce timer while pointer is actively held down
        if (this.debounceTimer !== null) {
          clearTimeout(this.debounceTimer);
          this.debounceTimer = null;
        }
      });

      input.addEventListener('keydown', () => {
        if (this.disposed) return;
        const curVal = parseFloat(input.value);
        const start = Number.isFinite(curVal) ? curVal : bound.startVal;
        if (!this.pendingTransactions.has(spec.key)) {
          bound.startVal = start;
          this.pendingTransactions.set(spec.key, { fromVal: start, toVal: start });
        }
      });

      input.addEventListener('input', () => {
        if (this.disposed) return;
        const nextVal = parseFloat(input.value);
        if (!Number.isFinite(nextVal)) return;
        const wasPointerDragging = this.draggingKey === spec.key;
        this.openOrUpdateTransaction(spec.key, bound.startVal, nextVal);
        valEl.textContent = nextVal.toFixed(spec.precision);
        row.classList.toggle('modified', Math.abs(nextVal - spec.defaultValue) > 1e-4);
        this.callbacks.onPreview(spec.key, nextVal);
        // For keyboard nudges or non-pointer input updates, debounce-commit after 600ms
        if (!wasPointerDragging) {
          this.scheduleDebouncedCommit();
        }
      });

      const endPointerDrag = () => {
        if (this.draggingKey === spec.key) {
          this.draggingKey = null;
          if (this.pendingTransactions.has(spec.key)) {
            this.scheduleDebouncedCommit();
          }
        }
      };

      input.addEventListener('pointerup', endPointerDrag);
      input.addEventListener('pointercancel', endPointerDrag);
      input.addEventListener('blur', endPointerDrag);

      input.addEventListener('change', () => {
        if (this.disposed) return;
        const nextVal = parseFloat(input.value);
        if (this.draggingKey === spec.key) {
          this.draggingKey = null;
        }
        if (!Number.isFinite(nextVal)) return;
        this.openOrUpdateTransaction(spec.key, bound.startVal, nextVal);
        this.scheduleDebouncedCommit();
      });

      resetBtn.addEventListener('click', () => {
        if (this.disposed) return;
        const pending = this.pendingTransactions.get(spec.key);
        const curVal = pending ? pending.toVal : this.resolveValue(spec, this.latestValues);
        this.pendingTransactions.delete(spec.key);
        if (this.pendingTransactions.size === 0 && this.debounceTimer !== null) {
          clearTimeout(this.debounceTimer);
          this.debounceTimer = null;
        }
        this.draggingKey = null;
        bound.startVal = spec.defaultValue;
        bound.input.value = String(spec.defaultValue);
        bound.valEl.textContent = spec.defaultValue.toFixed(spec.precision);
        bound.row.classList.remove('modified');
        this.callbacks.onReset(spec.key, curVal, spec.defaultValue);
      });
    }
  }
}
