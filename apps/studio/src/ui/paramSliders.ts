import { PhysicsParamSpec } from '../sim/types';

export interface ParamSliderCallbacks {
  onPreview: (key: string, value: number) => void;
  onCommit: (key: string, fromValue: number, toValue: number) => void;
  onReset: (key: string, currentValue: number, defaultValue: number) => void;
}

interface BoundParamRow {
  spec: PhysicsParamSpec;
  row: HTMLElement;
  valEl: HTMLElement;
  input: HTMLInputElement;
  resetBtn: HTMLButtonElement;
  startVal: number;
}

/**
 * Manages the Live Physics Params slider list using DOM APIs and in-place updates.
 *
 * Never tears down `<input data-slider-param>` elements during active pointer drags,
 * ensuring `change` reliably fires and commits parameter branch transactions (`◆`).
 */
export class ParamSliderPanel {
  private container: HTMLElement;
  private callbacks: ParamSliderCallbacks;
  private renderedSignature = '';
  private rows = new Map<string, BoundParamRow>();
  private draggingKey: string | null = null;
  private latestValues: Record<string, number> = {};

  constructor(container: HTMLElement, callbacks: ParamSliderCallbacks) {
    this.container = container;
    this.callbacks = callbacks;
  }

  getDraggingKey(): string | null {
    return this.draggingKey;
  }

  sync(params: PhysicsParamSpec[], values: Record<string, number>, forceRebuild = false): void {
    this.latestValues = { ...values };
    const signature = params.map((p) => `${p.key}:${p.min}:${p.max}:${p.step}:${p.defaultValue}`).join('|');

    if (forceRebuild || signature !== this.renderedSignature) {
      this.rebuildDom(params, values);
      this.renderedSignature = signature;
      return;
    }

    // In-place update: preserve DOM nodes & active drag interaction
    for (const spec of params) {
      const bound = this.rows.get(spec.key);
      if (!bound) continue;
      const val = this.resolveValue(spec, values);
      const modified = Math.abs(val - spec.defaultValue) > 1e-4;
      bound.row.classList.toggle('modified', modified);
      bound.valEl.textContent = val.toFixed(spec.precision);
      if (this.draggingKey !== spec.key) {
        bound.input.value = String(val);
        bound.startVal = val;
      }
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
      resetBtn.textContent = '↺';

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
        this.draggingKey = spec.key;
        bound.startVal = parseFloat(input.value);
      });

      input.addEventListener('input', () => {
        const nextVal = parseFloat(input.value);
        if (!Number.isFinite(nextVal)) return;
        this.draggingKey = spec.key;
        valEl.textContent = nextVal.toFixed(spec.precision);
        row.classList.toggle('modified', Math.abs(nextVal - spec.defaultValue) > 1e-4);
        this.callbacks.onPreview(spec.key, nextVal);
      });

      const endDrag = () => {
        if (this.draggingKey === spec.key) {
          this.draggingKey = null;
        }
      };

      input.addEventListener('pointerup', endDrag);
      input.addEventListener('pointercancel', endDrag);
      input.addEventListener('blur', endDrag);

      input.addEventListener('change', () => {
        const nextVal = parseFloat(input.value);
        endDrag();
        if (!Number.isFinite(nextVal)) return;
        const fromVal = bound.startVal;
        bound.startVal = nextVal;
        this.callbacks.onCommit(spec.key, fromVal, nextVal);
      });

      resetBtn.addEventListener('click', () => {
        const curVal = this.resolveValue(spec, this.latestValues);
        this.draggingKey = null;
        bound.startVal = spec.defaultValue;
        this.callbacks.onReset(spec.key, curVal, spec.defaultValue);
      });
    }
  }
}
