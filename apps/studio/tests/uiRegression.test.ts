import { describe, expect, it } from 'vitest';
import { SCENE_A_INCLINED_PLANE } from '../src/sim/scenes';
import { TimelineDAGStore } from '../src/timeline/dagStore';
import { computeResponsiveWorkspaceLayout } from '../src/ui/layout';
import { ParamSliderPanel } from '../src/ui/paramSliders';
import {
  canExecuteShortcut,
  escapeHtml,
  formatProvenanceLabel,
  formatSafeTime,
  sanitizeEventCategory,
  sanitizeOrigin,
} from '../src/ui/sanitize';

/**
 * Minimal DOM mock for testing ParamSliderPanel in-place DOM updates in Node.
 */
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

class MockElement {
  tagName: string;
  children: MockElement[] = [];
  dataset: Record<string, string> = {};
  classList = new MockClassList();
  listeners = new Map<string, Array<() => void>>();
  value = '';
  type = '';
  min = '';
  max = '';
  step = '';
  title = '';
  private _text = '';
  ownerDocument: MockDocument;

  constructor(tag: string, doc: MockDocument) {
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

  appendChild(child: MockElement): MockElement {
    this.children.push(child);
    return child;
  }

  addEventListener(type: string, fn: () => void): void {
    const arr = this.listeners.get(type) ?? [];
    arr.push(fn);
    this.listeners.set(type, arr);
  }

  dispatch(type: string): void {
    for (const fn of this.listeners.get(type) ?? []) fn();
  }

  findInput(paramKey: string): MockElement | null {
    if (this.tagName === 'INPUT' && this.dataset.sliderParam === paramKey) return this;
    for (const c of this.children) {
      const found = c.findInput(paramKey);
      if (found) return found;
    }
    return null;
  }

  findRow(paramKey: string): MockElement | null {
    if (this.dataset.param === paramKey) return this;
    for (const c of this.children) {
      const found = c.findRow(paramKey);
      if (found) return found;
    }
    return null;
  }
}

class MockDocument {
  createElement(tag: string): MockElement {
    return new MockElement(tag, this);
  }
  createTextNode(text: string): MockElement {
    const el = new MockElement('#text', this);
    el.textContent = text;
    return el;
  }
}

describe('P1-1: ParamSliderPanel In-Place Updates During Active Drag', () => {
  it('updates slider values in-place without recreating <input> nodes and commits branch on change', () => {
    const doc = new MockDocument();
    const container = doc.createElement('div');
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    store.revertToMain();
    store.setCurrentTime(0.75);

    const commits: Array<{ key: string; from: number; to: number }> = [];
    const panel = new ParamSliderPanel(container as unknown as HTMLElement, {
      onPreview: (key, val) => {
        store.updateParamPreview(key, val);
      },
      onCommit: (key, from, to) => {
        commits.push({ key, from, to });
        store.commitParamChange(key, from, to);
      },
      onReset: (key, cur, defVal) => {
        store.commitParamChange(key, cur, defVal);
      },
    });

    // Mirror controller subscription: every dagStore update re-syncs panel
    store.subscribe(() => {
      panel.sync(SCENE_A_INCLINED_PLANE.params, store.getActiveBranch().params, false);
    });

    panel.sync(SCENE_A_INCLINED_PLANE.params, store.getActiveBranch().params, true);
    const inputBeforeDrag = container.findInput('friction');
    expect(inputBeforeDrag).not.toBeNull();

    // Begin dragging friction slider
    inputBeforeDrag!.dispatch('pointerdown');
    expect(panel.getDraggingKey()).toBe('friction');

    // Fire continuous input updates (which trigger dagStore -> panel.sync!)
    inputBeforeDrag!.value = '0.18';
    inputBeforeDrag!.dispatch('input');
    inputBeforeDrag!.value = '0.14';
    inputBeforeDrag!.dispatch('input');

    // Critical assertion: the exact same <input> DOM node MUST still be mounted!
    const inputDuringDrag = container.findInput('friction');
    expect(inputDuringDrag).toBe(inputBeforeDrag);
    expect(container.findRow('friction')?.classList.contains('modified')).toBe(true);

    // Release slider -> change event fires and commits ◆ branch transaction
    inputBeforeDrag!.dispatch('change');
    expect(panel.getDraggingKey()).toBeNull();
    expect(commits).toEqual([{ key: 'friction', from: 0.25, to: 0.14 }]);
    expect(store.getActiveBranch().id).not.toBe('main');
    expect(store.getActiveBranch().markers.some((m) => m.kind === 'param')).toBe(true);
  });

  it('P2-4: syncs bound.startVal on external sync() so subsequent keyboard nudge commits accurate fromVal', () => {
    const doc = new MockDocument();
    const container = doc.createElement('div');
    const commits: Array<{ key: string; from: number; to: number }> = [];

    const panel = new ParamSliderPanel(container as unknown as HTMLElement, {
      onPreview: () => {},
      onCommit: (key, from, to) => {
        commits.push({ key, from, to });
      },
      onReset: () => {},
    });

    // Initial render at friction = 0.25
    panel.sync(SCENE_A_INCLINED_PLANE.params, { friction: 0.25 }, true);
    const input = container.findInput('friction')!;

    // External sync (e.g. branch switch or server timeline_sync) updates friction to 0.55
    panel.sync(SCENE_A_INCLINED_PLANE.params, { friction: 0.55 }, false);
    expect(input.value).toBe('0.55');

    // Keyboard nudge fires input + change WITHOUT pointerdown
    input.value = '0.56';
    input.dispatch('input');
    input.dispatch('change');

    expect(commits).toEqual([{ key: 'friction', from: 0.55, to: 0.56 }]);
  });
});

describe('P1-2 & M2: Responsive Workspace Viewport Net Area >= 60%', () => {
  it('guarantees central 3D viewport area >= 60% at 1440x900, 1280x800, and 1920x1080 across Modes A, B, and C', () => {
    for (const mode of ['A', 'B', 'C'] as const) {
      const l1440 = computeResponsiveWorkspaceLayout(1440, 900, mode);
      expect(l1440.viewportAreaRatio).toBeGreaterThanOrEqual(0.6);

      const l1280 = computeResponsiveWorkspaceLayout(1280, 800, mode);
      expect(l1280.viewportAreaRatio).toBeGreaterThanOrEqual(0.6);

      const l1920 = computeResponsiveWorkspaceLayout(1920, 1080, mode);
      expect(l1920.viewportAreaRatio).toBeGreaterThanOrEqual(0.6);
    }
  });
});

describe('P1-5: Standalone Viewer Read-Only Shortcut Guard', () => {
  it('blocks write/edit/takeover shortcuts in export mode while allowing read-only controls', () => {
    // Blocked in Standalone Viewer Mode
    for (const blockedKey of ['v', 'g', 'f', 'o', 'm', 't', 'T', '[', ']']) {
      expect(canExecuteShortcut('export', blockedKey, '')).toBe(false);
    }
    // Allowed read-only controls
    expect(canExecuteShortcut('export', ' ', 'Space')).toBe(true);
    expect(canExecuteShortcut('export', 'ArrowLeft', 'ArrowLeft')).toBe(true);
    expect(canExecuteShortcut('export', 'ArrowRight', 'ArrowRight')).toBe(true);
    expect(canExecuteShortcut('export', 'c', 'KeyC')).toBe(true);
    expect(canExecuteShortcut('export', 'r', 'KeyR')).toBe(true);

    // Allowed in full workspace mode
    expect(canExecuteShortcut('workspace', 't', 'KeyT')).toBe(true);
    expect(canExecuteShortcut('workspace', 'o', 'KeyO')).toBe(true);
  });
});

describe('P1-8 & P1-3: XSS Escaping, Enum Whitelists & Provenance Formatting', () => {
  it('escapes HTML special characters including quotes in dynamic IDs', () => {
    const payload = `" onclick="alert('xss')" data-x=<img src=x onerror=1>&`;
    const escaped = escapeHtml(payload);
    expect(escaped).not.toContain('"');
    expect(escaped).not.toContain("'");
    expect(escaped).not.toContain('<');
    expect(escaped).not.toContain('>');
    expect(escaped).toContain('&quot;');
    expect(escaped).toContain('&#39;');
    expect(escaped).toContain('&lt;img');
    expect(escaped).toContain('&amp;');
  });

  it('whitelists branch origin and event category and guards non-finite timestamps', () => {
    expect(sanitizeOrigin('baseline')).toBe('baseline');
    expect(sanitizeOrigin('human')).toBe('human');
    expect(sanitizeOrigin('agent')).toBe('agent');
    expect(sanitizeOrigin('human" onmouseover="evil()')).toBe('human');

    expect(sanitizeEventCategory('alert')).toBe('alert');
    expect(sanitizeEventCategory('force')).toBe('force');
    expect(sanitizeEventCategory('evil"><script>')).toBe('agent');

    expect(formatSafeTime(1.2345)).toBe('1.23');
    expect(formatSafeTime(Number.NaN)).toBe('0.00');
    expect(formatSafeTime(Number.POSITIVE_INFINITY)).toBe('0.00');
    expect(formatSafeTime(-3.5)).toBe('0.00');
  });

  it('formats honest provenance labels', () => {
    expect(formatProvenanceLabel('preview', null)).toBe('Preview');
    expect(formatProvenanceLabel('native', null)).toBe('Preview');
    expect(formatProvenanceLabel('native', '   ')).toBe('Preview');
    expect(formatProvenanceLabel('native', 'linux-x86_64-mj4.2.0')).toBe(
      'Native · linux-x86_64-mj4.2.0'
    );
    expect(
      formatProvenanceLabel('preview', null, { simulatedBlend: true, remainingMs: 140 })
    ).toBe('Preview (Simulated Blend 140ms)');
  });
});
