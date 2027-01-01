/**
 * Crisp inline SVG icon primitives (14px–16px, stroke="currentColor") for Actua Studio v0.2.
 * Eliminates non-standard Unicode glyphs (`⌖`, `📌`, `🔗`, `◧`, `◨`, `⊞`, `👁`, `⟲`, `↺`, `⎇`)
 * that render as tofu boxes (`▯`) on headless Linux Chromium.
 */

export type StudioIconName =
  | 'fit'
  | 'pin'
  | 'link'
  | 'rail-left'
  | 'rail-right'
  | 'reset'
  | 'expand-all'
  | 'eye'
  | 'eye-off'
  | 'camera'
  | 'joint'
  | 'spark'
  | 'branch'
  | 'sun'
  | 'moon'
  | 'play'
  | 'pause'
  | 'step-back'
  | 'step-fwd'
  | 'ghost-on'
  | 'ghost-off'
  | 'check';

const SVG_NS = 'http://www.w3.org/2000/svg';

interface SvgShapeSpec {
  tag: 'path' | 'circle' | 'rect' | 'line' | 'polygon';
  attrs: Record<string, string>;
}

const ICON_SHAPES: Record<StudioIconName, readonly SvgShapeSpec[]> = {
  fit: [
    { tag: 'path', attrs: { d: 'M2.5 5.5V2.5H5.5M10.5 2.5H13.5V5.5M13.5 10.5V13.5H10.5M5.5 13.5H2.5V10.5' } },
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '1.6' } },
  ],
  pin: [
    { tag: 'path', attrs: { d: 'M5.5 2.5H10.5L9.8 6.8L12 9H4L6.2 6.8L5.5 2.5Z' } },
    { tag: 'path', attrs: { d: 'M8 9V14' } },
  ],
  link: [
    { tag: 'path', attrs: { d: 'M6.6 9.4L9.4 6.6' } },
    { tag: 'path', attrs: { d: 'M9 4.2L10.4 2.8A2.6 2.6 0 0 1 14 6.4L12.6 7.8' } },
    { tag: 'path', attrs: { d: 'M7 11.8L5.6 13.2A2.6 2.6 0 0 1 2 9.6L3.4 8.2' } },
  ],
  'rail-left': [
    { tag: 'rect', attrs: { x: '2', y: '2.5', width: '12', height: '11', rx: '1.5' } },
    { tag: 'line', attrs: { x1: '6', y1: '2.5', x2: '6', y2: '13.5' } },
  ],
  'rail-right': [
    { tag: 'rect', attrs: { x: '2', y: '2.5', width: '12', height: '11', rx: '1.5' } },
    { tag: 'line', attrs: { x1: '10', y1: '2.5', x2: '10', y2: '13.5' } },
  ],
  reset: [
    { tag: 'path', attrs: { d: 'M3.5 7.5A4.8 4.8 0 1 1 5.1 11.8' } },
    { tag: 'path', attrs: { d: 'M3.5 3.8V7.6H7.3' } },
  ],
  'expand-all': [
    { tag: 'rect', attrs: { x: '2.5', y: '2.5', width: '11', height: '11', rx: '1.5' } },
    { tag: 'path', attrs: { d: 'M8 5.2V10.8M5.2 8H10.8' } },
  ],
  eye: [
    { tag: 'path', attrs: { d: 'M1.8 8C3.2 5.2 5.4 3.8 8 3.8C10.6 3.8 12.8 5.2 14.2 8C12.8 10.8 10.6 12.2 8 12.2C5.4 12.2 3.2 10.8 1.8 8Z' } },
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '1.9' } },
  ],
  'eye-off': [
    { tag: 'path', attrs: { d: 'M2.2 2.2L13.8 13.8' } },
    { tag: 'path', attrs: { d: 'M6.2 4.1C6.8 3.9 7.4 3.8 8 3.8C10.6 3.8 12.8 5.2 14.2 8C13.6 9.2 12.8 10.1 11.8 10.8' } },
    { tag: 'path', attrs: { d: 'M9.8 11.9C9.2 12.1 8.6 12.2 8 12.2C5.4 12.2 3.2 10.8 1.8 8C2.4 6.8 3.2 5.9 4.2 5.2' } },
  ],
  camera: [
    { tag: 'rect', attrs: { x: '2', y: '4.5', width: '8.5', height: '7', rx: '1.3' } },
    { tag: 'path', attrs: { d: 'M10.5 6.8L14 4.8V11.2L10.5 9.2' } },
  ],
  joint: [
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '2.2' } },
    { tag: 'path', attrs: { d: 'M3.2 8A4.8 4.8 0 0 1 11.2 4.4M12.8 8A4.8 4.8 0 0 1 4.8 11.6' } },
  ],
  spark: [
    { tag: 'path', attrs: { d: 'M8 2L9.6 6.4L14 8L9.6 9.6L8 14L6.4 9.6L2 8L6.4 6.4L8 2Z' } },
  ],
  branch: [
    { tag: 'circle', attrs: { cx: '4.5', cy: '3.5', r: '1.6' } },
    { tag: 'circle', attrs: { cx: '4.5', cy: '12.5', r: '1.6' } },
    { tag: 'circle', attrs: { cx: '11.5', cy: '6.5', r: '1.6' } },
    { tag: 'path', attrs: { d: 'M4.5 5.1V10.9M4.5 10.5C4.5 8 11.5 9.5 11.5 8.1' } },
  ],
  sun: [
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '2.8' } },
    { tag: 'path', attrs: { d: 'M8 1.8V3.2M8 12.8V14.2M1.8 8H3.2M12.8 8H14.2M3.6 3.6L4.6 4.6M11.4 11.4L12.4 12.4M12.4 3.6L11.4 4.6M4.6 11.4L3.6 12.4' } },
  ],
  moon: [
    { tag: 'path', attrs: { d: 'M12.6 9.8A4.8 4.8 0 0 1 6.2 3.4A5 5 0 1 0 12.6 9.8Z' } },
  ],
  play: [
    { tag: 'polygon', attrs: { points: '4.5,3 13,8 4.5,13', fill: 'currentColor', stroke: 'none' } },
  ],
  pause: [
    { tag: 'rect', attrs: { x: '4', y: '3', width: '2.8', height: '10', rx: '0.6', fill: 'currentColor', stroke: 'none' } },
    { tag: 'rect', attrs: { x: '9.2', y: '3', width: '2.8', height: '10', rx: '0.6', fill: 'currentColor', stroke: 'none' } },
  ],
  'step-back': [
    { tag: 'line', attrs: { x1: '3.5', y1: '3.2', x2: '3.5', y2: '12.8' } },
    { tag: 'polygon', attrs: { points: '12.5,3.5 5.8,8 12.5,12.5', fill: 'currentColor', stroke: 'none' } },
  ],
  'step-fwd': [
    { tag: 'line', attrs: { x1: '12.5', y1: '3.2', x2: '12.5', y2: '12.8' } },
    { tag: 'polygon', attrs: { points: '3.5,3.5 10.2,8 3.5,12.5', fill: 'currentColor', stroke: 'none' } },
  ],
  'ghost-on': [
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '5' } },
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '2.2', fill: 'currentColor', stroke: 'none' } },
  ],
  'ghost-off': [
    { tag: 'circle', attrs: { cx: '8', cy: '8', r: '5' } },
  ],
  check: [
    { tag: 'path', attrs: { d: 'M3.2 8.4L6.4 11.6L12.8 4.8' } },
  ],
};

/**
 * Returns a static inline `<svg>` string for static shell markup templates.
 */
export function svgIconMarkup(name: StudioIconName, size = 14): string {
  const shapes = ICON_SHAPES[name];
  const inner = shapes
    .map((s) => {
      const attrs = Object.entries(s.attrs)
        .map(([k, v]) => `${k}="${v}"`)
        .join(' ');
      return `<${s.tag} ${attrs}/>`;
    })
    .join('');
  return `<svg class="ui-icon" width="${size}" height="${size}" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${inner}</svg>`;
}

/**
 * Safely constructs an inline `<svg>` element via DOM APIs (`createElementNS` with
 * fallback to `createElement` for minimal mock Documents in unit tests; zero `innerHTML`).
 */
export function createSvgIcon(doc: Document, name: StudioIconName, size = 14): HTMLElement {
  const makeEl = (tag: string): Element =>
    typeof doc.createElementNS === 'function'
      ? doc.createElementNS(SVG_NS, tag)
      : doc.createElement(tag);

  const svg = makeEl('svg');
  const setAttr = (el: Element, key: string, val: string): void => {
    if (typeof el.setAttribute === 'function') {
      el.setAttribute(key, val);
    }
  };

  setAttr(svg, 'class', 'ui-icon');
  setAttr(svg, 'width', String(size));
  setAttr(svg, 'height', String(size));
  setAttr(svg, 'viewBox', '0 0 16 16');
  setAttr(svg, 'fill', 'none');
  setAttr(svg, 'stroke', 'currentColor');
  setAttr(svg, 'stroke-width', '1.4');
  setAttr(svg, 'stroke-linecap', 'round');
  setAttr(svg, 'stroke-linejoin', 'round');
  setAttr(svg, 'aria-hidden', 'true');

  for (const shape of ICON_SHAPES[name]) {
    const child = makeEl(shape.tag);
    for (const [k, v] of Object.entries(shape.attrs)) {
      setAttr(child, k, v);
    }
    svg.appendChild(child);
  }
  return svg as unknown as HTMLElement;
}

/**
 * Replaces a button's children safely using DOM APIs with an inline SVG icon and optional label.
 */
export function setButtonIconAndLabel(
  btn: HTMLElement,
  icon: StudioIconName,
  label?: string,
  size = 14,
  doc?: Document
): void {
  const resolvedDoc = doc ?? btn.ownerDocument ?? (typeof document !== 'undefined' ? document : null);
  btn.textContent = '';
  if (!resolvedDoc) {
    if (label) btn.textContent = label;
    return;
  }
  btn.appendChild(createSvgIcon(resolvedDoc, icon, size));
  if (label !== undefined && label.length > 0) {
    const span = resolvedDoc.createElement('span');
    span.textContent = label;
    btn.appendChild(span);
  }
}
