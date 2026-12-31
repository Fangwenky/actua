import { AuthoritySource, EventCategory, TimelineBranch } from '../protocol/types';

/**
 * Escapes all HTML special characters including single & double quotes
 * to prevent DOM XSS in both element text and attribute contexts.
 */
export function escapeHtml(raw: unknown): string {
  const str = typeof raw === 'string' ? raw : String(raw ?? '');
  return str
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

export function sanitizeOrigin(origin: unknown): TimelineBranch['origin'] {
  if (origin === 'baseline' || origin === 'human' || origin === 'agent') {
    return origin;
  }
  return 'human';
}

export function sanitizeEventCategory(category: unknown): EventCategory {
  if (category === 'agent' || category === 'human' || category === 'force' || category === 'alert') {
    return category;
  }
  return 'agent';
}

export function formatSafeTime(t_s: unknown, digits = 2): string {
  if (typeof t_s !== 'number' || !Number.isFinite(t_s)) {
    return (0).toFixed(digits);
  }
  return Math.max(0, t_s).toFixed(digits);
}

/**
 * Honest provenance label (Risk R1):
 * Only displays 'Native · <platform_tag>' when authority === 'native' AND
 * a non-empty platform_tag from the authoritative server is present.
 */
export function formatProvenanceLabel(
  authority: AuthoritySource,
  platformTag?: string | null,
  options?: { simulatedBlend?: boolean; remainingMs?: number }
): string {
  const cleanTag =
    typeof platformTag === 'string' && platformTag.trim().length > 0 ? platformTag.trim() : null;

  if (options?.simulatedBlend) {
    const msPart =
      typeof options.remainingMs === 'number' && options.remainingMs > 0
        ? ` ${Math.round(options.remainingMs)}ms`
        : '';
    return `Preview (Simulated Blend${msPart})`;
  }

  if (authority === 'native' && cleanTag !== null) {
    return `Native · ${cleanTag}`;
  }
  return 'Preview';
}

const WRITE_SHORTCUT_KEYS = new Set([
  'v',
  'g',
  'f',
  'o',
  'm',
  't',
  'w',
  'a',
  's',
  'd',
  'q',
  'e',
  '[',
  ']',
]);
const DRAG_IK_KEYS = new Set(['w', 'a', 's', 'd', 'q', 'e']);
const READONLY_SHORTCUT_KEYS = new Set(['c', 'r', 'arrowleft', 'arrowright']);

export interface ShortcutModifierState {
  ctrlKey?: boolean;
  metaKey?: boolean;
  altKey?: boolean;
}

/**
 * Returns true if any browser/OS command modifier key (Ctrl, Meta/Cmd, Alt) is held,
 * preventing Studio shortcuts from hijacking system combos like Ctrl+S, Cmd+W, or Ctrl+C.
 */
export function hasSystemShortcutModifier(mods?: ShortcutModifierState): boolean {
  return Boolean(mods && (mods.ctrlKey || mods.metaKey || mods.altKey));
}

/**
 * Enforces read-only guard in Standalone Viewer Mode (viewMode === 'export').
 * Blocks all editing/perturbation/takeover/Drag-IK shortcuts (v/g/f/o/m/t/Shift+T/wasdqe/[/]).
 * Permits read-only playback (Space), frame step (ArrowLeft/ArrowRight), Ghost (C), and camera reset (R).
 * Always yields to OS/browser modifier combos (Ctrl/Meta/Alt).
 */
export function canExecuteShortcut(
  viewMode: 'workspace' | 'export',
  key: string,
  code: string,
  mods?: ShortcutModifierState
): boolean {
  if (hasSystemShortcutModifier(mods)) return false;
  const lower = key.toLowerCase();
  if (viewMode === 'workspace') return true;
  if (code === 'Space') return true;
  if (READONLY_SHORTCUT_KEYS.has(lower)) return true;
  if (WRITE_SHORTCUT_KEYS.has(lower)) return false;
  return false;
}

/**
 * Enforces strict read-only guard for 6-DoF Drag-IK keyboard shortcuts (WASDQE + Space gripper toggle).
 * Always returns false in Standalone Viewer Mode (`viewMode === 'export'`), outside HUMAN_TAKEOVER,
 * or when OS/browser modifier keys (Ctrl/Meta/Alt) are held.
 */
export function canExecuteDragIkShortcut(
  viewMode: 'workspace' | 'export',
  takeoverActive: boolean,
  key: string,
  code: string,
  mods?: ShortcutModifierState
): boolean {
  if (hasSystemShortcutModifier(mods)) return false;
  if (viewMode !== 'workspace' || !takeoverActive) return false;
  if (code === 'Space') return true;
  return DRAG_IK_KEYS.has(key.toLowerCase());
}

/**
 * General read-only write-action guard for buttons, Gizmos, Gamepad IK, Diff send, and dataset exports.
 */
export function canExecuteWriteAction(viewMode: 'workspace' | 'export'): boolean {
  return viewMode === 'workspace';
}
