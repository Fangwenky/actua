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

const WRITE_SHORTCUT_KEYS = new Set(['v', 'g', 'f', 'o', 'm', 't', '[', ']']);
const READONLY_SHORTCUT_KEYS = new Set(['c', 'r', 'arrowleft', 'arrowright']);

/**
 * Enforces read-only guard in Standalone Viewer Mode (viewMode === 'export').
 * Blocks all editing/perturbation/takeover shortcuts (v/g/f/o/m/t/Shift+T/[/]).
 */
export function canExecuteShortcut(
  viewMode: 'workspace' | 'export',
  key: string,
  code: string
): boolean {
  const lower = key.toLowerCase();
  if (viewMode === 'workspace') return true;
  if (code === 'Space') return true;
  if (READONLY_SHORTCUT_KEYS.has(lower)) return true;
  if (WRITE_SHORTCUT_KEYS.has(lower)) return false;
  return false;
}
