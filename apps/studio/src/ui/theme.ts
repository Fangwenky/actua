export type StudioTheme = 'dark' | 'light';

const STORAGE_KEY = 'actua.studio.theme';
const cssTokenCache = new Map<string, string>();

export function invalidateCssTokenCache(): void {
  cssTokenCache.clear();
}

/**
 * Reads a CSS custom property with theme-scoped caching so 60Hz canvas/WebGL
 * render loops avoid repeated getComputedStyle() layout queries.
 */
export function readCssToken(name: string, fallback = '#06B6D4'): string {
  const cached = cssTokenCache.get(name);
  if (cached !== undefined) return cached || fallback;

  if (typeof document === 'undefined' || typeof getComputedStyle === 'undefined') {
    return fallback;
  }
  const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  cssTokenCache.set(name, value);
  return value || fallback;
}

export class ThemeManager {
  private theme: StudioTheme;
  private listeners = new Set<(theme: StudioTheme) => void>();

  constructor(initialTheme?: StudioTheme) {
    const docTheme =
      typeof document !== 'undefined' ? document.documentElement.dataset.theme : undefined;
    if (initialTheme === 'dark' || initialTheme === 'light') {
      this.theme = initialTheme;
    } else if (docTheme === 'dark' || docTheme === 'light') {
      this.theme = docTheme;
    } else {
      this.theme = 'dark';
    }
    this.applyToDom();
  }

  getTheme(): StudioTheme {
    return this.theme;
  }

  setTheme(next: StudioTheme, persist = true): void {
    if (next === this.theme) {
      this.applyToDom();
      return;
    }
    this.theme = next;
    this.applyToDom();
    if (persist && typeof window !== 'undefined') {
      try {
        window.localStorage.setItem(STORAGE_KEY, next);
      } catch {
        // ignore storage restrictions
      }
    }
    for (const fn of this.listeners) fn(next);
  }

  toggle(): StudioTheme {
    const next: StudioTheme = this.theme === 'dark' ? 'light' : 'dark';
    this.setTheme(next, true);
    return next;
  }

  subscribe(fn: (theme: StudioTheme) => void): () => void {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  private applyToDom(): void {
    invalidateCssTokenCache();
    if (typeof document !== 'undefined') {
      document.documentElement.dataset.theme = this.theme;
    }
  }
}
