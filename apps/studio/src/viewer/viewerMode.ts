import { SceneId, StudioMode } from '../protocol/types';
import { StudioTheme } from '../ui/theme';

export interface ParsedViewerConfig {
  isStandalone: boolean;
  theme: StudioTheme | null;
  mode: StudioMode | null;
  sceneId: SceneId | null;
  branchId: string | null;
  ghost: boolean | null;
  wsUrl: string | null;
}

const SCENE_ALIASES: Record<string, SceneId> = {
  a: 'scene_a_inclined_plane',
  scene_a: 'scene_a_inclined_plane',
  scene_a_inclined_plane: 'scene_a_inclined_plane',
  inclined_plane: 'scene_a_inclined_plane',
  b: 'scene_b_bracket_drop',
  scene_b: 'scene_b_bracket_drop',
  scene_b_bracket_drop: 'scene_b_bracket_drop',
  bracket_drop: 'scene_b_bracket_drop',
  c: 'scene_c_tabletop_grasp',
  scene_c: 'scene_c_tabletop_grasp',
  scene_c_tabletop_grasp: 'scene_c_tabletop_grasp',
  tabletop_grasp: 'scene_c_tabletop_grasp',
};

/**
 * Parses URL search parameters for Standalone Viewer Mode and deep-linking.
 * Supports:
 * - ?mode=viewer | ?standalone=1 | ?standalone=true | ?view=export | ?view=viewer
 * - ?scene=A|B|C|scene_a_inclined_plane|scene_b_bracket_drop|scene_c_tabletop_grasp
 * - ?theme=dark|light
 * - ?branch=<branch_id>
 * - ?ghost=1|0
 * - ?ws=ws://host:port/ws/studio
 */
export function parseViewerConfig(search: string): ParsedViewerConfig {
  const params = new URLSearchParams(search.startsWith('?') ? search.slice(1) : search);

  const modeRaw = (params.get('mode') ?? '').trim().toLowerCase();
  const standaloneRaw = (params.get('standalone') ?? '').trim().toLowerCase();
  const viewRaw = (params.get('view') ?? '').trim().toLowerCase();

  const isStandalone =
    modeRaw === 'viewer' ||
    standaloneRaw === '1' ||
    standaloneRaw === 'true' ||
    viewRaw === 'export' ||
    viewRaw === 'viewer';

  const themeRaw = (params.get('theme') ?? '').trim().toLowerCase();
  const theme: StudioTheme | null =
    themeRaw === 'dark' || themeRaw === 'light' ? themeRaw : null;

  const sceneRaw = (params.get('scene') ?? '').trim().toLowerCase();
  let sceneId: SceneId | null = SCENE_ALIASES[sceneRaw] ?? null;

  let mode: StudioMode | null = null;
  if (modeRaw === 'a' || modeRaw === 'b' || modeRaw === 'c') {
    mode = modeRaw.toUpperCase() as StudioMode;
  } else if (sceneId === 'scene_a_inclined_plane') {
    mode = 'A';
  } else if (sceneId === 'scene_b_bracket_drop') {
    mode = 'B';
  } else if (sceneId === 'scene_c_tabletop_grasp') {
    mode = 'C';
  }

  if (!sceneId && mode) {
    sceneId =
      mode === 'A'
        ? 'scene_a_inclined_plane'
        : mode === 'B'
          ? 'scene_b_bracket_drop'
          : 'scene_c_tabletop_grasp';
  }

  const branchRaw = (params.get('branch') ?? '').trim();
  const branchId = branchRaw.length > 0 ? branchRaw : null;

  const ghostRaw = (params.get('ghost') ?? '').trim().toLowerCase();
  const ghost =
    ghostRaw === '1' || ghostRaw === 'true'
      ? true
      : ghostRaw === '0' || ghostRaw === 'false'
        ? false
        : null;

  const wsRaw = (params.get('ws') ?? '').trim();
  const wsUrl = wsRaw.startsWith('ws://') || wsRaw.startsWith('wss://') ? wsRaw : null;

  return {
    isStandalone,
    theme,
    mode,
    sceneId,
    branchId,
    ghost,
    wsUrl,
  };
}

export function buildViewerShareUrl(
  baseHref: string,
  opts: {
    sceneId: SceneId;
    branchId: string;
    theme: StudioTheme;
    ghost: boolean;
  }
): string {
  const url = new URL(baseHref);
  url.searchParams.set('mode', 'viewer');
  url.searchParams.set('scene', opts.sceneId);
  url.searchParams.set('branch', opts.branchId);
  url.searchParams.set('theme', opts.theme);
  url.searchParams.set('ghost', opts.ghost ? '1' : '0');
  return url.toString();
}
