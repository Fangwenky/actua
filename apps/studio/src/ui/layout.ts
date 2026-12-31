import { StudioMode } from '../protocol/types';

export interface ResponsiveLayoutSpec {
  mode: StudioMode;
  topbarHeightPx: number;
  leftWidthPx: number;
  rightWidthPx: number;
  timelineHeightPx: number;
  defaultLeftCollapsed: boolean;
  defaultRightCollapsed: boolean;
  viewportWidthPx: number;
  viewportHeightPx: number;
  viewportAreaRatio: number;
}

/**
 * Computes responsive workspace dimensions ensuring the central 3D viewport
 * strictly occupies >= 60% of the total window area at 1440x900, 1280x800,
 * and 1920x1080 across Modes A, B, and C (docs/design/actua-ui-ux-spec.md Section 0 & 2).
 *
 * In Mode C, Joint & Grasp Telemetry docks inside the existing right rail and
 * Robot Camera PiP floats over the WebGL viewport canvas without reducing viewport bounds.
 */
export function computeResponsiveWorkspaceLayout(
  windowWidth: number,
  windowHeight: number,
  mode: StudioMode = 'A'
): ResponsiveLayoutSpec {
  const w = Math.max(320, Math.floor(windowWidth));
  const h = Math.max(320, Math.floor(windowHeight));
  const topbarHeightPx = 40;

  let leftWidthPx = 252;
  let rightWidthPx = 292;
  let timelineHeightPx = 128;
  let defaultLeftCollapsed = false;
  let defaultRightCollapsed = false;

  if (w <= 1120) {
    leftWidthPx = 220;
    rightWidthPx = 248;
    timelineHeightPx = 118;
    defaultLeftCollapsed = true;
    defaultRightCollapsed = true;
  } else if (w <= 1440) {
    leftWidthPx = 224;
    rightWidthPx = 264;
    timelineHeightPx = 132;
    if (mode === 'C') {
      // Mode C prioritizes the right rail (Joint & Grasp Telemetry + Sparklines)
      // while collapsing the secondary left rail so viewport area stays strictly >= 60%.
      defaultLeftCollapsed = true;
      defaultRightCollapsed = false;
    } else {
      defaultLeftCollapsed = false;
      defaultRightCollapsed = true; // Secondary rail collapsed by default so 1440x900 viewport >= 60%
    }
  }

  const effectiveLeft = defaultLeftCollapsed ? 0 : leftWidthPx;
  const effectiveRight = defaultRightCollapsed ? 0 : rightWidthPx;
  const viewportWidthPx = Math.max(0, w - effectiveLeft - effectiveRight);
  const viewportHeightPx = Math.max(0, h - topbarHeightPx - timelineHeightPx);
  const viewportAreaRatio = (viewportWidthPx * viewportHeightPx) / (w * h);

  return {
    mode,
    topbarHeightPx,
    leftWidthPx,
    rightWidthPx,
    timelineHeightPx,
    defaultLeftCollapsed,
    defaultRightCollapsed,
    viewportWidthPx,
    viewportHeightPx,
    viewportAreaRatio,
  };
}
