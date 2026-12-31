export interface ResponsiveLayoutSpec {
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
 * and 1920x1080 (docs/design/actua-ui-ux-spec.md Section 0 & Section 2).
 */
export function computeResponsiveWorkspaceLayout(
  windowWidth: number,
  windowHeight: number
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
    defaultLeftCollapsed = false;
    defaultRightCollapsed = true; // Secondary rail collapsed by default so 1440x900 viewport >= 60%
  }

  const effectiveLeft = defaultLeftCollapsed ? 0 : leftWidthPx;
  const effectiveRight = defaultRightCollapsed ? 0 : rightWidthPx;
  const viewportWidthPx = Math.max(0, w - effectiveLeft - effectiveRight);
  const viewportHeightPx = Math.max(0, h - topbarHeightPx - timelineHeightPx);
  const viewportAreaRatio = (viewportWidthPx * viewportHeightPx) / (w * h);

  return {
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
