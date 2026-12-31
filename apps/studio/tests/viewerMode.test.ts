import { describe, expect, it } from 'vitest';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_A_INCLINED_PLANE } from '../src/sim/scenes';
import { generateStandaloneHtmlSnapshot } from '../src/viewer/exporter';
import { buildViewerShareUrl, parseViewerConfig } from '../src/viewer/viewerMode';

describe('Standalone Viewer Mode URL Parsing & Export', () => {
  it('detects standalone viewer flags from ?mode=viewer, ?standalone=1, and ?view=export', () => {
    expect(parseViewerConfig('?mode=viewer').isStandalone).toBe(true);
    expect(parseViewerConfig('?standalone=1').isStandalone).toBe(true);
    expect(parseViewerConfig('?standalone=true').isStandalone).toBe(true);
    expect(parseViewerConfig('?view=export').isStandalone).toBe(true);
    expect(parseViewerConfig('').isStandalone).toBe(false);
  });

  it('parses scene, theme, branch, ghost, and safe ws URL parameters', () => {
    const cfg = parseViewerConfig(
      '?mode=viewer&scene=B&theme=light&branch=b_human_nudge&ghost=0&ws=ws://127.0.0.1:7310/ws/studio'
    );
    expect(cfg.isStandalone).toBe(true);
    expect(cfg.sceneId).toBe('scene_b_bracket_drop');
    expect(cfg.mode).toBe('B');
    expect(cfg.theme).toBe('light');
    expect(cfg.branchId).toBe('b_human_nudge');
    expect(cfg.ghost).toBe(false);
    expect(cfg.wsUrl).toBe('ws://127.0.0.1:7310/ws/studio');

    // Rejects non-ws schemes
    expect(parseViewerConfig('?ws=http://evil.example').wsUrl).toBeNull();
  });

  it('builds shareable standalone URLs that round-trip through parseViewerConfig', () => {
    const url = buildViewerShareUrl('http://localhost:5173/', {
      sceneId: 'scene_a_inclined_plane',
      branchId: 'b_human_low_mu',
      theme: 'dark',
      ghost: true,
    });
    const parsed = parseViewerConfig(new URL(url).search);
    expect(parsed.isStandalone).toBe(true);
    expect(parsed.sceneId).toBe('scene_a_inclined_plane');
    expect(parsed.branchId).toBe('b_human_low_mu');
    expect(parsed.theme).toBe('dark');
    expect(parsed.ghost).toBe(true);
  });

  it('generates a zero-dependency self-contained interactive HTML snapshot', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;
    const human = SCENE_A_INCLINED_PLANE.initialBranches[1]!;
    const diff = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, human, main);

    const html = generateStandaloneHtmlSnapshot({
      scene: SCENE_A_INCLINED_PLANE,
      theme: 'dark',
      activeBranchName: human.name,
      baselineBranchName: main.name,
      activeFrames: engine.getTrajectory(SCENE_A_INCLINED_PLANE, human),
      baselineFrames: engine.getTrajectory(SCENE_A_INCLINED_PLANE, main),
      diff,
    });

    expect(html).toContain('<!DOCTYPE html>');
    expect(html).toContain('data-theme="dark"');
    expect(html).toContain('Actua Standalone Interactive Replay');
    expect(html).toContain('Main Baseline');
    expect(html).toContain('Overlay Ghost');
    expect(html).not.toMatch(/https?:\/\/cdn\./);
  });
});
