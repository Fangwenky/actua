import { describe, expect, it } from 'vitest';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_A_INCLINED_PLANE } from '../src/sim/scenes';
import { downsampleFrames, generateStandaloneHtmlSnapshot } from '../src/viewer/exporter';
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

  it('embeds honest Preview / Native provenance badge and escapes XSS strings (P1-3, P1-8)', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;
    const human = SCENE_A_INCLINED_PLANE.initialBranches[1]!;
    const diff = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, human, main);
    const activeFrames = engine.getTrajectory(SCENE_A_INCLINED_PLANE, human);
    const baselineFrames = engine.getTrajectory(SCENE_A_INCLINED_PLANE, main);

    // Offline / missing platformTag -> strictly Preview
    const previewHtml = generateStandaloneHtmlSnapshot({
      scene: SCENE_A_INCLINED_PLANE,
      theme: 'dark',
      authority: 'native',
      platformTag: '',
      activeBranchName: '"><script>alert(1)</script>',
      baselineBranchName: main.name,
      activeFrames,
      baselineFrames,
      diff,
    });
    expect(previewHtml).toContain('data-provenance="Preview"');
    expect(previewHtml).not.toContain('<script>alert(1)</script>');
    expect(previewHtml).toContain('&quot;&gt;&lt;script&gt;alert(1)&lt;/script&gt;');
    expect(previewHtml).not.toMatch(/https?:\/\/cdn\./);

    // Authoritative native with platform_tag -> Native · <platform_tag>
    const nativeHtml = generateStandaloneHtmlSnapshot({
      scene: SCENE_A_INCLINED_PLANE,
      theme: 'light',
      authority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
      activeBranchName: human.name,
      baselineBranchName: main.name,
      activeFrames,
      baselineFrames,
      diff,
    });
    expect(nativeHtml).toContain('data-provenance="Native · linux-x86_64-mj4.2.0"');
    expect(nativeHtml).toContain('data-theme="light"');
  });

  it('handles single-frame, empty, and unequal-length trajectories without NaN (P2)', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;
    const frames = engine.getTrajectory(SCENE_A_INCLINED_PLANE, main);
    const diff = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, main, main);

    expect(downsampleFrames([], 120)).toEqual([]);
    expect(downsampleFrames([frames[0]!], 120)).toHaveLength(1);

    const singleFrameHtml = generateStandaloneHtmlSnapshot({
      scene: SCENE_A_INCLINED_PLANE,
      theme: 'dark',
      activeBranchName: 'single',
      baselineBranchName: 'main',
      activeFrames: [frames[0]!],
      baselineFrames: frames.slice(0, 5),
      diff,
    });
    expect(singleFrameHtml).not.toContain('NaN');
    expect(singleFrameHtml).toContain('getFramePair');
  });

  it('P2-5: uses explicit document.getElementById() with zero implicit global DOM ID references', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;
    const human = SCENE_A_INCLINED_PLANE.initialBranches[1]!;
    const html = generateStandaloneHtmlSnapshot({
      scene: SCENE_A_INCLINED_PLANE,
      theme: 'dark',
      activeBranchName: human.name,
      baselineBranchName: main.name,
      activeFrames: engine.getTrajectory(SCENE_A_INCLINED_PLANE, human),
      baselineFrames: engine.getTrajectory(SCENE_A_INCLINED_PLANE, main),
      diff: engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, human, main),
    });

    const scriptMatch = html.match(/<script>([\s\S]*?)<\/script>/);
    expect(scriptMatch).not.toBeNull();
    const scriptBody = scriptMatch![1]!;

    // Must explicitly fetch all interactive element IDs via document.getElementById
    for (const id of ['c', 'clk', 'fil', 'bPlay', 'bMain', 'bBranch', 'bGhost', 'btnTheme', 'btnReset', 'trk']) {
      expect(scriptBody).toContain(`document.getElementById('${id}')`);
    }
    // Must never rely on implicit window-scoped global ID variables
    expect(scriptBody).not.toMatch(/\bbMain\./);
    expect(scriptBody).not.toMatch(/\bbBranch\./);
    expect(scriptBody).not.toMatch(/\bbGhost\./);
    expect(scriptBody).not.toMatch(/\bbPlay\./);
  });
});
