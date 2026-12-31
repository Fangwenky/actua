import { describe, expect, it } from 'vitest';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import {
  SCENE_A_INCLINED_PLANE,
  SCENE_B_BRACKET_DROP,
  SCENE_C_TABLETOP_GRASP,
} from '../src/sim/scenes';

describe('OfflineReplayEngine (Deterministic Physics & Multi-Branch Diff)', () => {
  it('produces bit-exact identical trajectories for Scene A across repeated runs', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;

    const run1 = engine.getTrajectory(SCENE_A_INCLINED_PLANE, main);
    engine.clearCache();
    const run2 = engine.getTrajectory(SCENE_A_INCLINED_PLANE, main);

    expect(run1.length).toBe(run2.length);
    for (let i = 0; i < run1.length; i += 25) {
      expect(run1[i]!.bodies[0]!.pos).toEqual(run2[i]!.bodies[0]!.pos);
      expect(run1[i]!.telemetry.contact_force_n).toBe(run2[i]!.telemetry.contact_force_n);
    }
  });

  it('recomputes Scene A physics when parameters deviate and restores baseline upon reset', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_A_INCLINED_PLANE.initialBranches[0]!;
    const lowMuHuman = SCENE_A_INCLINED_PLANE.initialBranches[1]!;
    const agentDamp = SCENE_A_INCLINED_PLANE.initialBranches[2]!;

    const diffHuman = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, lowMuHuman, main);
    expect(diffHuman.maxDisplacementCm).toBeGreaterThan(5);
    expect(diffHuman.paramDeltas.some((d) => d.key === 'friction')).toBe(true);

    const diffAgent = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, agentDamp, main);
    expect(diffAgent.peakContactBranchN).toBeLessThan(diffAgent.peakContactBaselineN);

    // Resetting parameters back to main yields zero diff
    const resetBranch = { ...agentDamp, id: 'reset_test', params: { ...main.params }, perturbations: [] };
    const resetDiff = engine.computeBranchDiff(SCENE_A_INCLINED_PLANE, resetBranch, main);
    expect(resetDiff.maxDisplacementCm).toBe(0);
    expect(resetDiff.peakContactDeltaN).toBe(0);
  });

  it('simulates Scene B L-Bracket drop impact, CoM stability margin, and multi-branch divergence', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_B_BRACKET_DROP.initialBranches[0]!;
    const humanNudge = SCENE_B_BRACKET_DROP.initialBranches[1]!;
    const agentSafe = SCENE_B_BRACKET_DROP.initialBranches[2]!;

    const atRelease = engine.sampleAt(SCENE_B_BRACKET_DROP, main, 0.0);
    const atFall = engine.sampleAt(SCENE_B_BRACKET_DROP, main, 0.35);
    const bracketReleaseY = atRelease.bodies.find((b) => b.entity === 'bracket')!.pos[1];
    const bracketFallY = atFall.bodies.find((b) => b.entity === 'bracket')!.pos[1];
    expect(bracketFallY).toBeLessThan(bracketReleaseY - 0.3);

    const nudgeDiff = engine.computeBranchDiff(SCENE_B_BRACKET_DROP, humanNudge, main);
    expect(nudgeDiff.maxDisplacementCm).toBeGreaterThan(3);

    const safeDiff = engine.computeBranchDiff(SCENE_B_BRACKET_DROP, agentSafe, main);
    expect(safeDiff.peakContactBranchN).toBeLessThan(safeDiff.peakContactBaselineN);
  });

  it('computes Scene C mug displacement diff under human push perturbation', () => {
    const engine = new OfflineReplayEngine();
    const main = SCENE_C_TABLETOP_GRASP.initialBranches[0]!;
    const pushed = SCENE_C_TABLETOP_GRASP.initialBranches[1]!;

    const diff = engine.computeBranchDiff(SCENE_C_TABLETOP_GRASP, pushed, main);
    expect(diff.maxDisplacementCm).toBeGreaterThan(5);
  });
});
