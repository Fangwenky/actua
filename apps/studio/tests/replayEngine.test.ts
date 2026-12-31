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

  it('P2-1: applies forked branch parameters strictly from fork_step onward with exact 0.0 pre-fork error', () => {
    const engine = new OfflineReplayEngine();

    for (const scene of [SCENE_A_INCLINED_PLANE, SCENE_B_BRACKET_DROP, SCENE_C_TABLETOP_GRASP]) {
      const main = scene.initialBranches[0]!;
      const forked = scene.initialBranches[1]!;
      expect(forked.fork_step).toBeGreaterThan(0);

      const mainFrames = engine.getTrajectory(scene, main, scene.initialBranches);
      const forkedFrames = engine.getTrajectory(scene, forked, scene.initialBranches);
      const primary = scene.primaryDynamicEntity;

      // Every single step strictly before fork_step must have ZERO displacement error
      for (let step = 0; step < forked.fork_step; step++) {
        const mb = mainFrames[step]!.bodies.find((b) => b.entity === primary)!;
        const fb = forkedFrames[step]!.bodies.find((b) => b.entity === primary)!;
        const disp = Math.hypot(
          fb.pos[0] - mb.pos[0],
          fb.pos[1] - mb.pos[1],
          fb.pos[2] - mb.pos[2]
        );
        expect(disp).toBe(0);
      }

      // After fork_step, the modified parameters/perturbations diverge from main
      const postDiff = engine.computeBranchDiff(scene, forked, main, scene.initialBranches);
      expect(postDiff.maxDisplacementCm).toBeGreaterThan(2);
    }
  });

  it('P2-2: supports Scene C takeover_spans with synchronized control state, slip clearing, and joint/policy telemetry', () => {
    const engine = new OfflineReplayEngine();
    const pushed = SCENE_C_TABLETOP_GRASP.initialBranches[1]!;
    expect(pushed.takeover_spans.length).toBeGreaterThan(0);
    const span = pushed.takeover_spans[0]!;

    // Before takeover (during slip window): slip detected and EE tracking error elevated
    const preTakeover = engine.sampleAt(SCENE_C_TABLETOP_GRASP, pushed, 2.05);
    expect(preTakeover.jointTelemetry?.grasp_slip_detected).toBe(true);
    expect(preTakeover.jointTelemetry!.ee_pos_err_m).toBeGreaterThan(0.025);

    // Inside takeover span: HUMAN_TAKEOVER cue active, slip cleared, EE error minimized
    const midTakeover = engine.sampleAt(
      SCENE_C_TABLETOP_GRASP,
      pushed,
      (span.start_s + span.end_s) / 2
    );
    expect(midTakeover.replayControlState).toBe('HUMAN_TAKEOVER');
    expect(midTakeover.jointTelemetry?.grasp_slip_detected).toBe(false);
    expect(midTakeover.jointTelemetry!.ee_pos_err_m).toBeLessThan(0.01);
    expect(midTakeover.jointTelemetry?.joints.length).toBe(6);
    expect(midTakeover.policyStatus?.clock_mode).toBe('paced');

    // Immediately after takeover end within 200ms blend window: HANDOFF_BLENDING active
    const duringBlend = engine.sampleAt(SCENE_C_TABLETOP_GRASP, pushed, span.end_s + 0.08);
    expect(duringBlend.replayControlState).toBe('HANDOFF_BLENDING');
    expect(duringBlend.policyStatus?.action_chunk_idx).toBe(0);
    expect(duringBlend.policyStatus?.reset_action_chunk_count).toBeGreaterThanOrEqual(1);
  });
});
