import { describe, expect, it } from 'vitest';
import { SCENE_A_INCLINED_PLANE, SCENE_B_BRACKET_DROP } from '../src/sim/scenes';
import { TimelineDAGStore } from '../src/timeline/dagStore';

describe('TimelineDAGStore (Event-Sourced Branching)', () => {
  it('initializes Scene A with baseline, human, and agent branches', () => {
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    const state = store.getState();

    expect(state.branches.length).toBe(3);
    expect(state.branches.map((b) => b.origin)).toEqual(['baseline', 'human', 'agent']);
    expect(store.getActiveBranch().id).toBe('b_human_low_mu');
    expect(store.getBaselineBranch().id).toBe('main');
  });

  it('forks manually, switches branches, and reverts safely to main without deleting history', () => {
    const store = new TimelineDAGStore(SCENE_B_BRACKET_DROP);
    store.setCurrentTime(1.25);

    const forked = store.forkBranch({
      prefix: 'manual',
      origin: 'human',
      markerKind: 'param',
      markerLabel: 'Checkpoint',
    });

    expect(forked.name).toBe('branch/manual@1.25s');
    expect(store.getActiveBranch().id).toBe(forked.id);
    expect(forked.markers[0]?.kind).toBe('param');

    store.revertToMain();
    expect(store.getActiveBranch().id).toBe('main');
    expect(store.getState().branches.some((b) => b.id === forked.id)).toBe(true);
  });

  it('debounces parameter scrubbing into a single branch transaction when starting from main', () => {
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    store.revertToMain();
    store.setCurrentTime(0.8);
    const initialCount = store.getState().branches.length;

    // Continuous slider drag updates should create only ONE derived branch
    const b1 = store.updateParamPreview('friction', 0.22);
    const b2 = store.updateParamPreview('friction', 0.19);
    const b3 = store.updateParamPreview('friction', 0.15);

    expect(b1.id).toBe(b2.id);
    expect(b2.id).toBe(b3.id);
    expect(store.getState().branches.length).toBe(initialCount + 1);
    expect(b3.params.friction).toBeCloseTo(0.15, 5);

    const committed = store.commitParamChange('friction', 0.25, 0.15);
    expect(committed.id).toBe(b1.id);
    expect(committed.markers.some((m) => m.kind === 'param')).toBe(true);
    expect(store.getState().events.at(-1)?.kind).toBe('set_param');
  });

  it('records human impulse perturbations and 200ms takeover spans on derived branches', () => {
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    store.revertToMain();
    store.setCurrentTime(1.1);

    const br = store.recordPerturbation({
      kind: 'apply_impulse',
      entity: 'slider',
      impulseNs: [0.6, 0, 0.1],
      title: 'Test Impulse',
      description: 'Unit test impulse',
    });

    expect(br.id).not.toBe('main');
    expect(br.perturbations.at(-1)?.kind).toBe('apply_impulse');
    expect(br.markers.at(-1)?.kind).toBe('impulse');

    const withTakeover = store.recordTakeoverSpan(1.5, 2.3, 200);
    expect(withTakeover.takeover_spans).toHaveLength(1);
    expect(withTakeover.takeover_spans[0]?.handoff_blend_ms).toBe(200);
    expect(store.getState().events.at(-1)?.payload?.reset_action_chunk).toBe(true);
  });
});
