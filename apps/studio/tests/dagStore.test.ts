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

  it('P2-3: never evicts a branch still referenced as parent_id when exceeding max lane cap', () => {
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    // Create a chain of child forks: main -> f1 -> f2 -> f3 -> f4 -> f5
    store.revertToMain();
    store.setCurrentTime(0.4);
    const f1 = store.forkBranch({ prefix: 'c1', origin: 'human' });
    store.setCurrentTime(0.8);
    const f2 = store.forkBranch({ prefix: 'c2', origin: 'human' });
    store.setCurrentTime(1.2);
    const f3 = store.forkBranch({ prefix: 'c3', origin: 'human' });
    store.setCurrentTime(1.6);
    const f4 = store.forkBranch({ prefix: 'c4', origin: 'human' });
    store.setCurrentTime(2.0);
    const f5 = store.forkBranch({ prefix: 'c5', origin: 'human' });

    const branches = store.getState().branches;
    const ids = new Set(branches.map((b) => b.id));

    // Zero dangling parent_id references allowed in DAG
    for (const br of branches) {
      if (br.parent_id !== null) {
        expect(ids.has(br.parent_id)).toBe(true);
      }
    }
    // Active ancestor chain must remain intact
    expect(ids.has('main')).toBe(true);
    expect(ids.has(f1.id)).toBe(true);
    expect(ids.has(f2.id)).toBe(true);
    expect(ids.has(f3.id)).toBe(true);
    expect(ids.has(f4.id)).toBe(true);
    expect(ids.has(f5.id)).toBe(true);

    // Leaf branches (b_human_low_mu, b_agent_sweep) were safely evicted first
    expect(ids.has('b_human_low_mu')).toBe(false);
    expect(ids.has('b_agent_sweep')).toBe(false);
  });

  it('P2-7: ignores NaN, Infinity, and -Infinity in setCurrentTime() and stepBy()', () => {
    const store = new TimelineDAGStore(SCENE_A_INCLINED_PLANE);
    store.setCurrentTime(1.75);
    expect(store.getState().current_time_s).toBeCloseTo(1.75, 5);

    store.setCurrentTime(Number.NaN);
    expect(store.getState().current_time_s).toBeCloseTo(1.75, 5);

    store.setCurrentTime(Number.POSITIVE_INFINITY);
    expect(store.getState().current_time_s).toBeCloseTo(1.75, 5);

    store.setCurrentTime(Number.NEGATIVE_INFINITY);
    expect(store.getState().current_time_s).toBeCloseTo(1.75, 5);

    expect(store.stepBy(Number.NaN)).toBeCloseTo(1.75, 5);
    expect(store.stepBy(Number.POSITIVE_INFINITY)).toBeCloseTo(1.75, 5);
  });
});
