import {
  ActorKind,
  DEFAULT_HANDOFF_BLEND_MS,
  EventCategory,
  PerturbationOp,
  SimEventRecord,
  TimelineBranch,
  TimelineDAGState,
  TimelineMarkerKind,
  Vec3,
} from '../protocol/types';
import { SceneDefinition } from '../sim/types';

function cloneBranch(branch: TimelineBranch): TimelineBranch {
  return {
    ...branch,
    params: { ...branch.params },
    perturbations: branch.perturbations.map((p) => ({
      ...p,
      delta_pos: p.delta_pos ? ([...p.delta_pos] as Vec3) : undefined,
      impulse_ns: p.impulse_ns ? ([...p.impulse_ns] as Vec3) : undefined,
    })),
    takeover_spans: branch.takeover_spans.map((s) => ({ ...s })),
    markers: branch.markers.map((m) => ({ ...m })),
  };
}

/**
 * Event-Sourced Timeline DAG Store.
 *
 * Manages immutable-style snapshots of branches, markers, parameter patch
 * transactions (with auto-branching when editing from `main`), human/agent
 * events, and takeover spans.
 */
export class TimelineDAGStore {
  private state: TimelineDAGState;
  private listeners = new Set<(state: TimelineDAGState) => void>();
  private branchCounter = 1;
  private eventCounter = 100;
  private paramTransactionBranchId: string | null = null;
  private paramTransactionTimeS = -1;

  constructor(scene: SceneDefinition) {
    this.state = this.createInitialState(scene);
  }

  private createInitialState(scene: SceneDefinition): TimelineDAGState {
    const branches = scene.initialBranches.map(cloneBranch);
    const events = scene.initialEvents.map((e) => ({ ...e }));
    this.branchCounter = branches.length + 1;
    this.paramTransactionBranchId = null;
    this.paramTransactionTimeS = -1;
    return {
      branches,
      events,
      active_branch_id: scene.initialActiveBranchId,
      compare_branch_id: 'main',
      current_time_s: 0.9,
      duration_s: scene.duration_s,
      dt_s: scene.dt_s,
    };
  }

  loadScene(scene: SceneDefinition): void {
    this.state = this.createInitialState(scene);
    this.emit();
  }

  getState(): TimelineDAGState {
    return this.state;
  }

  subscribe(fn: (state: TimelineDAGState) => void): () => void {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  getActiveBranch(): TimelineBranch {
    return (
      this.state.branches.find((b) => b.id === this.state.active_branch_id) ??
      this.state.branches[0]!
    );
  }

  getBaselineBranch(): TimelineBranch {
    const compareId = this.state.compare_branch_id ?? 'main';
    return (
      this.state.branches.find((b) => b.id === compareId) ??
      this.state.branches[0]!
    );
  }

  getCurrentStep(): number {
    return Math.round(this.state.current_time_s / this.state.dt_s);
  }

  setCurrentTime(t_s: number): void {
    if (!Number.isFinite(t_s)) return;
    const clamped = Math.max(0, Math.min(this.state.duration_s, t_s));
    this.state = {
      ...this.state,
      current_time_s: clamped,
    };
  }

  syncTiming(dt_s: number, duration_s?: number): void {
    const nextDt = Number.isFinite(dt_s) && dt_s > 0 ? dt_s : this.state.dt_s;
    const nextDur =
      typeof duration_s === 'number' && Number.isFinite(duration_s) && duration_s > 0
        ? duration_s
        : this.state.duration_s;
    this.state = {
      ...this.state,
      dt_s: nextDt,
      duration_s: nextDur,
      current_time_s: Math.min(this.state.current_time_s, nextDur),
    };
    this.emit();
  }

  stepBy(deltaSteps: number): number {
    if (!Number.isFinite(deltaSteps)) return this.state.current_time_s;
    const nextT = Math.max(
      0,
      Math.min(this.state.duration_s, this.state.current_time_s + deltaSteps * this.state.dt_s)
    );
    this.state = { ...this.state, current_time_s: nextT };
    this.emit();
    return nextT;
  }

  selectBranch(branchId: string): boolean {
    if (!this.state.branches.some((b) => b.id === branchId)) return false;
    this.paramTransactionBranchId = null;
    this.state = {
      ...this.state,
      active_branch_id: branchId,
    };
    this.emit();
    return true;
  }

  setCompareBranch(branchId: string | null): void {
    this.state = {
      ...this.state,
      compare_branch_id: branchId,
    };
    this.emit();
  }

  revertToMain(): void {
    this.paramTransactionBranchId = null;
    this.state = {
      ...this.state,
      active_branch_id: 'main',
    };
    this.emit();
  }

  forkBranch(options: {
    prefix: string;
    origin?: 'human' | 'agent';
    atTimeS?: number;
    markerKind?: TimelineMarkerKind;
    markerLabel?: string;
  }): TimelineBranch {
    const parent = this.getActiveBranch();
    const t_s = Math.max(0, Math.min(this.state.duration_s, options.atTimeS ?? this.state.current_time_s));
    const step = Math.round(t_s / this.state.dt_s);
    const id = `b_${this.branchCounter++}`;
    const name = `branch/${options.prefix}@${t_s.toFixed(2)}s`;

    const forked: TimelineBranch = {
      id,
      name,
      parent_id: parent.id,
      fork_step: step,
      fork_time_s: t_s,
      origin: options.origin ?? 'human',
      params: { ...parent.params },
      perturbations: parent.perturbations
        .filter((p) => p.step <= step)
        .map((p) => ({
          ...p,
          delta_pos: p.delta_pos ? ([...p.delta_pos] as Vec3) : undefined,
          impulse_ns: p.impulse_ns ? ([...p.impulse_ns] as Vec3) : undefined,
        })),
      takeover_spans: parent.takeover_spans
        .filter((s) => s.start_step <= step)
        .map((s) => ({ ...s })),
      markers: options.markerKind
        ? [
            {
              id: `mk_${this.eventCounter++}`,
              step,
              t_s,
              kind: options.markerKind,
              label: options.markerLabel ?? options.prefix,
            },
          ]
        : [],
    };

    const nextBranches = [...this.state.branches, forked];
    // Keep DAG visually clean (max 5 lanes): never evict main, forked, compare target,
    // or any branch still referenced as parent_id by another surviving branch.
    while (nextBranches.length > 5) {
      const referencedParents = new Set<string>();
      for (const br of nextBranches) {
        if (br.parent_id !== null) {
          referencedParents.add(br.parent_id);
        }
      }
      const evictIdx = nextBranches.findIndex(
        (b) =>
          b.id !== 'main' &&
          b.id !== forked.id &&
          b.id !== this.state.compare_branch_id &&
          !referencedParents.has(b.id)
      );
      if (evictIdx >= 0) nextBranches.splice(evictIdx, 1);
      else break;
    }

    this.state = {
      ...this.state,
      branches: nextBranches,
      active_branch_id: forked.id,
    };
    this.emit();
    return forked;
  }

  /**
   * Live parameter scrubbing with anti-branch-explosion transaction debouncing
   * (docs/design/actua-ui-ux-spec.md Section 3, Interaction 3).
   */
  updateParamPreview(key: string, value: number): TimelineBranch {
    let active = this.getActiveBranch();
    if (active.id === 'main') {
      if (
        this.paramTransactionBranchId &&
        Math.abs(this.paramTransactionTimeS - this.state.current_time_s) < 0.05
      ) {
        const existing = this.state.branches.find((b) => b.id === this.paramTransactionBranchId);
        if (existing) active = existing;
      } else {
        active = this.forkBranch({ prefix: key, origin: 'human' });
        this.paramTransactionBranchId = active.id;
        this.paramTransactionTimeS = this.state.current_time_s;
      }
    }

    const updatedBranches = this.state.branches.map((b) =>
      b.id === active.id ? { ...b, params: { ...b.params, [key]: value } } : b
    );
    this.state = { ...this.state, branches: updatedBranches };
    this.emit();
    return this.getActiveBranch();
  }

  commitParamChange(key: string, fromValue: number, toValue: number): TimelineBranch {
    const active = this.updateParamPreview(key, toValue);
    const t_s = this.state.current_time_s;
    const step = this.getCurrentStep();

    const op: PerturbationOp = {
      id: `op_${this.eventCounter++}`,
      kind: 'set_param',
      step,
      t_s,
      actor: 'human:web_viewport',
      param_key: key,
      param_from: fromValue,
      param_to: toValue,
    };

    const marker = {
      id: `mk_${this.eventCounter++}`,
      step,
      t_s,
      kind: 'param' as const,
      label: `${key}=${toValue.toFixed(2)}`,
    };

    const event: SimEventRecord = {
      event_id: `evt_${this.eventCounter++}`,
      step,
      t_s,
      branch_id: active.id,
      actor: 'human:web_viewport',
      actor_label: 'Live Param',
      category: 'human',
      kind: 'set_param',
      title: `Updated ${key}: ${fromValue.toFixed(2)} → ${toValue.toFixed(2)}`,
      description: `Committed parameter transaction on ${active.name}.`,
      payload: { key, from: fromValue, to: toValue },
    };

    const updatedBranches = this.state.branches.map((b) =>
      b.id === active.id
        ? {
            ...b,
            perturbations: [...b.perturbations, op],
            markers: [...b.markers, marker],
          }
        : b
    );

    this.paramTransactionBranchId = null;
    this.state = {
      ...this.state,
      branches: updatedBranches,
      events: [...this.state.events, event],
    };
    this.emit();
    return this.getActiveBranch();
  }

  recordPerturbation(options: {
    kind: 'drag_perturb' | 'apply_impulse';
    entity: string;
    deltaPos?: Vec3;
    impulseNs?: Vec3;
    title: string;
    description: string;
    category?: EventCategory;
    actor?: ActorKind;
  }): TimelineBranch {
    let active = this.getActiveBranch();
    if (active.id === 'main') {
      active = this.forkBranch({
        prefix: options.kind === 'apply_impulse' ? 'impulse' : 'push',
        origin: 'human',
      });
    }

    const t_s = this.state.current_time_s;
    const step = this.getCurrentStep();
    const op: PerturbationOp = {
      id: `op_${this.eventCounter++}`,
      kind: options.kind,
      step,
      t_s,
      entity: options.entity,
      actor: options.actor ?? 'human:web_viewport',
      delta_pos: options.deltaPos,
      impulse_ns: options.impulseNs,
    };

    const marker = {
      id: `mk_${this.eventCounter++}`,
      step,
      t_s,
      kind: 'impulse' as const,
      label: options.kind === 'apply_impulse' ? 'Impulse' : 'Push',
    };

    const event: SimEventRecord = {
      event_id: `evt_${this.eventCounter++}`,
      step,
      t_s,
      branch_id: active.id,
      actor: options.actor ?? 'human:web_viewport',
      actor_label: options.kind === 'apply_impulse' ? 'Human Impulse' : 'Human Push',
      category: options.category ?? (options.kind === 'apply_impulse' ? 'force' : 'human'),
      kind: options.kind,
      entity: options.entity,
      title: options.title,
      description: options.description,
      payload: {
        entity: options.entity,
        delta_pos: options.deltaPos,
        impulse_ns: options.impulseNs,
      },
    };

    const updatedBranches = this.state.branches.map((b) =>
      b.id === active.id
        ? {
            ...b,
            perturbations: [...b.perturbations, op],
            markers: [...b.markers, marker],
          }
        : b
    );

    this.state = {
      ...this.state,
      branches: updatedBranches,
      events: [...this.state.events, event],
    };
    this.emit();
    return this.getActiveBranch();
  }

  recordTakeoverSpan(startS: number, endS: number, blendMs = DEFAULT_HANDOFF_BLEND_MS): TimelineBranch {
    let active = this.getActiveBranch();
    if (active.id === 'main') {
      active = this.forkBranch({ prefix: 'takeover', origin: 'human', atTimeS: startS });
    }
    const clampedEnd = Math.min(this.state.duration_s, Math.max(startS + 0.15, endS));
    const span = {
      start_s: startS,
      end_s: clampedEnd,
      start_step: Math.round(startS / this.state.dt_s),
      end_step: Math.round(clampedEnd / this.state.dt_s),
      handoff_blend_ms: blendMs,
    };

    const event: SimEventRecord = {
      event_id: `evt_${this.eventCounter++}`,
      step: span.start_step,
      t_s: startS,
      branch_id: active.id,
      actor: 'human:teleop_ik',
      actor_label: 'Human Takeover',
      category: 'human',
      kind: 'human_takeover',
      entity: 'robot_arm',
      title: `Takeover Demo (${startS.toFixed(2)}s–${clampedEnd.toFixed(2)}s)`,
      description: `Handed back with ${blendMs}ms HANDOFF_BLENDING (reset_action_chunk=true).`,
      payload: { handoff_blend_ms: blendMs, reset_action_chunk: true },
    };

    const updatedBranches = this.state.branches.map((b) =>
      b.id === active.id ? { ...b, takeover_spans: [...b.takeover_spans, span] } : b
    );

    this.state = {
      ...this.state,
      branches: updatedBranches,
      events: [...this.state.events, event],
    };
    this.emit();
    return this.getActiveBranch();
  }

  appendExternalEvent(event: SimEventRecord): void {
    this.state = {
      ...this.state,
      events: [...this.state.events, event],
    };
    this.emit();
  }

  syncFromServer(payload: {
    active_branch_id: string;
    compare_branch_id: string | null;
    branches: TimelineBranch[];
    events: SimEventRecord[];
  }): void {
    if (payload.branches.length === 0) return;
    this.state = {
      ...this.state,
      active_branch_id: payload.active_branch_id,
      compare_branch_id: payload.compare_branch_id,
      branches: payload.branches.map(cloneBranch),
      events: payload.events.map((e) => ({ ...e })),
    };
    this.emit();
  }

  private emit(): void {
    for (const fn of this.listeners) {
      fn(this.state);
    }
  }
}
