import {
  SceneBodyNode,
  SceneCameraNode,
  SceneGraphPayload,
  SceneJointNode,
  SceneSiteNode,
} from '../protocol/types';
import { createSvgIcon } from './icons';

export type SceneTreeNodeKind = 'world' | 'robot' | 'dynamic' | 'static' | 'joint' | 'site' | 'camera';

export interface SceneTreeCallbacks {
  onSelectBody: (bodyId: number, bodyName: string) => void;
  onFocusBody: (bodyId: number, bodyName: string) => void;
  onToggleVisibility: (bodyId: number, nextVisible: boolean) => void;
  onIsolateBody: (bodyId: number | null) => void;
}

interface TreeBodyMeta {
  body: SceneBodyNode;
  children: SceneBodyNode[];
  joints: SceneJointNode[];
  sites: SceneSiteNode[];
  cameras: SceneCameraNode[];
}

export function classifyBodyNodeKind(body: SceneBodyNode): SceneTreeNodeKind {
  if (body.body_id === 0) return 'world';
  if (body.is_robot_link) return 'robot';
  if (body.is_dynamic) return 'dynamic';
  return 'static';
}

/**
 * Pure recursive search filter helper: returns the set of body IDs that match the query
 * directly (by body/joint/site/camera name) OR lie on the ancestor path of a matching node.
 */
export function computeSceneTreeFilterMatches(
  graph: SceneGraphPayload,
  queryRaw: string
): Set<number> | null {
  const q = queryRaw.trim().toLowerCase();
  if (!q) return null;

  const parentById = new Map<number, number>();
  for (const b of graph.bodies) {
    parentById.set(b.body_id, b.parent_id);
  }

  const matchedBodies = new Set<number>();
  const addWithAncestors = (bodyId: number) => {
    let cur: number | undefined = bodyId;
    let guard = 0;
    while (cur !== undefined && cur >= 0 && guard < 128) {
      matchedBodies.add(cur);
      const next = parentById.get(cur);
      if (next === undefined || next === cur) break;
      cur = next;
      guard += 1;
    }
  };

  for (const b of graph.bodies) {
    if (b.name.toLowerCase().includes(q)) {
      addWithAncestors(b.body_id);
    }
  }
  for (const j of graph.joints) {
    if (j.name.toLowerCase().includes(q)) {
      addWithAncestors(j.body_id);
    }
  }
  for (const s of graph.sites) {
    if (s.name.toLowerCase().includes(q)) {
      addWithAncestors(s.body_id);
    }
  }
  for (const c of graph.cameras) {
    if (c.name.toLowerCase().includes(q)) {
      addWithAncestors(c.body_id);
    }
  }

  return matchedBodies;
}

/**
 * Real recursive Scene Graph Tree Panel (Actua Studio v0.2).
 *
 * Strictly uses safe DOM APIs (`createElement`, `textContent`, `dataset`) with zero `innerHTML`
 * to eliminate any DOM XSS vector from untrusted model/XML/URDF body/joint/site/camera names.
 */
export class SceneTreePanel {
  private container: HTMLElement;
  private callbacks: SceneTreeCallbacks;
  private graph: SceneGraphPayload | null = null;
  private filterQuery = '';
  private selectedBodyId: number | null = null;
  private hiddenBodyIds = new Set<number>();
  private isolatedBodyId: number | null = null;
  private collapsedBodyIds = new Set<number>();
  private searchInput: HTMLInputElement | null = null;
  private treeListEl: HTMLElement | null = null;
  private isolateBannerEl: HTMLElement | null = null;
  private countBadgeEl: HTMLElement | null = null;

  constructor(
    container: HTMLElement,
    callbacks: SceneTreeCallbacks,
    countBadgeEl?: HTMLElement | null
  ) {
    this.container = container;
    this.callbacks = callbacks;
    this.countBadgeEl = countBadgeEl ?? null;
    this.buildShell();
  }

  private buildShell(): void {
    const doc = this.container.ownerDocument;
    this.container.textContent = '';

    const toolbar = doc.createElement('div');
    toolbar.className = 'scene-tree-toolbar';

    const input = doc.createElement('input');
    input.type = 'search';
    input.className = 'scene-tree-search';
    input.placeholder = 'Filter bodies / joints...';
    input.setAttribute('aria-label', 'Filter scene tree nodes');
    input.dataset.testid = 'scene-tree-search';
    input.addEventListener('input', () => {
      this.filterQuery = input.value;
      this.renderNodes();
    });

    const btnExpandAll = doc.createElement('button');
    btnExpandAll.type = 'button';
    btnExpandAll.className = 'icon-btn-xs';
    btnExpandAll.title = 'Expand / Collapse all';
    btnExpandAll.setAttribute('aria-label', 'Expand or collapse all scene tree nodes');
    btnExpandAll.dataset.testid = 'scene-tree-toggle-expand';
    btnExpandAll.appendChild(createSvgIcon(doc, 'expand-all', 13));
    btnExpandAll.addEventListener('click', () => {
      if (this.collapsedBodyIds.size > 0) {
        this.collapsedBodyIds.clear();
      } else if (this.graph) {
        for (const b of this.graph.bodies) {
          if (b.body_id !== 0) this.collapsedBodyIds.add(b.body_id);
        }
      }
      this.renderNodes();
    });

    toolbar.append(input, btnExpandAll);

    const isolateBanner = doc.createElement('div');
    isolateBanner.className = 'scene-tree-isolate-banner';
    isolateBanner.dataset.testid = 'scene-tree-isolate-banner';
    isolateBanner.style.display = 'none';

    const treeList = doc.createElement('div');
    treeList.className = 'scene-tree-list';
    treeList.dataset.testid = 'scene-tree-list';

    this.container.append(toolbar, isolateBanner, treeList);
    this.searchInput = input;
    this.isolateBannerEl = isolateBanner;
    this.treeListEl = treeList;
  }

  setGraph(graph: SceneGraphPayload | null): void {
    this.graph = graph;
    this.collapsedBodyIds.clear();
    this.hiddenBodyIds.clear();
    this.isolatedBodyId = null;
    this.selectedBodyId = null;
    if (this.searchInput) {
      this.searchInput.value = '';
    }
    this.filterQuery = '';
    this.renderNodes();
  }

  setFilterQuery(query: string): void {
    this.filterQuery = query;
    if (this.searchInput) this.searchInput.value = query;
    this.renderNodes();
  }

  setSelectedBody(bodyId: number | null): void {
    this.selectedBodyId = bodyId;
    this.renderNodes();
  }

  setVisibilityState(hidden: ReadonlySet<number>, isolatedBodyId: number | null): void {
    this.hiddenBodyIds = new Set(hidden);
    this.isolatedBodyId = isolatedBodyId;
    this.renderNodes();
  }

  private renderIsolateBanner(): void {
    if (!this.isolateBannerEl) return;
    const doc = this.container.ownerDocument;
    if (this.isolatedBodyId === null || !this.graph) {
      this.isolateBannerEl.style.display = 'none';
      this.isolateBannerEl.textContent = '';
      return;
    }

    const body = this.graph.bodies.find((b) => b.body_id === this.isolatedBodyId);
    this.isolateBannerEl.style.display = 'flex';
    this.isolateBannerEl.textContent = '';

    const label = doc.createElement('span');
    label.className = 'mono';
    label.textContent = `Isolated: ${body?.name ?? `#${this.isolatedBodyId}`}`;

    const restoreBtn = doc.createElement('button');
    restoreBtn.type = 'button';
    restoreBtn.className = 'scene-tree-restore-btn';
    restoreBtn.dataset.testid = 'scene-tree-restore-isolate';
    restoreBtn.textContent = 'Restore All';
    restoreBtn.addEventListener('click', () => {
      this.isolatedBodyId = null;
      this.callbacks.onIsolateBody(null);
      this.renderNodes();
    });

    this.isolateBannerEl.append(label, restoreBtn);
  }

  renderNodes(): void {
    if (!this.treeListEl) return;
    const doc = this.container.ownerDocument;
    this.treeListEl.textContent = '';
    this.renderIsolateBanner();

    if (!this.graph || this.graph.bodies.length === 0) {
      const empty = doc.createElement('div');
      empty.className = 'scene-tree-empty';
      empty.textContent = 'No compiled scene graph loaded.';
      this.treeListEl.appendChild(empty);
      if (this.countBadgeEl) this.countBadgeEl.textContent = '0 bodies';
      return;
    }

    if (this.countBadgeEl) {
      const visibleBodies = Math.max(0, this.graph.bodies.length - 1);
      const dof = this.graph.joints.length;
      this.countBadgeEl.textContent =
        dof > 0 ? `${visibleBodies} bodies · ${dof} DoF` : `${visibleBodies} bodies`;
    }

    const metaById = new Map<number, TreeBodyMeta>();
    for (const b of this.graph.bodies) {
      metaById.set(b.body_id, {
        body: b,
        children: [],
        joints: [],
        sites: [],
        cameras: [],
      });
    }

    const roots: SceneBodyNode[] = [];
    for (const b of this.graph.bodies) {
      const parent = metaById.get(b.parent_id);
      if (parent && b.body_id !== b.parent_id) {
        parent.children.push(b);
      } else {
        roots.push(b);
      }
    }
    for (const j of this.graph.joints) {
      metaById.get(j.body_id)?.joints.push(j);
    }
    for (const s of this.graph.sites) {
      metaById.get(s.body_id)?.sites.push(s);
    }
    for (const c of this.graph.cameras) {
      metaById.get(c.body_id)?.cameras.push(c);
    }

    const filterMatches = computeSceneTreeFilterMatches(this.graph, this.filterQuery);
    const hasFilter = filterMatches !== null;

    const renderBodyRecursive = (body: SceneBodyNode, depth: number) => {
      if (filterMatches && !filterMatches.has(body.body_id)) return;
      const meta = metaById.get(body.body_id);
      if (!meta) return;

      const hasSubNodes =
        meta.children.length > 0 ||
        meta.joints.length > 0 ||
        meta.sites.length > 0 ||
        meta.cameras.length > 0;
      const isCollapsed = !hasFilter && this.collapsedBodyIds.has(body.body_id);
      const isSelected = this.selectedBodyId === body.body_id;
      const isHidden = this.hiddenBodyIds.has(body.body_id);
      const isIsolated = this.isolatedBodyId === body.body_id;
      const kind = classifyBodyNodeKind(body);

      const row = doc.createElement('div');
      row.className = [
        'tree-item',
        'sg-tree-row',
        isSelected ? 'selected' : '',
        isIsolated ? 'isolated' : '',
        isHidden ? 'muted' : '',
      ]
        .filter(Boolean)
        .join(' ');
      row.style.paddingLeft = `${8 + depth * 13}px`;
      row.dataset.bodyId = String(body.body_id);
      row.dataset.bodyName = body.name;
      row.dataset.nodeKind = kind;
      row.dataset.testid = `tree-body-${body.body_id}`;

      const left = doc.createElement('div');
      left.className = 'tree-item-left';

      const twist = doc.createElement('button');
      twist.type = 'button';
      twist.className = 'tree-twist';
      twist.textContent = hasSubNodes ? (isCollapsed ? '▸' : '▾') : '·';
      twist.disabled = !hasSubNodes;
      twist.addEventListener('click', (e) => {
        e.stopPropagation();
        if (!hasSubNodes) return;
        if (this.collapsedBodyIds.has(body.body_id)) {
          this.collapsedBodyIds.delete(body.body_id);
        } else {
          this.collapsedBodyIds.add(body.body_id);
        }
        this.renderNodes();
      });

      const badge = doc.createElement('span');
      badge.className = `tree-node-icon ${kind}`;
      badge.textContent =
        kind === 'robot' ? '●' : kind === 'dynamic' ? '■' : kind === 'world' ? '◎' : '□';

      const nameEl = doc.createElement('span');
      nameEl.className = 'tree-item-name mono';
      nameEl.textContent = body.name;
      nameEl.title = body.mass_kg > 0 ? `${body.name} (${body.mass_kg.toFixed(2)} kg)` : body.name;

      left.append(twist, badge, nameEl);

      const actions = doc.createElement('div');
      actions.className = 'tree-actions';

      if (body.body_id !== 0) {
        const focusBtn = doc.createElement('button');
        focusBtn.type = 'button';
        focusBtn.className = 'tree-action-btn';
        focusBtn.title = 'Focus camera on node (Double-click)';
        focusBtn.setAttribute('aria-label', `Focus ${body.name}`);
        focusBtn.dataset.testid = `tree-focus-${body.body_id}`;
        focusBtn.appendChild(createSvgIcon(doc, 'fit', 12));
        focusBtn.addEventListener('click', (e) => {
          e.stopPropagation();
          this.selectedBodyId = body.body_id;
          this.callbacks.onSelectBody(body.body_id, body.name);
          this.callbacks.onFocusBody(body.body_id, body.name);
          this.renderNodes();
        });

        const eyeBtn = doc.createElement('button');
        eyeBtn.type = 'button';
        eyeBtn.className = isHidden ? 'tree-eye off' : isIsolated ? 'tree-eye isolated' : 'tree-eye';
        eyeBtn.title = 'Toggle visibility (Alt+Click to Isolate)';
        eyeBtn.setAttribute('aria-label', `Toggle visibility for ${body.name}`);
        eyeBtn.dataset.testid = `tree-eye-${body.body_id}`;
        if (isIsolated) {
          eyeBtn.textContent = 'ISO';
        } else if (isHidden) {
          eyeBtn.textContent = 'OFF';
        } else {
          eyeBtn.appendChild(createSvgIcon(doc, 'eye', 12));
        }
        eyeBtn.addEventListener('click', (e) => {
          e.stopPropagation();
          if (e.altKey) {
            const nextIso = this.isolatedBodyId === body.body_id ? null : body.body_id;
            this.isolatedBodyId = nextIso;
            this.callbacks.onIsolateBody(nextIso);
            this.renderNodes();
            return;
          }
          const nextVisible = this.hiddenBodyIds.has(body.body_id);
          if (nextVisible) this.hiddenBodyIds.delete(body.body_id);
          else this.hiddenBodyIds.add(body.body_id);
          this.callbacks.onToggleVisibility(body.body_id, nextVisible);
          this.renderNodes();
        });

        actions.append(focusBtn, eyeBtn);
      }

      row.append(left, actions);

      row.addEventListener('click', (e) => {
        if (e.altKey && body.body_id !== 0) {
          const nextIso = this.isolatedBodyId === body.body_id ? null : body.body_id;
          this.isolatedBodyId = nextIso;
          this.callbacks.onIsolateBody(nextIso);
          this.renderNodes();
          return;
        }
        this.selectedBodyId = body.body_id;
        this.callbacks.onSelectBody(body.body_id, body.name);
        this.renderNodes();
      });

      row.addEventListener('dblclick', () => {
        if (body.body_id === 0) return;
        this.callbacks.onFocusBody(body.body_id, body.name);
      });

      this.treeListEl!.appendChild(row);

      if (isCollapsed) return;

      const subQuery = this.filterQuery.trim().toLowerCase();

      // Render attached joints, sites, cameras as semantic leaf rows
      for (const j of meta.joints) {
        if (subQuery && !j.name.toLowerCase().includes(subQuery) && !body.name.toLowerCase().includes(subQuery)) {
          continue;
        }
        this.treeListEl!.appendChild(
          this.createLeafRow(doc, depth + 1, 'joint', j.name, `${j.joint_type}`, body.body_id, body.name)
        );
      }
      for (const s of meta.sites) {
        if (subQuery && !s.name.toLowerCase().includes(subQuery) && !body.name.toLowerCase().includes(subQuery)) {
          continue;
        }
        this.treeListEl!.appendChild(
          this.createLeafRow(doc, depth + 1, 'site', s.name, s.is_ee ? 'EE' : 'site', body.body_id, body.name)
        );
      }
      for (const c of meta.cameras) {
        if (subQuery && !c.name.toLowerCase().includes(subQuery) && !body.name.toLowerCase().includes(subQuery)) {
          continue;
        }
        this.treeListEl!.appendChild(
          this.createLeafRow(doc, depth + 1, 'camera', c.name, `${c.res[0]}×${c.res[1]}`, body.body_id, body.name)
        );
      }

      for (const child of meta.children) {
        renderBodyRecursive(child, depth + 1);
      }
    };

    for (const root of roots) {
      renderBodyRecursive(root, 0);
    }

    if (this.treeListEl.children.length === 0) {
      const noMatch = doc.createElement('div');
      noMatch.className = 'scene-tree-empty';
      noMatch.dataset.testid = 'scene-tree-no-match';
      noMatch.textContent = 'No matching nodes.';
      this.treeListEl.appendChild(noMatch);
    }
  }

  private createLeafRow(
    doc: Document,
    depth: number,
    kind: 'joint' | 'site' | 'camera',
    name: string,
    tagText: string,
    ownerBodyId: number,
    ownerBodyName: string
  ): HTMLElement {
    const row = doc.createElement('div');
    row.className = `tree-item sg-tree-leaf ${kind}`;
    row.style.paddingLeft = `${18 + depth * 13}px`;
    row.dataset.nodeKind = kind;
    row.dataset.leafName = name;

    const left = doc.createElement('div');
    left.className = 'tree-item-left';
    const icon = doc.createElement('span');
    icon.className = `tree-node-icon ${kind}`;
    icon.appendChild(
      createSvgIcon(doc, kind === 'joint' ? 'joint' : kind === 'camera' ? 'camera' : 'spark', 11)
    );
    const lbl = doc.createElement('span');
    lbl.className = 'tree-item-name mono';
    lbl.textContent = name;
    left.append(icon, lbl);

    const tag = doc.createElement('span');
    tag.className = 'tree-leaf-tag mono';
    tag.textContent = tagText;

    row.append(left, tag);
    row.addEventListener('click', () => {
      this.selectedBodyId = ownerBodyId;
      this.callbacks.onSelectBody(ownerBodyId, ownerBodyName);
      this.renderNodes();
    });
    return row;
  }

  dispose(): void {
    this.graph = null;
    this.container.textContent = '';
  }
}
