import {
  SceneGraphPayload,
  validateSceneGraphPayload,
} from './types';

export interface ScenePresetInfo {
  id: string;
  name: string;
  subtitle: string;
  category: 'robot' | 'cad' | 'physics';
  dof_count: number;
  has_cameras: boolean;
  default_mode: 'A' | 'B' | 'C';
  source_hint: string;
}

export interface LoadModelResponse {
  ok: boolean;
  scene_id?: string;
  scene_name?: string;
  scene_graph_hash?: string;
  scene_graph_url?: string;
  error?: string;
}

export interface FileUploadValidationResult {
  valid: boolean;
  error?: string;
  totalBytes: number;
}

export const ALLOWED_MODEL_EXTENSIONS = new Set<string>([
  '.xml',
  '.mjcf',
  '.urdf',
  '.stl',
  '.obj',
  '.glb',
  '.gltf',
  '.actua',
  '.zip',
]);

export const MAX_UPLOAD_FILE_BYTES = 16 * 1024 * 1024; // 16 MiB per file
export const MAX_UPLOAD_TOTAL_BYTES = 64 * 1024 * 1024; // 64 MiB total

export const BUILTIN_MODEL_PRESETS: readonly ScenePresetInfo[] = [
  {
    id: 'franka_panda',
    name: 'Franka Emika Panda (7-DoF)',
    subtitle: '7-DoF collaborative arm + 2F parallel gripper + tabletop grasp',
    category: 'robot',
    dof_count: 9,
    has_cameras: true,
    default_mode: 'C',
    source_hint: 'examples/robots/franka_emika_panda/panda.xml',
  },
  {
    id: 'so_arm100',
    name: 'SO-ARM100 (6-DoF)',
    subtitle: '6-DoF lightweight open-source desktop manipulator + wrist cam',
    category: 'robot',
    dof_count: 6,
    has_cameras: true,
    default_mode: 'C',
    source_hint: 'examples/robots/so_arm100/so_arm100.xml',
  },
  {
    id: 'so100_urdf',
    name: 'SO-100 URDF',
    subtitle: 'ROS URDF import with visual meshes & auto-synthesized PD actuators',
    category: 'robot',
    dof_count: 6,
    has_cameras: true,
    default_mode: 'C',
    source_hint: 'examples/robots/so100_urdf/so100.urdf',
  },
  {
    id: 'iso9409_flange',
    name: 'ISO-9409 Flange CAD',
    subtitle: 'Multi-part CNC aluminum flange & bracket CoM / drop inspection',
    category: 'cad',
    dof_count: 0,
    has_cameras: false,
    default_mode: 'B',
    source_hint: 'examples/cad/iso9409_flange.stl',
  },
  {
    id: 'physics_lab',
    name: 'Physics Lab',
    subtitle: 'Inclined plane friction, restitution & impulse exploration bench',
    category: 'physics',
    dof_count: 0,
    has_cameras: false,
    default_mode: 'A',
    source_hint: 'examples/scenario_a_ramp.actua',
  },
];

/**
 * Derives an HTTP(S) base URL (e.g. `http://127.0.0.1:7310`) from a Studio WS URL
 * (`ws://127.0.0.1:7310/ws/studio`). Returns null for invalid or unsafe protocols.
 */
export function deriveHttpBaseFromWsUrl(wsUrl: string): string | null {
  try {
    const parsed = new URL(wsUrl.trim());
    if (parsed.protocol === 'ws:') {
      return `http://${parsed.host}`;
    }
    if (parsed.protocol === 'wss:') {
      return `https://${parsed.host}`;
    }
    if (parsed.protocol === 'http:' || parsed.protocol === 'https:') {
      return `${parsed.protocol}//${parsed.host}`;
    }
    return null;
  } catch {
    return null;
  }
}

export function getFileExtension(filename: string): string {
  const clean = filename.trim().toLowerCase();
  const dotIdx = clean.lastIndexOf('.');
  if (dotIdx <= 0 || dotIdx === clean.length - 1) return '';
  return clean.slice(dotIdx);
}

/**
 * Client-side validation for model drag-and-drop / file picker uploads.
 * Enforces allowed model extensions, per-file 16 MiB cap, and total 64 MiB cap.
 */
export function validateModelUploadFiles(
  files: ReadonlyArray<{ name: string; size: number }>
): FileUploadValidationResult {
  if (!files || files.length === 0) {
    return { valid: false, error: 'No files provided for upload.', totalBytes: 0 };
  }

  let totalBytes = 0;
  let hasPrimaryModel = false;

  for (const f of files) {
    const name = typeof f.name === 'string' ? f.name.trim() : '';
    const size = typeof f.size === 'number' && Number.isFinite(f.size) ? f.size : -1;
    if (!name || name.includes('..') || name.startsWith('/') || name.startsWith('\\')) {
      return { valid: false, error: `Unsafe filename rejected: ${name || '(empty)'}`, totalBytes };
    }
    if (size < 0 || size > MAX_UPLOAD_FILE_BYTES) {
      return {
        valid: false,
        error: `File "${name}" exceeds 16 MiB single-file limit.`,
        totalBytes,
      };
    }
    const ext = getFileExtension(name);
    if (!ALLOWED_MODEL_EXTENSIONS.has(ext)) {
      return {
        valid: false,
        error: `Unsupported file type "${ext || '(none)'}" for "${name}". Allowed: .xml, .urdf, .stl, .obj, .glb, .gltf, .actua, .zip`,
        totalBytes,
      };
    }
    hasPrimaryModel = true;
    totalBytes += size;
    if (totalBytes > MAX_UPLOAD_TOTAL_BYTES) {
      return {
        valid: false,
        error: 'Total upload size exceeds 64 MiB limit.',
        totalBytes,
      };
    }
  }

  if (!hasPrimaryModel) {
    return { valid: false, error: 'No supported model file found.', totalBytes };
  }

  return { valid: true, totalBytes };
}

function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === 'object' && v !== null && !Array.isArray(v);
}

function parsePresetList(raw: unknown): ScenePresetInfo[] | null {
  const arr = Array.isArray(raw)
    ? raw
    : isRecord(raw) && Array.isArray(raw.presets)
      ? raw.presets
      : null;
  if (!arr) return null;

  const out: ScenePresetInfo[] = [];
  for (const item of arr) {
    if (!isRecord(item)) continue;
    const id = typeof item.id === 'string' ? item.id.trim() : '';
    const name = typeof item.name === 'string' ? item.name.trim() : '';
    if (!id || !name) continue;
    const cat =
      item.category === 'robot' || item.category === 'cad' || item.category === 'physics'
        ? item.category
        : 'robot';
    const mode =
      item.default_mode === 'A' || item.default_mode === 'B' || item.default_mode === 'C'
        ? item.default_mode
        : cat === 'robot'
          ? 'C'
          : cat === 'cad'
            ? 'B'
            : 'A';
    const dof =
      typeof item.dof_count === 'number' && Number.isFinite(item.dof_count) && item.dof_count >= 0
        ? Math.round(item.dof_count)
        : 0;
    out.push({
      id,
      name,
      subtitle: typeof item.subtitle === 'string' ? item.subtitle : typeof item.description === 'string' ? item.description : '',
      category: cat,
      dof_count: dof,
      has_cameras: typeof item.has_cameras === 'boolean' ? item.has_cameras : cat === 'robot',
      default_mode: mode,
      source_hint: typeof item.source_hint === 'string' ? item.source_hint : typeof item.path === 'string' ? item.path : '',
    });
  }
  return out.length > 0 ? out : null;
}

export type FetchLike = (input: string, init?: RequestInit) => Promise<Response>;

export interface ActuaApiClientOptions {
  baseUrl?: string | null;
  fetchFn?: FetchLike;
}

/**
 * HTTP API client for Actua v0.2 (`actua-server`):
 * - `GET /api/scene-graph` with in-memory `scene_graph_hash` caching & strict validation
 * - `GET /api/presets` with graceful offline fallback to `BUILTIN_MODEL_PRESETS`
 * - `POST /api/load` for preset switching & drag-and-drop model file uploads
 */
export class ActuaApiClient {
  private baseUrl: string | null;
  private fetchFn: FetchLike;
  private sceneGraphCache = new Map<string, SceneGraphPayload>();
  private static readonly MAX_CACHE_ENTRIES = 8;

  constructor(options: ActuaApiClientOptions = {}) {
    this.baseUrl = options.baseUrl ?? null;
    this.fetchFn =
      options.fetchFn ??
      ((input: string, init?: RequestInit) => {
        if (typeof fetch === 'undefined') {
          return Promise.reject(new Error('Fetch API is unavailable in this environment'));
        }
        return fetch(input, init);
      });
  }

  setBaseUrlFromWsUrl(wsUrl: string): void {
    this.baseUrl = deriveHttpBaseFromWsUrl(wsUrl);
  }

  setBaseUrl(url: string | null): void {
    this.baseUrl = url ? deriveHttpBaseFromWsUrl(url) : null;
  }

  getBaseUrl(): string | null {
    return this.baseUrl;
  }

  getCachedSceneGraph(hash: string): SceneGraphPayload | null {
    return this.sceneGraphCache.get(hash) ?? null;
  }

  clearCache(): void {
    this.sceneGraphCache.clear();
  }

  private putCache(graph: SceneGraphPayload): void {
    if (
      !this.sceneGraphCache.has(graph.scene_graph_hash) &&
      this.sceneGraphCache.size >= ActuaApiClient.MAX_CACHE_ENTRIES
    ) {
      const oldest = this.sceneGraphCache.keys().next().value;
      if (oldest !== undefined) {
        this.sceneGraphCache.delete(oldest);
      }
    }
    this.sceneGraphCache.set(graph.scene_graph_hash, graph);
  }

  private resolveUrl(pathOrUrl: string): string | null {
    const trimmed = pathOrUrl.trim();
    if (!trimmed) return null;
    if (trimmed.startsWith('http://') || trimmed.startsWith('https://')) {
      return trimmed;
    }
    if (!this.baseUrl) return null;
    const normalizedPath = trimmed.startsWith('/') ? trimmed : `/${trimmed}`;
    return `${this.baseUrl}${normalizedPath}`;
  }

  /**
   * Fetches and strictly validates `GET /api/scene-graph`.
   * Hits in-memory cache immediately when `expectedHash` is already cached.
   */
  async fetchSceneGraph(
    urlPath = '/api/scene-graph',
    expectedHash?: string | null,
    signal?: AbortSignal
  ): Promise<{ graph: SceneGraphPayload; fromCache: boolean } | null> {
    const cleanHash = typeof expectedHash === 'string' && expectedHash.trim().length > 0
      ? expectedHash.trim()
      : null;

    if (cleanHash) {
      const cached = this.sceneGraphCache.get(cleanHash);
      if (cached) {
        return { graph: cached, fromCache: true };
      }
    }

    const fullUrl = this.resolveUrl(urlPath);
    if (!fullUrl) return null;

    const headers: Record<string, string> = { Accept: 'application/json' };
    if (cleanHash) {
      headers['If-None-Match'] = `"${cleanHash}"`;
    }

    const res = await this.fetchFn(fullUrl, {
      method: 'GET',
      headers,
      signal,
    });

    if (res.status === 304 && cleanHash) {
      const cached = this.sceneGraphCache.get(cleanHash);
      if (cached) return { graph: cached, fromCache: true };
    }

    if (!res.ok) return null;
    const raw: unknown = await res.json();
    const validated = validateSceneGraphPayload(raw);
    if (!validated) return null;

    this.putCache(validated);
    if (cleanHash && cleanHash !== validated.scene_graph_hash) {
      this.sceneGraphCache.set(cleanHash, validated);
    }
    return { graph: validated, fromCache: false };
  }

  /**
   * Fetches `GET /api/presets` from `actua-server`, automatically falling back
   * to `BUILTIN_MODEL_PRESETS` when offline or if the endpoint is unavailable.
   */
  async fetchPresets(signal?: AbortSignal): Promise<{ presets: ScenePresetInfo[]; live: boolean }> {
    const fullUrl = this.resolveUrl('/api/presets');
    if (!fullUrl) {
      return { presets: [...BUILTIN_MODEL_PRESETS], live: false };
    }
    try {
      const res = await this.fetchFn(fullUrl, {
        method: 'GET',
        headers: { Accept: 'application/json' },
        signal,
      });
      if (!res.ok) {
        return { presets: [...BUILTIN_MODEL_PRESETS], live: false };
      }
      const raw: unknown = await res.json();
      const parsed = parsePresetList(raw);
      if (!parsed) {
        return { presets: [...BUILTIN_MODEL_PRESETS], live: false };
      }
      return { presets: parsed, live: true };
    } catch {
      return { presets: [...BUILTIN_MODEL_PRESETS], live: false };
    }
  }

  /**
   * Loads a preset model via `POST /api/load`.
   */
  async loadPreset(presetId: string, signal?: AbortSignal): Promise<LoadModelResponse> {
    const cleanId = presetId.trim();
    if (!cleanId || cleanId.length > 128 || cleanId.includes('..')) {
      return { ok: false, error: 'Invalid preset ID' };
    }
    const fullUrl = this.resolveUrl('/api/load');
    if (!fullUrl) {
      return { ok: false, error: 'Offline: no live actua-server configured' };
    }
    try {
      const res = await this.fetchFn(fullUrl, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          Accept: 'application/json',
        },
        body: JSON.stringify({ preset_id: cleanId }),
        signal,
      });
      const raw: unknown = await res.json().catch(() => null);
      if (!res.ok) {
        const errText = isRecord(raw) && typeof raw.error === 'string'
          ? raw.error
          : `HTTP ${res.status}`;
        return { ok: false, error: errText };
      }
      return parseLoadModelResponse(raw);
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : 'Failed to load preset',
      };
    }
  }

  /**
   * Uploads one or more local model files (`.xml`, `.urdf`, `.stl`, `.glb`, `.actua`, etc.)
   * via multipart `POST /api/load` after strict client-side extension and size validation.
   */
  async uploadModelFiles(files: File[], signal?: AbortSignal): Promise<LoadModelResponse> {
    const validation = validateModelUploadFiles(files);
    if (!validation.valid) {
      return { ok: false, error: validation.error };
    }
    const fullUrl = this.resolveUrl('/api/load');
    if (!fullUrl) {
      return { ok: false, error: 'Offline: connect to actua-server to compile local models' };
    }
    try {
      const form = new FormData();
      for (const file of files) {
        form.append('files', file, file.name);
      }
      const res = await this.fetchFn(fullUrl, {
        method: 'POST',
        body: form,
        signal,
      });
      const raw: unknown = await res.json().catch(() => null);
      if (!res.ok) {
        const errText = isRecord(raw) && typeof raw.error === 'string'
          ? raw.error
          : `HTTP ${res.status}`;
        return { ok: false, error: errText };
      }
      return parseLoadModelResponse(raw);
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : 'Failed to upload model files',
      };
    }
  }
}

function parseLoadModelResponse(raw: unknown): LoadModelResponse {
  if (!isRecord(raw)) {
    return { ok: true };
  }
  const ok = typeof raw.ok === 'boolean' ? raw.ok : true;
  return {
    ok,
    scene_id: typeof raw.scene_id === 'string' ? raw.scene_id : undefined,
    scene_name: typeof raw.scene_name === 'string' ? raw.scene_name : undefined,
    scene_graph_hash: typeof raw.scene_graph_hash === 'string' ? raw.scene_graph_hash : undefined,
    scene_graph_url: typeof raw.scene_graph_url === 'string' ? raw.scene_graph_url : undefined,
    error: typeof raw.error === 'string' ? raw.error : undefined,
  };
}
