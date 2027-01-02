import {
  SceneGraphPayload,
  encodeBytesToBase64,
  isValidSceneGraphUrl,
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
export const MAX_UPLOAD_TOTAL_BYTES = 32 * 1024 * 1024; // 32 MiB total (matches actua-server decode ceiling)
export const MAX_SCENE_GRAPH_RESPONSE_BYTES = 32 * 1024 * 1024; // 32 MiB HTTP response ceiling
export const DEFAULT_FETCH_TIMEOUT_MS = 15_000;

const ASCII_CONTROL_RE = /[\x00-\x1f\x7f]/;
const URL_SCHEME_RE = /^[a-zA-Z][a-zA-Z0-9+.-]*:/;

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
    source_hint: 'examples/robots/trs_so_arm100/so_arm100.xml',
  },
  {
    id: 'so100_urdf',
    name: 'SO-100 URDF',
    subtitle: 'ROS URDF import with visual meshes & auto-synthesized PD actuators',
    category: 'robot',
    dof_count: 6,
    has_cameras: true,
    default_mode: 'C',
    source_hint: 'examples/robots/trs_so_arm100/so100.urdf',
  },
  {
    id: 'iso_flange_cad',
    name: 'ISO-9409 Flange CAD',
    subtitle: 'Watertight eccentric robot vision flange & gusseted bracket STL',
    category: 'cad',
    dof_count: 0,
    has_cameras: false,
    default_mode: 'B',
    source_hint: 'examples/assets/iso_flange_bracket.stl',
  },
  {
    id: 'physics_ramp',
    name: 'Physics Lab Ramp',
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
    const rawName = typeof f.name === 'string' ? f.name : '';
    const name = rawName.trim();
    const size = typeof f.size === 'number' && Number.isFinite(f.size) ? f.size : -1;
    if (
      !name ||
      rawName.includes('/') ||
      rawName.includes('\\') ||
      rawName.includes('..') ||
      ASCII_CONTROL_RE.test(rawName)
    ) {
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
        error: 'Total upload size exceeds 32 MiB limit.',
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
    if (item.available === false) continue;
    const id = typeof item.id === 'string' ? item.id.trim() : '';
    const name = typeof item.name === 'string' ? item.name.trim() : '';
    if (!id || !name) continue;
    const builtin = BUILTIN_MODEL_PRESETS.find((b) => b.id === id);
    const kindStr = typeof item.kind === 'string' ? item.kind.trim().toLowerCase() : '';
    const cat: ScenePresetInfo['category'] =
      item.category === 'robot' || item.category === 'cad' || item.category === 'physics'
        ? item.category
        : kindStr === 'mesh' || kindStr === 'cad' || kindStr === 'stl' || kindStr === 'glb'
          ? 'cad'
          : kindStr === 'actua' || kindStr === 'physics'
            ? 'physics'
            : builtin?.category ?? 'robot';
    const mode: ScenePresetInfo['default_mode'] =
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
        : builtin?.dof_count ?? 0;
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
    if (
      ASCII_CONTROL_RE.test(trimmed) ||
      trimmed.includes('\\') ||
      trimmed.includes('..') ||
      trimmed.startsWith('//')
    ) {
      throw new Error('Unsafe URL rejected by ActuaApiClient');
    }

    if (trimmed.includes('://') || URL_SCHEME_RE.test(trimmed)) {
      let parsed: URL;
      try {
        parsed = new URL(trimmed);
      } catch {
        throw new Error('Malformed URL rejected by ActuaApiClient');
      }
      if (parsed.protocol !== 'http:' && parsed.protocol !== 'https:') {
        throw new Error(`Unsupported URL scheme rejected by ActuaApiClient: ${parsed.protocol}`);
      }
      if (!this.baseUrl) {
        throw new Error('Cross-origin URL rejected by ActuaApiClient (no configured origin)');
      }
      const allowedOrigin = new URL(this.baseUrl).origin;
      if (parsed.origin !== allowedOrigin) {
        throw new Error(`Cross-origin URL rejected by ActuaApiClient: ${parsed.origin}`);
      }
      if (parsed.pathname.includes('..') || parsed.pathname.includes('//')) {
        throw new Error('Unsafe URL pathname rejected by ActuaApiClient');
      }
      return parsed.toString();
    }

    if (trimmed.includes('//')) {
      throw new Error('Unsafe relative URL rejected by ActuaApiClient');
    }

    const normalizedPath = trimmed.startsWith('/') ? trimmed : `/${trimmed}`;
    if (!isValidSceneGraphUrl(normalizedPath)) {
      throw new Error('Invalid relative URL path rejected by ActuaApiClient');
    }
    if (!this.baseUrl) return null;
    return `${this.baseUrl}${normalizedPath}`;
  }

  /**
   * Fetches and strictly validates `GET /api/scene-graph`.
   * Hits in-memory cache immediately when `expectedHash` is already cached.
   * Enforces same-origin URL safety, 32 MiB response cap (header + actual payload),
   * and a default 15s request timeout with AbortController cleanup.
   */
  async fetchSceneGraph(
    urlPath = '/api/scene-graph',
    expectedHash?: string | null,
    signal?: AbortSignal,
    timeoutMs = DEFAULT_FETCH_TIMEOUT_MS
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
    // Only send If-None-Match if we actually have a cached copy for cleanHash;
    // sending the server's advertised hash on a cache miss causes HTTP 304 with empty body!
    if (cleanHash && this.sceneGraphCache.has(cleanHash)) {
      headers['If-None-Match'] = `"${cleanHash}"`;
    }

    const effectiveTimeout =
      typeof timeoutMs === 'number' && Number.isFinite(timeoutMs) && timeoutMs > 0
        ? timeoutMs
        : DEFAULT_FETCH_TIMEOUT_MS;
    const reqAbort = new AbortController();
    const onExternalAbort = (): void => {
      reqAbort.abort(signal?.reason ?? new Error('Aborted'));
    };
    if (signal) {
      if (signal.aborted) {
        reqAbort.abort(signal.reason ?? new Error('Aborted'));
      } else {
        signal.addEventListener('abort', onExternalAbort, { once: true });
      }
    }
    const timer = setTimeout(() => {
      reqAbort.abort(new Error(`Scene graph request timed out after ${effectiveTimeout}ms`));
    }, effectiveTimeout);

    try {
      const res = await this.fetchFn(fullUrl, {
        method: 'GET',
        headers,
        signal: reqAbort.signal,
      });

      if (res.status === 304 && cleanHash) {
        const cached = this.sceneGraphCache.get(cleanHash);
        if (cached) return { graph: cached, fromCache: true };
      }

      if (!res.ok) return null;

      const contentLengthHeader = res.headers?.get?.('content-length') ?? null;
      if (contentLengthHeader !== null && contentLengthHeader.trim().length > 0) {
        const declaredBytes = Number(contentLengthHeader);
        if (Number.isFinite(declaredBytes) && declaredBytes > MAX_SCENE_GRAPH_RESPONSE_BYTES) {
          throw new Error(
            `Scene graph response Content-Length (${declaredBytes} bytes) exceeds 32 MiB limit`
          );
        }
      }

      let raw: unknown;
      if (typeof res.text === 'function') {
        const text = await res.text();
        const actualBytes = new TextEncoder().encode(text).byteLength;
        if (actualBytes > MAX_SCENE_GRAPH_RESPONSE_BYTES) {
          throw new Error(
            `Scene graph response body (${actualBytes} bytes) exceeds 32 MiB limit`
          );
        }
        raw = JSON.parse(text) as unknown;
      } else {
        raw = (await res.json()) as unknown;
      }

      const validated = validateSceneGraphPayload(raw);
      if (!validated) return null;

      this.putCache(validated);
      if (cleanHash && cleanHash !== validated.scene_graph_hash) {
        this.sceneGraphCache.set(cleanHash, validated);
      }
      return { graph: validated, fromCache: false };
    } finally {
      clearTimeout(timer);
      if (signal) {
        signal.removeEventListener('abort', onExternalAbort);
      }
    }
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
        body: JSON.stringify({ preset: cleanId }),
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
      const encodedFiles: Array<{ filename: string; content_b64: string }> = [];
      for (const file of files) {
        const buf = await file.arrayBuffer();
        encodedFiles.push({
          filename: file.name,
          content_b64: encodeBytesToBase64(new Uint8Array(buf)),
        });
      }
      const res = await this.fetchFn(fullUrl, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          Accept: 'application/json',
        },
        body: JSON.stringify({ files: encodedFiles }),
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

export function parseLoadModelResponse(raw: unknown): LoadModelResponse {
  if (!isRecord(raw)) {
    return { ok: true };
  }
  const ok = typeof raw.ok === 'boolean' ? raw.ok : true;
  let safeSceneGraphUrl: string | undefined;
  if (raw.scene_graph_url !== undefined) {
    if (!isValidSceneGraphUrl(raw.scene_graph_url)) {
      return {
        ok: false,
        error: 'Invalid or unsafe scene_graph_url in server response',
      };
    }
    safeSceneGraphUrl = raw.scene_graph_url;
  }
  return {
    ok,
    scene_id: typeof raw.scene_id === 'string' ? raw.scene_id : undefined,
    scene_name: typeof raw.scene_name === 'string' ? raw.scene_name : undefined,
    scene_graph_hash: typeof raw.scene_graph_hash === 'string' ? raw.scene_graph_hash : undefined,
    scene_graph_url: safeSceneGraphUrl,
    error: typeof raw.error === 'string' ? raw.error : undefined,
  };
}
