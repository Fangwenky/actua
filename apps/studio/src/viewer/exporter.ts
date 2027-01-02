import {
  AuthoritySource,
  DatasetExportFormat,
  ExportResultMsg,
  SceneGraphPayload,
  TimelineBranch,
} from '../protocol/types';
import { evaluateSceneGraphFK } from '../protocol/sceneGraphFixtures';
import { BranchDiffSummary, SceneDefinition, SimFrame } from '../sim/types';
import { escapeHtml, formatProvenanceLabel } from '../ui/sanitize';
import { StudioTheme } from '../ui/theme';

export interface StandaloneExportPayload {
  scene: SceneDefinition;
  theme: StudioTheme;
  authority?: AuthoritySource;
  platformTag?: string | null;
  activeBranchName: string;
  baselineBranchName: string;
  activeFrames: SimFrame[];
  baselineFrames: SimFrame[];
  diff: BranchDiffSummary;
  /** Optional v0.2 compact SceneGraph snapshot for real model + PBR color playback */
  sceneGraph?: SceneGraphPayload | null;
  jointQpos?: Record<string, number>;
  /** True when sceneGraph comes from live actua-server (bodies[].initial_pos are world coords) */
  isLiveSceneGraph?: boolean;
  /** Optional latest live Float32Array world body poses (`nbody * 7`) */
  bodyPosesF32?: Float32Array | null;
}

export function downsampleFrames(frames: SimFrame[], targetCount = 120): SimFrame[] {
  if (frames.length <= 1 || targetCount <= 1 || frames.length <= targetCount) {
    return frames.slice();
  }
  const out: SimFrame[] = [];
  const last = frames.length - 1;
  for (let i = 0; i < targetCount; i++) {
    const idx = Math.round((i / (targetCount - 1)) * last);
    out.push(frames[idx]!);
  }
  return out;
}

function serializeSafeJsonForScript(data: unknown): string {
  return JSON.stringify(data)
    .replace(/</g, '\\u003c')
    .replace(/>/g, '\\u003e')
    .replace(/&/g, '\\u0026')
    .replace(/\u2028/g, '\\u2028')
    .replace(/\u2029/g, '\\u2029');
}

function safeFinite(n: number, fallback = 0): number {
  return Number.isFinite(n) ? n : fallback;
}

/**
 * Generates a self-contained, zero-dependency interactive HTML Standalone Viewer
 * snapshot strictly adhering to Actua's Zero-Chrome First export spec
 * (docs/design/actua-ui-ux-spec.md Section 4) and Risk R1 honest provenance.
 */
export function generateStandaloneHtmlSnapshot(payload: StandaloneExportPayload): string {
  const safeTheme: StudioTheme = payload.theme === 'light' ? 'light' : 'dark';
  const provenanceLabel = formatProvenanceLabel(
    payload.authority ?? 'preview',
    payload.platformTag
  );
  const isNativeProvenance = provenanceLabel.startsWith('Native');

  const activeSampled = downsampleFrames(payload.activeFrames, 120);
  const baselineSampled = downsampleFrames(payload.baselineFrames, 120);

  // Build compact v0.2 SceneGraph visual snapshot (positions in Three.js Y-up + PBR hex palette)
  let compactSceneGraph: {
    name: string;
    dof: number;
    bodies: Array<{
      id: number;
      parent: number;
      name: string;
      pos: number[];
      robot: boolean;
      color: string;
      radius: number;
    }>;
  } | null = null;

  if (payload.sceneGraph && payload.sceneGraph.bodies.length > 0) {
    const sg = payload.sceneGraph;
    const fkPoses = payload.isLiveSceneGraph
      ? (payload.bodyPosesF32 ?? null)
      : evaluateSceneGraphFK(sg, payload.jointQpos ?? {});
    const geomByBody = new Map<number, { color: string; radius: number }>();
    for (const g of sg.geoms) {
      if (!g.is_visual || g.geom_type === 'plane') continue;
      if (geomByBody.has(g.body_id)) continue;
      const r = Math.round(Math.max(0, Math.min(1, g.rgba[0])) * 255);
      const gr = Math.round(Math.max(0, Math.min(1, g.rgba[1])) * 255);
      const bl = Math.round(Math.max(0, Math.min(1, g.rgba[2])) * 255);
      const hex = `#${r.toString(16).padStart(2, '0')}${gr.toString(16).padStart(2, '0')}${bl.toString(16).padStart(2, '0')}`;
      const rad = Math.max(0.025, Math.min(0.14, g.size[0] || 0.055));
      geomByBody.set(g.body_id, { color: hex, radius: Number(rad.toFixed(3)) });
    }

    compactSceneGraph = {
      name: sg.scene_name,
      dof: sg.joints.length,
      bodies: sg.bodies
        .filter((b) => b.body_id !== 0)
        .map((b) => {
          const off = b.body_id * 7;
          const hasPose = fkPoses !== null && off + 2 < fkPoses.length;
          const px = hasPose ? fkPoses[off]! : b.initial_pos[0];
          const py = hasPose ? fkPoses[off + 1]! : b.initial_pos[1];
          const pz = hasPose ? fkPoses[off + 2]! : b.initial_pos[2];
          // Map MuJoCo Z-up (x, y, z) -> Y-up (x, z, -y) for lightweight 2D canvas projection
          const visual = geomByBody.get(b.body_id);
          return {
            id: b.body_id,
            parent: b.parent_id,
            name: b.name,
            pos: [
              Number(safeFinite(px).toFixed(3)),
              Number(safeFinite(pz).toFixed(3)),
              Number(safeFinite(-py).toFixed(3)),
            ],
            robot: b.is_robot_link,
            color: visual?.color ?? (b.is_robot_link ? '#EFF2F6' : '#06B6D4'),
            radius: visual?.radius ?? 0.045,
          };
        }),
    };
  }

  const displayTitle = payload.sceneGraph ? payload.sceneGraph.scene_name : payload.scene.exportTitle;

  const compactData = {
    title: displayTitle,
    subtitle: payload.scene.subtitle,
    provenance: provenanceLabel,
    duration_s: safeFinite(payload.scene.duration_s, 5.0),
    primaryEntity: payload.scene.primaryDynamicEntity,
    activeBranchName: payload.activeBranchName,
    baselineBranchName: payload.baselineBranchName,
    diff: payload.diff,
    sceneGraph: compactSceneGraph,
    active: activeSampled.map((f) => ({
      t: Number(safeFinite(f.t_s).toFixed(3)),
      bodies: f.bodies.map((b) => ({
        e: b.entity,
        p: b.pos.map((n) => Number(safeFinite(n).toFixed(3))),
        v: b.lin_vel.map((n) => Number(safeFinite(n).toFixed(3))),
      })),
      f: Number(safeFinite(f.telemetry.contact_force_n).toFixed(2)),
      s: Number(safeFinite(f.telemetry.speed_mps).toFixed(2)),
    })),
    baseline: baselineSampled.map((f) => ({
      t: Number(safeFinite(f.t_s).toFixed(3)),
      bodies: f.bodies.map((b) => ({
        e: b.entity,
        p: b.pos.map((n) => Number(safeFinite(n).toFixed(3))),
      })),
      f: Number(safeFinite(f.telemetry.contact_force_n).toFixed(2)),
    })),
  };

  const jsonSafe = serializeSafeJsonForScript(compactData);
  const maxDispText = safeFinite(payload.diff.maxDisplacementCm).toFixed(1);
  const peakForceText = safeFinite(payload.diff.peakContactBranchN).toFixed(1);

  return `<!DOCTYPE html>
<html lang="en" data-theme="${safeTheme}">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>${escapeHtml(displayTitle)} — Actua Standalone Viewer</title>
<style>
  :root,[data-theme="dark"]{--bg-center:#1C2230;--bg-mid:#11151E;--bg-edge:#0B0E14;--glass:rgba(17,20,26,0.82);--border:rgba(255,255,255,0.12);--text:#E6E9EF;--muted:#9AA4B2;--human:#06B6D4;--agent:#8B5CF6;--force:#F59E0B;--ok:#10B981;}
  [data-theme="light"]{--bg-center:#FFFFFF;--bg-mid:#F1F4F8;--bg-edge:#E3E8F0;--glass:rgba(255,255,255,0.86);--border:rgba(15,23,42,0.12);--text:#111827;--muted:#4B5563;--human:#0891B2;--agent:#7C3AED;--force:#D97706;--ok:#059669;}
  *{box-sizing:border-box;margin:0;padding:0;}
  html,body{width:100%;height:100%;overflow:hidden;font-family:Inter,-apple-system,sans-serif;color:var(--text);background:radial-gradient(ellipse 75% 65% at 50% 44%,var(--bg-center) 0%,var(--bg-mid) 58%,var(--bg-edge) 100%);}
  canvas{width:100%;height:100%;display:block;cursor:grab;}
  .glass{background:var(--glass);backdrop-filter:blur(12px);border:1px solid var(--border);border-radius:8px;}
  .mono{font-family:'JetBrains Mono',ui-monospace,monospace;font-variant-numeric:tabular-nums;}
  .title-pill{position:fixed;top:16px;left:16px;padding:8px 12px;display:flex;flex-direction:column;gap:4px;}
  .prov-badge{display:inline-flex;align-items:center;gap:5px;width:fit-content;padding:1px 7px;border-radius:999px;font-size:10px;border:1px solid var(--border);color:${isNativeProvenance ? 'var(--ok)' : 'var(--human)'};}
  .top-right{position:fixed;top:16px;right:16px;padding:4px 6px;display:flex;gap:6px;}
  .diff-card{position:fixed;top:64px;right:16px;width:246px;padding:10px;font-size:11px;}
  .scrubber{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);width:min(740px,calc(100% - 32px));padding:8px 12px;display:flex;flex-direction:column;gap:7px;}
  .row{display:flex;align-items:center;justify-content:space-between;gap:8px;}
  button{background:transparent;color:var(--text);border:1px solid var(--border);border-radius:5px;padding:4px 9px;font-size:11px;cursor:pointer;}
  button.active{border-color:var(--human);color:var(--human);}
  .track{flex:1;height:6px;background:rgba(148,163,184,0.22);border-radius:3px;cursor:pointer;overflow:hidden;}
  .fill{height:100%;background:var(--human);width:0%;}
</style>
</head>
<body>
<canvas id="c"></canvas>
<div class="title-pill glass">
  <div style="font-weight:600;font-size:12.5px;">${escapeHtml(displayTitle)}</div>
  <div style="display:flex;align-items:center;gap:8px;font-size:10.5px;color:var(--muted);">
    <span>Actua Standalone Interactive Replay · Zero Dependencies</span>
    <span class="prov-badge mono" data-provenance="${escapeHtml(provenanceLabel)}">${escapeHtml(provenanceLabel)}</span>
  </div>
</div>
<div class="top-right glass">
  <button id="btnTheme">Theme</button>
  <button id="btnReset">Reset View</button>
</div>
<div class="diff-card glass">
  <div style="font-size:10px;text-transform:uppercase;letter-spacing:0.06em;color:var(--muted);margin-bottom:5px;">Intervention Diff</div>
  <div class="mono" style="margin-bottom:4px;">Max Δpos: <span style="color:var(--human);">+${maxDispText} cm</span></div>
  <div class="mono" style="margin-bottom:4px;">Peak Force: <span style="color:var(--force);">${peakForceText} N</span></div>
  <div style="color:var(--muted);line-height:1.35;">${escapeHtml(payload.diff.summary)}</div>
</div>
<div class="scrubber glass">
  <div class="row">
    <div style="display:flex;gap:5px;">
      <button id="bMain">Main Baseline</button>
      <button id="bBranch" class="active">${escapeHtml(payload.activeBranchName)}</button>
      <button id="bGhost" class="active">Overlay Ghost</button>
    </div>
    <span class="mono" style="font-size:11px;" id="clk">00:00.000</span>
  </div>
  <div class="row">
    <button id="bPlay" aria-label="Pause" style="display:inline-flex;align-items:center;justify-content:center;width:28px;padding:4px 0;"><svg width="12" height="12" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><rect x="3" y="2.5" width="3.5" height="11" rx="0.8"/><rect x="9.5" y="2.5" width="3.5" height="11" rx="0.8"/></svg></button>
    <div class="track" id="trk"><div class="fill" id="fil"></div></div>
  </div>
</div>
<script>
const DATA=${jsonSafe};
const canvas=document.getElementById('c');
const ctx=canvas.getContext('2d');
const elClk=document.getElementById('clk');
const elFil=document.getElementById('fil');
const elPlay=document.getElementById('bPlay');
const elMain=document.getElementById('bMain');
const elBranch=document.getElementById('bBranch');
const elGhost=document.getElementById('bGhost');
const elTheme=document.getElementById('btnTheme');
const elReset=document.getElementById('btnReset');
const elTrk=document.getElementById('trk');
let yaw=0.65,pitch=0.45,dist=2.4,playing=true,useMain=false,ghost=true,idx=0,drag=null;
function proj(p,w,h){const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);const x1=p[0]*cy-p[2]*sy,z1=p[0]*sy+p[2]*cy,y2=(p[1]-0.24)*cp-z1*sp,z2=(p[1]-0.24)*sp+z1*cp+dist;if(z2<0.2)return null;const s=Math.min(w,h)*1.1/z2;return {x:w*0.5+x1*s,y:h*0.54-y2*s,s};}
function getFramePair(index){
  const aLen=DATA.active.length,bLen=DATA.baseline.length;
  if(aLen===0&&bLen===0)return {af:null,bf:null,pct:0};
  const safeAIdx=aLen>0?Math.max(0,Math.min(aLen-1,index)):0;
  const frac=aLen>1?safeAIdx/(aLen-1):0;
  const safeBIdx=bLen>1?Math.max(0,Math.min(bLen-1,Math.round(frac*(bLen-1)))):0;
  return {af:aLen>0?DATA.active[safeAIdx]:null,bf:bLen>0?DATA.baseline[safeBIdx]:null,pct:aLen>1?frac*100:(aLen===1?100:0)};
}
function render(){
  const dpr=devicePixelRatio||1,w=Math.max(1,innerWidth),h=Math.max(1,innerHeight);
  if(canvas.width!==Math.floor(w*dpr)||canvas.height!==Math.floor(h*dpr)){canvas.width=Math.floor(w*dpr);canvas.height=Math.floor(h*dpr);}
  ctx.save();ctx.scale(dpr,dpr);ctx.clearRect(0,0,w,h);
  const dark=document.documentElement.dataset.theme!=='light';
  const baseBg=ctx.createLinearGradient(0,0,0,h);
  baseBg.addColorStop(0,dark?'#11151E':'#F1F4F8');baseBg.addColorStop(1,dark?'#0B0E14':'#E3E8F0');
  ctx.fillStyle=baseBg;ctx.fillRect(0,0,w,h);
  const bg=ctx.createRadialGradient(w*0.5,h*0.44,10,w*0.5,h*0.44,Math.max(w,h)*0.72);
  bg.addColorStop(0,dark?'rgba(28,34,48,0.92)':'rgba(255,255,255,0.95)');bg.addColorStop(0.58,dark?'rgba(17,21,30,0.45)':'rgba(241,244,248,0.45)');bg.addColorStop(1,'rgba(0,0,0,0)');
  ctx.fillStyle=bg;ctx.fillRect(0,0,w,h);
  ctx.strokeStyle=dark?'rgba(255,255,255,0.06)':'rgba(15,23,42,0.08)';
  for(let i=-5;i<=5;i++){const v=i*0.25;const a=proj([-1.25,0,v],w,h),b=proj([1.25,0,v],w,h);if(a&&b){ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();}const c=proj([v,0,-1.25],w,h),d=proj([v,0,1.25],w,h);if(c&&d){ctx.beginPath();ctx.moveTo(c.x,c.y);ctx.lineTo(d.x,d.y);ctx.stroke();}}
  if(DATA.sceneGraph&&Array.isArray(DATA.sceneGraph.bodies)&&DATA.sceneGraph.bodies.length>0){
    const byId={};for(const sb of DATA.sceneGraph.bodies){byId[sb.id]=sb;}
    for(const sb of DATA.sceneGraph.bodies){
      const sp=proj([sb.pos[0],0.002,sb.pos[2]],w,h);
      if(sp){ctx.fillStyle=dark?'rgba(0,0,0,0.32)':'rgba(15,23,42,0.14)';ctx.beginPath();ctx.ellipse(sp.x,sp.y,Math.max(6,sb.radius*sp.s*0.9),Math.max(3,sb.radius*sp.s*0.42),0,0,Math.PI*2);ctx.fill();}
    }
    for(const sb of DATA.sceneGraph.bodies){
      const parent=byId[sb.parent];
      if(parent&&sb.robot&&parent.robot){
        const p0=proj(parent.pos,w,h),p1=proj(sb.pos,w,h);
        if(p0&&p1){ctx.strokeStyle=sb.color;ctx.lineWidth=Math.max(4,sb.radius*p0.s*0.7);ctx.lineCap='round';ctx.beginPath();ctx.moveTo(p0.x,p0.y);ctx.lineTo(p1.x,p1.y);ctx.stroke();}
      }
    }
    for(const sb of DATA.sceneGraph.bodies){
      const p=proj(sb.pos,w,h);if(!p)continue;
      const r=Math.max(5,Math.min(26,sb.radius*p.s*0.65));
      ctx.fillStyle=sb.color;ctx.strokeStyle=dark?'rgba(255,255,255,0.28)':'rgba(15,23,42,0.25)';ctx.lineWidth=1.2;
      ctx.beginPath();ctx.arc(p.x,p.y,r,0,Math.PI*2);ctx.fill();ctx.stroke();
    }
  }
  const pair=getFramePair(idx);
  const cur=useMain?(pair.bf||pair.af):(pair.af||pair.bf);
  if(ghost&&!useMain&&pair.bf){for(const b of pair.bf.bodies){if(b.e==='floor'||b.e==='ramp'||b.e==='test_plate'||b.e==='table')continue;const p=proj(b.p,w,h);if(!p)continue;ctx.save();ctx.setLineDash([3,3]);ctx.strokeStyle='rgba(148,163,184,0.65)';ctx.beginPath();ctx.arc(p.x,p.y,14,0,Math.PI*2);ctx.stroke();ctx.restore();}}
  if(cur){for(const b of cur.bodies){const p=proj(b.p,w,h);if(!p)continue;const isPri=b.e===DATA.primaryEntity;ctx.fillStyle=isPri?'rgba(6,182,212,0.28)':'rgba(148,163,184,0.18)';ctx.strokeStyle=isPri?'#06B6D4':'rgba(148,163,184,0.55)';ctx.lineWidth=isPri?2:1;const r=isPri?16:8;ctx.beginPath();ctx.arc(p.x,p.y,r,0,Math.PI*2);ctx.fill();ctx.stroke();}}
  ctx.restore();
  const tVal=cur&&Number.isFinite(cur.t)?cur.t:0;
  if(elClk)elClk.textContent=tVal.toFixed(3)+'s / '+DATA.duration_s.toFixed(2)+'s';
  if(elFil)elFil.style.width=pair.pct.toFixed(2)+'%';
}
canvas.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY};});
addEventListener('pointermove',e=>{if(!drag)return;yaw-=(e.clientX-drag.x)*0.008;pitch=Math.max(0.1,Math.min(1.4,pitch+(e.clientY-drag.y)*0.007));drag={x:e.clientX,y:e.clientY};});
addEventListener('pointerup',()=>{drag=null;});
canvas.addEventListener('wheel',e=>{dist=Math.max(1.0,Math.min(5.0,dist+e.deltaY*0.002));});
function setPlayIcon(isPlaying){if(!elPlay)return;elPlay.textContent='';elPlay.setAttribute('aria-label',isPlaying?'Pause':'Play');const ns='http://www.w3.org/2000/svg';const svg=document.createElementNS(ns,'svg');svg.setAttribute('width','12');svg.setAttribute('height','12');svg.setAttribute('viewBox','0 0 16 16');svg.setAttribute('fill','currentColor');svg.setAttribute('aria-hidden','true');if(isPlaying){for(const x of ['3','9.5']){const r=document.createElementNS(ns,'rect');r.setAttribute('x',x);r.setAttribute('y','2.5');r.setAttribute('width','3.5');r.setAttribute('height','11');r.setAttribute('rx','0.8');svg.appendChild(r);}}else{const p=document.createElementNS(ns,'path');p.setAttribute('d','M4 2.8v10.4L13.2 8 4 2.8z');svg.appendChild(p);}elPlay.appendChild(svg);}
if(elPlay)elPlay.onclick=()=>{playing=!playing;setPlayIcon(playing);render();};
if(elMain)elMain.onclick=()=>{useMain=true;elMain.classList.add('active');if(elBranch)elBranch.classList.remove('active');render();};
if(elBranch)elBranch.onclick=()=>{useMain=false;elBranch.classList.add('active');if(elMain)elMain.classList.remove('active');render();};
if(elGhost)elGhost.onclick=()=>{ghost=!ghost;elGhost.classList.toggle('active',ghost);render();};
if(elTheme)elTheme.onclick=()=>{const el=document.documentElement;el.dataset.theme=el.dataset.theme==='dark'?'light':'dark';render();};
if(elReset)elReset.onclick=()=>{yaw=0.65;pitch=0.45;dist=2.4;render();};
if(elTrk)elTrk.onclick=e=>{const r=e.currentTarget.getBoundingClientRect();if(r.width<=0||DATA.active.length<=1)return;const ratio=Math.max(0,Math.min(1,(e.clientX-r.left)/r.width));idx=Math.round(ratio*(DATA.active.length-1));render();};
let last=performance.now();
function loop(ts){if(playing&&DATA.active.length>1&&ts-last>38){idx=(idx+1)%DATA.active.length;last=ts;}render();requestAnimationFrame(loop);}
render();
requestAnimationFrame(loop);
</script>
</body>
</html>`;
}

export function downloadHtmlSnapshot(filename: string, html: string): void {
  const blob = new Blob([html], { type: 'text/html;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

/**
 * Deterministic non-cryptographic hex digest fallback for offline Preview manifest files.
 * Strictly tagged as Preview so it is never confused with authoritative Native Rust SHA-256.
 */
function computeDeterministicHexDigest(input: string): string {
  let h1 = 0xdeadbeef ^ input.length;
  let h2 = 0x41c6ce57 ^ input.length;
  let h3 = 0x9e3779b9 ^ input.length;
  let h4 = 0x85ebca6b ^ input.length;
  for (let i = 0; i < input.length; i++) {
    const ch = input.charCodeAt(i);
    h1 = Math.imul(h1 ^ ch, 2654435761);
    h2 = Math.imul(h2 ^ ch, 1597334677);
    h3 = Math.imul(h3 ^ ch, 2246822519);
    h4 = Math.imul(h4 ^ ch, 3266489917);
  }
  const part = (n: number) => (n >>> 0).toString(16).padStart(8, '0');
  const half = `${part(h1)}${part(h2)}${part(h3)}${part(h4)}`;
  return `${half}${part(h1 ^ h3)}${part(h2 ^ h4)}${part(h1 + h2)}${part(h3 + h4)}`;
}

/**
 * Generates an honest offline Preview dataset bundle / manifest for LeRobot, RLDS, or ActuaBundle.
 * Never spoofs 'native' authority or a Native server filesystem path.
 */
export function buildOfflineDatasetPreviewExport(options: {
  format: DatasetExportFormat;
  scene: SceneDefinition;
  branch: TimelineBranch;
  frames: SimFrame[];
  diff: BranchDiffSummary;
  includeCameras: boolean;
}): { filename: string; jsonText: string; result: ExportResultMsg } {
  const episodeSteps = options.frames.length;
  let humanSteps = 0;
  for (const span of options.branch.takeover_spans) {
    humanSteps += Math.max(0, Math.round(span.end_step - span.start_step));
  }
  if (humanSteps === 0 && options.branch.perturbations.length > 0) {
    humanSteps = Math.min(episodeSteps, options.branch.perturbations.length * 12);
  }
  humanSteps = Math.min(episodeSteps, humanSteps);

  const safeBranchSlug = options.branch.id.replace(/[^a-zA-Z0-9_-]/g, '_');
  const ext =
    options.format === 'actuabundle'
      ? 'actuabundle.json'
      : options.format === 'lerobot'
        ? 'lerobot.preview.json'
        : 'rlds.preview.json';
  const filename = `${options.scene.id}-${safeBranchSlug}.${ext}`;

  const manifest = {
    schema: 'actua.dataset.preview/0.3.0',
    provenance: 'preview',
    authority: 'preview',
    note: 'Browser offline preview export (connect to actua-server for authoritative Native Parquet/MP4/RLDS/ActuaBundle export).',
    format: options.format,
    include_cameras: options.includeCameras,
    scene_id: options.scene.id,
    branch_id: options.branch.id,
    branch_name: options.branch.name,
    episode_steps: episodeSteps,
    human_intervention_steps: humanSteps,
    takeover_spans: options.branch.takeover_spans,
    perturbations: options.branch.perturbations,
    diff: options.diff,
    sampled_frames: downsampleFrames(options.frames, 60).map((f) => ({
      step: f.step,
      t_s: Number(safeFinite(f.t_s).toFixed(4)),
      is_human_intervention:
        f.replayControlState === 'HUMAN_TAKEOVER' || f.replayControlState === 'POLICY_UNDER_PERTURBATION',
      ee_pos: f.eePos ?? null,
      gripper_open: f.gripperOpen ?? null,
    })),
  };

  const jsonText = JSON.stringify(manifest, null, 2);
  const sha256 = computeDeterministicHexDigest(jsonText);

  return {
    filename,
    jsonText,
    result: {
      type: 'export_result',
      format: options.format,
      ok: true,
      output_path: `preview://local-download/${filename}`,
      episode_steps: episodeSteps,
      human_intervention_steps: humanSteps,
      sha256,
    },
  };
}

export function downloadJsonSnapshot(filename: string, jsonText: string): void {
  if (typeof document === 'undefined' || typeof Blob === 'undefined' || typeof URL === 'undefined') {
    return;
  }
  const blob = new Blob([jsonText], { type: 'application/json;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
