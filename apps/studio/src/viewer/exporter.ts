import { BranchDiffSummary, SceneDefinition, SimFrame } from '../sim/types';
import { StudioTheme } from '../ui/theme';

export interface StandaloneExportPayload {
  scene: SceneDefinition;
  theme: StudioTheme;
  activeBranchName: string;
  baselineBranchName: string;
  activeFrames: SimFrame[];
  baselineFrames: SimFrame[];
  diff: BranchDiffSummary;
}

function downsampleFrames(frames: SimFrame[], targetCount = 120): SimFrame[] {
  if (frames.length <= targetCount) return frames;
  const out: SimFrame[] = [];
  const last = frames.length - 1;
  for (let i = 0; i < targetCount; i++) {
    const idx = Math.round((i / (targetCount - 1)) * last);
    out.push(frames[idx]!);
  }
  return out;
}

function escapeHtml(raw: string): string {
  return raw
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

/**
 * Generates a self-contained, zero-dependency interactive HTML Standalone Viewer
 * snapshot strictly adhering to Actua's Zero-Chrome First export spec
 * (docs/design/actua-ui-ux-spec.md Section 4).
 */
export function generateStandaloneHtmlSnapshot(payload: StandaloneExportPayload): string {
  const compactData = {
    title: payload.scene.exportTitle,
    subtitle: payload.scene.subtitle,
    duration_s: payload.scene.duration_s,
    primaryEntity: payload.scene.primaryDynamicEntity,
    activeBranchName: payload.activeBranchName,
    baselineBranchName: payload.baselineBranchName,
    diff: payload.diff,
    active: downsampleFrames(payload.activeFrames, 120).map((f) => ({
      t: Number(f.t_s.toFixed(3)),
      bodies: f.bodies.map((b) => ({
        e: b.entity,
        p: b.pos.map((n) => Number(n.toFixed(3))),
        v: b.lin_vel.map((n) => Number(n.toFixed(3))),
      })),
      f: Number(f.telemetry.contact_force_n.toFixed(2)),
      s: Number(f.telemetry.speed_mps.toFixed(2)),
    })),
    baseline: downsampleFrames(payload.baselineFrames, 120).map((f) => ({
      t: Number(f.t_s.toFixed(3)),
      bodies: f.bodies.map((b) => ({
        e: b.entity,
        p: b.pos.map((n) => Number(n.toFixed(3))),
      })),
      f: Number(f.telemetry.contact_force_n.toFixed(2)),
    })),
  };

  const jsonSafe = JSON.stringify(compactData).replace(/</g, '\\u003c');

  return `<!DOCTYPE html>
<html lang="en" data-theme="${payload.theme}">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>${escapeHtml(payload.scene.exportTitle)} — Actua Standalone Viewer</title>
<style>
  :root,[data-theme="dark"]{--bg-top:#12161E;--bg-bot:#0B0D11;--glass:rgba(17,20,26,0.82);--border:rgba(255,255,255,0.12);--text:#E6E9EF;--muted:#9AA4B2;--human:#06B6D4;--agent:#8B5CF6;--force:#F59E0B;--ok:#10B981;}
  [data-theme="light"]{--bg-top:#F7F8FA;--bg-bot:#EAECEF;--glass:rgba(255,255,255,0.86);--border:rgba(15,23,42,0.12);--text:#111827;--muted:#4B5563;--human:#0891B2;--agent:#7C3AED;--force:#D97706;--ok:#059669;}
  *{box-sizing:border-box;margin:0;padding:0;}
  html,body{width:100%;height:100%;overflow:hidden;font-family:Inter,-apple-system,sans-serif;color:var(--text);background:linear-gradient(180deg,var(--bg-top),var(--bg-bot));}
  canvas{width:100%;height:100%;display:block;cursor:grab;}
  .glass{background:var(--glass);backdrop-filter:blur(12px);border:1px solid var(--border);border-radius:8px;}
  .mono{font-family:'JetBrains Mono',ui-monospace,monospace;font-variant-numeric:tabular-nums;}
  .title-pill{position:fixed;top:16px;left:16px;padding:8px 12px;}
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
  <div style="font-weight:600;font-size:12.5px;">${escapeHtml(payload.scene.exportTitle)}</div>
  <div style="font-size:10.5px;color:var(--muted);">Actua Standalone Interactive Replay · Zero Dependencies</div>
</div>
<div class="top-right glass">
  <button id="btnTheme">Theme</button>
  <button id="btnReset">Reset View</button>
</div>
<div class="diff-card glass">
  <div style="font-size:10px;text-transform:uppercase;letter-spacing:0.06em;color:var(--muted);margin-bottom:5px;">Intervention Diff</div>
  <div class="mono" style="margin-bottom:4px;">Max Δpos: <span style="color:var(--human);">+${payload.diff.maxDisplacementCm.toFixed(1)} cm</span></div>
  <div class="mono" style="margin-bottom:4px;">Peak Force: <span style="color:var(--force);">${payload.diff.peakContactBranchN.toFixed(1)} N</span></div>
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
    <button id="bPlay">⏸</button>
    <div class="track" id="trk"><div class="fill" id="fil"></div></div>
  </div>
</div>
<script>
const DATA=${jsonSafe};
const canvas=document.getElementById('c'),ctx=canvas.getContext('2d');
let yaw=0.65,pitch=0.45,dist=2.4,playing=true,useMain=false,ghost=true,idx=0,drag=null;
function proj(p,w,h){const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);const x1=p[0]*cy-p[2]*sy,z1=p[0]*sy+p[2]*cy,y2=(p[1]-0.24)*cp-z1*sp,z2=(p[1]-0.24)*sp+z1*cp+dist;if(z2<0.2)return null;const s=Math.min(w,h)*1.1/z2;return {x:w*0.5+x1*s,y:h*0.54-y2*s,s};}
function render(){
  const dpr=devicePixelRatio||1,w=innerWidth,h=innerHeight;
  if(canvas.width!==w*dpr||canvas.height!==h*dpr){canvas.width=w*dpr;canvas.height=h*dpr;}
  ctx.save();ctx.scale(dpr,dpr);ctx.clearRect(0,0,w,h);
  const dark=document.documentElement.dataset.theme!=='light';
  ctx.strokeStyle=dark?'rgba(255,255,255,0.08)':'rgba(15,23,42,0.10)';
  for(let i=-5;i<=5;i++){const v=i*0.25;const a=proj([-1.25,0,v],w,h),b=proj([1.25,0,v],w,h);if(a&&b){ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();}const c=proj([v,0,-1.25],w,h),d=proj([v,0,1.25],w,h);if(c&&d){ctx.beginPath();ctx.moveTo(c.x,c.y);ctx.lineTo(d.x,d.y);ctx.stroke();}}
  const af=DATA.active[idx],bf=DATA.baseline[idx],cur=useMain?bf:af;
  if(ghost&&!useMain){for(const b of bf.bodies){if(b.e==='floor'||b.e==='ramp'||b.e==='test_plate'||b.e==='table')continue;const p=proj(b.p,w,h);if(!p)continue;ctx.save();ctx.setLineDash([3,3]);ctx.strokeStyle='rgba(148,163,184,0.65)';ctx.beginPath();ctx.arc(p.x,p.y,14,0,Math.PI*2);ctx.stroke();ctx.restore();}}
  for(const b of cur.bodies){const p=proj(b.p,w,h);if(!p)continue;const isPri=b.e===DATA.primaryEntity;ctx.fillStyle=isPri?'rgba(6,182,212,0.28)':'rgba(148,163,184,0.18)';ctx.strokeStyle=isPri?'#06B6D4':'rgba(148,163,184,0.55)';ctx.lineWidth=isPri?2:1;const r=isPri?16:8;ctx.beginPath();ctx.arc(p.x,p.y,r,0,Math.PI*2);ctx.fill();ctx.stroke();}
  ctx.restore();
  document.getElementById('clk').textContent=cur.t.toFixed(3)+'s / '+DATA.duration_s.toFixed(2)+'s';
  document.getElementById('fil').style.width=((idx/(DATA.active.length-1))*100)+'%';
}
canvas.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY};});
addEventListener('pointermove',e=>{if(!drag)return;yaw-=(e.clientX-drag.x)*0.008;pitch=Math.max(0.1,Math.min(1.4,pitch+(e.clientY-drag.y)*0.007));drag={x:e.clientX,y:e.clientY};});
addEventListener('pointerup',()=>{drag=null;});
canvas.addEventListener('wheel',e=>{dist=Math.max(1.0,Math.min(5.0,dist+e.deltaY*0.002));});
document.getElementById('bPlay').onclick=()=>{playing=!playing;document.getElementById('bPlay').textContent=playing?'⏸':'▶';};
document.getElementById('bMain').onclick=()=>{useMain=true;bMain.classList.add('active');bBranch.classList.remove('active');};
document.getElementById('bBranch').onclick=()=>{useMain=false;bBranch.classList.add('active');bMain.classList.remove('active');};
document.getElementById('bGhost').onclick=()=>{ghost=!ghost;bGhost.classList.toggle('active',ghost);};
document.getElementById('btnTheme').onclick=()=>{const el=document.documentElement;el.dataset.theme=el.dataset.theme==='dark'?'light':'dark';};
document.getElementById('btnReset').onclick=()=>{yaw=0.65;pitch=0.45;dist=2.4;};
document.getElementById('trk').onclick=e=>{const r=e.currentTarget.getBoundingClientRect();idx=Math.round(((e.clientX-r.left)/r.width)*(DATA.active.length-1));};
let last=performance.now();
function loop(ts){if(playing&&ts-last>38){idx=(idx+1)%DATA.active.length;last=ts;}render();requestAnimationFrame(loop);}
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
