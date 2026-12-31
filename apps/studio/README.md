# Actua Studio (`apps/studio`)

Lightweight **Vite + TypeScript + Three.js** Web 3D physics viewport, Event-Sourced branching timeline, live telemetry panel, Mode C embodied Robot Camera PiP & Joint/Grasp Telemetry, and dual data-source studio implementing Actua Phase 1–2 (M1–M2) — *Precision Kinetic Instrument*.

## Quick Start

```bash
cd apps/studio
npm install
npm run dev
```

Open `http://localhost:5173/`. Without a running `actua-server` backend, Studio automatically boots into **Offline Demo Replay (`Preview`)** mode with Example A (Inclined Plane Slider Collision), Example B (L-Bracket Multi-Branch Drop), and Example C (Embodied Tabletop Grasp Preview).

## Scripts

```bash
npm run typecheck   # npx tsc --noEmit
npm test            # vitest run
npm run build       # tsc --noEmit && vite build
npm run preview     # serve built production bundle
```

## Standalone Viewer Mode (Zero-Chrome First)

Append URL parameters to open the read-only standalone viewer (≥88% viewport area):

- `?mode=viewer` or `?standalone=1`
- Optional deep-link parameters: `&scene=A|B|C`, `&theme=dark|light`, `&branch=<branch_id>`, `&ghost=1|0`, `&ws=ws://127.0.0.1:7310/ws/studio`

You can also click **Viewer** in the top bar to preview Zero-Chrome mode or **Export HTML** to download a self-contained zero-dependency interactive `.html` replay snapshot.

## Live WebSocket Protocol (for `actua-server` / SimCore Alignment)

- Protocol types & codec: `apps/studio/src/protocol/types.ts` (M1 8 server + 4 client messages, plus M2 optional `camera_pip_frame`, `joint_telemetry_frame`, and `policy_status`)
- `200ms` (`100–500ms`) authority/takeover handoff blender: `apps/studio/src/protocol/handoff.ts`
- Live WebSocket client with reconnect, strict runtime validation, & offline downgrade: `apps/studio/src/protocol/wsClient.ts`
- Mode C Robot Camera PiP (Wrist / 3rd View / Turbo & Viridis Depth): `apps/studio/src/viewport/cameraPip.ts`
- Mode C Joint & Grasp Telemetry (limits, torque saturation `>=85%` Amber / `>=100%` Crimson, EE error mm, Grasp Slip): `apps/studio/src/telemetry/jointTelemetry.ts`
