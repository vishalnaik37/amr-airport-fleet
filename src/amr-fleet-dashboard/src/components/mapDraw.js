import { COL } from '../constants.js';
import { viewBox } from '../sim/airport.js';

/*
 * Canvas drawing of the airport (world metres, x east, y north) for the planned-fleet simulation and the
 * replays. Geometry is drawn in world units through a flipped transform; text in screen units.
 */
const FONT = '"IBM Plex Sans", sans-serif';
const MONO = '"IBM Plex Mono", monospace';

// where the scene's buildings and aircraft are (airside_layout.yaml comments; scene/airport_scene_v5.usd)
const TERMINAL = { x0: -60, x1: 62, y0: -23.2, y1: 46.6 };
const AIRCRAFT = [{ x: -62.3, y: 81 }, { x: -17.1, y: 81 }, { x: 24.4, y: 81 }];

let mapImg = null, mapSrc = '';
function mapImage(src) {
  if (src !== mapSrc) { mapSrc = src; mapImg = new Image(); mapImg.src = src; }
  return mapImg && mapImg.complete && mapImg.naturalWidth ? mapImg : null;
}

/** World <-> canvas (CSS px) for a view at a given canvas width. */
export function transformFor(view, width) {
  const vb = viewBox(view);
  const s = width / vb.W;
  const k = vb.k * s;
  return {
    k, H: vb.H * s, vb,
    toPx: (x, y) => [(x - vb.x0) * k, (vb.y1 - y) * k],
    toWorld: (px, py) => [px / k + vb.x0, vb.y1 - py / k],
  };
}

function plane(ctx, cx, cy) {
  // schematic narrow-body aircraft, nose north, about 36 m span and 38 m long
  ctx.beginPath();
  ctx.moveTo(cx, cy + 19);
  ctx.quadraticCurveTo(cx + 2.2, cy + 15, cx + 2, cy + 6);
  ctx.lineTo(cx + 18, cy - 2); ctx.lineTo(cx + 18, cy - 4.5); ctx.lineTo(cx + 2, cy - 1.5);
  ctx.lineTo(cx + 1.5, cy - 12); ctx.lineTo(cx + 7, cy - 16); ctx.lineTo(cx + 7, cy - 18); ctx.lineTo(cx, cy - 16.5);
  ctx.lineTo(cx - 7, cy - 18); ctx.lineTo(cx - 7, cy - 16); ctx.lineTo(cx - 1.5, cy - 12);
  ctx.lineTo(cx - 2, cy - 1.5); ctx.lineTo(cx - 18, cy - 4.5); ctx.lineTo(cx - 18, cy - 2); ctx.lineTo(cx - 2, cy + 6);
  ctx.quadraticCurveTo(cx - 2.2, cy + 15, cx, cy + 19);
  ctx.closePath();
  ctx.fill();
}

function drawWorld(ctx, sim, T, dpr) {
  const A = sim.A, V = A.V, px = 1 / T.k; // one CSS pixel in metres
  const vb = T.vb;
  ctx.setTransform(T.k * dpr, 0, 0, -T.k * dpr, -vb.x0 * T.k * dpr, vb.y1 * T.k * dpr);

  ctx.fillStyle = '#1b1e22';
  ctx.fillRect(vb.x0, vb.y0, vb.x1 - vb.x0, vb.y1 - vb.y0);
  // terminal
  ctx.fillStyle = '#262a30';
  ctx.fillRect(TERMINAL.x0, TERMINAL.y0, TERMINAL.x1 - TERMINAL.x0, TERMINAL.y1 - TERMINAL.y0);
  // aircraft on the stands
  ctx.fillStyle = 'rgba(201,206,212,.10)';
  AIRCRAFT.forEach((a) => plane(ctx, a.x, a.y));
  // SLAM map: walls and obstacles
  const img = mapImage(`${import.meta.env.BASE_URL}data/${A.map.image}`);
  if (img) {
    ctx.save();
    ctx.scale(1, -1);
    ctx.globalAlpha = 0.75;
    ctx.drawImage(img, A.map.x0, -A.map.y1, A.map.x1 - A.map.x0, A.map.y1 - A.map.y0);
    ctx.restore();
  }

  // lanes: one stroke per lane (a two-way pair once); dock zones amber, red while a robot holds them
  const held = {};
  for (const g in A.groups) held[g] = sim.groupHolder(g) != null;
  const drawn = new Set();
  ctx.lineCap = 'round';
  for (const k in A.lanes) {
    const e = A.lanes[k];
    const key = e.twoWay ? [Math.min(e.from, e.to), Math.max(e.from, e.to)].join('-') : k;
    if (drawn.has(key)) continue;
    drawn.add(key);
    const a = V[e.from], b = V[e.to];
    const main = Math.abs(a.y - b.y) < 0.01 && (Math.abs(a.y - A.lane1_y) < 0.01 || Math.abs(a.y - A.lane2_y) < 0.01);
    ctx.strokeStyle = e.mutex ? (held[e.mutex] ? 'rgba(238,75,67,.55)' : 'rgba(217,162,31,.28)')
      : e.speed > 0 ? '#2f3a33' : e.twoWay ? '#30353c' : '#2b3036';
    ctx.lineWidth = main ? 2.4 : e.twoWay ? 1.3 : 1.6;
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
  }
  // direction chevrons on the one-way lanes, about every 60 px
  ctx.strokeStyle = '#8c7a2a'; ctx.lineWidth = 1.2 * px;
  const step = 60 * px, ch = 3 * px;
  for (const k in A.lanes) {
    const e = A.lanes[k];
    if (e.twoWay || e.len < step * 0.6) continue;
    const a = V[e.from], b = V[e.to], hx = (b.x - a.x) / e.len, hy = (b.y - a.y) / e.len;
    for (let s = Math.min(step / 2, e.len / 2); s < e.len - 1; s += step) {
      const x = a.x + hx * s, y = a.y + hy * s;
      ctx.beginPath();
      ctx.moveTo(x - hx * ch - hy * ch, y - hy * ch + hx * ch);
      ctx.lineTo(x, y);
      ctx.lineTo(x - hx * ch + hy * ch, y - hy * ch - hx * ch);
      ctx.stroke();
    }
  }
  // bays (each with a charger), docks, stand load boxes
  for (const b of A.bays) {
    const v = V[b.v];
    const used = b.id <= A.fleetBays.length;        // the east depot is not used by the 10-AMR fleet
    ctx.strokeStyle = used ? 'rgba(37,180,107,.55)' : 'rgba(138,144,153,.35)'; ctx.lineWidth = 1 * px;
    ctx.strokeRect(v.x - 0.8, v.y - 0.8, 1.6, 1.6);
  }
  for (const d of A.docks) {
    const v = V[d.v];
    ctx.fillStyle = d.kind === 'dep' ? 'rgba(217,162,31,.35)' : 'rgba(139,92,246,.4)';
    ctx.fillRect(v.x - 1.4, v.y - 1.6, 2.8, 3.2);
  }
  for (const s of A.stands) {
    const v = V[s.load];
    ctx.strokeStyle = s.kind === 'arrival' ? '#8b5cf6' : '#d9a21f'; ctx.lineWidth = 1.2 * px;
    ctx.setLineDash([3 * px, 2 * px]);
    ctx.strokeRect(v.x - 1.6, v.y - 1.2, 3.2, 3.2);
    ctx.setLineDash([]);
  }

  // labels (screen space)
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const label = (text, x, y, color = '#7d858e', size = 11, align = 'center', weight = 500) => {
    const [sx, sy] = T.toPx(x, y);
    if (sx < -60 || sx > vb.W * (T.k / vb.k) + 60) return;
    ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; ctx.textAlign = align;
    ctx.fillText(text, sx, sy);
  };
  const small = T.k < 7;
  label('Terminal', (TERMINAL.x0 + TERMINAL.x1) / 2, 10, '#59616a', 13);
  label('Lane 1 ← west', -30, A.lane1_y - 2.6, '#8a919a', 10.5, 'left', 400);
  label('Lane 2 → east', -30, A.lane2_y + 1.4, '#8a919a', 10.5, 'left', 400);
  for (const s of A.stands) {
    const v = V[s.load];
    label(`Stand ${s.id} · ${s.kind}`, v.x + 2, v.y + 3.2, s.kind === 'arrival' ? '#a78bfa' : '#d9a21f', 11.5);
  }
  for (const d of A.docks) {
    const v = V[d.v];
    const name = d.kind === 'dep' ? 'makeup_1 · hatch (departure bags)' : 'reclaim_1 (arrival bags)';
    label(name, v.x - 2.2, v.y - 0.6, d.kind === 'dep' ? '#d9a21f' : '#a78bfa', small ? 10 : 11.5, 'right');
  }
  label('North lot · 6 bays', 58, 64.5, '#25b46b', 10.5);
  label('West lot · 4 bays', -78, 66, '#25b46b', 10.5);
  label('Depot · 30 bays, not used (fleet of 10)', 83.5, 46.8, '#7d858e', 10.5);
  label('Connect_East', 106.5, 12, '#59616a', 10, 'left', 400);
  label('Forecourt', 0, -30.5, '#59616a', 10.5);
  for (const g in A.groups) {
    if (!held[g]) continue;
    const h = sim.robots[sim.groupHolder(g)];
    const v = V[[...A.groups[g].vertices][0]];
    // north group: under Lane 1 inside the terminal's top edge; south group: above the forecourt
    const north = v.y > 0;
    label(`${g.replace('dock_', 'dock zone ')}: ${h.name}`, v.x - 2.5, north ? v.y - 4.6 : v.y + 3.5, '#ee4b43', 10.5, 'right', 600);
  }
}

function drawRobot(ctx, T, r, col, dpr) {
  const [sx, sy] = T.toPx(r.x, r.y);
  const scale = Math.max(T.k, 11 / 1.43); // true size, but at least 11 px long
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.translate(sx, sy);
  ctx.rotate(-r.th);
  ctx.fillStyle = col;
  ctx.strokeStyle = 'rgba(0,0,0,.7)';
  ctx.lineWidth = 0.9;
  // body: 0.41 m ahead of base_link, 1.02 m behind, 0.33 m each side
  ctx.beginPath();
  ctx.rect(-1.02 * scale, -0.33 * scale, 1.43 * scale, 0.66 * scale);
  ctx.fill(); ctx.stroke();
  ctx.fillStyle = 'rgba(0,0,0,.6)';
  ctx.fillRect(0.41 * scale - 2.6, -1.6, 1.8, 3.2);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return [sx, sy];
}

function ring(ctx, sx, sy, rad, color, dashed) {
  ctx.beginPath();
  ctx.arc(sx, sy, rad, 0, Math.PI * 2);
  ctx.strokeStyle = color; ctx.lineWidth = 1.6;
  ctx.setLineDash(dashed ? [3, 2.5] : []);
  ctx.stroke();
  ctx.setLineDash([]);
}

function polyline(ctx, T, pts, color, dash, width = 2) {
  if (pts.length < 2) return;
  ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.beginPath();
  pts.forEach((p, i) => { const [x, y] = T.toPx(p.x, p.y); if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y); });
  ctx.stroke(); ctx.setLineDash([]);
}

export function drawMap(ctx, sim, selected, T, dpr) {
  drawWorld(ctx, sim, T, dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const sel = selected != null ? sim.robots[selected] : null;
  if (sel) {
    if (sim.trail) polyline(ctx, T, sim.trail(sel), 'rgba(60,195,240,.45)', [], 1.5);
    polyline(ctx, T, sim.pathAhead(sel), '#3cc3f0', [2, 3]);
  }
  for (const r of sim.robots) {
    if (r === sel) continue;
    const [sx, sy] = drawRobot(ctx, T, r, COL[sim.classify(r)], dpr);
    if (r.state === 'action') ring(ctx, sx, sy, 9, r.load === 'arr' || (r.task && r.task.kind === 'arr') ? COL.arr : COL.dep, true);
    if (r.state === 'error') ring(ctx, sx, sy, 10, COL.error, false);
    if (sim.robots.length <= 6) {
      ctx.fillStyle = '#c9cdd3'; ctx.font = `500 10.5px ${MONO}`; ctx.textAlign = 'left';
      ctx.fillText(r.name, sx + 9, sy - 7);
    }
  }
  if (sel) {
    const [sx, sy] = drawRobot(ctx, T, sel, COL[sim.classify(sel)], dpr);
    ring(ctx, sx, sy, 11, '#3cc3f0', false);
    ctx.fillStyle = '#3cc3f0'; ctx.font = `500 11px ${MONO}`; ctx.textAlign = 'left';
    ctx.fillText(sel.name, sx + 14, sy - 10);
  }
}
