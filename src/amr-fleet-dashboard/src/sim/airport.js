/*
 * The airport from the Open-RMF nav graph (public/data/airport.json, written by scripts/export_data.py).
 * World units are metres in the Isaac Sim / map frame: x east, y north. Shared by the planned-fleet
 * simulation (engine.js), the replay of recorded runs (replay.js) and the map drawing.
 */

export const BAGS_PER_RUN = 6; // assumed: bags carried on one bag run (not in the project data yet)
// The fleet is 10 AMRs (decided 7 Dec): iw_hub_1..6 (north lot) and 7..10 (west lot). The nav graph keeps all 40
// bays; the east depot (iw_hub_11..40) is drawn but not used.
export const FLEET_SIZE = 10;

/** Plan view: world bounds and the transform to canvas units (1 unit = 1 CSS px at scale 1). */
export const VIEWS = {
  all: { label: 'Whole airport', x0: -92, x1: 110, y0: -32, y1: 104 },
  east: { label: 'Dock and depot', x0: 46, x1: 108, y0: 14, y1: 66 },
  stands: { label: 'Stands', x0: -86, x1: 46, y0: 44, y1: 100 },
  south: { label: 'Reclaim and forecourt', x0: 40, x1: 110, y0: -32, y1: 26 },
};
export const PLAN_W = 1000;

export function viewBox(name) {
  const v = VIEWS[name] || VIEWS.all;
  const k = PLAN_W / (v.x1 - v.x0);
  return { ...v, k, W: PLAN_W, H: (v.y1 - v.y0) * k };
}

export async function loadAirport(base = '') {
  const res = await fetch(`${base}data/airport.json`);
  if (!res.ok) throw new Error(`data/airport.json: ${res.status} (run npm run data)`);
  return buildAirport(await res.json());
}

/** Graph, names, mutex groups, bays and shortest routes from the exported nav graph. */
export function buildAirport(raw) {
  const V = raw.vertices.map((v, i) => ({ ...v, i }));
  const out = V.map(() => []);
  const laneKey = (a, b) => `${a}>${b}`;
  const lanes = {};
  for (const l of raw.lanes) {
    const a = V[l.a], b = V[l.b];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    const e = { from: l.a, to: l.b, len, speed: l.speed || 0, mutex: l.mutex || '' };
    out[l.a].push(e);
    lanes[laneKey(l.a, l.b)] = e;
  }
  for (const k in lanes) { const e = lanes[k]; e.twoWay = !!lanes[laneKey(e.to, e.from)]; }

  const byName = {};
  V.forEach((v) => { if (v.name) byName[v.name] = v.i; });

  // mutex groups (Open-RMF mutex_group_supervisor): one robot at a time on a group's vertices and lanes
  const groups = {};
  const grp = (n) => (groups[n] = groups[n] || { name: n, vertices: new Set(), lanes: new Set() });
  V.forEach((v) => { if (v.mutex) grp(v.mutex).vertices.add(v.i); });
  for (const k in lanes) if (lanes[k].mutex) grp(lanes[k].mutex).lanes.add(k);

  const stands = raw.stands.map((s) => ({
    id: s.name, kind: s.kind, x: s.x,
    load: byName[`${s.name}_load`], exit: byName[`${s.name}_exit`],
  }));
  const docks = V.filter((v) => /^(makeup|reclaim)_/.test(v.name))
    .map((v) => ({ name: v.name, kind: v.name.startsWith('makeup') ? 'dep' : 'arr', v: v.i, group: groupOf(v.i) }));
  function groupOf(i) {
    for (const n in groups) if (groups[n].vertices.has(i)) return n;
    return '';
  }
  const bays = V.filter((v) => v.park).map((v) => ({ v: v.i, name: v.name, id: Number(v.name.split('_')[1]) }))
    .sort((a, b) => a.id - b.id);
  const fleetBays = bays.filter((b) => b.id <= FLEET_SIZE);

  const fleet = raw.fleet;
  // routing cost: drive time at the lane's speed plus turning time at each vertex (as Open-RMF plans it)
  const cruise = (e) => (e.speed > 0 ? Math.min(e.speed, fleet.drive_speed || 0.6) : (fleet.drive_speed || 0.6));
  const heading = (e) => Math.atan2(V[e.to].y - V[e.from].y, V[e.to].x - V[e.from].x);
  const turnTime = (h0, h1) => (h0 == null ? 0 : Math.abs(angDiff(h1, h0)) / (fleet.turn_rate || 0.5));

  /** Fastest route a -> b as a list of vertex indices (Dijkstra over (vertex, arriving lane)). */
  const cache = new Map();
  function route(a, b, h0 = null) {
    const key = `${a}:${b}:${h0 == null ? '' : h0.toFixed(1)}`;
    if (cache.has(key)) return cache.get(key);
    if (a === b) return { path: [a], time: 0, len: 0 };
    const best = new Map(), prev = new Map();
    const start = `${a}|`;
    best.set(start, 0);
    const open = [[0, a, null, start]];
    let goal = null;
    while (open.length) {
      let mi = 0;
      for (let i = 1; i < open.length; i++) if (open[i][0] < open[mi][0]) mi = i;
      const [c, u, inE, sk] = open.splice(mi, 1)[0];
      if (c > (best.get(sk) ?? Infinity)) continue;
      if (u === b) { goal = sk; break; }
      const hin = inE ? heading(inE) : h0;
      for (const e of out[u]) {
        if (inE && e.to === inE.from && out[u].length > 1) continue; // no U-turn on the spot mid-route
        const nc = c + e.len / cruise(e) + turnTime(hin, heading(e));
        const nk = `${e.to}|${e.from}`;
        if (nc < (best.get(nk) ?? Infinity)) { best.set(nk, nc); prev.set(nk, sk); open.push([nc, e.to, e, nk]); }
      }
    }
    if (!goal) { cache.set(key, null); return null; }
    const path = [];
    for (let k = goal; k; k = prev.get(k)) path.push(Number(k.split('|')[0]));
    path.reverse();
    const r = { path, time: best.get(goal), len: pathLen(path) };
    cache.set(key, r);
    return r;
  }
  function pathLen(p) {
    let s = 0;
    for (let i = 1; i < p.length; i++) s += lanes[laneKey(p[i - 1], p[i])].len;
    return s;
  }

  return {
    raw, V, out, lanes, laneKey, byName, groups, stands, docks, bays, fleetBays, fleet, route, cruise, groupOf,
    lane: (a, b) => lanes[laneKey(a, b)],
    map: raw.map,
    lane1_y: raw.lane1_y, lane2_y: raw.lane2_y,
  };
}

export function angDiff(a, b) {
  let d = a - b;
  while (d > Math.PI) d -= 2 * Math.PI;
  while (d < -Math.PI) d += 2 * Math.PI;
  return d;
}

/** Name of a place for people: stands, docks, bays. */
export function placeName(A, i) {
  if (i == null || i < 0) return '–';
  const n = A.V[i].name;
  if (!n) return `(${A.V[i].x.toFixed(0)}, ${A.V[i].y.toFixed(0)})`;
  if (n.endsWith('_load')) return `Stand ${n.split('_')[0]}`;
  if (n.startsWith('park_')) return `Bay ${n.split('_')[1]}`;
  return n;
}
