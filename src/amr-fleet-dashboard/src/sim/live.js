/*
 * Live view of the running fleet (task T19): snapshots from fleet_monitor's live port (ws://localhost:7879 by
 * default), twice a second, with the same shape as the simulation and the replay so the map and panels draw it.
 *
 * Poses are the ones the fleet adapter sends to Open-RMF; states come from Open-RMF statuses and issues and from the
 * bag runs' phases (carrying bags once the drop-off phase starts); "waiting" = working but not moved 0.3 m in 3 s.
 *
 *   createLive({ airport, url }) -> live   live.close() when switching away
 */
import { placeName } from './airport.js';

const SAMPLE = 5;   // s between chart samples
export const LIVE_URL = 'ws://localhost:7879';

function phaseTarget(A, ph) {
  try {
    const steps = JSON.parse(ph.detail || '[]');
    const go = steps.find((s) => (s.category || '').includes('Go to'));
    const name = go ? go.category.split('place:')[1].replace(/\]$/, '') : null;
    return name && A.byName[name] != null ? A.byName[name] : null;
  } catch (e) { return null; }
}

export function createLive({ airport: A, url = LIVE_URL }) {
  const VIC = A.fleet.vicinity || 1.5;
  const S = { mode: 'live', A, url, t: 0, duration: null, robots: [], events: [], series: [], connected: false,
    tasks: [], lastSnap: 0, minSep: Infinity, summary: { title: 'Live: Open-RMF fleet' } };
  S.byId = S.robots;
  const byName = new Map();
  let ws = null, retry = null, sampleT = -1, closed = false;

  function log(text, kind = 'info') {
    S.events.unshift({ t: S.t, text, kind });
    if (S.events.length > 80) S.events.pop();
  }
  function connect() {
    if (closed) return;
    try { ws = new WebSocket(url); } catch (e) { schedule(); return; }
    ws.onopen = () => { S.connected = true; log(`connected to ${url}`, 'done'); };
    ws.onclose = () => { if (S.connected) log('connection to fleet_monitor lost; retrying', 'crit'); S.connected = false; schedule(); };
    ws.onerror = () => {};
    ws.onmessage = (e) => { try { apply(JSON.parse(e.data)); } catch (err) { /* one bad snapshot */ } };
  }
  function schedule() { clearTimeout(retry); if (!closed) retry = setTimeout(connect, 3000); }
  S.close = () => { closed = true; clearTimeout(retry); if (ws) { ws.onclose = null; ws.close(); } };

  function robot(name) {
    let r = byName.get(name);
    if (!r) {
      const num = Number(name.split('_').pop());
      const bay = A.bays.find((b) => b.id === num);
      r = { id: S.robots.length, name, bay: bay ? bay.v : null, x: 0, y: 0, th: 0, v: 0, battery: 1, state: 'parked',
        status: '', load: null, task: null, at: null, issues: [], trailPts: [], still: 0, mark: null, last: null, dist: 0, runsDone: 0 };
      byName.set(name, r);
      S.robots.push(r);
    }
    return r;
  }

  function apply(snap) {
    if (snap.type !== 'snapshot') return;
    const t = snap.t ?? S.t;
    S.t = t;
    S.lastSnap = Date.now();
    const tasks = (snap.tasks || []).filter((k) => (k.category || '').includes('bag_run') || /bags/.test(k.detail || ''));
    for (const k of tasks) {
      const old = S.tasks.find((o) => o.id === k.id);
      if (!old) log(`${k.robot || 'no robot yet'}: ${k.detail || k.id} (${k.status})`, 'assign');
      else if (old.status !== k.status) log(`${k.robot || '-'} ${k.status} ${(k.labels || [])[2] || k.id}`, k.status === 'completed' ? 'done' : k.status === 'failed' ? 'crit' : 'info');
    }
    S.tasks = tasks.map((k) => ({ ...k, kind: /arrival/.test(`${k.category} ${k.detail}`) ? 'arr' : 'dep',
      stand: (/([A-Z]\d)_load/.exec(k.detail || '') || [])[1] || null,
      pick: k.phases && k.phases[0] ? phaseTarget(A, k.phases[0]) : null,
      drop: k.phases && k.phases[1] ? phaseTarget(A, k.phases[1]) : null,
      loadedAt: k.phases && k.phases[1] ? k.phases[1].start_s : null }));
    for (const [name, d] of Object.entries(snap.robots || {})) {
      if (!d.pose) continue;
      const r = robot(name);
      const [x, y, yaw] = d.pose;
      if (r.last) {
        const dt = Math.max(0.1, t - r.last.t);
        r.v = Math.hypot(x - r.last.x, y - r.last.y) / dt;
      }
      r.last = { t, x, y };
      r.x = x; r.y = y; r.th = yaw;
      if (!r.mark || Math.hypot(x - r.mark.x, y - r.mark.y) > 0.3) r.mark = { x, y, t };
      r.still = t - r.mark.t;
      if (!r.trailPts.length || Math.hypot(x - r.trailPts[r.trailPts.length - 1].x, y - r.trailPts[r.trailPts.length - 1].y) > 1) r.trailPts.push({ x, y });
      r.battery = d.battery ?? r.battery;
      r.dist = d.distance_m ?? r.dist;
      if (d.status !== r.status) {
        if (d.status === 'error') log(`${name}: Open-RMF status error${(d.issues || []).length ? ` · ${d.issues.map((i) => { try { return JSON.parse(i).category; } catch (e) { return i; } }).join(', ')}` : ''}`, 'crit');
        else if (r.status === 'error') log(`${name}: back to ${d.status}`, 'done');
        r.status = d.status;
      }
      r.issues = (d.issues || []).map((i) => { try { const j = JSON.parse(i); return { category: j.category }; } catch (e) { return { category: String(i) }; } });
      r.task = S.tasks.find((k) => k.id === d.task_id && k.status !== 'completed') || null;
      r.load = r.task && r.task.loadedAt != null && t >= r.task.loadedAt ? r.task.kind : null;
      const target = r.task ? (r.load ? r.task.drop : r.task.pick) : null;
      const near = target != null && Math.hypot(x - A.V[target].x, y - A.V[target].y) < 1.5;
      const home = r.bay != null && Math.hypot(x - A.V[r.bay].x, y - A.V[r.bay].y) < 0.8;
      r.at = near ? target : null;
      r.state = d.status === 'error' ? 'error' : !r.task && home ? 'parked' : near && r.still > 2 ? 'action'
        : r.still > 3 && d.status === 'working' ? 'waiting' : 'moving';
      r.runsDone = S.tasks.filter((k) => k.robot === name && k.status === 'completed').length;
    }
    S.t = t;
    // closest pair now (not both at home), and the chart samples
    let m = Infinity;
    const rs = S.robots;
    for (let i = 0; i < rs.length; i++) for (let j = i + 1; j < rs.length; j++) {
      if (rs[i].state === 'parked' && rs[j].state === 'parked') continue;
      m = Math.min(m, Math.hypot(rs[i].x - rs[j].x, rs[i].y - rs[j].y));
    }
    S.minSep = Math.min(S.minSep, m);
    if (t - sampleT >= SAMPLE || sampleT < 0) {
      sampleT = t;
      S.series.push({ t, sep: Number.isFinite(m) ? Math.min(m, 10) : null, stopped: rs.filter((r) => r.state === 'waiting').length });
      if (S.series.length > 720) S.series.shift();
    }
  }

  S.step = () => {};
  S.reset = () => {};
  S.warm = () => {};
  S.active = () => S.robots.filter((r) => r.state !== 'parked').length;
  S.classify = (r) => (r.state === 'error' ? 'error' : r.state === 'waiting' ? 'wait' : r.load === 'dep' ? 'dep'
    : r.load === 'arr' ? 'arr' : r.state === 'parked' ? (r.battery < 0.995 ? 'chg' : 'hold') : 'empty');
  S.metrics = () => {
    const counts = { dep: 0, arr: 0, empty: 0, wait: 0, error: 0, chg: 0, hold: 0 };
    for (const r of S.robots) counts[S.classify(r)]++;
    return { counts };
  };
  S.kpis = () => {
    const done = S.tasks.filter((k) => k.status === 'completed');
    const open = S.tasks.filter((k) => !['completed', 'failed', 'canceled', 'killed'].includes(k.status));
    const errs = S.robots.filter((r) => r.state === 'error');
    const fresh = S.connected && Date.now() - S.lastSnap < 3000;
    const sep = Number.isFinite(S.minSep) ? S.minSep : null;
    return [
      { label: 'Live feed', value: fresh ? 'Live' : S.connected ? 'Quiet' : 'Waiting', alert: !fresh,
        pill: fresh ? ['good', 'connected'] : ['warn', S.connected ? 'no data' : 'no monitor'],
        note: fresh ? `${S.robots.length} robots · sim t ${Math.round(S.t)} s` : `fleet_monitor on ${url}` },
      { label: 'Bag runs done', value: done.length, unit: `of ${S.tasks.length}`, note: `${open.length} under way or queued` },
      { label: 'Robots out of their bays', value: S.active(), unit: `of ${S.robots.length}`, note: `${S.robots.filter((r) => r.state === 'waiting').length} waiting` },
      { label: 'Closest robots', value: sep != null ? sep.toFixed(2) : '–', unit: 'm', alert: sep != null && sep < VIC,
        pill: sep == null ? null : sep < VIC ? ['crit', `under ${VIC} m`] : ['good', 'apart'], note: 'centres, poses sent to Open-RMF' },
      { label: 'Robots in error', value: errs.length, alert: errs.length > 0, note: errs.length ? errs.map((r) => r.name).join(', ') : 'none' },
    ];
  };
  S.charts = [
    { title: 'Closest pair of robots (m)', key: 'sep', unit: 'm', color: 'var(--accent)', yMin: 4, line: VIC },
    { title: 'Robots stopped while working', key: 'stopped', unit: 'stopped', color: 'var(--warn)', yMin: 2 },
  ];
  S.standInfo = () => A.stands.map((s) => {
    const at = S.robots.find((r) => r.state === 'action' && r.at === s.load);
    const live = S.tasks.filter((k) => k.stand === s.id);
    return { id: s.id, kind: s.kind, at: at ? at.name : null,
      booked: live.filter((k) => !['completed', 'failed', 'canceled'].includes(k.status)).length,
      done: live.filter((k) => k.status === 'completed').length };
  });
  function inGroup(r, g) {
    const G = A.groups[g];
    for (const v of G.vertices) if (Math.hypot(r.x - A.V[v].x, r.y - A.V[v].y) < 1.2) return true;
    for (const k of G.lanes) {
      const [a, b] = k.split('>').map(Number), P = A.V[a], Q = A.V[b];
      const L2 = (Q.x - P.x) ** 2 + (Q.y - P.y) ** 2 || 1;
      const f = Math.max(0, Math.min(1, ((r.x - P.x) * (Q.x - P.x) + (r.y - P.y) * (Q.y - P.y)) / L2));
      if (Math.hypot(r.x - (P.x + f * (Q.x - P.x)), r.y - (P.y + f * (Q.y - P.y))) < 0.8) return true;
    }
    return false;
  }
  S.groupHolder = (g) => { const r = S.robots.find((x) => x.state !== 'parked' && inGroup(x, g)); return r ? r.id : null; };
  S.dockInfo = () => A.docks.map((d) => {
    const h = d.group ? S.groupHolder(d.group) : null;
    return { name: d.name, kind: d.kind, holder: h != null ? S.robots[h].name : null, queue: null };
  });
  S.robotInfo = (r) => ({
    doing: r.state === 'error' ? `Error in Open-RMF${r.issues.length ? ` (${r.issues.map((i) => i.category).join(', ')})` : ''}`
      : r.state === 'action' ? (r.load ? 'Unloading' : 'Loading') : r.state === 'waiting' ? `Stopped for ${Math.round(r.still)} s` : null,
    dest: r.task ? placeName(A, r.load ? r.task.drop : r.task.pick) : r.bay != null ? placeName(A, r.bay) : '–',
    task: r.task ? `${(r.task.labels || [])[2] || r.task.id} · ${(r.task.detail || '').replace(/^(departure|arrival) bags \S+ /, '')}` : 'None',
    battery: (r.battery ?? 0) * 100, speed: r.v, runs: r.runsDone, dist: r.dist, status: r.status,
  });
  S.pathAhead = () => [];
  S.trail = (r) => [...r.trailPts, { x: r.x, y: r.y }];
  S.foot = `Live view of the running fleet: snapshots from fleet_monitor (${url}), poses as sent to Open-RMF, states from `
    + 'Open-RMF statuses, issues and bag-run phases. Start the monitor with the fleet (tools/run_scenario.sh does).';
  connect();
  return S;
}
