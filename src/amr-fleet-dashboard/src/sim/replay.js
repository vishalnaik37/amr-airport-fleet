/*
 * Replay of a recorded run (public/runs/<id>.json from scripts/export_data.py), with the same shape as the
 * planned-fleet simulation so the map and panels draw either.
 *
 * Positions are Isaac Sim ground truth when the run logged it (T15 on), else the poses the fleet adapter
 * reported to Open-RMF. Robot states come from Open-RMF (status, issues) and the bag runs' phases; the battery
 * is the fleet adapter's battery_sim model applied to the track (the Isaac Sim robot has no battery).
 *
 *   createReplay({ airport, run, id }) -> replay   replay.step(dt)  replay.seek(t)  replay.duration
 */
import { angDiff, placeName } from './airport.js';

const RES = 0.5;      // s, resolution of the precomputed timeline
const SAMPLE = 5;     // s between chart samples

export function createReplay({ airport: A, run, id }) {
  const F = A.fleet, B = F.battery, VIC = F.vicinity || 1.5;
  const S = { mode: 'replay', A, id, run, t: 0, summary: run.summary };
  const names = Object.keys(run.robots);
  const end = Math.max(
    run.summary.sim_duration_s || 0,
    ...names.map((n) => { const tr = run.robots[n].track; return tr.length ? tr[tr.length - 1][0] : 0; }),
    ...run.bag_runs.map((b) => b.finish || 0),
  );
  S.duration = Math.ceil(end + 5);
  const N = Math.ceil(S.duration / RES) + 1;

  const byNum = (n) => Number(n.split('_').pop());
  const stand = (b) => { const m = /->\s*([A-Z]\d)_load|([A-Z]\d)_load\s*->/.exec(b.detail); return m ? m[1] || m[2] : null; };
  const runs = run.bag_runs.map((b) => {
    const p = b.phases || [];
    const target = (i) => (p[i] && p[i].to && A.byName[p[i].to] != null ? A.byName[p[i].to] : null);
    return { ...b, stand: stand(b), pick: target(0), drop: target(1), loadedAt: p[1] ? p[1].start : null };
  });

  /* ---------- precomputed timeline per robot ---------- */
  const R = names.map((name, idx) => {
    const src = run.robots[name];
    const tr = src.track.length ? src.track : [[0, 0, 0]];
    const bay = A.bays.find((b) => b.id === byNum(name));
    const X = new Float32Array(N), Y = new Float32Array(N), D = new Float32Array(N), BAT = new Float32Array(N);
    let j = 0, dist = 0, bat = src.battery_start ?? B.initial_soc ?? 1;
    for (let k = 0; k < N; k++) {
      const t = k * RES;
      while (j < tr.length - 2 && tr[j + 1][0] <= t) j++;
      let x, y;
      if (t <= tr[0][0]) { x = tr[0][1]; y = tr[0][2]; }
      else if (j >= tr.length - 1 || t >= tr[tr.length - 1][0]) { const l = tr[tr.length - 1]; x = l[1]; y = l[2]; }
      else {
        const a = tr[j], b = tr[j + 1], f = (t - a[0]) / Math.max(1e-6, b[0] - a[0]);
        x = a[1] + (b[1] - a[1]) * f; y = a[2] + (b[2] - a[2]) * f;
      }
      if (k) {
        const ds = Math.hypot(x - X[k - 1], y - Y[k - 1]);
        dist += ds;
        const onCharger = bay && Math.hypot(x - A.V[bay.v].x, y - A.V[bay.v].y) < (B.charger_radius || 0.6);
        bat = onCharger ? Math.min(1, bat + B.charge_per_second * RES) : Math.max(0, bat - ds * B.drain_per_metre - B.drain_per_second * RES);
      }
      X[k] = x; Y[k] = y; D[k] = dist; BAT[k] = bat;
    }
    // heading: direction of travel over the last 0.3 m, kept while standing
    const TH = new Float32Array(N);
    let th = bay ? Math.atan2(A.V[bay.v].y - A.V[A.out[bay.v][0].to].y, A.V[bay.v].x - A.V[A.out[bay.v][0].to].x) : 0;
    let ax = X[0], ay = Y[0];
    for (let k = 0; k < N; k++) {
      const dx = X[k] - ax, dy = Y[k] - ay;
      if (Math.hypot(dx, dy) > 0.3) { const nt = Math.atan2(dy, dx); th = th + angDiff(nt, th); ax = X[k]; ay = Y[k]; }
      TH[k] = th;
    }
    // time since the robot last moved 0.3 m (for "waiting")
    const STILL = new Float32Array(N);
    let sx = X[0], sy = Y[0], since = 0;
    for (let k = 0; k < N; k++) {
      if (Math.hypot(X[k] - sx, Y[k] - sy) > 0.3) { sx = X[k]; sy = Y[k]; since = k * RES; }
      STILL[k] = k * RES - since;
    }
    return {
      id: idx, name, bay: bay ? bay.v : null, X, Y, D, BAT, TH, STILL,
      statuses: src.statuses || [], issues: src.issues || [], truth: src.truth,
      runs: runs.filter((b) => b.robot === name),
      x: X[0], y: Y[0], th: TH[0], v: 0, battery: BAT[0], state: 'parked', load: null, task: null,
    };
  });
  S.robots = R;
  S.byId = R;

  const statusAt = (r, t) => {
    let s = r.statuses[0] ? r.statuses[0][1] : 'idle';
    for (const [ts, st] of r.statuses) { if (ts <= t) s = st; else break; }
    return s;
  };

  /* ---------- events: scenario log, Open-RMF statuses and issues, bag-run steps ---------- */
  const ev = [];
  for (const e of run.events) {
    if (e.t == null || e.action === 'scenario' && /world events/.test(e.detail)) continue;
    const kind = e.action === 'closest' ? 'warn' : e.action === 'start' ? 'crit' : e.action === 'end' ? 'done' : 'info';
    ev.push({ t: e.t, text: e.action === 'closest' ? `Closest approach (Isaac Sim): ${e.detail}: ${e.metres} m` : e.detail, kind });
  }
  for (const r of R) {
    let last = null;
    for (const [t, st, task] of r.statuses) {
      if (st === last) continue;
      if (st === 'error') {
        const is = r.issues.map((i) => i.category).join(', ');
        ev.push({ t, text: `${r.name}: Open-RMF status error${is ? ` · issue ${is}` : ''}`, kind: 'crit' });
      } else if (last === 'error') ev.push({ t, text: `${r.name}: back to ${st}`, kind: 'done' });
      else if (st === 'working') ev.push({ t, text: `${r.name} starts ${task || 'a task'}`, kind: 'assign' });
      last = st;
    }
  }
  for (const b of runs) {
    if (b.loadedAt != null && b.pick != null) ev.push({ t: b.loadedAt, text: `${b.robot} loaded at ${placeName(A, b.pick)}`, kind: 'load' });
    if (b.finish != null) {
      const late = b.estimate ? ` (Open-RMF planned ${Math.round(b.estimate)} s)` : '';
      ev.push({ t: b.finish, text: `${b.robot} ${b.status === 'completed' ? 'finished' : b.status} ${b.labels[2] || b.id}: ${b.detail.replace(/^(departure|arrival) bags \S+ /, '')} in ${Math.round(b.duration || b.finish - b.start)} s${late}`, kind: b.status === 'completed' ? 'done' : 'crit' });
    }
  }
  ev.sort((a, b) => a.t - b.t);

  /* ---------- chart series over the whole run ---------- */
  const series = [];
  let minSep = Infinity;
  const sepAt = new Float32Array(N).fill(Infinity);
  const atBay = (r, k) => r.bay != null && Math.hypot(r.X[k] - A.V[r.bay].x, r.Y[k] - A.V[r.bay].y) < 0.8;
  // as the Isaac Sim bridge counts it: pairs with both robots within 1 m of their first pose are left out
  const atHome = (r, k) => Math.hypot(r.X[k] - r.X[0], r.Y[k] - r.Y[0]) < 1.0;
  for (let k = 0; k < N; k++) {
    let m = Infinity;
    for (let i = 0; i < R.length; i++) for (let j = i + 1; j < R.length; j++) {
      if (atHome(R[i], k) && atHome(R[j], k)) continue;
      m = Math.min(m, Math.hypot(R[i].X[k] - R[j].X[k], R[i].Y[k] - R[j].Y[k]));
    }
    sepAt[k] = m;
  }
  for (let t = 0; t <= S.duration; t += SAMPLE) {
    const k0 = Math.round(Math.max(0, t - SAMPLE) / RES), k1 = Math.round(t / RES);
    let m = Infinity;
    for (let k = k0; k <= k1; k++) m = Math.min(m, sepAt[k]);
    const stopped = R.filter((r) => { const k = Math.min(N - 1, k1); return statusAt(r, t) === 'working' && r.STILL[k] > 3; }).length;
    series.push({ t, sep: Number.isFinite(m) ? Math.min(m, 10) : null, stopped }); // over 10 m: far apart
  }
  S.allSeries = series;

  const truthTracks = R.some((r) => r.truth);
  const truthClosest = run.events.find((e) => e.action === 'closest' && /^robots/.test(e.detail || '') && e.t != null);

  /* ---------- playback ---------- */
  S.seek = function (t) {
    S.t = Math.max(0, Math.min(S.duration, t));
    const k = Math.min(N - 1, Math.round(S.t / RES));
    const k0 = Math.max(0, k - 2);
    for (const r of R) {
      r.x = r.X[k]; r.y = r.Y[k]; r.th = r.TH[k]; r.battery = r.BAT[k];
      r.v = Math.hypot(r.X[k] - r.X[k0], r.Y[k] - r.Y[k0]) / Math.max(RES, (k - k0) * RES);
      r.dist = r.D[k];
      r.status = statusAt(r, S.t);
      r.task = r.runs.find((b) => b.start != null && b.start <= S.t && (b.finish == null || S.t < b.finish)) || null;
      r.load = r.task && r.task.loadedAt != null && S.t >= r.task.loadedAt ? r.task.kind : null;
      const target = r.task ? (r.load ? r.task.drop : r.task.pick) : null;
      const nearTarget = target != null && Math.hypot(r.x - A.V[target].x, r.y - A.V[target].y) < 1.5;
      const still = r.STILL[k];
      r.at = nearTarget ? target : null;
      r.state = r.status === 'error' ? 'error'
        : !r.task && atBay(r, k) ? 'parked'
        : nearTarget && still > 2 ? 'action'
        : still > 3 ? 'waiting'
        : 'moving';
      r.runsDone = r.runs.filter((b) => b.finish != null && b.finish <= S.t && b.status === 'completed').length;
    }
    let p = 0;
    while (p < ev.length && ev[p].t <= S.t) p++;
    S.events = ev.slice(0, p).reverse().slice(0, 60);
    S.series = series.filter((s) => s.t <= S.t);
    minSep = Infinity;
    for (let j = 0; j <= k; j++) minSep = Math.min(minSep, sepAt[j]);
    S.minSep = minSep;
    // the tracks are points 0.5 m apart (or Open-RMF poses, which lag up to 0.2 m): once the replay is past it,
    // show Isaac Sim's own closest approach, measured at the full simulation rate
    S.sepTruth = truthTracks;
    if (truthClosest && S.t >= truthClosest.t) { S.minSep = truthClosest.metres; S.sepTruth = true; }
  };
  S.step = function (dt) { if (S.t < S.duration) S.seek(S.t + dt); };
  S.reset = () => S.seek(0);
  S.warm = () => {};
  S.active = () => R.filter((r) => r.state !== 'parked').length;
  S.classify = function (r) {
    if (r.state === 'error') return 'error';
    if (r.state === 'waiting') return 'wait';
    if (r.load === 'dep') return 'dep';
    if (r.load === 'arr') return 'arr';
    if (r.state === 'parked') return r.battery < 0.995 ? 'chg' : 'hold';
    return 'empty';
  };
  S.metrics = function () {
    const counts = { dep: 0, arr: 0, empty: 0, wait: 0, error: 0, chg: 0, hold: 0 };
    for (const r of R) counts[S.classify(r)]++;
    const done = runs.filter((b) => b.finish != null && b.finish <= S.t && b.status === 'completed');
    return { counts, done, total: runs.length, minSep: S.minSep, dist: R.reduce((s, r) => s + r.dist, 0) };
  };
  S.kpis = function () {
    const m = S.metrics();
    const mean = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : 0);
    const dur = mean(m.done.map((b) => b.duration || b.finish - b.start));
    const est = mean(m.done.filter((b) => b.estimate).map((b) => b.estimate));
    const errs = R.filter((r) => r.state === 'error');
    const issues = R.reduce((s, r) => s + (r.statuses.some(([t, st]) => st === 'error' && t <= S.t) ? r.issues.length : 0), 0);
    const sep = Number.isFinite(m.minSep) ? m.minSep : null;
    const failed = runs.filter((b) => b.finish != null && b.finish <= S.t && b.status !== 'completed').length;
    return [
      { label: 'Bag runs done', value: `${m.done.length}`, unit: `of ${m.total}`, alert: failed > 0 || (S.t >= S.duration - 5 && m.done.length < m.total), note: failed ? `${failed} failed` : S.t >= S.duration - 5 && m.done.length < m.total ? 'not all finished in the run' : `${runs.filter((b) => b.start != null && b.start <= S.t && (b.finish == null || b.finish > S.t)).length} under way` },
      { label: 'Bag run time', value: dur ? Math.round(dur) : '–', unit: 's', note: dur && est ? `Open-RMF planned ${Math.round(est)} s (${dur > est ? '+' : ''}${Math.round((dur / est - 1) * 100)} %)` : 'no run finished yet' },
      { label: 'Closest robots', value: sep != null ? sep.toFixed(2) : '–', unit: 'm', alert: sep != null && sep < VIC, pill: sep == null ? null : sep < VIC ? ['crit', `under ${VIC} m`] : ['good', 'apart'], note: `centres, ${S.sepTruth ? 'Isaac Sim ground truth' : 'poses sent to Open-RMF (Isaac Sim figure at its time)'}` },
      { label: 'Robots in error', value: errs.length, alert: errs.length > 0, note: errs.length ? errs.map((r) => r.name).join(', ') : `${issues} Open-RMF issue${issues === 1 ? '' : 's'} so far` },
      { label: 'Distance driven', value: Math.round(m.dist), unit: 'm', note: `${R.length} robots · ${(S.summary.real_time_factor || 0).toFixed(2)}× real time in Isaac Sim` },
    ];
  };
  S.charts = [
    { title: 'Closest pair of robots (m)', key: 'sep', unit: 'm', color: 'var(--accent)', yMin: 4, line: VIC },
    { title: 'Robots stopped while working', key: 'stopped', unit: 'stopped', color: 'var(--warn)', yMin: 2 },
  ];
  S.standInfo = function () {
    return A.stands.map((s) => {
      const at = R.find((r) => r.state === 'action' && r.at === s.load);
      const booked = runs.filter((b) => b.stand === s.id && b.start != null && b.start <= S.t && (b.finish == null || b.finish > S.t)).length;
      const done = runs.filter((b) => b.stand === s.id && b.finish != null && b.finish <= S.t && b.status === 'completed').length;
      return { id: s.id, kind: s.kind, at: at ? at.name : null, booked, done };
    });
  };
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
  S.groupHolder = (g) => { const r = R.find((x) => x.state !== 'parked' && inGroup(x, g)); return r ? r.id : null; };
  S.dockInfo = function () {
    return A.docks.map((d) => {
      const h = d.group ? S.groupHolder(d.group) : null;
      return { name: d.name, kind: d.kind, holder: h != null ? R[h].name : null, queue: null };
    });
  };
  S.robotInfo = function (r) {
    const doing = r.state === 'error' ? `Error in Open-RMF${r.issues.length ? ` (${r.issues.map((i) => i.category).join(', ')})` : ''}`
      : r.state === 'action' ? (r.load ? 'Unloading' : 'Loading')
      : r.state === 'waiting' ? `Stopped for ${Math.round(r.STILL[Math.min(N - 1, Math.round(S.t / RES))])} s`
      : null;
    const dest = r.task ? placeName(A, r.load ? r.task.drop : r.task.pick) : r.bay != null ? placeName(A, r.bay) : '–';
    return {
      doing, dest, task: r.task ? `${r.task.labels[2] || r.task.id} · ${r.task.detail.replace(/^(departure|arrival) bags \S+ /, '')}` : 'None',
      battery: r.battery * 100, speed: r.v, runs: r.runsDone, dist: r.dist, status: r.status,
    };
  };
  /** The selected robot's track: driven so far (trail) and still to come. */
  S.pathAhead = function (r) {
    const k = Math.min(N - 1, Math.round(S.t / RES)), pts = [];
    for (let j = k; j < N; j += 4) pts.push({ x: r.X[j], y: r.Y[j] });
    return pts;
  };
  S.trail = function (r) {
    const k = Math.min(N - 1, Math.round(S.t / RES)), pts = [];
    for (let j = 0; j <= k; j += 4) pts.push({ x: r.X[j], y: r.Y[j] });
    pts.push({ x: r.x, y: r.y });
    return pts;
  };
  S.foot = `Replay of a recorded Isaac Sim + Open-RMF run (${S.summary.started || ''}): `
    + `${R.some((r) => r.truth) ? 'positions are Isaac Sim ground truth' : 'positions are the poses sent to Open-RMF'}; `
    + 'states from Open-RMF statuses, issues and bag-run phases; battery from the adapter\'s model.';
  S.seek(0);
  return S;
}
