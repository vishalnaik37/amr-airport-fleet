/*
 * Simulation of the planned fleet on the real airport (plain JS, no React, no DOM).
 *
 * The world is the Open-RMF nav graph in metres (airport.js). The fleet's robots (FLEET_SIZE, 10) start in their own
 * bay (park_<id>, each with a charger) and drive the graph's lanes at Nav2's speed, slower where a lane
 * has a speed limit (the stand lanes), turning on the spot at the vertices. The fleet rules follow the
 * project's Open-RMF setup:
 *   - dispatch: an open bag run goes to the free robot that can reach its pickup soonest and has the
 *     battery for it (Open-RMF's task bidding);
 *   - mutex groups (dock_hatch, dock_south_corner): one robot at a time in a dock zone; the next waits
 *     at the last vertex before it, as rmf_fleet_adapter's mutex_group_supervisor does;
 *   - two-way lanes (dock spurs, lot aisles, spines): a robot enters only when the whole two-way stretch
 *     ahead is clear; vertices are taken one robot at a time, and robots keep their distance behind the
 *     robot ahead (stand-in for Open-RMF's traffic schedule);
 *   - load / unload take the action durations of fleet_config.yaml; after a run the robot goes back to
 *     its bay (finishing_request: park) and charges there; battery from the adapter's battery_sim model.
 *
 *   createSim({ airport, seed, demand }) -> sim   (demand: bag runs per hour)
 *   sim.step(dt)  sim.metrics()  sim.kpis()  sim.robots[]  sim.events[]  sim.series[]
 */
import { BAGS_PER_RUN, angDiff, placeName } from './airport.js';

const CLAIM = 4.0;      // m before a vertex at which a robot asks for it
const STOP = 2.2;       // m before a vertex taken by another robot at which it stops
const RELEASE = 2.0;    // m past a vertex at which it is given up
const GAP = 3.2;        // m centre to centre behind the robot ahead (body 1.43 m long)
const SMALL_TURN = 0.35; // rad: smaller heading changes are driven through, larger ones turned on the spot
const SAMPLE = 10;      // s between chart samples

function mulberry32(a) {
  return function () {
    a |= 0; a = a + 0x6D2B79F5 | 0;
    let t = Math.imul(a ^ a >>> 15, 1 | a);
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
    return ((t ^ t >>> 14) >>> 0) / 4294967296;
  };
}

export function createSim(opts) {
  const A = opts.airport;
  const F = A.fleet, B = F.battery;
  const VIC = F.vicinity || 1.5;
  const S = { mode: 'sim', A, seed: opts.seed ?? 7, demand: opts.demand ?? 12, fleetSize: A.fleetBays.length };
  let rng;

  const depStands = A.stands.filter((s) => s.kind === 'departure');
  const arrStands = A.stands.filter((s) => s.kind === 'arrival');
  const makeups = A.docks.filter((d) => d.kind === 'dep');
  const reclaims = A.docks.filter((d) => d.kind === 'arr');

  /* ---------- state ---------- */
  function reset() {
    rng = mulberry32(S.seed);
    S.t = 0; S.nextTask = 1; S.sampleT = 0; S.dispT = 0;
    S.open = []; S.events = []; S.series = []; S.done = []; S.decisions = [];
    S.closeActive = new Set(); S.tooClose = 0; S.minSep = Infinity; S.minSepWin = Infinity;
    S.res = new Map();            // resource ('v12', 'e8-36') -> robot id
    S.groupOwner = {};            // mutex group -> robot id
    S.standDone = Object.fromEntries(A.stands.map((s) => [s.id, 0]));
    S.robots = A.fleetBays.map((b, i) => {
      const v = A.V[b.v];
      const aisle = A.out[b.v][0] ? A.V[A.out[b.v][0].to] : v;
      return {
        id: i, name: `iw_hub_${b.id}`, bay: b.v, x: v.x, y: v.y,
        th: Math.atan2(v.y - aisle.y, v.x - aisle.x), v: 0,
        battery: 0.45 + 0.55 * rng(), state: 'parked', load: null, task: null, plan: [], route: null,
        holds: new Map(), groups: new Set(), want: [], blocked: '', waitT: 0, waitFor: '', waitLogged: false,
        action: null, runs: 0, dist: 0,
      };
    });
    S.byId = S.robots;
  }

  function log(text, kind = 'info') {
    S.events.unshift({ t: S.t, text, kind });
    if (S.events.length > 120) S.events.pop();
  }

  /* ---------- resources: vertices, two-way stretches, mutex groups ---------- */
  const vKey = (i) => `v${i}`;
  const eKey = (a, b) => (a < b ? `e${a}-${b}` : `e${b}-${a}`);
  const free = (k, r) => { const o = S.res.get(k); return o === undefined || o === r.id; };
  /** All of keys free for r, and none wanted by a robot that has waited 20 s longer (first come, first served). */
  function grantable(r, keys) {
    const busy = keys.find((k) => !free(k, r));
    if (busy) { r.blocked = 'held'; return busy; }
    for (const o of S.robots) {
      // give way only to a robot that has waited longer and will go as soon as we do not take its way: it was
      // held up last time only by a robot that has gone since (not by a dock zone, a full junction or giving way)
      if (o === r || !o.want.length || o.waitT < r.waitT + 20 || o.blocked !== 'held') continue;
      const k = keys.find((x) => o.want.includes(x));
      if (k && o.want.every((x) => free(x, o))) { r.blocked = 'defer'; return k; }
    }
    return null;
  }
  function holderOrWaiter(k, r) {
    const o = S.res.get(k);
    if (o !== undefined) return S.robots[o].name;
    const w = S.robots.find((x) => x !== r && x.want.includes(k));
    return w ? `${w.name} first` : 'free';
  }
  function take(r, k, pos) { S.res.set(k, r.id); r.holds.set(k, pos); }
  function giveUp(r, k) { if (S.res.get(k) === r.id) S.res.delete(k); r.holds.delete(k); }
  function releaseAll(r, keep) {
    for (const k of [...r.holds.keys()]) if (k !== keep) giveUp(r, k);
  }
  function groupsOfEdge(e) {
    const out = [];
    for (const n in A.groups) {
      const g = A.groups[n];
      if (g.lanes.has(A.laneKey(e.from, e.to)) || g.vertices.has(e.to)) out.push(n);
    }
    return out;
  }

  /* ---------- routes ---------- */
  function setRoute(r, path) {
    const cum = [0];
    for (let k = 1; k < path.length; k++) cum.push(cum[k - 1] + A.lane(path[k - 1], path[k]).len);
    r.route = { path, cum, i: 0, s: 0, turning: true };
    r.state = 'moving';
  }
  function progress(r) { return r.route ? r.route.cum[r.route.i] + r.route.s : 0; }

  /** Start the robot's next plan step. */
  function nextStep(r) {
    const st = r.plan[0];
    if (!st) { goHome(r); return; }
    if (st.kind === 'go') {
      const at = r.at;
      if (at === st.to) { r.plan.shift(); nextStep(r); return; }
      const rt = A.route(at, st.to);
      if (!rt) { log(`${r.name}: no route to ${placeName(A, st.to)}`, 'crit'); r.plan = []; return; }
      releaseAll(r, vKey(at));
      if (r.holds.has(vKey(at))) r.holds.set(vKey(at), 0);
      setRoute(r, rt.path);
    } else if (st.kind === 'action') {
      r.state = 'action'; r.action = { name: st.name, left: st.dur };
    }
  }
  function goHome(r) {
    r.task = null; r.load = null;
    if (r.at === r.bay) { park(r); return; }
    r.plan = [{ kind: 'go', to: r.bay, home: true }];
    nextStep(r);
  }
  function park(r) {
    r.state = 'parked'; r.route = null; r.plan = []; r.v = 0; r.want = []; r.blocked = ''; r.waitT = 0;
    releaseAll(r);
    for (const g of r.groups) if (S.groupOwner[g] === r.id) delete S.groupOwner[g];
    r.groups.clear();
  }

  /* ---------- tasks and dispatch ---------- */
  function newTask() {
    const dep = arrStands.length === 0 || rng() < 0.6;
    const stand = dep ? depStands[Math.floor(rng() * depStands.length)] : arrStands[Math.floor(rng() * arrStands.length)];
    const dock = dep ? makeups[Math.floor(rng() * makeups.length)] : reclaims[Math.floor(rng() * reclaims.length)];
    const id = S.nextTask++;
    const tk = {
      id, kind: dep ? 'dep' : 'arr', stand: stand.id, tReq: S.t, state: 'open',
      label: `${dep ? 'DEP' : 'ARR'}${400 + id}`,
      pickup: dep ? dock.v : stand.load, drop: dep ? stand.load : dock.v,
    };
    tk.route = dep ? `${dock.name} → ${stand.id}` : `${stand.id} → ${dock.name}`;
    S.open.push(tk);
    if (S.open.length > 3) log(`${tk.label} waiting for a robot (${S.open.length} waiting)`, 'warn');
  }

  function energy(len, time) { return len * B.drain_per_metre + time * B.drain_per_second; }

  /** Where a robot could start a new task from, and how soon; null if it is not free. */
  function availability(r) {
    if (r.task) return null;
    if (r.state === 'parked') return { from: r.bay, t: 0, mode: 'bay' };
    const rt = r.route;
    if (r.state !== 'moving' || !rt || rt.i >= rt.path.length - 1) return null;
    const e = A.lane(rt.path[rt.i], rt.path[rt.i + 1]);
    if (e.twoWay) return null; // inside a two-way stretch: let it park first
    return { from: rt.path[rt.i + 1], t: (e.len - rt.s) / A.cruise(e), mode: 'drive' };
  }

  function tryAssign(tk) {
    let best = null;
    for (const r of S.robots) {
      const a = availability(r);
      if (!a) continue;
      const toPick = A.route(a.from, tk.pickup), run = A.route(tk.pickup, tk.drop), back = A.route(tk.drop, r.bay);
      if (!toPick || !run || !back) continue;
      const need = energy(toPick.len + run.len + back.len, toPick.time + run.time + back.time + F.load_s + F.unload_s);
      if (r.battery - need < F.recharge_threshold) continue;
      const cost = a.t + toPick.time;
      if (!best || cost < best.cost) best = { r, a, cost };
    }
    if (!best) return false;
    const { r, a } = best;
    tk.state = 'assigned'; tk.robot = r.id; tk.tStart = S.t;
    r.task = tk;
    r.plan = [
      { kind: 'go', to: tk.pickup },
      { kind: 'action', name: 'load', dur: F.load_s },
      { kind: 'go', to: tk.drop },
      { kind: 'action', name: 'unload', dur: F.unload_s },
    ];
    log(`${r.name} won ${tk.label} · ${tk.route} · reaches the pickup in ${Math.round(best.cost)} s`, 'assign');
    if (a.mode === 'bay') {
      r.at = r.bay; nextStep(r);
    } else {
      // re-plan from the end of the lane it is on
      const rt = r.route, from = rt.path[rt.i], to = rt.path[rt.i + 1];
      const onward = A.route(to, tk.pickup).path;
      const s = rt.s, held = r.holds.has(vKey(to));
      releaseAll(r, vKey(from));
      setRoute(r, [from, ...onward]);
      r.route.s = s; r.route.turning = false;
      if (held) take(r, vKey(to), r.route.cum[1]);
      r.plan[0].to = tk.pickup;
    }
    return true;
  }

  /** Give open runs to robots. Each call with runs waiting is timed: the decision time (T03 target: under 10 ms). */
  const clock = typeof performance !== 'undefined' ? () => performance.now() : () => Date.now();
  function dispatch() {
    if (!S.open.length) return;
    const t0 = clock();
    const waiting = S.open.length;
    for (let i = 0; i < S.open.length;) {
      if (tryAssign(S.open[i])) S.open.splice(i, 1); else i++;
    }
    S.decisions.push({ ms: clock() - t0, waiting, assigned: waiting - S.open.length });
    if (S.decisions.length > 5000) S.decisions.shift();
  }

  /* ---------- movement ---------- */
  /** Ask for everything needed to drive into lane path[i] -> path[i+1]; true if granted. */
  function depart(r) {
    const rt = r.route, i = rt.i, e = A.lane(rt.path[i], rt.path[i + 1]);
    const need = [];
    for (const g of groupsOfEdge(e)) {
      if (!r.groups.has(g) && S.groupOwner[g] !== undefined && S.groupOwner[g] !== r.id) {
        r.blocked = 'group';
        return block(r, `dock zone ${g.replace('dock_', '')} (${S.robots[S.groupOwner[g]].name} in it)`);
      }
      need.push(g);
    }
    const keys = e.twoWay && !r.holds.has(eKey(e.from, e.to)) ? stretch(rt, i) : [];
    // passing through a dock zone (not stopping in it): only with the way out clear, so that a robot
    // does not hold the zone while it waits inside (box-junction rule)
    for (const g of need) {
      if (r.groups.has(g)) continue;
      const G = A.groups[g], last = rt.path.length - 1;
      let k = i + 1;
      while (k < last && (G.vertices.has(rt.path[k]) || G.lanes.has(A.laneKey(rt.path[k], rt.path[k + 1])))) k++;
      if (k === last && G.vertices.has(rt.path[last])) continue; // the route ends in the zone: docking
      for (let j = i + 1; j <= k; j++) keys.push([vKey(rt.path[j]), rt.cum[j]]);
      if (k < last && A.lane(rt.path[k], rt.path[k + 1]).twoWay) keys.push(...stretch(rt, k));
      if (!roomBeyond(r, rt, k)) { r.blocked = 'room'; return block(r, `way out of dock zone ${g.replace('dock_', '')}`); }
    }
    const busy = keys.length ? grantable(r, keys.map(([k]) => k)) : null;
    if (busy) { r.want = keys.map(([k]) => k); return block(r, `two-way lane (${holderOrWaiter(busy, r)})`); }
    if (e.twoWay && keys.length && !roomBeyond(r, rt, stretchEnd(rt, i))) {
      r.blocked = 'room'; return block(r, 'room past the end of the two-way lane');
    }
    for (const g of need) { if (!r.groups.has(g)) { r.groups.add(g); S.groupOwner[g] = r.id; log(`${r.name} enters dock zone ${g.replace('dock_', '')}`, 'dock'); } }
    for (const [k, pos] of keys) take(r, k, pos);
    r.waitT = 0; r.waitFor = ''; r.waitLogged = false; r.want = []; r.blocked = '';
    return true;
  }
  /** No robot in the first few metres of route lane k, so a robot never has to stop on a junction. */
  function roomBeyond(r, rt, k) {
    if (k >= rt.path.length - 1) return true;
    const a = A.V[rt.path[k]], b = A.V[rt.path[k + 1]];
    const L = Math.hypot(b.x - a.x, b.y - a.y) || 1, hx = (b.x - a.x) / L, hy = (b.y - a.y) / L;
    for (const o of S.robots) {
      if (o === r || o.state === 'parked') continue;
      const dx = o.x - a.x, dy = o.y - a.y, along = dx * hx + dy * hy;
      if (along > 0.3 && along < Math.min(L, GAP + RELEASE) && Math.abs(-dx * hy + dy * hx) < 1.0) return false;
    }
    return true;
  }
  /** The whole two-way stretch from route lane k on, up to the first one-way lane or the route's end. */
  function stretch(rt, k0) {
    const keys = [];
    for (let k = k0; k < rt.path.length - 1; k++) {
      const l = A.lane(rt.path[k], rt.path[k + 1]);
      if (!l.twoWay) break;
      keys.push([eKey(l.from, l.to), rt.cum[k + 1]], [vKey(l.to), rt.cum[k + 1]]);
    }
    return keys;
  }
  /** Route index of the vertex where the two-way stretch starting at lane k0 ends. */
  function stretchEnd(rt, k0) {
    let k = k0;
    while (k < rt.path.length - 1 && A.lane(rt.path[k], rt.path[k + 1]).twoWay) k++;
    return k;
  }
  function block(r, why) {
    r.waitFor = why;
    if (!r.waitLogged && r.waitT > 3) { log(`${r.name} waits for the ${why}`, 'wait'); r.waitLogged = true; }
    return false;
  }

  function ahead(r) {
    // nearest robot ahead in the direction of travel (same lane or about to share it)
    const hx = Math.cos(r.th), hy = Math.sin(r.th);
    let best = Infinity;
    for (const o of S.robots) {
      if (o === r || o.state === 'parked') continue;
      const dx = o.x - r.x, dy = o.y - r.y;
      if (Math.abs(dx) > 8 || Math.abs(dy) > 8) continue;
      const along = dx * hx + dy * hy;
      if (along <= 0.1) continue;
      const side = Math.abs(-dx * hy + dy * hx);
      if (side > 1.0) continue;
      // only robots going about the same way are followed: oncoming and crossing robots are kept apart by the vertex
      // and two-way reservations (a robot queuing on Lane 2 below the north lot's cross aisle is not "ahead")
      if (Math.cos(o.th - r.th) < 0.5) continue;
      best = Math.min(best, along);
    }
    return best;
  }

  function move(r, dt) {
    const rt = r.route;
    const from = rt.path[rt.i], to = rt.path[rt.i + 1];
    if (to === undefined) { arrive(r); return; }
    const e = A.lane(from, to);
    const want = Math.atan2(A.V[to].y - A.V[from].y, A.V[to].x - A.V[from].x);

    if (rt.turning) {
      // at a vertex: turn on the spot, then ask for the lane ahead
      r.x = A.V[from].x; r.y = A.V[from].y;
      const d = angDiff(want, r.th);
      if (Math.abs(d) > SMALL_TURN) {
        r.v = 0;
        const step = (F.turn_rate || 0.6) * dt;
        r.th += Math.abs(d) <= step ? d : Math.sign(d) * step;
        r.state = 'turning';
        return;
      }
      if (!depart(r)) { r.state = 'waiting'; r.v = 0; r.waitT += dt; return; }
      rt.turning = false; r.state = 'moving';
    }

    // drive along the lane: speed limit, robot ahead, next vertex free?
    let vmax = A.cruise(e);
    const gap = ahead(r);
    if (gap < 2 * GAP) vmax = Math.min(vmax, Math.max(0, (gap - GAP) * 0.6));
    const left = e.len - rt.s;
    let stopAt = Infinity;
    if (left <= CLAIM && !r.holds.has(vKey(to))) {
      // the next vertex; if a two-way stretch starts there, the whole stretch with it, so that a robot
      // that has to wait does so before the stretch, not on the vertex the other robot comes out at
      const keys = [[vKey(to), rt.cum[rt.i + 1]]];
      const nxt = rt.i + 2 < rt.path.length ? A.lane(to, rt.path[rt.i + 2]) : null;
      if (nxt && nxt.twoWay) keys.push(...stretch(rt, rt.i + 1));
      const exitAt = nxt && nxt.twoWay ? stretchEnd(rt, rt.i + 1) : rt.i + 1;
      const busy = grantable(r, keys.map(([k]) => k)) || (roomBeyond(r, rt, rt.i + 1) && roomBeyond(r, rt, exitAt) ? null : 'room');
      if (busy === 'room') r.blocked = 'room';
      if (!busy) { for (const [k, pos] of keys) take(r, k, pos); r.want = []; r.blocked = ''; }
      else if (busy === 'room') { stopAt = e.len - STOP; r.waitFor = 'room past the junction'; }
      else {
        stopAt = e.len - STOP; r.want = keys.map(([k]) => k);
        r.waitFor = `${busy === keys[0][0] ? 'vertex ahead' : 'two-way lane'} (${holderOrWaiter(busy, r)})`;
      }
    }
    if (stopAt < Infinity) vmax = Math.min(vmax, Math.max(0, (stopAt - rt.s) * 0.8));
    const dv = vmax - r.v;
    r.v += dv > 0 ? Math.min(dv, F.accel * dt) : Math.max(dv, -1.5 * dt);
    let ds = r.v * dt;
    if (stopAt < Infinity) ds = Math.min(ds, Math.max(0, stopAt - rt.s));
    rt.s += ds; r.dist += ds;
    r.battery = Math.max(0, r.battery - ds * B.drain_per_metre);
    r.state = r.v < 0.02 && vmax < 0.02 ? 'waiting' : 'moving';
    r.waitT = r.state === 'waiting' ? r.waitT + dt : 0;
    if (r.state === 'waiting' && stopAt === Infinity) r.waitFor = 'robot ahead';
    // heading eases into the lane direction for small turns
    const dh = angDiff(want, r.th);
    r.th += Math.max(-1.2 * dt, Math.min(1.2 * dt, dh));
    const f = Math.min(1, rt.s / e.len);
    r.x = A.V[from].x + (A.V[to].x - A.V[from].x) * f;
    r.y = A.V[from].y + (A.V[to].y - A.V[from].y) * f;

    // give up what is behind
    const p = progress(r);
    for (const [k, pos] of [...r.holds]) if (p > pos + RELEASE) giveUp(r, k);
    for (const g of [...r.groups]) {
      const G = A.groups[g];
      const still = G.lanes.has(A.laneKey(from, to)) || G.vertices.has(to) || (G.vertices.has(from) && rt.s < RELEASE);
      if (!still) { r.groups.delete(g); if (S.groupOwner[g] === r.id) delete S.groupOwner[g]; }
    }

    if (rt.s >= e.len - 1e-6) {
      rt.i++; rt.s = 0; rt.turning = true;
      if (!r.holds.has(vKey(to))) take(r, vKey(to), rt.cum[rt.i]);
      if (rt.i >= rt.path.length - 1) arrive(r);
    }
  }

  function arrive(r) {
    const rt = r.route;
    r.at = rt.path[rt.path.length - 1];
    r.x = A.V[r.at].x; r.y = A.V[r.at].y; r.v = 0;
    r.route = null;
    const st = r.plan.shift();
    if (st && st.home) { park(r); return; }
    nextStep(r);
  }

  function finishAction(r) {
    const tk = r.task, name = r.action.name;
    r.action = null; r.plan.shift();
    if (name === 'load') {
      r.load = tk.kind; tk.tLoaded = S.t;
      log(`${r.name} loaded ${tk.kind === 'dep' ? 'departure' : 'arrival'} bags at ${placeName(A, r.at)}`, 'load');
    } else {
      tk.tDone = S.t; tk.state = 'done'; r.load = null; r.runs++;
      S.done.push({ t: S.t, run: tk.tDone - tk.tReq, drive: tk.tDone - tk.tStart, wait: tk.tStart - tk.tReq });
      S.standDone[tk.stand]++;
      log(`${r.name} finished ${tk.label} (${tk.route}) in ${Math.round(tk.tDone - tk.tStart)} s`, 'done');
    }
    nextStep(r);
  }

  /* ---------- main step ---------- */
  S.step = function (dt) {
    S.t += dt;
    if (S.demand > 0 && rng() < (S.demand / 3600) * dt) newTask();
    S.dispT += dt;
    if (S.dispT >= 1) { S.dispT = 0; dispatch(); }
    for (const r of S.robots) {
      if (r.state === 'parked') {
        r.battery = Math.min(1, r.battery + B.charge_per_second * dt);
        continue;
      }
      r.battery = Math.max(0, r.battery - B.drain_per_second * dt);
      if (r.state === 'action') {
        r.action.left -= dt;
        if (r.action.left <= 0) finishAction(r);
      } else if (r.route) {
        move(r, dt);
      }
    }
    // robots closer than Open-RMF's vicinity (centres), not counting robots in their bays
    let minNow = Infinity;
    const act = S.robots.filter((r) => r.state !== 'parked');
    for (let i = 0; i < act.length; i++) {
      for (let j = i + 1; j < act.length; j++) {
        const a = act[i], b = act[j];
        const d = Math.hypot(a.x - b.x, a.y - b.y);
        minNow = Math.min(minNow, d);
        const key = `${a.id}-${b.id}`;
        if (d < VIC) {
          if (!S.closeActive.has(key)) { S.closeActive.add(key); S.tooClose++; log(`${a.name} and ${b.name} ${d.toFixed(2)} m apart (under ${VIC} m)`, 'crit'); }
        } else if (d > VIC + 0.5) S.closeActive.delete(key);
      }
    }
    S.minSep = Math.min(S.minSep, minNow);
    S.minSepWin = Math.min(S.minSepWin, minNow);
    S.sampleT += dt;
    if (S.sampleT >= SAMPLE) {
      S.sampleT = 0;
      const m = S.metrics();
      S.series.push({ t: S.t, runsHr: m.runsHr, open: m.open, sep: Number.isFinite(S.minSepWin) ? S.minSepWin : null, waiting: m.counts.wait });
      S.minSepWin = Infinity;
      if (S.series.length > 720) S.series.shift();
    }
  };

  S.active = () => S.robots.filter((r) => r.state !== 'parked').length;
  S.classify = function (r) {
    if ((r.state === 'waiting' && r.waitT > 2)) return 'wait';
    if (r.load === 'dep') return 'dep';
    if (r.load === 'arr') return 'arr';
    if (r.state === 'parked') return r.battery < 0.995 ? 'chg' : 'hold';
    return 'empty';
  };
  S.metrics = function () {
    const counts = { dep: 0, arr: 0, empty: 0, wait: 0, error: 0, chg: 0, hold: 0 };
    let bat = 0;
    for (const r of S.robots) { counts[S.classify(r)]++; bat += r.battery; }
    const win = Math.max(600, Math.min(3600, S.t));
    const recent = S.done.filter((d) => d.t >= S.t - win);
    const last = S.done.slice(-20);
    const avg = (k) => (last.length ? last.reduce((s, d) => s + d[k], 0) / last.length : 0);
    return {
      runsHr: (recent.length / win) * 3600, completed: S.done.length,
      run: avg('run'), drive: avg('drive'), wait: avg('wait'),
      open: S.open.length, inProgress: S.robots.filter((r) => r.task).length,
      counts, tooClose: S.tooClose, minSep: S.minSep, battery: bat / S.robots.length,
      dockQueue: S.robots.filter((r) => r.state === 'waiting' && r.waitFor.startsWith('dock')).length,
    };
  };
  S.kpis = function () {
    const m = S.metrics();
    return [
      { label: 'Bag runs per hour', value: m.runsHr.toFixed(1), note: `≈ ${Math.round(m.runsHr * BAGS_PER_RUN)} bags/hr at ${BAGS_PER_RUN} bags a run (assumed) · ${m.completed} done` },
      { label: 'Bag run time', value: m.run ? Math.round(m.run) : '–', unit: 's', note: m.run ? `request to done · ${Math.round(m.wait)} s waiting for a robot` : 'waiting for the first run' },
      { label: 'Robots too close', value: m.tooClose, alert: m.tooClose > 0, pill: m.tooClose ? ['crit', 'Review'] : ['good', 'None'], note: `centres under ${VIC} m · closest ${Number.isFinite(m.minSep) ? m.minSep.toFixed(2) + ' m' : '–'}` },
      { label: 'Runs waiting for a robot', value: m.open, alert: m.open > 5, note: `${m.inProgress} under way · ${m.dockQueue} robot${m.dockQueue === 1 ? '' : 's'} queued for a dock` },
      { label: 'Robots out of their bays', value: S.active(), unit: `of ${S.robots.length}`, note: `${m.counts.chg} charging · ${m.counts.hold} ready · ${Math.round(m.battery * 100)}% mean battery` },
    ];
  };
  S.charts = [
    { title: 'Bag runs per hour', key: 'runsHr', unit: 'runs/hr', color: 'var(--accent)', yMin: 10 },
    { title: 'Runs waiting for a robot', key: 'open', unit: 'waiting', color: 'var(--warn)', yMin: 4 },
  ];
  S.standInfo = function () {
    return A.stands.map((s) => {
      const at = S.robots.find((r) => r.at === s.load && r.state === 'action');
      const booked = S.robots.filter((r) => r.task && r.task.stand === s.id && r.task.state === 'assigned').length;
      return { id: s.id, kind: s.kind, at: at ? at.name : null, booked, done: S.standDone[s.id] };
    });
  };
  S.dockInfo = function () {
    return A.docks.map((d) => {
      const o = S.groupOwner[d.group];
      const queue = S.robots.filter((r) => r.state === 'waiting' && r.waitFor.includes(d.group.replace('dock_', ''))).length;
      return { name: d.name, kind: d.kind, holder: o !== undefined ? S.robots[o].name : null, queue };
    });
  };
  S.groupHolder = (g) => (S.groupOwner[g] !== undefined ? S.groupOwner[g] : null);
  S.robotInfo = function (r) {
    const st = r.plan[0];
    const dest = r.state === 'parked' ? placeName(A, r.bay) : st && st.kind === 'go' ? placeName(A, st.to) : r.at != null ? placeName(A, r.at) : '–';
    return {
      doing: r.state === 'action' ? (r.action.name === 'load' ? 'Loading' : 'Unloading')
        : r.state === 'turning' ? 'Turning on the spot'
        : r.state === 'waiting' ? `Waiting for the ${r.waitFor || 'way ahead'}` : null,
      dest, task: r.task ? `${r.task.label} · ${r.task.route}` : 'None',
      battery: r.battery * 100, speed: r.v, runs: r.runs, dist: r.dist,
    };
  };
  /** Points still to drive, for the selected robot's trace. */
  S.pathAhead = function (r) {
    if (!r.route) return [];
    const p = [{ x: r.x, y: r.y }];
    for (let k = r.route.i + 1; k < r.route.path.length; k++) p.push(A.V[r.route.path[k]]);
    return p;
  };
  S.warm = (sec) => { for (let i = 0; i < sec / 0.1; i++) S.step(0.1); };
  S.reset = (seed) => { if (seed != null) S.seed = seed; reset(); };
  S.foot = `Simulation of the planned ${A.fleetBays.length}-robot fleet on the Open-RMF nav graph, not live telemetry. `
    + `Nav2 speed ${F.drive_speed} m/s (stand lanes 0.3), ${F.load_s} s loads, one robot at a time in a dock zone, `
    + `battery from the adapter's model. ${BAGS_PER_RUN} bags a run is assumed.`;
  reset();
  return S;
}
