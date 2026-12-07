/*
 * Speed test of the planned fleet (task T20), in a worker so the page stays live.
 * For each demand (bag runs asked per hour): 30 min warm-up, then `hours` measured. Reports what the fleet
 * delivered, how long runs and waits took, robots too close, robots held on the lanes, the dispatcher's
 * decision time (T03 target: under 10 ms) and how fast the simulation ran.
 */
import { buildAirport } from './airport.js';
import { createSim } from './engine.js';

const STEP = 0.1;
const WARMUP = 1800;

self.onmessage = (e) => {
  const { raw, demands, hours, seed } = e.data;
  const A = buildAirport(raw);
  for (const demand of demands) {
    const sim = createSim({ airport: A, seed, demand });
    const wall0 = performance.now();
    sim.warm(WARMUP);
    const doneBefore = sim.done.length;
    const decBefore = sim.decisions.length;
    const firstDecision = sim.decisions.length ? sim.decisions[0].ms : null;
    const held = {};
    let longestHeld = 0;
    const steps = Math.round((hours * 3600) / STEP);
    for (let i = 0; i < steps; i++) {
      sim.step(STEP);
      if (i % 10) continue;
      for (const r of sim.robots) {
        const inBay = r.route && r.route.i === 0 && r.route.path[0] === r.bay;
        if (r.state === 'waiting' && !inBay) {
          held[r.id] = (held[r.id] || 0) + 1;
          longestHeld = Math.max(longestHeld, held[r.id]);
        } else held[r.id] = 0;
      }
    }
    const wall = (performance.now() - wall0) / 1000;
    const done = sim.done.slice(doneBefore);
    const mean = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : null);
    const ms = sim.decisions.slice(decBefore).map((d) => d.ms).sort((a, b) => a - b);
    const q = (p) => (ms.length ? ms[Math.min(ms.length - 1, Math.floor(p * ms.length))] : null);
    self.postMessage({
      type: 'point', demand,
      delivered: done.length / hours,
      runTime: mean(done.map((d) => d.run)),
      waitForRobot: mean(done.map((d) => d.wait)),
      openAtEnd: sim.open.length,
      tooClose: sim.tooClose,
      closest: Number.isFinite(sim.minSep) ? sim.minSep : null,
      longestHeld,
      decisions: ms.length, decisionMedian: q(0.5), decisionP95: q(0.95), decisionMax: ms.length ? ms[ms.length - 1] : null,
      firstDecision,
      simSpeed: (WARMUP + hours * 3600) / wall,
    });
  }
  self.postMessage({ type: 'done' });
};
