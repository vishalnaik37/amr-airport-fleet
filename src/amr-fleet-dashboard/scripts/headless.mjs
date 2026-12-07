// Runs the planned-fleet simulation without a browser: throughput, robots too close, stalls
// (a robot held on the lanes for over 15 min; waiting in its own bay to set off is queueing, not a stall).
//   npm run test:sim        (needs public/data/airport.json: npm run data)
import { readFileSync } from 'node:fs';
import { buildAirport } from '../src/sim/airport.js';
import { createSim } from '../src/sim/engine.js';

const A = buildAirport(JSON.parse(readFileSync(new URL('../public/data/airport.json', import.meta.url))));
const HOURS = Number(process.env.HOURS || 2);
let bad = 0;

// one bag run alone, to compare with the recorded runs (T13 / T16 baselines)
for (const [label, dep] of [['departure makeup_1 -> C3 (T16 baseline: 389 s)', 'C3'], ['departure makeup_1 -> B2 (T13: 404 s)', 'B2']]) {
  const sim = createSim({ airport: A, seed: 1, demand: 0 });
  const r = sim.robots.find((x) => x.name === 'iw_hub_2');
  const st = A.stands.find((s) => s.id === dep);
  sim.open.push({ id: 1, kind: 'dep', stand: dep, tReq: 0, state: 'open', label: 'TEST', route: '', pickup: A.byName.makeup_1, drop: st.load });
  for (const o of sim.robots) if (o !== r) o.battery = 0; // only iw_hub_2 may take it
  let t = 0;
  while (!sim.done.length && t < 3000) { sim.step(0.1); t += 0.1; }
  console.log(`${label}: ${sim.done.length ? Math.round(sim.done[0].drive) + ' s' : 'not done'} (park_2 -> dock -> stand)`);
}

for (const seed of [1, 2, 3]) {
  for (const demand of [10, 20, 30]) {
    const sim = createSim({ airport: A, seed, demand });
    const waitFor = {};
    let longest = 0, who = '';
    for (let i = 0; i < HOURS * 36000; i++) {
      sim.step(0.1);
      if (i % 10) continue;
      for (const r of sim.robots) {
        const inBay = r.route && r.route.i === 0 && r.route.path[0] === r.bay;
        if (r.state === 'waiting' && !inBay) {
          waitFor[r.id] = (waitFor[r.id] || 0) + 1;
          if (waitFor[r.id] > longest) { longest = waitFor[r.id]; who = `${r.name} (${r.waitFor})`; }
        } else waitFor[r.id] = 0;
      }
    }
    const m = sim.metrics();
    const stuck = longest > 900;
    if (stuck) bad++;
    console.log(
      `seed ${seed} demand ${String(demand).padStart(2)}/h  done ${String(m.completed).padStart(3)}  ` +
      `runs/h ${m.runsHr.toFixed(1).padStart(5)}  open ${String(m.open).padStart(3)}  run ${Math.round(m.run)} s  ` +
      `too close ${m.tooClose}  closest ${m.minSep.toFixed(2)} m  longest wait ${longest} s ${who}${stuck ? '  STALL' : ''}`
    );
  }
}
process.exit(bad ? 1 : 0);
