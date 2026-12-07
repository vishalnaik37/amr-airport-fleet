import { useCallback, useEffect, useRef, useState } from 'react';
import { loadAirport } from '../sim/airport.js';
import { createSim } from '../sim/engine.js';
import { createReplay } from '../sim/replay.js';
import { createLive, LIVE_URL } from '../sim/live.js';

const STEP = 0.1; // fixed simulation step, seconds
const UI_PERIOD = 0.25; // how often React re-renders the panels, real seconds
const BASE = import.meta.env.BASE_URL;
export const PLANNED = 'planned';
export const LIVE = 'live';
// ?live=1 (or ?live=ws://host:port) opens the live view of a running fleet
const liveParam = new URLSearchParams(window.location.search).get('live');
const liveUrl = liveParam && liveParam.startsWith('ws') ? liveParam : LIVE_URL;

/** Plain-data copy of what the panels need, so React never holds the mutable engine objects. */
function takeSnapshot(sim) {
  return {
    mode: sim.mode,
    t: sim.t,
    duration: sim.duration || null,
    kpis: sim.kpis(),
    counts: sim.metrics().counts,
    stands: sim.standInfo(),
    docks: sim.dockInfo(),
    events: sim.events.slice(0, 18).map((e) => ({ ...e })),
    series: sim.series.slice(),
    charts: sim.charts,
    foot: sim.foot,
    robots: sim.robots.map((r) => ({
      id: r.id, name: r.name, cls: sim.classify(r), battery: r.battery * 100, ...sim.robotInfo(r),
    })),
  };
}

/**
 * Loads the airport and the list of recorded runs, then owns the current source: the planned-fleet
 * simulation or the replay of one recorded run, and its clock.
 * - the source lives in a ref and is stepped inside one requestAnimationFrame loop
 * - the canvas map reads `simRef.current` directly every frame (no React work per frame)
 * - panels get a fresh `snap` four times a second
 */
export function useSimulation({ seed = 11, demand: demand0 = 16, warmup = 2400 } = {}) {
  const simRef = useRef(null);
  const [airport, setAirport] = useState(null);
  const [runs, setRuns] = useState([]);
  const [error, setError] = useState(null);
  const [source, setSourceState] = useState(PLANNED);
  const [sim, setSim] = useState(null);
  const [playing, setPlaying] = useState(true);
  const [speed, setSpeed] = useState(10);
  const [demand, setDemandState] = useState(demand0);
  const [snap, setSnap] = useState(null);
  const [initial, setInitial] = useState(null); // ?run=<id> in the address: open that recorded run

  const playingRef = useRef(playing);
  const speedRef = useRef(speed);
  playingRef.current = playing;
  speedRef.current = speed;

  useEffect(() => {
    loadAirport(BASE)
      .then((A) => {
        setAirport(A);
        const s = createSim({ airport: A, seed, demand: demand0 });
        s.warm(warmup);
        simRef.current = s; setSim(s); setSnap(takeSnapshot(s));
        const want = new URLSearchParams(window.location.search).get('run');
        if (want) setInitial(want);
        else if (liveParam) setInitial(LIVE);
      })
      .catch((e) => setError(String(e.message || e)));
    fetch(`${BASE}runs/index.json`).then((r) => (r.ok ? r.json() : [])).then(setRuns).catch(() => setRuns([]));
  }, [seed, demand0, warmup]);

  const setSource = useCallback(async (id) => {
    if (!airport) return;
    setSourceState(id);
    let s;
    if (simRef.current && simRef.current.close) simRef.current.close();   // the live feed's socket
    if (id === LIVE) {
      s = createLive({ airport, url: liveUrl });
      setSpeed(1);
    } else if (id === PLANNED) {
      s = createSim({ airport, seed, demand });
      s.warm(warmup);
      setSpeed(10);
    } else {
      try {
        const res = await fetch(`${BASE}runs/${id}.json`);
        if (!res.ok) throw new Error(`runs/${id}.json: ${res.status}`);
        s = createReplay({ airport, run: await res.json(), id });
        const t0 = Number(new URLSearchParams(window.location.search).get('t'));
        if (t0 > 0) s.seek(t0); // ?t=<s>: open the run at that sim time
        setSpeed(10);
      } catch (e) { setError(String(e.message || e)); return; }
    }
    simRef.current = s; setSim(s); setSnap(takeSnapshot(s)); setPlaying(true);
    const url = new URL(window.location.href);
    url.searchParams.delete('live');
    if (id === PLANNED) url.searchParams.delete('run');
    else if (id === LIVE) { url.searchParams.delete('run'); url.searchParams.set('live', '1'); }
    else url.searchParams.set('run', id);
    window.history.replaceState(null, '', url);
  }, [airport, seed, demand, warmup]);

  useEffect(() => { if (initial && airport) { setSource(initial); setInitial(null); } }, [initial, airport, setSource]);

  useEffect(() => {
    if (!sim) return undefined;
    let raf;
    let last = performance.now();
    let acc = 0;
    let ui = 0;
    const frame = (now) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      if (playingRef.current) {
        acc += dt * speedRef.current;
        let n = 0;
        while (acc >= STEP && n < 60) { sim.step(STEP); acc -= STEP; n++; }
        if (n === 60) acc = 0;
        if (sim.duration && sim.t >= sim.duration) setPlaying(false);
      }
      ui += dt;
      if (ui > UI_PERIOD) { ui = 0; setSnap(takeSnapshot(sim)); }
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(raf);
  }, [sim]);

  const setDemand = useCallback((v) => { if (sim && sim.mode === 'sim') sim.demand = v; setDemandState(v); }, [sim]);
  const seek = useCallback((t) => { if (sim && sim.seek) { sim.seek(t); setSnap(takeSnapshot(sim)); } }, [sim]);
  const reset = useCallback(() => {
    if (!sim) return;
    sim.reset();
    if (sim.mode === 'sim') sim.warm(60);
    setSnap(takeSnapshot(sim)); setPlaying(true);
  }, [sim]);

  return { sim, snap, error, runs, source, setSource, playing, setPlaying, speed, setSpeed, demand, setDemand, seek, reset };
}
