import { useEffect, useRef, useState } from 'react';
import { HBars, XYChart } from './Charts.jsx';

/*
 * Speed-test screen (task T20): the planned 10-robot fleet (engine.js, the same rules as the fleet view) under
 * rising demand, in a worker. How many bag runs an hour it delivers, how long runs and waits take, robots too
 * close or held on the lanes, and how long the dispatcher takes to decide (T03 target: under 10 ms). Below, how
 * fast Isaac Sim ran in each recorded run.
 */
const DEMANDS = [4, 8, 12, 16, 20, 24, 30, 36];   // bag runs asked per hour, for the 10-robot fleet
const S1 = 'var(--series-1)', S2 = 'var(--series-2)';
const f1 = (v) => (v == null ? '–' : v.toFixed(1));
const f2 = (v) => (v == null ? '–' : v.toFixed(2));
const fms = (v) => (v == null ? '–' : v < 0.1 ? '< 0.1' : v.toFixed(1)); // the browser's clock ticks in 0.1 ms

export default function SpeedTest({ airport, runs }) {
  const [points, setPoints] = useState([]);
  const [state, setState] = useState('idle');
  const [hours, setHours] = useState(1);
  const worker = useRef(null);
  useEffect(() => () => worker.current && worker.current.terminate(), []);
  // ?autorun=1 starts the test on opening (for a demo)
  useEffect(() => { if (new URLSearchParams(window.location.search).get('autorun')) start(); }, []); // eslint-disable-line react-hooks/exhaustive-deps

  const start = () => {
    if (worker.current) worker.current.terminate();
    setPoints([]); setState('running');
    const w = new Worker(new URL('../sim/speedtest.worker.js', import.meta.url), { type: 'module' });
    worker.current = w;
    w.onmessage = (e) => {
      if (e.data.type === 'point') setPoints((p) => [...p, e.data]);
      if (e.data.type === 'done') { setState('done'); w.terminate(); worker.current = null; }
    };
    w.onerror = (e) => { setState(`error: ${e.message}`); };
    w.postMessage({ raw: airport.raw, demands: DEMANDS, hours, seed: 3 });
  };

  const cap = points.length ? Math.max(...points.map((p) => p.delivered)) : null;
  const worstDecision = points.length ? Math.max(...points.map((p) => p.decisionMax || 0)) : null;
  const speed = points.length ? points.reduce((s, p) => s + p.simSpeed, 0) / points.length : null;
  const rtf = runs.filter((r) => r.real_time_factor > 0);

  return (
    <div className="screen">
      <div className="panel scen">
        <b>Speed test.</b> The planned fleet of {airport.fleetBays.length} robots, simulated on the Open-RMF nav graph with the fleet
        view’s rules (Nav2 speeds, 20 s loads, one robot per dock zone, battery model), is asked for more and more bag runs:
        {' '}{DEMANDS.join(', ')} an hour, each for {hours} h after a 30 min warm-up. It measures what the fleet delivers and the
        dispatcher’s decision time against the T03 target of 10 ms. This is the dashboard’s planning model, not Open-RMF:
        Open-RMF does not log its planning time.
        <div className="ctl" style={{ marginTop: 10 }}>
          <button type="button" className="primary" onClick={start} disabled={state === 'running'}>
            {state === 'running' ? `Running… ${points.length} of ${DEMANDS.length}` : points.length ? 'Run again' : 'Run speed test'}
          </button>
          <label className="ctl">
            <span className="eyebrow">Hours each</span>
            <select value={hours} onChange={(e) => setHours(Number(e.target.value))} disabled={state === 'running'}>
              {[1, 2, 4].map((h) => <option key={h} value={h}>{h} h</option>)}
            </select>
          </label>
          {state.startsWith('error') && <span className="pill crit">{state}</span>}
        </div>
      </div>

      {points.length > 0 && (
        <>
          <div className="kpis">
            <div className="kpi"><div className="eyebrow">Most bag runs delivered</div><div className="val"><span>{cap.toFixed(1)}</span><span className="unit">an hour</span></div><div className="note">one hatch dock: its zone (and Lane 1 there) sets the limit</div></div>
            <div className={`kpi${worstDecision > 10 ? ' alert' : ''}`}><div className="eyebrow">Slowest decision</div><div className="val"><span>{f1(worstDecision)}</span><span className="unit">ms</span></div><div className="note">{worstDecision > 10 ? 'over' : 'under'} the 10 ms target (T03), after warm-up</div></div>
            <div className="kpi"><div className="eyebrow">Robots too close</div><div className="val"><span>{points.reduce((s, p) => s + p.tooClose, 0)}</span></div><div className="note">centres under 1.5 m, over all demands</div></div>
            <div className="kpi"><div className="eyebrow">Longest hold on a lane</div><div className="val"><span>{Math.round(Math.max(...points.map((p) => p.longestHeld)))}</span><span className="unit">s</span></div><div className="note">robot waiting outside its bay</div></div>
            <div className="kpi"><div className="eyebrow">Simulation speed</div><div className="val"><span>{Math.round(speed)}×</span></div><div className="note">real time, in this browser</div></div>
          </div>
          <div className="lower">
            <XYChart title="Bag runs an hour: asked and delivered"
                     series={[{ key: 'd', name: 'Delivered', color: S1, points: points.map((p) => ({ x: p.demand, y: p.delivered })) }]}
                     xLabel="asked per hour" yLabel="delivered per hour" diag="delivered = asked" caption="Below the dashed line the fleet falls behind and runs queue" />
            <HBars title="Dispatcher decision time (ms)"
                   rows={points.map((p) => ({ label: `${p.demand} runs/h`, values: { med: p.decisionMedian, max: p.decisionMax }, note: `${p.decisions} decisions` }))}
                   series={[{ key: 'med', name: 'Median', color: S1 }, { key: 'max', name: 'Slowest', color: S2 }]}
                   fmt={(v) => v.toFixed(2)} unit=" ms" limit={{ value: 10, label: 'T03 target 10 ms' }}
                   caption="Each decision gives every waiting run to the robot that reaches it soonest" />
          </div>
          <div className="panel">
            <h2>Results</h2>
            <table className="matrix">
              <thead><tr><th>Asked / h</th><th>Delivered / h</th><th>Run time</th><th>Wait for a robot</th><th>Waiting at the end</th><th>Too close</th><th>Closest</th><th>Longest hold</th><th>Decisions</th><th>Median</th><th>Slowest</th><th>Sim speed</th></tr></thead>
              <tbody>
                {points.map((p) => (
                  <tr key={p.demand}>
                    <td>{p.demand}</td><td>{f1(p.delivered)}</td><td>{Math.round(p.runTime || 0)} s</td><td>{Math.round(p.waitForRobot || 0)} s</td>
                    <td className={p.openAtEnd > 3 ? 'vd no' : ''}>{p.openAtEnd}</td><td className={p.tooClose ? 'vd no' : 'vd ok'}>{p.tooClose}</td>
                    <td>{f2(p.closest)} m</td><td>{p.longestHeld} s</td><td>{p.decisions}</td><td>{fms(p.decisionMedian)} ms</td>
                    <td className={p.decisionMax > 10 ? 'vd no' : 'vd ok'}>{fms(p.decisionMax)} ms</td><td>{Math.round(p.simSpeed)}×</td>
                  </tr>
                ))}
              </tbody>
            </table>
            <p className="hint">The first decision of a run also plans the routes from scratch: {f1(points[0].firstDecision)} ms (not counted above). The browser’s clock ticks in steps of 0.1 ms, so shorter decisions show as “&lt; 0.1 ms”.</p>
          </div>
        </>
      )}

      <HBars title="Isaac Sim speed in the recorded runs (× real time)"
             rows={rtf.map((r) => ({ label: `${r.task} · ${r.name === r.id ? 'Open-RMF end to end' : r.title}`.slice(0, 34), values: { rtf: r.real_time_factor }, note: r.checks ? r.checks.label : '' }))}
             series={[{ key: 'rtf', name: 'Real-time factor', color: S1 }]} fmt={(v) => v.toFixed(2)} unit="×" minMax={1}
             limit={{ value: 1, label: 'real time' }}
             caption="Simulation seconds per wall-clock second; low values: the laptop GPU throttled on battery" />
    </div>
  );
}
