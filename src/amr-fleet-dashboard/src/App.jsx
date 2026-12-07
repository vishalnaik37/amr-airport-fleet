import { useEffect, useState } from 'react';
import { useSimulation } from './hooks/useSimulation.js';
import ControlBar from './components/ControlBar.jsx';
import KpiStrip from './components/KpiStrip.jsx';
import MapCanvas from './components/MapCanvas.jsx';
import EventLog from './components/EventLog.jsx';
import LineChart from './components/LineChart.jsx';
import { StatePanel, StandsPanel, RobotPanel } from './components/SidePanels.jsx';

export default function App() {
  const {
    sim, snap, error, runs, source, setSource, playing, setPlaying, speed, setSpeed, demand, setDemand, seek, reset,
  } = useSimulation();
  const [selected, setSelected] = useState(null);

  // spacebar toggles play / pause
  useEffect(() => {
    const onKey = (e) => {
      const tag = e.target.tagName;
      if (e.code === 'Space' && !['INPUT', 'BUTTON', 'SELECT'].includes(tag)) {
        e.preventDefault();
        setPlaying((p) => !p);
      }
    };
    document.addEventListener('keydown', onKey);
    return () => document.removeEventListener('keydown', onKey);
  }, [setPlaying]);

  if (error) {
    return (
      <div className="wrap"><div className="panel">
        <h2>Could not load the data</h2>
        <p>{error}</p>
        <p className="hint">Run <code>npm run data</code> (scripts/export_data.py) to export the nav graph and the recorded runs.</p>
      </div></div>
    );
  }
  if (!sim || !snap) return <div className="wrap"><div className="panel"><p className="hint">Loading the airport…</p></div></div>;

  const replay = snap.mode === 'replay';
  const onSource = (id) => { setSelected(null); setSource(id); };
  const onReset = () => { reset(); if (!replay) setSelected(null); };

  return (
    <div className="wrap">
      <ControlBar
        runs={runs} source={source} onSource={onSource} mode={snap.mode} fleetSize={sim.A.bays.length}
        playing={playing} onPlayPause={() => setPlaying((p) => !p)}
        speed={speed} onSpeed={setSpeed}
        onReset={onReset}
        demand={demand} onDemand={setDemand}
        t={snap.t} duration={snap.duration} onSeek={seek}
      />

      {replay && sim.summary.description && (
        <div className="panel scen"><b>{sim.summary.title}.</b> {sim.summary.description}</div>
      )}

      <KpiStrip kpis={snap.kpis} />

      <div className="main">
        <div>
          <MapCanvas sim={sim} selected={selected} onSelect={setSelected} />
          <EventLog events={snap.events} title={replay ? 'Run log: scenario, Open-RMF and bag runs' : 'Dispatcher log'} />
        </div>
        <div className="side">
          <StatePanel counts={snap.counts} total={snap.robots.length} />
          <StandsPanel stands={snap.stands} docks={snap.docks} />
          <RobotPanel robots={snap.robots} selected={selected} onSelect={setSelected} />
        </div>
      </div>

      <div className="lower">
        {snap.charts.map((c) => (
          <LineChart key={c.key} title={c.title} series={snap.series} dataKey={c.key} tNow={snap.t}
                     tEnd={replay ? snap.duration : null} color={c.color} unit={c.unit} yMin={c.yMin} line={c.line}
                     caption={replay ? 'Whole run, sim time' : null} />
        ))}
      </div>

      <div className="foot">{snap.foot}</div>
    </div>
  );
}
