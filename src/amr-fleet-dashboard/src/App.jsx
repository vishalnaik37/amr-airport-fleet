import { useEffect, useState } from 'react';
import { useSimulation } from './hooks/useSimulation.js';
import ControlBar from './components/ControlBar.jsx';
import KpiStrip from './components/KpiStrip.jsx';
import MapCanvas from './components/MapCanvas.jsx';
import EventLog from './components/EventLog.jsx';
import LineChart from './components/LineChart.jsx';
import { StatePanel, StandsPanel, RobotPanel } from './components/SidePanels.jsx';
import Performance from './components/Performance.jsx';
import SpeedTest from './components/SpeedTest.jsx';

const SCREENS = [['fleet', 'Fleet view'], ['performance', 'Performance'], ['speed', 'Speed test']];

export default function App() {
  const {
    sim, snap, error, runs, source, setSource, playing, setPlaying, speed, setSpeed, demand, setDemand, seek, reset,
  } = useSimulation();
  const [selected, setSelected] = useState(null);
  const [screen, setScreenState] = useState(() => {
    const v = new URLSearchParams(window.location.search).get('screen'); // ?screen=performance|speed
    return SCREENS.some(([k]) => k === v) ? v : 'fleet';
  });
  const setScreen = (k) => {
    setScreenState(k);
    const url = new URL(window.location.href);
    if (k === 'fleet') url.searchParams.delete('screen'); else url.searchParams.set('screen', k);
    window.history.replaceState(null, '', url);
  };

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

  const tabs = (
    <div className="tabs" role="tablist" aria-label="Screens">
      {SCREENS.map(([k, label]) => (
        <button key={k} type="button" role="tab" aria-selected={screen === k} onClick={() => setScreen(k)}>{label}</button>
      ))}
    </div>
  );
  if (screen !== 'fleet') {
    return (
      <div className="wrap">
        <div className="ctlbar">
          <div className="title"><h1>AMR Fleet Dashboard</h1><div className="sub">iw_hub fleet · Isaac Sim airport · {screen === 'performance' ? 'recorded runs, checked' : 'planned fleet under load'}</div></div>
          {tabs}
        </div>
        {screen === 'performance'
          ? <Performance runs={runs} onOpenRun={(id) => { onSource(id); setScreen('fleet'); }} />
          : <SpeedTest airport={sim.A} runs={runs} />}
      </div>
    );
  }

  return (
    <div className="wrap">
      {tabs}
      <ControlBar
        runs={runs} source={source} onSource={onSource} mode={snap.mode} fleetSize={sim.A.fleetBays.length}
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
