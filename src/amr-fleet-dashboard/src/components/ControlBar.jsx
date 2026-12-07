import { SPEEDS, mmss } from '../constants.js';
import { LIVE, PLANNED } from '../hooks/useSimulation.js';

/** Source picker, play / pause, speed, and the demand slider (simulation) or the timeline (replay). */
export default function ControlBar({ runs, source, onSource, mode, playing, onPlayPause, speed, onSpeed, onReset,
  demand, onDemand, t, duration, onSeek, fleetSize }) {
  const groups = {};
  for (const r of runs) (groups[r.task] = groups[r.task] || []).push(r);
  return (
    <div className="ctlbar">
      <div className="title">
        <h1>AMR Fleet Dashboard</h1>
        <div className="sub">
          iw_hub fleet · Isaac Sim airport · {mode === 'replay' ? 'replay of a recorded Open-RMF run' : mode === 'live' ? 'live from Open-RMF' : `simulated plan of ${fleetSize} robots`}
        </div>
      </div>

      <label className="ctl" htmlFor="source">
        <span className="eyebrow">Show</span>
        <select id="source" value={source} onChange={(e) => onSource(e.target.value)}>
          <option value={PLANNED}>Planned fleet: {fleetSize} robots (simulation)</option>
          <option value={LIVE}>Live: the running Open-RMF fleet (fleet_monitor)</option>
          {Object.entries(groups).map(([task, list]) => (
            <optgroup key={task} label={`Recorded runs, ${task}`}>
              {list.map((r) => (
                <option key={r.id} value={r.id}>
                  {r.title} · {r.completed}/{r.bag_runs} runs{r.min_separation_m != null ? ` · closest ${r.min_separation_m} m` : ''}
                </option>
              ))}
            </optgroup>
          ))}
        </select>
      </label>

      {mode !== 'live' && <div className="ctl">
        <button type="button" className="primary" onClick={onPlayPause} aria-label={playing ? 'Pause' : 'Play'}>
          {playing ? 'Pause' : 'Play'}
        </button>
        <div className="seg" role="group" aria-label="Playback speed">
          {SPEEDS.map((s) => (
            <button key={s} type="button" aria-pressed={speed === s} onClick={() => onSpeed(s)}>{s}x</button>
          ))}
        </div>
        <button type="button" onClick={onReset}>{mode === 'replay' ? 'Restart' : 'Reset'}</button>
      </div>}

      {mode === 'live' ? (
        <div className="ctl">
          <span className="live" data-on={t > 0 ? '1' : '0'}><span className="dot" /><span>{t > 0 ? 'Live' : 'Waiting for fleet_monitor'}</span></span>
          <span className="clock">{mmss(t)}</span>
        </div>
      ) : mode === 'replay' ? (
        <label className="ctl" htmlFor="timeline">
          <span className="eyebrow">Time</span>
          <input id="timeline" type="range" min="0" max={Math.round(duration)} step="1" value={Math.round(t)}
                 onChange={(e) => onSeek(Number(e.target.value))} style={{ width: 200 }} />
          <span className="clock">{mmss(t)} / {mmss(duration)}</span>
        </label>
      ) : (
        <>
          <label className="ctl" htmlFor="demand">
            <span className="eyebrow">Bag runs / hour</span>
            <input id="demand" type="range" min="2" max="40" step="1" value={demand}
                   onChange={(e) => onDemand(Number(e.target.value))} />
            <span className="num" style={{ minWidth: 20 }}>{demand}</span>
          </label>
          <div className="ctl">
            <span className="live" data-on={playing ? '1' : '0'}>
              <span className="dot" />
              <span>{playing ? 'Running' : 'Paused'}</span>
            </span>
            <span className="clock">{mmss(t)}</span>
          </div>
        </>
      )}
    </div>
  );
}
