import { COL, STATE_ROWS, STATE_TXT } from '../constants.js';

export function StatePanel({ counts, total }) {
  return (
    <div className="panel">
      <h2>What the fleet is doing</h2>
      <table>
        <tbody>
          {STATE_ROWS.map(([key, label]) => (
            <tr key={key}>
              <td style={{ width: 20 }}>
                <i className="sw" style={{ background: COL[key], width: 14, height: 10 }} />
              </td>
              <td>{label}</td>
              <td className="n">{counts[key]}</td>
              <td className="bar">
                <div className="meter">
                  <i style={{ width: `${(counts[key] / Math.max(1, total)) * 100}%`, background: COL[key] }} />
                </div>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}

export function StandsPanel({ stands, docks }) {
  return (
    <div className="panel">
      <h2>Stands and docks</h2>
      <div className="stands">
        {stands.map((s) => (
          <div className="stand" key={s.id}>
            <b>{s.id}</b>
            <span className="st">
              {s.kind} ·{' '}
              {s.at ? `${s.at} on the stand`
                : s.booked ? `${s.booked} robot${s.booked > 1 ? 's' : ''} on the way`
                : 'no robot booked'}
            </span>
            <span className="pill">{s.done} done</span>
          </div>
        ))}
        {docks.map((d) => (
          <div className="stand" key={d.name}>
            <b style={{ color: d.kind === 'dep' ? '#d9a21f' : '#8b5cf6' }}>Dock</b>
            <span className="st">
              {d.name} ({d.kind === 'dep' ? 'departure bags' : 'arrival bags'}) · {d.holder ? `zone held by ${d.holder}` : 'zone free'}
              {d.queue ? ` · ${d.queue} waiting` : ''}
            </span>
            <span className={`pill ${d.holder ? 'warn' : 'good'}`}>{d.holder ? 'busy' : 'free'}</span>
          </div>
        ))}
      </div>
    </div>
  );
}

export function RobotPanel({ robots, selected, onSelect }) {
  const r = selected != null ? robots[selected] : null;
  let rows = null;
  if (r) {
    rows = [
      ['Robot', r.name],
      ['State', r.doing || STATE_TXT[r.cls]],
      ...(r.status ? [['Open-RMF status', r.status]] : []),
      ['Battery', `${Math.round(r.battery)}%${r.battery < 20 ? ' · low' : ''}`],
      ['Heading to', r.dest],
      ['Task', r.task],
      ['Speed', `${r.speed.toFixed(2)} m/s`],
      ['Distance', `${Math.round(r.dist)} m`],
      ['Bag runs done', r.runs],
    ];
  }
  const cols = Math.min(10, Math.max(robots.length, 2));   // 10 robots: one row
  return (
    <div className="panel">
      <h2>Robot</h2>
      <div className="fleetgrid" role="group" aria-label={`All ${robots.length} robots`}
           style={{ gridTemplateColumns: `repeat(${cols}, 1fr)` }}>
        {robots.map((b) => (
          <button key={b.id} type="button" aria-label={b.name} title={b.name} aria-pressed={b.id === selected}
                  className={b.battery < 20 ? 'lowb' : ''}
                  style={{ background: COL[b.cls], aspectRatio: robots.length <= 6 ? '3' : '1' }}
                  onClick={() => onSelect(b.id === selected ? null : b.id)}>
            {robots.length <= 6 && <span className="gridname">{b.name}</span>}
            <i style={{ width: `${Math.max(0, Math.min(100, b.battery))}%` }} />
          </button>
        ))}
      </div>
      <div className="insp" style={{ marginTop: 10 }}>
        {rows
          ? rows.map(([k, v]) => <div className="row" key={k}><span>{k}</span><span>{v}</span></div>)
          : <div className="hint">Select a robot on the map or in the grid. The bar at the foot of each square is its battery.</div>}
      </div>
    </div>
  );
}
