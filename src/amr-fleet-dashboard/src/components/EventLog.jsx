import { mmss } from '../constants.js';

const CLS = { crit: 'crit', charge: 'charge', done: 'charge', warn: 'warn', wait: 'warn' };

export default function EventLog({ events, title }) {
  return (
    <div className="panel" style={{ marginTop: 12 }}>
      <h2>{title}</h2>
      <ul className="log">
        {events.length === 0 && <li><time /><span className="hint">Nothing yet.</span></li>}
        {events.map((e, i) => (
          <li key={`${e.t}-${i}`}>
            <time>{mmss(e.t)}</time>
            <span className={CLS[e.kind] || ''}>{e.text}</span>
          </li>
        ))}
      </ul>
    </div>
  );
}
