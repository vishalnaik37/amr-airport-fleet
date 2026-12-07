import { useEffect, useState } from 'react';
import { HBars } from './Charts.jsx';

/*
 * Fleet performance screen (task T20): every recorded Open-RMF run in docs/results, checked by scenario_check.
 * The T16 report pairs each problem scenario's T15 run ("before") with its T16 run ("after").
 */
const BASE = import.meta.env.BASE_URL;
const S1 = 'var(--series-1)', S2 = 'var(--series-2)';
const pct = (b) => (b.duration && b.estimate ? (b.duration / b.estimate - 1) * 100 : null);
const nice = (s) => (s || '').replace(/^baseline: /, '').replace(/_/g, ' ');

function Tile({ label, value, unit, note, alert }) {
  return (
    <div className={`kpi${alert ? ' alert' : ''}`}>
      <div className="eyebrow">{label}</div>
      <div className="val"><span>{value}</span>{unit && <span className="unit">{unit}</span>}</div>
      <div className="note">{note}</div>
    </div>
  );
}

function Verdict({ v }) {
  if (v === true) return <td className="vd ok">pass</td>;
  if (v === false) return <td className="vd no">FAIL</td>;
  return <td className="vd na">–</td>;
}

export default function Performance({ runs, onOpenRun }) {
  const [criteria, setCriteria] = useState([]);
  useEffect(() => {
    fetch(`${BASE}runs/criteria.json`).then((r) => (r.ok ? r.json() : { criteria: [] })).then((d) => setCriteria(d.criteria || []));
  }, []);
  if (!runs.length) return <div className="panel"><p className="hint">No recorded runs: run npm run data.</p></div>;

  // T16 before / after pairs by scenario
  const t16 = runs.filter((r) => r.checks && r.checks.report === 't16_tuning');
  const scen = [...new Set(t16.map((r) => r.checks.scenario))];
  const pairs = scen.map((s) => ({
    scenario: s,
    before: t16.find((r) => r.checks.scenario === s && /before/.test(r.checks.label)),
    after: t16.find((r) => r.checks.scenario === s && /after/.test(r.checks.label)),
  })).filter((p) => p.before && p.after);
  const fails = (r) => Object.values(r.checks.verdict).filter((v) => v === false).length;
  const failsBefore = pairs.reduce((s, p) => s + fails(p.before), 0);
  const failsAfter = pairs.reduce((s, p) => s + fails(p.after), 0);
  const runsOf = (side) => pairs.reduce((s, p) => [s[0] + (p[side].completed || 0), s[1] + (p[side].bag_runs || 0)], [0, 0]);
  const [doneB, allB] = runsOf('before'), [doneA, allA] = runsOf('after');
  const closest = (side) => Math.min(...pairs.map((p) => p[side].closest_truth_m ?? p[side].min_separation_m ?? Infinity));
  const base = pairs.find((p) => /baseline/.test(p.scenario));
  const basePct = (r) => (r && r.runs[0] ? pct(r.runs[0]) : null);
  const rtf = runs.map((r) => r.real_time_factor).filter((v) => v > 0).sort((a, b) => a - b);

  const sepRows = pairs.map((p) => ({
    label: nice(p.scenario),
    values: { before: p.before.closest_truth_m ?? p.before.min_separation_m, after: p.after.closest_truth_m ?? p.after.min_separation_m },
  }));
  const timeRows = pairs.flatMap((p) => p.after.runs.map((ra, i) => {
    const rb = p.before.runs[i];
    return { label: `${nice(p.scenario)}${p.after.runs.length > 1 ? ` · ${ra.kind === 'arr' ? 'arrival' : 'departure'} ${i + 1}` : ''}`,
      values: { before: rb && rb.status === 'completed' ? pct(rb) : null, after: ra.status === 'completed' ? pct(ra) : null },
      note: [rb && rb.status !== 'completed' ? `before: ${rb.status}` : '', ra.route].filter(Boolean).join(' · ') };
  }));
  const series = [{ key: 'before', name: 'Before (T15)', color: S1 }, { key: 'after', name: 'After (T16)', color: S2 }];

  return (
    <div className="screen">
      <div className="panel scen">
        <b>Fleet performance.</b> Every recorded run with Open-RMF and Nav2 in Isaac Sim (T13–T16), checked against
        the T03 targets and T12 rules by scenario_check. “Before” is a problem scenario’s T15 run, “after” its T16 run with
        the tuned fleet rules. Distances are Isaac Sim ground truth between robot centres.
      </div>
      <div className="kpis">
        <Tile label="Checks failed, problem scenarios" value={`${failsBefore} → ${failsAfter}`} note={`T15 → T16, ${pairs.length} scenarios × ${criteria.length || 7} checks`} alert={failsAfter > 0} />
        <Tile label="Bag runs done" value={`${doneA}`} unit={`of ${allA}`} note={`after T16; before: ${doneB} of ${allB}`} alert={doneA < allA} />
        <Tile label="Undisturbed run over plan" value={basePct(base?.after) != null ? `+${basePct(base.after).toFixed(0)}` : '–'} unit="%" note={`C3 departure; T15: +${basePct(base?.before)?.toFixed(0) ?? '–'} %`} />
        <Tile label="Closest robots, after T16" value={closest('after').toFixed(2)} unit="m" note={`limit 1.5 m; before: ${closest('before').toFixed(2)} m`} alert={closest('after') < 1.5} />
        <Tile label="Isaac Sim speed" value={rtf.length ? `${rtf[rtf.length >> 1].toFixed(2)}×` : '–'} note={`median of ${rtf.length} runs, real time; ${rtf[0]?.toFixed(2)}–${rtf[rtf.length - 1]?.toFixed(2)}×`} />
      </div>

      <div className="lower">
        <HBars title="Closest approach between robots (m)" rows={sepRows} series={series} fmt={(v) => v.toFixed(2)} unit=" m"
               limit={{ value: 1.5, label: '1.5 m limit (Open-RMF vicinity)' }} caption="Isaac Sim ground truth, robot centres, both not in their bays" />
        <HBars title="Bag-run time over Open-RMF’s plan (%)" rows={timeRows} series={series} fmt={(v) => `${v >= 0 ? '+' : ''}${v.toFixed(0)}`} unit=" %"
               caption="0 % = as planned. Disturbed runs are late by design (belt stop, breakdown, queue)" />
      </div>

      <div className="panel">
        <h2>Checks per run, before and after</h2>
        <table className="matrix">
          <thead><tr><th>Scenario</th><th>Run</th>{criteria.map((c) => <th key={c.key} title={c.limit}>{c.title}</th>)}<th>Replay</th></tr></thead>
          <tbody>
            {pairs.flatMap((p) => [p.before, p.after].map((r) => (
              <tr key={r.id}>
                <td>{nice(p.scenario)}</td><td className="m">{r.checks.label}</td>
                {criteria.map((c) => <Verdict key={c.key} v={r.checks.verdict[c.key]} />)}
                <td><button type="button" className="link" onClick={() => onOpenRun(r.id)}>open</button></td>
              </tr>
            )))}
          </tbody>
        </table>
        <p className="hint">Hover a column for its limit. “–” = not in this scenario. Lanes fails after T16: going round an obstacle or a person (Open-RMF is told), one corner cut 0.74 m.</p>
      </div>

      <div className="panel">
        <h2>All recorded runs</h2>
        <table className="matrix">
          <thead><tr><th>Task</th><th>Run</th><th>Bag runs done</th><th>Closest robots</th><th>Run time (plan)</th><th>Driven</th><th>Isaac speed</th><th>Checks</th><th>Replay</th></tr></thead>
          <tbody>
            {runs.map((r) => {
              const f = r.checks ? Object.values(r.checks.verdict).filter((v) => v === false).length : null;
              return (
                <tr key={r.id}>
                  <td>{r.task}</td><td>{r.title}<div className="m">{r.checks ? `${r.checks.report.replace('_', ' ')} · ${r.checks.label}` : r.name}</div></td>
                  <td className={r.completed < r.bag_runs ? 'vd no' : ''}>{r.completed} of {r.bag_runs}</td>
                  <td>{(r.closest_truth_m ?? r.min_separation_m)?.toFixed(2) ?? '–'} m</td>
                  <td className="m">{r.runs.map((b) => `${Math.round(b.duration || 0)} s (${Math.round(b.estimate || 0)})`).join(', ')}</td>
                  <td>{Math.round(r.distance_m || 0)} m</td>
                  <td>{r.real_time_factor ? `${r.real_time_factor.toFixed(2)}×` : '–'}</td>
                  <td className={f ? 'vd no' : f === 0 ? 'vd ok' : 'vd na'}>{f == null ? '–' : f ? `${f} failed` : 'all pass'}</td>
                  <td><button type="button" className="link" onClick={() => onOpenRun(r.id)}>open</button></td>
                </tr>
              );
            })}
          </tbody>
        </table>
      </div>
    </div>
  );
}
