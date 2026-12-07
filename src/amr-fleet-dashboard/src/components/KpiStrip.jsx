function Kpi({ label, value, unit, note, alert, pill }) {
  return (
    <div className={`kpi${alert ? ' alert' : ''}`}>
      <div className="eyebrow">{label}</div>
      <div className="val">
        <span>{value}</span>
        {unit && <span className="unit">{unit}</span>}
        {pill && <span className={`pill ${pill[0]}`}>{pill[1]}</span>}
      </div>
      <div className="note">{note || ' '}</div>
    </div>
  );
}

/** The five headline numbers; each source (simulation or replay) says which. */
export default function KpiStrip({ kpis }) {
  return (
    <div className="kpis">
      {kpis.map((k) => <Kpi key={k.label} {...k} />)}
    </div>
  );
}
