import { useState } from 'react';

/*
 * Small SVG charts for the performance and speed-test screens (task T20). Text wears the text inks; the series
 * colours (--series-1, --series-2) only fill marks. Every chart has a legend for two series, values written beside
 * the marks, a hover tooltip, and the screens show the same numbers in a table.
 */

function niceMax(v) {
  if (!(v > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(v)));
  const f = v / p;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 2.5 ? 2.5 : f <= 5 ? 5 : 10) * p;
}

export function Legend({ series }) {
  if (series.length < 2) return null;
  return (
    <div className="legend">
      {series.map((s) => <span key={s.key}><i style={{ background: s.color }} />{s.name}</span>)}
    </div>
  );
}

/**
 * Horizontal grouped bars: rows of {label, values: {key: number|null}, note}; series [{key, name, color}].
 * limit: {value, label} draws a dashed line; fmt formats values.
 */
export function HBars({ title, rows, series, fmt = (v) => v.toFixed(0), unit = '', limit, minMax = 0, caption }) {
  const [tip, setTip] = useState(null);
  const L = 230, R = 70, W = 900, bar = 12, gap = 2, group = series.length * (bar + gap) + 14;
  const H = 26 + rows.length * group + 22;
  const all = rows.flatMap((r) => series.map((s) => r.values[s.key])).filter((v) => v != null);
  const max = niceMax(Math.max(minMax, limit ? limit.value * 1.15 : 0, ...all.map((v) => Math.abs(v))));
  const min = Math.min(0, ...all);
  const x = (v) => L + ((v - min) / (max - min)) * (W - L - R);
  const ticks = [0, 0.25, 0.5, 0.75, 1].map((f) => min + f * (max - min));
  return (
    <div className="panel chart2">
      <h2>{title}</h2>
      <Legend series={series} />
      <div className="svgwrap" onPointerLeave={() => setTip(null)}>
        <svg viewBox={`0 0 ${W} ${H}`} role="img" aria-label={`${title}. The table below has the same numbers.`}>
          {ticks.map((t) => (
            <g key={t}>
              <line x1={x(t)} x2={x(t)} y1={20} y2={H - 20} className="grid" />
              <text x={x(t)} y={H - 6} className="axis" textAnchor="middle">{fmt(t)}{unit}</text>
            </g>
          ))}
          {min < 0 && <line x1={x(0)} x2={x(0)} y1={20} y2={H - 20} className="zero" />}
          {rows.map((r, i) => {
            const y0 = 26 + i * group;
            return (
              <g key={r.label}>
                <text x={L - 10} y={y0 + (series.length * (bar + gap)) / 2 + 4} className="rowlabel" textAnchor="end">{r.label}</text>
                {series.map((s, j) => {
                  const v = r.values[s.key];
                  if (v == null) return null;
                  const y = y0 + j * (bar + gap);
                  const a = x(Math.min(0, v)), b = x(Math.max(0, v));
                  return (
                    <g key={s.key}
                       onPointerEnter={(e) => setTip({ x: e.nativeEvent.offsetX, y: e.nativeEvent.offsetY, text: `${r.label} · ${s.name}: ${fmt(v)}${unit}${r.note ? ` · ${r.note}` : ''}` })}>
                      <rect x={a} y={y - 3} width={Math.max(2, b - a) + 40} height={bar + 6} fill="transparent" />
                      <rect x={a} y={y} width={Math.max(2, b - a)} height={bar} rx={3} fill={s.color} />
                      <text x={b + 6} y={y + bar - 2} className="val">{fmt(v)}{unit}</text>
                    </g>
                  );
                })}
              </g>
            );
          })}
          {limit && (
            <g>
              <line x1={x(limit.value)} x2={x(limit.value)} y1={14} y2={H - 20} className="limit" />
              <text x={x(limit.value) + 4} y={14} className="limitlabel">{limit.label}</text>
            </g>
          )}
        </svg>
        {tip && <div className="tip" style={{ left: tip.x + 14, top: tip.y - 8 }}>{tip.text}</div>}
      </div>
      {caption && <div className="cap"><span>{caption}</span></div>}
    </div>
  );
}

/**
 * x/y lines with dots: series [{key, name, color, points: [{x, y}]}]; diag: draws y = x (dashed) with that label; limit: horizontal line.
 */
export function XYChart({ title, series, xLabel, yLabel, fmtX = (v) => v.toFixed(0), fmtY = (v) => v.toFixed(1), diag, limit, yMax, caption }) {
  const [hover, setHover] = useState(null);
  const L = 64, R = 24, T = 24, B = 48, W = 900, H = 320;
  const xs = series.flatMap((s) => s.points.map((p) => p.x));
  const ys = series.flatMap((s) => s.points.map((p) => p.y)).filter((v) => v != null);
  const x0 = 0, x1 = niceMax(Math.max(1, ...xs));
  const y1 = yMax || niceMax(Math.max(1, ...ys, diag ? x1 : 0, limit ? limit.value * 1.2 : 0));
  const px = (v) => L + ((v - x0) / (x1 - x0)) * (W - L - R);
  const py = (v) => T + (1 - v / y1) * (H - T - B);
  const steps = (top) => { const st = niceMax(top / 5); const out = []; for (let v = 0; v <= top + 1e-9; v += st) out.push(v); return out; };
  const xt = steps(x1);
  const yt = steps(y1);
  const allX = [...new Set(xs)].sort((a, b) => a - b);
  const onMove = (e) => {
    const r = e.currentTarget.getBoundingClientRect();
    const mx = ((e.clientX - r.left) / r.width) * W;
    let best = null;
    for (const v of allX) if (best == null || Math.abs(px(v) - mx) < Math.abs(px(best) - mx)) best = v;
    setHover(best == null ? null : { x: best, left: e.clientX - r.left, top: e.clientY - r.top });
  };
  return (
    <div className="panel chart2">
      <h2>{title}</h2>
      <Legend series={series} />
      <div className="svgwrap" onPointerMove={onMove} onPointerLeave={() => setHover(null)}>
        <svg viewBox={`0 0 ${W} ${H}`} role="img" aria-label={`${title}. The table below has the same numbers.`}>
          {yt.map((t) => (
            <g key={`y${t}`}>
              <line x1={L} x2={W - R} y1={py(t)} y2={py(t)} className="grid" />
              <text x={L - 8} y={py(t) + 4} className="axis" textAnchor="end">{fmtY(t)}</text>
            </g>
          ))}
          {xt.map((t) => <text key={`x${t}`} x={px(t)} y={H - B + 18} className="axis" textAnchor="middle">{fmtX(t)}</text>)}
          <text x={(L + W - R) / 2} y={H - 8} className="axis" textAnchor="middle">{xLabel}</text>
          <text x={14} y={T - 8} className="axis">{yLabel}</text>
          {diag && <line x1={px(0)} y1={py(0)} x2={px(Math.min(x1, y1))} y2={py(Math.min(x1, y1))} className="ref" />}
          {diag && <text x={px(Math.min(x1, y1) * 0.82)} y={py(Math.min(x1, y1) * 0.82) - 8} className="limitlabel">{diag}</text>}
          {limit && <line x1={L} x2={W - R} y1={py(limit.value)} y2={py(limit.value)} className="limit" />}
          {limit && <text x={W - R - 4} y={py(limit.value) - 6} className="limitlabel" textAnchor="end">{limit.label}</text>}
          {series.map((s) => {
            const pts = s.points.filter((p) => p.y != null);
            return (
              <g key={s.key}>
                <polyline points={pts.map((p) => `${px(p.x)},${py(p.y)}`).join(' ')} fill="none" stroke={s.color} strokeWidth={2} />
                {pts.map((p) => <circle key={p.x} cx={px(p.x)} cy={py(p.y)} r={4.5} fill={s.color} className="dot" />)}
              </g>
            );
          })}
          {hover && <line x1={px(hover.x)} x2={px(hover.x)} y1={T} y2={H - B} className="cross" />}
        </svg>
        {hover && (
          <div className="tip" style={{ left: hover.left + 14, top: hover.top - 8 }}>
            {xLabel} {fmtX(hover.x)}:{' '}
            {series.map((s) => { const p = s.points.find((q) => q.x === hover.x); return p && p.y != null ? `${s.name} ${fmtY(p.y)}` : null; }).filter(Boolean).join(' · ')}
          </div>
        )}
      </div>
      {caption && <div className="cap"><span>{caption}</span></div>}
    </div>
  );
}
