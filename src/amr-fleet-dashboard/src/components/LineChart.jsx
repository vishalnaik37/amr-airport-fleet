import { useEffect, useRef, useState } from 'react';
import { fmt, mmss } from '../constants.js';

const WINDOW = 1800; // seconds of history shown

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

function niceStep(s) {
  const p = Math.pow(10, Math.floor(Math.log10(s)));
  const f = s / p;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * p;
}

/**
 * Small area chart with grid, emphasised end point and a hover crosshair.
 * `series` is [{ t, <key>: value }], `tNow` is the current simulation time.
 */
export default function LineChart({ title, series, dataKey, tNow, tEnd, color, unit, yMin, line: limit, caption }) {
  const ref = useRef(null);
  const [hoverX, setHoverX] = useState(null);
  const [tip, setTip] = useState(null);

  useEffect(() => {
    const c = ref.current;
    const x = c.getContext('2d');
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = c.clientWidth, h = c.clientHeight;
    if (!w) return;
    if (c.width !== Math.round(w * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    x.setTransform(dpr, 0, 0, dpr, 0, 0);
    x.clearRect(0, 0, w, h);

    const pts = series.filter((d) => d[dataKey] != null);
    const data = pts.map((d) => d[dataKey]);
    const ts = pts.map((d) => d.t);
    const num = (v) => (mx < 10 ? v.toFixed(1) : fmt(v));
    const col = color.startsWith('var(') ? css(color.slice(4, -1)) : color;
    const ink2 = css('--ink-2'), ink3 = css('--ink-3'), line = css('--line'), surface = css('--surface');
    const L = 38, R = 8, T = 8, B = 20, pw = w - L - R, ph = h - T - B;

    let mx = Math.max(yMin || 1, Math.max(1, ...data) * 1.15);
    if (limit) mx = Math.max(mx, limit * 1.3);
    const step = niceStep(mx / 4);
    mx = Math.ceil(mx / step) * step;

    x.font = '11px "IBM Plex Mono", monospace';
    x.textAlign = 'right'; x.textBaseline = 'middle';
    for (let v = 0; v <= mx + 0.001; v += step) {
      const yy = T + ph - (v / mx) * ph;
      x.strokeStyle = line; x.lineWidth = 1;
      x.beginPath(); x.moveTo(L, yy + 0.5); x.lineTo(w - R, yy + 0.5); x.stroke();
      x.fillStyle = ink3; x.fillText(num(v), L - 6, yy);
    }

    // a replay shows its whole run; the simulation the last 30 minutes
    const t0 = tEnd ? 0 : Math.max(0, tNow - WINDOW);
    const t1 = tEnd ? Math.max(tEnd, 60) : Math.max(tNow, t0 + 300);
    const tick = t1 - t0 > 1500 ? 300 : t1 - t0 > 600 ? 120 : 60;
    const px = (t) => L + ((t - t0) / (t1 - t0)) * pw;
    const py = (v) => T + ph - (v / mx) * ph;

    x.textAlign = 'center'; x.textBaseline = 'top'; x.fillStyle = ink3;
    for (let tm = Math.ceil(t0 / tick) * tick; tm <= t1; tm += tick) x.fillText(`${Math.floor(tm / 60)}m`, px(tm), h - B + 5);
    if (limit) {
      x.strokeStyle = css('--crit'); x.lineWidth = 1; x.setLineDash([4, 3]);
      x.beginPath(); x.moveTo(L, py(limit) + 0.5); x.lineTo(w - R, py(limit) + 0.5); x.stroke(); x.setLineDash([]);
      x.fillStyle = css('--crit'); x.textAlign = 'left'; x.textBaseline = 'bottom';
      x.fillText(`${limit} m limit`, L + 4, py(limit) - 2);
    }

    if (data.length > 1) {
      x.beginPath();
      data.forEach((d, i) => (i ? x.lineTo(px(ts[i]), py(d)) : x.moveTo(px(ts[i]), py(d))));
      x.strokeStyle = col; x.lineWidth = 2; x.lineJoin = 'round'; x.stroke();
      x.lineTo(px(ts[ts.length - 1]), T + ph); x.lineTo(px(ts[0]), T + ph); x.closePath();
      x.globalAlpha = 0.14; x.fillStyle = col; x.fill(); x.globalAlpha = 1;

      const lx = px(ts[ts.length - 1]), ly = py(data[data.length - 1]);
      x.beginPath(); x.arc(lx, ly, 4, 0, Math.PI * 2); x.fillStyle = col; x.fill();
      x.lineWidth = 2; x.strokeStyle = surface; x.stroke();
    }

    let nextTip = null;
    if (hoverX != null && data.length) {
      let best = 0, bd = Infinity;
      ts.forEach((t, i) => { const d = Math.abs(px(t) - hoverX); if (d < bd) { bd = d; best = i; } });
      const X = px(ts[best]), Y = py(data[best]);
      x.strokeStyle = ink2; x.lineWidth = 1; x.setLineDash([3, 3]);
      x.beginPath(); x.moveTo(X + 0.5, T); x.lineTo(X + 0.5, T + ph); x.stroke(); x.setLineDash([]);
      x.beginPath(); x.arc(X, Y, 4, 0, Math.PI * 2); x.fillStyle = col; x.fill();
      x.lineWidth = 2; x.strokeStyle = surface; x.stroke();
      nextTip = { left: Math.max(50, Math.min(w - 50, X + 14)), top: Y + 40, text: `${mmss(ts[best])} · ${num(data[best])} ${unit}` };
    }
    setTip(nextTip);
  }, [series, dataKey, tNow, tEnd, color, unit, yMin, limit, hoverX]);

  const vals = series.filter((d) => d[dataKey] != null);
  const now = vals.length ? vals[vals.length - 1][dataKey] : null;
  return (
    <div className="panel chart">
      <h2>{title}</h2>
      <canvas
        ref={ref}
        onPointerMove={(e) => setHoverX(e.clientX - e.currentTarget.getBoundingClientRect().left)}
        onPointerLeave={() => setHoverX(null)}
      />
      <div className="cap"><span>{caption || 'Last 30 sim minutes'}</span><span className="num">{now == null ? '–' : now < 10 ? now.toFixed(1) : fmt(now)} now</span></div>
      {tip && <div className="tip" style={{ left: tip.left, top: tip.top }}>{tip.text}</div>}
    </div>
  );
}
