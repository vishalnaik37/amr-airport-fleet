import { useEffect, useRef, useState } from 'react';
import { COL, STATE_ROWS } from '../constants.js';
import { VIEWS } from '../sim/airport.js';
import { drawMap, transformFor } from './mapDraw.js';

export default function MapCanvas({ sim, selected, onSelect }) {
  const ref = useRef(null);
  const [view, setView] = useState(() => {
    const v = new URLSearchParams(window.location.search).get('view'); // ?view=east etc.
    return VIEWS[v] ? v : 'all';
  });
  const selectedRef = useRef(selected);
  const tRef = useRef(null); // current world <-> pixel transform
  selectedRef.current = selected;

  // size the canvas to its container, keeping the view's aspect ratio
  useEffect(() => {
    const cv = ref.current;
    const box = cv.parentElement;
    const fit = () => {
      const w = box.clientWidth;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const T = transformFor(view, w);
      cv.width = Math.round(w * dpr);
      cv.height = Math.round(T.H * dpr);
      cv.style.height = `${Math.round(T.H)}px`;
      cv.dataset.dpr = dpr;
      tRef.current = T;
    };
    fit();
    const ro = new ResizeObserver(fit);
    ro.observe(box);
    return () => ro.disconnect();
  }, [view]);

  // draw every animation frame straight from the source; React is not involved per frame
  useEffect(() => {
    const cv = ref.current;
    const ctx = cv.getContext('2d');
    let raf;
    const loop = () => {
      if (tRef.current) drawMap(ctx, sim, selectedRef.current, tRef.current, Number(cv.dataset.dpr || 1));
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => cancelAnimationFrame(raf);
  }, [sim]);

  const onClick = (e) => {
    const rect = ref.current.getBoundingClientRect();
    const T = tRef.current;
    let best = -1;
    let bd = 12;
    for (const r of sim.robots) {
      const [sx, sy] = T.toPx(r.x, r.y);
      const d = Math.hypot(sx - (e.clientX - rect.left), sy - (e.clientY - rect.top));
      if (d < bd) { bd = d; best = r.id; }
    }
    onSelect(best >= 0 ? best : null);
  };

  return (
    <div className="mapbox">
      <div className="mapviews" role="group" aria-label="Map view">
        {Object.entries(VIEWS).map(([k, v]) => (
          <button key={k} type="button" aria-pressed={view === k} onClick={() => setView(k)}>{v.label}</button>
        ))}
      </div>
      <canvas ref={ref} id="map" onClick={onClick}
              aria-label="Top-down map of the airport: nav graph lanes, docks, stands, bays and robots" />
      <div className="maplegend" aria-hidden="true">
        {STATE_ROWS.map(([k, label]) => (
          <span key={k}><i className="sw" style={{ background: COL[k] }} />{label}</span>
        ))}
        <span><i className="sw" style={{ background: 'rgba(217,162,31,.5)' }} />Dock zone (one robot)</span>
        <span style={{ marginLeft: 'auto', color: '#8a9099' }}>Click a robot to trace its route</span>
      </div>
    </div>
  );
}
