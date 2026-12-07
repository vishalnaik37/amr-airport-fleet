// Robot state colours follow the project deck's legend (plus waiting and Open-RMF error).
export const COL = {
  dep: '#ee7a14',
  arr: '#8b5cf6',
  empty: '#f4f5f6',
  wait: '#f5d90a',
  error: '#ee4b43',
  chg: '#25b46b',
  hold: '#8a9099',
};

export const STATE_ROWS = [
  ['dep', 'Carrying departure bags'],
  ['arr', 'Carrying arrival bags'],
  ['empty', 'Empty, on the move'],
  ['wait', 'Waiting (traffic, dock zone)'],
  ['error', 'Error in Open-RMF'],
  ['chg', 'Charging in its bay'],
  ['hold', 'In its bay, charged'],
];

export const STATE_TXT = Object.fromEntries(STATE_ROWS);

export const SPEEDS = [1, 3, 10, 30];

export const mmss = (t) => {
  t = Math.max(0, Math.floor(t));
  const h = Math.floor(t / 3600);
  const m = Math.floor((t % 3600) / 60);
  const s = t % 60;
  const p = (n) => (n < 10 ? '0' : '') + n;
  return h ? `${h}:${p(m)}:${p(s)}` : `${p(m)}:${p(s)}`;
};

export const fmt = (n) => Math.round(n).toLocaleString('en-US');
