# AMR Fleet Dashboard (task T19)

React + Vite dashboard for the iw_hub baggage fleet in the Isaac Sim airport. It draws the real airport (the
Open-RMF nav graph over the SLAM map) and shows either source:

- **Planned fleet (simulation):** the fleet of 10 robots (iw_hub_1–10, decided 7 Dec), from their own bays (each with
  a charger: north lot 6, west lot 4), on the nav graph's lanes. The east depot's 30 bays are drawn but not used
  (`FLEET_SIZE` in `src/sim/airport.js`).
  It uses Nav2's speeds, the fleet adapter's load times and battery model, and the project's fleet rules. Bag
  runs come at the rate set on the slider.
- **Recorded runs (replay):** every Open-RMF run under `docs/results` (T13 to T16): robot tracks (Isaac Sim
  ground truth where logged), Open-RMF statuses and issues, bag-run phases and the scenario's events, with a
  timeline.

- **Live (T19):** the fleet that is running now, from fleet_monitor's live port (`ws://localhost:7879`). It
  shows Open-RMF's poses, statuses and issues, and the bag runs. tools/run_scenario.sh starts the monitor with it.

The **Fleet view** shows a top-down map with four views (whole airport, dock and depot, stands, reclaim), headline
numbers, the state of every robot, stands and docks, a log, and two charts. Controls: play / pause, 1× / 3× / 10× /
30×, reset or restart, and the demand slider (simulation) or the timeline (replay).

Two more screens (T20):

- **Performance:** every recorded run, checked by scenario_check against the T03 targets and T12 rules. It has the
  checks failed by the T16 before/after pairs (9 → 3), bag runs done, run time against Open-RMF's plan and the
  closest approach (Isaac Sim ground truth, with the 1.5 m limit). It also shows the pass / fail of each check per
  run, and every run with a link to its replay.
- **Speed test:** the planned 10-robot fleet asked for 4 to 36 bag runs an hour (1–4 h each, after a 30 min
  warm-up), run in a web worker. It shows what the fleet delivers (about 20 an hour at most; above about 16 an hour
  runs wait for a free robot), run time, waiting, robots too close, the longest hold on a lane, and the dispatcher's
  decision time against the T03 target of 10 ms (under 1 ms; the dashboard's planning model, as Open-RMF does not
  log its planning time). It also shows how fast Isaac
  Sim ran in each recorded run (0.14–0.36× real time).

```bash
npm install
npm run dev        # http://localhost:5173 (exports the data first: npm run data)
npm run build      # static files in dist/ (exports the data first)
npm run test:sim   # headless 2-hour runs of the planned fleet: throughput, robots too close, stalls
```

Links:
- `?run=<id>` opens a recorded run (ids in `public/runs/index.json`, e.g. `t16_tuning__belt_stopped_queue`), and
  `&t=<s>` opens it at that sim time.
- `?live=1` opens the live view; `?live=ws://host:port` uses another monitor.
- `?view=east|stands|south` picks the map view.
- `?screen=performance|speed` opens a screen; `&autorun=1` starts the speed test.

## Data

`scripts/export_data.py` (Python 3, PyYAML, Pillow) writes the generated files under `public/`, which are not in
git:

| File | From |
|---|---|
| `data/airport.json` | `amr_rmf_maps/nav_graphs/0.yaml` (vertices, lanes, speed limits, mutex groups), `airside_layout.yaml` (stands, lanes), `amr_fleet_adapter/config/fleet_config.yaml` (limits, vicinity, action durations, battery model), `amr_navigation/config/nav2_template.yaml` (Nav2 speed and turn rate) |
| `data/map.png` | `amr_navigation/maps/airport_v5` (SLAM map: walls and obstacles) |
| `runs/index.json`, `runs/<id>.json` | each `docs/results/**/results.json` with bag runs (fleet_monitor), plus `sim_events.jsonl` (Isaac Sim ground-truth tracks) and each run's checks from the scenario_check reports (T15, T16) |
| `runs/criteria.json` | the checks and their limits (scenario_check) |

Run it again (`npm run data`) after the nav graph changes or new runs are recorded.

## Layout

```
scripts/export_data.py     nav graph, SLAM map and recorded runs -> public/
scripts/headless.mjs       planned-fleet runs without a browser
src/
  sim/airport.js           the airport graph: lanes, mutex groups, stands, docks, bays, fastest routes; map views
  sim/engine.js            planned-fleet simulation (plain JS, no React, no DOM)
  sim/replay.js            replay of one recorded run, same shape as the simulation
  sim/live.js              live view: fleet_monitor's snapshots, same shape again
  sim/speedtest.worker.js  the speed test (web worker)
  hooks/useSimulation.js   loads the data, owns the current source, the clock, play/pause/speed/demand/seek
  components/
    MapCanvas.jsx          canvas host: sizing, map views, per-frame draw loop, click to select
    mapDraw.js             all canvas drawing (terminal, aircraft, SLAM map, lanes, dock zones, bays, robots)
    ControlBar.jsx         source picker, play/pause, speeds, reset, demand slider or timeline, clock
    KpiStrip.jsx           the five headline numbers the source gives
    SidePanels.jsx         robot states, stands and docks, robot grid + inspector
    LineChart.jsx          charts with hover (and a limit line)
    EventLog.jsx           dispatcher log / run log
    Performance.jsx        performance screen (T20)
    SpeedTest.jsx          speed-test screen (T20)
    Charts.jsx             SVG bar and line charts for the two screens (legend, values, hover, limit lines)
  constants.js             state colours (from the deck legend) and formatters
  styles.css               theme tokens (light and dark) and layout
```

The source is stepped at a fixed 0.1 s inside one `requestAnimationFrame` loop in `useSimulation`. The map reads
it every frame; the panels get a plain-data snapshot four times a second.

## Planned-fleet simulation: rules and assumptions

| What | Value | From |
|---|---|---|
| Robots, bays | 10 (iw_hub_1–10), each in its own bay with a charger: north lot 6, west lot 4. The east depot's 30 bays are in the graph but not used | nav graph, `FLEET_SIZE` |
| Lanes | one-way Lane 1 (west) and Lane 2 (east), stand lanes, loops; two-way dock spurs, lot aisles, spines | nav graph |
| Docks | makeup_1 at the hatch (departure bags), reclaim_1 at the hall's SE corner (arrival bags) | nav graph |
| Speed | 0.6 m/s, 0.3 m/s on the stand lanes; 0.75 m/s² | Nav2, nav graph speed limits, fleet_config |
| Turns | on the spot at 0.6 rad/s where a lane turns by more than 20° | Nav2 rotate_to_heading |
| Load / unload | 20 s each | fleet_config action_durations |
| Battery | 0.15 % per metre, 0.002 %/s idle, charging at 0.2 %/s in the bay; a robot takes a run only if it keeps 20 % | fleet adapter battery_sim, recharge_threshold |
| Dispatch | an open run goes to the free robot that reaches its pickup soonest; after a run it goes back to its bay | Open-RMF bidding, finishing_request: park |
| Dock zones | one robot at a time in dock_hatch (the loading lane, the dock and the Lane 1 junction at x 63.5) and dock_south_corner; the next waits at the vertex before | nav graph mutex groups (T16) |
| Traffic | one robot per vertex; a two-way stretch is entered only when it is clear end to end; never stop on a junction (box rule); 3.2 m behind the robot ahead; first come, first served | stand-in for Open-RMF's traffic schedule and negotiation |
| Robots too close | centres under 1.5 m, not counting robots in their bays | Open-RMF vicinity, T15 criteria |
| Bags | 6 bags a run, **assumed** (not in the project data yet): bags/hr = bag runs/hr × 6 | – |
| Demand | random bag runs at the slider's rate, 60 % departures (makeup_1 to A1 or B2), 40 % arrivals (C3 to reclaim_1) | flights.yaml stands |

A lone departure from makeup_1 to C3 takes 381 s here; the recorded T16 baseline took 389 s (`npm run test:sim`
prints both). The simulation is for planning, not a copy of Open-RMF: Open-RMF plans with the traffic schedule
and negotiates conflicts, which is replaced here by the reservation rules above. What it shows is real all the
same: with one hatch dock and its zone across Lane 1, westbound traffic past x 63.5 queues while the dock is busy
(T15 F6). With 10 robots the fleet delivers about 20 bag runs an hour at most; above about 16 an hour, runs wait for a free robot. The closest the simulated
robots come is 1.50 m: a robot waiting in a depot bay to set off while another turns on the aisle in front of
it. The depot aisles are 1.5 m from the bays (`aisle_offset` in airside_layout.yaml), exactly Open-RMF's
vicinity, so that clearance comes from the layout itself.

## Replay

Positions come from Isaac Sim ground truth where the run logged it (`track` lines in `sim_events.jsonl`, T15 on),
else from the poses the fleet adapter sent to Open-RMF. States come from Open-RMF statuses (error = red, with the
issue), the bag runs' phases (carrying bags after the load) and the track (stopped for over 3 s = waiting). The
battery is the adapter's battery model applied to the track. The headline numbers are the run's own: bag runs
done, run time against Open-RMF's estimate, the closest the robots came (centres), robots in error and distance.
