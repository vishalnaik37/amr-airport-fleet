"""Problem scenarios (task T14): what goes wrong, where and when, read from one YAML file per scenario.

Plain Python (only PyYAML), so both sides can use it:
  * tools/isaac_sim_ros2_bridge.py --scenario FILE  runs the events that change the simulated world
    (obstacle, walk, breakdown), checking triggers against the robots' poses in the stage;
  * scenario_runner (ROS 2)  sends the scenario's bag runs to Open-RMF and runs the fleet-side events (belt),
    checking triggers against the robots' AMCL poses.

File format (see src/amr_fleet_tasks/scenarios/*.yaml):

  name: blocked_aisle                 # file stem, used for output folders
  title: Blocked aisle
  description: ...
  robots: [1, 2]                      # iw_hub_N simulated (Isaac Sim --robots and fleet_bringup robots:=)
  avatars: []                         # /World/Avatars/<name> kept in the scene (the rest are left out)
  record_robot: 0                     # robot the chase camera follows; 0 = the robot at work (RMF picks it)
  record_view: [ex, ey, ez, tx, ty, tz]  # fixed second camera (eye, target; world m); default: above the robot
  tasks:                              # bag runs sent to Open-RMF (RMF picks the robots)
    - {type: departure, stand: C3, dock: makeup_1, flight: DEP301, delay: 0}   # delay: sim s after the first
  events:
    - name: container_on_lane_1
      when: {near: [58.0, 50.0], within: 2.5, robot: any}  # first robot inside the circle (or robot: iw_hub_2)
      # or when: {at: 120}                                # sim s after the scenario started
      # or when: {after: other_event}                     # when another event of the same side fired
      delay: 0                        # s after the trigger before it happens
      do: obstacle                    # obstacle | walk | breakdown | belt
      ...                             # parameters of the event kind, below
      duration: 180                   # s until it is undone (obstacle removed, robot repaired, belt restarted);
                                      # leave out to keep it for the rest of the run

  obstacle   at: [x, y], size: [length x, width y, height] m, yaw: deg, label: text
  walk       prim: /World/Avatars/<name>, path: [[x, y], [x, y, wait_s], ...], speed: m/s
             (walks from where the avatar stands through the points, waiting wait_s at a point; stays at the end)
  breakdown  robot: trigger (the robot that fired the trigger, default) or iw_hub_N; the drive stops dead
  belt       dock: makeup_1 | reclaim_1; the dock's belt stops (load / unload there waits until it restarts)
"""
import math

import yaml

SIM_EVENTS = ('obstacle', 'walk', 'breakdown')     # run by the Isaac Sim bridge
FLEET_EVENTS = ('belt',)                           # run by scenario_runner
KINDS = SIM_EVENTS + FLEET_EVENTS


class ScenarioError(ValueError):
    pass


def load(path):
    """Read and check a scenario file; returns a dict with defaults filled in."""
    with open(path, 'r', encoding='utf-8') as f:
        sc = yaml.safe_load(f) or {}
    sc.setdefault('name', str(path).rsplit('/', 1)[-1].rsplit('.', 1)[0])
    sc.setdefault('title', sc['name'])
    sc.setdefault('description', '')
    sc['robots'] = [int(r) for r in sc.get('robots', [1])]
    sc['avatars'] = list(sc.get('avatars') or [])
    sc.setdefault('record_robot', sc['robots'][0])
    sc['tasks'] = list(sc.get('tasks') or [])
    sc['events'] = list(sc.get('events') or [])
    names = set()
    for i, ev in enumerate(sc['events']):
        ev.setdefault('name', f"event_{i + 1}")
        if ev['name'] in names:
            raise ScenarioError(f"{path}: two events are called {ev['name']!r}")
        names.add(ev['name'])
        if ev.get('do') not in KINDS:
            raise ScenarioError(f"{path}: event {ev['name']!r}: do must be one of {KINDS}, not {ev.get('do')!r}")
        when = ev.get('when') or {}
        if not any(k in when for k in ('near', 'at', 'after')):
            raise ScenarioError(f"{path}: event {ev['name']!r}: when needs near/within, at or after")
        if 'after' in when and when['after'] not in [e.get('name') for e in sc['events']]:
            raise ScenarioError(f"{path}: event {ev['name']!r}: after {when['after']!r} is not an event")
        need = {'obstacle': ('at', 'size'), 'walk': ('prim', 'path'), 'belt': ('dock',)}.get(ev['do'], ())
        for key in need:
            if key not in ev:
                raise ScenarioError(f"{path}: event {ev['name']!r} ({ev['do']}) needs {key}")
    for t in sc['tasks']:
        if t.get('type') not in ('departure', 'arrival') or 'stand' not in t:
            raise ScenarioError(f"{path}: task {t}: needs type departure|arrival and stand")
    return sc


class EventClock:
    """Decides when events fire and when they end, for the events one side runs.

    update(t, poses) with the sim time [s] and {robot name: (x, y)} returns a list of (action, event, robot):
    action 'start' (do it now; robot = the robot that fired a near trigger, else None) or 'end' (undo it).
    """

    def __init__(self, events, kinds):
        self.events = [e for e in events if e['do'] in kinds]
        self.t0 = None
        self.triggered = {}      # name -> (t when the trigger fired, robot)
        self.started = {}        # name -> t started
        self.ended = set()

    def pending(self):
        """Events that have not finished yet (an event without duration finishes when it starts)."""
        return [e['name'] for e in self.events
                if e['name'] not in self.ended and not (e['name'] in self.started and e.get('duration') is None)]

    def update(self, t, poses):
        if self.t0 is None:
            self.t0 = t
        out = []
        for ev in self.events:
            name, when = ev['name'], ev.get('when') or {}
            if name not in self.triggered:
                who = self._fired(when, t, poses)
                if who is not False:
                    self.triggered[name] = (t, who)
            if name in self.triggered and name not in self.started:
                t_trig, who = self.triggered[name]
                if t - t_trig >= float(ev.get('delay', 0.0)):
                    self.started[name] = t
                    out.append(('start', ev, who))
            if name in self.started and name not in self.ended and ev.get('duration') is not None:
                if t - self.started[name] >= float(ev['duration']):
                    self.ended.add(name)
                    out.append(('end', ev, self.triggered[name][1]))
        return out

    def _fired(self, when, t, poses):
        """False, or the robot that fired the trigger (None for time triggers)."""
        if 'at' in when:
            return None if t - self.t0 >= float(when['at']) else False
        if 'after' in when:
            return self.triggered[when['after']][1] if when['after'] in self.started else False
        x, y = (float(v) for v in when['near'])
        r = float(when.get('within', 2.0))
        robot = when.get('robot', 'any')
        for name, (px, py) in sorted(poses.items()):
            if robot not in ('any', name):
                continue
            if math.hypot(px - x, py - y) <= r:
                return name
        return False


def describe(ev):
    """One line about an event, for logs and reports."""
    d = ev['do']
    if d == 'obstacle':
        what = f"{ev.get('label', 'obstacle')} {ev['size'][0]:g} x {ev['size'][1]:g} m at ({ev['at'][0]:g}, {ev['at'][1]:g})"
    elif d == 'walk':
        what = f"{ev['prim'].rsplit('/', 1)[-1]} walks to ({ev['path'][-1][0]:g}, {ev['path'][-1][1]:g})"
    elif d == 'breakdown':
        what = f"{ev.get('robot', 'trigger')} breaks down"
    else:
        what = f"belt at {ev['dock']} stops"
    return what + (f" for {float(ev['duration']):g} s" if ev.get('duration') is not None else '')
