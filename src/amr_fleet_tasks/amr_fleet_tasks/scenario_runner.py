"""Run the fleet side of a problem scenario (task T14): send its bag runs to Open-RMF and run its belt events.

  ros2 run amr_fleet_tasks scenario_runner blocked_aisle               # a file in share/amr_fleet_tasks/scenarios
  ros2 run amr_fleet_tasks scenario_runner my_case.yaml --log events.jsonl
  ros2 run amr_fleet_tasks scenario_runner --list

The world events of the same file (obstacle, walk, breakdown) are run by Isaac Sim:
tools/isaac_sim_ros2_bridge.py --scenario FILE. tools/run_scenario.sh starts both, the fleet and the recording.

Bag runs are sent `delay` s (sim time) after the runner starts; RMF picks the robots. Belt events publish
/belts/<dock>/running (std_msgs/Bool, latched): the fleet adapter pauses load / unload at a stopped dock. Triggers
use the robots' AMCL poses (/iw_hub_N/amcl_pose). The runner exits when every task is sent and every belt event is
over.
"""
import argparse
import json
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from . import scenarios
from .bag_runs import TaskClient, bag_run_request, describe_response, nav_graph_places

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenario_dir():
    return os.path.join(get_package_share_directory('amr_fleet_tasks'), 'scenarios')


def resolve(name):
    if os.path.isfile(name):
        return name
    path = os.path.join(scenario_dir(), name if name.endswith('.yaml') else f'{name}.yaml')
    if not os.path.isfile(path):
        raise SystemExit(f'no scenario {name!r}: not a file, and not in {scenario_dir()} '
                         f'({", ".join(sorted(f[:-5] for f in os.listdir(scenario_dir())))})')
    return path


class ScenarioRunner(TaskClient):
    def __init__(self, sc, log_path):
        super().__init__('scenario_runner')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.sc = sc
        self.clock = scenarios.EventClock(sc['events'], scenarios.FLEET_EVENTS)
        self.log_file = open(log_path, 'a', encoding='utf-8') if log_path else None
        self.poses = {}
        for n in sc['robots']:
            name = f'iw_hub_{n}'
            self.create_subscription(PoseWithCovarianceStamped, f'/{name}/amcl_pose',
                                     lambda m, r=name: self._on_pose(r, m), LATCHED)
        self.belts = {}
        for ev in self.clock.events:
            dock = ev['dock']
            if dock not in self.belts:
                self.belts[dock] = self.create_publisher(Bool, f'/belts/{dock}/running', LATCHED)
                self.belts[dock].publish(Bool(data=True))
        self.t0 = None
        self.sent = set()

    def _on_pose(self, name, msg):
        self.poses[name] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, action, t=None, **fields):
        rec = {'t': None if t is None else round(t, 2), 'action': action, **fields}
        self.get_logger().info(' '.join(f'{k}={v}' for k, v in rec.items() if v is not None))
        if self.log_file:
            self.log_file.write(json.dumps(rec) + '\n')
            self.log_file.flush()

    def step(self):
        t = self.now()
        if t <= 0.0:                       # no /clock yet
            return
        if self.t0 is None:
            self.t0 = t
            self.log('scenario', t, detail=f"{self.sc['name']}: {len(self.sc['tasks'])} bag runs, "
                     f"{len(self.clock.events)} fleet events")
        for i, task in enumerate(self.sc['tasks']):
            if i in self.sent or t - self.t0 < float(task.get('delay', 0.0)):
                continue
            self.sent.add(i)
            dock = task.get('dock') or ('makeup_1' if task['type'] == 'departure' else 'reclaim_1')
            payload, label = bag_run_request(task['type'], task['stand'], dock, float(task.get('load_time', 20.0)),
                                             float(task.get('unload_time', 20.0)), task.get('flight', ''))
            rid = self.send(payload, prefix=f"{self.sc['name']}_{task['type']}")
            resp = self.wait_response(rid)
            booking = ((resp or {}).get('state') or {}).get('booking') or {}
            self.log('task', t, task=booking.get('id'), detail=f'{label}: {describe_response(resp)}')
        for action, ev, who in self.clock.update(t, self.poses):
            running = action == 'end'
            self.belts[ev['dock']].publish(Bool(data=running))
            self.log(action, t, event=ev['name'], do='belt', robot=who, dock=ev['dock'],
                     at=[round(v, 2) for v in self.poses[who]] if who in self.poses else None,
                     detail=scenarios.describe(ev) if action == 'start' else f"belt at {ev['dock']} running again")

    def done(self):
        return len(self.sent) == len(self.sc['tasks']) and not self.clock.pending()

    def close(self):
        if self.log_file:
            self.log_file.close()
            self.log_file = None


def main(argv=sys.argv):
    rclpy.init(args=argv)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario', nargs='?', help='scenario name (share/amr_fleet_tasks/scenarios) or YAML file')
    ap.add_argument('--log', default=None, help='append events here (JSON lines)')
    ap.add_argument('--list', action='store_true', help='list the installed scenarios and exit')
    ap.add_argument('--nav_graph', default=None)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])

    if a.list or not a.scenario:
        for f in sorted(os.listdir(scenario_dir())):
            if f.endswith('.yaml'):
                sc = scenarios.load(os.path.join(scenario_dir(), f))
                print(f"{sc['name']:22s} {sc['title']}: {', '.join(scenarios.describe(e) for e in sc['events']) or 'no events'}; "
                      f"{len(sc['tasks'])} bag runs")
        return
    sc = scenarios.load(resolve(a.scenario))
    places = nav_graph_places(a.nav_graph)
    for task in sc['tasks']:
        for wp in (f"{task['stand']}_load", task.get('dock')):
            if wp and wp not in places:
                raise SystemExit(f'{a.scenario}: "{wp}" is not a waypoint in the nav graph')
    for ev in sc['events']:
        if ev['do'] == 'belt' and ev['dock'] not in places:
            raise SystemExit(f"{a.scenario}: belt dock {ev['dock']!r} is not a waypoint in the nav graph")

    node = ScenarioRunner(sc, a.log)
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.step()
        node.log('finish', node.now(), detail='all bag runs sent and fleet events over')
        time.sleep(1.0)       # let the last latched belt message go out
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
