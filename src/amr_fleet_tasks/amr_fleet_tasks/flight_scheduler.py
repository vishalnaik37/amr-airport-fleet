"""Send bag runs to Open-RMF following a flight plan (config/flights.yaml), like a small baggage WMS.

  ros2 run amr_fleet_tasks flight_scheduler
  ros2 run amr_fleet_tasks flight_scheduler --flights /path/to/flights.yaml --time_scale 10
  ros2 run amr_fleet_tasks flight_scheduler --dry_run          # print the timetable, send nothing
"""
import argparse
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

from .bag_runs import TaskClient, bag_run_request, describe_response, nav_graph_places


def timetable(flights, places):
    """[(t, flight, kind, stand, dock)] sorted by time; docks rotate over makeup_* / reclaim_*."""
    docks = {'departure': sorted(p for p in places if p.startswith('makeup_')),
             'arrival': sorted(p for p in places if p.startswith('reclaim_'))}
    turn = {'departure': 0, 'arrival': 0}
    runs = []
    for f in flights:
        kind, stand = f['type'], str(f['stand'])
        if kind not in docks:
            raise SystemExit(f"flight {f.get('flight')}: type must be departure or arrival")
        if f'{stand}_load' not in places:
            raise SystemExit(f"flight {f.get('flight')}: stand {stand} is not in the nav graph")
        if not docks[kind]:
            raise SystemExit(f'the nav graph has no {"makeup" if kind == "departure" else "reclaim"} docks')
        for i in range(int(f.get('runs', 1))):
            dock = docks[kind][turn[kind] % len(docks[kind])]
            turn[kind] += 1
            runs.append((float(f.get('at', 0)) + i * float(f.get('every', 0)), f.get('flight', ''), kind, stand, dock))
    return sorted(runs, key=lambda r: r[0])


def main(argv=sys.argv):
    rclpy.init(args=argv)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--flights', default=os.path.join(get_package_share_directory('amr_fleet_tasks'),
                                                      'config', 'flights.yaml'))
    ap.add_argument('--time_scale', type=float, default=1.0, help='run the plan this many times faster')
    ap.add_argument('--load_time', type=float, default=20.0)
    ap.add_argument('--unload_time', type=float, default=20.0)
    ap.add_argument('--nav_graph', default=None)
    ap.add_argument('--dry_run', action='store_true')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])

    with open(a.flights, 'r', encoding='utf-8') as f:
        plan = timetable(yaml.safe_load(f)['flights'], nav_graph_places(a.nav_graph))
    print(f'{len(plan)} bag runs from {a.flights}:')
    for t, flight, kind, stand, dock in plan:
        print(f'  t+{t:6.0f} s  {flight:8s} {kind:9s} stand {stand}  dock {dock}')
    if a.dry_run:
        return

    client = TaskClient('flight_scheduler')
    t0 = time.time()
    try:
        for t, flight, kind, stand, dock in plan:
            while time.time() - t0 < t / a.time_scale:
                rclpy.spin_once(client, timeout_sec=0.2)
            payload, label = bag_run_request(kind, stand, dock, a.load_time, a.unload_time, flight)
            rid = client.send(payload, prefix=f'{flight or kind}')
            print(f'[t+{time.time() - t0:5.0f} s] {label}: {describe_response(client.wait_response(rid))}')
    except KeyboardInterrupt:
        pass
    client.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
