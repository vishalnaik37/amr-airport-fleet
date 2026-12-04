"""Send one (or more) bag runs to Open-RMF.

  ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2                  # make-up dock -> B2
  ros2 run amr_fleet_tasks dispatch_bag_run --type arrival --stand C3 --dock reclaim_1    # C3 -> reclaim_1
  ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand A1 --count 3          # three robots' worth
  ros2 run amr_fleet_tasks dispatch_bag_run --type arrival --stand C3 --print              # show the JSON only
"""
import argparse
import json
import sys

import rclpy

from .bag_runs import TaskClient, bag_run_request, describe_response, nav_graph_places


def main(argv=sys.argv):
    rclpy.init(args=argv)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--type', choices=['departure', 'arrival'], required=True)
    ap.add_argument('--stand', required=True, help='stand name in the nav graph, e.g. A1, B2, C3')
    ap.add_argument('--dock', default=None, help='makeup_N for departures, reclaim_N for arrivals '
                                                 '(default: rotate over all of them)')
    ap.add_argument('--count', type=int, default=1, help='number of runs (one robot each)')
    ap.add_argument('--flight', default='', help='flight label shown in RMF, e.g. LH123')
    ap.add_argument('--load_time', type=float, default=20.0, help='s, estimate for loading')
    ap.add_argument('--unload_time', type=float, default=20.0, help='s, estimate for unloading')
    ap.add_argument('--fleet', default='iw_hub_fleet')
    ap.add_argument('--nav_graph', default=None)
    ap.add_argument('--print', action='store_true', help='print the request JSON and exit')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])

    places = nav_graph_places(a.nav_graph)
    prefix = 'makeup_' if a.type == 'departure' else 'reclaim_'
    docks = [a.dock] if a.dock else sorted(p for p in places if p.startswith(prefix))
    for wp in [f'{a.stand}_load'] + docks:
        if wp not in places:
            raise SystemExit(f'"{wp}" is not a waypoint in the nav graph. Stands: '
                             f'{sorted(p[:-5] for p in places if p.endswith("_load"))}, docks: '
                             f'{sorted(p for p in places if p.startswith(("makeup_", "reclaim_")))}')

    requests = [bag_run_request(a.type, a.stand, docks[i % len(docks)], a.load_time, a.unload_time, a.flight,
                                fleet=a.fleet) for i in range(a.count)]
    if a.print:
        for payload, _ in requests:
            print(json.dumps(payload, indent=2))
        return
    client = TaskClient('dispatch_bag_run')
    for payload, label in requests:
        rid = client.send(payload, prefix=a.type)
        print(f'{label}: {describe_response(client.wait_response(rid))}')
    client.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
