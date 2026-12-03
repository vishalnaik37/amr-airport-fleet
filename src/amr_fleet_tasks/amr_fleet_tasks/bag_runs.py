"""Bag-run task requests for Open-RMF, and a small client that sends them.

A departure run takes bags from a make-up dock to an aircraft; an arrival run collects bags at an aircraft and brings
them back to a reclaim dock. Each is an RMF "compose" task of two phases: go_to_place + perform_action "load", then
go_to_place + perform_action "unload". RMF picks the robot (bidding) and books its path; nobody names robots here.
"""
import json
import os
import time
import uuid

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rmf_task_msgs.msg import ApiRequest, ApiResponse

TASK_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _leg(place, action, seconds):
    return {'activity': {'category': 'sequence', 'description': {'activities': [
        {'category': 'go_to_place', 'description': place},
        {'category': 'perform_action', 'description': {
            'category': action, 'description': {}, 'unix_millis_action_duration_estimate': int(seconds * 1000)}},
    ]}}}


def bag_run_request(kind, stand, dock, load_s=20.0, unload_s=20.0, flight='', start_ms=0, fleet='iw_hub_fleet'):
    """RMF dispatch_task_request for one bag run. kind 'departure': dock -> stand; 'arrival': stand -> dock."""
    if kind not in ('departure', 'arrival'):
        raise ValueError(f"kind must be 'departure' or 'arrival', not {kind!r}")
    stand_wp = f'{stand}_load'
    pick, drop = (dock, stand_wp) if kind == 'departure' else (stand_wp, dock)
    label = f'{kind} bags {flight + " " if flight else ""}{pick} -> {drop}'
    request = {
        'category': 'compose',
        'description': {
            'category': f'{kind}_bag_run',
            'detail': label,
            'phases': [_leg(pick, 'load', load_s), _leg(drop, 'unload', unload_s)],
        },
        'requester': 'amr_fleet_tasks',
        'labels': [kind, stand] + ([flight] if flight else []),
        'unix_millis_earliest_start_time': int(start_ms),
    }
    if fleet:
        request['fleet_name'] = fleet
    return {'type': 'dispatch_task_request', 'request': request}, label


def nav_graph_places(nav_graph=None):
    """Named waypoints in the RMF nav graph (to catch typos before RMF rejects a task)."""
    if nav_graph is None:
        from ament_index_python.packages import get_package_share_directory
        nav_graph = os.path.join(get_package_share_directory('amr_rmf_maps'), 'nav_graphs', '0.yaml')
    with open(nav_graph, 'r', encoding='utf-8') as f:
        g = yaml.safe_load(f)
    return {v[2]['name'] for lvl in g['levels'].values() for v in lvl['vertices'] if v[2].get('name')}


class TaskClient(Node):
    """Publishes RMF API requests on /task_api_requests and reports RMF's answers from /task_api_responses."""

    def __init__(self, name='amr_fleet_tasks'):
        super().__init__(name)
        self.pub = self.create_publisher(ApiRequest, 'task_api_requests', TASK_QOS)
        self.responses = {}
        self.create_subscription(ApiResponse, 'task_api_responses', self._on_response, TASK_QOS)

    def _on_response(self, msg):
        self.responses[msg.request_id] = msg.json_msg

    def send(self, payload, prefix='bag_run'):
        request_id = f'{prefix}_{uuid.uuid4().hex[:8]}'
        self.pub.publish(ApiRequest(request_id=request_id, json_msg=json.dumps(payload)))
        return request_id

    def wait_response(self, request_id, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end and request_id not in self.responses:
            rclpy.spin_once(self, timeout_sec=0.1)
        raw = self.responses.get(request_id)
        if raw is None:
            return None
        try:
            return json.loads(raw)
        except ValueError:
            return {'raw': raw}


def describe_response(resp):
    if resp is None:
        return 'no answer from RMF (is the task dispatcher running?)'
    if resp.get('success') is False:
        return f"rejected: {resp.get('errors', resp)}"
    state = resp.get('state', {})
    booking = state.get('booking', {})
    return f"accepted as task {booking.get('id', '?')}" + (f" (assigned to {state['assigned_to'].get('name')})"
                                                           if state.get('assigned_to') else '')
