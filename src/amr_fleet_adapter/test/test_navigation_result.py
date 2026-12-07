"""T16 F2: RobotAPI.navigation_result() on Nav2 outcomes, without ROS running (a stand-in for the node).

    python3 -m pytest src/amr_fleet_adapter/test        (with /opt/ros/jazzy sourced)

T15 F2: Nav2 reported makeup_1 reached while the AMCL pose was 0.62 m from it (goal_tolerance 0.5 m), and the task
waited for good. Now such a goal is re-sent while retries are left, then accepted within accept_tolerance, else failed.
"""
import threading
import types

from amr_fleet_adapter.robot_client_api import RobotAPI

CFG = {'goal_tolerance': 0.5, 'accept_tolerance': 1.0}


class _Log:
    def __init__(self):
        self.lines = []

    def warn(self, msg):
        self.lines.append(msg)


def _api(pose, goal, retries):
    st = types.SimpleNamespace(goal=list(goal), pose=list(pose), nav_done=True, nav_failed=False,
                               retries_left=retries, cmd_id=7)
    log, sent = _Log(), []
    api = types.SimpleNamespace(_lock=threading.Lock(), robots={'r': st}, cfg=CFG, get_logger=lambda: log,
                                _send_goal=lambda name, g, cmd: sent.append((name, g, cmd)))
    return api, st, log, sent


def result(api):
    return RobotAPI.navigation_result(api, 'r')


def test_within_tolerance_is_reached():
    api, st, log, sent = _api((0.3, 0.0, 0.0), (0.0, 0.0, 0.0), 3)
    assert result(api) == 'reached'
    assert not sent


def test_reached_but_off_is_resent_then_accepted():
    api, st, log, sent = _api((0.62, 0.0, 0.0), (0.0, 0.0, 0.0), 3)   # the T15 case
    assert result(api) is None                                          # still running: goal re-sent
    assert len(sent) == 1 and st.retries_left == 2 and not st.nav_done
    for _ in range(2):
        st.nav_done = True
        assert result(api) is None
    st.nav_done = True
    assert result(api) == 'reached'                                     # no retries left, within 1.0 m
    assert len(sent) == 3
    assert any('accepting' in line for line in log.lines)


def test_far_off_without_retries_fails():
    api, st, log, sent = _api((1.4, 0.0, 0.0), (0.0, 0.0, 0.0), 0)
    assert result(api) == 'failed'                                      # so Open-RMF is told
    assert st.nav_failed
    assert result(api) == 'failed'


def test_no_goal_or_pose_is_none():
    api, st, log, sent = _api((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 3)
    st.goal = None
    assert result(api) is None
