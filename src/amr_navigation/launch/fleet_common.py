"""Shared helpers for the amr_navigation launch files: the robot list and per-robot parameter files."""
import os
import tempfile

import yaml


def load_robots(robots_file, selection='all'):
    """Robots from robots.yaml; selection is 'all' or a comma-separated list of names (e.g. 'iw_hub_1,iw_hub_3')."""
    with open(robots_file, 'r', encoding='utf-8') as f:
        robots = yaml.safe_load(f)['robots']
    if selection.strip().lower() in ('', 'all'):
        return robots
    wanted = [s.strip() for s in selection.split(',') if s.strip()]
    known = {r['name']: r for r in robots}
    missing = [w for w in wanted if w not in known]
    if missing:
        raise RuntimeError(f"robots:={selection}: {', '.join(missing)} not in {robots_file} "
                           f"(known: {', '.join(known)})")
    return [known[w] for w in wanted]


COLOURS = ['255; 122; 26', '34; 199; 255', '181; 123; 255', '53; 208; 127', '255; 210; 31',
           '255; 74; 61', '240; 240; 240', '255; 140; 200']


def rviz_config(robots):
    """Generate an RViz config for these robots (map, merged scan, plan, footprint each); return its path."""
    displays = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True, 'Cell Size': 5,
         'Plane Cell Count': 60, 'Color': '160; 160; 164', 'Alpha': 0.3, 'Reference Frame': '<Fixed Frame>'},
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Airport map', 'Enabled': True, 'Alpha': 0.8,
         'Color Scheme': 'map', 'Draw Behind': True,
         'Topic': {'Value': '/map', 'Depth': 1, 'Durability Policy': 'Transient Local',
                   'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable'}},
    ]
    for i, r in enumerate(robots):
        n, colour = r['name'], COLOURS[i % len(COLOURS)]
        displays += [
            {'Class': 'rviz_default_plugins/LaserScan', 'Name': f'{n} scan', 'Enabled': True,
             'Topic': {'Value': f'/{n}/scan_merged_1', 'Depth': 5, 'Durability Policy': 'Volatile',
                       'History Policy': 'Keep Last', 'Reliability Policy': 'Best Effort'},
             'Style': 'Points', 'Size (Pixels)': 3, 'Color Transformer': 'FlatColor', 'Color': colour,
             'Decay Time': 0, 'Alpha': 1},
            {'Class': 'rviz_default_plugins/Path', 'Name': f'{n} plan', 'Enabled': True, 'Color': colour,
             'Line Style': 'Billboards', 'Line Width': 0.06, 'Alpha': 1,
             'Topic': {'Value': f'/{n}/plan', 'Depth': 5, 'Durability Policy': 'Volatile',
                       'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable'}},
            {'Class': 'rviz_default_plugins/Polygon', 'Name': f'{n} footprint', 'Enabled': True, 'Color': colour,
             'Alpha': 1, 'Topic': {'Value': f'/{n}/local_costmap/published_footprint', 'Depth': 5,
                                   'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                                   'Reliability Policy': 'Reliable'}},
        ]
    first = robots[0]['name'] if robots else 'iw_hub_1'
    spawn = robots[0].get('spawn', {}) if robots else {}
    config = {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'},
                   {'Class': 'rviz_common/Tool Properties', 'Name': 'Tool Properties'}],
        'Visualization Manager': {
            'Class': '', 'Displays': displays, 'Enabled': True, 'Name': 'root',
            'Global Options': {'Background Color': '48; 48; 48', 'Fixed Frame': 'map', 'Frame Rate': 30},
            'Tools': [{'Class': 'rviz_default_plugins/Interact'}, {'Class': 'rviz_default_plugins/MoveCamera'},
                      {'Class': 'rviz_default_plugins/Select'}, {'Class': 'rviz_default_plugins/Measure'},
                      {'Class': 'rviz_default_plugins/SetInitialPose',
                       'Topic': {'Value': f'/{first}/initialpose'}},
                      {'Class': 'rviz_default_plugins/SetGoal', 'Topic': {'Value': f'/{first}/goal_pose'}}],
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho', 'Name': 'Current View',
                                  'Target Frame': '<Fixed Frame>', 'Scale': 25,
                                  'X': float(spawn.get('x', 0.0)), 'Y': float(spawn.get('y', 0.0))}},
            'Value': True,
        },
        'Window Geometry': {'Height': 900, 'Width': 1400},
    }
    fd, path = tempfile.mkstemp(prefix='fleet_', suffix='.rviz')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, sort_keys=False)
    return path


def robot_params_file(template_file, robot, kind, extra=None):
    """Write a copy of template_file with <robot>, <id>, <x>, <y>, <yaw> (and any `extra` keys) filled in for this
    robot; return its path."""
    with open(template_file, 'r', encoding='utf-8') as f:
        return robot_params_text(f.read(), robot, kind, extra)


def robot_params_text(text, robot, kind, extra=None):
    """Fill <robot>, <id>, <x>, <y>, <yaw> (and `extra` {placeholder: value}) in text for this robot, write it to a
    temporary file and return its path. An `extra` value of None drops every line holding that placeholder."""
    spawn = robot.get('spawn', {})
    for key, value in (extra or {}).items():
        if value is None:
            text = '\n'.join(line for line in text.splitlines() if key not in line) + '\n'
    extra = {k: v for k, v in (extra or {}).items() if v is not None}
    for key, value in {
        '<robot>': robot['name'],
        '<id>': str(robot['id']),
        '<x>': str(float(spawn.get('x', 0.0))),
        '<y>': str(float(spawn.get('y', 0.0))),
        '<yaw>': str(float(spawn.get('yaw', 0.0))),
        **(extra or {}),
    }.items():
        text = text.replace(key, value)
    fd, path = tempfile.mkstemp(prefix=f"{kind}_{robot['name']}_", suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        f.write(text)
    return path
