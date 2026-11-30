"""Rover test worlds (Gazebo Harmonic): Rover Land proving ground and sidewalk, any Rover robot, optional drone.

  ros2 launch roverrobotics_gazebo world.launch.py world:=proving_ground robot:=pro spawn_zone:=ramp_15
  ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk robot:=max_4wd spawn_zone:=footpath_north
  ros2 launch roverrobotics_gazebo world.launch.py robot:=none drone:=true headless:=true
  ros2 launch roverrobotics_gazebo world.launch.py robot:=pro name:=pro1      # then add robots with
  ros2 launch roverrobotics_gazebo spawn_robot.launch.py robot:=mini name:=mini1 spawn_zone:=ramp_10

Arguments:
  world        proving_ground (Rover Land; alias rover_land) | sidewalk | path to an .sdf (then give x/y/z/yaw via spawn_zone:=custom)
  robot        pro (tracked, flippers) | pro_4wd | pro_2wd | zero | mini | mini_2wd | miti | miti_65 |
               miti_neo | max (= max_4wd = max_150) | max_4wd | max_150 | max_150_neo | max_130 |
               max_130_neo | max_2wd | mega | none
  spawn_zone   a zone name from worlds/zones.yaml (default: first zone of the world); list_zones:=true prints them;
               custom (or x/y/z/yaw given without spawn_zone): spawn at x, y, z, yaw
  drone        true: spawn the quadcopter at drone_zone (default drone_pad, or next to the robot)
  name         robot name (lower case, e.g. pro1): topics /<name>/cmd_vel ..., frames <name>/odom ...;
               needed when more robots join with spawn_robot.launch.py. Empty: plain /cmd_vel ...
  camera       true: mount a forward RGB camera on the robot (/front_camera/image)
  headless     true: server only, no Gazebo GUI
  rviz         true: start RViz
  traffic      sidewalk world only (default true): run scripts/city_traffic.py (crossing signals on
               /city/crossing_<a|b>/state, scripted vehicles); false leaves the signals and vehicles still
"""

import math
import os
import sys

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True   # no __pycache__ in share/
import rr_gz_common  # noqa: E402
import rr_robots  # noqa: E402
sys.dont_write_bytecode = _dwb

PKG = 'roverrobotics_gazebo'
XYZ_DEFAULTS = {'x': '0.0', 'y': '0.0', 'z': '0.05', 'yaw': '0.0'}
WORLDS = {'proving_ground': 'rover_proving_ground.sdf', 'sidewalk': 'rover_sidewalk.sdf'}
WORLD_ALIASES = {'rover_land': 'proving_ground'}   # the proving ground is branded "Rover Land"


def _truthy(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch(context):
    share = get_package_share_directory(PKG)
    world_arg = context.launch_configurations['world']
    world_arg = WORLD_ALIASES.get(world_arg, world_arg)
    robot = context.launch_configurations['robot']
    zone_name = context.launch_configurations['spawn_zone']
    drone = _truthy(context.launch_configurations['drone'])
    camera = _truthy(context.launch_configurations['camera'])
    headless = context.launch_configurations['headless']
    rviz = context.launch_configurations['rviz']
    name = context.launch_configurations['name'].strip()

    with open(os.path.join(share, 'worlds', 'zones.yaml')) as fh:
        all_zones = yaml.safe_load(fh)
    if world_arg in WORLDS:
        world_path = os.path.join(share, 'worlds', WORLDS[world_arg])
        zones = all_zones.get(world_arg, {})
    else:
        world_path = world_arg if os.path.isabs(world_arg) else os.path.join(share, 'worlds', world_arg)
        zones = {}
    zones = dict(zones)
    zones['custom'] = {k: float(context.launch_configurations[k]) for k in ('x', 'y', 'z', 'yaw')}

    if _truthy(context.launch_configurations['list_zones']):
        lines = ['%-22s x %7.2f  y %7.2f  z %5.2f  yaw %6.2f  %s' % (n, z['x'], z['y'], z['z'], z['yaw'],
                                                                     z.get('description', ''))
                 for n, z in zones.items()]
        return [LogInfo(msg='Zones for %s:\n' % world_arg + '\n'.join(lines)), Shutdown()]

    given_xyz = [k for k in ('x', 'y', 'z', 'yaw') if context.launch_configurations[k] != XYZ_DEFAULTS[k]]
    notes = []
    if not zone_name:
        if given_xyz:
            zone_name = 'custom'
            notes.append('%s given without spawn_zone: using spawn_zone:=custom' % '/'.join(given_xyz))
        else:
            zone_name = next(iter(zones)) if len(zones) > 1 else 'custom'
    elif given_xyz and zone_name != 'custom':
        notes.append('WARNING: %s ignored, spawn_zone:=%s sets the pose (use spawn_zone:=custom)'
                     % ('/'.join(given_xyz), zone_name))
    if zone_name not in zones:
        raise RuntimeError('spawn_zone %r not in zones.yaml for %r; choose from: %s'
                           % (zone_name, world_arg, ', '.join(zones)))
    zp = zones[zone_name]
    x, y, z, yaw = (float(zp['x']), float(zp['y']), float(zp['z']), float(zp['yaw']))

    if robot != 'none':
        rr_robots.check_robot(robot)
        rr_robots.check_name(name)
        rr_robots.description_share()     # fail early, with install instructions, if the models are missing
    elif name:
        notes.append('WARNING: name:=%s ignored with robot:=none' % name)
    if camera and robot == 'none':
        notes.append('WARNING: camera:=true ignored with robot:=none (the camera mounts on a robot)')
    rr_gz_common.refuse_if_running()

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        LogInfo(msg='world %s, robot %s%s at %s (%.2f, %.2f, %.2f, yaw %.2f)%s'
                % (os.path.basename(world_path), robot, (' named %s' % name) if name else '', zone_name, x, y, z, yaw,
                   ', drone' if drone else '')),
    ] + [LogInfo(msg=n) for n in notes]
    actions.append(rr_gz_common.gz_server(world_path, _truthy(headless)))
    clock_bridged = False
    if robot != 'none':
        actions += rr_robots.robot_actions(robot, name, x, y, z, yaw, camera=camera, rviz=_truthy(rviz),
                                           bridge_clock=True)
        clock_bridged = True
    elif _truthy(rviz):
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            parameters=[{'use_sim_time': True}]))

    if drone:
        dz = context.launch_configurations['drone_zone']
        if dz in zones:
            d = zones[dz]
            dx, dy, dzz, dyaw = float(d['x']), float(d['y']), float(d['z']), float(d['yaw'])
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy, dzz, dyaw = x - 1.5 * s, y + 1.5 * c, z, yaw
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'drone.launch.py')),
            launch_arguments={'x': str(dx), 'y': str(dy), 'z': str(dzz), 'yaw': str(dyaw),
                              'bridge_clock': 'false' if clock_bridged else 'true'}.items()))
        clock_bridged = True

    # always for robots without one (so any camera added later, e.g. from the gz GUI, renders);
    # robot:=none only when a camera or the drone is requested
    # the gz Sensors + IMU systems, once for the whole world (robots are spawned without them, see rr_robots)
    actions.append(rr_robots.sensors_helper())

    # signals + scripted traffic of the sidewalk (city) world, only for that world
    if os.path.basename(world_path) == WORLDS['sidewalk'] and _truthy(context.launch_configurations['traffic']):
        cfg = os.path.join(os.path.dirname(world_path), 'city_traffic.yaml')
        if not os.path.exists(cfg):
            cfg = os.path.join(share, 'worlds', 'city_traffic.yaml')
        actions.append(Node(package=PKG, executable='city_traffic.py', name='city_traffic', output='screen',
                            arguments=[cfg], respawn=True, respawn_delay=2.0))

    if not clock_bridged:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
                            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='proving_ground',
                              description='proving_ground (alias rover_land) | sidewalk | path to an .sdf'),
        DeclareLaunchArgument('robot', default_value='pro',
                              description=' | '.join(rr_robots.ROBOTS) + ' | none'),
        DeclareLaunchArgument('name', default_value='',
                              description='Robot name for several robots in one world: topics under /<name>/, '
                                          'frames <name>/...; add more robots with spawn_robot.launch.py'),
        DeclareLaunchArgument('spawn_zone', default_value='',
                              description='Zone name from worlds/zones.yaml (empty: first zone)'),
        DeclareLaunchArgument('list_zones', default_value='false', description='Print the zones and exit'),
        DeclareLaunchArgument('drone', default_value='false', description='Spawn the quadcopter'),
        DeclareLaunchArgument('drone_zone', default_value='drone_pad',
                              description='Zone for the drone (falls back to 1.5 m left of the robot)'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Mount a forward camera on the robot (/front_camera/image)'),
        DeclareLaunchArgument('headless', default_value='false', description='Server only, no GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument('traffic', default_value='true',
                              description='Sidewalk world: run the crossing signals and scripted traffic'),
        DeclareLaunchArgument('x', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('y', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('z', default_value='0.05', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn_zone:=custom only'),
        OpaqueFunction(function=_launch),
    ])
