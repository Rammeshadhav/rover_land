"""Add a named robot to a Rover world that is already running (started with world.launch.py).

  ros2 launch roverrobotics_gazebo world.launch.py robot:=pro name:=pro1                       # terminal 1
  ros2 launch roverrobotics_gazebo spawn_robot.launch.py robot:=mini name:=mini1 spawn_zone:=ramp_10   # terminal 2
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/mini1/cmd_vel         # drive it

Arguments:
  robot        pro | pro_4wd | pro_2wd | zero | mini | mini_2wd | miti | miti_65 | miti_neo | max | max_4wd |
               max_150 | max_150_neo | max_130 | max_130_neo | max_2wd | mega
  name         required, unique per robot (lower case, e.g. mini1): topics /<name>/cmd_vel,
               /<name>/odometry/wheels, /<name>/joint_states, /<name>/scan, /<name>/imu/data; frames <name>/odom,
               <name>/base_link, ...; gz model <name>
  spawn_zone   a zone of the running world (worlds/zones.yaml), or custom with x, y, z, yaw
  camera       true: forward camera on /<name>/front_camera/image
  rviz         true: RViz with the fixed frame <name>/odom

The world is found in this GZ_PARTITION (the one world.launch.py started); give each robot its own spawn zone.
Stopping this launch (Ctrl+C) stops the robot's ROS nodes; the robot model stays in the world until the world stops.
"""

import os
import sys

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True   # no __pycache__ in share/
import rr_gz_common  # noqa: E402
import rr_robots  # noqa: E402
sys.dont_write_bytecode = _dwb

# gz world name -> key in zones.yaml
ZONE_KEYS = {'rover_proving_ground': 'proving_ground', 'rover_sidewalk': 'sidewalk'}
XYZ_DEFAULTS = {'x': '0.0', 'y': '0.0', 'z': '0.05', 'yaw': '0.0'}


def _truthy(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch(context):
    cfg = context.launch_configurations
    robot, name = cfg['robot'], cfg['name'].strip()
    if not name:
        raise RuntimeError('name:=... is required (for example name:=%s1): every robot added to a world needs '
                           'its own name so that the robots do not share /cmd_vel' % robot.split('_')[0])
    rr_robots.check_robot(robot)
    rr_robots.check_name(name)

    world = rr_gz_common.other_sim_running()
    if not world:
        raise RuntimeError('No Gazebo world is running in GZ_PARTITION=%r. Start one first, for example:\n'
                           '    ros2 launch roverrobotics_gazebo world.launch.py robot:=pro name:=pro1\n'
                           'and run this launch in the same kind of terminal (same ROS_DOMAIN_ID and GZ_PARTITION).'
                           % os.environ.get('GZ_PARTITION', ''))

    share = get_package_share_directory('roverrobotics_gazebo')
    with open(os.path.join(share, 'worlds', 'zones.yaml')) as fh:
        zones = dict(yaml.safe_load(fh).get(ZONE_KEYS.get(world, ''), {}) or {})
    zones['custom'] = {k: float(cfg[k]) for k in ('x', 'y', 'z', 'yaw')}
    zone = cfg['spawn_zone'].strip()
    given_xyz = [k for k in ('x', 'y', 'z', 'yaw') if cfg[k] != XYZ_DEFAULTS[k]]
    if not zone:
        if not given_xyz:
            raise RuntimeError('spawn_zone:=... is required so the robot does not land on another one; zones of '
                               'world %r: %s (or spawn_zone:=custom x:= y:= yaw:=)' % (world, ', '.join(zones)))
        zone = 'custom'
    if zone not in zones:
        raise RuntimeError('spawn_zone %r is not a zone of world %r; choose from: %s'
                           % (zone, world, ', '.join(zones)))
    zp = zones[zone]
    x, y, z, yaw = (float(zp['x']), float(zp['y']), float(zp['z']), float(zp['yaw']))

    return [LogInfo(msg='adding %s named %s to world %s at %s (%.2f, %.2f, %.2f, yaw %.2f)'
                    % (robot, name, world, zone, x, y, z, yaw))] + rr_robots.robot_actions(
        robot, name, x, y, z, yaw, camera=_truthy(cfg['camera']), rviz=_truthy(cfg['rviz']), bridge_clock=False)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='mini', description=' | '.join(rr_robots.ROBOTS)),
        DeclareLaunchArgument('name', default_value='', description='Robot name (required), e.g. mini1'),
        DeclareLaunchArgument('spawn_zone', default_value='', description='Zone of the running world, or custom'),
        DeclareLaunchArgument('camera', default_value='false', description='Forward camera on the robot'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz for this robot'),
        DeclareLaunchArgument('x', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('y', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('z', default_value='0.05', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn_zone:=custom only'),
        OpaqueFunction(function=_launch),
    ])
