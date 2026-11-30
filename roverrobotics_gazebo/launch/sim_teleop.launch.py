"""Drive a simulated Rover with a PS5 or PS4 controller (USB or Bluetooth).

  ros2 launch roverrobotics_gazebo sim_teleop.launch.py                          # PS5, drives /cmd_vel
  ros2 launch roverrobotics_gazebo sim_teleop.launch.py controller:=ps4
  ros2 launch roverrobotics_gazebo sim_teleop.launch.py name:=mini1             # drives /mini1/cmd_vel

Left stick: forward/back. Right stick left/right: turn. Right stick up/down: Rover Pro flippers (angular.y).
D-pad up/down and left/right: raise or lower the speed limits.

Runs joy_linux (reads the pad) and roverrobotics_input_manager's joys_manager (pad -> Twist), the same nodes the
real robots use, with the mapping in config/sim_topics.yaml. Needs: sudo apt install ros-jazzy-joy-linux, and
roverrobotics_input_manager in the workspace (it comes with roverrobotics_ros2, see the README).
"""

import os
import tempfile

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _launch(context):
    cfg = context.launch_configurations
    share = get_package_share_directory('roverrobotics_gazebo')
    controller = cfg['controller'].strip().lower()
    if controller not in ('ps5', 'ps4'):
        raise RuntimeError('controller %r: use ps5 or ps4' % controller)
    for pkg, how in (('roverrobotics_input_manager', 'it comes with roverrobotics_ros2: run `vcs import < '
                      'rover_land/rover.repos` in src, then `colcon build --packages-up-to roverrobotics_gazebo '
                      'roverrobotics_input_manager`'),
                     ('joy_linux', 'sudo apt install ros-jazzy-joy-linux')):
        try:
            get_package_share_directory(pkg)
        except PackageNotFoundError:
            raise RuntimeError('package %r not found: %s' % (pkg, how)) from None

    topics_file = os.path.join(share, 'config', 'sim_topics.yaml')
    name = cfg['name'].strip()
    if name:
        with open(topics_file) as fh:
            topics = yaml.safe_load(fh)
        topics['joy_manager']['topic'] = '/%s/cmd_vel' % name
        fd, topics_file = tempfile.mkstemp(prefix='rover_sim_topics_%s_' % name, suffix='.yaml')
        with os.fdopen(fd, 'w') as fh:
            yaml.safe_dump(topics, fh)

    params = {'controller': os.path.join(share, 'config', '%s_controller_config.yaml' % controller),
              'topics': topics_file}
    for key in ('max_lin_speed', 'max_ang_speed'):
        params[key] = float(cfg[key])
    return [
        Node(package='roverrobotics_input_manager', executable='joys_manager.py', name='joys_manager',
             output='screen', parameters=[params], respawn=True, respawn_delay=1.0),
        Node(package='joy_linux', executable='joy_linux_node', name='joy_linux', output='screen',
             respawn=True, respawn_delay=1.0),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='ps5', description='ps5 | ps4'),
        DeclareLaunchArgument('name', default_value='',
                              description='Robot name (multi-robot worlds): drive /<name>/cmd_vel'),
        DeclareLaunchArgument('max_lin_speed', default_value='-1.0',
                              description='Speed limit in m/s (-1: the mapping default, 2.5)'),
        DeclareLaunchArgument('max_ang_speed', default_value='-1.0',
                              description='Turn rate limit in rad/s (-1: the mapping default, 5.0)'),
        OpaqueFunction(function=_launch),
    ])
