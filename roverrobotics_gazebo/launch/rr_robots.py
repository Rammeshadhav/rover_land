"""Robot spawning shared by world.launch.py and spawn_robot.launch.py (not a launch file itself).

robot_actions() returns the launch actions for one robot: robot_state_publisher, the gz spawn, the ROS <-> gz
bridge, the Pro's /cmd_vel node, and optionally a forward camera and RViz.

Named robots (name:=pro1) can share one world: every gz topic in the robot description is moved under
/<name>/ and every frame the simulator stamps gets the <name>/ prefix, robot_state_publisher runs in the <name>
namespace with frame_prefix <name>/, and the gz model is called <name>. The robot then uses /<name>/cmd_vel,
/<name>/odometry/wheels, /<name>/joint_states, /<name>/scan, /<name>/imu/data and the frames <name>/odom ->
<name>/base_link -> ... on the shared /tf. Without a name a robot keeps the plain topics and frames.

The URDFs in roverrobotics_description are not changed: the renaming is done on the expanded description.
"""

import math
import os
import re

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

SPAWN_NODE = 'spawn_rover'    # ros_gz_sim create node that spawns a robot; its camera mast waits for it

# robot key -> (URDF in roverrobotics_description/urdf, camera mount x, z above base_link)
WHEELED = {
    'pro_4wd': ('rover_4wd.urdf', 0.25, 0.26),
    'pro_2wd': ('rover_2wd.urdf', 0.25, 0.26),
    'zero': ('rover_2wd.urdf', 0.25, 0.26),        # no Zero URDF exists; the 2WD + castor base stands in
    'mini': ('mini.urdf', 0.25, 0.27),
    'mini_2wd': ('mini_2wd.urdf', 0.25, 0.27),
    'miti': ('miti.urdf', 0.25, 0.33),
    'miti_65': ('miti_65.urdf', 0.25, 0.29),
    'miti_neo': ('miti_neo.urdf', 0.25, 0.34),
    'max': ('max_150.urdf', 0.30, 0.39),           # Max 4WD, 15 in wheels (same as max_4wd)
    'max_4wd': ('max_150.urdf', 0.30, 0.39),
    'max_150': ('max_150.urdf', 0.30, 0.39),       # same as max / max_4wd
    'max_150_neo': ('max_150_neo.urdf', 0.30, 0.40),
    'max_130': ('max_130.urdf', 0.30, 0.37),
    'max_130_neo': ('max_130_neo.urdf', 0.30, 0.38),
    'max_2wd': ('rover_2wd.urdf', 0.25, 0.26),     # no Max 2WD URDF exists; the 2WD + castor base stands in
    'mega': ('mega.urdf', 0.55, 0.62),            # front of the payload deck, above the chassis lip
}
ROBOTS = ['pro'] + list(WHEELED)
PRO_CAMERA = (0.25, 0.22)
# The gz Sensors and IMU systems must be loaded once per world. The Rover URDFs load them from their lidar and
# IMU accessories, so a second robot would load them again: the second Sensors system builds a second render
# scene and crashes the server ("Visual ... already exists", segfault in SceneManager::CreateLight). Robots are
# therefore spawned without them, and world.launch.py loads both once with this static helper model, which also
# lets cameras render for robots without a lidar (mini_2wd, max_130_neo, max_150_neo) and for the drone.
SENSORS_HELPER_SDF = ('<?xml version="1.0"?><sdf version="1.9"><model name="rr_sensors_system"><static>true</static>'
                      '<pose>0 0 -5 0 0 0</pose><link name="l"/>'
                      '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
                      '<render_engine>ogre2</render_engine></plugin>'
                      '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>'
                      '</model></sdf>')
_SYSTEM_FILE = r'filename="(?:lib)?(?:gz-sim|ignition-gazebo)-(?:sensors|imu)-system(?:\.so)?"'
WORLD_SYSTEMS_RE = re.compile(
    r'<plugin\b[^>]*' + _SYSTEM_FILE + r'[^>]*/>'                    # <plugin ... />
    r'|<plugin\b[^>]*' + _SYSTEM_FILE + r'[^>]*(?<!/)>.*?</plugin>',   # <plugin ...> ... </plugin>
    re.S)

NAME_RE = re.compile(r'^[a-z][a-z0-9_]{0,30}$')
RESERVED_NAMES = {'rover', 'rover_pro', 'quad', 'front_camera_mast', 'rr_sensors_system', 'tf', 'clock'}

INSTALL_HINT = (
    "The Rover robot models come from the package 'roverrobotics_description' in the roverrobotics_ros2 "
    "repository, which is not in this workspace. From your workspace's src folder run:\n"
    "    vcs import < rover_land/rover.repos\n"
    "then, from the workspace folder:\n"
    "    rosdep install --from-paths src --ignore-src -y\n"
    "    colcon build --symlink-install --packages-up-to roverrobotics_gazebo\n"
    "and open a new terminal (or source install/setup.bash). See the README, section 2.3.")


def description_share():
    """roverrobotics_description's share directory, or a RuntimeError that says how to get it."""
    try:
        return get_package_share_directory('roverrobotics_description')
    except PackageNotFoundError:
        raise RuntimeError("package 'roverrobotics_description' not found.\n" + INSTALL_HINT) from None


def check_name(name):
    if name and (not NAME_RE.match(name) or name in RESERVED_NAMES):
        raise RuntimeError('name %r: use lower-case letters, digits and _ (start with a letter, at most 31 '
                           'characters), and not one of %s' % (name, ', '.join(sorted(RESERVED_NAMES))))


def check_robot(robot):
    if robot not in ROBOTS:
        raise RuntimeError('robot %r unknown; choose one of %s' % (robot, ', '.join(ROBOTS)))


def namespace_description(xml, name):
    """Move every gz topic of a robot description under /<name>/ and prefix the frames gz stamps with <name>/."""
    def topic(m):
        return '<%s>/%s/%s</%s>' % (m.group(1), name, m.group(2).strip().lstrip('/'), m.group(1))

    def frame(m):
        return '<%s>%s/%s</%s>' % (m.group(1), name, m.group(2).strip(), m.group(1))

    xml = re.sub(r'<(topic|odom_topic|tf_topic|debug_topic)>([^<]+)</\1>', topic, xml)
    return re.sub(r'<(frame_id|child_frame_id|gz_frame_id)>([^<]+)</\1>', frame, xml)


def strip_world_systems(xml):
    """Remove the gz Sensors and IMU system plugins (loaded once per world by the helper model instead)."""
    return WORLD_SYSTEMS_RE.sub('', xml)


def _description(desc_share, robot):
    import xacro
    if robot == 'pro':
        doc = xacro.process_file(os.path.join(desc_share, 'urdf', 'flipper.urdf'),
                                 mappings={'sensors': 'true', 'sim_wheels': 'true'})
    else:
        doc = xacro.process_file(os.path.join(desc_share, 'urdf', WHEELED[robot][0]))
    return strip_world_systems(doc.toxml())


def _camera_mast_sdf(model, robot_model, ns):
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><model name="{model}">
  <link name="camera_link">
    <gravity>false</gravity>
    <inertial><mass>0.05</mass><inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia></inertial>
    <visual name="body"><geometry><box><size>0.03 0.09 0.03</size></box></geometry>
      <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
    <sensor name="front_camera" type="camera">
      <always_on>1</always_on><update_rate>15</update_rate>
      <topic>{ns}/front_camera/image</topic>
      <camera><horizontal_fov>1.2</horizontal_fov><image><width>1280</width><height>720</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>60</far></clip></camera>
    </sensor>
  </link>
  <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
    <parent_link>camera_link</parent_link>
    <child_model>{robot_model}</child_model>
    <child_link>base_link</child_link>
    <detach_topic>/{model}/detach</detach_topic>
  </plugin>
</model></sdf>'''


def _is_spawn_of(namespace):
    def match(action):
        try:
            # node_name is e.g. '<node_namespace_unspecified>/spawn_rover' or '/pro1/spawn_rover'
            parts = str(getattr(action, 'node_name', '')).split('/')
            return parts[-1] == SPAWN_NODE and (not namespace or namespace in parts[:-1])
        except RuntimeError:     # a Node whose name is not expanded yet
            return False
    return match


def robot_actions(robot, name, x, y, z, yaw, camera=False, rviz=False, bridge_clock=True):
    """Launch actions for one robot. robot: a key of ROBOTS; name: '' (plain topics) or a robot name."""
    check_robot(robot)
    check_name(name)
    desc_share = description_share()
    xml = _description(desc_share, robot)
    ns = '/' + name if name else ''
    prefix = name + '/' if name else ''
    if name:
        xml = namespace_description(xml, name)
        model = name
    else:
        model = 'rover_pro' if robot == 'pro' else 'rover'

    bridges = [ns + '/odometry/wheels@nav_msgs/msg/Odometry[gz.msgs.Odometry',
               ns + '/tf_gazebo@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
               ns + '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
               ns + '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
               ns + '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU']
    if bridge_clock:
        bridges.insert(0, '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
    if robot == 'pro':
        bridges += [ns + '/rover_pro/tracks/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    ns + '/rover_pro/flipper/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double']
        cam_x, cam_z = PRO_CAMERA
    else:
        bridges.append(ns + '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist')
        cam_x, cam_z = WHEELED[robot][1:]

    namespace = name or None
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
             parameters=[{'use_sim_time': True, 'robot_description': xml, 'frame_prefix': prefix}],
             output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen', name=SPAWN_NODE, namespace=namespace,
             arguments=['-string', xml, '-name', model, '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='rover_gz_bridge', namespace=namespace,
             output='screen', parameters=[{'use_sim_time': True}], arguments=bridges,
             remappings=[(ns + '/tf_gazebo', '/tf')]),
    ]
    if robot == 'pro':
        # /cmd_vel -> track Twist + flipper joint speed, as the Pro driver reads it (topics are relative,
        # so the namespace applies)
        actions.append(Node(package='roverrobotics_gazebo', executable='pro_sim_cmd_vel.py', namespace=namespace,
                            parameters=[{'use_sim_time': True}], output='screen'))
    if rviz:
        args = ['-d', os.path.join(desc_share, 'rviz', 'urdf.rviz')]
        if name:
            args += ['-f', prefix + 'odom']
        actions.append(Node(package='rviz2', executable='rviz2', output='screen', namespace=namespace,
                            arguments=args, parameters=[{'use_sim_time': True}]))
    if camera:
        mast_model = prefix.replace('/', '_') + 'front_camera_mast'
        c, s = math.cos(yaw), math.sin(yaw)
        mast = Node(package='ros_gz_sim', executable='create', output='screen',
                    arguments=['-string', _camera_mast_sdf(mast_model, model, ns), '-name', mast_model,
                               '-x', str(x + c * cam_x), '-y', str(y + s * cam_x), '-z', str(z + cam_z),
                               '-Y', str(yaw)])
        # spawn the mast once the robot exists: after its `create` node has exited (the robot is in the
        # world then), not on a wall-clock timer that a slow first start can outrun
        actions += [
            RegisterEventHandler(OnProcessExit(
                target_action=_is_spawn_of(name),
                on_exit=[TimerAction(period=1.0, actions=[mast])])),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='front_camera_bridge',
                 namespace=namespace, output='screen', parameters=[{'use_sim_time': True}],
                 arguments=[ns + '/front_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                            ns + '/front_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),
            Node(package='tf2_ros', executable='static_transform_publisher', name='front_camera_tf',
                 namespace=namespace,
                 arguments=['--x', str(cam_x), '--z', str(cam_z), '--frame-id', prefix + 'base_link',
                            '--child-frame-id', prefix + 'front_camera_link'],
                 parameters=[{'use_sim_time': True}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='front_camera_optical_tf',
                 namespace=namespace,
                 # child = the frame_id gz stamps on the images (optical convention, z forward)
                 arguments=['--roll', str(-math.pi / 2), '--yaw', str(-math.pi / 2), '--frame-id',
                            prefix + 'front_camera_link', '--child-frame-id',
                            mast_model + '/camera_link/front_camera'],
                 parameters=[{'use_sim_time': True}]),
        ]
    return actions


def sensors_helper():
    """Static model that loads the gz Sensors and IMU systems; world.launch.py spawns it once per world."""
    return Node(package='ros_gz_sim', executable='create', output='screen',
                arguments=['-string', SENSORS_HELPER_SDF, '-name', 'rr_sensors_system'])
