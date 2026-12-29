# Ocean + WAM-V with an arm on the deck + ros2_control, in one command.
#
#   ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py               # RB10-1300E + RH-P12-RN + D456 (default arm)
#   ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py arm:=ur5      # UR5 + RH-P12-RN + D435i
#   ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py arm:=ur5 xacro_args:="kinematics_params:=/path/to/calib.yaml"
#   ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone:=spry_plus   # drone (default of the arm: rb10 -> spry_plus_aruco,
#                                                                         # ur5 -> iris)
#
# Steps:
#   1. xacro -> one URDF file (used for both Gazebo spawn and robot_state_publisher)
#   2. ocean_sim2sim_gazebo/empty_ocean.launch.py: world + spawn the boat at the origin + VRX bridges
#   3. robot_state_publisher (gz_ros2_control reads robot_description from it)
#   4. controller spawner: joint_state_broadcaster, arm_state_broadcaster, arm_controller, gripper_controller
#   5. ocean_sim2sim_interface: Isaac Sim / real-robot topics (/joint_command, /gripper/*, /protective_stop).
#   6. ros_gz_bridge for the arm sensors (wrist camera -> /cam/wrist/color/*).
#   7. scene_node (drone to grasp, /sim/drone_kill, /sim/reset) + its Gazebo bridges (also /sim/robot_contacts for the
#      protective stop). drone_mode:=none = no drone (boat motion recordings, ocean_sim2sim_recording).
#   drone_motion:=follow (PX4): the drone follows the boat by the deck AprilTag with its own camera (ocean_sim2sim_follow
#   tag_follow_node, docs/tag_follow.md); drone_camera:=true without follow = the camera + the node watching the tag only.
#   ground_truth:=true adds the boat ground truth (GroundTruthPublisher on wamv/base_link, every physics step) on
#   /sim/boat_ground_truth (nav_msgs/Odometry), docs/recording.md, and the same for the drone body on
#   /sim/drone_ground_truth (the plugin added to a temporary copy of the drone model).
#   arm_command:=stream: /joint_command applied on arrival, interpolated over 1/120 s (RL policy node, docs/rl_policy.md).
#      It exits on an invalid command -> the whole launch shuts down (no silent fallback).

import os
import re
import shlex
import subprocess
import sys
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.event_handlers import OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Arm presets (arm:=..., default rb10): description package + its files, and the interface config. ur5 = the defaults
# of wamv_with_arm.urdf.xacro (no xacro args). Another arm: a description package like these + an interface config.
ARMS = {
    'ur5': {'pkg': 'ur5_rh_p12_description', 'xacro': None, 'interface': 'ur5_rh_p12_interface.yaml', 'drone': 'iris'},
    'rb10': {'pkg': 'rb10_1300e_rh_p12_description', 'interface': 'rb10_1300e_rh_p12_interface.yaml',
             'drone': 'spry_plus_aruco',
             'xacro': {'arm_xacro': 'urdf/rb10_1300e_rh_p12_d456.urdf.xacro', 'arm_root_link': 'link0',
                       'arm_ros2_control_xacro': 'urdf/rb10_1300e_rh_p12.ros2_control.xacro',
                       'arm_controllers_yaml': 'config/ros2_controllers.yaml',
                       'arm_gazebo_xacro': 'urdf/rb10_1300e_rh_p12.gazebo.xacro'}},
}


# Drone presets (drone:=..., default of the arm preset): model folder in ocean_sim2sim_gazebo/models (same links, plugins
# and topics for all) and its flight file (mass properties + thrust model + PX4 airframe values, read by the PX4 bridge).
# iris = Isaac Sim v1 Iris 0.75x; spry_plus / spry_plus_aruco = SwellPro SPRY+ (+ ArUco sticker under the body), copied
# from drone_grasp_rl by ocean_sim2sim_gazebo/scripts/import_isaac_drones.py (docs/spry_plus.md).
# grasp_offset: the drone point the scene's drone positions refer to, in the drone body frame [m] (docs/drone_positions.md).
# SPRY+ = drone_grasp_rl v2 SPRY_GRASP_OFFSET: under the middle of the straight waist section (x -20..12 mm, z -10..9 mm)
# by the RH-P12-RN pad height above the TCP at the grip (7.8 mm), so the TCP target puts the pads on the waist middle.
# Iris: the body origin (v1 places the drone origin).
DRONES = {
    'iris': {'model': 'iris_075', 'flight': 'meshes/collision_isaac/isaac_flight.yaml', 'grasp_offset': [0.0, 0.0, 0.0]},
    'spry_plus': {'model': 'spry_plus', 'flight': 'flight.yaml', 'grasp_offset': [-0.004, 0.0, -0.0083]},
    'spry_plus_aruco': {'model': 'spry_plus_aruco', 'flight': 'flight.yaml', 'grasp_offset': [-0.004, 0.0, -0.0083]},
}


def drone_preset(name):
    """(model.sdf path, flight file path, total mass [kg]) of a drone preset."""
    if name not in DRONES:
        raise RuntimeError(f"drone must be one of {sorted(DRONES)}: {name}")
    d = os.path.join(get_package_share_directory('ocean_sim2sim_gazebo'), 'models', DRONES[name]['model'])
    flight = os.path.join(d, DRONES[name]['flight'])
    with open(flight, encoding='utf-8') as f:
        mass = float(yaml.safe_load(f)['mass'])
    return os.path.join(d, 'model.sdf'), flight, mass


def arm_preset(name):
    """(xacro args, interface config, bridge config) of an arm preset."""
    if name not in ARMS:
        raise RuntimeError(f"arm must be one of {sorted(ARMS)}: {name}")
    a = ARMS[name]
    share = get_package_share_directory(a['pkg'])
    xargs = [f"{k}:={v if k == 'arm_root_link' else os.path.join(share, v)}" for k, v in (a['xacro'] or {}).items()]
    iface = os.path.join(get_package_share_directory('ocean_sim2sim_interface'), 'config', a['interface'])
    return xargs, iface, os.path.join(share, 'config', 'gz_bridge.yaml')


def launch(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg('drone_motion') not in ('static', 'hover', 'rc', 'follow'):
        raise RuntimeError(f"drone_motion must be static, hover, rc or follow: {arg('drone_motion')}")
    if arg('drone_motion') == 'rc' and arg('drone_mode') != 'px4':
        raise RuntimeError('drone_motion:=rc needs drone_mode:=px4 (the transmitter flies the PX4 drone)')
    if arg('drone_motion') == 'follow' and arg('drone_mode') != 'px4':
        raise RuntimeError('drone_motion:=follow needs drone_mode:=px4 (the follow node sends PX4 setpoints)')
    if arg('follow_mode') not in ('hold', 'sweep_y', 'sweep_x', 'sweep'):
        raise RuntimeError(f"follow_mode must be hold, sweep_y (old name sweep) or sweep_x: {arg('follow_mode')}")
    cam = arg('drone_camera').lower()
    if cam not in ('', 'true', 'false'):
        raise RuntimeError(f"drone_camera must be true, false or empty (= on with drone_motion follow): {arg('drone_camera')}")
    follow = arg('drone_motion') == 'follow'
    cam = follow if cam == '' else cam == 'true'
    if follow and not cam:
        raise RuntimeError('drone_motion:=follow needs the drone camera (drone_camera:=false given)')
    if cam and arg('drone_mode') != 'px4':
        raise RuntimeError('drone_camera:=true needs drone_mode:=px4 (the tag node uses the PX4 pose estimate)')
    if arg('drone_mode') not in ('px4', 'fixed', 'none'):
        raise RuntimeError(f"drone_mode must be px4, fixed or none: {arg('drone_mode')}")
    ground_truth = arg('ground_truth').lower()
    if ground_truth not in ('true', 'false'):
        raise RuntimeError(f"ground_truth must be true or false: {arg('ground_truth')}")
    ground_truth = ground_truth == 'true'
    arm_command = arg('arm_command').lower()
    if arm_command not in ('loop', 'stream'):
        raise RuntimeError(f"arm_command must be loop or stream: {arg('arm_command')}")

    # operator views (Side / Top cameras + GUI panels, not recorded; Isaac Sim --aux-views: on with the GUI by default)
    headless = arg('headless').lower() in ('true', '1', 'yes')
    aux = arg('aux_views').lower()
    if aux not in ('', 'true', 'false'):
        raise RuntimeError(f"aux_views must be true, false or empty (= on with the GUI): {arg('aux_views')}")
    aux = (not headless) if aux == '' else aux == 'true'
    if aux and headless:
        raise RuntimeError('aux_views:=true needs the GUI (headless:=False)')
    # wrist views: GUI panels Wrist camera + Policy view (rl_policy_node /rl/wrist_view, bridged below)
    wrist = arg('wrist_views').lower()
    if wrist not in ('', 'true', 'false'):
        raise RuntimeError(f"wrist_views must be true, false or empty (= on with the GUI): {arg('wrist_views')}")
    wrist = (not headless) if wrist == '' else wrist == 'true'
    if wrist and headless:
        raise RuntimeError('wrist_views:=true needs the GUI (headless:=False)')

    # student camera: 128 x 96 RGB-D on the wrist for the image student (ocean_sim2sim_rl, docs/rl_policy.md)
    student_cam = arg('student_camera').lower()
    if student_cam not in ('true', 'false'):
        raise RuntimeError(f"student_camera must be true or false: {arg('student_camera')}")
    student_cam = student_cam == 'true'
    if student_cam and arg('arm') != 'rb10':
        raise RuntimeError('student_camera:=true: only the rb10 arm (D456 wrist camera) has the student camera')

    # arm preset; interface_config / bridge_config / xacro_args given on the command line win
    arm_xargs, iface_default, bridge_default = arm_preset(arg('arm'))
    interface_config = arg('interface_config') or iface_default
    bridge_config = arg('bridge_config') or bridge_default
    drone_name = arg('drone') or ARMS[arg('arm')]['drone']
    drone_model, drone_flight, drone_mass = drone_preset(drone_name)
    # drone positions (docs/drone_positions.md): given on the command line win over the interface config
    scene_pos = {'drone_grasp_offset': [float(v) for v in DRONES[drone_name].get('grasp_offset', [0.0, 0.0, 0.0])]}
    if arg('drone_groups'):
        scene_pos['drone_groups'] = [g.strip() for g in arg('drone_groups').split(',') if g.strip()]
    if arg('drone_point'):
        scene_pos['drone_point'] = arg('drone_point')
    if arg('drone_yaw'):
        try:
            yaw = [float(v) for v in arg('drone_yaw').split(',')]
        except ValueError:
            yaw = []
        if len(yaw) not in (1, 2) or (len(yaw) == 2 and yaw[0] > yaw[1]):
            raise RuntimeError(f"drone_yaw must be a value or low,high [deg]: {arg('drone_yaw')}")
        scene_pos['drone_yaw_deg'] = yaw

    # 1. one URDF for everything
    xacro_cmd = (['xacro', arg('xacro_file')] + arm_xargs + shlex.split(arg('xacro_args'))
                 + (['aux_views:=true', f"aux_views_rate:={arg('aux_views_rate')}"] if aux else [])
                 + ([f'ground_truth_topic:={GROUND_TRUTH_GZ}'] if ground_truth else [])
                 + (['student_camera:=true', f"student_camera_rate:={arg('student_camera_rate')}"] if student_cam
                    else []))
    urdf = subprocess.run(xacro_cmd, check=True, capture_output=True, text=True).stdout
    fd, urdf_path = tempfile.mkstemp(prefix='ocean_sim2sim_', suffix='.urdf')
    with os.fdopen(fd, 'w') as f:
        f.write(urdf)

    # 2. world + boat
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ocean_sim2sim_gazebo'), 'launch', 'empty_ocean.launch.py')),
        launch_arguments={
            'world': arg('world'),
            'urdf': urdf_path,
            'headless': arg('headless'),
            'paused': arg('paused'),
            'wave_gain': arg('wave_gain'),
            'wave_period': arg('wave_period'),
            'wave_direction': arg('wave_direction'),
            'wind_speed': arg('wind_speed'),
            'wind_direction': arg('wind_direction'),
            'wind_gust': arg('wind_gust'),
            'aux_views': str(aux),
            'wrist_views': str(wrist),
            'student_view': str(wrist and student_cam),
        }.items())

    # 3. robot description
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        remappings=[('joint_states', '/joint_state_broadcaster/joint_states')])

    # 4. controllers (spawner waits for the controller manager inside Gazebo)
    #    Own spawner (scripts/spawn_controllers.py): the stock spawner waited 60 s when the first list_controllers
    #    answer was lost (about 12 % of start-ups); a shorter stock timeout re-sent load_controller -> "already loaded"
    spawner = Node(
        package='ocean_sim2sim_bringup',
        executable='spawn_controllers.py',
        output='screen',
        arguments=['joint_state_broadcaster', 'arm_state_broadcaster', 'arm_controller', 'gripper_controller',
                   '--wait', '120', '--list-timeout', '3', '--change-timeout', '60'])

    # 5. Isaac Sim / real-robot topics
    interface = Node(
        package='ocean_sim2sim_interface',
        executable='interface_node',
        output='screen',
        # arm_command stream: /joint_command applied on arrival, interpolated over one 120 Hz period (a 120 Hz joint
        # target stream, the RL policy node ocean_sim2sim_rl); loop = Isaac Sim app loop (30 Hz, interface config)
        parameters=[interface_config] + ([{'commands_on_loop': False, 'arm.command_interp_time': STREAM_INTERP}]
                                         if arm_command == 'stream' else []))
    stop_on_interface_exit = RegisterEventHandler(OnProcessExit(
        target_action=interface,
        on_exit=[EmitEvent(event=Shutdown(reason='ocean_sim2sim_interface exited'))]))

    # drone model additions in a temporary file (the scene spawns it; the copied model files stay unchanged):
    # the camera for the tag follow, the ground truth publisher (ground_truth:=true)
    drone_sdf_path = None       # temporary file to remove at the end
    drone_sdf = drone_model     # what the scene spawns
    if cam or (ground_truth and arg('drone_mode') != 'none'):
        with open(drone_model, encoding='utf-8') as f:
            sdf = f.read()
        if cam:
            # imported here: ocean_sim2sim_follow is only needed with the drone camera (and it depends on
            # ocean_sim2sim_recording, which depends on this package: not a declared dependency, no cycle)
            from ocean_sim2sim_follow import camera as follow_camera
            follow_config = arg('follow_config') or os.path.join(
                get_package_share_directory('ocean_sim2sim_follow'), 'config', 'tag_follow.yaml')
            fcfg = follow_camera.load_config(follow_config)
            sdf = follow_camera.add_to_model(sdf, fcfg['camera'])
        if ground_truth:
            sdf = add_ground_truth(sdf, DRONE_GROUND_TRUTH_GZ)
        fd, drone_sdf_path = tempfile.mkstemp(prefix='ocean_sim2sim_drone_', suffix='.sdf')
        with os.fdopen(fd, 'w') as f:
            f.write(sdf)
        drone_sdf = drone_sdf_path

    # remove the temporary URDF (and drone model) when the launch ends (Ctrl+C or Gazebo closed)
    def remove_urdf(_context):
        for path in (urdf_path, drone_sdf_path):
            if path and os.path.exists(path):
                os.remove(path)
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_urdf)]))

    # 6. arm sensors (cameras) Gazebo -> ROS
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='arm_sensor_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}])

    # 7. episode scene: drone + /sim/drone_kill, /sim/reset
    world = os.path.basename(os.path.splitext(arg('world'))[0])
    imu_gz = f'/world/{world}/model/wamv/link/wamv/imu_wamv_link/sensor/imu_wamv_sensor/imu'
    scene_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='scene_bridge',
        output='screen',
        arguments=[f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                   f'/world/{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
                   '/model/wamv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                   '/drone/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                   '/drone/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                   '/drone/state@std_msgs/msg/String[gz.msgs.StringMsg',
                   # evaluation only (grasp judge), not policy inputs
                   '/drone/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                   '/drone/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
                   # per robot link contact forces (ContactMonitor plugin, JSON) -> protective stop of the interface
                   '/sim/robot_contacts@std_msgs/msg/String[gz.msgs.StringMsg',
                   # boat IMU (stock VRX WAM-V IMU: pose, 100 Hz, noise) -> /base/imu (Isaac Sim moving-base topic)
                   f'{imu_gz}@sensor_msgs/msg/Imu[gz.msgs.IMU']
                  + ([f'{GROUND_TRUTH_GZ}@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                      f'{DRONE_GROUND_TRUTH_GZ}@nav_msgs/msg/Odometry[gz.msgs.Odometry'] if ground_truth else [])
                  # policy view of rl_policy_node (ROS -> Gazebo GUI panel)
                  + (['/rl/wrist_view@sensor_msgs/msg/Image]gz.msgs.Image'] if wrist else [])
                  + (['/rl/student_view@sensor_msgs/msg/Image]gz.msgs.Image'] if wrist and student_cam else []),
        remappings=[('/model/wamv/odometry', '/sim/boat_odometry'), (imu_gz, '/base/imu')],
        parameters=[{'use_sim_time': True}])
    scene = Node(
        package='ocean_sim2sim_interface',
        executable='scene_node',
        output='screen',
        parameters=[interface_config, {'world': world, 'drone_mode': arg('drone_mode'),
                                              'drone_motion': arg('drone_motion'), 'hover_preset': arg('hover_preset'),
                                              'follow_mode': arg('follow_mode'), 'tag_observe': cam and not follow,
                                              'drone_sdf': drone_sdf, **scene_pos,
                                              # PX4 air start: release the anchor when the rotor thrust holds the weight
                                              'px4_release_thrust': drone_mass * 9.81}])
    nodes = [cleanup, sim, rsp, spawner, interface, stop_on_interface_exit, sensor_bridge, scene_bridge, scene]
    if student_cam:
        nodes.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='student_camera_bridge',
            output='screen',
            arguments=[f'/cam/wrist/student/{t}@sensor_msgs/msg/{m}[gz.msgs.{g}' for t, m, g in
                       (('image', 'Image', 'Image'), ('depth_image', 'Image', 'Image'),
                        ('camera_info', 'CameraInfo', 'CameraInfo'))],
            parameters=[{'use_sim_time': True}]))
    if arg('drone_mode') == 'px4':
        drone_wind = arg('drone_wind').lower()
        if drone_wind not in ('true', 'false'):
            raise RuntimeError(f"drone_wind must be true or false: {arg('drone_wind')}")
        drone_wind = drone_wind == 'true'
        # PX4 MPC_THR_HOVER: the airframe value with wind on the drone, the PX4 default (= Isaac Sim) without
        # (docs/drone_px4.md 9)
        hover_thrust = 'model' if drone_wind and _windy(arg('world'), arg('wind_speed'), arg('wind_gust')) else 'px4'
        # PX4 SITL bridge (ocean_sim2sim_drone, docs/drone_px4.md). Needs the Python venv with pymavlink: launch from a
        # terminal where ~/vrx_ws/.venv is activated (README). It starts PX4 itself (px4_dir).
        nodes.append(Node(
            package='ocean_sim2sim_drone',
            executable='px4_bridge_node.py',
            output='screen',
            parameters=[{'px4_dir': arg('px4_dir'), 'prop_spin': arg('prop_spin').lower() in ('true', '1', 'yes'),
                         'flight_config': drone_flight,
                         # drone_motion rc: the real transmitter flies the drone after the air start (docs/teleop.md)
                         'rc': arg('drone_motion') == 'rc', 'rc_port': arg('rc_port'),
                         'hover_thrust': hover_thrust, 'wind': drone_wind}]))
    if cam:
        # drone camera Gazebo -> ROS, tag detection + boat filter + follow setpoints (venv: pupil-apriltags, README)
        c = fcfg['camera']
        nodes.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='drone_camera_bridge',
            output='screen',
            arguments=[f"{c['image_topic']}@sensor_msgs/msg/Image[gz.msgs.Image",
                       f"{c['info_topic']}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
            parameters=[{'use_sim_time': True}]))
        nodes.append(Node(
            package='ocean_sim2sim_follow',
            executable='tag_follow_node.py',
            output='screen',
            parameters=[{'config': follow_config}]))
    # operator keys in this terminal (r reset, k drone motors off, i state; ocean_sim2sim_interface.scene_keys). The
    # launch children get no keyboard, so the launch process reads them and uses its own ROS node for the services.
    keys = arg('keys').lower()
    if keys not in ('true', 'false'):
        raise RuntimeError(f"keys must be true or false: {arg('keys')}")
    if keys == 'true' and sys.stdin.isatty():
        from launch_ros.ros_adapters import get_ros_node
        from ocean_sim2sim_interface.scene_keys import SceneKeys
        SceneKeys(get_ros_node(context)).start()
    return nodes


GROUND_TRUTH_GZ = '/sim/boat_ground_truth'     # gz topic = ROS topic (GroundTruthPublisher, ground_truth:=true)
DRONE_GROUND_TRUTH_GZ = '/sim/drone_ground_truth'   # the same for the drone body (ground_truth:=true)
STREAM_INTERP = 1.0 / 120.0    # [s] arm_command stream: interpolation of each /joint_command (one 120 Hz period)


def add_ground_truth(model_sdf, topic, link='body'):
    """Drone model SDF text with the GroundTruthPublisher (ocean_sim2sim_gz_plugins) on ``link``: pose and body-frame
    velocity every physics step on ``topic``."""
    if f'<link name="{link}">' not in model_sdf:
        raise RuntimeError(f'drone model has no <link name="{link}"> for the ground truth')
    end = model_sdf.rfind('</model>')
    if end < 0:
        raise RuntimeError('drone model: no </model>')
    plugin = (f'    <plugin filename="OceanSim2simGroundTruthPublisher" name="ocean_sim2sim::GroundTruthPublisher">\n'
              f'      <link_name>{link}</link_name>\n      <topic>{topic}</topic>\n    </plugin>\n  ')
    return model_sdf[:end] + plugin + model_sdf[end:]


def _windy(world, speed, gust):
    """True if the run has wind: the wind_speed / wind_gust launch args, else the world file USVWind values."""
    src = os.path.splitext(world)[0] + '.sdf'
    if not os.path.isabs(src):
        src = os.path.join(get_package_share_directory('ocean_sim2sim_gazebo'), 'worlds', src)
    with open(src, encoding='utf-8') as f:
        sdf = f.read()
    vals = []
    for given, tag in ((speed, 'wind_mean_velocity'), (gust, 'var_wind_gain_constants')):
        if given:
            vals.append(float(given))
        else:
            m = re.search(rf'<{tag}>\s*([^<]+?)\s*</{tag}>', sdf)
            vals.append(float(m.group(1)) if m else 0.0)
    return any(v > 0 for v in vals)


def generate_launch_description():
    default_xacro = os.path.join(
        get_package_share_directory('ocean_sim2sim_description'), 'urdf', 'wamv_with_arm.urdf.xacro')
    args = [
        ('world', 'empty_ocean', 'Gazebo world name'),
        ('arm', 'rb10', 'arm on the deck: rb10 (RB10-1300E + wrist mount v2 + RH-P12-RN + D456, '
                        'rb10_1300e_rh_p12_description) or ur5 (UR5 + RH-P12-RN + D435i). Sets the arm xacro '
                        'args, interface_config and bridge_config (each can still be given)'),
        ('drone', '', 'drone to grasp: iris (Isaac Sim v1 Iris 0.75x), spry_plus (SwellPro SPRY+) or spry_plus_aruco '
                      '(SPRY+ with an ArUco sticker under the body); empty = of the arm (rb10: spry_plus_aruco, ur5: iris). '
                      'docs/spry_plus.md'),
        ('drone_groups', '', 'drone position groups the resets take turns over, comma separated (e.g. A,B,C,D); empty = '
                             'of the interface config (rb10: A = the drone_grasp_rl v2 training box). docs/drone_positions.md'),
        ('drone_point', '', 'drone position name (e.g. x55_y+00_z105): every reset there; empty = draw from drone_groups'),
        ('drone_yaw', '', 'drone yaw from the robot base heading [deg]: a value (e.g. 0) or low,high uniform per reset '
                          '(e.g. -90,90); empty = of the interface config (rb10: -90,90; follow motions: 0)'),
        ('interface_config', '', 'ocean_sim2sim_interface parameters (arm joints, gripper, scene); empty = of the arm'),
        ('bridge_config', '', 'ros_gz_bridge config for the arm sensors; empty = of the arm'),
        ('xacro_file', default_xacro, 'Boat + arm description'),
        ('xacro_args', '', 'Extra xacro args, e.g. "arm_mount_rpy:=\'0 0 1.57\'"'),
        ('headless', 'False', 'True to run without GUI'),
        ('paused', 'False', 'True to start paused'),
        ('wave_gain', '', 'VRX wavefield gain (empty = world file value). docs/waves.md'),
        ('wave_period', '', 'VRX wavefield peak period [s] (empty = world file value)'),
        ('wave_direction', '', 'VRX wavefield mean direction [rad], 0 = waves travel to +x = towards the bow at start '
                               '(empty = world file value, 0)'),
        ('wind_speed', '', 'mean wind speed [m/s] (vrx::USVWind on the boat; the PX4 drone gets the same wind unless '
                           'drone_wind:=false; empty = world file value, 0). docs/waves.md'),
        ('wind_direction', '', 'wind direction [rad] the wind blows TO, 0 = +x = towards the bow at start (same as '
                               'wave_direction; empty = world file value, 240 deg = 4.19 rad)'),
        ('wind_gust', '', 'gust standard deviation [m/s] (time constant 2 s, fixed seed; empty = world file value, 0)'),
        ('drone_wind', 'true', 'drone_mode px4: true = the drone gets the same wind as the boat (drag on the air-relative '
                               'velocity), false = wind on the boat only. docs/drone_px4.md 9'),
        ('drone_mode', 'px4', 'px4 = PX4 SITL flies the drone (venv + PX4-Autopilot needed); fixed = held on a world '
                              'anchor; none = no drone (boat motion recordings)'),
        ('ground_truth', 'false', 'true = boat (and drone body) ground truth pose / body-frame velocity every physics '
                                  'step on /sim/boat_ground_truth, /sim/drone_ground_truth (nav_msgs/Odometry), '
                                  'docs/recording.md'),
        ('arm_command', 'loop', 'loop = /joint_command applied once per 30 Hz loop tick (Isaac Sim app loop); stream = '
                                'applied on arrival, interpolated over 1/120 s (the 120 Hz stream of the RL policy '
                                'node, docs/rl_policy.md)'),
        ('drone_motion', 'hover', 'px4: static, hover (sine around the hover point, Isaac Sim collection setting), rc '
                                  '(real transmitter via the Pico serial device after the air start, docs/teleop.md) or '
                                  'follow (the drone follows the boat by the deck AprilTag, docs/tag_follow.md)'),
        ('follow_mode', 'hold', 'drone_motion follow: hold (keep the hover point relative to the tag), sweep_y (back and '
                                'forth left-right of the boat at constant speed, +-0.15 m at 0.10 m/s, config follow.sweep; '
                                'old name sweep) or sweep_x (the same front-back, +-0.08 m, follow.sweep_x). '
                                'docs/tag_follow.md'),
        ('drone_camera', '', 'camera on the drone for the tag follow (empty = on with drone_motion follow; true without '
                             'follow = the follow node only watches the tag). px4 only'),
        ('follow_config', '', 'ocean_sim2sim_follow config (camera, tag, detector, filter, follow); empty = '
                              'ocean_sim2sim_follow config/tag_follow.yaml'),
        ('rc_port', '', 'drone_motion rc: serial device of the Pico (empty = config/rc_input.yaml port: auto = the MicroPython Pico '
                   'found in /dev/serial/by-id)'),
        ('hover_preset', 'mid', 'px4 hover sine preset: small | mid | big (Isaac Sim drone_iris.yaml)'),
        ('prop_spin', 'true', 'px4: props turn for show (Isaac Sim rule: 100 rad/s at >= 0.1 N thrust, 5 rad/s below, '
                              '0 off; Isaac Sim default on with GUI, off headless). false = props held still'),
        ('aux_views', '', 'operator views Side / Top in the GUI (empty = on with the GUI, off headless; not recorded). '
                          'docs/teleop.md'),
        ('aux_views_rate', '15', 'aux view camera rate [Hz]'),
        ('student_camera', 'false', 'true: 128 x 96 RGB-D wrist camera of the image student (rb10; /cam/wrist/student/'
                                    'image, depth_image, camera_info; ocean_sim2sim_rl docs/rl_policy.md)'),
        ('student_camera_rate', '120', 'student camera rate [Hz]: 120 = a frame at every policy-node tick, the node takes '
                                       'the one of its 30 Hz policy step (Isaac renders at every policy step)'),
        ('wrist_views', '', 'GUI panels Wrist camera (the camera image) and Policy view (rl_policy_node: marker '
                            'detection, grasp point from the marker, TCP, policy state; empty while no policy node runs). '
                            'Empty = on with the GUI, off headless. docs/rl_policy.md 5'),
        ('px4_dir', '~/PX4-Autopilot', 'PX4-Autopilot v1.16.0 directory (built: make px4_sitl_default none)'),
        ('keys', 'true', 'keys in this terminal: r reset (stops a running RL policy first), k drone motors off, i scene '
                         'state, h help (only when the terminal is a keyboard). The policy keys are in the rl_policy_node '
                         'terminal. docs/rl_policy.md 5'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, desc in args]
        + [OpaqueFunction(function=launch)])
