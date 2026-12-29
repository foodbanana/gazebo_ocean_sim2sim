# Launch the empty_ocean world and spawn a single USV at the world origin.
#
# The boat model is a launch argument, so no YAML config is needed when
# switching models:
#
#   # stock WAM-V
#   ros2 launch ocean_sim2sim_gazebo empty_ocean.launch.py
#
#   # custom boat model (xacro or urdf)
#   ros2 launch ocean_sim2sim_gazebo empty_ocean.launch.py urdf:=/path/to/my_wamv.urdf.xacro
#
# Reuses the helpers in vrx_gz.launch, the same ones competition.launch.py uses.

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
import math
import os
import tempfile
import shutil
import re
import signal

from ament_index_python.packages import get_package_share_directory

import vrx_gz.launch
from vrx_gz.model import Model


def launch(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return arg(name).lower() == 'true'

    world_name = os.path.splitext(arg('world'))[0]
    tmp_dirs = []
    aux = flag('aux_views')
    wrist = flag('wrist_views')
    student = flag('student_view')
    waves = {'gain': arg('wave_gain'), 'period': arg('wave_period'), 'direction': arg('wave_direction')}
    wind = {'speed': arg('wind_speed'), 'direction': arg('wind_direction'), 'gust': arg('wind_gust')}
    if any(waves.values()) or any(wind.values()) or aux or wrist or student:
        world_name = _world_copy(world_name, waves, aux, tmp_dirs, wind, wrist, student)
    sim_mode = arg('sim_mode')
    robot_urdf = arg('urdf')
    # The boat is always spawned at the world origin.
    model = Model(arg('name'), arg('model'), [0, 0, 0, 0, 0, 0])
    if robot_urdf:
        model.set_urdf(robot_urdf)

    # Let Gazebo resolve package://<pkg>/... mesh URIs of any installed ROS package
    # (e.g. ur_description, realsense2_description used by the arm on the deck).
    launch_processes = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(prefix, 'share'))
        for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if prefix
    ]
    launch_processes.extend(vrx_gz.launch.simulation(
        world_name, flag('headless'), flag('paused'), arg('extra_gz_args')))

    world_name_base = os.path.basename(world_name)
    launch_processes.extend(vrx_gz.launch.spawn(sim_mode, world_name_base, [model]))

    if sim_mode in ('full', 'bridge') and flag('bridge_competition_topics'):
        launch_processes.extend(vrx_gz.launch.competition_bridges(
            world_name_base, flag('competition_mode')))

    launch_processes.append(RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=stop_gazebo),
        OpaqueFunction(function=lambda _c: _remove_dirs(tmp_dirs))])))
    return launch_processes


def _remove_dirs(dirs):
    """Remove the temporary world copies. Returns None: an OpaqueFunction must return launch entities or None
    (a list of rmtree results = [None] made the shutdown fail with "'NoneType' object has no attribute 'visit'")."""
    for d in dirs:
        shutil.rmtree(d, ignore_errors=True)


def _image_panels(views):
    """GUI ImageDisplay panels, docked: views = ((title, Gazebo image topic), ...)."""
    return ''.join(f'''
      <plugin filename="ImageDisplay" name="{title}">
        <gz-gui>
          <title>{title}</title>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <topic>{topic}</topic>
        <topic_picker>false</topic_picker>
      </plugin>''' for title, topic in views)


AUX_VIEW_PANELS = _image_panels((('Side view', '/aux_view/side'), ('Top view', '/aux_view/top')))
# wrist camera as the sensor gives it (the arm's camera <topic>), and the policy view of rl_policy_node (ROS
# /rl/wrist_view, bridged to Gazebo by wamv_arm.launch.py; empty while no policy node runs)
WRIST_VIEW_PANELS = _image_panels((('Wrist camera', '/cam/wrist/color/image_raw'), ('Policy view', '/rl/wrist_view')))
# the image student's input as rl_policy_node feeds it (ROS /rl/student_view: RGB | depth, bridged like the policy view)
STUDENT_VIEW_PANELS = _image_panels((('Student input', '/rl/student_view'),))


# vrx::USVWind elements set by the wind launch arguments (docs/waves.md, wind):
#   speed     -> wind_mean_velocity       [m/s] mean wind speed
#   direction -> wind_direction           launch argument in rad (same as wave_direction: the direction the wind blows
#                                         TO, 0 = +x), written in degrees (USVWind unit)
#   gust      -> var_wind_gain_constants  [m/s] = standard deviation of the gust speed (USVWind: first-order filtered
#                                         noise with gain K sqrt(2 tau) / tau -> stationary variance K^2)
WIND_ELEMENTS = {'speed': 'wind_mean_velocity', 'direction': 'wind_direction', 'gust': 'var_wind_gain_constants'}


def _set_wind(sdf, src, wind):
    for key, val in (wind or {}).items():
        if not val:
            continue
        v = float(val)                                    # error on a bad number
        if key in ('speed', 'gust') and v < 0:
            raise RuntimeError(f'wind_{key} must be >= 0 (direction sets where the wind blows to): {val}')
        if key == 'direction':
            v = math.degrees(v)
        tag = WIND_ELEMENTS[key]
        pat = re.compile(r'(<' + tag + r'>)\s*[-0-9.eE+]+\s*(</' + tag + r'>)')
        sdf, n = pat.subn(r'\g<1>' + repr(v) + r'\g<2>', sdf)
        if n != 1:
            raise RuntimeError(f'{src}: USVWind <{tag}> found {n} times (expected 1)')
    return sdf


def _world_copy(world_name, waves, aux_views, tmp_dirs, wind=None, wrist_views=False, student_view=False):
    """Copy of the world with other VRX wavefield gain / period / direction (waves: key -> value string, empty = keep;
    the vrx::PublisherPlugin message on
    /vrx/wavefield/parameters; the boat buoyancy and the wave visual both read it, docs/waves.md), other USVWind values
    (wind: speed / direction / gust -> value string, empty = keep; WIND_ELEMENTS) and / or the GUI
    panels of the operator views (aux_views: ImageDisplay of /aux_view/side and /aux_view/top, cameras from
    aux_views.xacro, docs/teleop.md), of the wrist views (wrist_views: WRIST_VIEW_PANELS) and of the image
    student's input (student_view: STUDENT_VIEW_PANELS). Same file name (= world name, used in the topic names) in a temporary folder,
    removed on shutdown."""
    src = world_name + '.sdf'
    if not os.path.isabs(src):
        src = os.path.join(get_package_share_directory('ocean_sim2sim_gazebo'), 'worlds', src)
    with open(src) as f:
        sdf = f.read()
    for key, val in waves.items():
        if not val:
            continue
        float(val)                                        # error on a bad number
        pat = re.compile(r'(key:\s*"' + key + r'"\s*value\s*\{\s*type:\s*DOUBLE\s*double_value:\s*)[-0-9.eE+]+')
        sdf, n = pat.subn(r'\g<1>' + val, sdf)
        if n != 1:
            raise RuntimeError(f'{src}: wavefield parameter "{key}" found {n} times (expected 1)')
    sdf = _set_wind(sdf, src, wind)
    panels = ((AUX_VIEW_PANELS if aux_views else '') + (WRIST_VIEW_PANELS if wrist_views else '')
              + (STUDENT_VIEW_PANELS if student_view else ''))
    if panels:
        if sdf.count('</gui>') != 1:
            raise RuntimeError(f'{src}: no single <gui> block for the image panels')
        sdf = sdf.replace('</gui>', panels + '\n    </gui>')
    d = tempfile.mkdtemp(prefix='ocean_sim2sim_world_')
    tmp_dirs.append(d)
    with open(os.path.join(d, os.path.basename(src)), 'w') as f:
        f.write(sdf)
    return os.path.join(d, os.path.splitext(os.path.basename(src))[0])


def stop_gazebo(_context):
    """SIGINT the Gazebo server(s) of this launch when the launch shuts down by itself.

    ros_gz_sim starts Gazebo as `sh -c "ruby gz sim ..."`. When the launch ends by itself (e.g. a node
    requested a shutdown), it signals only that wrapper, and the real `gz sim` server keeps running.
    Ctrl+C in a terminal does not have this problem (the whole process group gets the signal).
    The server is in our process group, so find it there.
    """
    group = os.getpgrp()
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').strip()
            if cmd.startswith(b'gz sim') and os.getpgid(int(pid)) == group:
                os.kill(int(pid), signal.SIGINT)
        except (OSError, ProcessLookupError):
            pass


def generate_launch_description():
    args = [
        ('world', 'empty_ocean', 'Name of world'),
        ('urdf', '', 'Boat model (xacro or urdf). Empty = stock WAM-V.'),
        ('name', 'wamv', 'Name of robot to spawn'),
        ('model', 'wam-v', 'Model type'),
        ('sim_mode', 'full',
         'full: spawn robot and bridges, sim: spawn only, bridge: bridges only'),
        ('bridge_competition_topics', 'True', 'Bridge competition topics'),
        ('competition_mode', 'False', 'True to disable debug topics'),
        ('headless', 'False', 'True to run without GUI'),
        ('paused', 'False', 'True to start paused'),
        ('extra_gz_args', '', 'Additional arguments for gz sim'),
        ('wave_gain', '', 'VRX wavefield gain (empty = as in the world file; empty_ocean 0.3, calm 0). docs/waves.md'),
        ('wave_period', '', 'VRX wavefield peak period [s] (empty = as in the world file; empty_ocean 5)'),
        ('wave_direction', '', 'VRX wavefield mean direction [rad] the waves travel to, in the world x-y plane '
                               '(0 = +x = towards the bow of the boat at start; empty = as in the world file, 0)'),
        ('wind_speed', '', 'vrx::USVWind mean wind speed [m/s] on the boat (empty = as in the world file, 0). The PX4 '
                           'drone reads the same wind (/vrx/debug/wind/*). docs/waves.md'),
        ('wind_direction', '', 'wind direction [rad] the wind blows TO, in the world x-y plane (0 = +x, same as '
                               'wave_direction; empty = as in the world file, 240 deg = 4.19 rad)'),
        ('wind_gust', '', 'gust standard deviation [m/s] (USVWind var_wind_gain_constants, time constant 2 s; empty = '
                          'as in the world file, 0)'),
        ('aux_views', 'False', 'True: GUI panels Side view / Top view (cameras: urdf xacro arg aux_views:=true)'),
        ('wrist_views', 'False', 'True: GUI panels Wrist camera (/cam/wrist/color/image_raw) and Policy view '
                                 '(/rl/wrist_view of rl_policy_node, bridged from ROS)'),
        ('student_view', 'False', 'True: GUI panel Student input (/rl/student_view of rl_policy_node with an image '
                                  'student: its RGB | depth input, bridged from ROS)'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc)
         for n, d, desc in args]
        + [OpaqueFunction(function=launch)])
