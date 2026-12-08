import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import re
import tempfile
from launch_ros.actions import Node

from asv_sim.field import get_lane


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory('asv_sim')
    gz_pkg = get_package_share_directory('ros_gz_sim')
    lane_name = LaunchConfiguration('lane').perform(context).lower()
    lane = get_lane(lane_name)
    sx, sy, syaw = lane['spawn']
    sim_time = {'use_sim_time': True}
    world = os.path.join(pkg, 'worlds', 'arc_world.sdf')
    robot_sdf = os.path.join(pkg, 'models', 'asv_car', 'model.sdf')
    with open(os.path.join(pkg, 'urdf', 'asv_car.urdf')) as f:
        urdf = f.read()

    # RViz: pusatkan tampilan top-down ke lintasan yang dipakai (A: x=15, B: x=45)
    with open(os.path.join(pkg, 'rviz', 'asv.rviz')) as f:
        rviz_cfg = f.read()
    rviz_cfg = re.sub(r'(Current View.*?\n(?:.*\n)*?\s*X: )[-0-9.]+', lambda m: m.group(1) + ('15' if lane_name == 'a' else '45'), rviz_cfg, count=1)
    rviz_path = os.path.join(tempfile.gettempdir(), 'asv_%s.rviz' % lane_name)
    with open(rviz_path, 'w') as f:
        f.write(rviz_cfg)

    spawn_delay = float(LaunchConfiguration('spawn_delay').perform(context))
    follow = LaunchConfiguration('follow').perform(context).lower() in ('true', '1')

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-r %s' % world}.items()),
        TimerAction(period=spawn_delay, actions=[Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-world', 'arc_road_world', '-file', robot_sdf, '-name', 'asv_car',
                       '-x', str(sx), '-y', str(sy), '-z', '0.03', '-Y', str(syaw)])]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}, sim_time]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}, sim_time]),
        Node(package='asv_sim', executable='odom_tf', output='screen',
             parameters=[{'spawn_x': sx, 'spawn_y': sy, 'spawn_yaw': syaw}, sim_time]),
        Node(package='asv_sim', executable='vision_node', output='screen',
             parameters=[{'lane': lane_name}, sim_time]),
        Node(package='asv_sim', executable='field_viz', output='screen',
             parameters=[{'lane': lane_name}, sim_time]),
        Node(package='asv_sim', executable='navigator', output='screen',
             parameters=[{'lane': lane_name, 'start_delay': spawn_delay + 3.0}, sim_time],
             condition=IfCondition(LaunchConfiguration('autonomous'))),
        TimerAction(period=spawn_delay + 3.0, actions=[ExecuteProcess(
            cmd=['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', 'data: "asv_car"'],
            output='log')], condition=IfCondition(LaunchConfiguration('follow'))),
        TimerAction(period=spawn_delay + 3.5, actions=[ExecuteProcess(
            cmd=['gz', 'service', '-s', '/gui/follow/offset', '--reqtype', 'gz.msgs.Vector3d',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', 'x: -3.0, y: 0.0, z: 2.0'],
            output='log')], condition=IfCondition(LaunchConfiguration('follow'))),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', rviz_path], parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lane', default_value='a', description='Lintasan: a (kiri) atau b (kanan)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('autonomous', default_value='true', description='false = robot diam (teleop manual)'),
        DeclareLaunchArgument('spawn_delay', default_value='8.0', description='Jeda (dtk) sebelum robot di-spawn, tunggu Gazebo siap'),
        DeclareLaunchArgument('follow', default_value='true', description='Kamera Gazebo mengikuti robot'),
        OpaqueFunction(function=_setup),
    ])
