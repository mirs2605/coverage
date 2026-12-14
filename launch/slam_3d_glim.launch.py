"""実機の首振り点群をIMU原点へ蓄積し、独立した座標系でGLIMの3D地図を作る。

車体EKFがodom TFを供給する。GLIMはglim_map→glim_odom→glim_baseを配信する。
Nav2・清掃走行は起動しない。点群・IMU・TFが途絶すると地図更新は保証されない。
"""

import atexit
import json
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def _glim_node(context):
    """apt版の既定設定へ指定JSONを重ね、GLIMノードの起動アクションを返す。"""
    source = os.path.expanduser(LaunchConfiguration('glim_config_path').perform(context))
    defaults = os.path.join(get_package_share_directory('glim'), 'config')
    # 配布パッケージの設定を変更せず、プロセス終了時に消す専用ディレクトリを使う。
    runtime = tempfile.mkdtemp(prefix='mirs_glim_')
    atexit.register(shutil.rmtree, runtime, ignore_errors=True)
    shutil.copytree(defaults, runtime, dirs_exist_ok=True)
    shutil.copytree(source, runtime, dirs_exist_ok=True)
    ros_file = os.path.join(runtime, 'config_ros.json')
    with open(ros_file, encoding='utf-8') as stream:
        ros_config = json.load(stream)
    if LaunchConfiguration('enable_glim_viewer').perform(context).lower() == 'true':
        ros_config['glim_ros']['extension_modules'].append('libstandard_viewer.so')
    with open(ros_file, 'w', encoding='utf-8') as stream:
        json.dump(ros_config, stream, indent=2)
    output = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('dump_path').perform(context)))
    os.makedirs(output, exist_ok=True)
    return [Node(
        package='glim_ros', executable='glim_rosnode', name='glim',
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool), 'config_path': runtime, 'dump_path': output}],
        # 公式PPAのGTSAM 4.3をGLIM内で優先し、ROS配布の4.2とのABI混在を防ぐ。
        additional_env={'LD_LIBRARY_PATH': '/usr/local/lib:' + os.environ.get('LD_LIBRARY_PATH', '')},
        output='screen')]


def generate_launch_description():
    """シリアル機器・GLIM設定・保存先を受け取り、実機センサとSLAMを起動する。"""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in {
            'esp_port': '/dev/ttyUSB1', 'lidar_port': '/dev/ttyUSB0',
            'lidar_baudrate': '256000', 'servo_angle_port': '/dev/ttyACM0',
            'base_to_servo_z': '0.142',
        }.items()],
        DeclareLaunchArgument('cloud_assembling_time', default_value='2.0'),
        DeclareLaunchArgument('enable_glim_viewer', default_value='false'),
        DeclareLaunchArgument('dump_path', default_value=os.path.expanduser('~/mirs_maps/glim_dump')),
        DeclareLaunchArgument('glim_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('coverage'), 'config', 'glim'])),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '90'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nodding_lidar'), 'launch', 'bringup', 'bringup_launch.py'])),
            launch_arguments={
                'enable_nodding_lidar': 'true', 'enable_rtabmap': 'false',
                'enable_nav2': 'false', 'enable_rviz': 'false',
                **{name: LaunchConfiguration(name) for name in (
                    'esp_port', 'lidar_port', 'lidar_baudrate', 'servo_angle_port',
                    'base_to_servo_z', 'use_sim_time')},
            }.items()),
        Node(
            package='rtabmap_util', executable='point_cloud_assembler',
            name='glim_input_assembler', parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool), 'fixed_frame_id': 'odom', 'frame_id': 'imu_link',
                'assembling_time': ParameterValue(
                    LaunchConfiguration('cloud_assembling_time'), value_type=float),
                'circular_buffer': False, 'voxel_size': 0.05,
                'wait_for_transform': 0.5, 'qos': 1,
            }], remappings=[('cloud', '/points'), ('assembled_cloud', '/glim/input_points')],
            output='screen'),
        OpaqueFunction(function=_glim_node),
    ])
