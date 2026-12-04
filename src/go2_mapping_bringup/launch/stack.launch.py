"""Start the mapping chain: preprocessor, Point-LIO on its output, then
accumulator on Point-LIO's output, and vcortex_bridge when backend_host is set.

ros2 launch go2_mapping_bringup stack.launch.py calibration_file:=/abs/path/calibration.yaml
Works the same live and with `ros2 bag play`: all nodes use the stamps inside
the messages, not the clock. (Foxy's bag player has no --clock, so there is no
use_sim_time switch.)
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import LaunchConfigurationNotEquals
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('go2_mapping_bringup'), 'config')
    with open(os.path.join(config, 'accumulator.yaml')) as file:
        voxel_size = yaml.safe_load(file)['accumulator']['ros__parameters']['voxel_size']

    return LaunchDescription([
        DeclareLaunchArgument(
            'calibration_file',
            description='absolute path to the calibration output (calibration.yaml)'),
        # expanduser transforms it to the home of the host machine
        DeclareLaunchArgument(
            'output_dir',
            default_value=os.path.expanduser('~/maps'),
            description='folder where the map is saved on Ctrl-C, one sub-folder per run'),
        DeclareLaunchArgument(
            'backend_host',
            default_value='',
            description='address of the laptop running vcortex; empty: no vcortex_bridge'),
        DeclareLaunchArgument(
            'ingest_token',
            default_value=EnvironmentVariable('VCORTEX_INGEST_TOKEN', default_value=''),
            description='matching VCORTEX_INGEST_TOKEN on the end; empty when that is unset'),

        SetEnvironmentVariable(
            'RMW_IMPLEMENTATION',
            EnvironmentVariable('RMW_IMPLEMENTATION', default_value='rmw_cyclonedds_cpp')),

        Node(
            package='preprocessor',
            executable='preprocessor',
            name='preprocessor',
            output='screen',
            parameters=[
                os.path.join(config, 'preprocessor.yaml'),
                LaunchConfiguration('calibration_file'),
            ]),
        Node(
            package='point_lio_unilidar',
            executable='pointlio_mapping',
            name='point_lio',
            output='screen',
            parameters=[os.path.join(config, 'point_lio.yaml')]),
        Node(
            package='accumulator',
            executable='accumulator',
            name='accumulator',
            output='screen',
            parameters=[
                os.path.join(config, 'accumulator.yaml'),
                {'output_dir': LaunchConfiguration('output_dir')},
            ],
            remappings=[
                ('cloud', '/cloud_registered'),
                ('odom', '/aft_mapped_to_init'),
            ]),
        Node(
            package='vcortex_bridge',
            executable='vcortex_bridge',
            name='vcortex_bridge',
            output='screen',
            parameters=[{
                'backend_host': LaunchConfiguration('backend_host'),
                'token': LaunchConfiguration('ingest_token'),
                'voxel_size': voxel_size,
            }],
            remappings=[('odom', '/aft_mapped_to_init')],
            condition=LaunchConfigurationNotEquals('backend_host', '')),
    ])
