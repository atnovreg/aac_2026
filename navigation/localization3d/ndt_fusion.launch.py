"""Estimate course pose from a start-aligned TUM prior, wheel odometry and IMU."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def generate_launch_description():
    repo = Path(__file__).resolve().parents[2]
    clock = LaunchConfiguration('use_sim_time')

    def nodes(context):
        prior = Path(LaunchConfiguration('prior_pcd').perform(context))
        if not prior.is_file():
            raise ValueError(f'NDT prior PCD not found: {prior}')
        profile = Path(LaunchConfiguration('fusion_profile').perform(context))
        vehicle = yaml.safe_load(profile.read_text())

        def python_node(module, args):
            return ExecuteProcess(
                cmd=[sys.executable, '-m', 'navigation.localization3d.' + module, '--ros-args',
                     '-p', ['use_sim_time:=', clock], *args],
                cwd=str(repo), output='screen', on_exit=Shutdown())

        return [
            Node(package='scanmatcher_custom', executable='scanmatcher_node',
                 parameters=[PathJoinSubstitution(
                     [FindPackageShare('scanmatcher_custom'), 'param', 'mapping_robot.yaml']),
                     {'map_path': str(prior.resolve()), 'publish_tf': False,
                      'use_sim_time': ParameterValue(clock, value_type=bool)}],
                 remappings=[('input_cloud', '/livox/lidar'), ('imu', '/livox/imu')],
                 output='screen', on_exit=Shutdown()),
            python_node('ros_ndt_map_pose', [
                '-p', ['course_from_ndt_map:=', LaunchConfiguration('course_from_ndt_map')]]),
            python_node('ros_odom_fusion', [
                '-p', f"wheel_erpm_per_mps:={float(vehicle['wheel_erpm_per_mps'])}",
                '-p', f"controller_id:={int(vehicle['controller_id'])}",
                '-r', '/localization/odom:=/ndt/map_odom']),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('prior_pcd', description='TUM fixed map expressed in the initial base frame'),
        DeclareLaunchArgument('course_from_ndt_map',
                              description='Pose of that frame in indoor_map: [x,y,z,roll,pitch,yaw]'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('fusion_profile',
                              default_value=str(repo / 'system/f1tenth/config/agx/indoor_drive.yaml')),
        OpaqueFunction(function=nodes),
    ])
