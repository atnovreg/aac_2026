"""Feed a fixed-map pose and track progress to MPCC from a MID-360 stream."""
from pathlib import Path
import json

import numpy as np
from scipy.spatial.transform import Rotation
import sys
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    repo = Path(__file__).resolve().parents[2]
    config = LaunchConfiguration("fastlio_config")
    clock = LaunchConfiguration("use_sim_time")
    ros_clock = {"use_sim_time": ParameterValue(clock, value_type=bool)}

    def python_node(module, arguments):
        return ExecuteProcess(
            cmd=[sys.executable, "-m", module, "--ros-args",
                 "-p", ["use_sim_time:=", clock], *arguments],
            cwd=str(repo), output="screen", on_exit=Shutdown(),
        )

    def localization(context):
        fastlio_params = {"publish.scan_publish_en": True, "publish.scan_bodyframe_pub_en": True,
                          "pcd_save.pcd_save_en": False}
        max_lidar_age_s = float(LaunchConfiguration("max_lidar_age_s").perform(context))
        fastlio_params["common.max_lidar_age_s"] = max_lidar_age_s
        override = LaunchConfiguration("point_filter_num").perform(context)
        if override:
            stride = int(override)
            if stride < 1:
                raise ValueError("point_filter_num must be a positive integer")
            fastlio_params["point_filter_num"] = stride
        seed = LaunchConfiguration("initial_base_pose").perform(context)
        initial = "initialize_from_rviz:=true" if seed == "rviz" else f"initial_base_pose:={seed}"
        fusion = LaunchConfiguration("odometry_fusion").perform(context) == "true"
        ndt = LaunchConfiguration("map_localizer").perform(context) == "ndt"
        if ndt:
            if not fusion:
                raise ValueError("NDT driving requires odometry_fusion:=true")
            directory = Path(LaunchConfiguration("map_dir").perform(context))
            with np.load(directory / "map_evidence.npz") as evidence:
                floor = np.asarray(evidence["plane"], dtype=float).reshape(3)
            if not np.isfinite(floor).all() or not (directory / "map.pcd").is_file():
                raise ValueError("Invalid fixed course map")
            params = dict(ros_clock, fixed_course_map=True, map_path=str((directory / "map.pcd").resolve()),
                          global_frame_id="indoor_map", publish_tf=False, set_initial_pose=seed != "rviz",
                          course_floor=floor.tolist(), use_imu=False, use_odom=False)
            if seed != "rviz":
                pose = np.asarray(json.loads(seed), dtype=float)
                if pose.shape != (6,) or not np.isfinite(pose).all():
                    raise ValueError("Expected finite [x,y,z,roll,pitch,yaw]")
                for key, value in zip(("x", "y", "z", "qx", "qy", "qz", "qw"),
                                      [*pose[:3], *Rotation.from_euler("xyz", pose[3:]).as_quat()]):
                    params["initial_pose_" + key] = float(value)
            actions = [Node(package="scanmatcher_custom", executable="scanmatcher_node",
                            parameters=[PathJoinSubstitution([FindPackageShare("scanmatcher_custom"),
                                        "param", "mapping_robot.yaml"]), params],
                            remappings=[("input_cloud", "/livox/lidar"), ("imu", "/livox/imu")],
                            output="screen", on_exit=Shutdown())]
        else:
            actions = [
                Node(package="bag_adapter", executable="pointcloud_to_livox",
                     parameters=[ros_clock, {"live_input": max_lidar_age_s > 0.0}],
                     output="screen", on_exit=Shutdown()),
                Node(package="fast_lio", executable="fastlio_mapping",
                     parameters=[config, ros_clock, fastlio_params], output="screen", on_exit=Shutdown()),
                python_node("navigation.localization3d.ros_localizer", [
                    "-p", ["map_dir:=", LaunchConfiguration("map_dir")],
                    "-p", initial,
                    "-p", ["fastlio_config:=", config],
                    "-p", f"gicp:={str(fusion).lower()}",
                ]),
            ]
        feedback = ["-p", ["track_csv:=", LaunchConfiguration("track_csv")]]
        if fusion:
            profile = Path(LaunchConfiguration("fusion_profile").perform(context))
            vehicle = yaml.safe_load(profile.read_text())
            actions.append(python_node("navigation.localization3d.ros_odom_fusion", [
                "-p", f"wheel_erpm_per_mps:={float(vehicle['wheel_erpm_per_mps'])}",
                "-p", f"controller_id:={int(vehicle['controller_id'])}",
                *(["-r", "/localization/odom:=/ndt/map_odom", "-p", "reset_on_initial_pose:=true"] if ndt else []),
            ]))
            feedback.extend(["-r", "/localization/odom:=/localization/fused_odom"])
        actions.append(python_node("control.acados_mpcc.ros_input", feedback))
        return actions

    return LaunchDescription([
        DeclareLaunchArgument("map_dir", description="Directory containing map.pcd and map_evidence.npz"),
        DeclareLaunchArgument("map_localizer", default_value="fastlio", choices=["fastlio", "ndt"]),
        DeclareLaunchArgument("track_csv", description="MPCC track.csv in the fixed map frame"),
        DeclareLaunchArgument("initial_base_pose", default_value="rviz",
                              description="rviz or a map pose [x,y,z,roll,pitch,yaw], m and radians"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("odometry_fusion", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("fusion_profile",
                              default_value=str(repo / "system/f1tenth/config/agx/indoor_drive.yaml")),
        DeclareLaunchArgument("fastlio_config", default_value=str(repo / "navigation/fastlio/config/mid360_bag.yaml")),
        DeclareLaunchArgument("point_filter_num", default_value="",
                              description="Override the FAST-LIO point stride from fastlio_config"),
        DeclareLaunchArgument("max_lidar_age_s", default_value="0.0",
                              description="Drop older FAST-LIO scans by source time; 0 preserves replay"),
        SetEnvironmentVariable("PYTHONUNBUFFERED", "1"),
        OpaqueFunction(function=localization),
    ])
