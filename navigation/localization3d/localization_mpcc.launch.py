"""Feed a fixed-map pose and track progress to MPCC from a MID-360 stream."""
from pathlib import Path
import sys
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
            ]))
            feedback.extend(["-r", "/localization/odom:=/localization/fused_odom"])
        actions.append(python_node("control.acados_mpcc.ros_input", feedback))
        return actions

    return LaunchDescription([
        DeclareLaunchArgument("map_dir", description="Directory containing map.pcd and map_evidence.npz"),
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
