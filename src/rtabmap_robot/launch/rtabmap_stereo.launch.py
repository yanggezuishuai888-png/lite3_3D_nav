from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetParametersFromFile
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_dir = Path(get_package_share_directory("rtabmap_robot")) / "config"
    stereo_args = yaml.safe_load((config_dir / "rtabmap_stereo.yaml").read_text(encoding="utf-8"))
    database_path = stereo_args.pop("database_path")
    guess_frame = stereo_args.pop("odom_guess_frame_id")
    launch_args = {
        name: str(value).lower() if isinstance(value, bool) else str(value)
        for name, value in stereo_args.items()
    }

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_leg_odom = LaunchConfiguration("use_leg_odom")
    live_default = IfElseSubstitution(use_sim_time, if_value="false", else_value="true")
    rtabmap_launch = PathJoinSubstitution([
        FindPackageShare("rtabmap_launch"), "launch", "rtabmap.launch.py",
    ])
    static_tf_launch = PathJoinSubstitution([
        FindPackageShare("urdf_pkg"), "launch", "static_tf.launch.py",
    ])
    ekf_launch = PathJoinSubstitution([
        FindPackageShare("ekf_pkg"), "launch", "ekf.launch.py",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "use_leg_odom",
            default_value="true",
            description="Use the Lite3 foot odometry and IMU EKF as a stereo motion guess.",
        ),
        DeclareLaunchArgument(
            "use_static_tf",
            default_value=live_default,
            description="Publish Lite3 URDF transforms when running live. Bag playback uses /tf_static.",
        ),
        DeclareLaunchArgument(
            "database_path",
            default_value=database_path,
            description="Database to replace when starting a new stereo mapping session.",
        ),
        DeclareLaunchArgument("rtabmap_viz", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(static_tf_launch),
            condition=IfCondition(LaunchConfiguration("use_static_tf")),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ekf_launch),
            condition=IfCondition(use_leg_odom),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ),
        GroupAction([
            SetParametersFromFile(str(config_dir / "rtabmap_stereo_params.yaml")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rtabmap_launch),
                launch_arguments={
                    **launch_args,
                    "odom_guess_frame_id": IfElseSubstitution(use_leg_odom, if_value=guess_frame),
                    "use_sim_time": use_sim_time,
                    "odom_always_process_most_recent_frame": live_default,
                    "database_path": LaunchConfiguration("database_path"),
                    "rtabmap_viz": LaunchConfiguration("rtabmap_viz"),
                    "rviz": "false",
                }.items(),
            ),
        ]),
    ])
