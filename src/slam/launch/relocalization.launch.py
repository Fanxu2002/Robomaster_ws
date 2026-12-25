"""Initial global relocalization and continuous localization."""

from datetime import datetime
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):

    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    def required_path(name):
        value = arg(name)

        if not value:
            raise RuntimeError(
                "Please specify " + name + ":=/path/to/resource"
            )

        return Path(value).expanduser().resolve()

    params = required_path("params_file")
    real_db = required_path("database_dir")
    virtual_db = required_path("virtual_sc_database_dir")
    prior_map = required_path("prior_map_file")

    required = [
        params,
        prior_map,
        real_db / "manifest.json",
        real_db / "keyframe_poses.csv",
        real_db / "sc_descriptors.bin",
        virtual_db / "manifest.json",
        virtual_db / "sc_descriptors.bin",
        virtual_db / "virtual_poses.csv",
        virtual_db / "virtual_icp_seeds.csv",
    ]

    for path in required:
        if not path.is_file():
            raise FileNotFoundError(path)

    if not (real_db / "keyframes").is_dir():
        raise FileNotFoundError(real_db / "keyframes")

    document = yaml.safe_load(params.read_text())

    config = document["relocalization"]["ros__parameters"]

    tracking = arg("tracking_enabled")

    tracking_enabled = (
        bool(config["tracking_enabled"])
        if tracking == "config"
        else tracking == "true"
    )

    use_sim_time = arg("use_sim_time") == "true"

    audit = (
        Path(arg("output_root")).expanduser().resolve() /
        "relocalization" /
        datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    )

    audit.mkdir(parents=True, exist_ok=False)

    actions = [
        LogInfo(msg="SLAM | Prior-map localization"),
        LogInfo(msg="Prior map: " + str(prior_map)),
        LogInfo(msg="Real SC: " + str(real_db)),
        LogInfo(msg="Virtual SC: " + str(virtual_db)),
        LogInfo(msg="Continuous tracking: " + str(tracking_enabled)),
        LogInfo(msg="Output: " + str(audit)),

        Node(
            package="slam",
            executable="relocalization",
            name="relocalization",
            output="screen",
            parameters=[
                str(params),
                {
                    "use_sim_time": use_sim_time,
                    "database_dir": str(real_db),
                    "virtual_sc_database_dir": str(virtual_db),
                    "prior_map_file": str(prior_map),
                    "audit_output_dir": str(audit),
                    "tracking_enabled": tracking_enabled,
                },
            ],
        ),
    ]

    if arg("publish_prior_map") == "true":
        actions.append(
            Node(
                package="pcl_ros",
                executable="pcd_to_pointcloud",
                name="prior_map_publisher",
                output="screen",
                parameters=[
                    str(params),
                    {
                        "use_sim_time": use_sim_time,
                        "file_name": str(prior_map),
                    },
                ],
                remappings=[
                    (
                        "cloud_pcd",
                        "/fr_slam/relocalization/prior_map_cloud",
                    ),
                ],
            )
        )

    return actions


def generate_launch_description():

    share = Path(get_package_share_directory("slam"))

    return LaunchDescription([

        DeclareLaunchArgument(
            "params_file",
            default_value=str(
                share / "config/relocalization.yaml"
            ),
        ),

        DeclareLaunchArgument(
            "prior_map_file",
            default_value="",
        ),

        DeclareLaunchArgument(
            "database_dir",
            default_value="",
        ),

        DeclareLaunchArgument(
            "virtual_sc_database_dir",
            default_value="",
        ),

        DeclareLaunchArgument(
            "tracking_enabled",
            default_value="config",
            choices=["config", "true", "false"],
        ),

        DeclareLaunchArgument(
            "output_root",
            default_value=str(Path.home() / "slam_output"),
        ),

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
        ),

        DeclareLaunchArgument(
            "publish_prior_map",
            default_value="true",
            choices=["true", "false"],
        ),

        OpaqueFunction(function=launch_setup),
    ])
