"""MID360S LiDAR-IMU SLAM."""

from datetime import datetime
from pathlib import Path
import math
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):

    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    def boolean(name):
        value = arg(name).lower()

        if value == "":
            return None
        if value == "true":
            return True
        if value == "false":
            return False

        raise RuntimeError(
            name + " must be true or false"
        )

    share = Path(get_package_share_directory("slam"))

    config = Path(arg("params_file")).expanduser().resolve()
    profile = arg("profile")

    wall_config = (
        share / "config" /
        ("fr_slam_wall_" + profile + ".yaml")
    )

    for path in (config, wall_config):
        if not path.is_file():
            raise FileNotFoundError(path)

    output_root = Path(
        arg("output_root")
    ).expanduser().resolve()

    run_id = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    run_dir = output_root / "runs" / "mid360s" / run_id

    for directory in (
        "saves",
        "loop",
        "diagnostics/frontend",
        "diagnostics/backend",
        "logs",
    ):
        (run_dir / directory).mkdir(
            parents=True, exist_ok=True
        )

    overrides = {
        "save_root_directory": str(run_dir / "saves"),
        "use_sim_time": boolean("use_sim_time"),
        "loop_verifier_backend": arg("loop_verifier_backend"),
        "enable_lidar_imu_rotation_pair_export": False,
        "calibration_use_imu_initial_guess": True,
        "planar_motion_mode": False,
    }

    for name in (
        "backend_loop_closure_enable",
        "ground_constraint_enable",
        "wall_constraint_enable",
        "offline_preserve_lidar_queue",
    ):
        value = boolean(name)

        if value is not None:
            overrides[name] = value

    if boolean("ground_constraint_enable") is False:
        overrides["ground_constraint_mode"] = "off"

    # Explicit calibration only.
    # Never search an old FR-SLAM workspace.
    calibration = arg("calibration_file")

    if calibration:
        path = Path(calibration).expanduser().resolve()

        data = yaml.safe_load(path.read_text())[
            "lidar_imu_rotation_calibration"
        ]

        if data.get("diagnostics", {}).get(
            "excitation_sufficient"
        ) is not True:
            raise RuntimeError(
                "Calibration excitation is insufficient"
            )

        q = [
            float(x) for x in
            data["inverse_lidar_to_imu"]["quaternion_xyzw"]
        ]

        if len(q) != 4 or not all(
            math.isfinite(x) for x in q
        ):
            raise RuntimeError("Invalid calibration quaternion")

        norm = math.sqrt(sum(x*x for x in q))

        if norm < 1e-12:
            raise RuntimeError("Invalid quaternion norm")

        for axis, value in zip("xyzw", q):
            overrides["imu_extrinsic_q_il_" + axis] = (
                value / norm
            )

        extrinsic_info = str(path)

    else:
        extrinsic_info = (
            str(config) +
            " (verify extrinsics for the installed sensor)"
        )

    threads = int(arg("prepare_target_threads"))

    if threads < 1:
        raise RuntimeError(
            "prepare_target_threads must be >= 1"
        )

    runtime_env = {
        "FR_REALTIME_MODE": "1",
        "FR_PREPARE_TARGET_THREADS": str(threads),
        "FR_TARGET_CACHE_MODE": "0",
        "FR_TARGET_CACHE_GUARD_FILE": "",
        "FR_S1_TRACE_FILE": "",
        "FR_SLAM_OUTPUT_DIR": str(run_dir),
        "ROS_LOG_DIR": str(run_dir / "logs"),
    }

    actions = [
        LogInfo(msg="SLAM | MID360S"),
        LogInfo(msg="Sensor YAML: " + str(config)),
        LogInfo(msg="Extrinsics: " + extrinsic_info),
        LogInfo(msg="Environment: " + profile),
        LogInfo(msg="Loop backend: " + arg("loop_verifier_backend")),
        LogInfo(msg="Target preparation threads: " + str(threads)),
        LogInfo(msg="Target cache: OFF"),
        LogInfo(msg="Output: " + str(run_dir)),

        Node(
            package="slam",
            executable="lio",
            name="fr_slam",
            output="screen",
            emulate_tty=True,
            parameters=[
                str(config),
                str(wall_config),
                overrides,
            ],
            additional_env=runtime_env,
        ),
    ]

    if boolean("rviz"):
        rviz_config = share / "config/slam.rviz"

        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="slam_rviz",
                output="screen",
                arguments=(
                    ["-d", str(rviz_config)]
                    if rviz_config.is_file()
                    else []
                ),
                parameters=[{
                    "use_sim_time": boolean("use_sim_time")
                }],
            )
        )

    return actions


def generate_launch_description():

    share = Path(get_package_share_directory("slam"))

    return LaunchDescription([

        DeclareLaunchArgument(
            "params_file",
            default_value=str(share / "config/mid360s.yaml"),
        ),

        DeclareLaunchArgument(
            "profile",
            default_value="outdoor",
            choices=["indoor", "outdoor"],
        ),

        DeclareLaunchArgument(
            "output_root",
            default_value=str(Path.home() / "slam_output"),
        ),

        DeclareLaunchArgument(
            "calibration_file",
            default_value="",
        ),

        DeclareLaunchArgument(
            "backend_loop_closure_enable",
            default_value="",
        ),

        DeclareLaunchArgument(
            "ground_constraint_enable",
            default_value="",
        ),

        DeclareLaunchArgument(
            "wall_constraint_enable",
            default_value="",
        ),

        DeclareLaunchArgument(
            "loop_verifier_backend",
            default_value="cpu",
            choices=["cpu", "cuda", "auto"],
        ),

        DeclareLaunchArgument(
            "prepare_target_threads",
            default_value="4",
        ),

        DeclareLaunchArgument(
            "offline_preserve_lidar_queue",
            default_value="",
        ),

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
        ),

        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            choices=["true", "false"],
        ),

        OpaqueFunction(function=launch_setup),
    ])
