"""Run KILO with PD scan sampling and a separate result folder for each run."""

from pathlib import Path
from tempfile import mkdtemp

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PROFILES = {
    "mid360": "mid360_20261030.yaml",
    "narrowwide": "narrowwide_handheld_a02_fixed.yaml",
}


def start_legkilo(context):
    profile = LaunchConfiguration("profile").perform(context)
    base = Path(get_package_share_directory("legkilo")) / "config" / PROFILES[profile]
    config = yaml.safe_load(base.read_text(encoding="utf-8"))
    config["adaptive_voxelization"]["enable"] = True

    # The backend clears its result directory and snapshots the effective YAML there.
    # Keep the launch-time copy in the ROS log directory, outside that directory.
    run = Path(mkdtemp(prefix=f"{profile}_pd_", dir=launch_config.log_dir))
    config["temp_result_save_folder"] = run.name
    config_file = run / "config.yaml"
    config_file.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return [
        LogInfo(msg=f"PD scan sampling ({profile}), results in legkilo/result/{run.name}/"),
        Node(
            package="legkilo",
            executable="legkilo_node",
            output="screen",
            cwd=str(run),
            arguments=[f"--config_file={config_file}"],
            parameters=[
                {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="mid360", choices=list(PROFILES)),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use the bag player's /clock."),
        OpaqueFunction(function=start_legkilo),
    ])
