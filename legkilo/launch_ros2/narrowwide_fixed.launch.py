"""Launch KILO-Map with the fixed Handheld-A-02 profile for external playback."""

from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def legkilo_source_dir():
    package_dir = Path(__file__).resolve().parents[1]
    if (package_dir / "src" / "apps").is_dir():
        return package_dir

    prefix = Path(get_package_prefix("legkilo"))
    for parent in (prefix, *prefix.parents):
        if parent.name == "install":
            source_dir = parent.parent / "src" / "kilo-map" / "legkilo"
            if (source_dir / "src" / "apps").is_dir():
                return source_dir
    raise RuntimeError("Open this launch file from the kilo_map_ws source checkout.")


def start_legkilo(context):
    package_dir = legkilo_source_dir()
    profile = package_dir / "config" / "narrowwide_handheld_a02_fixed.yaml"
    config = yaml.safe_load(profile.read_text(encoding="utf-8"))

    # The backend clears its result folder at startup. Give it a fresh subfolder
    # and keep the generated YAML one level above the folder it clears.
    results_dir = package_dir / "result"
    results_dir.mkdir(exist_ok=True)
    run_dir = Path(mkdtemp(prefix="narrowwide_fixed_", dir=results_dir))
    config["temp_result_save_folder"] = f"{run_dir.name}/slam"
    config_file = run_dir / "narrowwide_fixed.yaml"
    config_file.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")

    return [
        LogInfo(msg=f"KILO-Map NarrowWide results: {run_dir / 'slam'}"),
        Node(
            package="legkilo",
            executable="legkilo_node",
            output="screen",
            cwd=str(run_dir),
            arguments=[f"--config_file={config_file}"],
            parameters=[
                {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="true", description="Use the external bag player's /clock."
            ),
            OpaqueFunction(function=start_legkilo),
        ]
    )
