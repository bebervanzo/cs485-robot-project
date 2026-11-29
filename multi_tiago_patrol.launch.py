"""Launch the shared TIAGO simulation and one CSV patrol process per robot."""

import importlib.util
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def load_robot_spawns(simulation_file):
    """Read ROBOT_SPAWNS from multi_tiago.launch.py (no separate config file)."""
    spec = importlib.util.spec_from_file_location(
        "_multi_tiago_shared_launch", simulation_file
    )
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load simulation launch file: {simulation_file}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.ROBOT_SPAWNS


def generate_launch_description():
    folder = Path(__file__).resolve().parent
    simulation_file = folder / "multi_tiago.launch.py"
    patrol_file = folder / "patrol_demo.py"
    csv_file = folder / "valid_waypoints.csv"

    for required in (simulation_file, patrol_file, csv_file):
        if not required.is_file():
            raise FileNotFoundError(f"Required patrol file is missing: {required}")

    # Keep spawn coordinates in one place: multi_tiago.launch.py.
    robot_spawns = load_robot_spawns(simulation_file)

    declared_args = []
    simulation_args = {}
    for robot_name, (spawn_x, spawn_y, spawn_yaw) in robot_spawns.items():
        for axis, default_value in (
            ("x", spawn_x),
            ("y", spawn_y),
            ("yaw", spawn_yaw),
        ):
            argument_name = f"{robot_name}_{axis}"
            declared_args.append(
                DeclareLaunchArgument(
                    argument_name,
                    default_value=str(default_value),
                    description=(
                        f"{robot_name} Gazebo world {axis} spawn value"
                    ),
                )
            )
            simulation_args[argument_name] = LaunchConfiguration(argument_name)

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(simulation_file)),
        launch_arguments=simulation_args.items(),
    )

    def create_patrol_processes(context):
        processes = []
        for robot_name in robot_spawns:
            # Resolve exactly the same parent launch arguments sent to Gazebo.
            spawn_x = LaunchConfiguration(f"{robot_name}_x").perform(context)
            spawn_y = LaunchConfiguration(f"{robot_name}_y").perform(context)
            spawn_yaw = LaunchConfiguration(f"{robot_name}_yaw").perform(context)

            processes.append(
                ExecuteProcess(
                    cmd=[
                        sys.executable,
                        str(patrol_file),
                        "--ros-args",
                        "-r", f"__ns:=/{robot_name}",
                        "-p", "use_sim_time:=true",
                        "-r", "/tf:=tf",
                        "-r", "/tf_static:=tf_static",
                        "-p", f"spawn_x:={spawn_x}",
                        "-p", f"spawn_y:={spawn_y}",
                        "-p", f"spawn_yaw:={spawn_yaw}",
                    ],
                    additional_env={"PYTHONUNBUFFERED": "1"},
                    # patrol_demo.py deliberately keeps its relative CSV path.
                    # Set the child process cwd to the workspace directory.
                    cwd=str(folder),
                    name=f"patrol_{robot_name}",
                    output="screen",
                )
            )
        return processes

    return LaunchDescription([
        *declared_args,
        simulation,
        OpaqueFunction(function=create_patrol_processes),
    ])
