"""Run the paper's two-robot method or a new one-robot comparison."""
import os
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SPAWNS = {"tiago1": (-3.0, 0.0, 0.0), "tiago2": (0.0, -0.7, 0.0)}
DEFAULTS = {"gui": "True", "rviz": "False", "robots": "2", "localization": "amcl",
            "seed": "-1", "results_dir": str(Path.home() / "tiago_results"),
            "shutdown_on_finish": "False"}
for robot, pose in SPAWNS.items():
    for axis, value in zip(("x", "y", "yaw"), pose):
        DEFAULTS[f"{robot}_{axis}"] = str(value)


def setup(context):
    if os.environ.get("ROS_DISTRO") != "humble":
        raise RuntimeError("Gazebo Classic runtime requires Humble; see README.")
    cfg = {k: LaunchConfiguration(k).perform(context) for k in DEFAULTS}
    count = int(cfg["robots"])
    if count not in (1, 2):
        raise ValueError("robots must be 1 or 2")
    if cfg["localization"] not in ("amcl", "ground_truth"):
        raise ValueError("localization must be amcl or ground_truth")
    int(cfg["seed"])
    simulation_args = {k: cfg[k] for k in ("gui", "rviz", "robots", "localization")}
    simulation_args.update({k: v for k, v in cfg.items() if k.startswith("tiago")})
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(__file__).resolve().parent / "multi_tiago.launch.py")),
        launch_arguments=simulation_args.items())
    processes, handlers, finished = [], [], {}
    def ended(name):
        def handle(event, _context):
            finished[name] = event.returncode
            print(f"[patrol] {name} exited with {event.returncode}; {len(finished)}/{count} finished")
            if len(finished) == count and cfg["shutdown_on_finish"].lower() == "true":
                return [EmitEvent(event=Shutdown(reason=f"Patrol exit codes: {finished}"))]
            return []
        return handle
    for name in list(SPAWNS)[:count]:
        proc = ExecuteProcess(cmd=[sys.executable, "-m", "tiago_patrol.patrol_demo",
            "--ros-args", "-r", f"__ns:=/{name}", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static",
            "-p", "use_sim_time:=true", "-p", f"robots:={count}",
            "-p", f"seed:={cfg['seed']}", "-p", f"results_dir:={cfg['results_dir']}",
            "-p", f"localization:={cfg['localization']}"],
            additional_env={"PYTHONUNBUFFERED": "1"}, name=f"patrol_{name}", output="screen")
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=ended(name))))
        processes.append(proc)
    return [*handlers, sim, *processes]


def generate_launch_description():
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()],
                              OpaqueFunction(function=setup)])
