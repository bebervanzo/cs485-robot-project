# Multi-TIAGo Patrol

## Project overview

We implemented a multi-robot waypoint navigation system using two TIAGo robots in a shared Gazebo environment. Each robot is given a set of valid waypoints and randomizes the order it visits them. ROS 2 and Nav2 handle navigation, and the robots use a prebuilt occupancy map and localization to plan paths and avoid obstacles. Our research question is how multiple TIAGo robots can be simulated and coordinated to patrol a virtual space. We measure the time it takes the robots to reach their destinations in simulation. The robots do not communicate their waypoint assignments with each other; a separate scheduler was not integrated into the final simulation.

## System diagram

![Multi-TIAGo architecture for randomized waypoint patrols](docs/system_architecture.png)

*Figure 1. Same system architecture as in the paper.*

Both robots have their own namespace (`/tiago1`, `/tiago2`), TF topics, controllers, laser scans, and navigation servers. `patrol_demo` sends `NavigateToPose` actions to Nav2. `velocity_guard` checks `cmd_vel`, `scan_raw`, the local costmap and TF before forwarding movement commands to `mobile_base_controller/cmd_vel_unstamped`. The Gazebo `ground_truth_odom` topic provides positions for evaluation. All robot-specific names are relative to the robot's namespace.

## Requirements

| Component | Version / dependency |
| --- | --- |
| Operating system | Ubuntu 22.04 LTS (Jammy) |
| ROS 2 | **Humble** (the version used for our recorded results) |
| Gazebo | **Gazebo Classic 11** |
| Robot | PAL Robotics public TIAGo simulation, Humble branches; PMB2 base and no arm |
| Navigation | Nav2, AMCL, DWB, Nav2 Simple Commander; regulated pure pursuit for the optional v10-style mode |
| Control | ros2_control, controller_manager, gazebo_ros2_control |
| Other | Python 3, PyYAML, colcon, rosdep, vcstool; RViz2 optional |

**ROS 2 Jazzy requirement:** the assignment requests Jazzy, but our evaluated system was implemented in Humble with Gazebo Classic. Gazebo Classic and `gazebo_ros2_control` were not released for Jazzy/Ubuntu 24.04. The package has a conventional ament_python build layout, with Classic-only dependencies conditional on Humble; this does **not** make its simulation run on Jazzy. We have not verified a clean Jazzy colcon build or ported the robot/plugins to Gazebo Harmonic. Our current runtime supports Humble only. A Jazzy port needs modern Gazebo, `ros_gz`, `gz_ros2_control`, a compatible TIAGo model/world-pose plugin, and Nav2/controller configuration updates followed by a new runtime test.

References for setup: [PAL Robotics TIAGo simulation](https://github.com/pal-robotics/tiago_simulation), [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), [Classic control compatibility](https://control.ros.org/humble/doc/gazebo_ros2_control/doc/index.html), [Jazzy modern Gazebo control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html).

## Build and run

### A. Fresh Ubuntu 22.04 / ROS 2 Humble workspace

Install ROS 2 Humble Desktop from the linked ROS installation guide first. Then open a terminal in Bash that has not sourced another ROS distribution.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git python3-vcstool python3-rosdep python3-colcon-common-extensions \
  python3-yaml python3-pytest ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-simple-commander ros-humble-nav2-regulated-pure-pursuit-controller \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-controllers

mkdir -p ~/tiago_patrol_ws/src
cd ~/tiago_patrol_ws

# Clone the team's GitHub repository (paste its HTTPS clone URL when prompted).
read -rp 'GitHub clone URL: ' REPO_URL
git clone "$REPO_URL" src/tiago_patrol

# Import the public PAL Robotics dependencies.
vcs import --input https://raw.githubusercontent.com/pal-robotics/tiago_tutorials/humble-devel/tiago_public.repos src

# Initialize rosdep once per machine, then update and install dependencies.
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y

colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix tiago_patrol
```

If you received the ZIP instead of a GitHub URL, extract it and copy the whole `multi-tiago-patrol` folder into `~/tiago_patrol_ws/src/tiago_patrol` in place of the clone command. Do not add another package with the same name.

The PAL manifest points at upstream version branches, not the exact original machine's checkout; upstream can change. The exact upstream revisions used on the original machine were not included in the source archive. The installed PAL revisions can be recorded with `vcs export --exact ~/tiago_public_ws/src > pal_dependencies.repos` (retain only PAL dependencies).

### B. If you already have the original working TIAGo workspace

This is the quicker option for the machine used in development. Clone (or extract the ZIP) into its `src/` directory, leaving the original launch files and PAL packages untouched.

```bash
source /opt/ros/humble/setup.bash
cd ~/tiago_public_ws
# If the repo is not already in src/tiago_patrol:
read -rp 'GitHub clone URL: ' REPO_URL
git clone "$REPO_URL" src/tiago_patrol
source install/local_setup.bash
colcon build --symlink-install --packages-select tiago_patrol
source install/setup.bash
```

For both paths, open a new terminal and source the corresponding workspace. Do not run a second copy of the simulation in the same ROS domain/Gazebo master.

```bash
source /opt/ros/humble/setup.bash
# Fresh workspace; substitute ~/tiago_public_ws for the existing workspace.
source ~/tiago_patrol_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export GAZEBO_MASTER_URI=http://127.0.0.1:11365
ros2 launch tiago_patrol multi_tiago_patrol.launch.py gui:=True rviz:=False
```

The default launches two robots using AMCL and randomized waypoint routes. Each robot independently shuffles its assigned destinations each time it starts; the default seed of -1 uses a new random order, while an explicit seed reproduces an order for evaluation. Gazebo opens; RViz is off to reduce CPU/GPU load. Use `rviz:=True` for visualization or `gui:=False rviz:=False` for evaluation. Use `seed:=42` for a repeatable waypoint order (not a guarantee of repeatable physics). Ctrl+C stops the simulation. You can inspect all launch options:

```bash
ros2 launch tiago_patrol multi_tiago_patrol.launch.py --show-args
```

### Optional v10-style simulation mode

```bash
ros2 launch tiago_patrol multi_tiago_patrol.launch.py gui:=True rviz:=False localization:=ground_truth
```

This uses Gazebo pose for `map → odom` and the later regulated pure-pursuit parameters, rather than AMCL/DWB. It is **not** the method used for the figures in the paper; ground truth is no longer independent of localization. It is simulation-only and is not guaranteed to complete every waypoint.

### Where the files are

- `launch/multi_tiago.launch.py`: world, robot spawn, controllers, namespaced navigation, velocity guard.
- `launch/multi_tiago_patrol.launch.py`: launches the simulation and patrols.
- `config/multi_tiago_nav.yaml`: paper's AMCL and DWB navigation configuration.
- `config/multi_tiago_nav_v10.yaml`: optional later regulated pure-pursuit configuration.
- `config/valid_waypoints.csv`: seven validated destinations in map/world coordinates.
- `maps/`, `worlds/`: occupancy grid and corresponding Gazebo Classic world.
- `tiago_patrol/nav_startup.py`: lifecycle startup.
- `tiago_patrol/patrol_demo.py`, `routes.py`: ordering, goals, arrival verification, retry and CSV logging.
- `tiago_patrol/velocity_guard.py`: simulated motion checks; not a certified safety system.
- `tiago_patrol/ground_truth_localizer.py`: optional v10-style localization.

### Troubleshooting

First check that the ROS CLI can start and the required packages have been installed:

```bash
echo "$ROS_DISTRO"
ros2 --help
ros2 pkg prefix tiago_description
ros2 pkg prefix launch_pal
ros2 pkg prefix tiago_patrol
gzserver --version
```

While running, use another terminal with the same ROS setup and domain:

```bash
export ROS_DOMAIN_ID=42
ros2 topic echo /clock --once
ros2 control list_controllers -c /tiago1/controller_manager
ros2 control list_controllers -c /tiago2/controller_manager
ros2 lifecycle get /tiago1/controller_server
ros2 lifecycle get /tiago2/controller_server
ros2 topic hz /tiago1/scan_raw
# Ctrl+C after observing several messages; then repeat for Tiago2.
ros2 topic hz /tiago2/scan_raw
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -r /tf:=/tiago1/tf -r /tf_static:=/tiago1/tf_static -p use_sim_time:=true
# Ctrl+C, then repeat for Tiago2.
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -r /tf:=/tiago2/tf -r /tf_static:=/tiago2/tf_static -p use_sim_time:=true
```

The mobile base and joint-state controllers should be active and the transforms should update. A missing odom frame indicates a base/controller/TF problem; a missing map frame indicates a localization/map startup problem. `Velocity held` means the guard has stopped motion; inspect the reason rather than bypassing it. If a ROS import reports an undefined spdlog symbol, check for conflicting workspace or user-installed libraries in `LD_LIBRARY_PATH` and start from a clean Humble shell. Do not mix Humble and Jazzy overlays.

## Evaluation

### Reproduce the paper's table (no ROS required)

The small original CSV files are included in `evaluation/data/`. They are from one integrated AMCL simulation run, not multiple independent trials. From the repository root:

```bash
python3 -m tiago_patrol.summarize_results evaluation/data/*.csv
python3 -m unittest discover -s tests -v
```

The analysis uses Gazebo simulation time and the Euclidean distance from the final ground-truth position to the goal. Attempts with error at most 0.50 m enter the travel-time mean and sample standard deviation. The live AMCL verification threshold was 0.35 m (estimated pose within 0.30 m); the paper uses a retrospective 0.50 m threshold. Retries are attempts, not independent runs. The 14 input rows include unsuccessful attempts, which are retained in the raw CSV and reported separately by the analysis script.

| Robot | Waypoint reach time (s), mean ± SD |
| --- | ---: |
| TIAGo 1 | 23.68 ± 0.11 |
| TIAGo 2 | 61.22 ± 42.04 |
| Combined | 51.83 ± 39.55 |

Eight attempts finished within 0.50 m and six did not. This is the travel time of completed attempts, not mean time including timeouts and not overall patrol completion time. The dynamic scheduler and the single-robot baseline were not evaluated in the paper.

### Run the method and the single-robot baseline

The following commands are **new comparison modes**, not additional historical results. Both use the same world, seven waypoints, AMCL, navigation and guard settings, per-attempt time limit of 180 simulated seconds and at most three attempts per waypoint. The single-robot baseline visits all seven points. The dual-robot method uses the original three/four-point split and independently randomizes each robot's route.

After sourcing the Humble workspace, run from the project repository root (e.g. `cd ~/tiago_patrol_ws/src/tiago_patrol`). The script launches Gazebo headless, sets a unique results directory, waits for patrol processes, then summarizes the recorded attempts.

```bash
./scripts/run_evaluation.sh baseline 42
./scripts/run_evaluation.sh method 42
```

For three new independent runs of each configuration (time permitting):

```bash
for seed in 42 43 44; do
  ./scripts/run_evaluation.sh baseline "$seed"
  ./scripts/run_evaluation.sh method "$seed"
done
```

Start each run from a fresh Gazebo process and use the same machine/configuration. Keep the raw logs for unsuccessful and incomplete runs. Compare mean ± sample SD of waypoint reach times and count failed attempts for each run; do not pool all attempts and call them independent simulations. Record any incomplete run separately.

For a visual run instead:
```bash
ros2 launch tiago_patrol multi_tiago_patrol.launch.py robots:=2 gui:=True rviz:=False localization:=amcl seed:=42
```

The log shows `WAYPOINT REACHED` when arrival is verified and `PATROL FINISHED x/y verified` when retries end. Only `3/3` for TIAGo 1 and `4/4` for TIAGo 2 indicates both completed the full method patrol. A process exiting does not necessarily mean all goals were reached. CSV files are saved by default in `~/tiago_results/tiago1_YYYYMMDD_HHMMSS.csv` and `~/tiago_results/tiago2_YYYYMMDD_HHMMSS.csv`. The evaluation script saves each run in a separate directory.

### Fresh workspace verification

See [docs/fresh_workspace_test.md](docs/fresh_workspace_test.md) for the teammate's test checklist and the Jazzy packaging-only build commands. GitHub Actions includes a Jazzy package-only build job that has not run yet. The offline results and route tests pass; a full ROS/Gazebo launch and fresh Jazzy build have not been verified for this reorganized package.

## Team members and contributions

| Team member | Contribution / files |
| --- | --- |
| Tadhg Cahill | Multi-robot launch, navigation integration, simulation optimization and evaluation (`launch/`, `config/`, `tiago_patrol/nav_startup.py`, `tiago_patrol/velocity_guard.py`, `evaluation/`) |
| Emilio Orozco | Set up the virtual environment, configured remote access to the development PC, and worked on the Docker environment. The build and environment requirements are documented in `README.md`. |
| Luna Silva | Worked on ROS 2 environment setup, debugged RViz and navigation TF transformation errors, and implemented Docker integration on the ROS 2 side. Related components: `launch/`, `config/` and the environment setup documented in `README.md`. |
| Taylor BeberVanzo | Implemented randomized waypoint routing and helped debug the initial multi-TIAGo scheduling errors (`tiago_patrol/routes.py`, `tiago_patrol/patrol_demo.py`, `launch/multi_tiago_patrol.launch.py`). |

A separate task scheduling service was developed in the project but not integrated into the evaluated patrol. Its source was not present in the supplied simulation archive. The table describes the team members' work on the project, not a reconstructed commit history. The original PAL dependencies are brought in through their public upstream repositories rather than copied into this repository. See [publishing instructions](docs/publishing.md).
