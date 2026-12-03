# CS485 Multi-TIAGo Patrol Project

This repository contains the team's custom two-TIAGo patrol launch files, Gazebo world, Nav2 configuration, and waypoint script. It uses ROS 2 Humble and PAL Robotics' public TIAGo simulation Docker image so classmates do not have to install the PAL simulation stack directly on their computers.

## Host requirements

- Linux with Docker Engine and the Docker Compose plugin (`docker compose`).
- A graphical X11 session for Gazebo and RViz. The included Compose file forwards the display socket and runtime directory using PAL's documented Linux setup.
- Internet access for the first image download. The image is large; later starts use the cached copy.

The PAL public image includes PAL's public simulation packages. It does not include proprietary robot-only resources. This project is for public simulation.

## First-time setup

1. Clone the class repository and enter its root directory (the directory containing `compose.yaml`):

   ```bash
   git clone https://github.com/bebervanzo/cs485-robot-project.git
   cd cs485-robot-project
   ```

   If you already cloned it, `cd` to that existing directory instead.

2. Confirm Docker Compose and the host display variables are available:

   ```bash
   docker compose version
   echo "$DISPLAY"
   echo "$XDG_RUNTIME_DIR"
   ```

   On Ubuntu, `DISPLAY` and `XDG_RUNTIME_DIR` are normally set in a logged-in desktop session. If either is blank, start a terminal inside the graphical desktop session.

3. Download the PAL ROS 2 Humble simulation image:

   ```bash
   docker compose pull
   ```

## Run the project

Start an interactive container with the repository mounted into it:

```bash
docker compose run --rm tiago
```

You are now at a shell inside the container. Source ROS 2 Humble and check that the main PAL packages are present:

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix tiago_gazebo
ros2 pkg prefix pmb2_2dnav
ros2 pkg prefix tiago_description
```

Each `ros2 pkg prefix` command should print an installed package path. If one reports that the package was not found, stop and check that you pulled the PAL public simulation image successfully.

Launch the two-robot patrol demo:

```bash
ros2 launch /workspace/project/multi_tiago_patrol.launch.py
```

Gazebo and RViz should open. Keep this terminal open while the simulation runs. Press `Ctrl+C` to stop the launch, then type `exit` to leave the container. The generated `multi_tiago_nav.yaml` file is written beside the launch files on the host because the project directory is mounted into the container.

## Start another ROS command

Open a second host terminal in the repository directory and run another container shell:

```bash
docker compose run --rm tiago
```

Then source ROS in that shell before using ROS commands:

```bash
source /opt/ros/humble/setup.bash
ros2 topic list
```

## Stop and clean up

The launch stops when you press `Ctrl+C`. Exit each shell with `exit`. The container is temporary and removed automatically by `--rm`; the pulled PAL image remains cached on the computer.

## If Gazebo or RViz does not open

- Run these on the host (outside Docker) and retry: `echo "$DISPLAY"` and `echo "$XDG_RUNTIME_DIR"`. Both need to print a value.
- Make sure you are running Docker from a Linux desktop session, not a text-only SSH session.
- If the terminal reports an X11 permission error, use your Linux desktop's normal local X11 authorization method. Do not use `xhost +` because it opens the display to all local clients.
- Check that the computer can run Gazebo/RViz graphics. A container shares the host's graphics hardware; Docker does not provide a graphics card.

## What is in this repository

- `multi_tiago_patrol.launch.py` starts the simulation and one patrol process per robot.
- `multi_tiago.launch.py` configures the two namespaced robots, controllers, Nav2, SLAM, and RViz.
- `sparse_indoor_rooms.world` is the Gazebo world.
- `valid_waypoints.csv` provides the patrol coordinates.
- `patrol_demo.py` drives each robot's Nav2 patrol.
- `compose.yaml` provides the PAL ROS 2 Humble container and mounts the repository into it.
