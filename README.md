# Launch the TIAGo Patrol Simulation

## 1. On the Ubuntu host

Open a terminal and copy/paste:

```bash
cd ~/tiago_public_ws/tiago_docker_reset
docker compose run --rm tiago
```

## 2. Inside the Docker container

When the prompt changes to something like `user@...:/workspace/project$`, copy/paste:

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$HOST_TIAGO_WS/install/setup.bash"
ros2 launch /workspace/project/multi_tiago_patrol.launch.py
```

## Stop the simulation

Press `Ctrl+C` in the container terminal, then type:

```bash
exit
```
