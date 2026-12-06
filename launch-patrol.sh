#!/usr/bin/env bash

# Do not use nounset (-u) while sourcing ROS setup files.
set -eo pipefail

: "${HOST_TIAGO_WS:?HOST_TIAGO_WS must point to the host tiago_public_ws bind mount}"

OVERLAY_SETUP="${HOST_TIAGO_WS}/install/setup.bash"

if [[ ! -f "$OVERLAY_SETUP" ]]; then
    echo "ERROR: workspace overlay not found: $OVERLAY_SETUP" >&2
    exit 2
fi

echo "Loading ROS 2 Humble..."
source /opt/ros/humble/setup.bash

echo "Loading TIAGO workspace overlay..."
source "$OVERLAY_SETUP"

echo "ROS_DISTRO=$ROS_DISTRO"
echo "Launching multi-TIAGO patrol..."

exec ros2 launch /workspace/project/multi_tiago_patrol.launch.py "$@"
