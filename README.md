# README.md

This is a placeholder! Wow!

current lauch instructions(this assumes you are running it in the folder called tiago_public_ws with all the files in the repo)
killall -9 gazebo & killall -9 gzserver & killall -9 gzclient

cd ~/tiago_public_ws

env -i HOME="$HOME" USER="$USER" \
PATH=/usr/bin:/bin:/usr/sbin:/sbin \
DISPLAY="${DISPLAY:-}" \
XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
bash --noprofile --norc <<'BASH'

source /opt/ros/humble/setup.bash
source "$HOME/tiago_public_ws/install/setup.bash"

ros2 launch "$HOME/tiago_public_ws/multi_tiago_patrol.launch.py" \
> "$HOME/tiago_patrol_launch.log" 2>&1

BASH
