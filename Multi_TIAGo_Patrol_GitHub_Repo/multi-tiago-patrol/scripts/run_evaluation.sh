#!/usr/bin/env bash
# Usage: ./scripts/run_evaluation.sh baseline|method [seed]
# Source your Humble workspace first.
set -euo pipefail
mode="${1:-}"
seed="${2:-42}"
case "$mode" in
  baseline) robots=1 ;;
  method) robots=2 ;;
  *) echo "Usage: $0 baseline|method [nonnegative integer seed]" >&2; exit 2 ;;
esac
[[ "$seed" =~ ^[0-9]+$ ]] || { echo "Seed must be a nonnegative integer" >&2; exit 2; }
[[ "${ROS_DISTRO:-}" == humble ]] || { echo "Source ROS 2 Humble and your workspace first" >&2; exit 2; }
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11365}"
folder="$(mktemp -d "$HOME/tiago_results_run_${mode}_${seed}_XXXXXX")"
echo "Writing results to $folder"
ros2 launch tiago_patrol multi_tiago_patrol.launch.py \
    robots:="$robots" localization:=amcl gui:=False rviz:=False \
    seed:="$seed" results_dir:="$folder" shutdown_on_finish:=True \
    2>&1 | tee "$folder/launch.log"
shopt -s nullglob
files=("$folder"/tiago*.csv)
if (( ${#files[@]} != robots )); then
  echo "Incomplete run: expected $robots robot CSV files in $folder" >&2
  exit 1
fi
finished="$(grep -c 'PATROL FINISHED' "$folder/launch.log" || true)"
if (( finished != robots )); then
  echo "Incomplete run: inspect failures in $folder/launch.log" >&2
  exit 1
fi
ros2 run tiago_patrol summarize_results "${files[@]}" --tolerance 0.50 --output "$folder/summary.csv"
echo "Done. Review all attempts, including failures: $folder"
