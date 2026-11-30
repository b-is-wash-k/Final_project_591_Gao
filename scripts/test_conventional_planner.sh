#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd "$SCRIPT_DIR/.." && pwd)
WORKSPACE_ROOT=$(cd "$REPO_ROOT/../.." && pwd)
REPO_REL=$(realpath --relative-to="$WORKSPACE_ROOT" "$REPO_ROOT")
ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS 2 setup file not found: $ROS_SETUP" >&2
  exit 1
fi

cd "$WORKSPACE_ROOT"
source "$ROS_SETUP"
colcon build --base-paths "$REPO_REL" --packages-select conventional_planner
source install/setup.bash
colcon test --base-paths "$REPO_REL" --packages-select conventional_planner \
  --event-handlers console_direct+
colcon test-result --verbose