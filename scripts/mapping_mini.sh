#!/usr/bin/env bash
# Start the first workflow step: map the Gazebo factory world with native MID-360 and better_fastlio2.

# ROS 2 setup scripts intentionally read optional, unset environment variables.
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD_FILE="$PROJECT_DIR/src/simulation/gazebo/worlds/factory/factory1.world"

if [[ ! -f "$PROJECT_DIR/install/setup.bash" ]]; then
  echo "Workspace is not built. Run: colcon build --symlink-install" >&2
  exit 1
fi
if [[ ! -f "$WORLD_FILE" ]]; then
  echo "World file not found: $WORLD_FILE" >&2
  exit 1
fi

cd "$PROJECT_DIR"
source /opt/ros/humble/setup.bash
source "$PROJECT_DIR/install/setup.bash"

echo "Starting factory1.world mapping with better_fastlio2..."
echo "Session files will be written to: $PROJECT_DIR/maps/YYYYMMDD_HHMMSS/"

# Default to the factory world; an explicit world:=... argument still wins.
launch_args=("$@")
has_world=false
for arg in "$@"; do
  if [[ "$arg" == world:=* ]]; then
    has_world=true
    break
  fi
done
if [[ "$has_world" == false ]]; then
  launch_args+=("world:=$WORLD_FILE")
fi

# Place the whole launch tree in its own process group.  Gazebo, RViz and the
# included launch files otherwise outlive the parent `ros2 launch` process.
setsid ros2 launch robot_bringup mapping.launch.py "${launch_args[@]}" &
MAPPING_PID=$!

cleanup() {
  trap - EXIT INT TERM
  # Let launch stop its nodes first; signalling every node simultaneously can
  # interrupt their cleanup twice. Reap any remaining members of our session.
  kill -INT "$MAPPING_PID" 2>/dev/null || true
  for _ in {1..100}; do
    kill -0 -- "-$MAPPING_PID" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 -- "-$MAPPING_PID" 2>/dev/null; then
    kill -TERM -- "-$MAPPING_PID" 2>/dev/null || true
    for _ in {1..30}; do
      kill -0 -- "-$MAPPING_PID" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL -- "-$MAPPING_PID" 2>/dev/null || true
  fi
  wait "$MAPPING_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "Waiting for FAST-LIO IMU initialization and the first mapped scan..."
if ! timeout 60 ros2 topic echo /Odometry nav_msgs/msg/Odometry --once --field header.frame_id; then
  echo "FAST-LIO did not become ready; inspect the launch output above." >&2
  exit 1
fi
echo "Keyboard control is active in this terminal (arrow keys; Q exits)."
ros2 run vehicle_control arrow_key_control.py
