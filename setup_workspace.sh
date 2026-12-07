#!/usr/bin/env bash
# Create (or rebuild) the colcon workspace for the car-drone simulation.
#   bash setup_workspace.sh            -> ~/car_drone_ws
#   bash setup_workspace.sh /some/ws   -> custom place
# Use this when the repo is on a Windows drive (building on /mnt/... is slow). The package source stays
# in src/car_drone_sim; the workspace only holds a link to it.
set -eo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="${1:-$HOME/car_drone_ws}"

source /opt/ros/jazzy/setup.bash
mkdir -p "$WS/src"
ln -sfn "$HERE/src/car_drone_sim" "$WS/src/car_drone_sim"
cd "$WS"
colcon build --symlink-install
echo
echo "Built $WS. In every new terminal:"
echo "  source $WS/install/setup.bash"
echo "Then:"
echo "  ros2 launch car_drone_sim sim.launch.py world:=apartment"
