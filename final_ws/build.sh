#!/usr/bin/env bash
set -eo pipefail
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is required at /opt/ros/jazzy." >&2; exit 1
fi
source /opt/ros/jazzy/setup.bash
export PKG_CONFIG_PATH="$(find /opt/ros/jazzy/opt -type d -name pkgconfig | paste -sd: -):${PKG_CONFIG_PATH:-}"
for cmd in colcon pkg-config cmake g++ gz; do
    command -v "$cmd" >/dev/null || { echo "Missing command: $cmd"; exit 1; }
done
if ! pkg-config --exists gz-transport13 gz-msgs10; then
    echo "Gazebo Harmonic development packages not found. Check Jazzy vendor packages."
    echo "Suggested: sudo apt install ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor"
    exit 1
fi
cd "$BASE"
g++ -std=c++17 -O2 -I src/formation_final/include test_control.cpp -o /tmp/formation_math_test_$$
/tmp/formation_math_test_$$
rm -f /tmp/formation_math_test_$$
colcon build --packages-select formation_final --event-handlers console_direct+
echo "Build finished. Run: bash \"$BASE/run_demo.sh\""
