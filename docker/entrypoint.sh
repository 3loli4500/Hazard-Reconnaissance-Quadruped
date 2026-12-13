#!/usr/bin/env bash
# Run a command with ROS 2 and the HRQ packages set up.
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
