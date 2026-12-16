#!/usr/bin/env bash

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

for setup in \
    "$ROS_SETUP" \
    "$ARDU_WS/install/setup.bash" \
    "$ROOT/install/setup.bash"
do
    if [ ! -f "$setup" ]; then
        echo "Missing setup file: $setup"
        exit 1
    fi

    source "$setup" || exit 1
done

export GZ_VERSION=harmonic

RESOURCES="$ARDU_WS/install/ardupilot_gazebo/share"
RESOURCES="$RESOURCES:$ARDU_WS/install/ardupilot_sitl_models/share"

export GZ_SIM_RESOURCE_PATH="$RESOURCES${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export SDF_PATH="$RESOURCES${SDF_PATH:+:$SDF_PATH}"
export ROS_PACKAGE_PATH="$RESOURCES${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"

cd "$ROOT" || exit 1

exec python3 scripts/run_course.py "$@"
