#!/bin/bash

QUIET=false
if [ "$1" == "--quiet" ] || [ "$1" == "--silent" ]; then
    QUIET=true
fi

__IFR_ROS2_CURRENT_DIR="$(builtin cd "$(dirname "${BASH_SOURCE[0]}")" > /dev/null && pwd)"
__IFR_ROS2_try_source() {
    local_setup_path="$1"
    if [ -f "${local_setup_path}" ]; then
        if [ "$QUIET" = false ]; then
            echo "Sourcing: ${local_setup_path}"
        fi
        source "${local_setup_path}"
    else
        # echo "${local_setup_path} does not exist, skipping..."
        :
    fi
}
__IFR_ROS2_try_source /opt/ros/foxy/setup.bash
__IFR_ROS2_try_source "${__IFR_ROS2_CURRENT_DIR}/ws-sentry-lib/install/local_setup.bash"
__IFR_ROS2_try_source "${__IFR_ROS2_CURRENT_DIR}/ws-zed/install/local_setup.bash"
__IFR_ROS2_try_source "${__IFR_ROS2_CURRENT_DIR}/ws-cv/install/local_setup.bash"
__IFR_ROS2_try_source "${__IFR_ROS2_CURRENT_DIR}/ws-rc/install/local_setup.bash"
__IFR_ROS2_try_source "${__IFR_ROS2_CURRENT_DIR}/ws-rm/install/local_setup.bash"
if [ "$QUIET" = false ]; then
    echo "sourced: ${BASH_SOURCE}"
fi

unset -f __IFR_ROS2_try_source
unset __IFR_ROS2_CURRENT_DIR