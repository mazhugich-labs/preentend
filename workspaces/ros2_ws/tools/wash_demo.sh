#!/usr/bin/env bash
set -eo pipefail

cd /ros2_ws
source /opt/ros/jazzy/setup.bash
if [[ ! -x install/preentend_wash/lib/preentend_wash/rinse_session ||
      ! -f install/preentend_wash/share/preentend_wash/launch/wash_scan.launch.py ||
      ! -x install/preentend_scan/lib/preentend_scan/scan_console.py ]]; then
    colcon build --symlink-install --packages-up-to preentend_wash
fi
source install/setup.bash

exec python3 tools/wash_demo.py "$@"
