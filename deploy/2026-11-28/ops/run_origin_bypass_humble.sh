#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=167 ROS_LOCALHOST_ONLY=1
test -x /opt/ros/humble/lib/nav2_controller/controller_server
/usr/bin/python3 -c 'import numpy, rclpy, nav2_msgs.action'
result_dir=$(mktemp -d "$PWD/origin-bypass-result.XXXXXX")
echo "Result directory: $result_dir"
export ROS_LOG_DIR="$result_dir/ros"

/usr/bin/python3 -B check_bypass_tracking.py --finish --legacy-velocity-limits \
  --recorded-map origin-board-tracking-map.npz controller-finish-heading.yaml \
  origin-board-plan.json "$result_dir/limited-tracking.json"

/usr/bin/python3 - "$result_dir/limited-tracking.json" <<'PY'
import json
import sys

with open(sys.argv[1]) as report:
    data = json.load(report)
keys = ('status', 'map_nonfree_clearance_lower_bound_m', 'map_board_clearance_lower_bound_m',
        'goal_position_error_m', 'goal_yaw_error_rad', 'peak_applied_linear_m_s',
        'peak_applied_angular_rad_s', 'clipped_command_count', 'post_zero_observation_s')
print(json.dumps({key: data[key] for key in keys}, indent=2))
passed = (data['status'] == 4 and data['map_nonfree_clearance_lower_bound_m'] > 0
          and data['map_board_clearance_lower_bound_m'] > 0
          and data['goal_position_error_m'] <= 0.035 and data['goal_yaw_error_rad'] <= 0.30
          and data['peak_applied_linear_m_s'] <= 0.10 and data['peak_applied_angular_rad_s'] <= 0.35
          and data['post_zero_observation_s'] >= 1)
sys.exit(0 if passed else 1)
PY
