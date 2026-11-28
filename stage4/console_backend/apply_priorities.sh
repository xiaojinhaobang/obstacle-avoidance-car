#!/usr/bin/env bash
# CPU priority policy for the console stack (idempotent, safe to re-run).
#
# Tier 0  real-time-ish  -10 : serial bridge (odometry/IMU source)
# Tier 1  control        -5  : EKF, bridge relay, nav_manager (safety gate)
# Tier 2  navigation      0  : AMCL(+5), planner/controller/BT, costmaps, lidar
# Tier 3  UI / housekeeping +10/+15 : rosbridge, relays, desktop services
set_nice() {
  local pat="$1" want="$2" pid cur
  for pid in $(pgrep -f "$pat" 2>/dev/null); do
    [ "$pid" = "$$" ] && continue
    cur=$(ps -o ni= -p "$pid" 2>/dev/null | tr -d ' ')
    [ -z "$cur" ] && continue
    [ "$cur" = "$want" ] && continue
    if [ "$want" -lt 0 ]; then
      sudo -n renice -n "$want" -p "$pid" >/dev/null 2>&1 || continue
    else
      renice -n "$want" -p "$pid" >/dev/null 2>&1 || true
    fi
  done
}

# Tier 0: serial servicing must never be starved (RX overflows corrupt frames)
set_nice 'run_bridge.py' -10

# Tier 1: control path
set_nice 'robot_localization/ekf_node' -5
set_nice 'ekf_odom_candidate.py' -5
set_nice 'console_stack/nav_manager.py' -5

# Tier 2: heavy navigation consumers yield to control but stay interactive
set_nice 'nav2_amcl/amcl' 5
set_nice 'async_slam_toolbox_node' 0

# Tier 3: UI and housekeeping
set_nice 'rosbridge_websocket' 10
set_nice 'rosapi' 10
set_nice 'map_vis_relay.py' 10
set_nice 'map_pose_relay.py' 10
set_nice 'xfce4|xfconfd|tumblerd|update-notifier|update-manager' 15
