#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo '--- static TF laser_link -> base_link'
timeout 6 ros2 run tf2_ros tf2_echo base_link laser_link 2>/dev/null | grep -m2 -E 'Translation|Rotation'
echo '--- scan header'
timeout 8 ros2 topic echo /scan --once --field header 2>/dev/null
timeout 8 ros2 topic echo /scan --once --field range_max 2>/dev/null
echo '--- scan rate'
timeout 6 ros2 topic hz /scan 2>/dev/null | grep -m1 'average rate'
echo '--- lidar service'
systemctl is-active ros-lidar-observer.service
systemctl show ros-lidar-observer.service -p ActiveEnterTimestamp --value
echo '--- eth0 lidar address'
ip -4 addr show eth0 | grep inet
echo '--- log evidence'
for f in /home/sunrise/console-run-*/slam.log /home/sunrise/console_stack/nav_restart.log /home/sunrise/console_stack/nav_after_freeze.log; do
  [ -f "$f" ] || continue
  n=$(grep -c "laser_link" "$f" 2>/dev/null)
  ext=$(grep -c -i "extrapolation" "$f" 2>/dev/null)
  printf '%s  laser_link_lines=%s extrapolation=%s\n' "$(basename "$(dirname "$f")")/$(basename "$f")" "$n" "$ext"
done
echo '--- any transform errors in current nav log'
grep -i -E 'extrapolation|TF_OLD_DATA|Lookup would require|Invalid frame|does not exist' /home/sunrise/console_stack/nav_restart.log 2>/dev/null | tail -5 || echo '(none)'
echo '--- scan frame vs tf frame ids'
timeout 6 ros2 topic echo /scan --once --field header.frame_id 2>/dev/null
