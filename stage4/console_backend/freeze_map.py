#!/usr/bin/env python3
"""Freeze the SLAM map and switch the console to map_server + AMCL.

Steps:
  1. read the current map->base_link pose (SLAM frame);
  2. save the SLAM map to NAME.yaml/.pgm via /slam_toolbox/save_map;
  3. write AMCL/map_server params with set_initial_pose = captured pose;
  4. stop slam_toolbox and map_pose_relay;
  5. start nav2_bringup localization_launch.py (map_server + AMCL), autostart.

After this the map no longer changes; dynamic obstacles only enter the costmaps.
"""
import argparse
import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from slam_toolbox.srv import SaveMap
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='/home/sunrise/console_stack/frozen_map')
    ap.add_argument('--out-dir', default='/home/sunrise/console_stack')
    args, _ = ap.parse_known_args()

    rclpy.init(args=[])
    node = Node('freeze_map')
    buf = Buffer()
    TransformListener(buf, node)

    pose = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buf.lookup_transform('map', 'base_link', Time())
            tr = tf.transform.translation
            pose = (tr.x, tr.y, yaw_of(tf.transform.rotation))
            break
        except Exception:
            pass
    if pose is None:
        print('FAIL: no map->base_link transform')
        return 1

    cli = node.create_client(SaveMap, '/slam_toolbox/save_map')
    if not cli.wait_for_service(timeout_sec=6.0):
        print('FAIL: /slam_toolbox/save_map not available')
        return 1
    req = SaveMap.Request()
    req.name = String()
    req.name.data = args.name
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
    ok = fut.done() and fut.result() is not None and fut.result().result == 0
    print('save_map result code:', None if not fut.done() else fut.result().result)
    if not ok:
        return 1
    time.sleep(0.5)
    yaml_path = args.name + '.yaml'
    if not os.path.exists(yaml_path):
        print('FAIL: missing ' + yaml_path)
        return 1

    # slam_toolbox saves free_thresh 0.25, which maps its unknown gray (205,
    # occupancy 0.196) to *free*. Unknown then looks navigable in the console
    # and the planner drives into never-scanned space, where AMCL loses the
    # pose. 0.10 keeps 205 as unknown (-1) while 254 stays free (0.004).
    with open(yaml_path, encoding='utf-8') as fh:
        map_yaml = fh.read()
    lines = []
    for line in map_yaml.splitlines():
        lines.append('free_thresh: 0.10' if line.startswith('free_thresh:') else line)
    with open(yaml_path, 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(lines) + '\n')
    print('map free_thresh set to 0.10')

    params = """map_server:
  ros__parameters:
    use_sim_time: false
    yaml_filename: "%s"
    topic_name: "map"
    frame_id: "map"
amcl:
  ros__parameters:
    use_sim_time: false
    global_frame_id: map
    odom_frame_id: odom
    base_frame_id: base_link
    scan_topic: /scan
    robot_model_type: nav2_amcl::DifferentialMotionModel
    laser_model_type: likelihood_field
    transform_tolerance: 0.2
    # 0.0/0.0 re-estimated on every scan even when parked; on this sparse
    # single-viewpoint map that random-walked the pose (yaw var ~4.5 rad^2).
    update_min_d: 0.05
    update_min_a: 0.10
    save_pose_rate: 0.5
    tf_broadcast: true
    set_initial_pose: true
    initial_pose:
      x: %.4f
      y: %.4f
      z: 0.0
      yaw: %.4f
""" % (yaml_path, pose[0], pose[1], pose[2])
    params_path = os.path.join(args.out_dir, 'frozen_amcl_params.yaml')
    with open(params_path, 'w', encoding='utf-8') as fh:
        fh.write(params)

    # Stop live mapping and the map->base_link relay. AMCL publishes
    # /amcl_pose itself, so the relay is redundant after the freeze and was
    # measured at ~28% CPU (full TF listener in Python).
    for pat in ('async_slam_toolbox_node', 'online_async_launch.py',
                'map_pose_relay.py'):
        subprocess.run(['pkill', '-TERM', '-f', pat])
    time.sleep(2.0)

    # Keep the 1 Hz /map_live stream for the browser.
    if subprocess.run(['pgrep', '-f', 'map_vis_relay.py'], capture_output=True).returncode != 0:
        env = os.environ.copy()
        env.setdefault('ROS_DOMAIN_ID', '221')
        env.setdefault('ROS_LOCALHOST_ONLY', '1')
        env.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')
        subprocess.Popen(
            ['setsid', 'bash', '-c',
             'source /opt/ros/humble/setup.bash && exec python3 '
             '/home/sunrise/console_stack/map_vis_relay.py'],
            stdout=open(os.path.join(args.out_dir, 'map_vis.log'), 'w'),
            stderr=subprocess.STDOUT, start_new_session=True, env=env)

    env = os.environ.copy()
    env.setdefault('ROS_DOMAIN_ID', '221')
    env.setdefault('ROS_LOCALHOST_ONLY', '1')
    env.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')
    cmd = ('source /opt/ros/humble/setup.bash && exec ros2 launch '
           'nav2_bringup localization_launch.py '
           'map:=%s params_file:=%s use_sim_time:=false autostart:=true'
           % (yaml_path, params_path))
    log = open(os.path.join(args.out_dir, 'localization.log'), 'w')
    subprocess.Popen(['setsid', 'bash', '-c', cmd], stdout=log,
                     stderr=subprocess.STDOUT, start_new_session=True, env=env)
    print('FROZEN pose=(%.3f, %.3f, %.3f) map=%s' % (pose[0], pose[1], pose[2], yaml_path))

    # The localization lifecycle occasionally misses the activation response
    # under load; verify/activate map_server and amcl, then wait for the map TF.
    from lifecycle_msgs.srv import ChangeState, GetState

    def _state(name):
        c = node.create_client(GetState, name + '/get_state')
        if not c.wait_for_service(timeout_sec=3.0):
            return None
        f = c.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, f, timeout_sec=3.0)
        return f.result().current_state.id if f.done() else None

    def _change(name, tid):
        c = node.create_client(ChangeState, name + '/change_state')
        if not c.wait_for_service(timeout_sec=3.0):
            return False
        req = ChangeState.Request()
        req.transition.id = tid
        f = c.call_async(req)
        rclpy.spin_until_future_complete(node, f, timeout_sec=8.0)
        return bool(f.done() and f.result().success)

    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        all_active = True
        for nm in ('/map_server', '/amcl'):
            sid = _state(nm)
            if sid == 3:
                continue
            all_active = False
            if sid == 1:
                _change(nm, 1)
                sid = _state(nm)
            if sid == 2:
                _change(nm, 3)
        if all_active:
            break
        time.sleep(1.0)
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 10.0:
        try:
            buf.lookup_transform('map', 'base_link', Time())
            break
        except Exception:
            rclpy.spin_once(node, timeout_sec=0.2)
    print('localization states:', _state('/map_server'), _state('/amcl'))

    # Start Nav2 on the frozen map + AMCL localization.
    nav_cmd = ('source /opt/ros/humble/setup.bash && exec ros2 launch '
               '/home/sunrise/console_stack/nav2_console.launch.py')
    nav_log = open(os.path.join(args.out_dir, 'nav_after_freeze.log'), 'w')
    subprocess.Popen(['setsid', 'bash', '-c', nav_cmd], stdout=nav_log,
                     stderr=subprocess.STDOUT, start_new_session=True, env=env)
    print('NAV_STARTED')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
