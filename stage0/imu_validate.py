#!/usr/bin/env python3
import argparse
import json
import math
import statistics
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--facts', required=True); p.add_argument('--output', required=True)
    p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--mode', choices=['stationary', 'turn'], default='stationary')
    a, remaining = p.parse_known_args()
    if a.seconds < 30: raise ValueError('at least 30 seconds required')
    f = yaml.safe_load(Path(a.facts).read_text(encoding='utf-8-sig'))
    rclpy.init(args=remaining); n = Node('stage0_imu_validator')
    imu, odom = [], []
    def got_imu(m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        imu.append([stamp, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    def got_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        odom.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
                     m.twist.twist.angular.z, m.pose.pose.position.x, m.pose.pose.position.y, yaw])
    subs = [n.create_subscription(Imu, f['topics']['imu']['live_topic'], got_imu, 20),
            n.create_subscription(Odometry, f['topics']['odom']['live_topic'], got_odom, 20)]
    buf = Buffer(); listener = TransformListener(buf, n)
    try:
        end = time.monotonic() + a.seconds
        while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.02)
        errors, metrics = [], {}
        if len(imu) < a.seconds * f['topics']['imu']['frequency_hz'] * 0.8: errors.append('IMU_RATE_OR_DATA_MISSING')
        if len(odom) < a.seconds * f['topics']['odom']['frequency_hz'] * 0.8: errors.append('ODOM_RATE_OR_DATA_MISSING')
        if imu:
            stamps = [x[0] for x in imu]
            if any(b <= a for a, b in zip(stamps, stamps[1:])) or any(x <= 0 for x in stamps): errors.append('INVALID_IMU_STAMPS')
            gap_limit = 5/f['topics']['imu']['frequency_hz']
            if max((b-a for a,b in zip(stamps,stamps[1:])), default=0) > gap_limit: errors.append('IMU_STAMP_GAP')
            metrics['gyro_mean_deg_s'] = [math.degrees(statistics.mean(x[i] for x in imu)) for i in (1,2,3)]
            metrics['gyro_rms_deg_s'] = [math.degrees(math.sqrt(statistics.mean(x[i]**2 for x in imu))) for i in (1,2,3)]
            gravity = [statistics.mean(x[i] for x in imu) for i in (4,5,6)]
            norm = math.sqrt(sum(x*x for x in gravity)); metrics['gravity_m_s2'] = gravity
            metrics['gravity_norm_m_s2'] = norm
            metrics['gravity_sensor_z_cosine'] = gravity[2]/norm if norm else None
            if a.mode == 'stationary':
                if any(abs(x) >= 0.02 for x in metrics['gyro_mean_deg_s']): errors.append('GYRO_BIAS_EXCEEDS_0_02_DEG_S')
                if any(x >= 0.5 for x in metrics['gyro_rms_deg_s']): errors.append('GYRO_RMS_EXCEEDS_POLICY_0_5_DEG_S')
                if norm == 0 or gravity[2]/norm < math.cos(math.radians(5)): errors.append('GRAVITY_AXIS_OUTSIDE_POLICY_5_DEG')
        if a.mode == 'turn' and imu and odom:
            pairs = []
            for o in odom:
                nearest = min(imu, key=lambda m: abs(m[0]-o[0]))
                if abs(nearest[0]-o[0]) < 0.05 and abs(o[1]) > math.radians(5): pairs.append((o[1],nearest[3]))
            if len(pairs) < 20: errors.append('INSUFFICIENT_TURN_EXCITATION')
            else:
                den = sum(x*x for x,y in pairs); ratio = sum(x*y for x,y in pairs)/den
                metrics['imu_over_odom_yaw_rate_ratio'] = ratio
                if ratio <= 0: errors.append('YAW_SIGN_MISMATCH')
                elif not 0.8 <= ratio <= 1.2: errors.append('YAW_SCALE_OUTSIDE_POLICY_20_PERCENT')
        if odom and a.mode == 'stationary':
            xy_drift = max(math.hypot(x[2]-odom[0][2],x[3]-odom[0][3]) for x in odom)
            yaw_drift = max(abs(math.atan2(math.sin(x[4]-odom[0][4]),math.cos(x[4]-odom[0][4]))) for x in odom)
            metrics['odom_drift_m'] = xy_drift; metrics['odom_yaw_drift_deg'] = math.degrees(yaw_drift)
            if xy_drift > 1e-6 or yaw_drift > 1e-6: errors.append('ODOM_CHANGED_WHILE_DECLARED_STATIONARY')
            if a.seconds < 60: errors.append('STATIONARY_60S_ODOM_ACCEPTANCE_PENDING')
        try: buf.lookup_transform(f['stage0_candidate']['base_frame'], f['topics']['imu']['frame_id'], Time())
        except Exception: errors.append('IMU_TO_BASE_TF_MISSING')
        if not f['stage0_candidate']['imu_extrinsics_verified']: errors.append('IMU_FULL_AXIS_AND_EXTRINSICS_UNVERIFIED')
        if a.mode == 'stationary': errors.append('TURN_SIGN_SCALE_TEST_PENDING')
        result = {'verdict': '不可接入' if errors else '可接入', 'pass': not errors, 'mode': a.mode,
                  'seconds': a.seconds, 'metrics': metrics, 'errors': errors,
                  'threshold_provenance': {'bias_deg_s': '0.02: user acceptance', 'rms_deg_s': '0.5: explicit provisional screening policy, not sensor specification', 'gravity_tilt_deg': '5: provisional stationary screening policy', 'turn_scale_range': '[0.8,1.2]: provisional screening; not precision angle acceptance'}}
        Path(a.output).write_text(json.dumps(result,ensure_ascii=False,indent=2)); print(json.dumps(result,ensure_ascii=False))
    finally: n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
