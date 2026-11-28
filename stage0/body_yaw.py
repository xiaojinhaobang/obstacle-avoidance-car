#!/usr/bin/env python3
"""Derived yaw-rate measurement at body origin; not physical IMU mounting TF."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from body_yaw_math import project_yaw, validate_rotation


class BodyYaw(Node):
    def __init__(self):
        super().__init__('stage0_body_yaw')
        for name,value in [('input_topic',''),('output_topic',''),('source_frame',''),('target_frame',''),
                           ('rotation',[0.]*9),('unknown_axis_variance',0.),('max_age_s',.5),('max_future_s',.005)]:
            self.declare_parameter(name,value)
        self.config = {k:self.get_parameter(k).value for k in ['input_topic','output_topic','source_frame','target_frame','rotation','unknown_axis_variance','max_age_s','max_future_s']}
        c = self.config
        if any(not c[k] for k in ['input_topic','output_topic','source_frame','target_frame']) or c['input_topic']==c['output_topic']:
            raise ValueError('explicit, distinct input/output and frame configuration required')
        validate_rotation(c['rotation'])
        if c['unknown_axis_variance'] <= 0 or c['max_age_s'] <= 0 or c['max_future_s'] < 0:
            raise ValueError('explicit valid covariance and freshness limits required')
        self.accepted = self.rejected = 0
        self.reasons = {}
        self.last_stamp = None
        self.enabled = False
        self.pub = self.create_publisher(Imu,c['output_topic'],10)
        self.sub = self.create_subscription(Imu,c['input_topic'],self.receive,100)

    def receive(self,msg):
        if not self.enabled:
            return
        c = self.config
        try:
            if msg.header.frame_id != c['source_frame']:
                raise ValueError('SOURCE_FRAME_MISMATCH')
            ns = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if ns <= 0 or (self.last_stamp is not None and ns <= self.last_stamp):
                raise ValueError('INVALID_OR_NONINCREASING_STAMP')
            age = (self.get_clock().now().nanoseconds-ns)*1e-9
            if not -c['max_future_s'] <= age <= c['max_age_s']:
                raise ValueError('STALE_OR_FUTURE_STAMP')
            z,cov = project_yaw([msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
                                list(msg.angular_velocity_covariance),c['rotation'],c['unknown_axis_variance'])
            out = Imu()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = c['target_frame']
            out.angular_velocity.z = z
            out.angular_velocity_covariance = cov
            out.orientation.w = 1.
            out.orientation_covariance[0] = -1.
            out.linear_acceleration_covariance[0] = -1.
            self.pub.publish(out)
            self.last_stamp = ns
            self.accepted += 1
        except ValueError as e:
            reason = str(e)
            self.rejected += 1
            self.reasons[reason] = self.reasons.get(reason,0)+1


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--seconds',type=float,default=30)
    p.add_argument('--report',required=True)
    args,ros_args=p.parse_known_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        raise ValueError('bounded positive capture duration required')
    rclpy.init(args=ros_args)
    n=BodyYaw()
    try:
        # Discover duplicate owners before accepting any input samples.
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
        others=[e for e in n.get_publishers_info_by_topic(n.config['output_topic']) if e.node_name != n.get_name() or e.node_namespace != n.get_namespace()]
        if others or n.count_publishers(n.config['output_topic']) != 1:
            raise RuntimeError('duplicate output publisher; refusing ownership conflict')
        n.enabled = True
        n.get_logger().info('BODY_YAW_READY: ownership checked; awaiting raw IMU')
        end=time.monotonic()+args.seconds
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
    finally:
        Path(args.report).write_text(json.dumps({'accepted':n.accepted,'rejected':n.rejected,'reasons':n.reasons,
                    'config':n.config,'physical_imu_tf_published':False,'motor_commands_sent':False},indent=2))
        n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
