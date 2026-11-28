"""Synthetic ROS and TF isolation test; never opens serial or motor interfaces."""
import argparse
import os
import json
import math
import signal
import subprocess
import time
from pathlib import Path
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy


def main():
    p=argparse.ArgumentParser();p.add_argument('--candidate-dir',required=True);p.add_argument('--report',required=True)
    a=p.parse_args();d=Path(a.candidate_dir);c=yaml.safe_load((d/'body_yaw.yaml').read_text())['stage0_body_yaw']['ros__parameters']
    rclpy.init();n=rclpy.create_node('stage0_body_tf_test');received=[];edges=[]
    sub=n.create_subscription(Imu,c['output_topic'],received.append,100)
    tfsub=n.create_subscription(TFMessage,'/tf_static',lambda m:edges.extend(m.transforms),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub=n.create_publisher(Imu,c['input_topic'],10)
    folder=Path(a.report).parent;folder.mkdir(exist_ok=True,parents=True)
    logs=[(folder/'body-node.log').open('w'),(folder/'body-model.log').open('w')]
    node_report=folder/'body-node-report.json'
    cmds=[['python3',str(Path(__file__).with_name('body_yaw.py')),'--seconds','6','--report',str(node_report),'--ros-args','--params-file',str(d/'body_yaw.yaml')],
          [str(Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'),'--ros-args','-r','__node:=stage0_model_publisher','--params-file',str(d/'robot_state_publisher.yaml')]]
    procs=[subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True) for cmd,log in zip(cmds,logs)]
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
    def message():
        m=Imu();ns=n.get_clock().now().nanoseconds-5000000;m.header.stamp.sec,m.header.stamp.nanosec=divmod(ns,1000000000);m.header.frame_id=c['source_frame']
        m.angular_velocity.x=1.;m.angular_velocity.y=2.;m.angular_velocity.z=-.4
        m.angular_velocity_covariance=[.1,0.,0.,0.,.2,0.,0.,0.,.3];m.orientation.w=1.;return m
    sent={}
    try:
        until=time.monotonic()+8
        while 'BODY_YAW_READY' not in (folder/'body-node.log').read_text() and time.monotonic()<until:
            spin(.05)
            assert procs[0].poll() is None,(folder/'body-node.log').read_text()
        assert 'BODY_YAW_READY' in (folder/'body-node.log').read_text(),'body node startup timeout'
        for _ in range(20):
            m=message();key=(m.header.stamp.sec,m.header.stamp.nanosec);sent[key]=m.angular_velocity.z;before=len(received);pub.publish(m);spin(.035)
            assert m.header.frame_id==c['source_frame'],'input message mutated'
        spin(.1);assert len(received)==20,len(received)
        for m in received:
            assert m.header.frame_id==c['target_frame'];assert (m.header.stamp.sec,m.header.stamp.nanosec) in sent
            assert m.angular_velocity.x==0 and m.angular_velocity.y==0 and abs(m.angular_velocity.z+.4)<1e-12
            assert m.orientation_covariance[0]==-1 and m.linear_acceleration_covariance[0]==-1
            assert m.angular_velocity_covariance[0]==c['unknown_axis_variance'] and m.angular_velocity_covariance[8]==.3
        bad=[]
        m=message();m.header.frame_id='deliberately_wrong_test_frame';bad.append(m)
        m=message();m.header.stamp.sec-=2;bad.append(m)
        m=message();m.header.stamp.sec+=2;bad.append(m)
        m=message();m.angular_velocity_covariance=[0.]*9;bad.append(m)
        m=message();m.header.stamp.sec,m.header.stamp.nanosec=list(sent)[-1];bad.append(m)
        for m in bad:pub.publish(m);spin(.1)
        assert len(received)==20,'invalid input published'
        parent_pairs={(m.header.frame_id,m.child_frame_id) for m in edges}
        assert ('base_link','base_footprint') in parent_pairs and ('base_link','laser_link') in parent_pairs,parent_pairs
        assert not any(child in ['imu_link','icm40607_link','odom'] for parent,child in parent_pairs)
        assert len({child for parent,child in parent_pairs})==len(parent_pairs)
        laser=next(m for m in edges if m.child_frame_id=='laser_link');assert abs(laser.transform.translation.x-.035)<1e-12 and abs(laser.transform.translation.z-.0865)<1e-12
        output_publishers=n.get_publishers_info_by_topic(c['output_topic']);static_publishers=n.get_publishers_info_by_topic('/tf_static')
        assert len(output_publishers)==1 and len(static_publishers)==1,([x.node_name for x in output_publishers],[x.node_name for x in static_publishers])
        procs[0].wait(timeout=8);assert procs[0].returncode==0
        stats=json.loads(node_report.read_text());assert stats['accepted']==20 and stats['rejected']==5,stats
        result={'pass':True,'valid_input_output_pairs':20,'invalid_inputs_rejected':5,'output_frame':c['target_frame'],'stamp_preserved':True,'output_topic':c['output_topic'],
                'fixed_edges':sorted(parent_pairs),'imu_physical_tf_added':False,'output_publisher':output_publishers[0].node_name,'static_tf_publisher':static_publishers[0].node_name,
                'real_serial_accessed':False,'motor_commands_sent':False,'joint_states_synthesized':False,'node_stats':stats}
        Path(a.report).write_text(json.dumps(result,indent=2));print(json.dumps(result))
    finally:
        for proc in procs:
            if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
        for proc in procs:
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)
        for log in logs:log.close()
        n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
