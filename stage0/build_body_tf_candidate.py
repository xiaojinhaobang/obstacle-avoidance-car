#!/usr/bin/env python3
"""Build isolated parameters/model from the canonical measured facts."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from body_yaw_math import validate_rotation


def main():
    p=argparse.ArgumentParser();p.add_argument('--facts',required=True);p.add_argument('--output-dir',required=True)
    a=p.parse_args();src=Path(a.facts);blob=src.read_bytes();facts=yaml.safe_load(blob)
    c=facts['stage0_candidate'];o=c['imu_nominal_orientation']
    if o['status']!='USER_CONFIRMED_NOMINAL_ORIENTATION_NOT_FULL_EXTRINSIC_CALIBRATION':
        raise ValueError('operator nominal orientation confirmation required')
    rotation=[float(x) for row in o['sensor_to_base_rotation_matrix'] for x in row];validate_rotation(rotation)
    if facts['topics']['imu']['frame_id']!=c['imu_frame']:
        raise ValueError('IMU frame conflict in canonical facts')
    target=Path(a.output_dir);target.mkdir(parents=True,exist_ok=True)
    (target/'source_facts.yaml').write_bytes(blob)
    params={'input_topic':facts['topics']['imu']['live_topic'],'output_topic':'/imu/data',
            'source_frame':c['imu_frame'],'target_frame':c['base_frame'],'rotation':rotation,
            'unknown_axis_variance':c['uncalibrated_variance'],
            'max_age_s':facts['imu_timing_candidate']['guards']['max_sample_age_s'],
            'max_future_s':facts['imu_timing_candidate']['guards']['max_future_mapping_s']}
    (target/'body_yaw.yaml').write_text(yaml.safe_dump({'stage0_body_yaw':{'ros__parameters':params}},sort_keys=False))
    model=Path(__file__).with_name('robot_stage0.urdf');tree=ET.parse(model);root=tree.getroot()
    for joint in list(root.findall('joint')):
        if joint.find('child').get('link')=='imu_link':root.remove(joint)
    for link in list(root.findall('link')):
        if link.get('name')=='imu_link':root.remove(link)
    children=[j.find('child').get('link') for j in root.findall('joint')]
    roots=[x.get('name') for x in root.findall('link') if x.get('name') not in children]
    if roots!=[c['base_frame']] or len(children)!=len(set(children)):
        raise ValueError('invalid candidate TF root or duplicate parent')
    seen=set();pending=roots.copy()
    while pending:
        link=pending.pop()
        if link in seen:raise ValueError('cycle in candidate model')
        seen.add(link)
        pending.extend(j.find('child').get('link') for j in root.findall('joint') if j.find('parent').get('link')==link)
    if seen!={x.get('name') for x in root.findall('link')}:
        raise ValueError('disconnected model or undeclared link')
    tree.write(target/'robot_body_candidate.urdf',encoding='unicode',xml_declaration=True)
    (target/'robot_state_publisher.yaml').write_text(yaml.safe_dump({'stage0_model_publisher':{'ros__parameters':{
        'robot_description':(target/'robot_body_candidate.urdf').read_text(),'use_sim_time':False}}},sort_keys=False))
    info={'facts_sha256':hashlib.sha256(blob).hexdigest(),'input_topic':params['input_topic'],
          'output_topic':params['output_topic'],'output_topic_status':'new candidate interface, not claimed preexisting',
          'output_frame':params['target_frame'],'source_frame':params['source_frame'],
          'measurement':'derived body-origin z angular velocity; unmeasured xy axes have unknown variance',
          'physical_imu_translation_known':False,'physical_imu_tf_added':False,
          'unknown_old_imu_link_removed':True,'wheel_joint_angles':'not synthesized; require real joint states later',
          'laser_geometry':'existing URDF values retained, not newly calibrated',
          'model_source_sha256':hashlib.sha256(model.read_bytes()).hexdigest(),'original_files_overwritten':False}
    (target/'manifest.json').write_text(json.dumps(info,indent=2));print(json.dumps(info))


if __name__=='__main__':main()
