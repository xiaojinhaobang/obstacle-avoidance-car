import json,hashlib,copy,time,re
from pathlib import Path
import yaml
expected={'/root/navigation_validation/config/robot_facts.yaml': '61215350a8377605f4c4f6d9836bd1c888ddd33099a8decdd125b06866564b8d', '/root/navigation_validation/stage0/timed_candidate_facts.yaml': 'f63813853349337b2077e047a48a20ee3a268bc7623632ad8c14e21acf48c840'}
root=Path('/root/navigation_validation').resolve();updates=[]
for name,sha in expected.items():
 p=Path(name).resolve();assert root in p.parents
 blob=p.read_bytes();assert hashlib.sha256(blob).hexdigest()==sha,'configuration changed since prior sync'
 before=yaml.safe_load(blob);c=before['stage0_candidate'];assert c['encoder_ticks_per_revolution_initial']==1456 and c['track_m']==.11
 text=blob.decode('utf-8');text,n=re.subn(r'(?m)^  left_radius_m: 0\.0325\r?$', '  left_radius_m: 0.0335',text);assert n==1
 text,n=re.subn(r'(?m)^  right_radius_m: 0\.0325\r?$', '  right_radius_m: 0.0335',text);assert n==1
 after=yaml.safe_load(text);check=copy.deepcopy(after);check['stage0_candidate']['left_radius_m']=c['left_radius_m'];check['stage0_candidate']['right_radius_m']=c['right_radius_m'];assert check==before
 backup=p.with_name(p.name+'.pre-wheel67-'+str(time.time_ns()));backup.write_bytes(blob)
 temp=p.with_name(p.name+'.wheel67.tmp');temp.write_text(text);temp.replace(p)
 updates.append({'path':str(p),'backup':str(backup),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'candidate_values':{k:after['stage0_candidate'][k] for k in ['left_radius_m','right_radius_m','track_m','encoder_ticks_per_revolution_initial']},'unrelated_values_preserved':True})
print(json.dumps({'updates':updates,'basis':'User confirmed 67mm nominal diameter, prior user confirmed 11cm track; no effective ground calibration','existing_ros_nodes_modified':False,'motor_commands_sent':False}))
