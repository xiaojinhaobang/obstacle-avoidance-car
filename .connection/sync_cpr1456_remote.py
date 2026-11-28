import json,hashlib,subprocess,time,os,signal,math,copy,re
from pathlib import Path
import yaml
root=Path('/root/navigation_validation').resolve()
expected={'config/robot_facts.yaml': '04794eca18c45fedaa17ce388552a523a46155ab6f604bf86d7719b7388d0f1c', 'stage0/timed_candidate_facts.yaml': '1544c1577586040346e0d3e917feedbbd807f214e284b36437dae7928e443987'}
updates=[]
for rel,expected_hash in expected.items():
 p=(root/rel).resolve();assert root in p.parents
 blob=p.read_bytes();assert hashlib.sha256(blob).hexdigest()==expected_hash,'configuration changed since inventory'
 before=yaml.safe_load(blob);after=copy.deepcopy(before)
 assert before['stage0_candidate']['encoder_ticks_per_revolution_initial']==1560
 after['stage0_candidate']['encoder_ticks_per_revolution_initial']=1456
 after['stage0_candidate']['encoder_resolution_evidence']='User accepted MG513XP28 Hall manufacturer nominal 13 PPR * 28 * quadrature x4 = 1456; physical turn-count test waived, not physically calibrated.'
 text=blob.decode('utf-8')
 new='  encoder_ticks_per_revolution_initial: 1456\n  encoder_resolution_evidence: User accepted MG513XP28 Hall manufacturer nominal\n    13 PPR * 28 * quadrature x4 = 1456; physical turn-count test waived, not physically calibrated.\n'
 replaced,n=re.subn(r'(?ms)^  encoder_ticks_per_revolution_initial:.*?(?=^  uncalibrated_variance:)',new,text)
 assert n==1
 parsed=yaml.safe_load(replaced)
 assert parsed['stage0_candidate']['encoder_ticks_per_revolution_initial']==1456
 preserved=copy.deepcopy(parsed);preserved['stage0_candidate']['encoder_ticks_per_revolution_initial']=before['stage0_candidate']['encoder_ticks_per_revolution_initial'];preserved['stage0_candidate']['encoder_resolution_evidence']=before['stage0_candidate']['encoder_resolution_evidence'];assert preserved==before
 backup=p.with_name(p.name+'.pre-cpr1456-'+str(time.time_ns()));backup.write_bytes(blob)
 tmp=p.with_name(p.name+'.cpr1456.tmp');tmp.write_text(replaced);tmp.replace(p)
 updates.append({'path':str(p),'backup':str(backup),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'unrelated_values_preserved':True})
print(json.dumps({'config_updates':updates}),flush=True)
