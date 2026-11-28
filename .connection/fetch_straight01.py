import json,subprocess,math
from pathlib import Path
remote="from pathlib import Path;print(Path('/root/navigation_validation/logs/ground-straight-1794833370017300816-result.json').read_text())"
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'],input=remote,text=True,capture_output=True,timeout=15)
if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);Path('.connection/logs/2026-11-16-ground-straight01-raw.json').write_text(json.dumps(d,indent=2),encoding='utf-8')
rows=d['rows'];writes=d['writes'];start=next(x[0] for x in writes if x[1]=='single_forward_command');stop=next(x[0] for x in writes if x[1]=='stop_zero');motion=[x for x in rows if x[1]=='motion'];settle=[x for x in rows if x[1]=='stopping'];per=math.pi*.067/1456
summary={'commanded_motion_s':stop-start,'motion_counts':[sum(x[i] for x in motion) for i in [2,3]],'settling_counts':[sum(x[i] for x in settle) for i in [2,3]],'encoder_implied_yaw_deg_with_nominal_110mm_track':math.degrees((d['net_counts'][1]-d['net_counts'][0])*per/.11),'imu_yaw_deg':d['imu_yaw_deg'],'nonzero_writes':[x for x in writes if x[1]=='single_forward_command'],'first_motion_rows':motion[:5],'last_motion_rows':motion[-5:],'phase0_calibration_accepted':False,'root_cause':'not established; commanded wheel speeds equal but observed raw counts differ'}
Path('.connection/logs/2026-11-16-ground-straight01-analysis.json').write_text(json.dumps(summary,indent=2),encoding='utf-8');print(json.dumps(summary))
