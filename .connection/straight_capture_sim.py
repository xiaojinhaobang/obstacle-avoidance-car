import subprocess,json
from pathlib import Path
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'],input=Path('.connection/straight_capture_sim_remote.py').read_text(encoding='utf-8'),text=True,capture_output=True,timeout=35)
if r.returncode:print(r.stdout,r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);Path('.connection/logs/2026-11-16-straight-capture-sim.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps(d))
