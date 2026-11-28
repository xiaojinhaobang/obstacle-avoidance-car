import subprocess,json
from pathlib import Path
remote=Path('.connection/stage0_followup_inventory_remote.py').read_text(encoding='utf-8')
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'],input=remote,text=True,capture_output=True,timeout=30)
if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);Path('.connection/logs/2026-11-16-stage0-followup-inventory.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps(d))
