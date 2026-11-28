import subprocess,shlex,json
from pathlib import Path
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote('source /opt/ros/humble/setup.bash && exec python3 -')],input=Path('.connection/unified_live_remote.py').read_text(encoding='utf-8'),text=True,capture_output=True,timeout=60)
if r.returncode:print(r.stdout,r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);Path('.connection/logs/2026-11-16-unified-live.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps(d))
