import subprocess,json,sys
from pathlib import Path
args=' --self-test' if '--self-test' in sys.argv else ''
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n python3 -'+args],input=Path('.connection/bounded_single_wheel10_remote.py').read_text(encoding='utf-8'),text=True,capture_output=True,timeout=30)
if r.returncode:print(r.stdout,r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout);suffix='self-test' if args else 'run02';Path('.connection/logs/2026-11-16-single-wheel-'+suffix+'.json').write_text(json.dumps(d,indent=2),encoding='utf-8');print(json.dumps(d))
