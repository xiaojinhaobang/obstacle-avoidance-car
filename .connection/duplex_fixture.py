import subprocess,json,shlex
from pathlib import Path
r=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','rdkx5','sudo -n bash -c '+shlex.quote('source /opt/ros/humble/setup.bash && exec python3 -')],input=Path('.connection/duplex_fixture_remote.py').read_text(encoding='utf-8'),text=True,capture_output=True,timeout=180)
print(r.stdout)
if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
d=json.loads(r.stdout.strip().splitlines()[-1]);Path('.connection/logs/2026-11-16-duplex-pty.json').write_text(json.dumps(d,indent=2),encoding='utf-8')
