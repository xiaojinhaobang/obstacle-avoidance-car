"""Explicit, single-attempt SSH launcher for the reviewed ground-reference trial."""
import json
from pathlib import Path
import subprocess
import sys
import time

if sys.argv[1:] != ['--run']:
    raise SystemExit('Prepared only. Review stage0/GROUND_STRAIGHT_README.md; explicit --run required.')

source = Path('stage0/straight_capture.py').read_text(encoding='utf-8')
result = subprocess.run(
    ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', 'rdkx5', 'sudo -n python3 - --run'],
    input=source, text=True, capture_output=True, timeout=40)
if result.returncode:
    print(result.stdout, result.stderr)
    raise SystemExit(result.returncode)
summary = json.loads(result.stdout)
path = Path('.connection/logs') / ('ground-straight-' + str(time.time_ns()) + '-summary.json')
path.write_text(json.dumps(summary, indent=2), encoding='utf-8')
print(json.dumps({'local_summary': str(path), **summary}))
