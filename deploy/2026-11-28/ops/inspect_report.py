#!/usr/bin/env python3
import json
import sys

path = sys.argv[1]
d = json.load(open(path))
skip = {'samples', 'imu', 'encoder_samples', 'trace', 'rows', 'writes'}
print(json.dumps({k: v for k, v in d.items() if k not in skip}, indent=1)[:2500])
