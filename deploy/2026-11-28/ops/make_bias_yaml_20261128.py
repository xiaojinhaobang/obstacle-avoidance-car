#!/usr/bin/env python3
"""Write a bias yaml for today from yesterday's config + measured Z bias."""
import json
import math
from pathlib import Path

import yaml

cap = json.loads(Path('/home/sunrise/bias-capture-20261128/bias_capture.json').read_text())
src = Path('/home/sunrise/short08-PsSgVm/today-bias-20261127.yaml')
dst = Path('/home/sunrise/short08-PsSgVm/bias-20261128.yaml')

cfg = yaml.safe_load(src.read_text())
p = cfg['stage0_duplex_base_bridge']['ros__parameters']
assert p['enable_motion'] is False
p['gyro_bias_rad_s'][2] = cap['z_bias_rad_s']
p['bias_source'] = ('static read-only capture 2026-11-28, %d zero-encoder frames, '
                    'z=%.6f dps' % (cap['zero_encoder_frames'], cap['z_bias_dps']))
dst.write_text(yaml.safe_dump(cfg, sort_keys=True))
print('wrote', dst)
print('gyro_bias_rad_s[2] =', p['gyro_bias_rad_s'][2],
      '(%.6f dps)' % math.degrees(p['gyro_bias_rad_s'][2]))
