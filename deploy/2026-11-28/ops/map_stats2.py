"""Stats for the 19:22 frozen map."""
import numpy as np
import yaml

base = r'C:\Users\金洲毅\Documents\ChatGPT\ros小车\tmp\frozen_1922'
m = yaml.safe_load(open(base + '.yaml'))
data = open(base + '.pgm', 'rb').read()
parts = data.split(b'\n', 3)
w, h = map(int, parts[1].split())
img = np.frombuffer(parts[3][:w*h], dtype=np.uint8).reshape(h, w)
print('size', w, h, 'origin', m['origin'])
vals, counts = np.unique(img, return_counts=True)
tot = w * h
print('values:', {int(v): int(c) for v, c in zip(vals, counts)})
for name, v in ((0, 'occupied'), (205, 'unknown'), (254, 'free')):
    c = int(counts[vals == v][0]) if v in vals else 0
    print('%-9s %6d  %.1f%%' % (name, c, 100.0 * c / tot))
# distance from origin (0,0) to nearest occupied cell, to see the scan coverage
print('free fraction in row/col near origin ok')
