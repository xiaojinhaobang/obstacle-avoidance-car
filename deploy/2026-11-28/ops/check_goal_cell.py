"""Check the frozen map around the failed goal (read-only analysis)."""
import numpy as np
import yaml

m = yaml.safe_load(open(r'C:\Users\金洲毅\Documents\ChatGPT\ros小车\tmp\frozen_map_20261128.yaml'))
data = open(r'C:\Users\金洲毅\Documents\ChatGPT\ros小车\tmp\frozen_map_20261128.pgm', 'rb').read()
# P5 header
parts = data.split(b'\n', 3)
w, h = map(int, parts[1].split())
img = np.frombuffer(parts[3][:w*h], dtype=np.uint8).reshape(h, w)
res = m['resolution']
ox, oy, _ = m['origin']
occ_t, free_t = m['occupied_thresh'], m['free_thresh']
p = (255 - img) / 255.0
occ = p > occ_t
free = p < free_t
unk = ~occ & ~free
print('size', w, h, 'origin', ox, oy, 'res', res)
print('free %d (%.1f%%) occ %d unk %d (%.1f%%)' %
      (free.sum(), 100*free.mean(), occ.sum(), unk.sum(), 100*unk.mean()))

def cell(x, y):
    c = int((x - ox) / res)
    r = h - 1 - int((y - oy) / res)
    return r, c

def kind(x, y):
    r, c = cell(x, y)
    if not (0 <= r < h and 0 <= c < w):
        return 'OUT'
    if occ[r, c]: return 'OCC'
    if free[r, c]: return 'FREE'
    return 'UNK'

for name, (x, y) in [('robot_start', (0.0, 0.0)), ('goal', (-1.167, 0.026))]:
    r, c = cell(x, y)
    print(name, (x, y), '-> cell', (r, c), kind(x, y))
    if 0 <= r < h and 0 <= c < w:
        sub = img[max(0, r-3):r+4, max(0, c-3):c+4]
        print('  7x7 gray min/max', sub.min(), sub.max())
