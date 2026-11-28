"""Check the 18:59 frozen map around goal (0.45, 1.69) and start (0,0)."""
import numpy as np
import yaml

base = r'C:\Users\金洲毅\Documents\ChatGPT\ros小车\tmp\frozen_map_1900'
m = yaml.safe_load(open(base + '.yaml'))
data = open(base + '.pgm', 'rb').read()
parts = data.split(b'\n', 3)
w, h = map(int, parts[1].split())
img = np.frombuffer(parts[3][:w*h], dtype=np.uint8).reshape(h, w)
res = m['resolution']
ox, oy, _ = m['origin']
print('size', w, h, 'origin', ox, oy, 'res', res)
vals, counts = np.unique(img, return_counts=True)
print('pixel values:', dict(zip(vals.tolist(), counts.tolist())))


def cell(x, y):
    return h - 1 - int((y - oy) / res), int((x - ox) / res)


def kind(x, y):
    r, c = cell(x, y)
    if not (0 <= r < h and 0 <= c < w):
        return 'OUT'
    v = img[r, c]
    if v < 100:
        return 'OCC(%d)' % v
    if v > 240:
        return 'FREE'
    return 'UNK(%d)' % v


for name, (x, y) in [('start', (0.0, 0.0)), ('goal', (0.45, 1.69))]:
    r, c = cell(x, y)
    print(name, (x, y), '-> cell', (r, c), kind(x, y))
    if 0 <= r < h and 0 <= c < w:
        sub = img[max(0, r-2):r+3, max(0, c-2):c+3]
        print('  5x5 values', sub.tolist())
