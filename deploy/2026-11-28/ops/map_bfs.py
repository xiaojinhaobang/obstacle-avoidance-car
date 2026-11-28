"""BFS reachability on the 18:59 frozen map, as the costmap sees it."""
from collections import deque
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


def cell(x, y):
    return h - 1 - int((y - oy) / res), int((x - ox) / res)


start = cell(0.0, 0.0)
goal = cell(0.45, 1.69)
occ = img < 100          # map_server: only >0.65 occupancy is lethal
traversable = ~occ

print('start', start, 'goal', goal)

# No inflation
q = deque([start])
seen = np.zeros_like(traversable, dtype=bool)
seen[start] = True
while q:
    r, c = q.popleft()
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        rr, cc = r + dr, c + dc
        if 0 <= rr < h and 0 <= cc < w and traversable[rr, cc] and not seen[rr, cc]:
            seen[rr, cc] = True
            q.append((rr, cc))
print('reachable without inflation:', bool(seen[goal]), 'cells', int(seen.sum()))

# With ~0.30 m inflation (6 cells) around occupied cells
from numpy.lib.stride_tricks import sliding_window_view
pad = 6
occ_pad = np.pad(occ, pad, constant_values=True)
infl = sliding_window_view(occ_pad, (2*pad+1, 2*pad+1)).any(axis=(2, 3))
print('inflated occupied cells:', int(infl.sum()), 'of', infl.size)
q = deque([start])
seen2 = np.zeros_like(infl, dtype=bool)
if infl[start]:
    print('start is inside inflation')
else:
    seen2[start] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w and not infl[rr, cc] and not seen2[rr, cc]:
                seen2[rr, cc] = True
                q.append((rr, cc))
    print('reachable with 0.30m inflation:', bool(seen2[goal]),
          'goal_inflated:', bool(infl[goal]), 'cells', int(seen2.sum()))
