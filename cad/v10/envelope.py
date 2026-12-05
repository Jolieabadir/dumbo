"""Swept envelope of the FL leg (parts + hardware + horns) over hip +-30, crank -60..0, dilated by CLR mm.
Saves keepout grid (robot coords) to env_FL.npz. Other corners are mirror images (x->-x / y->-y)."""
import numpy as np, sys
src = open('/home/claude/clear_hw.py').read().split('obst = {}')[0]
exec(src)
from scipy.ndimage import distance_transform_edt
CLR = 8.0; h = 0.5
Hw, e_f, e_o, e_d = leg_frame(1, 1)
allp = []
for hip in np.arange(-30, 30.01, 2.5):
    for crk in np.arange(-60, 0.01, 5):
        ps = pose(hip, crk)
        if ps is None: print('no close', hip, crk); continue
        for n, q in ps.items(): allp.append(to_world(q, Hw, e_f, e_o, e_d, 1, 1))
P = np.vstack(allp); print('points', len(P), 'bounds', P.min(0).round(1), P.max(0).round(1))
lo = P.min(0) - CLR - 2; hi = P.max(0) + CLR + 2
shape = np.ceil((hi - lo)/h).astype(int) + 1
occ = np.zeros(shape, bool); idx = np.floor((P - lo)/h).astype(int); occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
from scipy.ndimage import binary_closing
occ = binary_closing(occ, iterations=2) | occ          # fill sampling gaps
dist = distance_transform_edt(~occ)*h
np.savez_compressed('/home/claude/env_FL.npz', dist=dist.astype(np.float32), lo=lo, h=h)
print('grid', shape, 'saved')
