import numpy as np, trimesh, subprocess
from frame_common import *
d = np.load('/home/claude/env_FL.npz'); dist, lo, h = d['dist'], d['lo'], float(d['h'])
def D(P):
    idx = np.floor((P - lo)/h).astype(int); ok = np.all((idx >= 0) & (idx < dist.shape), axis=1)
    out = np.full(len(P), 99.0); i = idx[ok]; out[ok] = dist[i[:,0], i[:,1], i[:,2]]; return out
def L(p):
    m = trimesh.load(p); v = m.vertices.copy(); m.vertices = np.c_[v[:,0], -v[:,2], v[:,1]-78.4]; return m
for fx, fy, tag in LEGS:
    m = L(f'/home/claude/dumbo_v10/corner_{tag}_v10_PETG.stl'); pts = m.sample(600000)
    pts = pts*[fx, fy, 1]                                   # mirror into the FL frame (legs are mirror images)
    c = D(pts); fp = flange_pts(1, 1)
    near = np.min([np.hypot(pts[:,0]-q[0], pts[:,1]-q[1]) for q in fp], axis=0) < 7.5
    print(f'{tag}: frame min {c[~near].min():.1f} mm | clamp-foot pad {c[near].min():.1f} mm | watertight {m.is_watertight}')
sp = L('/home/claude/dumbo_v10/splice_x2_v10_PETG.stl'); P = sp.sample(50000)
print('splices: min', round(min(D(P*[1,1,1]).min(), D(P*[1,-1,1]).min(), D(P*[-1,1,1]).min(), D(P*[-1,-1,1]).min()),1))
