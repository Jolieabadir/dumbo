"""Leg sweep from the REAL walking motion (not the CAD four-bar): thigh about vertical, hip +-HIP deg, knee bend 0..KNEE deg
(shank tilting back, the way it bends), plus generous widths. Saves env_real.npz (distance field, robot coords, FL leg)."""
import numpy as np, math, sys
from frame_common import leg_frame
from scipy.ndimage import distance_transform_edt, binary_closing
HIP = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
KNEE = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
H, e_f, e_o, e_d = leg_frame(1, 1)
pts = []
def slab(p1, p2, r, o0, o1, n=40):
    out = []
    for t in np.linspace(0, 1, n):
        c = p1 + (p2 - p1)*t
        for rr in np.linspace(-r, r, 7):
            side = np.cross(p2 - p1, e_o); side /= np.linalg.norm(side)
            for o in np.arange(o0, o1 + 0.1, 2.0): out.append(c + side*rr + e_o*o)
    return out
for a in np.arange(-HIP, HIP + 0.1, 2.0):
    ar = math.radians(a)
    td = math.cos(ar)*e_d + math.sin(ar)*e_f; K = H + 70*td
    pts += slab(H, K, 12.5, -58, 1)                                   # thigh: both plates + brace (o -58..1)
    pts += slab(H, H + e_f*1e-3, 19, -12, 24, 2)                      # horn / crank / pushrod root around the hip (generous)
    for b in np.arange(0, KNEE + 0.1, 3.0):
        br = math.radians(a - b)
        sd = math.cos(br)*e_d + math.sin(br)*e_f; F = K + 70*sd
        pts += slab(K, F, 8.0, -53, -4)                               # shank + knee tube
        pts += slab(F, F + sd*1e-3, 12.5, -24, 2, 2)                  # foot pad
        perp = -math.cos(br)*e_f + math.sin(br)*e_d                     # in-plane, perpendicular to the shank, toward the body centre
        Pp = K + 31*sd + 20*perp                                         # pushrod lug on the shank (FB4 a=31, b=20)
        C = H - 27.1*e_f + 1.5*e_d                                       # crank servo axis
        pts += slab(C, Pp, 6, 2, 22, 30)                                 # pushrod
        pts += slab(C, C + e_d*1e-3, 31, -9, 17, 2)                      # crank disc sweep (r 25.5 + tip boss)
P = np.array(pts); h = 0.75
lo = P.min(0) - 25; hi = P.max(0) + 25; shape = np.ceil((hi - lo)/h).astype(int) + 1
occ = np.zeros(shape, bool); idx = np.floor((P - lo)/h).astype(int); occ[tuple(idx.T)] = True
occ = binary_closing(occ, iterations=2) | occ
dist = distance_transform_edt(~occ)*h
np.savez_compressed('/home/claude/env_real.npz', dist=dist.astype(np.float32), lo=lo, h=h)
print('leg bounds', P.min(0).round(0), P.max(0).round(0))
