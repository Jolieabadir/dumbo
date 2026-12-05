import numpy as np, math
from skimage.graph import MCP_Geometric
d = np.load('/home/claude/env_real.npz'); dist, lo, h = d['dist'], d['lo'], float(d['h'])
def D1(P):
    idx = np.floor((P - lo)/h).astype(int); ok = np.all((idx >= 0) & (idx < dist.shape), axis=-1)
    out = np.full(P.shape[:-1], 99.0); i = idx[ok]; out[ok] = dist[i[...,0], i[...,1], i[...,2]]; return out
D = lambda P: np.minimum(D1(P), D1(P*np.array([-1, 1, 1])))          # this side's front + rear leg
GROUND = -78.4; RISE = 30.0
ARM_Z0, ARM_Z1 = -62.0, -46.0                                           # arm slab (lowered); raised = +30 -> -30..-14 (tube bottom -10)
TX, TY = 12.0, 88.0
BALL_Z = GROUND + 10
G = 1.5
xs = np.arange(-20, 240, G); ys = np.arange(10, 240, G)
X, Y = np.meshgrid(xs, ys, indexing='ij')
clear = np.full(X.shape, 99.0)
for z in np.arange(ARM_Z0, ARM_Z1 + 0.1, 2.0):
    for dz in (0.0, RISE):
        clear = np.minimum(clear, D(np.stack([X, Y, np.full_like(X, z + dz)], -1)))
# the cup hangs below the slab down to the ball: check that too (both positions)
cupclear = np.full(X.shape, 99.0)
for z in np.arange(BALL_Z - 3, ARM_Z0 + 0.1, 2.0):
    for dz in (0.0, RISE):
        cupclear = np.minimum(cupclear, D(np.stack([X, Y, np.full_like(X, z + dz)], -1)))
HALF_W, MARGIN = 7.0, 8.0
free = clear >= HALF_W + MARGIN
si = (int(round((TX - xs[0])/G)), int(round((TY - ys[0])/G)))
print('rod start clearance', clear[si].round(1))
cost = np.where(free, 1.0, np.inf); cost[si] = 1.0
# allow leaving the start: open a small disc around it
for i in range(-6, 7):
    for j in range(-6, 7):
        if i*i + j*j <= 36: cost[si[0]+i, si[1]+j] = 1.0 if clear[si[0]+i, si[1]+j] > 4 else cost[si[0]+i, si[1]+j]
mcp = MCP_Geometric(cost); cum, _ = mcp.find_costs([si])
ok = (cupclear >= 12.5 + MARGIN) & free & np.isfinite(cum) & (X >= 150) & (Y >= 45) & (Y <= 95)
cand = [(cum[i, j]*G + 0.6*abs(ys[j] - 90), i, j) for i, j in zip(*np.nonzero(ok))]
cand.sort()
print('candidates', len(cand))
for c, i, j in cand[:5]: print('  ball', xs[i], ys[j], 'path', round(cum[i, j]*G), 'clear', clear[i, j].round(1), cupclear[i, j].round(1))
_, bi, bj = cand[0]
path = np.array(mcp.traceback((bi, bj)), float); path = np.c_[xs[path[:, 0].astype(int)], ys[path[:, 1].astype(int)]]
np.save('/home/claude/arm_path2d.npy', path); np.savez('/home/claude/clear2d.npz', xs=xs, ys=ys, clear=clear, cupclear=cupclear)
print('path from', path[0], 'to', path[-1], 'n', len(path))
