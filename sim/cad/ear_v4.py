"""Dumbo ears v4 (Nov 18): organic. Same root footprint as shell_v3's ear (lands on the printed shell's ear patches),
then: swept-back teardrop outline, centreline that rises and droops at the tip, cupped + slightly twisted sections,
rounded tip (small flat left for the bed), soft flare where the ear meets the shell.
Robot frame as shell_v3. Prints root-up (tip on the bed), like the v2 ears."""
import numpy as np, math, os, sys
import manifold3d as mf, trimesh
from scipy.interpolate import CubicSpline, CubicHermiteSpline
import shell_v3 as S

Y_BLEND = 108.0          # sections are identical to shell_v3 up to here (root footprint unchanged)
K_LEN   = 0.40           # Nov 18-19: Jolie: too long -> stubbier -> chunkier, shorter; span beyond the root scaled by this
def _ky(y): return Y_BLEND + (y - Y_BLEND)*K_LEN
Y_ROUND = _ky(150.0)     # tip rounding starts
Y_END   = _ky(243.0)     # where the rounded outline would close to a point
U_CUT   = 0.93           # tip is cut flat here (small flat for the bed)
Y_TIP   = Y_ROUND + U_CUT*(Y_END - Y_ROUND)

def _old(y):
    yc = max(y, 90.0); return np.array([float(S.E_CX(yc)), float(S.E_CZ(yc)), float(S.E_AX(yc)), float(S.E_BZ(yc))])
_v0 = _old(Y_BLEND); _d0 = (_old(Y_BLEND + 0.01) - _old(Y_BLEND - 0.01))/0.02
def _spl(k, pts, end_slope):
    ys = [Y_BLEND] + [_ky(p[0]) for p in pts]; vs = [_v0[k]] + [p[1] for p in pts]
    return CubicSpline(ys, vs, bc_type=((1, _d0[k]), (1, end_slope)))
N_CX = _spl(0, [(150, -17.0), (185, -22.0), (220, -27.0), (243, -30.0)], -0.30)     # sweeps back
N_CZ = _spl(1, [(150, 131.0), (185, 135.0), (220, 135.5), (243, 133.0)], -0.35)     # rises, then droops
N_AX = _spl(2, [(150, 58.0), (185, 57.0), (220, 55.0), (243, 53.0)], -0.25)         # half chord before tip rounding (chunky: stays wide)
N_BZ = _spl(3, [(150, 24.0), (185, 23.5), (220, 22.5), (243, 21.5)], -0.07)         # half thickness before tip rounding (chunky: stays thick)
def _ramp(y, a, b):
    t = np.clip((y - a)/(b - a), 0, 1); return t*t*(3 - 2*t)
def section(y):
    """cx, cz, ax, bz, cup, twist at span y"""
    if y <= Y_BLEND:
        cx, cz, ax, bz = _old(y); return cx, cz, ax, bz, 0.0, 0.0
    cx, cz, ax, bz = float(N_CX(y)), float(N_CZ(y)), float(N_AX(y)), float(N_BZ(y))
    u = max(0.0, (y - Y_ROUND)/(Y_END - Y_ROUND)); r = math.sqrt(max(1 - u*u, 0.0))
    ax *= r; bz *= r**0.8
    cup = 5.0*_ramp(y, Y_BLEND + 6, _ky(190.0))*(ax/57.0)**2          # edges hang below the centre
    tw = 4.0*_ramp(y, Y_BLEND + 6, _ky(215.0))*(ax/57.0)              # leading (front) edge up, trailing edge down
    return cx, cz, ax, bz, cup, tw

def ear_solid(grow=0.0, y0=30.0, y1=None, dy=0.5, side=1, dims=None):
    y1 = Y_TIP if y1 is None else y1
    ys = np.append(np.arange(y0, y1, dy), y1); th = np.linspace(0, 2*np.pi, 160, endpoint=False); n = len(th)
    V = []; F = []
    for y in ys:
        cx, cz, ax, bz, cup, tw = section(y); a, b = dims(y, ax, bz) if dims is not None else (max(ax + grow, 0.3), max(bz + grow, 0.3))
        c, s = np.cos(th), np.sin(th)
        V += list(zip(cx + a*c, np.full(n, side*y), cz + b*s - cup*(c*c - 0.5) + tw*c))
    for i in range(len(ys) - 1):
        for j in range(n):
            p, q = i*n + j, i*n + (j + 1) % n; F += [(p, q, q + n), (p, q + n, p + n)]
    s0 = section(ys[0]); s1 = section(ys[-1])
    a_ = len(V); V.append((s0[0], side*ys[0], s0[1])); b_ = len(V); V.append((s1[0], side*ys[-1], s1[1] - s1[4]*0.0))
    last = (len(ys) - 1)*n
    for j in range(n): F.append((a_, j, (j + 1) % n)); F.append((b_, last + (j + 1) % n, last + j))
    m = trimesh.Trimesh(np.array(V, float), np.array(F), process=True); m.fix_normals()
    return mf.Manifold(mf.Mesh(vert_properties=np.array(m.vertices, np.float32), tri_verts=np.array(m.faces, np.uint32)))

EAR_T, LIP_W, LIP_H = S.EAR_T, S.LIP_W, S.LIP_H
TIP_SOLID = 1.2
# Nov 19: v4d prints ROOT DOWN (tip up) after the tip-down print's supports tore the thin tip.
# The cavity now closes like a tent (walls thicken 1 mm per mm toward the tip, <= 45 deg ceiling), so the tip is solid and needs no support.
TIP_SOLID = 2.0
Y_CLOSE = Y_TIP - TIP_SOLID                     # cavity ridge sits just under the flat tip
_Y45 = Y_ROUND + 0.57*(Y_END - Y_ROUND)         # beyond here the outer outline closes faster than 45 deg
def _core_dims(y, ax, bz):
    a45 = float(N_AX(_Y45))*math.sqrt(1 - 0.57**2) - EAR_T - (y - _Y45)
    return max(min(ax - EAR_T, a45), 0.3), max(min(bz - EAR_T, Y_CLOSE - y), 0.3)
FLARE, FLARE_H, FLARE_N = 2.0, 6.0, 20       # root grows 2 mm over the last 6 mm before the shell
_loft = {}
def loft(d):
    k = round(d, 4)
    if k not in _loft: _loft[k] = S.loft_solid(-d, S.Z0 - 0.1, S.ZT + 0.1)
    return _loft[k]
def ear(side=1):
    E = ear_solid(side=side)
    core = ear_solid(dims=_core_dims, y1=Y_CLOSE - 0.3, side=side)
    e = E - core
    for k in range(FLARE_N):                                   # soft flare into the shell
        d0, d1 = FLARE_H*k/FLARE_N, FLARE_H*(k + 1)/FLARE_N
        g = FLARE*(1 - (d0 + d1)/2/FLARE_H)**2
        band = loft(d1 + 0.02) - loft(d0) if k else loft(d1 + 0.02)
        e = e + (band ^ (ear_solid(grow=g, side=side) - core))
    n = 6
    for k in range(n):                                         # glue lip, as shell_v3
        d0, d1 = LIP_H*k/n, LIP_H*(k + 1)/n + 0.05
        w = LIP_W*(1 - k/n)
        band = loft(d1) - loft(d0) if k else loft(d1)
        e = e + (band ^ (ear_solid(grow=-0.4, side=side) - ear_solid(grow=-w - 0.4, side=side)))
    return e - S.outer()

def to_print(m, side):
    """root down (root rim toward the bed), tip up, z = 0"""
    R = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float) if side > 0 else np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    p = m.copy(); p.vertices = p.vertices @ R.T; p.vertices -= [p.bounds[:, 0].mean(), p.bounds[:, 1].mean(), p.bounds[0, 2]]
    return p

if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'out'; os.makedirs(out, exist_ok=True)
    for side, tag in ((1, 'L'), (-1, 'R')):
        e = ear(side); me = S.to_tm(e)
        me = max(me.split(only_watertight=False), key=lambda b: len(b.faces))
        me.fix_normals()
        print('ear', tag, 'watertight', me.is_watertight, round(me.volume/1000*1.27, 1), 'g', np.round(me.bounds, 1).tolist())
        me.export(f'{out}/ear_v4_{tag}_robotframe.stl')
        p = to_print(me, side); print('  print bbox', np.round(p.extents, 1).tolist())
        nz = p.face_normals[:, 2]; A = p.area_faces; zc = p.triangles_center[:, 2]
        for lim in (45, 55, 65):
            k = (nz < -math.sin(math.radians(lim))) & (zc > 0.3)
            print(f'  overhang >{lim} deg from vertical: {A[k].sum():.0f} mm2')
        p.export(f'{out}/ear_v4_{tag}_rootdown_PETG.stl')

# ======================= v4e (Nov 19): two solid halves per ear =======================
# The tip-down print tore at the supports and the tip-up print came off the bed ("turned into string"): both stood a thin
# hollow shell on a tiny contact. v4e keeps the same outside shape but makes each ear SOLID (the slicer fills it with sparse
# infill) and splits it along its edge line into a top half and a bottom half. Each half prints with the big flat cut face
# on the bed, no supports. Three 2.1 mm holes per face take bits of 1.75 mm filament as alignment pins; superglue the halves.
PIN_R, PIN_DEPTH = 1.05, 6.0
def _equator_plane(side=1):
    P = []
    for y in np.arange(Y_BLEND, Y_TIP - 3, 2.0):
        cx, cz, ax, bz, cup, tw = section(y)
        P += [(cx + ax, side*y, cz - 0.5*cup + tw), (cx - ax, side*y, cz - 0.5*cup - tw)]
    P = np.array(P); A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]; a, b, c = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
    n = np.array([-a, -b, 1.0]); n /= np.linalg.norm(n); return n, float(n @ np.array([0, 0, c]))          # plane: n . p = off
def ear_halves(side=1):
    E = ear_solid(side=side) - S.outer()
    n, off = _equator_plane(side)
    for y in (118.0, 134.0, 149.0):                                  # alignment pin holes, straight through the cut plane
        cx = section(y)[0]; z = (off - n[0]*cx - n[1]*side*y)/n[2]; p = np.array([cx, side*y, z])
        E = E - S.cyl(p - n*PIN_DEPTH, PIN_R, p + n*PIN_DEPTH, seg=24)
    top, bot = E.split_by_plane(n.tolist(), off)
    return top, bot, n, off
def half_to_print(m, n, off, flip):
    """cut face on the bed: rotate the plane normal to +z (top half) or -z (bottom half), drop to z = 0"""
    t = S.to_tm(m); t = max(t.split(only_watertight=False), key=lambda b: len(b.faces))
    tgt = np.array([0, 0, -1.0]) if flip else np.array([0, 0, 1.0])
    R = trimesh.geometry.align_vectors(n, tgt); t.apply_transform(R); t.fix_normals()
    t.vertices -= [t.bounds[:, 0].mean(), t.bounds[:, 1].mean(), t.bounds[0, 2]]; return t
