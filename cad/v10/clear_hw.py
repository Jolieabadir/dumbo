"""Sweep Dumbo's leg parts (v8_legs geometry) through hip/crank range against the v9 corner + cage STLs.
Usage: python3 sweep.py [flip]   flip = pod rotated 180 deg about the vertical through its centre (front/back swapped)."""
import numpy as np, trimesh, json, math, sys
U = '/mnt/user-data/uploads/Downloads/'
P = json.load(open(U + 'dumbo_build/params.json'))['FB4']
YAW, SPRAWL, HIP_Z = math.radians(20), math.radians(15), 54.1
FLIP = 'flip' in sys.argv

def leg_frame(fx, fy):
    e_f = np.array((fx*math.cos(YAW), fy*math.sin(YAW), 0.0))
    e_o = np.array((-fx*math.sin(YAW), fy*math.cos(YAW), 0.0))
    e_d = np.array((e_o[0]*math.sin(SPRAWL), e_o[1]*math.sin(SPRAWL), -math.cos(SPRAWL)))
    e_o = np.array((e_o[0]*math.cos(SPRAWL), e_o[1]*math.cos(SPRAWL), math.sin(SPRAWL)))
    return np.array((fx*88.0, fy*90.0, HIP_Z)), e_f, e_o, e_d

def load(name):
    m = trimesh.load(U + 'dumbo_print/body/' + name)
    v = m.vertices.copy(); m.vertices = np.c_[v[:, 0], -v[:, 2], v[:, 1] - 78.4]   # STL (X, Z+78.4, -Y) -> robot
    if not m.is_volume: m.fix_normals()
    return Occ(m)

class Occ:
    """1 mm occupancy grid of a watertight mesh (cell centres tested once with contains)."""
    def __init__(self, m, h=0.5):
        v = m.voxelized(h).fill(); self.grid = v.matrix; self.h = h
        self.lo = v.transform[:3, 3] - h/2
        from scipy.ndimage import distance_transform_edt
        g = np.pad(self.grid, 40); self.lo = self.lo - 40*h; self.grid = g; self.shape = g.shape
        self.dist = distance_transform_edt(~g)*h          # mm to the nearest solid cell (0 inside)
    def clearance(self, w):
        idx = np.floor((w - self.lo)/self.h).astype(int); ok = np.all((idx >= 0) & (idx < self.shape), axis=1)
        out = np.full(len(w), 99.0); i = idx[ok]; out[ok] = self.dist[i[:, 0], i[:, 1], i[:, 2]]; return out
    def contains(self, w):
        idx = np.floor((w - self.lo)/self.h).astype(int); ok = np.all((idx >= 0) & (idx < self.shape), axis=1)
        out = np.zeros(len(w), bool); i = idx[ok]; out[ok] = self.grid[i[:, 0], i[:, 1], i[:, 2]]; return out

# ---- sampled parts in leg-plane coords (u, v, o) ----
def disc(c, r, o0, o1, n=10):
    pts = []
    for rr in np.linspace(0, r, 4):
        k = max(1, int(2*math.pi*rr/2.0))
        for a in np.linspace(0, 2*math.pi, k, endpoint=False):
            for o in np.linspace(o0, o1, max(2, int((o1-o0)/2)+1)):
                pts.append((c[0]+rr*math.cos(a), c[1]+rr*math.sin(a), o))
    return np.array(pts)
def strip(p1, r1, p2, r2, o0, o1):
    p1, p2 = np.array(p1), np.array(p2); L = np.linalg.norm(p2-p1); out = []
    for t in np.linspace(0, 1, max(2, int(L/2.5))):
        c = p1 + (p2-p1)*t; out.append(disc(c, (r1 + (r2-r1)*t)*0.72 if 0 < t < 1 else (r1 if t == 0 else r2), o0, o1))
    return np.vstack(out)
def rot(c, a):  # rotate (u,v) about c by a (rad); returns function on Nx3
    c = np.array(c); ca, sa = math.cos(a), math.sin(a)
    def f(p):
        p = np.array(p, float); q = p.copy(); d = p[..., :2] - c
        q[..., 0] = c[0] + ca*d[..., 0] - sa*d[..., 1]; q[..., 1] = c[1] + sa*d[..., 0] + ca*d[..., 1]; return q
    return f

th, sh = math.radians(P['thigh_deg']), math.radians(P['shank_deg'])
H = np.zeros(2); K = 70*np.array((math.sin(th), math.cos(th)))
su, nr = np.array((math.sin(sh), math.cos(sh))), np.array((-math.cos(sh), math.sin(sh)))
F = K + 70*su; Pp = K + P['a']*su + P['b']*nr; Ps = K + P['a']*su
C = np.array(P['C']); ca0 = math.radians(P['crank_rest']); T = C + P['r']*np.array((math.cos(ca0), math.sin(ca0)))
Lrod = np.linalg.norm(T - Pp)
mid = 32*np.array((math.sin(th), math.cos(th))); Fa = F - np.array((0, 16.0))*0  # ankle approx at F

parts = {
 'thigh outer plate': strip(H, 12.5, K, 8.5, -3, 1),
 'thigh inner plate': strip(H, 12.5, K, 8.5, -58, -54),
 'thigh brace': disc(mid, 5, -57, 0),
 'shank hub+tube': np.vstack([disc(K, 8, -18, -4), disc(K, 5.5, -53, -17.5)]),
 'shank beam+foot': np.vstack([strip(K, 6.5, F, 7.0, -17, -5), disc(F, 12, -17, -5)]),
 'shank lug': np.vstack([strip(Ps, 5.5, Pp, 5.0, -15, -7), disc(Pp, 5, -7, 16.3)]),
 'crank': np.vstack([strip(C, 9, T, 5.5, 2, 6), disc(C, 9, -3, 2), disc(T, 5.5, 2, 16.3)]),
 'pushrod': strip(T, 5.5, Pp, 5.5, 16.5, 20.5),
}
moves_with = {'thigh outer plate': 'thigh', 'thigh inner plate': 'thigh', 'thigh brace': 'thigh', 'shank hub+tube': 'shank',
              'shank beam+foot': 'shank', 'shank lug': 'shank', 'crank': 'crank', 'pushrod': 'rod'}

# ---- hardware + servo horns (Nov 5): heads, shanks/threads from holes.json, converted to leg coords (FL rest pose) ----
HJ = json.load(open(U + 'dumbo_build/holes.json'))['legs']
Hw0, ef0, eo0, ed0 = leg_frame(1, 1); Rm = np.array([ef0, ed0, eo0])          # rows: u, v, o
def seg(p, axis, r, l0, l1, step=1.0):
    out = []
    for t in np.arange(l0, l1 + 1e-6, step):
        c = p + axis*t
        for rr in np.linspace(0, r, 3):
            k = max(1, int(2*math.pi*rr/1.5))
            for a in np.linspace(0, 2*math.pi, k, endpoint=False):
                out.append((c[0] + rr*math.cos(a), c[1] + rr*math.sin(a), c[2]))
    return np.array(out)
hw = {'thigh': [], 'shank': [], 'crank': []}
for e in HJ:
    if 'FL' not in e['part']: continue
    p = Rm @ (np.array(e['pos']) - Hw0); ax = Rm @ np.array(e['axis'])     # leg coords; only o is along the axis (all axes are +-e_o here except the foot screw)
    shoulder = 'shoulder' in e.get('kind', '')
    if e['size'] == 'M2': rh, hh, rs = 1.9, 2.0, 1.0
    elif shoulder:        rh, hh, rs = 3.5, 3.0, 2.0
    else:                 rh, hh, rs = 2.75, 3.0, 1.5
    L = 12 + 5 if shoulder else e['length']
    # head: from the seat backward (against the axis); in 2D (u,v) + o representation the axis is mostly along o
    pts3 = np.vstack([seg(np.zeros(3), np.array([0, 0, 1.0]), rh, -hh, 0), seg(np.zeros(3), np.array([0, 0, 1.0]), rs, 0, L)])
    # build an orthonormal frame around ax and map
    a = ax/np.linalg.norm(ax); t1 = np.cross(a, [1, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1, 0]); t1 /= np.linalg.norm(t1); t2 = np.cross(a, t1)
    pts = p + pts3[:, :1]*t1 + pts3[:, 1:2]*t2 + pts3[:, 2:3]*a
    own = e['owner'].split()[0].lower(); hw[own].append(pts)
for k in hw:
    if hw[k]: parts[f'{k} hardware'] = np.vstack(hw[k]); moves_with[f'{k} hardware'] = k
parts['hip horn'] = np.vstack([disc(H, 10, -8.5, -3), disc(H, 10, -49, -46)]); moves_with['hip horn'] = 'thigh'
parts['crank horn'] = disc(C, 10, -8.5, -3); moves_with['crank horn'] = 'crank'

def pose(hip, crk):
    """hip, crk in deg (relative to rest). returns dict part -> (N,3) in (u,v,o) or None if 4-bar can't close"""
    Rh = rot(H, math.radians(hip)); Rc = rot(C, math.radians(crk))
    Kh = Rh([*K, 0])[:2]; Tc = Rc([*T, 0])[:2]
    ks = np.linspace(-90, 90, 1801); PR = Rh([*Pp, 0])[:2]
    d = PR - Kh; c, s_ = np.cos(np.radians(ks)), np.sin(np.radians(ks))
    Pk = np.c_[Kh[0] + c*d[0] - s_*d[1], Kh[1] + s_*d[0] + c*d[1]]
    err = np.abs(np.linalg.norm(Pk - Tc, axis=1) - Lrod); ok = err < 0.3
    if not ok.any(): return None
    best = (ks[ok][np.argmin(np.abs(ks[ok]))], 0)
    Rk = rot(Kh, math.radians(best[0]))
    out = {}
    for n, pts in parts.items():
        w = moves_with[n]
        if w == 'thigh': q = Rh(pts)
        elif w == 'shank': q = Rk(Rh(pts))
        elif w == 'crank': q = Rc(pts)
        else:  # pushrod: map rest T->Tc, Pp->Pk rigidly in-plane
            Pk = Rk(Rh([*Pp, 0]))[:2]; a0 = math.atan2(*(Pp - T)[::-1]); a1 = math.atan2(*(Pk - Tc)[::-1])
            q = rot(T, a1 - a0)(pts); q[:, 0] += Tc[0] - T[0]; q[:, 1] += Tc[1] - T[1]
        out[n] = q
    return out

def to_world(q, Hw, e_f, e_o, e_d, fx, fy):
    w = Hw + np.outer(q[:, 0], e_f) + np.outer(q[:, 1], e_d) + np.outer(q[:, 2], e_o)
    if FLIP:  # rotate 180 deg about vertical through the pod centre (hip/crank midpoint)
        pc = Hw + e_f*C[0]/2
        w[:, 0] = 2*pc[0] - w[:, 0]; w[:, 1] = 2*pc[1] - w[:, 1]
    return w

obst = {}
for tag in ('FL', 'FR', 'RL', 'RR'):
    obst[tag] = {'corner': load(f'corner_{tag}_PETG.stl'), 'cage': load(f'pod_cage_{tag}_PETG.stl')}
legs = ((1, 1, 'FL'), (1, -1, 'FR'), (-1, 1, 'RL'), (-1, -1, 'RR'))
# design walking range: hip +-30, crank -60..0 (params note); also check full joint limits
HIPS = np.arange(-30, 31, 5); CRKS = np.arange(-60, 1, 10)   # walking range
for fx, fy, tag in legs:
    Hw, e_f, e_o, e_d = leg_frame(fx, fy); best = {}
    for hip in HIPS:
        for crk in CRKS:
            ps = pose(hip, crk)
            if ps is None: continue
            for n, q in ps.items():
                w = to_world(q, Hw, e_f, e_o, e_d, fx, fy)
                for on, m in obst[tag].items():
                    c = m.clearance(w); k = np.argmin(c)
                    if (n, on) not in best or c[k] < best[(n, on)][0]: best[(n, on)] = (c[k], hip, crk, w[k])
    print(f'=== {tag} {"FLIPPED" if FLIP else "designed"} : min clearance in walking range (hip +-30, crank -60..0) ===')
    for (n, on), (c, h, k, p) in sorted(best.items(), key=lambda x: x[1][0]):
        if c < 10: print(f'  {n:18s} -> {on:6s} {c:4.1f} mm  at hip {h:+d}, crank {k:+d}, point ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})')
