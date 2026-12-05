"""Dumbo leg skin (Nov 19, second concept): ONE flat TPU piece per leg that makes the linkage read as a single tentacle.
 spine  - glues to the pushrod's outer face (bolt-head holes locate it), tapers into a tip past the lower pivot
 pad    - glues to the outer face of the thigh's outer plate, below the crank's sweep
 web    - serpentine strands with sucker-ring nodes between spine and pad; they straighten / fold as the gap changes
Flat coords: X = s along the pushrod from the crank-tip pivot, Y = toward the front of the leg (the thigh side). hand=-1 mirrors Y."""
import numpy as np, math, os, sys
import manifold3d as mf, trimesh
from shapely.geometry import LineString, Point, Polygon, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity
import kin

ROD = kin.ROD; HEAD_R = 4.3
S_A = [8, 20, 32, 44, 56, 66]                 # web stations along the pushrod (front edge, Y = +5.5)
R_B = [24, 33, 42, 51, 60, 66]                # matching stations along the thigh from the hip (rear edge of the pad)
PAD_HW = 4.5                                  # thigh pad half width
L_FLAT = None                                 # filled by layout()
STRAND_W, STRAND_T = 1.3, 0.8
PAD_T, SPINE_T = 1.4, 1.4
def layout():
    """flat positions of the web anchors: A_i on the spine edge, B_i on the pad edge"""
    A = np.array([(s, 5.5) for s in S_A], float)
    a = 6.6; L1, L5 = 18.5, 27.5
    B1 = np.array([S_A[0] + a, 5.5 + math.sqrt(L1**2 - a*a)]); B5t = np.array([S_A[-1] - a, 5.5 + math.sqrt(L5**2 - a*a)])
    d = (B5t - B1)/np.linalg.norm(B5t - B1)
    B = np.array([B1 + d*(r - R_B[0]) for r in R_B]); return A, B, d
def serp(p, q, n=3, amp=2.9, k=60):
    p, q = np.array(p, float), np.array(q, float); e = q - p; L = np.linalg.norm(e); e /= L; nn = np.array([-e[1], e[0]])
    t = np.linspace(0, 1, k*n); win = np.clip(np.minimum(t, 1 - t)*6, 0, 1)
    return np.array([p + e*L*ti + nn*amp*wi*math.sin(2*math.pi*n*ti) for ti, wi in zip(t, win)])
def spine_centre():
    cl = [(s, -0.8) for s in np.arange(-4.0, ROD + 0.01, 1.0)]
    x, y, ang = ROD, -0.8, 0.0
    for i in range(44):                                           # tip: swings toward the front, then a small curl back
        ang += math.radians(1.9 if i < 20 else -(2.5 + 0.55*(i - 20))); x += math.cos(ang); y += math.sin(ang); cl.append((x, y))
    cl = np.array(cl); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(cl, axis=0), axis=1))]; return cl, d
def spine_hw(q, Ltot):
    base = 6.7 + 0.6*math.sin(q/Ltot*math.pi*2.4); tip = max(0.0, (q - 0.60*Ltot)/(0.40*Ltot))
    return max(base*(1 - tip**1.25) + 1.5*tip, 1.5)
def flat(hand=1):
    """returns dict of shapely layers: spine outlines by height, pad, strands, rings, suckers, holes"""
    A, B, d = layout(); cl, q = spine_centre(); Lt = q[-1]
    sp = lambda ins: unary_union([Point(*p).buffer(max(spine_hw(qq, Lt) - ins, 0.4), 20) for p, qq in zip(cl, q) if spine_hw(qq, Lt) - ins > 0.4])
    n = np.array([-d[1], d[0]])
    padc = LineString([B[0] + n*PAD_HW - d*3, B[-1] + n*PAD_HW + d*3]); pad = padc.buffer(PAD_HW, 16)
    strands, rings, cores = [], [], []
    for a, b in zip(A, B):
        a2 = a - (0, 1.0); pts = serp(a2, b + n*1.0); strands.append(LineString(pts).buffer(STRAND_W/2, 6))
        m = (a2 + b + n*1.0)/2; rings.append(Point(*m).buffer(3.0, 24)); cores.append(Point(*m).buffer(1.5, 16))
    suck = []
    qq = 9.0
    while qq < Lt - 5:                                            # sucker rings down the spine
        i = int(np.searchsorted(q, qq)); p = cl[i]; r = min(2.6, spine_hw(qq, Lt) - 1.3)
        if r > 0.9 and min(np.hypot(*(p - (0, 0))), np.hypot(*(p - (ROD, 0)))) > HEAD_R + r + 0.8: suck.append((Point(*p).buffer(r, 20).difference(Point(*p).buffer(r*0.45, 12)), spine_hw(qq, Lt)))
        qq += max(2*r + 1.5, 3.6)
    for k in range(5): pp = np.array(padc.interpolate(4 + k*8.5).coords[0]); suck.append((Point(*pp).buffer(2.2, 20).difference(Point(*pp).buffer(1.0, 12)), 0))
    holes = unary_union([Point(0, 0).buffer(HEAD_R, 32), Point(ROD, 0).buffer(HEAD_R, 32)])
    L = dict(sp=sp, pad=pad, strands=unary_union(strands), rings=unary_union(rings), cores=unary_union(cores), suck=suck, holes=holes, A=A, B=B, d=d, n=n, padc=padc)
    if hand < 0:
        f = lambda g: affinity.scale(g, 1, -1, origin=(0, 0))
        L.update(pad=f(L['pad']), strands=f(L['strands']), rings=f(L['rings']), cores=f(L['cores']), suck=[(f(g), h) for g, h in suck], holes=f(holes)); sp0 = sp; L['sp'] = lambda ins: f(sp0(ins))
    return L
def prism(poly, z0, z1):
    if poly.is_empty: return mf.Manifold()
    polys = [poly] if isinstance(poly, Polygon) else [g for g in poly.geoms if isinstance(g, Polygon)]; out = mf.Manifold()
    for p in polys:
        loops = [np.array(p.exterior.coords)[:-1]] + [np.array(r.coords)[:-1] for r in p.interiors]
        out = out + mf.CrossSection([l.tolist() for l in loops], mf.FillRule.EvenOdd).extrude(z1 - z0).translate([0, 0, z0])
    return out
def solid(hand=1):
    L = flat(hand); sp = L['sp']
    m = prism(sp(0.0), 0, SPINE_T) + prism(sp(0.7), SPINE_T - 0.01, 2.1) + prism(sp(1.6), 2.09, 2.7) + prism(sp(2.8), 2.69, 3.1)
    m = m + prism(L['pad'], 0, PAD_T) + prism(L['strands'], 0, STRAND_T) + prism(L['rings'].difference(L['cores']), 0, 1.4)
    for g, hw in L['suck']:
        zt = 3.1 if hw > 5.0 else (2.1 if hw > 0 else PAD_T); m = m + prism(g, zt - 0.3, zt + 0.8)
    return m - prism(L['holes'], -1, 10)
def to_tm(m):
    m = m.simplify(0.01); me = m.to_mesh(); return trimesh.Trimesh(np.array(me.vert_properties)[:, :3], np.array(me.tri_verts), process=False)
if __name__ == '__main__':
    o = sys.argv[1] if len(sys.argv) > 1 else 'out'; os.makedirs(o, exist_ok=True)
    A, B, d = layout(); print('flat strand spans', np.round(np.linalg.norm(B - A, axis=1), 1))
    for hand, tag in ((1, 'A_FL_RR'), (-1, 'B_FR_RL')):
        s = solid(hand); t = to_tm(s); t.vertices -= [t.bounds[:, 0].mean(), t.bounds[:, 1].mean(), 0]
        print(tag, 'watertight', t.is_watertight, 'bodies', len(t.split(only_watertight=False)), np.round(t.extents, 1), round(s.volume()/1000*1.21, 1), 'g TPU')
        t.export(f'{o}/leg_skin_{tag}_x2_TPU.stl')
