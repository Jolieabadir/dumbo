"""Dumbo leg web (Nov 19, concept 4). One flat TPU piece per leg, held on with small zip ties (no glue, no screws).
 arm    - ONE tapering ridge with a row of suction cups, hip -> foot: lies on the pushrod, then carries on down the lower web to the ankle
 web    - continuous 0.4 mm sheet both sides of the arm; the upper part bridges pushrod -> thigh and is cut for the widest that gap gets
          (so it hangs slack and folds on printed creases, never pulls); the lower part (knee -> ankle) sits on three points of the shank
          and never changes shape
 ties   - slot pairs for 2.5 mm zip ties: 2 round the pushrod, 2 round the thigh's outer plate, 1 round the shank above the foot.
          The two holes that drop over the pushrod's bolt heads keep the arm from sliding.
Flat coords: X = s along the pushrod from the crank-tip pivot, Y = toward the front (thigh side). hand=-1 mirrors Y."""
import numpy as np, math, os, sys
import manifold3d as mf, trimesh
from shapely.geometry import LineString, Point, Polygon, MultiPolygon, box as sbox
from shapely.ops import unary_union
from shapely import affinity
import kin
ROD = kin.ROD; HEAD_R = 4.3; ROD_HW = 5.5
S_A = [6, 18, 30, 42, 54, 66]; R_B = [35, 41.2, 47.4, 53.6, 59.8, 66]; PAD_HW = 4.0
MEM_T, CREASE_T, HEM_T = 0.4, 0.2, 0.8
SLACK = 1.04
ANK_S, ANK_W, ANK_O = 47.0, 3.0, -5.5          # ankle: mm down the shank from the knee, mm rearward of the knee->foot line, depth of the shank's outer surface
TIE_W, TIE_T = 3.4, 1.5                        # slot for a 2.5 mm zip tie
SPINE_TIES = (19.0, 52.0); THIGH_TIES = ((43.0, 8.4), (60.0, 7.6))     # (mm from hip, slot offset from the plate's centre line)
def gap_range():
    rows = []
    for th in np.arange(-12, 30.1, 3):
        for knee in np.arange(0, 50.1, 5):
            p = kin.pose(th, th - knee)
            if p is None or not (53.5 - 62 <= p['crank'] <= 53.5 + 62): continue
            ax = (p['Pp'] - p['T'])/ROD; fr = np.array([-ax[1], ax[0]]); fr = fr if fr[0] > 0 else -fr
            td = p['K']/70; tf = np.array([-td[1], td[0]]); tf = tf if tf[0] > 0 else -tf
            rows.append([math.hypot(np.linalg.norm((p['T'] + ax*s + fr*ROD_HW) - (td*r - tf*PAD_HW)), 19.5) for s, r in zip(S_A, R_B)])
    A = np.array(rows); return A.min(0), A.max(0)
GMIN, GMAX = gap_range()
def lower_lengths():
    p = kin.pose(15, -14); K, Pp = p['K'], p['Pp']; An = K + ANK_S*p['su'] + ANK_W*p['nr']
    return (math.sqrt(np.sum((Pp - K)**2) + 19.5**2), math.sqrt(np.sum((Pp - An)**2) + (20.5 - ANK_O)**2), math.sqrt(np.sum((K - An)**2) + (1.0 - ANK_O)**2))
def layout():
    A = np.array([(s, ROD_HW) for s in S_A], float); L1, L6 = GMAX[0]*SLACK, GMAX[-1]*SLACK; span = R_B[-1] - R_B[0]; best = None
    for a in np.arange(0, 16, 0.05):
        B1 = np.array([S_A[0] + a, ROD_HW + math.sqrt(L1**2 - a*a)]); B6 = np.array([S_A[-1] - a, ROD_HW + math.sqrt(L6**2 - a*a)])
        e = abs(np.linalg.norm(B6 - B1) - span)
        if best is None or e < best[0]: best = (e, B1, B6)
    _, B1, B6 = best; d = (B6 - B1)/np.linalg.norm(B6 - B1)
    return A, np.array([B1 + d*(r - R_B[0]) for r in R_B]), d
def arc(p, q, sag, k=40):
    p, q = np.array(p, float), np.array(q, float); e = q - p; n = np.array([-e[1], e[0]])/np.linalg.norm(e)
    return [tuple(p + e*t + n*sag*4*t*(1 - t)) for t in np.linspace(0, 1, k)]
def arc_to(p, q, sag, toward):
    a = arc(p, q, abs(sag)); b = arc(p, q, -abs(sag)); t = np.array(toward, float)
    ca = np.linalg.norm(np.array(a[len(a)//2]) - t) < np.linalg.norm(np.array(b[len(b)//2]) - t)
    return a if (ca == (sag > 0)) else b
def slot_pair(c, along, half):
    """two tie slots either side of a link: c = point on the link's centre line, along = unit vector along the link"""
    c = np.array(c, float); al = np.array(along, float); ac = np.array([-al[1], al[0]]); out = []
    for sgn in (1, -1):
        m = c + ac*half*sgn; out.append(Polygon([tuple(m + al*TIE_W/2*i + ac*TIE_T/2*j) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]))
    return unary_union(out), LineString([c - ac*half, c + ac*half]).buffer(TIE_W/2 + 0.3, cap_style=2)
def flat(hand=1):
    A, B, d = layout(); n = np.array([-d[1], d[0]])
    s0, s1 = np.array([-5.0, 0.0]), np.array([ROD + 5.0, 0.0])
    padc = LineString([B[0] + n*PAD_HW - d*3, B[-1] + n*PAD_HW + d*3]); pad = padc.buffer(PAD_HW, 24); p0, p1 = np.array(padc.coords[0]), np.array(padc.coords[1])
    cen = (s0 + s1 + p0 + p1)/4
    web = Polygon([tuple(s0)] + arc_to(s0, p0, 6.0, cen) + [tuple(p1), tuple(s1)])
    # lower web: the two pivots in the flat, then the ankle by its real distances from them
    Pf = np.array([ROD, 0.0]); Kf = B[0] + d*(70.0 - R_B[0]) + n*PAD_HW; dPK, dPA, dKA = lower_lengths(); kf_gap = np.linalg.norm(Kf - Pf)
    rP, rK = dPA*1.03, dKA*1.03*max(1.0, kf_gap/dPK)
    e = (Kf - Pf)/kf_gap; a = (rP**2 - rK**2 + kf_gap**2)/(2*kf_gap); h = math.sqrt(max(rP**2 - a*a, 0)); nn = np.array([-e[1], e[0]])
    An = max((Pf + a*e + h*nn, Pf + a*e - h*nn), key=lambda q: q[0]); c_low = (Pf + Kf + An)/3
    # the arm: on the pushrod, then (after a short web-only hinge at the lower pivot) tapering down to the ankle
    arm_up_c = LineString([tuple(s0), tuple(s1)]); arm_up = arm_up_c.buffer(ROD_HW + 0.6, 24)
    u_lo = (An - Pf)/np.linalg.norm(An - Pf); lo0 = Pf + u_lo*(HEAD_R + 4.8); lo1 = An + u_lo*7.0; Llo = np.linalg.norm(lo1 - lo0)
    lo_hw = lambda t: 5.2 - 2.0*t
    arm_lo = lambda ins=0.0: unary_union([Point(*(lo0 + (lo1 - lo0)*t)).buffer(max(lo_hw(t) - ins, 0.3), 20) for t in np.linspace(0, 1, 60)])
    sr = np.array([ROD + 3.0, -(ROD_HW + 0.5)]); pf = Kf + n*(PAD_HW - 0.5) + d*2.0; tip = lo1 + u_lo*2.0
    side = np.array([-u_lo[1], u_lo[0]])
    low = Polygon([tuple(pf), tuple(p1), tuple(s1), tuple(sr)] + arc_to(sr, tip - side*5, 3.0, c_low)[:-1] + [tuple(tip - side*5), tuple(tip + side*5)] + arc_to(tip + side*5, pf, 4.5, c_low)[1:])
    rear = Polygon(arc_to(s0 + (6, 0), s1 - (6, 0), -11.0, cen)); front = Polygon(arc_to(p0 + d*4, p1 - d*4, -8.0, cen))
    # zip-tie slots
    slots, grooves = [], []
    for s in SPINE_TIES: a_, b_ = slot_pair((s, 0), (1, 0), ROD_HW + 1.6); slots.append(a_); grooves.append(b_)
    for r, off in THIGH_TIES: a_, b_ = slot_pair(B[0] + d*(r - R_B[0]) + n*PAD_HW, d, off); slots.append(a_); grooves.append(b_)
    a_, b_ = slot_pair(An, u_lo, 5.5 + 1.4); slots.append(a_); grooves.append(b_)
    slots = unary_union(slots); grooves = unary_union(grooves); rims = slots.buffer(1.3, 8)
    mem = unary_union([web, low, rear, front, arm_up, pad, arm_lo(), rims]).buffer(1.0, 16).buffer(-1.0, 16)
    hem = unary_union([mem.exterior.buffer(0.9, 8).intersection(mem), rims])
    creases = unary_union([LineString([s0 + (p0 - s0)*f + np.array([4, 0]), s1 + (p1 - s1)*f - np.array([4, 0])]).buffer(0.5, 4) for f in (1/3, 2/3)]).intersection(mem.buffer(-1.5)).difference(rims)
    holes = unary_union([Point(0, 0).buffer(HEAD_R, 32), Point(ROD, 0).buffer(HEAD_R, 32), slots])
    # suction cups: one row down the arm, shrinking toward the foot
    cups = []
    for s in np.arange(9.0, ROD - 7.5, 7.4):
        if min(abs(s - t) for t in SPINE_TIES) > 4.8: cups.append((np.array([s, 0.0]), 3.0, 'up'))
    for t in np.linspace(0.06, 0.94, 7):
        c = lo0 + (lo1 - lo0)*t
        if np.linalg.norm(c - An) > 4.6: cups.append((c, max(lo_hw(t) - 1.5, 1.5), 'lo'))
    L = dict(mem=mem, hem=hem, creases=creases, arm_up=arm_up, arm_up_c=arm_up_c, arm_lo=arm_lo, pad=pad, padc=padc, holes=holes, slots=slots, grooves=grooves, cups=cups,
             A=A, B=B, d=d, n=n, s0=s0, s1=s1, p0=p0, p1=p1, cen=cen, An=An, Pf=Pf, Kf=Kf, sr=sr, pf=pf, tip=tip, side=side, lo0=lo0, lo1=lo1, u_lo=u_lo, kf_gap=kf_gap, dPK=dPK, hand=hand)
    return L
def prism(poly, z0, z1):
    out = mf.Manifold()
    if poly.is_empty: return out
    for p in ([poly] if isinstance(poly, Polygon) else [g for g in poly.geoms if isinstance(g, Polygon)]):
        loops = [np.array(p.exterior.coords)[:-1]] + [np.array(r.coords)[:-1] for r in p.interiors]
        out = out + mf.CrossSection([l.tolist() for l in loops], mf.FillRule.EvenOdd).extrude(z1 - z0).translate([0, 0, z0])
    return out
ARM_T = 2.4
def solid(hand=1):
    L = flat(1)
    m = prism(L['mem'], 0, CREASE_T) + prism(L['mem'].difference(L['creases']), CREASE_T - 0.01, MEM_T) + prism(L['hem'], 0, HEM_T)
    up = L['arm_up_c']
    arm = mf.Manifold()
    for z0, z1, ins in ((0, 1.2, 0.0), (1.19, 1.8, 0.6), (1.79, ARM_T, 1.5)): arm = arm + prism(up.buffer(ROD_HW + 0.6 - ins, 24), z0, z1)
    for z0, z1, ins in ((0, 1.0, 0.0), (0.99, 1.5, 0.6), (1.49, 1.9, 1.4)): arm = arm + prism(L['arm_lo'](ins), z0, z1)
    arm = arm + prism(L['pad'], 0, 1.0) + prism(L['pad'].buffer(-0.8), 0.99, 1.4)
    arm = arm - prism(L['grooves'], 1.0, 10)                                   # a flat channel across each ridge where a tie sits
    m = m + arm
    for c, r, where in L['cups']:                                              # cup = raised rim with a dished middle
        zt = ARM_T if where == 'up' else 1.9
        m = m + prism(Point(*c).buffer(r, 24).difference(Point(*c).buffer(r*0.55, 16)), zt - 0.4, zt + 1.0) + prism(Point(*c).buffer(r*0.55, 16).difference(Point(*c).buffer(r*0.25, 12)), zt - 0.4, zt + 0.4)
    m = m - prism(L['holes'], -1, 10)
    if hand < 0: m = m.mirror([0, 1, 0])
    return m
def to_tm(m):
    m = m.simplify(0.005); me = m.to_mesh(); t = trimesh.Trimesh(np.array(me.vert_properties)[:, :3], np.array(me.tri_verts), process=False); t.fix_normals(); return t
if __name__ == '__main__':
    o = sys.argv[1] if len(sys.argv) > 1 else 'out'; os.makedirs(o, exist_ok=True)
    L = flat(1); print('upper gap min', GMIN.round(1), '\nupper gap max', GMAX.round(1), '\nflat web span ', np.linalg.norm(L['B'] - L['A'], axis=1).round(1))
    print('knee pivot to pushrod pivot: real', round(L['dPK'], 1), 'flat', round(L['kf_gap'], 1), '| lower web sides real (Pp-ankle, K-ankle)', np.round(lower_lengths()[1:], 1), '| cups', len(L['cups']))
    for hand, tag in ((1, 'A_FL_RR'), (-1, 'B_FR_RL')):
        s = solid(hand); t = to_tm(s); t.vertices -= [t.bounds[:, 0].mean(), t.bounds[:, 1].mean(), 0]
        print(tag, 'watertight', t.is_watertight, 'bodies', len(t.split(only_watertight=False)), t.extents.round(1), round(abs(s.volume())/1000*1.21, 1), 'g TPU')
        t.export(f'{o}/leg_web_{tag}_x2_TPU.stl')
