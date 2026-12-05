"""Casters for the CURRENT (v9) frame, Nov 5 2026.
One bracket per end (nose / tail) bolted UNDER the plate, replacing that end's splice plate:
  - uses the 2 splice holes (x ±110, y ±5) + 2 new holes at (x ±128, y ±12), drilled/melted using the bracket as the guide;
  - two cheeks (a clevis) hang down and carry a pivot bolt (M3, along y) at P;
fold-down T-arm per end: hub on the pivot, a 16 x 16 arm down/out to a 14 x 16 crossbar with a 20 mm steel ball in a cup at
each end (x ±170, y ±55). A lock bolt through cheeks + hub at radius LOCK_R holds it DOWN (rolling) or swung UP 30 deg (walking).
Robot coords (mm), ground z = -78.4, plate z 52..56."""
import numpy as np, math, os
import manifold3d as mf
import trimesh
from build_corner import cyl, box, obox, to_tm, ellipse_cs
from frame_common import *

GROUND = -78.4; BALL_R = 10.0
P = np.array([126.0, 0.0, 22.0])           # pivot (hub top z 41, 3 mm under the pad) (front end; rear = mirrored in x)
BALL = np.array([170.0, 55.0, GROUND + BALL_R])
LIFT_DEG = 30.0                             # swing up for walking
LOCK_R = 14.0
HUB_R, HUB_W = 19.0, 20.0                   # hub radius, width (y)
CHEEK_T, GAP = 6.5, 0.3                     # cheek thickness, side clearance hub<->cheek
PAD_Z0, PAD_Z1 = 44.0, 52.0
HOLES = [(110.0, 5.0), (110.0, -5.0), (128.0, 12.0), (128.0, -12.0)]
ARM_W, ARM_H = 16.0, 16.0
BAR_W, BAR_H = 14.0, 16.0

def sph(c, r): return mf.Manifold.sphere(r, 64).translate(list(c))

def roty(m, ang_deg, about):
    """rotate manifold about the y-axis through point 'about' (positive = x toward +z... we use: + swings the arm forward/up)"""
    a = math.radians(ang_deg); c, s = math.cos(a), math.sin(a)
    # rotation that takes (x, z) relative to the pivot: x' = c*x - s*z, z' = s*x + c*z  (for +a, a point below the pivot moves forward (+x))
    R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    t = np.array(about) - R @ np.array(about)
    return m.transform(np.c_[R, t].tolist())

def mirror_x(m): return m.transform([[-1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]])

def lock_angles():
    """angles (deg, in the bracket frame, measured like roty) of the lock hole relative to the pivot: lowered and raised.
    The hub hole sits at angle A0 (lowered) in the arm; the cheeks get holes at A0 and A0 + LIFT."""
    return 135.0, 135.0 + LIFT_DEG          # hub hole up-and-behind the pivot (away from the arm, clear of the pad)

def lock_pt(ang):
    a = math.radians(ang)                    # 0 deg = +x, 90 deg = +z (up)
    return np.array([P[0] + LOCK_R*math.cos(a), 0.0, P[2] + LOCK_R*math.sin(a)])

def bracket():
    ys = HUB_W/2 + GAP
    # pad: hull of bolt bosses + a block over the clevis, clipped inside the ring (inner ellipse) and |y| <= 20
    bosses = [cyl((x, y, PAD_Z0), 6.0, (x, y, PAD_Z1)) for x, y in HOLES]
    bosses.append(box(P[0] - 16, P[0] + 12, -(ys + CHEEK_T), ys + CHEEK_T, PAD_Z0, PAD_Z1))
    pad = mf.Manifold.batch_hull(bosses)
    pad = pad ^ (ellipse_cs(EA - 4.6, EB - 4.6).extrude(40).translate([0, 0, 30])) ^ box(0, 200, -20, 20, 0, 100)
    # cheeks: plate y in [ys, ys+CHEEK_T] each side, outline = hull(pad strip, disc around the pivot)
    cheeks = None
    for sgn in (1, -1):
        y0, y1 = sgn*ys, sgn*(ys + CHEEK_T)
        disc = cyl((P[0], y0, P[2]), HUB_R + 3.0, (P[0], y1, P[2]))
        strip = box(P[0] - 18, P[0] + 10, min(y0, y1), max(y0, y1), PAD_Z0 - 0.5, PAD_Z0 + 1)
        ch = mf.Manifold.batch_hull([disc, strip])
        cheeks = ch if cheeks is None else cheeks + ch
    b = pad + cheeks
    # holes: 4 x M3 up through pad (nylock on top of the frame plate); pivot M3; lock M3 at lowered + raised positions
    for x, y in HOLES: b = b - cyl((x, y, PAD_Z0 - 1), 1.7, (x, y, PAD_Z1 + 1))
    b = b - cyl((P[0], -40, P[2]), 1.7, (P[0], 40, P[2]))
    for ang in lock_angles():
        q = lock_pt(ang); b = b - cyl((q[0], -40, q[2]), 1.7, (q[0], 40, q[2]))
    # head / nut recesses on the cheek outer faces so the M3 heads don't stick out more than needed
    for q in [P] + [lock_pt(a) for a in lock_angles()]:
        for sgn in (1, -1):
            b = b - cyl((q[0], sgn*(ys + CHEEK_T - 2.0), q[2]), 3.1, (q[0], sgn*(ys + CHEEK_T + 1), q[2]))
    return b

def tarm(raised=False):
    hub = cyl((P[0], -HUB_W/2, P[2]), HUB_R, (P[0], HUB_W/2, P[2]))
    C = np.array([BALL[0], 0.0, BALL[2] + BALL_R + BAR_H/2])          # crossbar centre, sits on the cups
    d = C - P; L = np.linalg.norm(d); u = d/L
    arm = obox((P + C)/2, u, (0, 1, 0), L, ARM_W, ARM_H)
    bar = obox(C, (0, 1, 0), (1, 0, 0), 2*BALL[1] + BAR_W, BAR_W, BAR_H)
    m = hub + arm + bar
    for sgn in (1, -1):
        bc = np.array([BALL[0], sgn*BALL[1], BALL[2]])
        cup = sph(bc, 12.5) - sph(bc, BALL_R + 0.2) - box(bc[0]-14, bc[0]+14, bc[1]-14, bc[1]+14, bc[2]-14, bc[2]-3.0)
        m = m + cup - sph(bc, BALL_R + 0.2)
    m = m - cyl((P[0], -40, P[2]), 1.7, (P[0], 40, P[2]))
    q = lock_pt(lock_angles()[0]); m = m - cyl((q[0], -40, q[2]), 1.7, (q[0], 40, q[2]))
    balls = sph((BALL[0], BALL[1], BALL[2]), BALL_R) + sph((BALL[0], -BALL[1], BALL[2]), BALL_R)
    if raised: m, balls = roty(m, LIFT_DEG, P), roty(balls, LIFT_DEG, P)
    return m, balls

def hexprism_z(c, z0, z1, af=5.8):
    side = af/math.sqrt(3); out = None
    for k in range(3):
        t = math.radians(60*k); d1 = (math.cos(t), math.sin(t), 0); d2 = (-math.sin(t), math.cos(t), 0)
        b = obox((c[0], c[1], (z0+z1)/2), d1, d2, side, af, z1 - z0); out = b if out is None else out + b
    return out

SPLIT_W = 20.0            # arm width = hub width, so the arm part prints flat on a hub face
JOINT_BOLTS = [(BALL[0], 5.5), (BALL[0], -5.5)]
PAD_T = 6.0

def tarm_split(raised=False):
    """Nov 6: the T-arm in two printable pieces. ARM = hub + arm + a 6 mm pad that sits on top of the crossbar;
    BAR = crossbar + cups. Joined by 2 x M3x20 down through the pad and bar into nylocks in hex pockets under the bar."""
    hub = cyl((P[0], -HUB_W/2, P[2]), HUB_R, (P[0], HUB_W/2, P[2]))
    bar_c = np.array([BALL[0], 0.0, BALL[2] + BALL_R + BAR_H/2]); bar_top = bar_c[2] + BAR_H/2
    pad_c = np.array([BALL[0], 0.0, bar_top + PAD_T/2])
    d = pad_c - P; L = np.linalg.norm(d); u = d/L
    arm = obox((P + pad_c)/2, u, (0, 1, 0), L, SPLIT_W, ARM_H)
    pad = box(BALL[0] - 12, BALL[0] + 12, -SPLIT_W/2, SPLIT_W/2, bar_top, bar_top + PAD_T)
    armp = (hub + arm + pad) - box(BALL[0] - 30, BALL[0] + 30, -30, 30, bar_top - 40, bar_top)    # nothing of the arm below the bar top
    armp = armp - cyl((P[0], -40, P[2]), 1.7, (P[0], 40, P[2]))
    q = lock_pt(lock_angles()[0]); armp = armp - cyl((q[0], -40, q[2]), 1.7, (q[0], 40, q[2]))
    bar = obox(bar_c, (0, 1, 0), (1, 0, 0), 2*BALL[1] + BAR_W, BAR_W, BAR_H)
    for sgn in (1, -1):
        bc = np.array([BALL[0], sgn*BALL[1], BALL[2]])
        cup = sph(bc, 12.5) - sph(bc, BALL_R + 0.2) - box(bc[0]-14, bc[0]+14, bc[1]-14, bc[1]+14, bc[2]-14, bc[2]-3.0)
        bar = bar + cup - sph(bc, BALL_R + 0.2)
    for x, y in JOINT_BOLTS:
        hole = cyl((x, y, bar_c[2] - 20), 1.7, (x, y, bar_top + PAD_T + 1))
        armp = armp - hole; bar = bar - hole
        bar = bar - hexprism_z((x, y), bar_c[2] - BAR_H/2 - 0.1, bar_c[2] - BAR_H/2 + 7.0)          # nylock pocket, 7 deep, from below
    balls = sph((BALL[0], BALL[1], BALL[2]), BALL_R) + sph((BALL[0], -BALL[1], BALL[2]), BALL_R)
    if raised: armp, bar, balls = roty(armp, LIFT_DEG, P), roty(bar, LIFT_DEG, P), roty(balls, LIFT_DEG, P)
    return armp, bar, balls

def parts(end, raised=False):
    """end = +1 front, -1 rear"""
    b = bracket(); a, balls = tarm(raised)
    if end < 0: b, a, balls = mirror_x(b), mirror_x(a), mirror_x(balls)
    return b, a, balls

if __name__ == '__main__':
    OUT = '/home/claude/dumbo_v9c'; os.makedirs(OUT, exist_ok=True)
    for end, nm in ((1, 'front'), (-1, 'rear')):
        b, a, _ = parts(end)
        for pn, m in (('caster_bracket', b), ('caster_tarm', a)):
            t = to_tm(m); print(nm, pn, t.is_watertight, round(t.volume/1000, 1), 'cm3', (t.bounds[1]-t.bounds[0]).round(1))
