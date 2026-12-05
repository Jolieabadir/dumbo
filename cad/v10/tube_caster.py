"""Casters for the EXISTING frame tubes (Nov 6). Per corner (FL shown; others mirrored):
 ROD  (printed lying down): 11.0 mm rod for the 11.4 mm tube bore at (+-12, +-88), lock-pin holes at z 20 and -10 (lowered coords)
      for the tube's existing 3 mm cross-pin at z 20 (pin through the hole at z 20 = DOWN / rolling; at z -10 = UP 30 mm / walking).
      A 6 mm flange at the bottom sits UNDER the arm; 2 x M3 up through flange + arm, nylocks in pockets on the arm top.
 ARM  (printed top-down, cup facing up): flat 14 x 16 mm arm along a smooth path under the body, ending in the same
      snap-in 20 mm ball cup as the crossbar (opening 19.5, pocket 20.4)."""
import numpy as np, math, os
import manifold3d as mf, trimesh
from shapely.geometry import LineString, Point
from build_corner import cyl, box, poly_prism, to_tm
GROUND = -78.4; BALL_R = 10.0; RISE = 30.0
TX, TY = 12.0, 88.0
ARM_Z0, ARM_Z1 = -62.0, -50.0
FL_Z0 = ARM_Z0 - 6.0                                  # rod flange under the arm
ROD_R, ROD_TOP = 5.5, 30.0
PIN_ZS = (20.0, -10.0)                                # lowered coordinates
BALL = (151.0, 62.0)
WAY = [(TX, TY), (TX, 70.0), (24.0, 54.0), (44.0, 37.0), (70.0, 27.0), (108.0, 24.0), (134.0, 36.0), BALL]
BOLT_D = 16.0                                         # flange bolts 16 mm from the rod axis (outside the tube's r11 footprint)

def smooth(pts, n=200):
    P = np.array(pts, float); P = np.vstack([P[0], P, P[-1]]); out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i-1], P[i], P[i+1], P[i+2]
        for t in np.linspace(0, 1, n // (len(P) - 3), endpoint=False):
            out.append(0.5*((2*p1) + (-p0 + p2)*t + (2*p0 - 5*p1 + 4*p2 - p3)*t*t + (-p0 + 3*p1 - 3*p2 + p3)*t**3))
    out.append(P[-2]); return np.array(out)

PATH = smooth(WAY)
d0 = PATH[1] - PATH[0]; d0 /= np.linalg.norm(d0)          # arm direction leaving the rod
BOLTS = [(TX + d0[0]*BOLT_D, TY + d0[1]*BOLT_D), (TX - d0[0]*BOLT_D*0 + d0[1]*BOLT_D, TY - d0[1]*BOLT_D*0 - d0[0]*BOLT_D)]

def sph(c, r): return mf.Manifold.sphere(r, 64).translate(list(c))
def hexz(c, z0, z1, af=5.8):
    side = af/math.sqrt(3); out = None
    from build_corner import obox
    for k in range(3):
        t = math.radians(60*k); b = obox((c[0], c[1], (z0+z1)/2), (math.cos(t), math.sin(t), 0), (-math.sin(t), math.cos(t), 0), side, af, z1 - z0)
        out = b if out is None else out + b
    return out

CUP_TOP = ARM_Z0                                   # puck top face = arm bottom face
PUCK_BOLTS = None

def arm():
    """rod + arm, one piece. Prints with the arm's bottom face on the bed and the rod standing up."""
    global PUCK_BOLTS
    line = LineString(PATH)
    outline = line.buffer(7.0, 32).union(Point(*BALL).buffer(17.0, 64))
    a = poly_prism(outline, ARM_Z0, ARM_Z1)
    a = a + cyl((TX, TY, ARM_Z0), ROD_R, (TX, TY, ROD_TOP)) + cyl((TX, TY, ARM_Z1), 8.0, (TX, TY, ARM_Z1 + 4.0), ROD_R)   # rod + taper
    a = a + sph((TX, TY, ROD_TOP), ROD_R) - box(TX-10, TX+10, TY-10, TY+10, ROD_TOP + 1.5, ROD_TOP + 20)               # rounded top
    for z in PIN_ZS: a = a - cyl((TX, TY - 10, z), 1.7, (TX, TY + 10, z))                                               # 3.4 mm pin holes
    dn = PATH[-1] - PATH[-6]; dn /= np.linalg.norm(dn); pn = np.array([-dn[1], dn[0]])
    PUCK_BOLTS = [tuple(np.array(BALL) + pn*12.6), tuple(np.array(BALL) - pn*12.6)]
    a = a - sph((BALL[0], BALL[1], GROUND + BALL_R), BALL_R + 0.2)                                                  # top of the ball pocket
    for bx, by in PUCK_BOLTS:
        a = a - cyl((bx, by, ARM_Z0 - 1), 1.7, (bx, by, ARM_Z1 + 1)) - hexz((bx, by), ARM_Z1 - 4.5, ARM_Z1 + 0.1)        # nylock pockets on top
    return a

def rod(): return arm()

def puck():
    """retaining ring: lower part of the 20 mm ball pocket (same 19.5 mm lip that held the balls), 40 mm disc, 2 x M3x20 up into the arm. Prints flat face down."""
    if PUCK_BOLTS is None: arm()
    bc = (BALL[0], BALL[1], GROUND + BALL_R)
    top = cyl((BALL[0], BALL[1], CUP_TOP - 4.0), 17.0, (BALL[0], BALL[1], CUP_TOP))
    p = top + sph(bc, 12.5)
    p = p - box(bc[0]-14, bc[0]+14, bc[1]-14, bc[1]+14, bc[2]-14, bc[2]-3.0) - sph(bc, BALL_R + 0.2)
    p = p - box(bc[0]-20, bc[0]+20, bc[1]-20, bc[1]+20, CUP_TOP, CUP_TOP + 20)
    for bx, by in PUCK_BOLTS: p = p - cyl((bx, by, bc[2]), 1.7, (bx, by, CUP_TOP + 1))
    return p

def ball(raised=False):
    return sph((BALL[0], BALL[1], GROUND + BALL_R + (RISE if raised else 0)), BALL_R)

def mirror(m, fx, fy):
    T = [[fx, 0, 0, 0], [0, fy, 0, 0], [0, 0, 1, 0]]; return m.transform(T)

def parts(fx, fy, raised=False):
    a, r, b = arm(), puck(), ball()
    if raised: a, r, b = a.translate([0, 0, RISE]), r.translate([0, 0, RISE]), b.translate([0, 0, RISE])
    return mirror(a, fx, fy), mirror(r, fx, fy), mirror(b, fx, fy)

if __name__ == '__main__':
    a, p = arm(), puck()
    print('arm length', round(LineString(PATH).length), 'mm | rod+arm', to_tm(a).is_watertight, round(a.volume()/1000, 1), 'cm3 | puck', to_tm(p).is_watertight, round(p.volume()/1000, 1), 'cm3 | overlap', round((a ^ p).volume(), 2))
