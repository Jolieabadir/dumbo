"""v10 caster (Nov 5 pm): upward bolt-on tube + one-piece rod/arm/cup, per corner (mirrored).
Robot coords, mm. Ground z = -78.4. Plate z 52..56.
 tube : flange disc r20 x 4 on the plate top (notched around the mantle boss), 3 x M3 (head below the plate, nylock on top),
        tube OD 24 / bore 14.4 from z 56 to TUBE_TOP; lock-pin hole 3.2 along y at z PIN_Z.
 rod  : 14 mm, vertical at (CX, CY); lowered = ball on the ground; raised = RISE mm up (walking mode).
 arm  : horizontal 14 wide x 16 deep beam from the rod foot to the cup over the ball at (BX, BY).
 cup  : 20 mm steel ball in a printed cup (as v8/v9)."""
import numpy as np, math, os
import manifold3d as mf
from build_corner import cyl, box, obox, to_tm, CX, CY, ROD_R, TUBE_BOLT_R, TUBE_BOLT_ANG, SEG
from frame_common import *
import trimesh

GROUND = -78.4; BALL_R = 10.0; RISE = 35.0
BX, BY = 170.0, 55.0
TUBE_R, TUBE_TOP = 12.0, 106.0
PIN_Z = 70.0; PIN_R = 1.6
ARM_W, ARM_H = 14.0, 16.0

def sph(c, r): return mf.Manifold.sphere(r, 64).translate(list(c))

def tube(fx, fy):
    hx, hy = fx*CX, fy*CY
    bosses = [cyl((hx, hy, FT), 14.0, (hx, hy, FT+4.0))]
    for a in TUBE_BOLT_ANG:
        bx, by = hx + fx*TUBE_BOLT_R*math.cos(math.radians(a)), hy + fy*TUBE_BOLT_R*math.sin(math.radians(a))
        bosses.append(cyl((bx, by, FT), 5.0, (bx, by, FT+4.0)))
    t = mf.Manifold.batch_hull(bosses) + cyl((hx, hy, FT), TUBE_R, (hx, hy, TUBE_TOP))   # flange = hull of the 3 bolt bosses (nothing on the leg side)
    t = t + cyl((hx, hy, FT+4.0), 14.0, (hx, hy, FT+12.0), TUBE_R)                     # cone gusset flange -> tube
    mx, my = mantle_pt(fx, fy)
    t = t - cyl((mx, my, FT-1), 7.0, (mx, my, FT+30))                                    # clear the mantle boss
    t = t - cyl((hx, hy, FT-1), ROD_R + 0.2, (hx, hy, TUBE_TOP+1))                       # 14.4 bore
    t = t - cyl((hx, hy - 30, PIN_Z), PIN_R, (hx, hy + 30, PIN_Z))                       # lock pin
    for a in TUBE_BOLT_ANG:
        bx, by = hx + fx*TUBE_BOLT_R*math.cos(math.radians(a)), hy + fy*TUBE_BOLT_R*math.sin(math.radians(a))
        t = t - cyl((bx, by, FT-1), 1.7, (bx, by, FT+30)) - cyl((bx, by, FT+4.0), 3.3, (bx, by, FT+30))   # M3 + room for the nylock / wrench
    return t

def rod_arm(fx, fy, raised=False):
    dz = RISE if raised else 0.0
    hx, hy = fx*CX, fy*CY; bx, by = fx*BX, fy*BY
    zb = GROUND + BALL_R + dz                                  # ball centre
    za0 = zb + 10.0; za1 = za0 + ARM_H                         # arm sits on top of the cup
    rod_top = 81.0 + dz
    r = cyl((hx, hy, za0), ROD_R, (hx, hy, rod_top)) + sph((hx, hy, za0 + ROD_R), ROD_R)
    for z in (PIN_Z, PIN_Z - RISE):                            # lock holes (lowered at PIN_Z, raised at PIN_Z - RISE in rod coords)
        r = r - cyl((hx, hy - 10, z + dz), PIN_R, (hx, hy + 10, z + dz))
    d = np.array([bx - hx, by - hy, 0.0]); L = np.linalg.norm(d); d /= L
    arm = obox(((hx + bx)/2, (hy + by)/2, (za0 + za1)/2), d, (-d[1], d[0], 0), L, ARM_W, ARM_H)
    arm = arm + cyl((hx, hy, za0), ARM_W/2 + 2, (hx, hy, za1)) + cyl((bx, by, za0), ARM_W/2, (bx, by, za1))
    cup = sph((bx, by, zb), 12.5) - sph((bx, by, zb), BALL_R + 0.2) - box(bx-14, bx+14, by-14, by+14, zb-14, zb-3.0)
    part = r + arm + cup
    ball = sph((bx, by, zb), BALL_R)
    return part, ball

def lock_pin(fx, fy, raised=False):
    hx, hy = fx*CX, fy*CY
    return cyl((hx, hy - fy*16, PIN_Z), 1.5, (hx, hy + fy*17, PIN_Z))

if __name__ == '__main__':
    OUT = '/home/claude/dumbo_v10'
    for fx, fy, tag in LEGS:
        for nm, m in (('caster_tube', tube(fx, fy)), ('caster_rod_arm', rod_arm(fx, fy)[0])):
            tm = to_tm(m); v = tm.vertices.copy(); tm.vertices = np.c_[v[:, 0], v[:, 2] + 78.4, -v[:, 1]]
            tm.export(f'{OUT}/{nm}_{tag}_v10_PETG.stl'); print(tag, nm, tm.is_watertight, round(tm.volume/1000, 1), 'cm3', (tm.bounds[1]-tm.bounds[0]).round(1))
