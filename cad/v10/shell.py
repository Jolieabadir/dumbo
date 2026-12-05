"""Dumbo mantle shell, thin-wall rebuild (Nov 10). Robot frame: mm, X fwd, Y left, Z up, ground -78.4, frame plate z 52..56.
Outer surface = the Fusion loft (organic.py sections, shifted to the current rim z 39.8). Wall 0.9 mm (2 lines), 2.0 mm rim band.
Split into 4 quadrants at x=0 / y=0; front quadrants carry the lap strip for the x=0 seam, left quadrants for the y=0 seam.
Keeps v9 features: 27 gill vents, +Y battery hatch (separate panel), 4 mount bosses (M3 up from below the frame, nut trap)."""
import numpy as np, math, os
import manifold3d as mf, trimesh
from scipy.interpolate import CubicSpline
from build_corner import cyl, box, obox, to_tm

FT = 56.0
SECT = [(39.8, 165, 130), (77.8, 168, 132), (127.8, 140, 110), (167.8, 85, 70), (189.8, 25, 20)]
Z0, ZT = SECT[0][0], SECT[-1][0]
T_WALL, T_RIM, RIM_H = 1.2, 2.0, 5.0
T_CROWN, CROWN_Z = 2.0, 145.0                        # thicker where the supports grab the near-flat top
LAP_W, LAP_T, LAP_GAP = 6.0, 1.0, 0.15
NSEG = 256
_z = [s[0] for s in SECT]
SA = CubicSpline(_z, [s[1] for s in SECT], bc_type='natural')
SB = CubicSpline(_z, [s[2] for s in SECT], bc_type='natural')

def wall_t(z):
    if z <= Z0 + RIM_H: return T_RIM
    if z < Z0 + RIM_H + 1.2: return T_RIM + (T_WALL - T_RIM)*(z - Z0 - RIM_H)/1.2
    if z <= CROWN_Z: return T_WALL
    if z >= CROWN_Z + 5.0: return T_CROWN
    return T_WALL + (T_CROWN - T_WALL)*(z - CROWN_Z)/5.0

def loft_solid(off, z_lo, z_hi, dz=0.5):
    """closed solid bounded by ellipses a(z)-off*k_a, b(z)-off*k_b (approximate normal offset), z_lo..z_hi. off may be a function of z."""
    zs = np.arange(z_lo, z_hi, dz); zs = np.append(zs, z_hi)
    th = np.linspace(0, 2*np.pi, NSEG, endpoint=False)
    V = []; F = []
    for i, z in enumerate(zs):
        zc = min(max(z, Z0), ZT); o = off(z) if callable(off) else off
        a = SA(zc) - o*math.sqrt(1 + SA(zc, 1)**2); b = SB(zc) - o*math.sqrt(1 + SB(zc, 1)**2)
        V += [(a*math.cos(t), b*math.sin(t), z) for t in th]
    n = NSEG
    for i in range(len(zs) - 1):
        for j in range(n):
            p, q = i*n + j, i*n + (j + 1) % n
            F += [(p, q, q + n), (p, q + n, p + n)]
    bc = len(V); V.append((0, 0, zs[0])); tc = len(V); V.append((0, 0, zs[-1]))
    top0 = (len(zs) - 1)*n
    for j in range(n):
        F.append((bc, (j + 1) % n, j)); F.append((tc, top0 + j, top0 + (j + 1) % n))
    m = trimesh.Trimesh(np.array(V), np.array(F), process=True); m.fix_normals()
    return mf.Manifold(mf.Mesh(vert_properties=np.array(m.vertices, np.float32), tri_verts=np.array(m.faces, np.uint32)))

def outer(): return loft_solid(0.0, Z0, ZT)
def inner(extra=0.0, z_hi=None):
    t = lambda z: wall_t(z) + extra
    return loft_solid(t, Z0 - 2.0, (ZT - T_WALL - extra) if z_hi is None else z_hi)

def gill(center, plane, R, sweep, wdt, ax, a0, a1):
    out = None
    for k in range(11):
        t = math.radians(-sweep/2 + sweep*k/10); du, dv = R*math.sin(t), R*(math.cos(t) - 1)
        if plane == 'xz': p = (center[0] + du, center[2] + dv); c = cyl((p[0], a0, p[1]), wdt/2, (p[0], a1, p[1]))
        else: p = (center[0] + du, center[1] + dv); c = cyl((p[0], p[1], a0), wdt/2, (p[0], p[1], a1))
        out = c if out is None else out + c
    return out

def vents():
    v = []
    for X in (-104.0, 104.0):
        for side in (1, -1):
            for Z in (108.0, 121.0, 134.0): v.append(gill((X, 0, Z), 'xz', 18, 70, 5, 'y', side*40.0, side*220.0))
    for Z in (72.0, 84.0, 96.0): v.append(gill((-28.0, 0, Z), 'xz', 18, 70, 5, 'y', -40.0, -220.0))   # regulator vents, moved down/forward from under the R ear
    for X in (-48.0, -20.0, 20.0, 48.0):                     # crown: moved off the x=0 seam (was -40/0/40); 4 x 3 = 12 as before
        for Y in (-42.0, 42.0):
            v.append(gill((X, Y, 0), 'xy', 22, 80, 6, 'z', 140.0, 300.0))
    for X in (-34.0, 34.0):
        for Y in (-16.0, 16.0):
            v.append(gill((X, Y, 0), 'xy', 22, 80, 6, 'z', 140.0, 300.0))
    return v

HZ0, HZ1 = FT, FT + 26.0
def rrect_y(x0, x1, z0, z1, r, y0, y1):
    b = box(x0 + r, x1 - r, y0, y1, z0, z1) + box(x0, x1, y0, y1, z0 + r, z1 - r)
    for cx, cz in ((x0 + r, z0 + r), (x1 - r, z0 + r), (x0 + r, z1 - r), (x1 - r, z1 - r)): b = b + cyl((cx, y0, cz), r, (cx, y1, cz))
    return b

HATCH_SCREW_X = (-25.0, 25.0)                                     # one screw per side, both off the x=0 seam
def hatch_tab():
    """tabs rising from the skirt behind the hatch panel's bottom edge; M2 screw along y at z 61, nut drops in from the top."""
    root = inner(-0.5) - inner(4.0)                              # fused to the skirt below the opening
    band = inner(0.2) - inner(3.85)                              # behind the panel: 0.2 mm gap
    out = None
    for xs in HATCH_SCREW_X:
        tab = (root ^ box(xs - 7, xs + 7, 60, 200, 47.9, HZ0 + 0.65)) + (band ^ box(xs - 7, xs + 7, 60, 200, HZ0 - 0.65, 66.0))
        tab = tab - cyl((xs, 60, 61.0), 1.1, (xs, 200, 61.0))
        yi = SB(61.0)*math.sqrt(1 - (xs/SA(61.0))**2) - T_WALL      # inner surface at this x
        tab = tab - box(xs - 2.1, xs + 2.1, yi - 3.2, yi - 1.3, 61.0 - 2.4, 70.0)   # M2 nut slot (4.0 AF nut, 1.6 thick)
        out = tab if out is None else out + tab
    return out

def hatch_panel(shell_full):
    p = shell_full ^ rrect_y(-43.7, 43.7, HZ0 + 0.3, HZ1 - 0.3, 5.7, 40.0, 220.0)
    root = inner(-0.3) - inner(1.4)                             # fused to the panel
    band = inner(0.2) - inner(1.4)                              # above the opening: 0.2 mm inside the shell's inner skin
    for x in (-30.0, 30.0):
        p = p + (root ^ box(x - 5, x + 5, 60, 200, HZ1 - 6.0, HZ1 - 0.5)) + (band ^ box(x - 5, x + 5, 60, 200, HZ1 - 1.0, HZ1 + 4.0))
    for xs in HATCH_SCREW_X: p = p - cyl((xs, 60, 61.0), 1.1, (xs, 200, 61.0))
    return p

BOSSES = []
for phi in (15.0, 165.0, 195.0, 345.0):
    BOSSES.append((145*math.cos(math.radians(phi))*0.966, 100*math.sin(math.radians(phi))*0.966))

def bosses():
    out = None
    for bx, by in BOSSES:
        d = 1 if bx > 0 else -1
        zc = FT + 4.0; a, b = SA(zc) - T_WALL, SB(zc) - T_WALL
        xw = a*math.sqrt(max(0.0, 1 - (by/b)**2))                     # inner wall at this y
        bo = cyl((bx, by, FT + 0.5), 5.0, (bx, by, FT + 10.0))
        rib = box(bx, d*(xw + 0.6), by - 1.5, by + 1.5, FT + 0.5, FT + 8.0)
        b_ = bo + rib
        b_ = b_ - cyl((bx, by, FT), 1.7, (bx, by, FT + 11))
        hx = None
        for k in range(3):
            aa = math.radians(60*k)
            hb = obox((bx, by, FT + 7.0), (math.cos(aa), math.sin(aa), 0.0), (-math.sin(aa), math.cos(aa), 0.0), 20.0, 5.7, 2.6)
            hx = hb if hx is None else hx ^ hb
        b_ = b_ - hx - obox((bx - d*6, by, FT + 7.0), (1, 0, 0), (0, 1, 0), 12.0, 5.7, 2.6)   # nut slot opens inward
        out = b_ if out is None else out + b_
    return out

def laps():
    """lap strips: (own side) fused to the skin; (neighbour side) 0.15 mm inside the neighbour's skin."""
    own = inner(-0.5) - inner(LAP_T)
    nb = inner(LAP_GAP) - inner(LAP_T - 0.15)
    L = {}
    # x=0 seam, carried by the front quadrants, only for |y| >= LAP_W (keeps clear of the y-seam laps)
    for sy in (1, -1):
        yr_own = (LAP_W - 0.5, 200) if sy > 0 else (-200, -LAP_W + 0.5)          # overlaps the y-lap: no coplanar joins
        yr_nb = (LAP_W + 0.3, 200) if sy > 0 else (-200, -LAP_W - 0.3)           # stays clear of the neighbour's y-lap
        L[(1, sy)] = (own ^ box(0.3, LAP_W, *yr_own, Z0, 300)) + (nb ^ box(-LAP_W, 0.5, *yr_nb, Z0, 300))
    # y=0 seam, carried by the left quadrants
    for sx in (1, -1):
        xr = (0, 250) if sx > 0 else (-250, 0)
        y_lap = (own ^ box(*xr, 0.3, LAP_W, Z0, 300)) + (nb ^ box(*xr, -LAP_W, 0.5, Z0, 300))
        L[(sx, 1)] = L.get((sx, 1), None)
        L[(sx, 1)] = y_lap if L[(sx, 1)] is None else L[(sx, 1)] + y_lap
    return L

ARCH_X, ARCH_TOP, ARCH_R = (55.0, 150.0), 96.0, 12.0     # v2: spans the whole pod cage + clamp (v1 64..111 / 76 was far too narrow on the real robot)
def leg_arches():
    """skirt cut-outs where the crank / pushrod / thigh pass (real-motion envelope + CAD sweep, >= 6 mm margin)."""
    out = None
    for sx in (1, -1):
        x0, x1 = sorted((sx*ARCH_X[0], sx*ARCH_X[1]))
        for sy in (1, -1):
            y0, y1 = sorted((sy*60.0, sy*220.0))
            a = box(x0, x1, y0, y1, -100, ARCH_TOP - ARCH_R) + box(x0 + ARCH_R, x1 - ARCH_R, y0, y1, -100, ARCH_TOP)
            for cx in (x0 + ARCH_R, x1 - ARCH_R): a = a + cyl((cx, y0, ARCH_TOP - ARCH_R), ARCH_R, (cx, y1, ARCH_TOP - ARCH_R))
            out = a if out is None else out + a
    return out

# ---------------- ears (organic_fix.py sections, shifted -72.2 in z like the mantle) ----------------
EAR = [(60.0, -10.0, 127.8, 60.0, 34.0), (90.0, -10.0, 127.8, 60.0, 34.0), (170.0, -30.0, 155.8, 48.0, 26.0), (245.0, -50.0, 175.8, 24.0, 12.0)]
_ey = [e[0] for e in EAR[1:]]
E_CX, E_CZ, E_AX, E_BZ = [CubicSpline(_ey, [e[k] for e in EAR[1:]], bc_type='natural') for k in (1, 2, 3, 4)]
def ear_solid(grow=0.0, y0=60.0, y1=245.0, dy=1.0, side=1):
    ys = np.append(np.arange(y0, y1, dy), y1); th = np.linspace(0, 2*np.pi, 128, endpoint=False)
    V = []; F = []; n = len(th)
    for y in ys:
        yc = max(y, 90.0); cx, cz, ax, bz = E_CX(yc), E_CZ(yc), E_AX(yc) + grow, E_BZ(yc) + grow
        V += [(cx + ax*math.cos(t), side*y, cz + bz*math.sin(t)) for t in th]
    for i in range(len(ys) - 1):
        for j in range(n):
            p, q = i*n + j, i*n + (j + 1) % n; F += [(p, q, q + n), (p, q + n, p + n)]
    a = len(V); V.append((E_CX(90.0), side*ys[0], E_CZ(90.0))); b = len(V); V.append((E_CX(y1), side*y1, E_CZ(y1)))
    last = (len(ys) - 1)*n
    for j in range(n): F.append((a, j, (j + 1) % n)); F.append((b, last + (j + 1) % n, last + j))
    m = trimesh.Trimesh(np.array(V), np.array(F), process=True); m.fix_normals()
    return mf.Manifold(mf.Mesh(vert_properties=np.array(m.vertices, np.float32), tri_verts=np.array(m.faces, np.uint32)))
EAR_T, LIP_W, LIP_H = 0.9, 5.0, 6.0
def ear(side=1):
    """hollow ear (0.9 mm skin, closed tip), root open and trimmed exactly by the shell's outer surface.
    A 5 mm glue lip runs round the inside of the root, stepped at ~45 deg so it prints without support (root up)."""
    E = ear_solid(side=side)
    e = E - ear_solid(grow=-EAR_T, y1=245.0 - EAR_T, side=side)
    n = 6
    for k in range(n):
        d0, d1 = LIP_H*k/n, LIP_H*(k + 1)/n + 0.05
        w = LIP_W*(1 - k/n)
        band = loft_solid(-d1, Z0, ZT) - loft_solid(-d0, Z0 - 0.1, ZT + 0.1) if k else loft_solid(-d1, Z0, ZT)
        e = e + (band ^ (ear_solid(grow=-0.4, side=side) - ear_solid(grow=-w - 0.4, side=side)))
    return e - outer()
def ear_patches():
    """shell thickened to ~2 mm behind each ear root (stiffness for the glue joint); kept off the x=0 seam laps"""
    band = inner(-0.5) - inner(1.1); out = None
    for side in (1, -1):
        p = band ^ ear_solid(grow=4.0, side=side)
        p = p - box(-6.5, 6.5, -300, 300, -100, 300)
        out = p if out is None else out + p
    return out

def build():
    sh = outer() - inner()
    opening = rrect_y(-44, 44, HZ0, HZ1, 6, 40.0, 220.0)
    panel = hatch_panel(sh)
    full = (sh - opening) + bosses() + hatch_tab() + ear_patches()                # opening cut through the skin only, so the tabs behind it survive
    cut = leg_arches()
    V = vents()
    lp = laps()
    quads = {}
    for sx in (1, -1):
        for sy in (1, -1):
            q = full ^ box(0 if sx > 0 else -250, 250 if sx > 0 else 0, 0 if sy > 0 else -200, 200 if sy > 0 else 0, -100, 300)
            if (sx, sy) in lp and lp[(sx, sy)] is not None: q = q + (lp[(sx, sy)] - opening)
            q = q - cut
            for v in V: q = q - v
            quads[(sx, sy)] = q
    for v in V: panel = panel - v
    return quads, panel

if __name__ == '__main__':
    import time; t0 = time.time()
    quads, panel = build()
    out = '/home/claude/shell_out'; os.makedirs(out, exist_ok=True)
    tot = 0
    for (sx, sy), q in quads.items():
        tag = ('F' if sx > 0 else 'R') + ('L' if sy > 0 else 'R')
        m = to_tm(q); v = q.volume()/1000; tot += v
        print(tag, 'watertight', m.is_watertight, 'vol', round(v, 1), 'cm3', 'g', round(v*1.27, 1), 'bbox', np.round(m.bounds, 1).tolist())
        m.export(f'{out}/shell_{tag}.stl')
    for side, tag in ((1, 'L'), (-1, 'R')):
        e = ear(side); me = to_tm(e)
        me = max(me.split(only_watertight=False), key=lambda b: len(b.faces))      # drop numerical slivers
        print('ear', tag, me.is_watertight, round(me.volume/1000*1.27, 1), 'g', np.round(me.bounds, 1).tolist())
        me.export(f'{out}/ear_{tag}.stl')
    mp = to_tm(panel); print('panel', mp.is_watertight, round(panel.volume()/1000*1.27, 1), 'g'); mp.export(f'{out}/hatch_panel.stl')
    print('total g', round((tot + panel.volume()/1000)*1.27, 1), 'time', round(time.time() - t0, 1))
