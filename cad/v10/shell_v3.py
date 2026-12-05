"""Dumbo mantle shell v3, bulbous profile (Nov 14; thin-wall rebuild Nov 10). Robot frame: mm, X fwd, Y left, Z up, ground -78.4, frame plate z 52..56.
Outer surface = bulbous profile: rim 310 x 236, belly 336 x 262 at 30 mm above the rim, elliptical roll-over, 120 tall. Wall 1.2 mm, 2.0 mm rim band + crown.
Split into 4 quadrants at x=0 / y=0; front quadrants carry the lap strip for the x=0 seam, left quadrants for the y=0 seam.
Keeps v9 features: 27 gill vents, +Y battery hatch (separate panel), 4 mount bosses (M3 up from below the frame, nut trap)."""
import numpy as np, math, os
import manifold3d as mf, trimesh
from scipy.interpolate import CubicSpline
SEG = 64
def cyl(p1, r, p2, r2=None, seg=SEG):
    p1, p2 = np.array(p1, float), np.array(p2, float); d = p2 - p1; L = np.linalg.norm(d)
    c = mf.Manifold.cylinder(L, r, r if r2 is None else r2, seg)
    z = d/L; x = np.cross(z, [1, 0, 0]) if abs(z[0]) < 0.9 else np.cross(z, [0, 1, 0]); x /= np.linalg.norm(x); y = np.cross(z, x)
    return c.transform(np.c_[x, y, z, p1].tolist())
def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([abs(x1-x0), abs(y1-y0), abs(z1-z0)]).translate([min(x0, x1), min(y0, y1), min(z0, z1)])
def obox(c, al, aw, l, w, hh):
    al = np.array(al, float); aw = np.array(aw, float); an = np.cross(al, aw)
    return mf.Manifold.cube([l, w, hh], center=True).transform(np.c_[al, aw, an, c].tolist())
def to_tm(m):
    m = m.simplify(0.01); mesh = m.to_mesh(); return trimesh.Trimesh(np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts), process=False)

FT = 56.0
# v3 profile (Nov 14): bulbous. Rim tight to the frame, belly 30 mm above the rim, elliptical roll-over to the top.
Z0 = 39.8                                            # rim (unchanged)
ZB = Z0 + 30.0                                       # widest point
ZT = Z0 + 120.0                                      # top
WA, WB = 168.0, 131.0                                # half length / half width at the belly
BULGE = 13.0                                         # rim is this much inside the belly, per side (rim 155 x 118)
H1, H2 = ZB - Z0, ZT - ZB
T_WALL, T_RIM, RIM_H = 1.2, 2.0, 5.0
CAP_Z = Z0 + 100.0                                   # v3b: the near-flat top is a separate cap (two halves), glued on; kills the tall supports
T_CROWN, CROWN_Z = 2.0, CAP_Z - 11.0                 # 2 mm wall from 6 mm below the cap seam up (wide butt-glue face, stiff cap)
LAP_W, LAP_T, LAP_GAP = 6.0, 1.0, 0.15
NSEG = 256

def _half(W, z):
    z = np.clip(np.asarray(z, float), Z0, ZT)
    lo = W - BULGE*((ZB - z)/H1)**2
    hi = W*np.sqrt(np.clip(1 - ((z - ZB)/H2)**2, 0, 1))
    return np.where(z <= ZB, lo, hi)
def SA(z): return float(_half(WA, z))
def SB(z): return float(_half(WB, z))

def wall_t(z):
    if z <= Z0 + RIM_H: return T_RIM
    if z < Z0 + RIM_H + 1.2: return T_RIM + (T_WALL - T_RIM)*(z - Z0 - RIM_H)/1.2
    if z <= CROWN_Z: return T_WALL
    if z >= CROWN_Z + 5.0: return T_CROWN
    return T_WALL + (T_CROWN - T_WALL)*(z - CROWN_Z)/5.0

def _offset_curve(W, off):
    """true normal offset of the (half-width, z) profile; returns r(z) samples (z increasing) and the apex z."""
    zl = np.linspace(Z0, ZB, 200); rl = W - BULGE*((ZB - zl)/H1)**2; dr = 2*BULGE*(ZB - zl)/H1**2
    nl = np.c_[np.ones_like(zl), -dr]; nl /= np.linalg.norm(nl, axis=1)[:, None]
    ph = np.linspace(0, np.pi/2, 600)[1:]; ru = W*np.cos(ph); zu = ZB + H2*np.sin(ph)
    nu = np.c_[np.cos(ph)/W, np.sin(ph)/H2]; nu /= np.linalg.norm(nu, axis=1)[:, None]
    r = np.r_[rl, ru]; z = np.r_[zl, zu]; n = np.r_[nl, nu]
    o = np.array([off(q) for q in z]) if callable(off) else np.full(len(z), float(off))
    ro, zo = r - o*n[:, 0], z - o*n[:, 1]
    slope0 = dr[0]                                    # extend the first sample down to the rim plane along the rim tangent
    if zo[0] > Z0: ro = np.r_[ro[0] + slope0*(Z0 - zo[0]), ro]; zo = np.r_[Z0, zo]
    k = np.r_[True, np.diff(zo) > 1e-9]; ro, zo = ro[k], zo[k]
    return ro, zo

def loft_solid(off, z_lo, z_hi, dz=0.5):
    """closed solid bounded by the profile offset inward by `off` mm (negative = outward; may be a function of z), z_lo..z_hi.
    Below the rim the section is extended straight down."""
    ra, za = _offset_curve(WA, off); rb, zb_ = _offset_curve(WB, off)
    apex = min(za[-1], zb_[-1])
    top = min(z_hi, apex)
    zs = np.r_[np.arange(z_lo, min(top, ZB), dz), ZB + (top - ZB)*np.sin(np.linspace(0, np.pi/2, 220))] if top > ZB else np.append(np.arange(z_lo, top, dz), top)
    zs = np.unique(np.round(zs, 6))
    closed_apex = top >= apex - 1e-6
    th = np.linspace(0, 2*np.pi, NSEG, endpoint=False)
    V = []; F = []; n = NSEG
    rings = zs[:-1] if closed_apex else zs
    for z in rings:
        zc = max(z, Z0); a = max(float(np.interp(zc, za, ra)), 0.02); b = max(float(np.interp(zc, zb_, rb)), 0.02)
        V += [(a*math.cos(t), b*math.sin(t), z) for t in th]
    for i in range(len(rings) - 1):
        for j in range(n):
            p, q = i*n + j, i*n + (j + 1) % n
            F += [(p, q, q + n), (p, q + n, p + n)]
    bc = len(V); V.append((0, 0, zs[0])); tc = len(V); V.append((0, 0, zs[-1]))
    top0 = (len(rings) - 1)*n
    for j in range(n):
        F.append((bc, (j + 1) % n, j)); F.append((tc, top0 + j, top0 + (j + 1) % n))
    m = trimesh.Trimesh(np.array(V), np.array(F), process=True); m.fix_normals()
    return mf.Manifold(mf.Mesh(vert_properties=np.array(m.vertices, np.float32), tri_verts=np.array(m.faces, np.uint32)))

def outer(): return loft_solid(0.0, Z0, ZT)
def inner(extra=0.0, z_hi=None):
    t = lambda z: wall_t(z) + extra
    return loft_solid(t, Z0 - 2.0, ZT if z_hi is None else z_hi)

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
    for X in (-92.0, 92.0):
        for side in (1, -1):
            for Z in (108.0, 118.0, 128.0): v.append(gill((X, 0, Z), 'xz', 18, 70, 5, 'y', side*40.0, side*220.0))
    for Z in (68.0, 80.0, 92.0): v.append(gill((-28.0, 0, Z), 'xz', 18, 70, 5, 'y', -40.0, -220.0))   # regulator vents, moved down/forward from under the R ear
    for X in (-48.0, -20.0, 20.0, 48.0):                     # crown: moved off the x=0 seam (was -40/0/40); 4 x 3 = 12 as before
        for Y in (-42.0, 42.0):
            v.append(gill((X, Y, 0), 'xy', 22, 80, 6, 'z', 130.0, 300.0))
    for X in (-34.0, 34.0):
        for Y in (-16.0, 16.0):
            v.append(gill((X, Y, 0), 'xy', 22, 80, 6, 'z', 130.0, 300.0))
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
NOTCH_X, NOTCH_TOP, NOTCH_R = 40.0, 48.0, 4.0
def leg_arches():
    """skirt cut-outs where the crank / pushrod / thigh pass (real-motion envelope + CAD sweep, >= 6 mm margin)."""
    out = None
    for sx in (1, -1):
        x0, x1 = sorted((sx*ARCH_X[0], sx*ARCH_X[1]))
        for sy in (1, -1):
            y0, y1 = sorted((sy*60.0, sy*220.0))
            a = box(x0, x1, y0, y1, -100, ARCH_TOP - ARCH_R) + box(x0 + ARCH_R, x1 - ARCH_R, y0, y1, -100, ARCH_TOP)
            for cx in (x0 + ARCH_R, x1 - ARCH_R): a = a + cyl((cx, y0, ARCH_TOP - ARCH_R), ARCH_R, (cx, y1, ARCH_TOP - ARCH_R))
            # v3: low relief on the body-centre side of each arch. The tighter rim brings the skirt to ~1 mm from the hip/thigh root
            # at |x| 36..55, z < 51; a full-height cut there would run into the hatch (|x| < 44, z 56..82), so only the bottom 8 mm goes.
            xi, xo = sx*NOTCH_X, sx*(ARCH_X[0] + 5.0); xr = sx*(NOTCH_X + NOTCH_R)
            a = a + box(xr, xo, y0, y1, -100, NOTCH_TOP) + box(xi, xo, y0, y1, -100, NOTCH_TOP - NOTCH_R) + cyl((xr, y0, NOTCH_TOP - NOTCH_R), NOTCH_R, (xr, y1, NOTCH_TOP - NOTCH_R))
            out = a if out is None else out + a
    return out

# ---------------- ears (organic_fix.py sections, shifted -72.2 in z like the mantle) ----------------
EAR = [(30.0, -10.0, 122.0, 60.0, 24.0), (90.0, -10.0, 122.0, 60.0, 24.0), (170.0, -30.0, 150.0, 48.0, 20.0), (245.0, -50.0, 170.0, 24.0, 10.0)]
_ey = [e[0] for e in EAR[1:]]
E_CX, E_CZ, E_AX, E_BZ = [CubicSpline(_ey, [e[k] for e in EAR[1:]], bc_type='natural') for k in (1, 2, 3, 4)]
def ear_solid(grow=0.0, y0=30.0, y1=245.0, dy=1.0, side=1):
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
    below = box(-300, 300, -300, 300, -100, CAP_Z); above = box(-300, 300, -300, 300, CAP_Z, 400)
    quads = {}
    for sx in (1, -1):
        for sy in (1, -1):
            q = full ^ box(0 if sx > 0 else -250, 250 if sx > 0 else 0, 0 if sy > 0 else -200, 200 if sy > 0 else 0, -100, 300)
            if (sx, sy) in lp and lp[(sx, sy)] is not None: q = q + (lp[(sx, sy)] - opening)
            q = q - cut
            for v in V: q = q - v
            quads[(sx, sy)] = q ^ below
    # cap: everything above CAP_Z, split at x = 0 only; the front half carries the lap for that seam. Butt-glued onto the quarters.
    own = inner(-0.5) - inner(LAP_T); nb = inner(LAP_GAP) - inner(LAP_T - 0.15)
    xlap = (own ^ box(0.3, LAP_W, -200, 200, CAP_Z, 300)) + (nb ^ box(-LAP_W, 0.5, -200, 200, CAP_Z, 300))
    caps = {}
    for sx in (1, -1):
        c = full ^ box(0 if sx > 0 else -250, 250 if sx > 0 else 0, -200, 200, CAP_Z, 300)
        if sx > 0: c = c + xlap
        for v in V: c = c - v
        caps[sx] = c ^ above
    for v in V: panel = panel - v
    return quads, panel, caps

if __name__ == '__main__':
    import time; t0 = time.time()
    quads, panel, caps = build()
    out = '/home/claude/work/shell_out'; os.makedirs(out, exist_ok=True)
    tot = 0
    for (sx, sy), q in quads.items():
        tag = ('F' if sx > 0 else 'R') + ('L' if sy > 0 else 'R')
        m = to_tm(q); v = q.volume()/1000; tot += v
        print(tag, 'watertight', m.is_watertight, 'vol', round(v, 1), 'cm3', 'g', round(v*1.27, 1), 'bbox', np.round(m.bounds, 1).tolist())
        m.export(f'{out}/shell_{tag}.stl')
    for sx, tag in ((1, 'front'), (-1, 'rear')):
        mc = to_tm(caps[sx]); print('cap', tag, mc.is_watertight, round(caps[sx].volume()/1000*1.27, 1), 'g', np.round(mc.bounds, 1).tolist()); mc.export(f'{out}/cap_{tag}.stl')
    for side, tag in ((1, 'L'), (-1, 'R')):
        e = ear(side); me = to_tm(e)
        me = max(me.split(only_watertight=False), key=lambda b: len(b.faces))      # drop numerical slivers
        print('ear', tag, me.is_watertight, round(me.volume/1000*1.27, 1), 'g', np.round(me.bounds, 1).tolist())
        me.export(f'{out}/ear_{tag}.stl')
    mp = to_tm(panel); print('panel', mp.is_watertight, round(panel.volume()/1000*1.27, 1), 'g'); mp.export(f'{out}/hatch_panel.stl')
    print('total g', round((tot + panel.volume()/1000)*1.27, 1), 'time', round(time.time() - t0, 1))
