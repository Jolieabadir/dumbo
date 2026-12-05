"""v10 frame corners (Nov 5): v9 corner geometry rebuilt in manifold3d, plus
 - KEEP-OUT cut: everything within CLR mm of the swept leg (all parts + bolts + horns, hip +-30, crank -60..0) is removed
   from the plate/ring/rib (vertical prism of the footprint at z 44..58);
 - caster: hanging sleeve removed; rod guide hole + 3 M3 at (CX, CY) for the bolt-on upward tube (caster.py);
 - splice plates moved inboard to x = SPX so they clear the sleeve;
 - clamp-foot holes (cages are epoxied to the clamps) and deck/mantle holes unchanged.
Outputs dumbo_v10/corner_<tag>_PETG.stl (robot coords -> STL (X, Z+78.4, -Y), same as v9 exports) + splice."""
import numpy as np, math, os, sys
import manifold3d as mf
from shapely.geometry import Polygon, MultiPolygon, Point
from shapely.ops import unary_union
from skimage import measure
import trimesh
from frame_common import *

CLR = 8.5                      # 8 mm + half a voxel
CX, CY = 122.0, 15.0           # caster sleeve (FL), mirrored per corner
SPX = 92.0                     # splice plate centre x (was 110)
ROD_R = 7.0                    # 14 mm caster rod
TUBE_BOLT_R = 15.5; TUBE_BOLT_ANG = (165.0, 210.0, 345.0)  # away from the leg (~124 deg), the mantle boss (~37 deg) and the y=0 seam
OUT = '/home/claude/dumbo_v10'; os.makedirs(OUT, exist_ok=True)
SEG = 64

# ---------------- primitives ----------------
def M(m): return m
def cyl(p1, r, p2, r2=None, seg=SEG):
    p1, p2 = np.array(p1, float), np.array(p2, float); d = p2 - p1; L = np.linalg.norm(d)
    c = mf.Manifold.cylinder(L, r, r if r2 is None else r2, seg)
    z = d/L; x = np.cross(z, [1, 0, 0]) if abs(z[0]) < 0.9 else np.cross(z, [0, 1, 0]); x /= np.linalg.norm(x); y = np.cross(z, x)
    T = np.c_[x, y, z, p1]
    return c.transform(T.tolist())
def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([abs(x1-x0), abs(y1-y0), abs(z1-z0)]).translate([min(x0, x1), min(y0, y1), min(z0, z1)])
def obox(c, al, aw, l, w, hh):
    al = np.array(al, float); aw = np.array(aw, float); an = np.cross(al, aw)
    b = mf.Manifold.cube([l, w, hh], center=True)
    return b.transform(np.c_[al, aw, an, c].tolist())
def poly_prism(poly, z0, z1):
    polys = [poly] if isinstance(poly, Polygon) else list(poly.geoms)
    out = None
    for p in polys:
        loops = [np.array(p.exterior.coords)[:-1]] + [np.array(r.coords)[:-1] for r in p.interiors]
        cs = mf.CrossSection([l.tolist() for l in loops], mf.FillRule.EvenOdd)
        m = cs.extrude(z1 - z0).translate([0, 0, z0]); out = m if out is None else out + m
    return out
def ellipse_cs(a, b, n=360):
    t = np.linspace(0, 2*np.pi, n, endpoint=False); return mf.CrossSection([np.c_[a*np.cos(t), b*np.sin(t)].tolist()])

# ---------------- keep-out footprint (FL), from env_FL.npz ----------------
def keepout_poly():
    d = np.load('/home/claude/env_FL.npz'); dist, lo, h = d['dist'], d['lo'], float(d['h'])
    zs = lo[2] + (np.arange(dist.shape[2]) + 0.5)*h
    k = (zs >= 44) & (zs <= 58)
    mask = (dist[:, :, k] < CLR).any(axis=2)
    mask = np.pad(mask, 2)
    cs = measure.find_contours(mask.astype(float), 0.5)
    polys = []
    for c in cs:
        xy = (c - 2)*h + lo[:2] + h/2
        if len(xy) < 4: continue
        p = Polygon(xy).buffer(0)
        if p.area > 1: polys.append(p)
    # contours of holes come out as separate rings: even-odd via symmetric difference
    res = Polygon()
    for p in sorted(polys, key=lambda p: -p.area): res = res.symmetric_difference(p)
    res = res.buffer(1.0).buffer(-1.0).simplify(0.25).buffer(0.13, 8)           # round tiny notches, keep >= CLR (pixel edges are conservative)
    return res

KO = keepout_poly()

def mirror_poly(p, fx, fy):
    from shapely.affinity import scale
    return scale(p, xfact=fx, yfact=fy, origin=(0, 0))

def corner(fx, fy, tag):
    H, e_f, e_o, e_d = leg_frame(fx, fy); hu, vt, vb, uF, uR, vtop, t = cage_dims()
    Q = lambda u, v, o: H + e_f*u + e_d*v + e_o*o
    def pbox(u0, u1, v0, v1, o0, o1): return obox(Q((u0+u1)/2, (v0+v1)/2, (o0+o1)/2), e_f, e_d, abs(u1-u0), abs(v1-v0), abs(o1-o0))
    WIN = dict(v0=-14.0, v1=5.0, o0=OC1-17.5, o1=OC1-2.5)
    # plate + ring + rib
    plate = ellipse_cs(EA, EB).extrude(FT - FB).translate([0, 0, FB])
    ring = (ellipse_cs(EA, EB) - ellipse_cs(EA-4, EB-4)).extrude(6.0).translate([0, 0, FB-6])
    rib = box(fx*14, fx*(SPX-10), fy*14.0-1.5, fy*14.0+1.5, FB-6.0, FB)       # rib now stops short of the moved splice
    body = plate + ring + rib
    body = body ^ ellipse_cs(EA, EB).extrude(200).translate([0, 0, -100])
    # pod cut-outs (cage envelope + plug notches unchanged so the cage still keys in; the sweep cutters are superseded by the keep-out)
    cuts = [pbox(uR-t-0.5, uF+t+0.5, -90, 40, OC0-3.5, -4.0),          # v9 sweep cutters (thigh slot, crank rear, crank sweep) dropped: the keep-out replaces them
            pbox(uF+t, uF+t+12.0, -18.0, 9.0, WIN['o0']-2.0, WIN['o1']-2.0), pbox(uR-t-12.0, uR-t, Cv-18.0, Cv+9.0, WIN['o0']-2.0, WIN['o1']-2.0),
            pbox(uF+t, uF+t+12.0, -18.0, 9.0, OC0+1.5, OC0+19.0), pbox(uR-t-12.0, uR-t, Cv-18.0, Cv+9.0, OC0+1.5, OC0+19.0)]
    for c in cuts: body = body - c
    # keep-out: leg sweep + CLR, but keep a pad around the clamp feet (fixed: cages are epoxied to the clamps)
    ko = mirror_poly(KO, fx, fy)
    pads = unary_union([Point(p).buffer(6.4, 64) for p in flange_pts(fx, fy)])
    body = body - poly_prism(ko.buffer(0.3, 16), FB - 20, FB) - poly_prism(ko.difference(pads), FB, FT + 5)   # ring/rib cut fully (+0.3 so the edges never coincide); plate keeps a pad at each clamp foot
    for q in flange_pts(fx, fy): body = body + cyl((q[0], q[1], FB), 6.0, (q[0], q[1], FT))
    # caster rod guide (Nov 5 pm): rod passes up through the plate into the bolt-on tube; 3 x M3 hold the tube flange
    hx, hy = fx*CX, fy*CY
    body = body - cyl((hx, hy, FB-10), ROD_R + 0.3, (hx, hy, FT+10))
    for a in TUBE_BOLT_ANG:
        bx, by = hx + fx*TUBE_BOLT_R*math.cos(math.radians(a)), hy + fy*TUBE_BOLT_R*math.sin(math.radians(a))
        body = body - cyl((bx, by, FB-10), 1.7, (bx, by, FT+10))      # solid pad around each clamp foot (hip-end hole sat 0.2 mm from the plate edge in v9)
    # holes
    for q in flange_pts(fx, fy):
        body = body - cyl((q[0], q[1], FB-8), 1.7, (q[0], q[1], FT+1)) - cyl((q[0], q[1], FB-8), 3.6, (q[0], q[1], FB-0.01))
    for sx, sy in DECK_SCREWS_REL: body = body - cyl((fx*sx, fy*sy, FB-10), 1.7, (fx*sx, fy*sy, FT+10))
    for sx, sy in [(SPX, 5.0)]: body = body - cyl((fx*sx, fy*sy, FB-10), 1.7, (fx*sx, fy*sy, FT+10))
    mx, my = mantle_pt(fx, fy)
    body = body - cyl((mx, my, FB-10), 1.7, (mx, my, FT+10)) - cyl((mx, my, FB-8), 3.6, (mx, my, FB-0.01))
    body = body - box(-10.5, 10.5, -10.5, 10.5, FB-10, FT+10)
    for zy in (19.1, 55.1): body = body - box(fx*30-3.0, fx*30+3.0, fy*zy-1.1, fy*zy+1.1, FB-10, FT+10)
    # quadrant
    body = body ^ box(0, fx*400, 0, fy*400, FB-80, FT+40)
    return body

def to_tm(m):
    m = m.simplify(0.01); mesh = m.to_mesh(); return trimesh.Trimesh(np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts), process=False)

def splice():
    out = None
    for cx in (SPX, -SPX):
        b = box(cx-8, cx+8, -18, 18, FB-3.0, FB)
        for py in (-5.0, 5.0): b = b - cyl((cx, py, FB-4), 1.7, (cx, py, FB+1))
        out = b if out is None else out + b
    return out

if __name__ == '__main__':
    print('keep-out area FL', round(KO.area), 'mm2, parts', len(KO.geoms) if hasattr(KO, 'geoms') else 1)
    for fx, fy, tag in LEGS:
        tm = to_tm(corner(fx, fy, tag))
        v = tm.vertices.copy(); tm.vertices = np.c_[v[:, 0], v[:, 2] + 78.4, -v[:, 1]]     # robot -> STL frame used by the v9 exports
        tm.export(f'{OUT}/corner_{tag}_v10_PETG.stl'); print(tag, 'watertight', tm.is_watertight, 'vol cm3', round(tm.volume/1000, 1))
    tm = to_tm(splice()); v = tm.vertices.copy(); tm.vertices = np.c_[v[:, 0], v[:, 2] + 78.4, -v[:, 1]]
    tm.export(f'{OUT}/splice_x2_v10_PETG.stl'); print('splice ok', tm.is_watertight)
