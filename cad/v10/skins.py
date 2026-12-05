"""Dumbo dress-up parts (Nov 19): (1) TPU webbing over the bases of the two caster arms on each side,
(2) glue-on TPU tentacle skins for the pushrods (the outermost link of each leg). Robot frame mm, X fwd, Y left, Z up.
Nothing here changes a structural part."""
import numpy as np, math, os, sys
import manifold3d as mf, trimesh
from shapely.geometry import LineString, Point, Polygon, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity

def to_tm(m):
    m = m.simplify(0.01); me = m.to_mesh(); return trimesh.Trimesh(np.array(me.vert_properties)[:, :3], np.array(me.tri_verts), process=False)
def prism(poly, z0, z1):
    polys = [poly] if isinstance(poly, Polygon) else list(poly.geoms); out = None
    for p in polys:
        loops = [np.array(p.exterior.coords)[:-1]] + [np.array(r.coords)[:-1] for r in p.interiors]
        m = mf.CrossSection([l.tolist() for l in loops], mf.FillRule.EvenOdd).extrude(z1 - z0).translate([0, 0, z0]); out = m if out is None else out + m
    return out

# ======================= 1. caster webbing =======================
# from tube_caster.py: rods at (+-12, 88), arm 14 wide x 12 tall (z -62..-50), path below (FL arm; rear arm is the x-mirror)
TX, TY = 12.0, 88.0; ARM_Z0, ARM_Z1 = -62.0, -50.0; ARM_HW = 7.0
WAY = [(TX, TY), (TX, 70.0), (24.0, 54.0), (44.0, 37.0), (70.0, 27.0), (108.0, 24.0), (134.0, 36.0), (151.0, 62.0)]
def smooth(pts, n=200):
    P = np.array(pts, float); P = np.vstack([P[0], P, P[-1]]); out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i-1], P[i], P[i+1], P[i+2]
        for t in np.linspace(0, 1, n // (len(P) - 3), endpoint=False):
            out.append(0.5*((2*p1) + (-p0 + p2)*t + (2*p0 - 5*p1 + 4*p2 - p3)*t*t + (-p0 + 3*p1 - 3*p2 + p3)*t**3))
    out.append(P[-2]); return np.array(out)
PATH = smooth(WAY)
def sub_path(s0, s1):
    ln = LineString(PATH); pts = [ln.interpolate(s) for s in np.arange(s0, s1 + 0.01, 1.0)]; return LineString([(p.x, p.y) for p in pts])

WEB_T = 1.2          # membrane thickness
FIT = 0.15           # saddle is this much looser than the 14 mm arm per side (TPU grips; raise if too tight)
WALL = 2.0           # saddle wall
LIP = 1.3            # lip that snaps under the arm's bottom edge
SADDLE_S = (6.0, 62.0)   # saddles run along this part of each arm (mm along the arm from the rod)
ROD_HOLE = 8.4       # radius: clears the 16 mm taper at the rod's foot
def web():
    """one piece per side. Built in robot coords for the +Y side, membrane on top of the arms (z -50 .. -48.8)."""
    mir = lambda g: affinity.scale(g, -1, 1, origin=(0, 0))
    seg = sub_path(0.0, 95.0); segS = sub_path(*SADDLE_S)
    both = lambda g: unary_union([g, mir(g)])
    # membrane outline: both arm bands, the V between them, a round lobe behind the rods, scalloped free edge
    ends = [seg.coords[-1], mir(seg).coords[-1]]
    band = both(seg.buffer(ARM_HW + FIT + WALL, 32))
    vee = Polygon(list(seg.coords) + list(mir(seg).coords)[::-1])
    lobe = Point(0, TY).buffer(19.0, 64)
    outline = unary_union([band, vee, lobe]).buffer(3, 32).buffer(-3, 32)
    ex, ey = ends[0]; y0 = 42.0                                   # free edge passes (0, y0) and the arm ends
    yc = (ex*ex + ey*ey - y0*y0)/(2*(ey - y0)); r = abs(y0 - yc)
    outline = outline.difference(Point(0, yc).buffer(r, 256)).buffer(-1.5, 32).buffer(1.5, 32)
    outline = max(outline.geoms, key=lambda g: g.area) if isinstance(outline, MultiPolygon) else outline
    holes = both(Point(TX, TY).buffer(ROD_HOLE, 64))
    holes = unary_union([holes, both(LineString([(TX, TY), (TX + 6, TY + 40)]).buffer(0.5, 4))])   # slit behind each rod: goes on without pulling the casters
    sheet = prism(outline.difference(holes), ARM_Z1, ARM_Z1 + WEB_T)
    # saddles: walls down both sides of each arm, lip under the bottom edge (45 deg chamfer so it prints upside down)
    inner = both(segS.buffer(ARM_HW + FIT, 32, cap_style=2)); outer = both(segS.buffer(ARM_HW + FIT + WALL, 32, cap_style=2))
    walls = prism(outer.difference(inner).intersection(outline.buffer(0.01)), ARM_Z0 - 0.3, ARM_Z1 + 0.01)
    out = sheet + walls
    n = 4
    for k in range(n):                                             # lip grows inward toward the bottom
        w = LIP*(k + 1)/n; z1 = ARM_Z0 - 0.3 - (LIP + 0.6)*k/n; z0 = ARM_Z0 - 0.3 - (LIP + 0.6)*(k + 1)/n
        ring = outer.difference(both(segS.buffer(ARM_HW + FIT - w, 32, cap_style=2))).intersection(outline.buffer(0.01))
        out = out + prism(ring, z0, z1 + 0.01)
    # veins: three low ribs fanning from between the rods to the free edge (stiffen the membrane, read as webbing)
    for ang in (-28, 0, 28):
        a = math.radians(ang); p0 = (0, TY - 14); p1 = (math.sin(a)*60, TY - 14 - math.cos(a)*60)
        rib = LineString([p0, p1]).buffer(1.1, 8).intersection(outline.buffer(-1.0))
        if not rib.is_empty: out = out + prism(rib, ARM_Z1 + WEB_T - 0.01, ARM_Z1 + WEB_T + 0.8)
    return out, outline

def arm_preview(fx, fy=1):
    ln = LineString(PATH); o = ln.buffer(7.0, 32).union(Point(151.0, 62.0).buffer(17.0, 64))
    a = prism(o, ARM_Z0, ARM_Z1) + mf.Manifold.cylinder(80, 5.5, 5.5, 48).translate([TX, TY, ARM_Z1]) + mf.Manifold.cylinder(4, 8, 5.5, 48).translate([TX, TY, ARM_Z1]) + mf.Manifold.sphere(10, 48).translate([151, 62, -68.4])
    return a.transform([[fx, 0, 0, 0], [0, fy, 0, 0], [0, 0, 1, 0]])

# ======================= 2. pushrod tentacle skin =======================
ROD_L = 70.93; ROD_HW = 5.5      # pushrod: pivot to pivot, half width
HEAD_R = 4.3                     # hole radius over each shoulder-bolt head
SKIN_T = 4.0
def tentacle(hand=1):
    """flat-backed skin in pushrod coords: s along the rod (0 = crank-tip pivot, ROD_L = shank-lug pivot), w across, t up from the glue face.
    hand=+1 curls the tip toward +w."""
    # centreline: straight on the rod, then a curl past the lower pivot
    cl = [(s, 0.0) for s in np.arange(-3.0, ROD_L + 0.01, 1.0)]
    x, y, ang = ROD_L, 0.0, 0.0
    for i in range(46):
        ang += math.radians(1.2 + 0.22*i)*hand; x += math.cos(ang); y += math.sin(ang); cl.append((x, y))
    cl = np.array(cl); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(cl, axis=0), axis=1))]; Ltot = d[-1]
    def hw(q):                                                    # half width along the tentacle
        base = 7.2 + 0.9*math.sin(q/Ltot*math.pi*2.2)             # gentle swell
        tip = max(0.0, (q - 0.52*Ltot)/(0.48*Ltot))
        return max(base*(1 - tip**1.3) + 1.6*tip, 1.6)
    def outline(inset): return unary_union([Point(*p).buffer(max(hw(q) - inset, 0.5), 24) for p, q in zip(cl, d) if hw(q) - inset > 0.5])
    out = None
    for z0, z1, ins in ((0, 1.6, 0.0), (1.6, 2.4, 0.5), (2.4, 3.1, 1.2), (3.1, 3.6, 2.1), (3.6, SKIN_T, 3.2)):   # rounded back
        m = prism(outline(ins), z0, z1 + 0.01); out = m if out is None else out + m
    # suckers: raised rings along the back, shrinking toward the tip
    q = 10.0
    while q < Ltot - 6:
        i = int(np.searchsorted(d, q)); p = cl[i]; r = min(2.9, hw(q) - 1.2)
        near_bolt = min(np.hypot(*(p - (0, 0))), np.hypot(*(p - (ROD_L, 0)))) < HEAD_R + r + 1.0
        if r > 1.0 and not near_bolt:
            zt = SKIN_T if hw(q) > 4.5 else 3.1
            out = out + prism(Point(*p).buffer(r, 24).difference(Point(*p).buffer(r*0.45, 16)), zt - 0.3, zt + 0.9)
        q += max(2*r + 1.6, 4.0)
    for c in ((0, 0), (ROD_L, 0)): out = out - mf.Manifold.cylinder(20, HEAD_R, HEAD_R, 48).translate([c[0], c[1], -5])
    return out

if __name__ == '__main__':
    o = sys.argv[1] if len(sys.argv) > 1 else 'out'; os.makedirs(o, exist_ok=True)
    w, outl = web(); mw = to_tm(w); print('web', mw.is_watertight, np.round(mw.extents, 1), round(w.volume()/1000*1.21, 1), 'g TPU', len(mw.split(only_watertight=False)), 'bodies')
    # print orientation: membrane top face on the bed, saddles pointing up
    p = mw.copy(); p.vertices[:, 2] *= -1; p.vertices[:, 0] *= -1; p.vertices -= [p.bounds[:, 0].mean(), p.bounds[:, 1].mean(), p.bounds[0, 2]]; p.fix_normals()
    p.export(f'{o}/caster_web_x2_TPU.stl'); mw.export(f'{o}/caster_web_robotframe.stl'); print('  print bbox', np.round(p.extents, 1), p.is_watertight)
    for hand, tag in ((1, 'A_FL_RR'), (-1, 'B_FR_RL')):
        t = tentacle(hand); mt = to_tm(t); mt.vertices -= [mt.bounds[:, 0].mean(), mt.bounds[:, 1].mean(), 0]
        print('tentacle', tag, mt.is_watertight, np.round(mt.extents, 1), round(t.volume()/1000*1.21, 1), 'g TPU', len(mt.split(only_watertight=False)), 'bodies')
        mt.export(f'{o}/pushrod_tentacle_{tag}_x2_TPU.stl')
