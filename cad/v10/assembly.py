"""Whole-robot assembly for viewing (Nov 5 pm, v10 frame + upward casters).
Exports dumbo_v10/view/dumbo_v10_<mode>.glb (mode = walk | roll) with coloured parts, robot coords (mm, Z up)."""
import numpy as np, math, json, trimesh, manifold3d as mf, os
from frame_common import *
from build_corner import cyl, box, obox, to_tm
import caster as C
U = '/mnt/user-data/uploads/Downloads/'
P = json.load(open(U + 'dumbo_build/params.json'))['FB4']
OUT = '/home/claude/dumbo_v10/view'; os.makedirs(OUT, exist_ok=True)

def L(p):
    m = trimesh.load(p); v = m.vertices.copy(); m.vertices = np.c_[v[:, 0], -v[:, 2], v[:, 1] - 78.4]; return m

# ---------------- leg meshes in leg coords (u, v, o) -> world ----------------
def lcyl(c, r, o0, o1):            # disc/cylinder along o at in-plane point c
    return mf.Manifold.cylinder(o1 - o0, r, r, 48).translate([c[0], c[1], o0])
def lstrip(p1, r1, p2, r2, o0, o1): return mf.Manifold.batch_hull([lcyl(p1, r1, o0, o1), lcyl(p2, r2, o0, o1)])
def rot2(c, a):                     # rotation about the o-axis through in-plane point c
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[ca, -sa, 0, c[0] - ca*c[0] + sa*c[1]], [sa, ca, 0, c[1] - sa*c[0] - ca*c[1]], [0, 0, 1, 0]])
def compose(A, B):  # A after B (3x4)
    A4 = np.vstack([A, [0, 0, 0, 1]]); B4 = np.vstack([B, [0, 0, 0, 1]]); return (A4 @ B4)[:3]

th, sh = math.radians(P['thigh_deg']), math.radians(P['shank_deg'])
H0 = np.zeros(2); K = 70*np.array((math.sin(th), math.cos(th)))
su, nr = np.array((math.sin(sh), math.cos(sh))), np.array((-math.cos(sh), math.sin(sh)))
F = K + 70*su; Pp = K + P['a']*su + P['b']*nr; Ps = K + P['a']*su
Cc = np.array(P['C']); ca0 = math.radians(P['crank_rest']); T = Cc + P['r']*np.array((math.cos(ca0), math.sin(ca0)))
Lrod = np.linalg.norm(T - Pp); mid = 32*np.array((math.sin(th), math.cos(th)))

thigh = lstrip(H0, 12.5, K, 8.5, -3, 1) + lstrip(H0, 12.5, K, 8.5, -58, -54) + lcyl(mid, 5, -57, 0)
shank = lcyl(K, 8, -18, -4) + lcyl(K, 5.5, -53, -17.5) + lstrip(K, 6.5, F - 16*np.array((0, 1)), 5.5, -17, -5) \
      + lstrip(Ps, 5.5, Pp, 5.0, -15, -7) + lcyl(Pp, 5, -7, 16.3)
foot = mf.Manifold.sphere(12, 48).translate([F[0], F[1] + 2, -11])
crank = lstrip(Cc, 9, T, 5.5, 2, 6) + lcyl(Cc, 9, -3, 2) + lcyl(T, 5.5, 2, 16.3)
pushrod = lstrip(T, 5.5, Pp, 5.5, 16.5, 20.5)
horns = lcyl(H0, 10, -8.5, -3) + lcyl(Cc, 10, -8.5, -3)
hu, vt, vb, uF, uR, vtop, t_ = cage_dims()
servos = mf.Manifold.cube([20, 40, 40]).translate([-10, -30, -48.5]) + mf.Manifold.cube([20, 40, 40]).translate([Cc[0]-10, Cc[1]-30, -48.5])

def pose(hip, crk):
    Rh = rot2(H0, math.radians(hip)); Rc = rot2(Cc, math.radians(crk))
    Kh = (Rh @ np.r_[K, 0, 1])[:2]; Tc = (Rc @ np.r_[T, 0, 1])[:2]; PR = (Rh @ np.r_[Pp, 0, 1])[:2]
    best = None
    for k in np.linspace(-90, 90, 3601):
        Pk = (rot2(Kh, math.radians(k)) @ np.r_[PR, 0, 1])[:2]
        e = abs(np.linalg.norm(Pk - Tc) - Lrod)
        if e < 0.2 and (best is None or abs(k) < abs(best)): best = k
    Rk = compose(rot2(Kh, math.radians(best)), Rh)
    Pk = (Rk @ np.r_[Pp, 0, 1])[:2]
    a0 = math.atan2(*(Pp - T)[::-1]); a1 = math.atan2(*(Pk - Tc)[::-1])
    Rr = rot2(T, a1 - a0); Rr[:2, 3] += Tc - T
    return dict(thigh=Rh, shank=Rk, crank=Rc, rod=Rr)

def to_world(m, fx, fy, A=None):
    Hw, e_f, e_o, e_d = leg_frame(fx, fy)
    W = np.c_[e_f, e_d, e_o, Hw]
    if A is not None: W = compose(W, A)
    out = m.transform(W.tolist())
    if np.linalg.det(W[:, :3]) < 0: out = out  # manifold keeps orientation consistent under reflection
    return out

COL = dict(frame=(200, 225, 240, 255), cage=(215, 235, 245, 200), clamp=(120, 160, 220, 255), deck=(245, 245, 245, 255),
           servo=(40, 40, 45, 255), horn=(90, 90, 95, 255), thigh=(30, 30, 30, 255), shank=(30, 30, 30, 255), foot=(250, 250, 250, 255),
           crank=(240, 120, 170, 255), pushrod=(240, 120, 170, 255), tube=(70, 140, 255, 255), rodarm=(255, 170, 40, 255), ball=(180, 180, 190, 255),
           splice=(200, 225, 240, 255))

def tmc(m, col):
    t = to_tm(m) if isinstance(m, mf.Manifold) else m
    t.visual.face_colors = col; return t

def clamp_body(fx, fy):
    """cage clamp, same maths as dumbo_build/v9_clamp.py (printed + epoxied to the cage)"""
    Hw, e_f, e_o, e_d = leg_frame(fx, fy)
    Q = lambda u, v, o: Hw + e_f*u + e_d*v + e_o*o
    def pbox(u0, u1, v0, v1, o0, o1): return obox(Q((u0+u1)/2, (v0+v1)/2, (o0+o1)/2), e_f, e_d, abs(u1-u0), abs(v1-v0), abs(o1-o0))
    top = vtop - t_
    body = pbox(uR-t_-10.0, uF+t_+13.0, top-4.0, top, -66.0, -12.0)
    for (x, y) in flange_pts(fx, fy): body = body + cyl((x, y, FT), 4.6, (x, y, FT+80))
    body = body - pbox(-200, 200, -300, top-4.0, -200, 200) - pbox(uR-t_-0.4, uF+t_+0.4, top, 300, OC0-0.6, 60)
    body = body - pbox(-17.0, 17.0, -300, 300, -90, -44.0) - pbox(Cc[0]-14.0, Cc[0]+14.0, -300, 300, -90, -44.0)
    body = body - box(-400, 400, -400, 400, -100, FT)
    return body

def build(mode, hip=0.0, crk=-30.0):
    sc = trimesh.Scene()
    raised = (mode == 'walk')
    for fx, fy, tag in LEGS:
        sc.add_geometry(tmc(L(f'/home/claude/dumbo_v10/corner_{tag}_v10_PETG.stl'), COL['frame']), node_name=f'frame corner {tag}')
        sc.add_geometry(tmc(L(U + f'dumbo_print/body/pod_cage_{tag}_PETG.stl'), COL['cage']), node_name=f'pod cage {tag}')
        sc.add_geometry(tmc(clamp_body(fx, fy), COL['clamp']), node_name=f'cage clamp {tag}')
        ps = pose(hip, crk)
        for nm, m, key in (('thigh', thigh, 'thigh'), ('shank', shank, 'shank'), ('foot pad', foot, 'shank'), ('crank', crank, 'crank'),
                           ('pushrod', pushrod, 'rod')):
            sc.add_geometry(tmc(to_world(m, fx, fy, ps[key]), COL[nm.split()[0]]), node_name=f'{nm} {tag}')
        sc.add_geometry(tmc(to_world(servos, fx, fy), COL['servo']), node_name=f'servos {tag}')
        sc.add_geometry(tmc(to_world(lcyl(H0, 10, -8.5, -3), fx, fy, ps['thigh']) + to_world(lcyl(Cc, 10, -8.5, -3), fx, fy, ps['crank']), COL['horn']), node_name=f'horns {tag}')
        sc.add_geometry(tmc(C.tube(fx, fy), COL['tube']), node_name=f'caster tube {tag}')
        ra, ball = C.rod_arm(fx, fy, raised)
        sc.add_geometry(tmc(ra, COL['rodarm']), node_name=f'caster rod+arm {tag}')
        sc.add_geometry(tmc(ball, COL['ball']), node_name=f'caster ball {tag}')
    sc.add_geometry(tmc(L(U + 'dumbo_print/body/deck_plate_PETG.stl'), COL['deck']), node_name='deck plate')
    sc.add_geometry(tmc(L('/home/claude/dumbo_v10/splice_x2_v10_PETG.stl'), COL['splice']), node_name='splice plates')
    sc.export(f'{OUT}/dumbo_v10_{mode}.glb')
    return sc

if __name__ == '__main__':
    for mode, crk in (('walk', -38.0), ('roll', -60.0)):      # walk: feet on the ground, casters up; roll: legs tucked (feet ~14 mm up), balls down
        s = build(mode, crk=crk); b = s.bounds; print(mode, 'bounds', b.round(0).tolist(), 'size MB', round(os.path.getsize(f'{OUT}/dumbo_v10_{mode}.glb')/1e6, 2))
