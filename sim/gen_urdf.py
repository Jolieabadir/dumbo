"""Generate dumbo.urdf + meshes from Dumbo's CAD parameters (params.json, s3_legframe.py, v8_legs.py / v10/assembly.py,
tube_caster.py, shell_v3.py, ear_v4.py, mass.json).  Robot frame: X forward, Y left, Z up; origin at the frame centre,
ground at z = -78.4 mm.  URDF units: m, kg, rad.

Every link frame is axis-aligned with the base at the CAD rest pose (thigh +15 deg, shank -14 deg, crank 53.5 deg), so
joint angle 0 = the CAD/Fusion rest pose and each joint is just an origin (the pivot) + an axis (the leg-plane normal)."""
import numpy as np, math, json, os, sys
import trimesh, manifold3d as mf
from shapely.geometry import LineString, Point
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'cad'))
import shell_v3 as S, ear_v4 as E
import legkin as K

UP = '/mnt/user-data/uploads/'
MESH = os.path.join(HERE, 'meshes'); os.makedirs(MESH, exist_ok=True)
GROUND = -78.4
P = K.P
LEGS = ((1, 1, 'FL'), (1, -1, 'FR'), (-1, 1, 'RL'), (-1, -1, 'RR'))

# ------------------------------------------------------------------ helpers
def to_tm(m):
    if isinstance(m, trimesh.Trimesh): return m
    mesh = m.to_mesh(); return trimesh.Trimesh(np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts), process=True)
def load_body_stl(name):
    """v9 body STLs are stored as (X, Z+78.4, -Y) -> robot coords"""
    m = trimesh.load(UP + 'dumbo_print/body/' + name); v = m.vertices.copy()
    m.vertices = np.c_[v[:, 0], -v[:, 2], v[:, 1] - 78.4]; m.fix_normals(); return m
def lcyl(c, r, o0, o1): return mf.Manifold.cylinder(o1 - o0, r, r, 32).translate([c[0], c[1], o0])
def lstrip(p1, r1, p2, r2, o0, o1): return mf.Manifold.batch_hull([lcyl(p1, r1, o0, o1), lcyl(p2, r2, o0, o1)])
def leg_to_world(m, fx, fy):
    """leg coords (u forward, v down, o outboard) -> robot coords (mm)"""
    H, e_f, e_o, e_d = K.leg_frame(fx, fy)
    t = to_tm(m); t.vertices = H + np.outer(t.vertices[:, 0], e_f) + np.outer(t.vertices[:, 1], e_d) + np.outer(t.vertices[:, 2], e_o)
    if fx*fy < 0: t.invert()
    return t
def export(mesh, name, origin_mm):
    m = mesh.copy(); m.vertices = (m.vertices - np.asarray(origin_mm))/1000.0
    m.visual = trimesh.visual.ColorVisuals(m)
    m.export(os.path.join(MESH, name + '.obj'), include_normals=False, include_color=False, write_texture=False)
    return f'meshes/{name}.obj'
def inertia_of(mesh_mm, mass_kg):
    """COM (m) and inertia tensor about the COM (kg m^2) of a uniform-density solid scaled to mass_kg"""
    m = mesh_mm.copy(); m.vertices = m.vertices/1000.0
    if not m.is_volume: m = m.convex_hull
    m.density = mass_kg/m.volume
    return np.array(m.center_mass), np.array(m.moment_inertia)
def box_I(m, sx, sy, sz): return np.diag([m*(sy*sy + sz*sz)/12, m*(sx*sx + sz*sz)/12, m*(sx*sx + sy*sy)/12])
def shift_I(I, m, d):
    d = np.asarray(d, float); return I + m*(d @ d*np.eye(3) - np.outer(d, d))

# ------------------------------------------------------------------ leg parts in leg coords (same as v10/assembly.py)
th, sh = math.radians(P['thigh_deg']), math.radians(P['shank_deg'])
H0 = np.zeros(2); Kn = 70*np.array((math.sin(th), math.cos(th)))
su, nr = np.array((math.sin(sh), math.cos(sh))), np.array((-math.cos(sh), math.sin(sh)))
F = Kn + 70*su; Pp = Kn + P['a']*su + P['b']*nr; Ps = Kn + P['a']*su
Cc = np.array(P['C']); ca0 = math.radians(P['crank_rest']); T = Cc + P['r']*np.array((math.cos(ca0), math.sin(ca0)))
mid = 32*np.array((math.sin(th), math.cos(th)))
thigh_m = lstrip(H0, 12.5, Kn, 8.5, -3, 1) + lstrip(H0, 12.5, Kn, 8.5, -58, -54) + lcyl(mid, 5, -57, 0) + lcyl(H0, 10, -8.5, -3)
shank_m = lcyl(Kn, 8, -18, -4) + lcyl(Kn, 5.5, -53, -17.5) + lstrip(Kn, 6.5, F - 16*np.array((0, 1)), 5.5, -17, -5) \
        + lstrip(Ps, 5.5, Pp, 5.0, -15, -7) + lcyl(Pp, 5, -7, 16.3)
crank_m = lstrip(Cc, 9, T, 5.5, 2, 6) + lcyl(Cc, 9, -3, 2) + lcyl(T, 5.5, 2, 16.3) + lcyl(Cc, 10, -8.5, -3)
rod_m = lstrip(T, 5.5, Pp, 5.5, 16.5, 20.5)
servo_boxes = [mf.Manifold.cube([20, 40, 40]).translate([-10, -30, -48.5]), mf.Manifold.cube([20, 40, 40]).translate([Cc[0] - 10, Cc[1] - 30, -48.5])]

def foot_world(fx, fy):
    """TPU pad: 12 mm sphere with a flat sole on the ground (v8_legs.py). Returns (mesh, sphere centre) in robot mm."""
    H, e_f, e_o, e_d = K.leg_frame(fx, fy)
    Fd = H + e_f*F[0] + e_d*F[1] + e_o*(-11.0); upd = -e_d
    fz = GROUND + 9.5; kk = (fz - Fd[2])/upd[2]; fc = Fd + upd*kk
    s = mf.Manifold.sphere(12, 32).translate(list(fc)) - mf.Manifold.cube([40, 40, 10]).translate([fc[0] - 20, fc[1] - 20, GROUND - 10])
    return to_tm(s), fc

# ------------------------------------------------------------------ casters (tube_caster.py numbers)
TX, TY = 12.0, 88.0; ARM_Z0, ARM_Z1 = -62.0, -50.0; BALL_R = 10.0; RISE = 30.0
# tube_caster.py draws the arm path under the body (ball at (151, 62)).  On the robot as built the arms are fitted mirrored about the tube
# (y -> 2*TY - y), so each arm sweeps round the outside of its foot and the ball sits at (151, 114).
_WAY_CAD = [(TX, TY), (TX, 70.0), (24.0, 54.0), (44.0, 37.0), (70.0, 27.0), (108.0, 24.0), (134.0, 36.0), (151.0, 62.0)]
WAY = [(x, 2*TY - y) for x, y in _WAY_CAD]; BALL = WAY[-1]
def smooth(pts, n=120):
    Pt = np.array(pts, float); Pt = np.vstack([Pt[0], Pt, Pt[-1]]); out = []
    for i in range(1, len(Pt) - 2):
        p0, p1, p2, p3 = Pt[i-1], Pt[i], Pt[i+1], Pt[i+2]
        for t in np.linspace(0, 1, n//(len(Pt) - 3), endpoint=False):
            out.append(0.5*((2*p1) + (-p0 + p2)*t + (2*p0 - 5*p1 + 4*p2 - p3)*t*t + (-p0 + 3*p1 - 3*p2 + p3)*t**3))
    out.append(Pt[-2]); return np.array(out)
def caster_world(fx, fy):
    outline = LineString(smooth(WAY)).buffer(7.0, 8).union(Point(*BALL).buffer(17.0, 16))
    arm = trimesh.creation.extrude_polygon(outline, ARM_Z1 - ARM_Z0); arm.apply_translation([0, 0, ARM_Z0])
    rod = trimesh.creation.cylinder(5.5, 30.0 - ARM_Z0, sections=24); rod.apply_translation([TX, TY, (30.0 + ARM_Z0)/2])
    ring = trimesh.creation.cylinder(17.0, 4.0, sections=32); ring.apply_translation([BALL[0], BALL[1], ARM_Z0 - 2.0])
    ball = trimesh.creation.icosphere(3, BALL_R); ball.apply_translation([BALL[0], BALL[1], GROUND + BALL_R])
    out = []
    for m in (arm, rod, ring, ball):
        m.vertices = m.vertices*[fx, fy, 1]
        if fx*fy < 0: m.invert()
        out.append(m)
    return trimesh.util.concatenate(out[:3]), out[3], np.array([fx*BALL[0], fy*BALL[1], GROUND + BALL_R])

# ------------------------------------------------------------------ masses (kg) — Fusion mass export (mass.json, Oct 5) updated for the as-built parts
M_THIGH, M_SHANK, M_CRANK, M_ROD = 78.4e-3/4, 56.8e-3/4, 21.2e-3/4, 17.2e-3/4      # per leg, printed part + its hardware
M_CASTER = 33e-3 + 8e-3 + 32.9e-3 + 3e-3      # printed rod+arm 33 g, ball ring 8 g, 20 mm steel ball 32.9 g, bolts
M_SERVO = 64e-3                               # HTD-35H
BASE_ITEMS = []
MATNAMES = {(0.20, 0.72, 0.68, 1): 'teal', (0.28, 0.78, 0.74, 1): 'teal_light', (0.24, 0.74, 0.70, 1): 'teal_deck', (0.12, 0.12, 0.14, 1): 'servo_black', (0.15, 0.25, 0.75, 1): 'battery_blue',
            (0.10, 0.50, 0.25, 1): 'pcb_green', (0.42, 0.66, 0.96, 1): 'mantle_blue', (0.36, 0.60, 0.94, 1): 'ear_blue', (0.96, 0.96, 0.95, 1): 'leg_white', (0.85, 0.85, 0.86, 1): 'tpu_grey',
            (0.16, 0.62, 0.58, 1): 'teal_dark', (0.91, 0.36, 0.55, 1): 'caster_pink', (0.52, 0.47, 0.86, 1): 'caster_purple', (0.72, 0.72, 0.76, 1): 'steel'}                               # (name, mass, com_mm, inertia about own COM)

def build(shell=True, casters=True):
    S.NSEG = 72
    L = []      # urdf text lines
    stats = {}
    # ---------------- base visuals
    frame = trimesh.util.concatenate([load_body_stl(f'corner_{t}_PETG.stl') for *_, t in LEGS])
    cages = trimesh.util.concatenate([load_body_stl(f'pod_cage_{t}_PETG.stl') for *_, t in LEGS])
    deck = load_body_stl('deck_plate_PETG.stl')
    servos = trimesh.util.concatenate([leg_to_world(b, fx, fy) for fx, fy, _ in LEGS for b in servo_boxes])
    batt = trimesh.creation.box([105, 35, 24]); batt.apply_translation([0, 0, 56 + 12])           # 3S 2200 between frame and deck
    pi = trimesh.creation.box([85, 56, 16]); pi.apply_translation([-12, 1.2, 84.25 + 8])
    tubes = trimesh.util.concatenate([trimesh.creation.cylinder(8.0, 60.0, sections=20).apply_translation([fx*TX, fy*TY, 26]) for fx, fy, _ in LEGS])
    outer = S.loft_solid(0.0, S.Z0, S.ZT, dz=4.0); inner = S.loft_solid(1.5, S.Z0 - 1, S.ZT, dz=4.0)
    shell_m = to_tm(outer - inner - S.leg_arches())
    shell_solid = to_tm(outer)
    ears = [to_tm(E.ear_solid(side=s, dy=3.0)) for s in (1, -1)]
    vis = [('frame', frame, (0.20, 0.72, 0.68, 1)), ('cages', cages, (0.28, 0.78, 0.74, 1)), ('deck', deck, (0.24, 0.74, 0.70, 1)),
           ('servos', servos, (0.12, 0.12, 0.14, 1)), ('battery', batt, (0.15, 0.25, 0.75, 1)), ('pi', pi, (0.10, 0.50, 0.25, 1)),
           ('caster_tubes', tubes, (0.20, 0.72, 0.68, 1))]
    if shell:
        vis += [('mantle', shell_m, (0.42, 0.66, 0.96, 1)), ('ear_L', ears[0], (0.36, 0.60, 0.94, 1)), ('ear_R', ears[1], (0.36, 0.60, 0.94, 1))]
    # ---------------- base inertia from its components
    items = []
    for fx, fy, tag in LEGS:
        for k, b in enumerate(servo_boxes):
            w = leg_to_world(b, fx, fy); c, I = inertia_of(w, M_SERVO); items.append((f'servo {tag} {"hip" if k == 0 else "crank"}', M_SERVO, c, I))
    items.append(('LiPo 3S 2200', 0.138, np.array([0, 0, 0.068]), box_I(0.138, .105, .035, .024)))
    items.append(('LiPo 3S 650', 0.059, np.array([0.045, 0, 0.090]), box_I(0.059, .060, .030, .018)))
    items.append(('Raspberry Pi 4B', 0.046, np.array([-0.012, 0.0012, 0.092]), box_I(0.046, .085, .056, .016)))
    items.append(('BusLinker + 5 V converter', 0.027, np.array([-0.06, 0, 0.085]), box_I(0.027, .05, .03, .01)))
    c, I = inertia_of(frame, 0.0872 + 0.0112 + 0.0652); items.append(('frame corners + caster tubes + hardware', 0.0872 + 0.0112 + 0.0652, c, I))
    c, I = inertia_of(cages, 0.0888); items.append(('pod cages', 0.0888, c, I))
    c, I = inertia_of(deck, 0.015 + 0.0247 + 0.0116 + 0.0076); items.append(('deck + battery tray + straps', 0.015 + 0.0247 + 0.0116 + 0.0076, c, I))
    m_shell = 0.250; ms = shell_m.copy(); ms.vertices = ms.vertices/1000; ms.density = m_shell/ms.volume
    items.append(('mantle shell v3 (PETG)', m_shell, np.array(ms.center_mass), np.array(ms.moment_inertia)))
    for e, tag in zip(ears, 'LR'):
        c, I = inertia_of(e, 0.043); items.append((f'ear {tag}', 0.043, c, I))
    Mb = sum(i[1] for i in items); com = sum(i[1]*i[2] for i in items)/Mb
    Ib = sum(shift_I(i[3], i[1], i[2] - com) for i in items)
    Ib = np.diag(np.diag(Ib))        # products of inertia are < 2 % of the diagonal (left/right symmetric body); dropped so the inertial frame stays axis-aligned
    com[1] = 0.0
    stats['base_items'] = [(n, round(m*1000, 1), (c*1000).round(1).tolist()) for n, m, c, _ in items]

    def inertial(m, com_m, I):
        return (f'    <inertial>\n      <origin xyz="{com_m[0]:.5f} {com_m[1]:.5f} {com_m[2]:.5f}" rpy="0 0 0"/> <mass value="{m:.4f}"/>\n'
                f'      <inertia ixx="{I[0,0]:.3e}" ixy="{I[0,1]:.3e}" ixz="{I[0,2]:.3e}" iyy="{I[1,1]:.3e}" iyz="{I[1,2]:.3e}" izz="{I[2,2]:.3e}"/>\n    </inertial>')
    MATS = {}
    def visual(fn, col, name):
        key = next((k for k, v in MATS.items() if v == tuple(col)), None)
        if key is None:
            key = MATNAMES.get(tuple(col), f'colour{len(MATS)}'); MATS[key] = tuple(col)
        return f'    <visual> <geometry><mesh filename="{fn}"/></geometry> <material name="{key}"/> </visual>'
    def contact(mu, k=None):
        return f'    <contact> <lateral_friction value="{mu}"/> <rolling_friction value="0.0"/> <spinning_friction value="0.001"/> </contact>'
    def col_box(c, s): return f'    <collision> <origin xyz="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}"/> <geometry><box size="{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}"/></geometry> </collision>'
    def col_sph(c, r): return f'    <collision> <origin xyz="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}"/> <geometry><sphere radius="{r:.4f}"/></geometry> </collision>'
    def joint(name, typ, parent, child, xyz, axis, lo, hi, effort, vel, damp, fric):
        return (f'  <joint name="{name}" type="{typ}">\n    <parent link="{parent}"/> <child link="{child}"/>\n    <origin xyz="{xyz[0]:.5f} {xyz[1]:.5f} {xyz[2]:.5f}" rpy="0 0 0"/> <axis xyz="{axis}"/>\n'
                f'    <limit lower="{lo:.4f}" upper="{hi:.4f}" effort="{effort}" velocity="{vel}"/> <dynamics damping="{damp}" friction="{fric}"/>\n  </joint>')

    L.append('<?xml version="1.0"?>')
    L.append('<!-- Dumbo: MECE 4611 Robotics Studio, Jolie Abadir (jba2141). Generated by gen_urdf.py from the CAD parameters. Units m, kg, rad. -->')
    L.append('<robot name="dumbo">')
    # ---------------- base link
    L.append('  <link name="base">')
    L.append(inertial(Mb, com, Ib))
    for n, m, colr in vis: L.append(visual(export(m, 'base_' + n, (0, 0, 0)), colr, 'mat_' + n))
    L.append(col_box((0, 0, 0.054), (0.290, 0.200, 0.004)))                 # frame plate (z 52..56)
    L.append(col_box((0, 0, 0.0665), (0.170, 0.140, 0.021)))                # deck + battery (z 56..77)
    L.append(col_box((0, 0, 0.0998), (0.300, 0.230, 0.120)))                # mantle, lower two thirds
    L.append(col_sph((0, 0, 0.100), 0.060))                                 # mantle crown
    L.append(contact(0.5))
    L.append('  </link>')
    stats['base'] = (Mb, com, Ib)

    feet = {}; balls = {}
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = K.leg_frame(fx, fy)
        ax = np.cross(e_f, e_d); ax /= np.linalg.norm(ax)                   # + angle = same sense as the leg-plane angle in the CAD scripts
        W = lambda uv, o=0.0: H + e_f*uv[0] + e_d*uv[1] + e_o*o
        Hm, Km, Cm, Tm = W(H0)/1000, W(Kn)/1000, W(Cc)/1000, W(T)/1000
        axs = f'{ax[0]:.5f} {ax[1]:.5f} {ax[2]:.5f}'
        # thigh
        tw = leg_to_world(thigh_m, fx, fy); c, I = inertia_of(tw, M_THIGH); c = c - Hm
        L.append(f'  <link name="thigh_{tag}">'); L.append(inertial(M_THIGH, c, I))
        L.append(visual(export(tw, f'thigh_{tag}', H), (0.96, 0.96, 0.95, 1), f'mat_thigh_{tag}'))
        mc = (W((Kn/2), -28.5) - H)/1000; L.append(col_sph(mc, 0.012)); L.append('  </link>')
        L.append(joint(f'hip_{tag}', 'revolute', 'base', f'thigh_{tag}', Hm, axs, math.radians(-30), math.radians(30), 2.8, 5.8, 0.02, 0.02))
        # shank (+ TPU foot)
        sw = leg_to_world(shank_m, fx, fy); fw, fc = foot_world(fx, fy); c, I = inertia_of(trimesh.util.concatenate([sw.convex_hull, fw]), M_SHANK); c = c - Km
        L.append(f'  <link name="shank_{tag}">'); L.append(inertial(M_SHANK, c, I))
        L.append(visual(export(sw, f'shank_{tag}', W(Kn)), (0.96, 0.96, 0.95, 1), f'mat_shank_{tag}'))
        L.append(visual(export(fw, f'foot_{tag}', W(Kn)), (0.85, 0.85, 0.86, 1), f'mat_foot_{tag}'))
        L.append(col_sph(fc/1000 - Km, 0.012)); L.append(contact(K.MU_FOOT)); L.append('  </link>')
        d = Km - Hm
        L.append(joint(f'knee_{tag}', 'revolute', f'thigh_{tag}', f'shank_{tag}', d, axs, math.radians(K.KNEE_Q_MIN), math.radians(K.KNEE_Q_MAX), 3.7, 7.6, 0.01, 0.01))
        feet[tag] = fc
        # crank (the second servo's horn + arm; body-mounted) and pushrod
        cw = leg_to_world(crank_m, fx, fy); c, I = inertia_of(cw, M_CRANK); c = c - Cm
        L.append(f'  <link name="crank_{tag}">'); L.append(inertial(M_CRANK, c, I))
        L.append(visual(export(cw, f'crank_{tag}', W(Cc)), (0.20, 0.72, 0.68, 1), f'mat_crank_{tag}')); L.append('  </link>')
        L.append(joint(f'crank_{tag}', 'revolute', 'base', f'crank_{tag}', Cm, axs, math.radians(K.CRANK_Q_MIN), math.radians(K.CRANK_Q_MAX), 2.8, 5.8, 0.005, 0.0))
        rw = leg_to_world(rod_m, fx, fy); c, I = inertia_of(rw, M_ROD); c = c - Tm
        L.append(f'  <link name="pushrod_{tag}">'); L.append(inertial(M_ROD, c, I))
        L.append(visual(export(rw, f'pushrod_{tag}', W(T)), (0.16, 0.62, 0.58, 1), f'mat_rod_{tag}')); L.append('  </link>')
        d = Tm - Cm
        L.append(joint(f'rod_{tag}', 'revolute', f'crank_{tag}', f'pushrod_{tag}', d, axs, -2.0, 2.0, 1.0, 20, 0.002, 0.0))
        if casters:
            # caster: rod + arm + ball, slides 0 (down, rolling) .. +30 mm (up, walking) in the frame tube
            aw, bw, bc = caster_world(fx, fy); org = np.array([fx*TX, fy*TY, 0.0])
            c, I = inertia_of(trimesh.util.concatenate([aw.convex_hull, bw]), M_CASTER); c = c - org/1000
            L.append(f'  <link name="caster_{tag}">'); L.append(inertial(M_CASTER, c, I))
            L.append(visual(export(aw, f'caster_arm_{tag}', org), ((0.91, 0.36, 0.55, 1) if fx*fy > 0 else (0.52, 0.47, 0.86, 1)), f'mat_arm_{tag}'))
            L.append(visual(export(bw, f'caster_ball_{tag}', org), (0.72, 0.72, 0.76, 1), f'mat_ball_{tag}'))
            L.append(col_sph((bc - org)/1000, BALL_R/1000)); L.append(contact(K.MU_BALL)); L.append('  </link>')
            L.append(joint(f'caster_slide_{tag}', 'prismatic', 'base', f'caster_{tag}', org/1000, '0 0 1', 0.0, RISE/1000, 200, 0.2, 1.0, 0.0))
            balls[tag] = bc
    L.append('</robot>')
    L[3:3] = [f'  <material name="{k}"><color rgba="{c[0]} {c[1]} {c[2]} {c[3]}"/></material>' for k, c in MATS.items()]
    name = ('dumbo.urdf' if shell else 'dumbo_noshell.urdf') if casters else ('dumbo_nocasters.urdf' if shell else 'dumbo_nocasters_noshell.urdf')
    open(os.path.join(HERE, name), 'w').write('\n'.join(L) + '\n')
    stats['feet'] = feet; stats['balls'] = balls
    stats['total_mass'] = Mb + 4*(M_THIGH + M_SHANK + M_CRANK + M_ROD + (M_CASTER if casters else 0))
    if casters and shell: json.dump(dict(mass=stats['total_mass'], base_mass=Mb, base_com=(com*1000).tolist(), base_I=np.diag(Ib).tolist(), base_items=stats['base_items']), open(os.path.join(HERE, 'out', 'urdf_stats.json'), 'w'))
    return stats

if __name__ == '__main__':
    st = build(True); build(False); s2 = build(True, casters=False); build(False, casters=False); print('no casters mass', round(s2['total_mass'], 4))
    print('total mass kg', round(st['total_mass'], 4), '| base', round(st['base'][0], 4), 'COM mm', (st['base'][1]*1000).round(1))
    print('base inertia diag', np.diag(st['base'][2]).round(6))
    print('feet', {k: v.round(1).tolist() for k, v in st['feet'].items()})
    print('balls', {k: v.round(1).tolist() for k, v in st['balls'].items()})
