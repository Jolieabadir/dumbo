# HTD-35H servos from the real STEP (GrabCAD "Hiwonder HTD-35H Servo", GE GH). Each servo = wrapper component holding an
# occurrence of the STEP master, placed so the drive-horn face sits at o = horn_face and the shaft is 10 mm from the lower end.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    P_ = json.load(open(B + 'params.json')); CRANK_UV = tuple(P_['FB4']['C']); SV = P_['SERVO']
    ch = comp_by_name("Chassis").component
    for o in list(ch.occurrences): o.deleteMe()
    removed = drop(["HTD-35H servo"])
    master = comp_by_name("HTD-35H (STEP master)")
    master.isLightBulbOn = False
    mc = master.component
    made = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        # local x -> ax_x, local y -> +e_d (shaft 10 mm from the y=40 end => that end is 'down'), local z -> +e_o
        cr = (e_f[1]*e_d[2]-e_f[2]*e_d[1], e_f[2]*e_d[0]-e_f[0]*e_d[2], e_f[0]*e_d[1]-e_f[1]*e_d[0])   # e_f x e_d
        ax_x = e_f if sum(cr[i]*e_o[i] for i in range(3)) > 0 else tuple(-v for v in e_f)
        def fv(a): return (a[0], a[2], -a[1])     # robot dir -> fusion dir
        for nm, (u, v) in (("hip", (0.0, 0.0)), ("crank", CRANK_UV)):
            pt = LP(H, e_f, e_d, u, v)
            S = tuple(pt[i] + e_o[i]*SV['case_front'] for i in range(3))        # drive horn base (case top face) centre
            X, Y, Z = fv(ax_x), fv(e_d), fv(e_o)
            Sw = W(*S); lx, ly, lz = 1.0, 3.0, 4.0                                # local shaft point (cm): (10, 30, 40) mm
            tx = Sw.x - (X[0]*lx + Y[0]*ly + Z[0]*lz); ty = Sw.y - (X[1]*lx + Y[1]*ly + Z[1]*lz); tz = Sw.z - (X[2]*lx + Y[2]*ly + Z[2]*lz)
            m = adsk.core.Matrix3D.create()
            m.setWithArray([X[0], Y[0], Z[0], tx, X[1], Y[1], Z[1], ty, X[2], Y[2], Z[2], tz, 0, 0, 0, 1])
            w = new_comp(f"HTD-35H servo {nm} {tag}")
            occ = w.component.occurrences.addExistingComponent(mc, m)
            rigid(w)
            made.append((tag, nm))
    try: d.snapshots.add()
    except Exception: pass
    log(f"removed {removed}; made {len(made)} STEP servos")
except Exception: log(traceback.format_exc())
