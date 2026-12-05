# Kinematic posing (no solver): POSE = dict(hip={tag:deg}, crank={tag:cmd}, caster=mm). Crank cmd per Astra (0 rest, -60 lift).
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    FB = json.load(open(B + 'params.json'))['FB4']
    P = dict(hip={}, crank={}, caster=0.0)
    try: P.update(POSE)
    except NameError: pass
    for j in root.asBuiltJoints:
        if j.name.split(" ")[0] in ("Hip", "Knee", "Crank", "Pushrod"):
            try: j.isSuppressed = True
            except Exception: pass
    def solve(h, c, phi_guess):
        th = math.radians(FB['thigh_deg'] + h); K = (70*math.sin(th), 70*math.cos(th))
        ca = math.radians(FB['crank_rest'] + c); T = (FB['C'][0] + FB['r']*math.cos(ca), FB['C'][1] + FB['r']*math.sin(ca))
        a, b, L = FB['a'], FB['b'], FB['L']
        def Pp(ph): return (K[0] + a*math.sin(ph) - b*math.cos(ph), K[1] + a*math.cos(ph) + b*math.sin(ph))
        def f(ph): p = Pp(ph); return math.hypot(p[0]-T[0], p[1]-T[1]) - L
        best = None; prev = None
        for i in range(-900, 901):
            ph = phi_guess + math.radians(i*0.1)
            v = f(ph)
            if prev is not None and prev[1]*v <= 0:
                lo, hi = prev[0], ph
                for _ in range(40):
                    mid = (lo+hi)/2
                    if f(lo)*f(mid) <= 0: hi = mid
                    else: lo = mid
                r = (lo+hi)/2
                if best is None or abs(r-phi_guess) < abs(best-phi_guess): best = r
            prev = (ph, v)
        return th, K, ca, T, best, Pp(best)
    th0, K0, ca0, T0, ph0, P0 = solve(0, 0, math.radians(FB['shank_deg']))
    def rotm(ang, axis, pt):
        m = adsk.core.Matrix3D.create(); m.setToRotation(ang, adsk.core.Vector3D.create(axis[0], axis[2], -axis[1]), W(*pt)); return m
    def trans(vec):
        m = adsk.core.Matrix3D.create(); m.translation = adsk.core.Vector3D.create(vec[0]/10, vec[2]/10, -vec[1]/10); return m
    report = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        n = (e_d[1]*e_f[2]-e_d[2]*e_f[1], e_d[2]*e_f[0]-e_d[0]*e_f[2], e_d[0]*e_f[1]-e_d[1]*e_f[0])   # +angle: v toward u
        def X(p2): return tuple(H[i] + e_f[i]*p2[0] + e_d[i]*p2[1] for i in range(3))
        h = P['hip'].get(tag, 0.0); c = P['crank'].get(tag, 0.0)
        th, K, ca, T, ph, Pn = solve(h, c, ph0)
        Cp = X(tuple(FB['C']))
        Mt = rotm(th - th0, n, H)
        Ms = rotm(ph - ph0, n, X(K0)); Ms.transformBy(trans(tuple(X(K)[i] - X(K0)[i] for i in range(3))))
        Mc = rotm(ca - ca0, n, Cp)
        a0 = math.atan2(P0[0]-T0[0], P0[1]-T0[1]); a1 = math.atan2(Pn[0]-T[0], Pn[1]-T[1])
        Mr = rotm(a1 - a0, n, X(T0)); Mr.transformBy(trans(tuple(X(T)[i] - X(T0)[i] for i in range(3))))
        for nm, M in ((f"Thigh {tag}", Mt), (f"Shank {tag}", Ms), (f"Crank {tag}", Mc), (f"Pushrod {tag}", Mr)):
            o = comp_by_name(nm)
            if o: o.transform = M
        F = X((K[0] + 70*math.sin(ph), K[1] + 70*math.cos(ph)))
        report.append((tag, h, c, "knee", round(math.degrees((ph-ph0) - (th-th0)), 1), "foot z", round(F[2], 1)))
    for t in ("FL", "FR", "RL", "RR"):
        for j in root.asBuiltJoints:
            if j.name == f"Caster slide {t}":
                try: j.jointMotion.slideValue = P['caster']/10.0
                except Exception: pass
    adsk.doEvents(); app.activeViewport.refresh()
    log(*report)
except Exception: log(traceback.format_exc())
