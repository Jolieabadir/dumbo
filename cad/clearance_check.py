import traceback
try:
    import adsk.core, adsk.fusion, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    mm = app.measureManager
    LOG = '/Users/jolie/Downloads/dumbo_build/log.txt'
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    # ---- four-bar knee solution (same as gait_v2) ----
    R, Cx, Cz, ATT, LUG, TH, PHI0 = 20.0, -30.0, -5.0, 40.0, 15.0, 15.0, -10.0
    K = (70*math.sin(math.radians(TH)), -70*math.cos(math.radians(TH)))
    def P(phi):
        u = (math.sin(math.radians(phi)), -math.cos(math.radians(phi)))
        return (K[0]+ATT*u[0]-LUG*math.cos(math.radians(phi)), K[1]+ATT*u[1]-LUG*math.sin(math.radians(phi)))
    def T(c): return (Cx+R*math.sin(math.radians(c)), Cz-R*math.cos(math.radians(c)))
    p0 = P(PHI0); t0 = T(-90); ROD = math.hypot(p0[0]-t0[0], p0[1]-t0[1])
    def knee_for(cdeg):
        t = T(-90+cdeg); f = lambda p: math.hypot(P(p)[0]-t[0], P(p)[1]-t[1]) - ROD
        grid = [-80.0 + k for k in range(141)]; best = min(grid, key=lambda p: abs(f(p)))
        a, b = best-1.0, best+1.0
        if f(a)*f(b) > 0: return best - PHI0
        for _ in range(40):
            m = (a+b)/2
            if f(a)*f(m) <= 0: b = m
            else: a = m
        return (a+b)/2 - PHI0
    HIP_AMP, CRANK_AMP = 15.0, 60.0; A = (2*HIP_AMP)/(2*math.pi)
    def hip_of(p):
        p %= 1.0
        if p < 0.5: return HIP_AMP - 4*HIP_AMP*p
        q = (p-0.5)/0.5; return -HIP_AMP + 2*HIP_AMP*q - A*math.sin(2*math.pi*q)
    def crank_of(p):
        p %= 1.0
        if p < 0.5: return 0.0
        q = (p-0.5)/0.5; return -CRANK_AMP*0.5*(1-math.cos(2*math.pi*q))
    def set_leg(t, hip, crank):
        J(f"Hip {t}").jointMotion.rotationValue = math.radians(hip)
        J(f"Knee {t}").jointMotion.rotationValue = math.radians(knee_for(crank))
        J(f"Crank {t}").jointMotion.rotationValue = math.radians(crank)
    def bodies(prefix):
        out = []
        for o in root.occurrences:
            if o.component.name.startswith(prefix) and o.isLightBulbOn:
                out += [b for b in o.bRepBodies if b.isLightBulbOn]
        return out
    SIDE = {"FL": "L", "RL": "L", "FR": "R", "RR": "R"}
    def caster_bodies(side):
        tags = ("FL", "RL") if side == "L" else ("FR", "RR")
        out = []
        for t in tags: out += bodies(f"Caster arm {t}") + bodies(f"Caster housing {t}")
        return out
    def leg_bodies(t):
        out = []
        for n in ("Thigh", "Shank", "Crank", "Pushrod"): out += bodies(f"{n} {t}")
        return out
    def min_gap(t):
        best = 1e9
        for a in leg_bodies(t):
            for b in caster_bodies(SIDE[t]):
                try:
                    v = mm.measureMinimumDistance(a, b).value * 10.0   # mm
                    best = min(best, v)
                except Exception: pass
        return best
    for t in SIDE:
        try: J(f"Caster slide {t}").jointMotion.slideValue = 0.0
        except Exception: pass
    report = []; worst = {}
    # gait: 12 phases of the diagonal trot, casters down
    for i in range(12):
        ph = i/12
        for t, off in (("FL",0.0),("RR",0.0),("FR",0.5),("RL",0.5)): set_leg(t, hip_of(ph+off), crank_of(ph+off))
        adsk.doEvents()
        row = {t: min_gap(t) for t in SIDE}
        for t, v in row.items(): worst[t] = min(worst.get(t, 1e9), v)
        report.append(f"gait {ph:.2f}: " + "  ".join(f"{t} {v:5.1f}" for t, v in row.items()))
    # full-range extremes: every leg at hip -30/+30 with crank 0/-60 (casters down, worst case)
    for hip in (-30.0, 30.0):
        for cr in (0.0, -60.0):
            for t in SIDE: set_leg(t, hip, cr)
            adsk.doEvents()
            row = {t: min_gap(t) for t in SIDE}
            for t, v in row.items(): worst[t] = min(worst.get(t, 1e9), v)
            report.append(f"hip {hip:+.0f} crank {cr:.0f}: " + "  ".join(f"{t} {v:5.1f}" for t, v in row.items()))
    for t in SIDE: set_leg(t, 0.0, 0.0)
    adsk.doEvents()
    # static: housings vs electronics / servos / frame top clutter
    stat = []
    for side in ("L", "R"):
        for nm in ("BusLinker", "DC-DC", "Battery", "Raspberry", "Lewansoul", "LX-16A"):
            g = 1e9
            for a in bodies(nm):
                for b in caster_bodies(side):
                    try: g = min(g, mm.measureMinimumDistance(a, b).value*10.0)
                    except Exception: pass
            if g < 1e8: stat.append(f"{side} casters vs {nm}: {g:.1f} mm")
    txt = "CLEARANCE (mm, leg vs same-side caster parts; 0 = touching/overlap)\n" + "\n".join(report) + \
          "\nWORST: " + "  ".join(f"{t} {v:.1f}" for t, v in worst.items()) + "\n" + "\n".join(stat)
    open(LOG, 'w').write(txt); print(txt)
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
