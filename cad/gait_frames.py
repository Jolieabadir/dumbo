import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_gait"); os.makedirs(OUT, exist_ok=True)
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    # ---- four-bar model (same numbers as the CAD): returns shank angle for a crank angle, relative to rest ----
    R, Cx, Cz, ATT, LUG, TH, PHI0 = 20.0, -30.0, -5.0, 40.0, 15.0, 15.0, -10.0
    K = (70*math.sin(math.radians(TH)), -70*math.cos(math.radians(TH)))
    def P(phi):
        u = (math.sin(math.radians(phi)), -math.cos(math.radians(phi)))
        return (K[0]+ATT*u[0]-LUG*math.cos(math.radians(phi)), K[1]+ATT*u[1]-LUG*math.sin(math.radians(phi)))
    def T(c): return (Cx+R*math.sin(math.radians(c)), Cz-R*math.cos(math.radians(c)))
    p0 = P(PHI0); t0 = T(-90); ROD = math.hypot(p0[0]-t0[0], p0[1]-t0[1])
    def shank_for_crank(cdeg):
        t = T(-90+cdeg)
        # bisection on the closed-loop equation, starting from a coarse bracket around the rest branch
        f = lambda p: math.hypot(P(p)[0]-t[0], P(p)[1]-t[1]) - ROD
        lo, hi = -80.0, 60.0
        grid = [lo + k*(hi-lo)/140 for k in range(141)]
        best = min(grid, key=lambda p: abs(f(p)))
        a, b = best-1.0, best+1.0
        if f(a)*f(b) > 0: return best - PHI0
        for _ in range(40):
            m = (a+b)/2
            if f(a)*f(m) <= 0: b = m
            else: a = m
        return (a+b)/2 - PHI0
    # open the loop: hide pushrods and suspend their pivots; drive hip, crank, knee explicitly
    for t in ("FL","FR","RL","RR"):
        J(f"Pushrod {t}").isSuppressed = False; J(f"Crank tip {t}").isSuppressed = False
        for o in root.occurrences:
            if o.component.name.startswith(f"Pushrod {t}"): o.isLightBulbOn = True
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
    adsk.doEvents()
    cam = vp.camera; cam.isSmoothTransition = False
    cam.eye = adsk.core.Point3D.create(60, 40, 60); cam.target = adsk.core.Point3D.create(0, 12, 0)
    cam.upVector = adsk.core.Vector3D.create(0,1,0); cam.isFitView = True; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    vp.camera = cam; vp.refresh(); adsk.doEvents()
    N = 96; HIP_AMP, CRANK_AMP = 15.0, 100.0
    for i in range(N):
        ph = 2*math.pi*i/N
        for t, off in (("FL",0.0),("RR",0.0),("FR",math.pi),("RL",math.pi)):
            hip = HIP_AMP*math.sin(ph+off)
            lift = max(0.0, math.cos(ph+off))
            crank = -CRANK_AMP*lift                       # crank swings forward-down to lift the foot
            knee = shank_for_crank(crank)
            J(f"Hip {t}").jointMotion.rotationValue = math.radians(hip)
            J(f"Knee {t}").jointMotion.rotationValue = math.radians(knee)      # set the knee first so the loop closes on the right branch
            J(f"Crank {t}").jointMotion.rotationValue = math.radians(crank)
        adsk.doEvents(); vp.refresh(); adsk.doEvents(); time.sleep(0.05)
        vp.saveAsImageFile(os.path.join(OUT, f"f_{i:03d}.png"), 1600, 1000)
    for t in ("FL","FR","RL","RR"):
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(f"{N} frames v3, rod {ROD:.1f}, knee at crank -50: {shank_for_crank(-50):.1f}"); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
