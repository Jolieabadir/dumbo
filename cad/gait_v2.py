import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_gait"); os.makedirs(OUT, exist_ok=True)
    LOG = '/Users/jolie/Downloads/dumbo_build/log.txt'
    for f in os.listdir(OUT):
        if f.endswith(".png"): os.remove(os.path.join(OUT, f))
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]

    # ---- four-bar model (same numbers as the CAD): shank angle for a crank angle, relative to rest ----
    R, Cx, Cz, ATT, LUG, TH, PHI0 = 20.0, -30.0, -5.0, 40.0, 15.0, 15.0, -10.0
    K = (70*math.sin(math.radians(TH)), -70*math.cos(math.radians(TH)))
    def P(phi):
        u = (math.sin(math.radians(phi)), -math.cos(math.radians(phi)))
        return (K[0]+ATT*u[0]-LUG*math.cos(math.radians(phi)), K[1]+ATT*u[1]-LUG*math.sin(math.radians(phi)))
    def T(c): return (Cx+R*math.sin(math.radians(c)), Cz-R*math.cos(math.radians(c)))
    p0 = P(PHI0); t0 = T(-90); ROD = math.hypot(p0[0]-t0[0], p0[1]-t0[1])
    def shank_for_crank(cdeg):
        t = T(-90+cdeg)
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

    # ---- gait profile: p in [0,1). stance = first half, constant hip velocity (no foot slip);
    #      swing = second half, hip returns with velocity-matched ends, knee lifts on a raised cosine ----
    HIP_AMP, CRANK_AMP = 15.0, 60.0          # crank stays inside its +/-60 deg limit -> no four-bar branch flip
    A = (2*HIP_AMP)/(2*math.pi)              # sine term so swing velocity matches stance velocity at both ends
    def hip_of(p):
        p %= 1.0
        if p < 0.5:  return HIP_AMP - 4*HIP_AMP*p                        # +15 -> -15 linearly
        q = (p-0.5)/0.5
        return -HIP_AMP + 2*HIP_AMP*q - A*math.sin(2*math.pi*q)          # -15 -> +15, C1-continuous with stance
    def crank_of(p):
        p %= 1.0
        if p < 0.5:  return 0.0
        q = (p-0.5)/0.5
        return -CRANK_AMP*0.5*(1-math.cos(2*math.pi*q))                  # 0 -> -60 -> 0, zero slope at ends

    # ---- scene: shell on, joints/glyphs off, casters down (hybrid trot), loop closed ----
    for t in ("FL","FR","RL","RR"):
        for n in ("Pushrod", "Crank tip", "Crank", "Knee", "Hip"):
            J(f"{n} {t}").isSuppressed = False
        for o in root.occurrences:
            if o.component.name.startswith(f"Pushrod {t}"): o.isLightBulbOn = True
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
        try: J(f"Caster slide {t}").jointMotion.slideValue = 0.0
        except Exception: pass
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
        if o.component.name.startswith("Raspberry Pi 4B (STEP)") and o.boundingBox.minPoint.y*10 < 100: o.isLightBulbOn = False
    adsk.doEvents()

    # ---- camera: fit once, then pull in 25% and orbit slowly (Y-up) ----
    cam = vp.camera; cam.isSmoothTransition = False
    cam.eye = adsk.core.Point3D.create(60, 40, 60); cam.target = adsk.core.Point3D.create(0, 9, 0)
    cam.upVector = adsk.core.Vector3D.create(0,1,0); cam.isFitView = True; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.3)
    cam = vp.camera; e, tg = cam.eye, cam.target
    dx, dy, dz = e.x-tg.x, e.y-tg.y, e.z-tg.z
    rad = math.hypot(dx, dz)*1.12; hgt = dy*0.95; az0 = math.atan2(dz, dx)
    N_CYCLE, N_CYCLES, FPS = 48, 3, 30
    N = N_CYCLE*N_CYCLES; ORBIT = math.radians(45.0)
    for i in range(N):
        p = i / N_CYCLE
        for t, off in (("FL",0.0),("RR",0.0),("FR",0.5),("RL",0.5)):
            hip = hip_of(p+off); crank = crank_of(p+off); knee = shank_for_crank(crank)
            J(f"Hip {t}").jointMotion.rotationValue = math.radians(hip)
            J(f"Knee {t}").jointMotion.rotationValue = math.radians(knee)
            J(f"Crank {t}").jointMotion.rotationValue = math.radians(crank)
        az = az0 + ORBIT*(i/(N-1))
        cam = vp.camera; cam.isSmoothTransition = False; cam.isFitView = False
        cam.eye = adsk.core.Point3D.create(tg.x+rad*math.cos(az), tg.y+hgt, tg.z+rad*math.sin(az))
        cam.target = adsk.core.Point3D.create(tg.x, tg.y, tg.z); cam.upVector = adsk.core.Vector3D.create(0,1,0)
        vp.camera = cam
        adsk.doEvents(); vp.refresh(); adsk.doEvents(); time.sleep(0.04)
        vp.saveAsImageFile(os.path.join(OUT, f"f_{i:03d}.png"), 1920, 1200)
        if i % 12 == 0: open(LOG,'w').write(f"gait v2 frame {i}/{N}")
    for t in ("FL","FR","RL","RR"):
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
    adsk.doEvents()
    open(LOG,'w').write(f"gait v2 done: {N} frames @ {FPS} fps, rod {ROD:.1f}, knee at crank -60: {shank_for_crank(-60):.1f}"); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
