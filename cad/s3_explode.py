# Exploded views: 'exploded' (whole robot) and 'exploded_leg' (FL leg module). Restores the assembly after.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
import time
OUT3 = '/Users/jolie/Downloads/dumbo_renders/step3/'
try:
    vp = app.activeViewport
    POSE = dict(hip={}, crank={}, caster=0); exec(open(B + 's3_pose2.py').read(), globals())
    for j in root.asBuiltJoints:
        try: j.isSuppressed = True
        except Exception: pass
    grounded = []
    for o in root.occurrences:
        if o.isGrounded: grounded.append(o); o.isGrounded = False
    saved = {o.name: o.transform.copy() for o in root.occurrences}
    def mv(o, v):
        m = o.transform.copy(); t = m.translation; t.x += v[0]/10; t.y += v[2]/10; t.z += -v[1]/10; m.translation = t; o.transform = m
    def tagof(n):
        for t in ("FL", "FR", "RL", "RR"):
            if n.endswith(" " + t): return t
    def shot(name, eye, target=(0, 6, 0)):
        cam = vp.camera; cam.isSmoothTransition = False; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*target); cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
        cam.isFitView = True; vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
        vp.saveAsImageFile(OUT3 + name + '.png', 2400, 1500)
    # ---- whole robot ----
    for o in root.occurrences:
        n = o.component.name; t = tagof(n)
        if n.startswith("Mantle"): mv(o, (0, 0, 200))
        elif n.startswith("Ear fin"): mv(o, (0, 90 if n.endswith("L") else -90, 230))
        elif n.startswith(("BusLinker",)): mv(o, (0, 0, 150))
        elif n.startswith(("Raspberry Pi 4B (STEP)", "5V regulator")): mv(o, (0, 0, 120))
        elif n.startswith(("Electronics deck", "Hardware power")): mv(o, (0, 0, 95))
        elif n.startswith(("LiPo",)): mv(o, (0, 0, 60))
        elif n.startswith(("Battery straps",)): mv(o, (0, 0, 75))
        elif n.startswith(("Battery tray",)): mv(o, (0, 0, 30))
        elif t:
            fx = 1 if t[0] == 'F' else -1; fy = 1 if t[1] == 'L' else -1
            H, e_f, e_o, e_d = leg_frame(fx, fy)
            k = {"Pod cage": 25, "HTD-35H servo": 55, "Thigh": 110, "Crank": 140, "Pushrod": 165, "Shank": 135, "Caster housing": 40, "Caster lock": 60, "Caster arm": 80}
            for p, d in k.items():
                if n.startswith(p):
                    dz = -60 if p in ("Shank",) else (-50 if p.startswith("Caster") else 0)
                    if p.startswith("Caster"): mv(o, (0, fy*d, dz))
                    else: mv(o, (e_o[0]*d, e_o[1]*d, e_o[2]*d + dz))
        elif n.startswith("Hardware frame"): mv(o, (0, 0, 15))
        elif n.startswith("Hardware casters"): mv(o, (0, 0, -20))
    vp.refresh(); adsk.doEvents()
    shot('exploded', (60, 40, 55))
    for o in root.occurrences:
        if o.name in saved: o.transform = saved[o.name]
    # ---- FL leg module ----
    keep = ("Thigh FL", "Shank FL", "Crank FL", "Pushrod FL", "HTD-35H servo hip FL", "HTD-35H servo crank FL", "Pod cage FL")
    vis0 = {o.name: o.isLightBulbOn for o in root.occurrences}
    H, e_f, e_o, e_d = leg_frame(1, 1)
    for o in root.occurrences:
        n = o.component.name
        o.isLightBulbOn = n.startswith(keep)
        d = {"Pod cage FL": -70, "HTD-35H servo": -35, "Thigh FL": 30, "Crank FL": 70, "Pushrod FL": 100, "Shank FL": 55}
        for p, v in d.items():
            if n.startswith(p) and (p != "HTD-35H servo" or n.endswith("FL")): mv(o, (e_o[0]*v, e_o[1]*v, e_o[2]*v - (40 if p == "Shank FL" else 0)))
    vp.refresh(); adsk.doEvents()
    shot('exploded_leg', (25, 14, 22), target=(9, 6, -9))
    for o in root.occurrences:
        if o.name in saved: o.transform = saved[o.name]
        if o.name in vis0: o.isLightBulbOn = vis0[o.name]
    comp_by_name("HTD-35H (STEP master)").isLightBulbOn = False; comp_by_name("Raspberry Pi 4B").isLightBulbOn = False
    for g in grounded: g.isGrounded = True
    for j in root.asBuiltJoints:
        if j.name.startswith(("Caster",)) or j.name.endswith("mount"):
            try: j.isSuppressed = False
            except Exception: pass
    log("exploded done")
except Exception: log(traceback.format_exc())
