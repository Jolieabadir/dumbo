import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_renders"); os.makedirs(OUT, exist_ok=True)
    # hide stray Pi copy (the one far outside the body) and joint glyphs
    for o in root.occurrences:
        if o.component.name.startswith("Raspberry Pi 4B (STEP)") and abs(o.boundingBox.minPoint.z) > 20: o.isLightBulbOn = False
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith("Raspberry Pi 4B (STEP)") and o.boundingBox.minPoint.y*10 < 100: o.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    def pose(hips=None, cranks=None, casters=None):
        for t in ("FL","FR","RL","RR"):
            if hips is not None: J(f"Hip {t}").jointMotion.rotationValue = math.radians(hips[t] if isinstance(hips, dict) else hips)
            if cranks is not None: J(f"Crank {t}").jointMotion.rotationValue = math.radians(cranks)
            if casters is not None: J(f"Caster slide {t}").jointMotion.slideValue = casters/10.0
        adsk.doEvents()
    def shot(name, eye, up=(0,1,0), fit=True):
        cam = vp.camera; cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(0, 12, 0)
        cam.upVector = adsk.core.Vector3D.create(*up); cam.isFitView = fit; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.5)
        vp.saveAsImageFile(os.path.join(OUT, name + ".png"), 2400, 1500)
    ISO = (60, 45, 60)
    pose(0, 0, 0);                     shot("01_hero_iso", ISO)
    shot("02_front", (0, 12, 90)); shot("03_side", (90, 12, 0)); shot("04_top", (0, 120, 0.01), up=(1,0,0))
    pose({"FL":20,"RR":20,"FR":-20,"RL":-20}, 0, 0); shot("05_pose_hybrid_trot", ISO)
    pose(0, 0, 28);                    shot("06_pose_casters_raised", ISO)
    pose(28, -40, 28);                 shot("07_pose_crouch", ISO)
    pose(-28, 0, 0);                   shot("08_pose_sit", ISO)
    pose(0, 0, 0)
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = False
    shot("09_endoskeleton_iso", ISO); shot("10_endoskeleton_top", (0, 120, 0.01), up=(1,0,0))
    shot("11_detail_hip_pod", (40, 20, 30), fit=False)
    shot("12_detail_caster_slide", (25, 12, 30), fit=False)
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("shots done: " + ", ".join(sorted(os.listdir(OUT)))); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
