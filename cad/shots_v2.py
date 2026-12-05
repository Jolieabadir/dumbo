import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_renders")
    LOG = '/Users/jolie/Downloads/dumbo_build/log.txt'
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    def shell(on):
        for o in root.occurrences:
            if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = on
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith("Raspberry Pi 4B (STEP)") and o.boundingBox.minPoint.y*10 < 100: o.isLightBulbOn = False
    for t in ("FL","FR","RL","RR"):
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
        J(f"Caster slide {t}").jointMotion.slideValue = 0
    adsk.doEvents()
    def setcam(eye, target, up=(0,1,0), fit=False):
        cam = vp.camera; cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*target)
        cam.upVector = adsk.core.Vector3D.create(*up); cam.isFitView = fit; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    def pullback(k):
        cam = vp.camera; e, t = cam.eye, cam.target
        cam.isFitView = False; cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(t.x+(e.x-t.x)*k, t.y+(e.y-t.y)*k, t.z+(e.z-t.z)*k)
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    def save(name): vp.saveAsImageFile(os.path.join(OUT, name + ".png"), 2400, 1500)
    # front / side: fit, then pull back so ears and casters are inside the frame
    shell(True)
    setcam((0, 12, 90), (0, 10, 0), fit=True); pullback(1.45); save("02_front")
    setcam((90, 12, 0), (0, 10, 0), fit=True); pullback(1.45); save("03_side")
    # transparent-shell pair: same camera with shell on and off (composited later)
    setcam((60, 45, 60), (0, 10, 0), fit=True); pullback(1.1); save("14a_shell_on")
    shell(False); save("14b_shell_off")
    # caster slide detail: look at the front-left caster housing from outside, casters down then up
    setcam((30, 24, -40), (4, 3, -9)); save("12_detail_caster_slide")
    for t in ("FL","FR","RL","RR"): J(f"Caster slide {t}").jointMotion.slideValue = 2.8
    adsk.doEvents(); vp.refresh(); time.sleep(0.4); save("12b_detail_caster_raised")
    for t in ("FL","FR","RL","RR"): J(f"Caster slide {t}").jointMotion.slideValue = 0
    # hip pod / four-bar detail from the outside-front
    setcam((45, 22, -40), (7, 5.4, -9)); save("11_detail_hip_pod")
    shell(True); adsk.doEvents()
    open(LOG,'w').write("shots_v2 done"); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
