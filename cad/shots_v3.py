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
    for t in ("FL","FR","RL","RR"):
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
        J(f"Caster slide {t}").jointMotion.slideValue = 0
    def setcam(eye, target, up=(0,1,0), fit=False):
        cam = vp.camera; cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*target)
        cam.upVector = adsk.core.Vector3D.create(*up); cam.isFitView = fit; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    def save(name): vp.saveAsImageFile(os.path.join(OUT, name + ".png"), 2400, 1500)
    shell(False); adsk.doEvents()
    # hip pod FL: hip at robot (88,90,54) -> Fusion (8.8, 13.2, -9)
    T = (8.8, 12.5, -9.0); setcam((T[0]+34, T[1]+17, T[2]-34), T); save("11_detail_hip_pod")
    # caster FL: housing at robot (40,88) -> Fusion (4, ~11, -8.8)
    T = (1.2, 10.5, -8.8); setcam((T[0]+34, T[1]+15, T[2]-38), T); save("12_detail_caster_slide")
    for t in ("FL","FR","RL","RR"): J(f"Caster slide {t}").jointMotion.slideValue = 2.8
    adsk.doEvents(); vp.refresh(); time.sleep(0.4); save("12b_detail_caster_raised")
    for t in ("FL","FR","RL","RR"): J(f"Caster slide {t}").jointMotion.slideValue = 0
    shell(True); adsk.doEvents()
    open(LOG,'w').write("shots_v3 done"); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
