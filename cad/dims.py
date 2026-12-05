import traceback
try:
    import adsk.core, adsk.fusion, os, math, time, json
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_renders")
    LOG = '/Users/jolie/Downloads/dumbo_build/log.txt'
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
    for t in ("FL","FR","RL","RR"):
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Knee {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
        J(f"Caster slide {t}").jointMotion.slideValue = 0
    adsk.doEvents()
    info = {}
    def ortho(name, eye, target, up, shift):
        cam = vp.camera; cam.isSmoothTransition = False
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*target)
        cam.upVector = adsk.core.Vector3D.create(*up); cam.isFitView = True
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
        cam = vp.camera; cam.isFitView = False; cam.isSmoothTransition = False
        cam.viewExtents = cam.viewExtents * 1.6
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
        cam = vp.camera; e, t = cam.eye, cam.target
        info[name] = {"target": [t.x, t.y, t.z], "eye": [e.x, e.y, e.z], "extents": cam.viewExtents}
        vp.saveAsImageFile(os.path.join(OUT, name + ".png"), 2400, 1500)
        # second shot displaced by exactly 10 cm along `shift` (screen axis) for pixel/cm calibration
        cam = vp.camera; cam.isSmoothTransition = False; cam.isFitView = False
        cam.eye = adsk.core.Point3D.create(e.x+shift[0], e.y+shift[1], e.z+shift[2])
        cam.target = adsk.core.Point3D.create(t.x+shift[0], t.y+shift[1], t.z+shift[2])
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
        vp.saveAsImageFile(os.path.join(OUT, name + "_shift.png"), 2400, 1500)
    ortho("20_ortho_front", (120, 17, 0), (0, 17, 0), (0, 1, 0), (0, 10, 0))
    ortho("21_ortho_side",  (0, 17, 120), (0, 17, 0), (0, 1, 0), (0, 10, 0))
    ortho("22_ortho_top",   (0, 160, 0.001), (0, 17, 0), (1, 0, 0), (10, 0, 0))
    cam = vp.camera; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType; vp.camera = cam
    open(os.path.join(OUT, "ortho_info.json"), "w").write(json.dumps(info))
    open(LOG,'w').write("dims done " + json.dumps(info)); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
