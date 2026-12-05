import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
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
    # temporary scale object: 330 ml drink can, 66 mm dia x 123 mm, standing on the ground in front-right of the robot
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp = occ.component; comp.name = "Scale can (temp)"
    sk = comp.sketches.add(comp.xZConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(30, 22, 0), 3.3)
    prof = sk.profiles.item(0)
    ext = comp.features.extrudeFeatures.addSimple(prof, adsk.core.ValueInput.createByReal(12.3), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    bb = body.boundingBox
    # make sure it sits on the ground (y = 0) regardless of which way the extrude went
    dy = -bb.minPoint.y
    if abs(dy) > 1e-6:
        mv = comp.features.moveFeatures; coll = adsk.core.ObjectCollection.create(); coll.add(body)
        m = adsk.core.Matrix3D.create(); m.translation = adsk.core.Vector3D.create(0, dy, 0)
        mv.add(mv.createInput2(coll)) if False else None
        inp = mv.createInput(coll, m); mv.add(inp)
    try:
        lib = app.materialLibraries.itemByName("Fusion Appearance Library")
        ap = None
        for nm in ("Aluminum - Satin", "Aluminum - Anodized Glossy (Grey)", "Steel - Satin"):
            try:
                ap = lib.appearances.itemByName(nm)
                if ap: break
            except Exception: pass
        if ap: body.appearance = ap
    except Exception: pass
    adsk.doEvents(); vp.refresh(); time.sleep(0.4)
    cam = vp.camera; cam.isSmoothTransition = False
    cam.eye = adsk.core.Point3D.create(75, 28, 60); cam.target = adsk.core.Point3D.create(3, 9, 2)
    cam.upVector = adsk.core.Vector3D.create(0,1,0); cam.isFitView = True; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    cam = vp.camera; e, t = cam.eye, cam.target; cam.isFitView = False
    cam.eye = adsk.core.Point3D.create(t.x+(e.x-t.x)*1.05, t.y+(e.y-t.y)*1.05, t.z+(e.z-t.z)*1.05); vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    vp.saveAsImageFile(os.path.join(OUT, "15_context_can.png"), 2400, 1500)
    occ.deleteMe(); adsk.doEvents(); vp.refresh()
    open(LOG,'w').write("context done"); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
