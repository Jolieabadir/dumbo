import traceback
try:
    import adsk.core, adsk.fusion, os, math, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_renders")
    LOG = '/Users/jolie/Downloads/dumbo_build/log.txt'
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")): o.isLightBulbOn = True
        if o.component.name.startswith("Raspberry Pi 4B (STEP)") and o.boundingBox.minPoint.y*10 < 100: o.isLightBulbOn = False
    adsk.doEvents()
    # centre of the robot (Fusion cm, Y-up): frame underside at 5.2 cm
    C = adsk.core.Point3D.create(0, 7.0, 0)
    moved = []
    for o in root.occurrences:
        if not o.isLightBulbOn or not o.isVisible: continue
        n = o.component.name
        bb = o.boundingBox
        cx = (bb.minPoint.x+bb.maxPoint.x)/2; cy = (bb.minPoint.y+bb.maxPoint.y)/2; cz = (bb.minPoint.z+bb.maxPoint.z)/2
        if n.startswith("Mantle"):      v = (0, 15, 0)
        elif n.startswith("Ear"):       v = (0, 20, 0)
        elif n.startswith(("Raspberry", "Pi")): v = (0, 12, 0)
        elif n.startswith(("BusLinker", "Buck", "DC")): v = (cx*2.5, 9, cz*2.5)
        elif n.startswith("Battery"):   v = (0, 6, 0)
        elif n.startswith(("Thigh", "Shank", "Crank", "Pushrod")):
            r = math.hypot(cx, cz); k = 1.0 if n.startswith("Thigh") else 1.6 if n.startswith("Shank") else 1.3
            v = (cx/r*8*k, -2.5*k, cz/r*8*k)
        elif n.startswith("Caster housing"):
            r = math.hypot(cx, cz); v = (cx/r*4, -9, cz/r*4)
        elif n.startswith("Caster arm"):
            r = math.hypot(cx, cz); v = (cx/r*8, -13, cz/r*8)
        elif "LX-16A" in n or n.lower().startswith("servo"):
            r = math.hypot(cx, cz); v = (cx/r*7, 4, cz/r*7)
        else:                           v = (0, 0, 0)     # frame / spine stays put
        if v == (0, 0, 0): continue
        tf = o.transform; m = adsk.core.Matrix3D.create(); m.translation = adsk.core.Vector3D.create(*v)
        tf.transformBy(m); o.transform = tf; moved.append(n)
    adsk.doEvents(); vp.refresh(); time.sleep(0.5)
    cam = vp.camera; cam.isSmoothTransition = False
    cam.eye = adsk.core.Point3D.create(70, 55, 70); cam.target = adsk.core.Point3D.create(0, 10, 0)
    cam.upVector = adsk.core.Vector3D.create(0,1,0); cam.isFitView = True; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.5)
    cam = vp.camera; e_, t_ = cam.eye, cam.target; cam.isFitView = False
    cam.eye = adsk.core.Point3D.create(t_.x+(e_.x-t_.x)*0.88, t_.y+(e_.y-t_.y)*0.88, t_.z+(e_.z-t_.z)*0.88); vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    vp.saveAsImageFile(os.path.join(OUT, "13_exploded.png"), 2400, 1500)
    # put everything back: discard the uncaptured position change
    if d.snapshots.hasPendingSnapshot: d.snapshots.revertPendingSnapshot()
    adsk.doEvents(); vp.refresh()
    open(LOG,'w').write("explode done, moved: " + ", ".join(moved)); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
