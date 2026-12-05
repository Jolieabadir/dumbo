import traceback
try:
    import adsk.core, adsk.fusion, os, time
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    vp = app.activeViewport; OUT = os.path.expanduser("~/Downloads/dumbo_renders")
    th = [o for o in root.occurrences if o.component.name.startswith("Thigh FL")][0]
    prev = {o.entityToken: o.isLightBulbOn for o in root.occurrences}
    for o in root.occurrences: o.isLightBulbOn = (o == th)
    gp = d.designType  # noop
    adsk.doEvents()
    b = th.boundingBox
    c = adsk.core.Point3D.create((b.minPoint.x+b.maxPoint.x)/2, (b.minPoint.y+b.maxPoint.y)/2, (b.minPoint.z+b.maxPoint.z)/2)
    for i, eye in enumerate(((c.x+20, c.y+10, c.z-20), (c.x-20, c.y+6, c.z-14))):
        cam = vp.camera; cam.isSmoothTransition = False
        cam.target = c; cam.eye = adsk.core.Point3D.create(*eye); cam.upVector = adsk.core.Vector3D.create(0,1,0)
        cam.isFitView = True; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.5)
        vp.saveAsImageFile(os.path.join(OUT, f"grabcad_thigh_{i+1}.png"), 1600, 1200)
    for o in root.occurrences:
        if o.entityToken in prev: o.isLightBulbOn = prev[o.entityToken]
    adsk.doEvents(); vp.refresh()
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("thigh preview done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())
