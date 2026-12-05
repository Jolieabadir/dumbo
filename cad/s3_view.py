# quick inspection shot. Set VIEW dict before exec, e.g. VIEW=dict(name='a', eye=(60,45,60), target=(0,12,0), hide=['Mantle','Ear'], fit=True)
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import time
try:
    vp = app.activeViewport; OUT = '/Users/jolie/Downloads/dumbo_renders/step3/wip/'
    v = dict(name='view', eye=(60,45,60), target=(0,12,0), hide=['Mantle','Ear'], fit=True, w=1600, h=1000, up=(0,1,0))
    try: v.update(VIEW)
    except NameError: pass
    hidden = []
    for o in root.occurrences:
        if o.component.name.startswith(tuple(v['hide'])) and o.isLightBulbOn: o.isLightBulbOn = False; hidden.append(o)
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    cam = vp.camera; cam.isSmoothTransition = False
    cam.eye = adsk.core.Point3D.create(*v['eye']); cam.target = adsk.core.Point3D.create(*v['target'])
    cam.upVector = adsk.core.Vector3D.create(*v['up']); cam.isFitView = v['fit']; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    if v.get('ext'): cam.viewExtents = v['ext']
    vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
    vp.saveAsImageFile(OUT + v['name'] + '.png', v['w'], v['h'])
    if v.get('restore', True):
        for o in hidden: o.isLightBulbOn = True
    log('saved ' + v['name'])
except Exception: log(traceback.format_exc())
