# Ray-traced renders with Fusion's Render API (local renderer). RJOBS = [(name, eye, target)] ; quality via RQ.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import time
OUT3 = '/Users/jolie/Downloads/dumbo_renders/step3/'
try:
    try: RJOBS
    except NameError: RJOBS = [('hero_rt', (46, 24, 36), (0, 6, 0))]
    rm = d.renderManager
    info = [n for n in dir(rm) if not n.startswith('_')]
    r = rm.rendering
    try: r.aspectRatio = adsk.fusion.RenderAspectRatios.CustomRenderAspectRatio
    except Exception: pass
    try: r.resolution = adsk.fusion.RenderResolutions.CustomRenderResolution; r.resolutionWidth = 2400; r.resolutionHeight = 1500
    except Exception as e: info.append(f"res {e}")
    try: r.renderQuality = 70
    except Exception as e: info.append(f"q {e}")
    try:
        ss = rm.sceneSettings
        try: ss.groundPlaneReflectivity = 0.15
        except Exception: pass
        try: ss.isGroundFlattened = True
        except Exception: pass
        try: ss.isGroundDisplayed = True
        except Exception: pass
    except Exception as e: info.append(f"scene {e}")
    done = []
    for name, eye, tgt in RJOBS:
        cam = app.activeViewport.camera; cam.isSmoothTransition = False; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*tgt); cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
        cam.isFitView = True; app.activeViewport.camera = cam; app.activeViewport.refresh(); adsk.doEvents()
        fut = r.startLocalRender(OUT3 + name + '.png', app.activeViewport.camera)
        t0 = time.time()
        while time.time() - t0 < 600:
            adsk.doEvents(); time.sleep(1.0)
            st = fut.renderState
            if st == adsk.fusion.LocalRenderStates.FinishedLocalRenderState or st == adsk.fusion.LocalRenderStates.FailedLocalRenderState: break
        done.append((name, str(fut.renderState), round(time.time() - t0)))
    log("render", done, info[:30])
except Exception: log(traceback.format_exc())
