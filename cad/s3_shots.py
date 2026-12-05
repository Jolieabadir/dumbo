# Step 3 image set -> ~/Downloads/dumbo_renders/step3/. SHOTS (optional) = list of names to limit.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import time
OUT3 = '/Users/jolie/Downloads/dumbo_renders/step3/'
try:
    vp = app.activeViewport
    try: SHOTS
    except NameError: SHOTS = None
    def want(n): return SHOTS is None or n in SHOTS
    def vis(prefixes, on):
        for o in root.occurrences:
            if o.component.name.startswith(tuple(prefixes)): o.isLightBulbOn = on
    def pose(**kw):
        global POSE
        POSE = kw; exec(open(B + 's3_pose2.py').read(), globals())
    def shot(name, eye, target=(0, 4, 0), up=(0, 1, 0), fit=True, ext=None, ortho=False, w=2400, h=1500):
        if not want(name): return
        cam = vp.camera; cam.isSmoothTransition = False
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType if ortho else adsk.core.CameraTypes.PerspectiveCameraType
        cam.eye = adsk.core.Point3D.create(*eye); cam.target = adsk.core.Point3D.create(*target); cam.upVector = adsk.core.Vector3D.create(*up)
        cam.isFitView = fit
        if ext: cam.viewExtents = ext
        vp.camera = cam; vp.refresh(); adsk.doEvents(); time.sleep(0.4)
        vp.saveAsImageFile(OUT3 + name + '.png', w, h)
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    comp_by_name("HTD-35H (STEP master)").isLightBulbOn = False
    comp_by_name("Raspberry Pi 4B").isLightBulbOn = False
    SHELL = ["Mantle", "Ear"]
    # ---------------- shell on ----------------
    vis(SHELL, True); pose(hip={}, crank={}, caster=0)
    shot('persp_front', (46, 28, 34)); shot('persp_rear', (-44, 26, -36)); shot('persp_low', (40, 6, 30)); shot('persp_top', (20, 55, 18))
    shot('specs_side', (0.01, 10, 60), ortho=False)
    shot('organic', (34, 26, 30), target=(0, 13, 0), fit=False)
    shot('pose_trot_shell', (14, 7, 52), target=(0, 4, 0)) if False else None
    vis(SHELL, False)
    pose(crank={'FL': -60, 'RR': -60}, hip={'FL': -15, 'RR': -15, 'FR': 15, 'RL': 15}, caster=0); shot('pose_trot', (40, 9, 40), target=(0, 3, 0))
    pose(hip={'FL': 10, 'FR': 10, 'RL': -10, 'RR': -10}, crank={'FR': -45}, caster=30); shot('pose_quad', (40, 9, 40), target=(0, 3, 0))
    pose(hip={'FL': -30, 'FR': -30, 'RL': -30, 'RR': -30}, crank={'FL': -60, 'FR': -60, 'RL': -60, 'RR': -60}, caster=0); shot('pose_sit', (40, 9, 40), target=(0, 3, 0))
    pose(hip={'FL': -15}, crank={'FL': -60}, caster=0); shot('pose_reach', (28, 6, 14), target=(8, 1, -9), fit=False, ext=22)
    vis(SHELL, True)
    pose(hip={}, crank={}, caster=0)
    # ---------------- ortho views for dimensions (shell on) ----------------
    shot('ortho_front', (60, 7.84, 0.0001), target=(0, 7.84, 0), ortho=True); shot('ortho_side', (0.0001, 7.84, 60), target=(0, 7.84, 0), ortho=True)
    shot('ortho_top', (0, 80, 0.0001), target=(0, 0, 0), up=(1, 0, 0), ortho=True)
    # ---------------- shell off ----------------
    vis(SHELL, False)
    shot('labeled_iso', (42, 30, 40)); shot('labeled_top', (0, 80, 0.0001), target=(0, 0, 0), up=(1, 0, 0), ortho=True)
    shot('detail_pod', (19, 12, 4), target=(8, 12, -7), fit=False, ext=12)
    shot('detail_caster', (9, 6, -27), target=(0.2, 5, -8.8), fit=False, ext=15)
    shot('detail_power', (22, 30, 16), target=(0, 15, 0), fit=False)
    shot('exploded_src_rest', (42, 30, 40))
    vis(SHELL, True)
    log("shots done", sorted(os.listdir(OUT3)))
except Exception: log(traceback.format_exc())
