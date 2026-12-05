# Trot animation frames (and caster-mode clip). MODE='trot' | 'casters'. Frames -> dumbo_renders/step3/<MODE>/f_###.png
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import time
try:
    try: MODE
    except NameError: MODE = 'trot'
    OUTD = f'/Users/jolie/Downloads/dumbo_renders/step3/{MODE}/'; os.makedirs(OUTD, exist_ok=True)
    for f in os.listdir(OUTD):
        if f.endswith('.png'): os.remove(OUTD + f)
    vp = app.activeViewport
    cam = vp.camera; cam.isSmoothTransition = False; cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    cam.eye = adsk.core.Point3D.create(46, 22, 36); cam.target = adsk.core.Point3D.create(0, 4, 0); cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
    cam.isFitView = True; vp.camera = cam; vp.refresh(); adsk.doEvents()
    cam = vp.camera; cam.isFitView = False; vp.camera = cam
    def leg_state(s):                 # s in [0,1): 0..0.5 stance, 0.5..1 swing
        if s < 0.5:
            t = s / 0.5; return 15 - 30*t, 0.0
        t = (s - 0.5) / 0.5; return -15 + 30*(0.5 - 0.5*math.cos(math.pi*t)), -60*math.sin(math.pi*t)
    frames = []
    if MODE == 'trot':
        N = 48
        for k in range(N):
            ph = k / N; hip = {}; cr = {}
            for t, off in (("FL", 0.0), ("RR", 0.0), ("FR", 0.5), ("RL", 0.5)):
                h, c = leg_state((ph + off) % 1.0)
                sgn = 1 if t[0] == 'F' else 1
                hip[t] = h; cr[t] = c
            frames.append(dict(hip=hip, crank=cr, caster=0))
    else:
        for k in range(16): frames.append(dict(hip={}, crank={}, caster=30.0*k/15))
        N = 48; order = ("FL", "RR", "FR", "RL")
        for k in range(N):
            ph = k / N; hip = {}; cr = {}
            for i, t in enumerate(order):
                s = (ph - i/4.0) % 1.0
                if s < 0.25: tt = s/0.25; h = -12 + 24*(0.5 - 0.5*math.cos(math.pi*tt)); c = -60*math.sin(math.pi*tt)
                else: tt = (s-0.25)/0.75; h = 12 - 24*tt; c = 0.0
                hip[t] = h; cr[t] = c
            frames.append(dict(hip=hip, crank=cr, caster=30.0))
    for i, P in enumerate(frames):
        POSE = P; exec(open(B + 's3_pose2.py').read(), globals())
        vp.refresh(); adsk.doEvents()
        vp.saveAsImageFile(OUTD + f'f_{i:03d}.png', 1600, 1000)
    POSE = dict(hip={}, crank={}, caster=0); exec(open(B + 's3_pose2.py').read(), globals())
    log(f"{MODE}: {len(frames)} frames")
except Exception: log(traceback.format_exc())
