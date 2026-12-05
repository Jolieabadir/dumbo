import traceback
try:
    import adsk.core, adsk.fusion, itertools, os
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    log = []
    def occ(pref):
        for o in root.allOccurrences:
            if o.component.name.startswith(pref): return o
    def dims_center(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    def all_bodies(o):
        out = list(o.bRepBodies)
        for c in root.allOccurrences:
            if c.fullPathName.startswith(o.fullPathName + "+"): out += list(c.bRepBodies)
        return out
    def matrix(R, t):
        m = adsk.core.Matrix3D.create()
        m.setWithArray([R[0][0],R[0][1],R[0][2],t[0], R[1][0],R[1][1],R[1][2],t[1], R[2][0],R[2][1],R[2][2],t[2], 0,0,0,1]); return m
    def det3(R): return (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1]) - R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0]) + R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
    def apply(R, v): return [sum(R[r][c]*v[c] for c in range(3)) for r in range(3)]
    # ---- Pi: reset to identity, measure in local space, then set absolute transform ----
    ref = occ("Raspberry Pi 4B (STEP)") or occ("REF Raspberry"); ph = occ("Raspberry Pi 4B")
    ref.transform = adsk.core.Matrix3D.create()
    rd, rc = dims_center(ref.boundingBox); td, tc = dims_center(ph.boundingBox)
    best = min(itertools.permutations(range(3)), key=lambda p: sum(abs(rd[i]-td[p[i]]) for i in range(3)))
    R = [[0,0,0],[0,0,0],[0,0,0]]
    for i in range(3): R[best[i]][i] = 1.0
    if det3(R) < 0:
        for r in range(3): R[r][2] = -R[r][2]
    Rc = apply(R, rc); ref.transform = matrix(R, [tc[i]-Rc[i] for i in range(3)])
    ph.isLightBulbOn = False; ref.component.name = "Raspberry Pi 4B (STEP)"; log.append("Pi placed")
    # ---- servo: import once, then 8 copies at the pod positions ----
    for o in list(root.allOccurrences):
        if o.component.name in ("LX-16A servo",) or o.component.name.startswith("REF Lewansoul"): o.deleteMe()
    im = app.importManager; opts = im.createSTEPImportOptions(os.path.expanduser("~/Downloads/Lewansoul LX-16A Servo.stp")); opts.isViewFit = False
    im.importToTarget(opts, root); ref = root.occurrences.item(root.occurrences.count-1); ref.component.name = "LX-16A servo"
    ref.transform = adsk.core.Matrix3D.create()
    rd, rc = dims_center(ref.boundingBox)
    ax_w, ax_s, ax_l = sorted(range(3), key=lambda i: rd[i])
    cs = []
    for b in all_bodies(ref):
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius < 0.45:
                c = f.centroid; cs.append([c.x, c.y, c.z][ax_s])
    shaft_sign = 1.0 if (cs and sum(cs)/len(cs) > rc[ax_s]) else -1.0
    chassis = occ("Chassis"); comp = chassis.component
    GS = 78.4; hip_z = 66.1; body_zc = hip_z + 12.5; gear = rd[ax_s]*10 - 29.0   # mm
    placed = 0
    for fx in (1, -1):
        for fy in (1, -1):
            for x in (fx*85.0, fx*55.0):
                yc_robot = fy*72.85                     # box centre in robot Y (inboard of the pod face)
                zw = -yc_robot                          # world Z
                fy_world = 1.0 if zw > 0 else -1.0      # shaft points outward
                tcen = [x/10, (body_zc+GS)/10, (zw + fy_world*gear/2)/10]
                R = [[0,0,0],[0,0,0],[0,0,0]]
                R[0][ax_w] = 1.0; R[1][ax_l] = 1.0; R[2][ax_s] = shaft_sign*fy_world
                if det3(R) < 0: R[0][ax_w] = -1.0
                Rc = apply(R, rc)
                comp.occurrences.addExistingComponent(ref.component, matrix(R, [tcen[i]-Rc[i] for i in range(3)]))
                placed += 1
    ref.deleteMe()
    log.append(f"{placed} servos placed; ref dims {[round(v*10,1) for v in rd]} gear {gear:.1f} mm")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
