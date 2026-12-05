import traceback
try:
    import adsk.core, adsk.fusion, math, itertools, os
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
    def world_move(o, R, ref_center, target_center):
        """set o.transform so that (in world space) the part rotates by R about its centre and lands on target_center"""
        Rc = apply(R, ref_center); t = [target_center[i]-Rc[i] for i in range(3)]
        M = matrix(R, t); T = o.transform.copy(); T.transformBy(M); o.transform = T
    # ---- battery: STEP is a smaller pack; keep the correctly sized block, drop the import ----
    rb = occ("REF TalentCell")
    if rb: rb.deleteMe(); log.append("battery import removed (wrong size); placeholder kept")
    occ("Battery 12V").isLightBulbOn = True
    # ---- Pi: rotate to match block and move onto it ----
    ref = occ("REF Raspberry"); ph = occ("Raspberry Pi 4B")
    rd, rc = dims_center(ref.boundingBox); td, tc = dims_center(ph.boundingBox)
    best = None
    for p in itertools.permutations(range(3)):
        err = sum(abs(rd[i]-td[p[i]]) for i in range(3))
        if best is None or err < best[0]: best = (err, p)
    p = best[1]; R = [[0,0,0],[0,0,0],[0,0,0]]
    for i in range(3): R[p[i]][i] = 1.0
    if det3(R) < 0:
        for r in range(3): R[r][2] = -R[r][2]
    world_move(ref, R, rc, tc); ph.isLightBulbOn = False; ref.component.name = "Raspberry Pi 4B (STEP)"
    log.append("Pi placed")
    # ---- servo: re-import the STEP, then copy into the 8 pod positions ----
    for o in list(root.allOccurrences):
        if o.component.name.startswith("REF Lewansoul"): o.deleteMe()
    im = app.importManager; opts = im.createSTEPImportOptions(os.path.expanduser("~/Downloads/Lewansoul LX-16A Servo.stp")); opts.isViewFit = False
    n0 = root.occurrences.count; im.importToTarget(opts, root)
    ref = root.occurrences.item(root.occurrences.count-1); ref.component.name = "LX-16A servo"
    rd, rc = dims_center(ref.boundingBox)
    axes = sorted(range(3), key=lambda i: rd[i]); ax_w, ax_s, ax_l = axes
    cs = []
    for b in all_bodies(ref):
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius < 0.45:
                c = f.centroid; cs.append([c.x, c.y, c.z][ax_s])
    shaft_sign = 1.0 if (cs and sum(cs)/len(cs) > rc[ax_s]) else -1.0
    chassis = occ("Chassis"); comp = chassis.component
    names = [b.name for b in comp.bRepBodies]
    log.append(f"chassis bodies: {names[:6]}... ({len(names)})")
    placed = 0
    for b in list(comp.bRepBodies):
        if not (b.name.startswith("Servo") and not b.name.endswith("shaft")): continue
        td, tc = dims_center(b.boundingBox)
        fy_world = 1.0 if tc[2] > 0 else -1.0
        R = [[0,0,0],[0,0,0],[0,0,0]]
        R[0][ax_w] = 1.0; R[1][ax_l] = 1.0; R[2][ax_s] = shaft_sign * fy_world
        if det3(R) < 0: R[0][ax_w] = -1.0
        gear = rd[ax_s] - td[2]
        tcen = [tc[0], tc[1], tc[2] + fy_world * gear/2]
        Rc = apply(R, rc); t = [tcen[i]-Rc[i] for i in range(3)]
        M = matrix(R, t); T = ref.transform.copy(); T.transformBy(M)
        comp.occurrences.addExistingComponent(ref.component, T)
        b.isLightBulbOn = False
        for s in comp.bRepBodies:
            if s.name == b.name + " shaft": s.isLightBulbOn = False
        placed += 1
    ref.deleteMe()
    log.append(f"{placed} servos placed; shaft sign {shaft_sign}")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
