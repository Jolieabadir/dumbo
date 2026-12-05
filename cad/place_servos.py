import traceback
try:
    import adsk.core, adsk.fusion, os
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    log = []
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
    chassis = [o for o in root.occurrences if o.component.name == "Chassis"][0]; comp = chassis.component
    for o in list(root.allOccurrences):
        if o.component.name.startswith("LX-16A servo"):
            try: o.deleteMe()
            except Exception: pass
    for o in list(root.allOccurrences):
        if o.component.name.startswith("LX-16A servo"):
            try: o.deleteMe()
            except Exception: pass
    log.append(f"servo copies remaining before placement: {sum(1 for o in root.allOccurrences if o.component.name.startswith('LX-16A servo'))}")
    # placeholder boxes = joint pivot geometry: hip pin lives in Thigh comps, crank pin in Crank comps -> use those for X/Z/Y
    hip_z = None
    GS = 78.4
    servo_specs = []   # (world x, world z(=-robot y), fy)
    for o in root.occurrences:
        n = o.component.name
        if n.startswith("Thigh ") or n.startswith("Crank "):
            pin = [b for b in o.component.bRepBodies if b.name in ("pin hip", "pin crank")][0]
            dd, cc = dims_center(pin.boundingBox)
            if hip_z is None and n.startswith('Thigh '): hip_z = cc[1]
            fy = 1.0 if cc[2] < 0 else -1.0           # world Z sign of the leg plane -> robot y = -Z
            yface = fy*(75.0 + 24.7/2)                 # pod outer face in robot Y (mm)
            ybox  = yface - fy*(29.0/2)                # box centre: 29 mm deep, inboard of the face
            servo_specs.append((cc[0]*10, ybox, fy))
    im = app.importManager; opts = im.createSTEPImportOptions(os.path.expanduser("~/Downloads/Lewansoul LX-16A Servo.stp")); opts.isViewFit = False
    im.importToTarget(opts, root); ref = root.occurrences.item(root.occurrences.count-1); ref.component.name = "LX-16A servo"
    ref.transform = adsk.core.Matrix3D.create()
    rd, rc = dims_center(ref.boundingBox); ax_w, ax_s, ax_l = sorted(range(3), key=lambda i: rd[i])
    cs = []
    for b in all_bodies(ref):
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius < 0.45:
                c = f.centroid; cs.append([c.x, c.y, c.z][ax_s])
    shaft_sign = 1.0 if (cs and sum(cs)/len(cs) > rc[ax_s]) else -1.0
    gear = rd[ax_s]*10 - 29.0
    for x, y, fy in servo_specs:
        # robot y of box centre is y; outward (toward the leg) is the sign of y; world Z = -robot y
        out_world = -1.0 if y > 0 else 1.0
        zc = -y/10.0
        tcen = [x/10, hip_z + 1.25, zc + out_world*gear/20.0]
        R = [[0,0,0],[0,0,0],[0,0,0]]
        R[0][ax_w] = 1.0; R[1][ax_l] = 1.0; R[2][ax_s] = shaft_sign*out_world
        if det3(R) < 0: R[0][ax_w] = -1.0
        Rc = apply(R, rc)
        comp.occurrences.addExistingComponent(ref.component, matrix(R, [tcen[i]-Rc[i] for i in range(3)]))
    ref.deleteMe()
    log.append(f"{len(servo_specs)} servos placed at {[(round(x),round(y)) for x,y,_ in servo_specs]}")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
