import traceback
try:
    import adsk.core, adsk.fusion, math, os, itertools
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); V = adsk.core.ValueInput.createByReal
    GS = 78.4; GROUND = -78.4
    def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    log = []
    # ---- 1. smooth swept caster arms replacing the segmented ones ----
    for o in root.occurrences:
        if not o.component.name.startswith("Caster arm"): continue
        ac = o.component; tag = ac.name.split()[-1]
        fx = 1 if "F" in tag else -1; fy = 1 if "L" in tag else -1
        for b in ac.bRepBodies:
            if b.name.startswith(("arm seg", "arm knuckle")): b.isLightBulbOn = False
        root_pt = (fx*128.0, fy*84.0, 20.0)
        p0 = root_pt; p1 = (fx*185.0, fy*160.0, 40.0); p2 = (fx*175.0, fy*150.0, GROUND+10)
        pts = [tuple((1-t)**2*p0[i] + 2*(1-t)*t*p1[i] + t*t*p2[i] for i in range(3)) for t in [k/12 for k in range(13)]]
        sk = ac.sketches.add(root.xZConstructionPlane); col = adsk.core.ObjectCollection.create()
        for p in pts: col.add(sk.modelToSketchSpace(W(*p)))
        spl = sk.sketchCurves.sketchFittedSplines.add(col); path = ac.features.createPath(spl)
        pi = ac.constructionPlanes.createInput(); pi.setByDistanceOnPath(spl, V(0)); pl = ac.constructionPlanes.add(pi)
        ps = ac.sketches.add(pl); ps.sketchCurves.sketchCircles.addByCenterRadius(ps.modelToSketchSpace(W(*p0)), 0.55)
        si = ac.features.sweepFeatures.createInput(ps.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        sw = ac.features.sweepFeatures.add(si); sw.bodies.item(0).name = "arm"
        sk.isVisible = False; ps.isVisible = False; pl.isLightBulbOn = False
    log.append("caster arms swept")
    # ---- 2. real servos onto the yawed pods ----
    chassis = [o for o in root.occurrences if o.component.name=="Chassis"][0]; ch = chassis.component
    boxes = [b for b in ch.bRepBodies if b.name.startswith("Servo") and not b.name.endswith("shaft") and b.isLightBulbOn]
    im = app.importManager; opts = im.createSTEPImportOptions(os.path.expanduser("~/Downloads/Lewansoul LX-16A Servo.stp")); opts.isViewFit = False
    im.importToTarget(opts, root); ref = root.occurrences.item(root.occurrences.count-1); ref.component.name = "LX-16A servo"
    ref.transform = adsk.core.Matrix3D.create()
    rd, rc = dc(ref.boundingBox); ax_w, ax_s, ax_l = sorted(range(3), key=lambda i: rd[i])
    cs = []
    for c in root.allOccurrences:
        if c.fullPathName.startswith(ref.fullPathName):
            for b in c.bRepBodies:
                for f in b.faces:
                    g = f.geometry
                    if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius < 0.45:
                        cc = f.centroid; cs.append([cc.x, cc.y, cc.z][ax_s])
    shaft_sign = 1.0 if (cs and sum(cs)/len(cs) > rc[ax_s]) else -1.0
    gear = rd[ax_s] - 2.9
    placed = 0
    for b in boxes:
        shaft = [s for s in ch.bRepBodies if s.name == b.name + " shaft"][0]
        bd, bc = dc(b.boundingBox); sd, scn = dc(shaft.boundingBox)
        n = [scn[i]-bc[i] for i in range(3)]; L = math.sqrt(sum(v*v for v in n)); n = [v/L for v in n]      # shaft direction (world)
        up = [0.0, 1.0, 0.0]
        w = [up[1]*n[2]-up[2]*n[1], up[2]*n[0]-up[0]*n[2], up[0]*n[1]-up[1]*n[0]]                        # width dir = up x n
        # rotation R maps ref axes -> world: ref width -> w, ref long -> up, ref shaft*shaft_sign -> n
        R = [[0,0,0],[0,0,0],[0,0,0]]
        for r in range(3):
            R[r][ax_w] = w[r]; R[r][ax_l] = up[r]; R[r][ax_s] = shaft_sign*n[r]
        det = (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1]) - R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0]) + R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
        if det < 0:
            for r in range(3): R[r][ax_w] = -R[r][ax_w]
        tcen = [bc[i] + n[i]*gear/2 for i in range(3)]
        Rc = [sum(R[r][c]*rc[c] for c in range(3)) for r in range(3)]
        m = adsk.core.Matrix3D.create()
        m.setWithArray([R[0][0],R[0][1],R[0][2],tcen[0]-Rc[0], R[1][0],R[1][1],R[1][2],tcen[1]-Rc[1], R[2][0],R[2][1],R[2][2],tcen[2]-Rc[2], 0,0,0,1])
        ch.occurrences.addExistingComponent(ref.component, m)
        b.isLightBulbOn = False; shaft.isLightBulbOn = False; placed += 1
    ref.deleteMe()
    log.append(f"{placed} servos placed")
    # ---- 3. hide pins ----
    for o in root.occurrences:
        for b in o.component.bRepBodies:
            if b.name.startswith("pin ") or b.name == "slide pin": b.isLightBulbOn = False
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
