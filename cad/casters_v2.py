import traceback
try:
    import adsk.core, adsk.fusion, traceback, math
    exec(open('/Users/jolie/Downloads/dumbo_build/organic.py').read().split('log = []')[0])   # helpers
    log = []
    GROUND = -78.4
    chassis = occ("Chassis")
    def cyl_pin(comp, p, axis, r, half, name):
        ax = math.hypot(*axis); a = [v/ax for v in axis]
        p1 = (p[0]-a[0]*half, p[1]-a[1]*half, p[2]-a[2]*half); p2 = (p[0]+a[0]*half, p[1]+a[1]*half, p[2]+a[2]*half)
        bf = comp.features.baseFeatures.add(); bf.startEdit()
        try:
            b = comp.bRepBodies.add(tmp.createCylinderOrCone(W(*p1), mm(r), W(*p2), mm(r)), bf); b.name = name
        finally: bf.finishEdit()
        return b
    try:
        for o in list(root.occurrences):
            if o.component.name.startswith(("Caster tentacle","Caster arm")): o.deleteMe()
        for j in list(root.asBuiltJoints):
            if j.name.startswith("Caster"): j.deleteMe()
        for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
            c = new_comp(f"Caster arm {tag}"); cc = c.component
            p0 = (fx*118, fy*78, 54); p1 = (fx*185, fy*160, 45); p2 = (fx*175, fy*150, GROUND+10)
            pts = bezier(p0, p1, p2, 12)  # nearly straight sprawl, curl only at the tip
            # path: 3D fitted spline
            sk = cc.sketches.add(root.xZConstructionPlane)
            col = adsk.core.ObjectCollection.create()
            for p in pts: col.add(sk.modelToSketchSpace(W(*p)))
            spline = sk.sketchCurves.sketchFittedSplines.add(col)
            path = cc.features.createPath(spline)
            # profile: circle on a plane perpendicular to the path at its start
            pi = cc.constructionPlanes.createInput(); pi.setByDistanceOnPath(spline, V(0)); pl = cc.constructionPlanes.add(pi)
            ps = cc.sketches.add(pl)
            ps.sketchCurves.sketchCircles.addByCenterRadius(ps.modelToSketchSpace(W(*p0)), mm(5.5))
            si = cc.features.sweepFeatures.createInput(ps.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            sw = cc.features.sweepFeatures.add(si); sw.bodies.item(0).name = "arm"
            bf = cc.features.baseFeatures.add(); bf.startEdit()
            try:
                b = cc.bRepBodies.add(tmp.createSphere(W(*p2), mm(10)), bf); b.name = "ball caster"
            finally: bf.finishEdit()
            # fold pin at the root: horizontal axis perpendicular to the arm's outward direction
            dx, dy = p2[0]-p0[0], p2[1]-p0[1]
            pin = cyl_pin(cc, p0, (-dy, dx, 0), 3.0, 9.0, "pin fold")
            face = [f for f in pin.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
            geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face.createForAssemblyContext(c), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
            ji = root.asBuiltJoints.createInput(c, chassis, geo); ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
            j = root.asBuiltJoints.add(ji); j.name = f"Caster fold {tag}"
            L = j.jointMotion.rotationLimits
            L.isMinimumValueEnabled = True; L.minimumValue = -math.radians(130); L.isMaximumValueEnabled = True; L.maximumValue = math.radians(130)
            for s in cc.sketches: s.isVisible = False
            for p in cc.constructionPlanes: p.isLightBulbOn = False
            log.append(f"{tag} ok")
    except Exception:
        log.append(traceback.format_exc())
    open("/Users/jolie/Downloads/dumbo_build/log.txt","w").write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())
