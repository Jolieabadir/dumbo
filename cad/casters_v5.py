import traceback
try:
    import adsk.core, adsk.fusion, math, re
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); V = adsk.core.ValueInput.createByReal
    GS = 78.4; GROUND = -78.4
    def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)
    def cyl(p1, r1, p2, r2): return tmp.createCylinderOrCone(W(*p1), r1/10, W(*p2), r2/10)
    def sph(p, r): return tmp.createSphere(W(*p), r/10)
    def add(comp, bf, body, name):
        b = comp.bRepBodies.add(body, bf); b.name = name; return b
    def new_comp(name):
        o = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = name; return o
    def cylface(body): return [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    # remove old caster parts + joints
    for j in list(root.asBuiltJoints):
        if j.name.startswith("Caster"): j.deleteMe()
    for o in list(root.occurrences):
        if o.component.name.startswith(("Caster slide", "Caster arm")): o.deleteMe()
    chassis = [o for o in root.occurrences if o.component.name=="Chassis"][0]
    FRAME_TOP = 56.0; FRAME_BOT = 52.0
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        # housing at the frame side midpoint, straddling the rim (frame half-width 100 mm at x=0; at x=+-40 the ellipse gives ~97)
        hx, hy = fx*40.0, fy*96.0
        hs = new_comp(f"Caster housing {tag}"); hc = hs.component
        bf = hc.features.baseFeatures.add(); bf.startEdit()
        try:
            add(hc, bf, cyl((hx, hy, FRAME_BOT-10.0), 11.0, (hx, hy, FRAME_TOP+24.0), 11.0), "housing")           # 22 mm dia, 38 mm tall
            add(hc, bf, cyl((hx, hy, FRAME_BOT-10.0), 6.0, (hx, hy, FRAME_TOP+24.5), 6.0), "bore")                # bore shown as body for the render
            # foot flange that bolts to the frame rim
            add(hc, bf, cyl((hx, hy, FRAME_TOP), 16.0, (hx, hy, FRAME_TOP+4.0), 16.0), "flange")
        finally: bf.finishEdit()
        for b in hc.bRepBodies:
            if b.name == "bore": b.isLightBulbOn = False
        arm = new_comp(f"Caster arm {tag}"); ac = arm.component
        rod_top, rod_bot = FRAME_TOP+52.0, FRAME_BOT-12.0
        p0 = (hx, hy, rod_bot); p1 = (fx*160.0, fy*185.0, 45.0); p2 = (fx*200.0, fy*170.0, GROUND+10)
        pts = [tuple((1-t)**2*p0[i] + 2*(1-t)*t*p1[i] + t*t*p2[i] for i in range(3)) for t in [k/12 for k in range(13)]]
        sk = ac.sketches.add(root.xZConstructionPlane); col = adsk.core.ObjectCollection.create()
        for p in pts: col.add(sk.modelToSketchSpace(W(*p)))
        spl = sk.sketchCurves.sketchFittedSplines.add(col); path = ac.features.createPath(spl)
        pi = ac.constructionPlanes.createInput(); pi.setByDistanceOnPath(spl, V(0)); pl = ac.constructionPlanes.add(pi)
        ps = ac.sketches.add(pl); ps.sketchCurves.sketchCircles.addByCenterRadius(ps.modelToSketchSpace(W(*p0)), 0.55)
        si = ac.features.sweepFeatures.createInput(ps.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        sw = ac.features.sweepFeatures.add(si); sw.bodies.item(0).name = "arm"
        sk.isVisible = False; ps.isVisible = False; pl.isLightBulbOn = False
        bf = ac.features.baseFeatures.add(); bf.startEdit()
        try:
            rod = add(ac, bf, cyl((hx, hy, rod_bot), 5.5, (hx, hy, rod_top), 5.5), "slide rod")
            add(ac, bf, cyl((hx, hy, rod_top-6.0), 9.5, (hx, hy, rod_top), 9.5), "stop collar")            # top stop: rests on housing when DOWN
            add(ac, bf, sph((hx, hy, rod_bot), 5.5), "rod end")
            add(ac, bf, sph(p2, 10.0), "ball caster")
            slider = add(ac, bf, cyl((hx, hy, rod_bot+6.0), 5.0, (hx, hy, rod_top-8.0), 5.0), "slide pin")
        finally: bf.finishEdit()
        for b in ac.bRepBodies:
            if b.name == "slide pin": b.isLightBulbOn = False
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(slider).createForAssemblyContext(arm), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(arm, hs, geo); inp.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = f"Caster slide {tag}"
        L = j.jointMotion.slideLimits; L.isMinimumValueEnabled = True; L.minimumValue = 0.0; L.isMaximumValueEnabled = True; L.maximumValue = 3.0
        try:
            ri = root.asBuiltJoints.createInput(hs, chassis, None); ri.setAsRigidJointMotion(); rj = root.asBuiltJoints.add(ri); rj.name = f"Caster housing {tag} mount"
        except Exception: pass
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    for o in root.occurrences:
        if o.component.name.startswith("Caster housing"):
            for c in root.allOccurrences:
                pass
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("casters v5 ok"); print("casters v5 ok")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
