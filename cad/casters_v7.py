import traceback
try:
    import adsk.core, adsk.fusion, math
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
    for j in list(root.asBuiltJoints):
        if j.name.startswith("Caster"): j.deleteMe()
    for o in list(root.occurrences):
        if o.component.name.startswith(("Caster slide", "Caster arm", "Caster housing")): o.deleteMe()
    chassis = [o for o in root.occurrences if o.component.name=="Chassis"][0]
    FT, FB = 56.0, 52.0                       # frame top / bottom (robot z)
    HX = 12.0                                 # sleeve centre offset from the side midpoint (22 mm sleeves, 2 mm gap)
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        hx, hy = fx*HX, fy*88.0              # twin sleeves at the side midpoint: front + rear casters share one source per side
        # ---- housing: a short vertical sleeve hanging off the rim, 22 mm dia, from 8 mm above to 34 mm below the frame ----
        hs = new_comp(f"Caster housing {tag}"); hc = hs.component
        bf = hc.features.baseFeatures.add(); bf.startEdit()
        try:
            add(hc, bf, cyl((hx, hy, FB-34.0), 11.0, (hx, hy, FT+8.0), 11.0), "sleeve")
            add(hc, bf, sph((hx, hy, FT+8.0), 11.0), "sleeve cap")
            add(hc, bf, cyl((hx, hy, FT-2.0), 12.0, (hx, hy, FT+2.0), 12.0), "flange")   # short tab into the frame edge
        finally: bf.finishEdit()
        # ---- arm: rod lives inside the sleeve; arm exits the sleeve bottom and sweeps out at frame height then down ----
        arm = new_comp(f"Caster arm {tag}"); ac = arm.component
        rod_top = FT+2.0; rod_bot = FB-40.0   # rod: 6 mm below the sleeve bottom to 6 mm below the cap top (DOWN position)
        p0 = (hx, hy, rod_bot); p1 = (fx*HX, fy*235.0, 20.0); p2 = (fx*185.0, fy*195.0, GROUND+10)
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
            add(ac, bf, cyl((hx, hy, rod_bot), 5.5, (hx, hy, rod_top), 5.5), "slide rod")
            add(ac, bf, sph((hx, hy, rod_bot), 5.5), "rod end")
            add(ac, bf, sph(p2, 10.0), "ball caster")
            slider = add(ac, bf, cyl((hx, hy, rod_bot+8.0), 5.0, (hx, hy, rod_top-8.0), 5.0), "slide pin")
        finally: bf.finishEdit()
        for b in ac.bRepBodies:
            if b.name == "slide pin": b.isLightBulbOn = False
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(slider).createForAssemblyContext(arm), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(arm, hs, geo); inp.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = f"Caster slide {tag}"
        L = j.jointMotion.slideLimits; L.isMinimumValueEnabled = True; L.minimumValue = 0.0; L.isMaximumValueEnabled = True; L.maximumValue = 3.0
        ri = root.asBuiltJoints.createInput(hs, chassis, None); ri.setAsRigidJointMotion(); rj = root.asBuiltJoints.add(ri); rj.name = f"Caster housing {tag} mount"
    # ---- tidy the legs: hide crank/pushrod hardware so the leg reads as a clean fork + shank ----
    for o in root.occurrences:
        if o.component.name.startswith(("Crank ", "Pushrod ")):
            o.isLightBulbOn = True
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    for j in root.asBuiltJoints: j.isLightBulbOn = False
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("casters v7 ok"); print("casters v7 ok")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
