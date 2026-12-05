# Casters v9 (Oct 26): the sleeve + flange now live in the corner modules (v9_frame). This builds only the lock pin set and
# the swept arm per corner, with the slider joint to "Corner <tag>". Geometry identical to v8 (rod 11 dia, cross-pin lock at
# Z 20, 30 mm raise, 20 mm steel ball at (±185, ±195)).
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    def cylface(body): return [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    for j in list(root.asBuiltJoints):
        if j.name.startswith("Caster"): j.deleteMe()
    n = drop(["Caster slide", "Caster arm", "Caster housing", "Caster lock"])
    HX = 12.0; ROD0, ROD1 = -16.0, 30.0; ZL = 20.0; TRAVEL = 30.0
    arms = []
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        hx, hy = fx*HX, fy*88.0
        corner = comp_by_name(f"Corner {tag}")
        pin = cyl((hx, hy - fy*15.0, ZL), 1.5, (hx, hy + fy*17.0, ZL))
        ring = cut(cyl((hx, hy + fy*17.0, ZL), 6.0, (hx, hy + fy*19.0, ZL)), cyl((hx, hy + fy*16.0, ZL), 3.5, (hx, hy + fy*20.0, ZL)))
        clip = cut(cyl((hx, hy - fy*15.0, ZL), 2.6, (hx, hy - fy*16.2, ZL)), cyl((hx, hy - fy*14.0, ZL), 1.4, (hx, hy - fy*17.0, ZL)))
        lk = new_comp(f"Caster lock {tag}"); put(lk.component, [("lock pin 3x32", pin), ("pull ring", union(ring, cyl((hx, hy + fy*17.0, ZL), 2.2, (hx, hy + fy*18.0, ZL)))), ("retaining clip", clip)])
        rigid(lk, corner)
        arm = new_comp(f"Caster arm {tag}"); ac = arm.component
        p0 = (hx, hy, ROD0); p1 = (fx*HX, fy*235.0, ROD0 - 14.0); p2 = (fx*185.0, fy*195.0, GROUND+10)
        pts = [tuple((1-t)**2*p0[i] + 2*(1-t)*t*p1[i] + t*t*p2[i] for i in range(3)) for t in [k/12 for k in range(13)]]
        sk = ac.sketches.add(root.xZConstructionPlane); col = adsk.core.ObjectCollection.create()
        for p in pts: col.add(sk.modelToSketchSpace(W(*p)))
        spl = sk.sketchCurves.sketchFittedSplines.add(col); path = ac.features.createPath(spl)
        pi = ac.constructionPlanes.createInput(); pi.setByDistanceOnPath(spl, V(0)); pl = ac.constructionPlanes.add(pi)
        ps = ac.sketches.add(pl); ps.sketchCurves.sketchCircles.addByCenterRadius(ps.modelToSketchSpace(W(*p0)), 0.55)
        si = ac.features.sweepFeatures.createInput(ps.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        sw = ac.features.sweepFeatures.add(si); sw.bodies.item(0).name = "arm"
        sk.isVisible = False; ps.isVisible = False; pl.isLightBulbOn = False
        rod = union(cyl((hx, hy, ROD0), 5.5, (hx, hy, ROD1)), sph((hx, hy, ROD0), 5.5))
        for zh in (ZL, ZL - TRAVEL):
            cut(rod, cyl((hx, hy - fy*7, zh), 1.6, (hx, hy + fy*7, zh)))
        cup = cut(sph(p2, 12.5), sph(p2, 10.2), box(p2[0]-14, p2[0]+14, p2[1]-14, p2[1]+14, p2[2]-14, p2[2]-3.0))
        put(ac, [("slide rod", rod), ("ball cup", cup), ("ball caster", sph(p2, 10.0)), ("slide pin", cyl((hx, hy, ROD0+8.0), 5.0, (hx, hy, ROD1-8.0)))])
        for b in ac.bRepBodies:
            if b.name == "slide pin": b.isLightBulbOn = False
        slider = [b for b in ac.bRepBodies if b.name == "slide pin"][0]
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(slider).createForAssemblyContext(arm), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(arm, corner, geo); inp.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = f"Caster slide {tag}"
        Lm = j.jointMotion.slideLimits; Lm.isMinimumValueEnabled = True; Lm.minimumValue = 0.0; Lm.isMaximumValueEnabled = True; Lm.maximumValue = TRAVEL/10
        arms.append(tag)
    holes_set("casters", [])
    log(f"dropped {n}; caster arms + locks on corners {arms}")
except Exception: log(traceback.format_exc())
