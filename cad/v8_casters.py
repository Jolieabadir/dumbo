# Casters v8: twin mid-side sleeves (v7 layout), lengthened sleeve + bore, positive cross-pin lock in two positions
# (down / raised 30 mm), flange on top of the frame with 2 M2 screws + nuts. Swept arm as v7.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    def cylface(body): return [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    for j in list(root.asBuiltJoints):
        if j.name.startswith("Caster"): j.deleteMe()
    n = drop(["Caster slide", "Caster arm", "Caster housing", "Caster lock"])
    chassis = comp_by_name("Chassis")
    HX = 12.0; SL0, SL1 = -10.0, 64.0          # sleeve bottom / top (Z)
    ROD0, ROD1 = -16.0, 30.0                    # rod bottom / top in the DOWN position
    ZL = 20.0; TRAVEL = 30.0                    # lock pin height (fixed in the sleeve); rod holes at ZL and ZL-TRAVEL
    holes = []; arms = []
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        hx, hy = fx*HX, fy*88.0
        hs = new_comp(f"Caster housing {tag}"); hc = hs.component
        sleeve = union(cyl((hx, hy, SL0), 11.0, (hx, hy, SL1)), sph((hx, hy, SL1), 11.0))
        boss = cyl((hx, hy, ZL), 5.0, (hx, hy + fy*13.5, ZL))                       # pin boss on the outboard side
        sleeve = union(sleeve, boss, cyl((hx, hy, ZL), 5.0, (hx, hy - fy*13.5, ZL)))
        cut(sleeve, cyl((hx, hy, SL0-1), 5.7, (hx, hy, SL1+2)))                     # 11.4 bore
        cut(sleeve, cyl((hx, hy - fy*15, ZL), 1.6, (hx, hy + fy*15, ZL)))            # 3.2 cross hole
        # flange on the frame top: round collar + two screw ears (inboard and away from the twin sleeve)
        sp = [(hx, hy - fy*15.5), (hx + fx*15.5, hy)]
        flange = cyl((hx, hy, FT), 11.9, (hx, hy, FT+3.0))
        for sx, sy in sp:
            flange = union(flange, cyl((sx, sy, FT), 4.2, (sx, sy, FT+3.0)), cyl(((sx+hx)/2, (sy+hy)/2, FT), 5.0, ((sx+hx)/2, (sy+hy)/2, FT+3.0)))
        cut(flange, cyl((hx, hy, FT-1), 5.7, (hx, hy, FT+4)))
        for sx, sy in sp:
            cut(flange, cyl((sx, sy, FT-1), 1.2, (sx, sy, FT+4)))
            holes.append(dict(pos=[sx, sy, FT+3.0], axis=[0,0,-1], size="M2", length=12, insert=False, nut=True, part=f"caster housing {tag} -> frame"))
        sleeve = union(sleeve, flange)
        put(hc, [("sleeve", sleeve)])
        # lock pin (3 mm steel dowel, 32 mm) + printed pull ring, lives with the housing
        pin = cyl((hx, hy - fy*15.0, ZL), 1.5, (hx, hy + fy*17.0, ZL))
        ring = cut(cyl((hx, hy + fy*17.0, ZL), 6.0, (hx, hy + fy*19.0, ZL)), cyl((hx, hy + fy*16.0, ZL), 3.5, (hx, hy + fy*20.0, ZL)))
        clip = cut(cyl((hx, hy - fy*15.0, ZL), 2.6, (hx, hy - fy*16.2, ZL)), cyl((hx, hy - fy*14.0, ZL), 1.4, (hx, hy - fy*17.0, ZL)))
        lk = new_comp(f"Caster lock {tag}"); put(lk.component, [("lock pin 3x32", pin), ("pull ring", union(ring, cyl((hx, hy + fy*17.0, ZL), 2.2, (hx, hy + fy*18.0, ZL)))), ("retaining clip", clip)])
        rigid(lk, hs)
        # arm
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
        # ball transfer: printed cup + 20 mm steel ball
        cup = cut(sph(p2, 12.5), sph(p2, 10.2), box(p2[0]-14, p2[0]+14, p2[1]-14, p2[1]+14, p2[2]-14, p2[2]-3.0))
        put(ac, [("slide rod", rod), ("ball cup", cup), ("ball caster", sph(p2, 10.0)), ("slide pin", cyl((hx, hy, ROD0+8.0), 5.0, (hx, hy, ROD1-8.0)))])
        for b in ac.bRepBodies:
            if b.name == "slide pin": b.isLightBulbOn = False
        slider = [b for b in ac.bRepBodies if b.name == "slide pin"][0]
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(slider).createForAssemblyContext(arm), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(arm, hs, geo); inp.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = f"Caster slide {tag}"
        Lm = j.jointMotion.slideLimits; Lm.isMinimumValueEnabled = True; Lm.minimumValue = 0.0; Lm.isMaximumValueEnabled = True; Lm.maximumValue = TRAVEL/10
        ri = root.asBuiltJoints.createInput(hs, chassis, None); ri.setAsRigidJointMotion(); rj = root.asBuiltJoints.add(ri); rj.name = f"Caster housing {tag} mount"
    holes_set("casters", holes)
    log(f"dropped {n}; casters v8 built; holes {len(holes)}")
except Exception: log(traceback.format_exc())
