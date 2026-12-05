import traceback
try:
    import adsk.core, adsk.fusion, math
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    GS = 78.4
    def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)     # robot mm -> Fusion cm (Y-up)
    def cyl(p1, r1, p2, r2): return tmp.createCylinderOrCone(W(*p1), r1/10, W(*p2), r2/10)
    def sph(p, r): return tmp.createSphere(W(*p), r/10)
    def add(comp, bf, body, name):
        b = comp.bRepBodies.add(body, bf); b.name = name; return b
    def new_comp(name):
        o = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = name; return o
    def cylface(body):
        return [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    def rev(pin_occ, pin_body, other, lim, name):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(pin_body).createForAssemblyContext(pin_occ), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(pin_occ, other, geo); inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = name
        if lim:
            L = j.jointMotion.rotationLimits
            L.isMinimumValueEnabled = True; L.minimumValue = math.radians(lim[0]); L.isMaximumValueEnabled = True; L.maximumValue = math.radians(lim[1])
        return j
    # ---- clear old legs, joints, placeholder servos, caster arms ----
    for j in list(root.asBuiltJoints):
        if not j.name.startswith("Caster"): j.deleteMe()
    for o in list(root.occurrences):
        if o.component.name.startswith(("Thigh ","Shank ","Crank ","Pushrod ")): o.deleteMe()
    chassis = [o for o in root.occurrences if o.component.name=="Chassis"][0]; ch = chassis.component
    for o in list(ch.occurrences): o.deleteMe()                       # servo STEP copies
    while True:
        victim = None
        for b in ch.bRepBodies:
            try:
                if b.name != "spine frame": victim = b; break
            except Exception: continue
        if victim is None: break
        try: victim.deleteMe()
        except Exception: victim.isLightBulbOn = False
    # ---- geometry ----
    YAW = math.radians(20); SPRAWL = math.radians(15)
    hip_z = 66.1 - 0.0; THIGH, SHANK = 70.0, 70.0; CRANK, ROD_ATT, LUG = 20.0, 40.0, 15.0
    HIP_TH = math.radians(15); SH_TH = math.radians(-10)
    spec = []
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        # pod frame: origin at hip, leg plane yawed outward by fx*fy*YAW so front legs splay forward and rear legs back
        yaw = YAW
        # leg plane: stride axis e_f is fore-aft rotated outward by YAW; e_o is the plane normal pointing out of the body
        e_f = ( fx*math.cos(yaw), fy*math.sin(yaw), 0.0 )
        e_o = ( -fx*fy*math.sin(yaw)*fy, fy*math.cos(yaw), 0.0 )
        e_o = ( -fx*math.sin(yaw)*fy*fy*fx*fx, fy*math.cos(yaw), 0.0 )
        e_o = ( -fy*fx*math.sin(yaw)*fx, fy*math.cos(yaw), 0.0 )
        e_o = ( -fx*math.sin(yaw)*(fy*fx), fy*math.cos(yaw), 0.0 )
        e_o = ( -fy*math.sin(yaw)*fx*fx*fy*fy*fx, fy*math.cos(yaw), 0.0 )
        e_o = ( -fx*fy*fy*math.sin(yaw), fy*math.cos(yaw), 0.0 )
        e_o = ( -fx*math.sin(yaw), fy*math.cos(yaw), 0.0 )
        e_d = ( e_o[0]*math.sin(SPRAWL), e_o[1]*math.sin(SPRAWL), -math.cos(SPRAWL) )   # "down" along the sprawled thigh
        H = (fx*88.0, fy*90.0, hip_z - 12.0)   # raise hips so the sprawled feet reach the ground
        C = tuple(H[i] - e_f[i]*30.0 + e_d[i]*5.0 for i in range(3))   # crank pivot 30 mm behind, 5 mm below the hip
        def leg_pt(base, f_len, d_len):
            return tuple(base[i] + e_f[i]*f_len + e_d[i]*d_len for i in range(3))
        K = leg_pt(H, THIGH*math.sin(HIP_TH), THIGH*math.cos(HIP_TH))
        F = leg_pt(K, SHANK*math.sin(SH_TH), SHANK*math.cos(SH_TH))
        su_f, su_d = math.sin(SH_TH), math.cos(SH_TH)                        # shank unit (forward, down) components
        Pp = leg_pt(K, ROD_ATT*su_f - LUG*su_d, ROD_ATT*su_d + LUG*su_f)     # 40 mm down the shank, then 15 mm rearward-normal
        T = leg_pt(C, -CRANK, 0.0)                                            # crank tip points rearward at rest
        # servo boxes (2 per pod) sit inboard of the leg plane, long axis vertical, shaft toward the leg
        for pt, nm in ((H,"hip"),(C,"crank")):
            c = tuple(pt[i] - e_o[i]*(6.0+14.5) for i in range(3))     # 6 mm gap + half of 29 mm depth
            bf = ch.features.baseFeatures.add(); bf.startEdit()
            try:
                obb = adsk.core.OrientedBoundingBox3D.create(W(*c), adsk.core.Vector3D.create(e_f[0], 0, -e_f[1]), adsk.core.Vector3D.create(0,1,0), 2.47, 4.52, 2.9)
                add(ch, bf, tmp.createBox(obb), f"Servo {nm} {tag}")
                add(ch, bf, cyl(tuple(pt[i]-e_o[i]*6.0 for i in range(3)), 3.0, pt, 3.0), f"Servo {nm} {tag} shaft")
            finally: bf.finishEdit()
        pin = lambda p, r, half: cyl(tuple(p[i]-e_o[i]*half for i in range(3)), r, tuple(p[i]+e_o[i]*half for i in range(3)), r)
        th = new_comp(f"Thigh {tag}"); tc = th.component
        bf = tc.features.baseFeatures.add(); bf.startEdit()
        try:
            for k, off in enumerate((11.0, -33.0)):
                a = tuple(H[i]+e_o[i]*off for i in range(3)); b = tuple(K[i]+e_o[i]*off for i in range(3))
                add(tc, bf, cyl(a, 9.0, b, 7.0), f"rail {k}"); add(tc, bf, sph(a, 10.5), f"hip hub {k}"); add(tc, bf, sph(b, 7.0), f"knee hub {k}")
            add(tc, bf, cyl(tuple(H[i]+e_o[i]*11 for i in range(3)), 7.5, tuple(H[i]-e_o[i]*33 for i in range(3)), 7.5), "hip bridge")
            add(tc, bf, cyl(tuple(K[i]+e_o[i]*11 for i in range(3)), 4.0, tuple(K[i]-e_o[i]*33 for i in range(3)), 4.0), "knee axle")
            # hyperextension stop: a lug on the thigh just behind the knee that the shank hits at 0 deg
            stop = leg_pt(K, -9.0, -6.0); add(tc, bf, sph(stop, 5.0), "knee stop")
            pin_H = add(tc, bf, pin(H, 3.0, 6.0), "pin hip"); pin_K = add(tc, bf, pin(K, 3.0, 6.0), "pin knee")
        finally: bf.finishEdit()
        sh = new_comp(f"Shank {tag}"); sc = sh.component
        Kc = tuple(K[i]-e_o[i]*11 for i in range(3)); Fc = tuple(F[i]-e_o[i]*11 for i in range(3)); Pc = tuple(Pp[i]-e_o[i]*11 for i in range(3))
        bf = sc.features.baseFeatures.add(); bf.startEdit()
        try:
            add(sc, bf, cyl(Kc, 6.5, Fc, 5.5), "shank"); add(sc, bf, sph(Kc, 6.5), "knee knuckle"); add(sc, bf, sph(Fc, 8.0), "ankle")
            add(sc, bf, cyl(Fc, 12.5, (Fc[0], Fc[1], Fc[2]-5.0), 12.5), "foot pad")      # 25 mm pad
            # pushrod lug sticks out of the shank toward the crank side (+e_o) so the pushrod clears the outer rail
            Ps = leg_pt(K, ROD_ATT*su_f, ROD_ATT*su_d); Psc = tuple(Ps[i]-e_o[i]*11 for i in range(3))
            Pl = tuple(Pp[i]+e_o[i]*14 for i in range(3))
            add(sc, bf, cyl(Psc, 4.5, tuple(Pp[i]-e_o[i]*11 for i in range(3)), 4.0), "pushrod lug"); add(sc, bf, cyl(tuple(Pp[i]-e_o[i]*11 for i in range(3)), 4.0, Pl, 4.0), "lug axle"); add(sc, bf, sph(Pl, 5.5), "pushrod hub")
            pin_P = add(sc, bf, pin(Pl, 3.0, 5.0), "pin pushrod")
        finally: bf.finishEdit()
        cr = new_comp(f"Crank {tag}"); cc = cr.component
        Co = tuple(C[i]+e_o[i]*14 for i in range(3)); To = tuple(T[i]+e_o[i]*14 for i in range(3))
        bf = cc.features.baseFeatures.add(); bf.startEdit()
        try:
            add(cc, bf, cyl(C, 4.0, Co, 4.0), "crank hub"); add(cc, bf, cyl(Co, 4.5, To, 3.5), "crank")
            pin_C = add(cc, bf, pin(C, 3.0, 6.0), "pin crank"); pin_T = add(cc, bf, pin(To, 3.0, 5.0), "pin tip")
        finally: bf.finishEdit()
        rd = new_comp(f"Pushrod {tag}"); rc = rd.component
        Pl = tuple(Pp[i]+e_o[i]*14 for i in range(3))
        bf = rc.features.baseFeatures.add(); bf.startEdit()
        try: add(rc, bf, cyl(To, 4.0, Pl, 4.0), "pushrod")
        finally: bf.finishEdit()
        rev(th, pin_H, chassis, (-30, 30), f"Hip {tag}"); rev(th, pin_K, sh, (-35, 45), f"Knee {tag}")
        rev(cr, pin_C, chassis, (-60, 60), f"Crank {tag}"); rev(cr, pin_T, rd, None, f"Crank tip {tag}"); rev(sh, pin_P, rd, None, f"Pushrod {tag}")
        spec.append((tag, [round(v) for v in F]))
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("feet: " + str(spec)); print(spec)
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
