# Step 3 legs for HTD-35H (Oct 20: crank-tip/pushrod pivots 4.6 mm (PLA shrinks ~0.4), shank lug 4.4 mm (PETG) for 4 mm shoulder bolts; MR83ZZ only at the knee): U-bracket thigh straddling the hip servo (horn side + rear-shaft side), shank, crank, pushrod,
# bearings, horns, shoulder bolts. Four-bar parameters from G1 (set FB before exec to override).
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    FB4 = json.load(open(B + 'params.json'))['FB4']
    THIGH, SHANK = 70.0, 70.0
    # o-offsets (mm, + = outboard of the leg plane)
    O_HORN = (-8.5, -3.0)          # servo drive horn plate (part of the HTD-35H STEP)
    O_PL_OUT = (-3.0, 1.0)         # thigh outer plate (bolted to hip horn)
    O_PL_IN = (-58.0, -54.0)       # bolts to the support (rear) horn plate       # thigh inner plate (rear-shaft idler)
    O_REAR_HORN = (-49.0, -46.0)
    O_SHANK = (-18.0, -4.0)        # shank hub between the plates, near the outer plate
    O_CRANK = (2.0, 6.0)           # crank arm in its own plane, outboard of the thigh plate
    O_ROD = (7.0, 11.0)
    # cleanup
    for j in list(root.asBuiltJoints):
        if j.name.split(" ")[0] in ("Hip", "Knee", "Crank", "Pushrod"): j.deleteMe()
    n = drop(["Thigh ", "Shank ", "Crank ", "Pushrod ", "Horn ", "Leg hardware"])
    def cylface(body): return [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    def rev(pin_occ, pin_body, other, lim, name):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(cylface(pin_body).createForAssemblyContext(pin_occ), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        inp = root.asBuiltJoints.createInput(pin_occ, other, geo); inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(inp); j.name = name
        if lim:
            Lm = j.jointMotion.rotationLimits; Lm.isMinimumValueEnabled = True; Lm.minimumValue = math.radians(lim[0]); Lm.isMaximumValueEnabled = True; Lm.maximumValue = math.radians(lim[1])
        return j
    def uv(base, u, v): return LP(base, e_f, e_d, u, v)
    def at(p, o): return tuple(p[i] + e_o[i]*o for i in range(3))
    def disc(p, r, orng): return cyl(at(p, orng[0]), r, at(p, orng[1]))
    def slab_strip(p1, r1, p2, r2, orng):
        """rounded tapered strip in the leg plane between p1 and p2, thickness orng (organic dog-bone link)"""
        mid = ((orng[0]+orng[1])/2.0)
        t = orng[1]-orng[0]
        a = union(disc(p1, r1, orng), disc(p2, r2, orng))
        # web: straight strip between the hub centres, plate thickness along e_o, width tapering via two boxes
        dirv = tuple(p2[i]-p1[i] for i in range(3)); dpo = sum(dirv[i]*e_o[i] for i in range(3))
        dirv = tuple(dirv[i] - dpo*e_o[i] for i in range(3)); Ln = math.sqrt(sum(x*x for x in dirv)); dv = tuple(x/Ln for x in dirv)
        q1 = at(p1, mid); q2 = at(p2, mid); qm = tuple((q1[i]+q2[i])/2 for i in range(3))
        q14 = tuple((3*q1[i]+q2[i])/4 for i in range(3)); q34 = tuple((q1[i]+3*q2[i])/4 for i in range(3))
        w1 = 2*r1*0.72; w2 = 2*r2*0.72
        web = union(obox(q14, dv, e_o, Ln/2, t, w1), obox(q34, dv, e_o, Ln/2, t, (w1+w2)/2), obox(qm, dv, e_o, Ln*0.2, t, (w1+w2)/2*1.0))
        return union(a, web)
    def hole(p, r, orng): return cyl(at(p, orng[0]-0.1), r, at(p, orng[1]+0.1))
    holes = []; report = []
    chassis = comp_by_name("Chassis")
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        th = math.radians(FB4['thigh_deg']); sh = math.radians(FB4['shank_deg'])
        K = uv(H, THIGH*math.sin(th), THIGH*math.cos(th))
        su = (math.sin(sh), math.cos(sh)); nr = (-math.cos(sh), math.sin(sh))
        F = uv(K, SHANK*su[0], SHANK*su[1])
        Pp = uv(K, FB4['a']*su[0] + FB4['b']*nr[0], FB4['a']*su[1] + FB4['b']*nr[1])
        C = uv(H, *FB4['C']); ca = math.radians(FB4['crank_rest'])
        T = uv(C, FB4['r']*math.cos(ca), FB4['r']*math.sin(ca))
        Lrod = math.sqrt(sum((T[i]-Pp[i])**2 for i in range(3)))
        mid_th = uv(H, 32*math.sin(th), 32*math.cos(th))
        # ---------------- horns: hip horn + rear horn ride with the thigh, crank horn with the crank ----------------
        def horn(p, orng):
            h = disc(p, 10.0, orng); cut(h, hole(p, 3.1, orng))
            for k in range(4):
                ang = math.radians(45 + 90*k); q = uv(p, 7.0*math.cos(ang), 7.0*math.sin(ang)); cut(h, hole(q, 1.1, orng))
            return h
        # ---------------- thigh: two dog-bone plates + cross brace + knee axle bosses ----------------
        tg = new_comp(f"Thigh {tag}"); tc = tg.component
        outer = slab_strip(H, 12.5, K, 8.5, O_PL_OUT)
        inner = slab_strip(H, 12.5, K, 8.5, O_PL_IN)
        brace = cyl(at(mid_th, O_PL_IN[0]+1), 5.0, at(mid_th, O_PL_OUT[1]-1))
        stop = sph(at(uv(K, -12.0, -9.0), (O_SHANK[0]+O_SHANK[1])/2), 4.0)          # knee hyperextension stop lug
        stop_arm = cyl(at(uv(K, -12.0, -9.0), O_PL_OUT[0]), 3.5, at(uv(K, -12.0, -9.0), (O_SHANK[0]+O_SHANK[1])/2))
        th_body = union(outer, inner, brace, stop_arm, stop)
        # lightening slots along each plate + bores
        for f in (0.45, 0.62):
            q = uv(H, THIGH*f*math.sin(th), THIGH*f*math.cos(th))
            cut(th_body, hole(q, 3.2 if f < 0.5 else 2.6, O_PL_OUT), hole(q, 3.2 if f < 0.5 else 2.6, O_PL_IN))
        cut(th_body, hole(H, 1.6, O_PL_OUT), hole(H, 1.6, O_PL_IN), hole(K, 1.55, O_PL_OUT), hole(K, 1.55, O_PL_IN))
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(H, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(th_body, hole(q, 1.1, O_PL_OUT), hole(q, 1.1, O_PL_IN))
            holes.append(dict(pos=list(at(q, O_PL_OUT[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M2", length=8, insert=False, part=f"thigh {tag} -> hip horn", owner=f"Thigh {tag}"))
            holes.append(dict(pos=list(at(q, O_PL_IN[0])), axis=list(e_o), size="M2", length=8, insert=False, part=f"thigh {tag} -> rear horn", owner=f"Thigh {tag}"))
        pin_H = cyl(at(H, O_PL_IN[0]), 2.0, at(H, O_PL_OUT[1]))       # hidden joint pins
        pin_K = cyl(at(K, O_PL_IN[0]), 1.5, at(K, O_PL_OUT[1]))
        spacer = cut(cyl(at(K, O_PL_IN[1]), 3.5, at(K, O_SHANK[0]-0.3)), cyl(at(K, O_PL_IN[1]-1), 1.6, at(K, O_SHANK[0]+1)))
        washer = cut(cyl(at(K, O_SHANK[1]+0.2), 4.0, at(K, O_PL_OUT[0])), cyl(at(K, O_SHANK[1]-1), 1.6, at(K, O_PL_OUT[0]+1)))
        bt = put(tc, [("thigh", th_body), ("knee spacer", spacer), ("knee washer", washer), ("pin hip", pin_H), ("pin knee", pin_K)])
        # ---------------- shank ----------------
        sg = new_comp(f"Shank {tag}"); sc = sg.component
        omid = (O_SHANK[0]+O_SHANK[1])/2.0
        Fc = F
        Fa = tuple(at(F, omid)[i] - e_d[i]*16.0 for i in range(3))           # ankle ball above the dome foot
        sk = union(disc(K, 8.0, O_SHANK), cyl(at(K, omid), 6.5, Fa, 5.0), sph(Fa, 7.5))
        Ps = uv(K, FB4['a']*su[0], FB4['a']*su[1])
        lug = union(slab_strip(Ps, 5.5, Pp, 5.0, (O_SHANK[0]+3, O_SHANK[1]-3)), cyl(at(Pp, O_SHANK[1]-3), 5.0, at(Pp, O_ROD[0]-0.5)))   # 10 mm boss so the 4.2 bore keeps ~2.9 mm wall
        sk = union(sk, lug)
        cut(sk, cyl(at(K, O_SHANK[0]-0.1), 4.0, at(K, O_SHANK[0]+4.0)), cyl(at(K, O_SHANK[1]-4.0), 4.0, at(K, O_SHANK[1]+0.1)),   # MR83 bearing seats 8x4
            hole(K, 1.6, O_SHANK), hole(Pp, 2.2, (O_SHANK[1]-3, O_ROD[0])))   # 4.2 mm bore: 4 mm shoulder bolt runs directly in PETG
        # rubber dome foot: 9 mm radius, bottom tangent to the ground whatever the shank angle
        fz = GROUND + 9.0; Fd = at(F, omid); upd = tuple(-x for x in e_d)
        kk = (fz - Fd[2]) / upd[2]; fc = tuple(Fd[i] + upd[i]*kk for i in range(3))
        pad = cut(sph(fc, 9.0), box(fc[0]-12, fc[0]+12, fc[1]-12, fc[1]+12, fc[2]+3.0, fc[2]+12))
        sk = union(sk, cyl(Fa, 5.0, tuple(fc[i] + upd[i]*2.0 for i in range(3)), 6.0))
        pin_P = cyl(at(Pp, O_ROD[0]), 2.0, at(Pp, O_ROD[1]))
        put(sc, [("shank", sk), ("foot pad", pad), ("pin pushrod", pin_P),
                 ("bearing knee a", cut(cyl(at(K, O_SHANK[0]), 4.0, at(K, O_SHANK[0]+4.0)), cyl(at(K, O_SHANK[0]-1), 1.5, at(K, O_SHANK[0]+5)))),
                 ("bearing knee b", cut(cyl(at(K, O_SHANK[1]-4.0), 4.0, at(K, O_SHANK[1])), cyl(at(K, O_SHANK[1]-5), 1.5, at(K, O_SHANK[1]+1))))])
        # ---------------- knee hardware: M3 shoulder bolt + spacer tube to the inner plate ----------------
        # ---------------- crank ----------------
        cg = new_comp(f"Crank {tag}"); cc = cg.component
        crank = union(slab_strip(C, 9.0, T, 5.5, O_CRANK), disc(C, 9.0, (O_HORN[1], O_CRANK[0])))
        cut(crank, hole(C, 1.6, (O_HORN[1], O_CRANK[1])), hole(T, 2.3, O_CRANK))   # 4.2 mm bore for the 4 mm shoulder bolt
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(C, 7.0*math.cos(ang), 7.0*math.sin(ang)); cut(crank, hole(q, 1.1, (O_HORN[1], O_CRANK[1])))
            holes.append(dict(pos=list(at(q, O_CRANK[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M2", length=8, insert=False, part=f"crank {tag} -> horn", owner=f"Crank {tag}"))
        pin_C = cyl(at(C, O_CRANK[0]), 2.0, at(C, O_CRANK[1])); pin_T = cyl(at(T, O_CRANK[0]), 2.0, at(T, O_ROD[1]))
        put(cc, [("crank", crank), ("pin crank", pin_C), ("pin tip", pin_T)])
        # ---------------- pushrod ----------------
        rg = new_comp(f"Pushrod {tag}"); rc = rg.component
        rod = slab_strip(T, 5.5, Pp, 5.5, O_ROD)
        cut(rod, cyl(at(T, O_ROD[0]-0.1), 2.3, at(T, O_ROD[1]+0.1)), cyl(at(Pp, O_ROD[0]-0.1), 2.3, at(Pp, O_ROD[1]+0.1)))   # 4.2 mm plain bores (4 mm shoulder bolts, no bearings)
        put(rc, [("pushrod", rod)])
        # ---------------- joints ----------------
        hip_srv = comp_by_name(f"HTD-35H servo hip {tag}") or chassis
        crk_srv = comp_by_name(f"HTD-35H servo crank {tag}") or chassis
        tp = [b for b in tc.bRepBodies if b.name == "pin hip"][0]; kp = [b for b in tc.bRepBodies if b.name == "pin knee"][0]
        cp = [b for b in cc.bRepBodies if b.name == "pin crank"][0]; tpp = [b for b in cc.bRepBodies if b.name == "pin tip"][0]
        pp = [b for b in sc.bRepBodies if b.name == "pin pushrod"][0]
        rev(tg, tp, hip_srv, (-30, 30), f"Hip {tag}"); rev(tg, kp, sg, (-50, 50), f"Knee {tag}")
        rev(cg, cp, crk_srv, (-60, 60), f"Crank {tag}"); rev(cg, tpp, rg, None, f"Crank tip {tag}"); rev(sg, pp, rg, None, f"Pushrod {tag}")
        for occ in (tg, sg, cg):
            for b in occ.component.bRepBodies:
                if b.name.startswith("pin "): b.isLightBulbOn = False
        holes.append(dict(pos=list(at(K, O_PL_OUT[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=60, insert=False, kind="shoulder", nut=True, part=f"knee {tag} axle", owner=f"Thigh {tag}"))
        holes.append(dict(pos=list(at(T, O_ROD[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=12, insert=False, kind="shoulder 4mm x 12", nut=True, part=f"crank tip {tag}", owner=f"Crank {tag}"))
        holes.append(dict(pos=list(at(Pp, O_ROD[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=12, insert=False, kind="shoulder 4mm x 12", nut=True, part=f"pushrod lug {tag}", owner=f"Shank {tag}"))
        report.append((tag, "foot", [round(x, 1) for x in F], "rod L", round(Lrod, 1)))
    holes_set("legs", holes)
    log(f"dropped {n}", *report)
except Exception: log(traceback.format_exc())
