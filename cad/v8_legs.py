# Oct 27: crank horn-screw counterbores 7 mm deep (2 mm left under the head, like the thigh).
# Step 3 legs for HTD-35H (Oct 26: knee = integral 11 mm shank tube with a bearing at each end, recessed M3x60 head + nylock pocket, no spacer tube; inner plate on the ASSISTANT horn (pocket + counterbores like the outer plate). Oct 22: horn hub pockets + screw counterbores on crank & thigh, 2.5 mm horn holes, M3 insert in the shank lug, flat ankle boss + screw-on TPU foot. Oct 20: crank-tip/pushrod pivots 4.6 mm (PLA shrinks ~0.4), shank lug 4.4 mm (PETG) for 4 mm shoulder bolts; MR83ZZ only at the knee): U-bracket thigh straddling the hip servo (horn side + rear-shaft side), shank, crank, pushrod,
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
    LINK_BORE = 2.2                # radius: 4.4 mm bores for PETG links (PETG closes ~0.1); use 2.3 (4.6) if the links go back to PLA
    O_ROD = (16.5, 20.5)           # pushrod outboard of a 14 mm crank-tip boss: both link joints use the 4x12 shoulder bolts you have, into a trapped nylock (no inserts, no spacers)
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
    def hexprism(p, o0, o1, af):
        side = af/math.sqrt(3); c = at(p, (o0+o1)/2); out = None
        for k in range(3):
            t_ = math.radians(60*k); d1 = tuple(e_f[i]*math.cos(t_) + e_d[i]*math.sin(t_) for i in range(3)); d2 = tuple(-e_f[i]*math.sin(t_) + e_d[i]*math.cos(t_) for i in range(3))
            bx = obox(c, d1, d2, side, af, abs(o1-o0)); out = bx if out is None else union(out, bx)
        return out
    def nut_trap(p, o0, o1, dirv, reach, af=5.7):
        """captive M3 nylock: hex pocket (af across flats, o0..o1 thick) plus a slot of width af running `reach` mm from p along in-plane unit dirv to the part's edge"""
        c = at(tuple(p[i] + dirv[i]*reach/2 for i in range(3)), (o0+o1)/2)
        perp = (e_o[1]*dirv[2]-e_o[2]*dirv[1], e_o[2]*dirv[0]-e_o[0]*dirv[2], e_o[0]*dirv[1]-e_o[1]*dirv[0])
        return union(hexprism(p, o0, o1, af), obox(c, dirv, perp, reach, af, abs(o1-o0)))
    def unit_inplane(a, b):
        v = tuple(b[i]-a[i] for i in range(3)); d = sum(v[i]*e_o[i] for i in range(3)); v = tuple(v[i]-d*e_o[i] for i in range(3)); n = math.sqrt(sum(x*x for x in v)); return tuple(x/n for x in v)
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
        # (lightening slots removed Oct 22: tree supports filled them and they cost stiffness)
        # HTD-35H horn: raised centre hub (~9 mm) -> 9.4 x 2 mm pocket on the plate's horn face; horn holes are < M2 and the
        # servo's own screws are short -> 2.5 mm holes with 3.8 x 2 mm counterbores on the outside so 2 mm of plate remains
        # (large coaxial cuts go first: Fusion's temp-BRep booleans choke on a small hole inside a later larger one)
        cut(th_body, cyl(at(H, O_PL_OUT[0]-0.1), 4.7, at(H, O_PL_OUT[0]+2.0)))
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(H, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(th_body, cyl(at(q, O_PL_OUT[1]-2.0), 1.9, at(q, O_PL_OUT[1]+0.1)))
        cut(th_body, hole(H, 1.6, O_PL_OUT), hole(H, 1.6, O_PL_IN), hole(K, 1.7, O_PL_OUT), hole(K, 1.7, O_PL_IN))   # 3.4 mm knee bores: M3x60 slides through PETG
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(H, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(th_body, hole(q, 1.25, O_PL_OUT))
            holes.append(dict(pos=list(at(q, O_PL_OUT[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M2", kind="horn screw", washer=False, length=5, insert=False, part=f"thigh {tag} -> hip horn", owner=f"Thigh {tag}"))
        # inner plate bolts to the servo's ASSISTANT horn (in the servo box; screws onto the rear idler boss): same pocket +
        # counterbore pattern as the outer plate, mirrored (pocket on the horn-facing face -54, counterbores on the body face -58)
        cut(th_body, cyl(at(H, O_PL_IN[1]-2.0), 4.7, at(H, O_PL_IN[1]+0.1)))
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(H, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(th_body, cyl(at(q, O_PL_IN[0]-0.1), 1.9, at(q, O_PL_IN[0]+2.0)))
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(H, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(th_body, hole(q, 1.25, O_PL_IN))
            holes.append(dict(pos=list(at(q, O_PL_IN[0])), axis=list(e_o), size="M2", kind="horn screw", washer=False, length=5, insert=False, part=f"thigh {tag} -> assistant horn", owner=f"Thigh {tag}"))
        # knee axle pockets: M3x60 head sunk 2 mm into the outboard face of the outer plate; nylock in a hex pocket on a
        # 2.5 mm boss on the body face of the inner plate -> nothing sticks out, and the clamped bolt + two bearings take the wiggle out
        th_body = union(th_body, cyl(at(K, O_PL_IN[0]-2.5), 5.5, at(K, O_PL_IN[0]+0.5)))                 # nut boss
        cut(th_body, cyl(at(K, O_PL_OUT[1]-2.0), 3.0, at(K, O_PL_OUT[1]+0.1)),                           # head pocket 6.0 x 2 mm
                     hexprism(K, O_PL_IN[0]-2.6, O_PL_IN[0]+1.5, 5.7))                                   # nylock pocket 5.7 AF x 4.1 mm
        pin_H = cyl(at(H, O_PL_IN[0]), 2.0, at(H, O_PL_OUT[1]))       # hidden joint pins
        pin_K = cyl(at(K, O_PL_IN[0]), 1.5, at(K, O_PL_OUT[1]))
        # knee shims: 5 mm OD x 0.6 mm rings on the bolt between each plate and its bearing's INNER race (so the plates never rub the outer race)
        shim_a = cut(cyl(at(K, O_PL_IN[1]), 2.5, at(K, O_PL_IN[1]+1.0)), cyl(at(K, O_PL_IN[1]-1), 1.75, at(K, O_PL_IN[1]+2)))      # 1.0 mm: fills plate -> bearing exactly
        shim_b = cut(cyl(at(K, O_SHANK[1]), 2.5, at(K, O_PL_OUT[0])), cyl(at(K, O_SHANK[1]-1), 1.75, at(K, O_PL_OUT[0]+1)))          # 1.0 mm: hub face (-4) -> outer plate (-3)
        bt = put(tc, [("thigh", th_body), ("knee shim a", shim_a), ("knee shim b", shim_b), ("pin hip", pin_H), ("pin knee", pin_K)])
        # ---------------- shank ----------------
        sg = new_comp(f"Shank {tag}"); sc = sg.component
        omid = (O_SHANK[0]+O_SHANK[1])/2.0
        Fc = F
        Fa = tuple(at(F, omid)[i] - e_d[i]*16.0 for i in range(3))           # ankle: beam ends here, flat boss carries the foot
        tube = cyl(at(K, O_PL_IN[1]+1.0), 5.5, at(K, O_SHANK[0]+0.5))                     # 11 mm knee tube: hub reaches the inner plate, no loose spacer
        sk = union(disc(K, 8.0, O_SHANK), tube, cyl(at(K, omid), 6.5, Fa, 5.5))
        Ps = uv(K, FB4['a']*su[0], FB4['a']*su[1])
        lug = union(slab_strip(Ps, 5.5, Pp, 5.0, (O_SHANK[0]+3, O_SHANK[1]-3)), cyl(at(Pp, O_SHANK[1]-3), 5.0, at(Pp, O_ROD[0]-0.2)))   # 10 mm boss, top 0.2 mm under the pushrod
        sk = union(sk, lug)
        cut(sk, cyl(at(K, O_PL_IN[1]+0.9), 4.0, at(K, O_PL_IN[1]+4.0)), cyl(at(K, O_SHANK[1]-3.0), 4.0, at(K, O_SHANK[1]+0.1)),   # MR83ZZ seats 8.0 x 3.0 at both ends, bearings flush
            cyl(at(K, O_PL_IN[1]), 1.75, at(K, O_SHANK[1]+1)),                                                                     # 3.5 mm bolt clearance through the tube
            cyl(at(Pp, O_ROD[0]-7.8), 2.2, at(Pp, O_ROD[0]+0.5)),            # 4.4 mm clearance: 4x12 shoulder = 4 in the pushrod + 7.8 here (0.2 mm end play)
            cyl(at(Pp, O_ROD[0]-16.0), 1.75, at(Pp, O_ROD[0]-7.7)),           # 3.5 mm thread clearance below: bolt tip (o 2.5) never bottoms
            nut_trap(Pp, O_ROD[0]-12.4, O_ROD[0]-7.9, unit_inplane(Ps, Pp), 9.0))   # trapped M3 nylock (4.5 mm tall pocket), slot opens on the lug's outer edge
        # TPU foot: 12 mm sphere truncated to a flat 15 mm sole (stability) and a flat top; screws onto a flat 14 mm ankle boss (M3 x 12 into a heat-set insert)
        fz = GROUND + 9.5; Fd = at(F, omid); upd = tuple(-x for x in e_d)
        kk = (fz - Fd[2]) / upd[2]; fc = tuple(Fd[i] + upd[i]*kk for i in range(3))
        top = tuple(fc[i] + upd[i]*3.0 for i in range(3))                       # flat top of the dome = underside of the ankle boss
        pad = cut(sph(fc, 12.0), cyl(top, 20.0, tuple(top[i] + upd[i]*20.0 for i in range(3))),                                   # top face perpendicular to the shank axis so the boss seats flat
                  box(fc[0]-14, fc[0]+14, fc[1]-14, fc[1]+14, fc[2]-14, fc[2]-9.5))                                                  # horizontal flat sole: 2*sqrt(144-90) = 14.7 mm dia
        pad = union(pad, cut(cyl(top, 9.5, tuple(top[i] + upd[i]*2.0 for i in range(3))), cyl(top, 7.2, tuple(top[i] + upd[i]*2.5 for i in range(3)))))   # 2 mm locating lip around the boss
        cut(pad, cyl(tuple(fc[i] - upd[i]*12 for i in range(3)), 1.7, tuple(top[i] + upd[i]*3 for i in range(3))),                 # M3 through hole
                 cyl(tuple(fc[i] - upd[i]*12 for i in range(3)), 3.3, tuple(fc[i] - upd[i]*4.5 for i in range(3))))                 # 6.6 mm counterbore, 5 mm deep from the sole, for the screw head
        boss = cyl(Fa, 7.0, top, 7.0)                                             # flat ankle boss: 14 mm dia from the beam end to the dome top
        sk = union(sk, boss)
        # foot screw: M3x25 up through the sole into a nylock trapped in the beam 5 mm above the boss face (slot opens on the beam's rear side)
        cut(sk, cyl(tuple(top[i] - upd[i]*0.1 for i in range(3)), 1.75, tuple(top[i] + upd[i]*22.0 for i in range(3))))      # M3x25 tip ends ~8 mm past the nut
        ax_t = tuple(top[i] + upd[i]*5.0 for i in range(3)); ax_b = tuple(top[i] + upd[i]*9.5 for i in range(3))
        side = unit_inplane(Fa, K); side = tuple(-x for x in side)                                                                  # away from the knee, i.e. toward the toe
        trap = union(cyl(ax_t, 3.3, ax_b), obox(tuple((ax_t[i]+ax_b[i])/2 + side[i]*4.0 for i in range(3)), side, e_o, 8.0, 5.7, 4.5))   # 6.6 round pocket + 5.7-wide, 4.5-tall slot (nylock corners clear)
        cut(sk, trap)
        holes.append(dict(pos=list(fc), axis=list(upd), size="M3", length=25, insert=False, nut=True, washer=False, part=f"foot {tag} -> ankle (M3x25 into trapped nylock)", owner=f"Shank {tag}"))
        pin_P = cyl(at(Pp, O_ROD[0]), 2.0, at(Pp, O_ROD[1]))
        put(sc, [("shank", sk), ("foot pad", pad), ("pin pushrod", pin_P),
                 ("bearing knee a", cut(cyl(at(K, O_PL_IN[1]+1.0), 4.0, at(K, O_PL_IN[1]+4.0)), cyl(at(K, O_PL_IN[1]-1), 1.5, at(K, O_PL_IN[1]+5)))),
                 ("bearing knee b", cut(cyl(at(K, O_SHANK[1]-3.0), 4.0, at(K, O_SHANK[1])), cyl(at(K, O_SHANK[1]-5), 1.5, at(K, O_SHANK[1]+1))))])
        # ---------------- knee hardware: M3 shoulder bolt + spacer tube to the inner plate ----------------
        # ---------------- crank ----------------
        cg = new_comp(f"Crank {tag}"); cc = cg.component
        crank = union(slab_strip(C, 9.0, T, 5.5, O_CRANK), disc(C, 9.0, (O_HORN[1], O_CRANK[0])), disc(T, 5.5, (O_CRANK[0], O_ROD[0]-0.2)))   # tip boss 14.3 mm: 7.8 mm bolt clearance + trapped nylock + floor
        cut(crank, cyl(at(C, O_HORN[1]-0.1), 4.0, at(C, O_HORN[1]+2.0)))      # 8 x 2 mm pocket clears the horn's raised hub (cut before the small holes)
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(C, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(crank, cyl(at(q, O_CRANK[1]-7.0), 1.9, at(q, O_CRANK[1]+0.1)))   # 3.8 x 7 mm counterbore: 2 mm of crank under the head (stock horn screws are ~4 mm)
        cut(crank, hole(C, 1.6, (O_HORN[1], O_CRANK[1])),
            cyl(at(T, O_ROD[0]-7.8), LINK_BORE, at(T, O_ROD[0]+0.5)),      # shoulder clearance (LINK_BORE): 4x12 shoulder = 4 in the pushrod + 7.8 here
            cyl(at(T, O_ROD[0]-15.0), 1.75, at(T, O_ROD[0]-7.7)),           # 3.5 mm thread clearance, through the boss bottom (bolt tip o 2.5 sits 1.5 mm above the thigh plate)
            nut_trap(T, O_ROD[0]-12.4, O_ROD[0]-7.9, unit_inplane(C, T), 6.5))   # trapped M3 nylock, slot opens on the crank's tip edge
        for k in range(4):
            ang = math.radians(45 + 90*k); q = uv(C, 7.0*math.cos(ang), 7.0*math.sin(ang))
            cut(crank, hole(q, 1.25, (O_HORN[1], O_CRANK[1])))   # 2.5 mm horn hole
            holes.append(dict(pos=list(at(q, O_CRANK[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M2", kind="horn screw", washer=False, length=5, insert=False, part=f"crank {tag} -> horn", owner=f"Crank {tag}"))
        pin_C = cyl(at(C, O_CRANK[0]), 2.0, at(C, O_CRANK[1])); pin_T = cyl(at(T, O_CRANK[0]), 2.0, at(T, O_ROD[1]))
        put(cc, [("crank", crank), ("pin crank", pin_C), ("pin tip", pin_T)])
        # ---------------- pushrod ----------------
        rg = new_comp(f"Pushrod {tag}"); rc = rg.component
        rod = slab_strip(T, 5.5, Pp, 5.5, O_ROD)
        cut(rod, cyl(at(T, O_ROD[0]-0.1), LINK_BORE, at(T, O_ROD[1]+0.1)), cyl(at(Pp, O_ROD[0]-0.1), LINK_BORE, at(Pp, O_ROD[1]+0.1)))   # 4.2 mm plain bores (4 mm shoulder bolts, no bearings)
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
        holes.append(dict(pos=list(at(K, O_PL_OUT[1]-2.0)), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=60, insert=False, washer=False, nut=True, part=f"knee {tag} axle (head sunk, nylock in pocket)", owner=f"Thigh {tag}"))
        holes.append(dict(pos=list(at(T, O_ROD[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=12, insert=False, kind="shoulder 4mm x 12", nut=True, washer=False, part=f"crank tip {tag} (4x12 shoulder bolt into trapped nylock)", owner=f"Crank {tag}"))
        holes.append(dict(pos=list(at(Pp, O_ROD[1])), axis=[-e_o[0], -e_o[1], -e_o[2]], size="M3", length=12, insert=False, kind="shoulder 4mm x 12", nut=True, washer=False, part=f"pushrod lug {tag} (4x12 shoulder bolt into trapped nylock)", owner=f"Shank {tag}"))
        report.append((tag, "foot", [round(x, 1) for x in F], "rod L", round(Lrod, 1)))
    holes_set("legs", holes)
    log(f"dropped {n}", *report)
except Exception: log(traceback.format_exc())
