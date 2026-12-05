# Step 3 spine frame + servo pod cages. Oct 22: wall windows extended to the horn end for the servo cable sockets; rear-plate screw pattern from params SERVO.rear_holes. Rebuilds 'spine frame' in Chassis (sketch ellipse, ribs, cutouts, lightening),
# and one printed pod cage per leg holding the hip + crank HTD-35H servos.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    P_ = json.load(open(B + 'params.json')); Cu, Cv = P_['FB4']['C']; SH = P_['SH_END']
    LS, WS = 40.0, 20.14; OC0, OC1 = -48.5, -8.5        # servo case extents along e_o
    chassis = comp_by_name("Chassis"); ch = chassis.component
    n = drop(["Pod cage"])
    # --- remove old frame bodies/features in Chassis ---
    for coll in (ch.features.filletFeatures, ch.features.combineFeatures, ch.features.extrudeFeatures):
        for f in list(coll):
            try: f.deleteMe()
            except Exception: pass
    while True:
        victim = None
        for b in ch.bRepBodies:
            try:
                if b.isValid and b.name.startswith(("spine frame", "frame", "_tool")): victim = b; break
            except Exception: continue
        if victim is None: break
        try: victim.deleteMe()
        except Exception:
            try: victim.isLightBulbOn = False; victim.name = "x_dead"
            except Exception: break
    for sk in list(ch.sketches):
        if sk.name.startswith("s3 "): sk.deleteMe()
    for cp in list(ch.constructionPlanes):
        if cp.name.startswith("s3 "): cp.deleteMe()
    holes = []; cutters = []; cages = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        def Q(u, v, o): return tuple(H[i] + e_f[i]*u + e_d[i]*v + e_o[i]*o for i in range(3))
        def pbox(u0, u1, v0, v1, o0, o1):
            return obox(Q((u0+u1)/2, (v0+v1)/2, (o0+o1)/2), e_f, e_d, abs(u1-u0), abs(v1-v0), abs(o1-o0))
        hu = WS/2 + 0.6; vt = -(LS - SH) - 0.6; vb = SH + 0.6            # 0.6 mm clearance per side: servos drop in without forcing
        uF, uR = hu, Cu - hu                                    # inner faces of front / rear walls
        vtop = min(vt, Cv + vt)
        t = 2.5; P = 8.0                                        # P = corner-post width: walls are gone, only posts + caps remain
        cage = union(pbox(uR-t, uF+t, vtop-t, vtop, OC0, OC1),                     # top cap
                     pbox(-hu-t, uF+t, vb, vb+t, OC0, OC1),                        # hip bottom strap
                     pbox(uR-t, Cu+hu+t, Cv+vb, Cv+vb+t, OC0, OC1))                # crank bottom strap
        # open sides (Oct 22): front / rear / divider walls replaced by 8 mm corner posts, so the cable sockets, the
        # servo labels and a zip tie are all reachable and the servo can be lifted straight out of the pocket
        for (u0, u1, vlo, vhi) in ((uF, uF+t, vtop-t, vb+t), (uR-t, uR, vtop-t, Cv+vb+t), (Cu+hu, -hu, vtop-t, max(vb, Cv+vb)+t)):
            cage = union(cage, pbox(u0, u1, vlo, vlo+P, OC0, OC1), pbox(u0, u1, vhi-P, vhi, OC0, OC1))
        cut(cage, pbox(-7.5, 7.5, vtop-t-1, vtop+1, OC0+3, OC1-3), pbox(Cu-7.5, Cu+7.5, vtop-t-1, vtop+1, OC0+3, OC1-3))   # cable windows in the top cap
        # back plate: carries both servos by their rear-face threaded holes; clears the hip support horn (rotates with the thigh)
        bp = pbox(uR-t, uF+t, vtop-t, max(vb, Cv+vb)+t, OC0-3.0, OC0)
        cut(bp, cyl(Q(0, 0, OC0-4), 11.0, Q(0, 0, OC0+1)), cyl(Q(Cu, Cv, OC0-4), 11.0, Q(Cu, Cv, OC0+1)))
        cage = union(cage, bp)
        RH = P_['SERVO'].get('rear_holes', [[-7.0, -27.0], [7.0, -27.0], [-7.0, 7.0], [7.0, 7.0]])   # (u, v) of the rear-face case screws, to verify with a ruler photo
        for (su, sv) in ((0.0, 0.0), (Cu, Cv)):
            for du, dv in RH:
                p = Q(su+du, sv+dv, OC0-3.0); cut(cage, cyl(Q(su+du, sv+dv, OC0-3.5), 1.25, Q(su+du, sv+dv, OC0+0.5)))
                holes.append(dict(pos=list(p), axis=list(e_o), size="M2", length=8, insert=False, part=f"pod {tag} back plate -> servo rear case screws"))
        # flange onto the frame top, avoiding the inner-thigh-plate slot
        fl_u0, fl_u1 = uR - t - 6, uF + t + 6
        flange_y = []
        # flange as horizontal plate: oriented with the yaw (horizontal) axes
        eh = (e_f[0], e_f[1], 0.0); nh = (-e_f[1], e_f[0], 0.0)
        if (nh[0]*e_o[0] + nh[1]*e_o[1]) < 0: nh = (-nh[0], -nh[1], 0.0)          # nh points outboard
        Qc = Q((fl_u0+fl_u1)/2, 0, 0)
        def hbox(a0, a1, b0, b1, z0, z1):
            c = (Qc[0] + eh[0]*(a0+a1)/2 + nh[0]*(b0+b1)/2, Qc[1] + eh[1]*(a0+a1)/2 + nh[1]*(b0+b1)/2, (z0+z1)/2)
            return obox(c, eh, nh, abs(a1-a0), abs(b1-b0), abs(z1-z0))
        half = (fl_u1 - fl_u0)/2
        flange = hbox(-half, half, -62.0, -8.0, FT, FT+3.0)
        slot = union(pbox(-15.5, 15.5, -80, 40, -61.5, -52.0), pbox(-14.0, 14.0, -80, 40, -52.0, -45.0))
        cut(flange, slot, pbox(Cu-hu, hu, vtop, vb, OC0-1, -2.0), pbox(Cu-hu, Cu+hu, Cv+vtop, Cv+vb, OC0-1, -2.0), pbox(Cu-37.0, Cu+37.0, -90, 40, -7.0, 13.0), pbox(-14.0, 14.0, -90, 40, -12.0, 3.0))
        cage = union(cage, flange)
        for a in (-half+5, half-5):
            q = (Qc[0] + eh[0]*a + nh[0]*-55.0, Qc[1] + eh[1]*a + nh[1]*-55.0, FT+3.0)
            cut(cage, cyl((q[0], q[1], FT-1), 1.2, (q[0], q[1], FT+4)))
            holes.append(dict(pos=[q[0], q[1], FT+3.0], axis=[0,0,-1], size="M2", length=12, insert=False, nut=True, part=f"pod {tag} flange -> frame"))
        o = new_comp(f"Pod cage {tag}"); put(o.component, [("cage", cage)]); rigid(o)
        cages.append(tag)
        # frame cutters: pod envelope + thigh-plate slot
        cutters.append(pbox(uR-t-0.5, uF+t+0.5, -90, 40, OC0-3.5, -4.0))
        cutters.append(pbox(-16.0, 16.0, -90, 40, -62.0, -50.0))
        cutters.append(pbox(Cu-12.5, Cu+12.5, -90, 40, -57.0, -47.0))          # crank servo support horn
        cutters.append(pbox(Cu-37.0, Cu+37.0, -90, 40, -7.0, 13.0))           # crank + pushrod sweep near the rim
    # caster sleeves through the frame
    for sx in (12.0, -12.0):
        for sy in (88.0, -88.0):
            cutters.append(cyl((sx, sy, FB-10), 11.4, (sx, sy, FT+10)))
    # clearance for every registered vertical screw that passes the frame plate (tray pillars, pod flanges)
    for grp, lst in list(holes_load().items()) + [("frame", holes)]:
        for hd in lst:
            a = hd["axis"]; p = hd["pos"]
            if abs(abs(a[2]) - 1) < 1e-6:
                z0, z1 = sorted((p[2], p[2] + a[2]*hd["length"]))
                if z0 < FT and z1 > FB - 6: cutters.append(cyl((p[0], p[1], FB-8), 1.2, (p[0], p[1], FT+1)))
    # lightening holes (fore/aft lobes) - kept clear of pods, sleeves, tray
    for lx, ly, lr in ((122.0, 0.0, 9.0), (-122.0, 0.0, 9.0), (100.0, 0.0, 7.0), (-100.0, 0.0, 7.0), (104.0, 24.0, 5.0), (104.0, -24.0, 5.0), (-104.0, 24.0, 5.0), (-104.0, -24.0, 5.0), (0.0, 58.0, 6.0), (0.0, -58.0, 6.0), (36.0, 58.0, 5.0), (-36.0, 58.0, 5.0), (36.0, -58.0, 5.0), (-36.0, -58.0, 5.0)):
        cutters.append(cyl((lx, ly, FB-10), lr, (lx, ly, FT+10)))
    # --- new frame from sketch: ellipse 290 x 200 x 4, perimeter rib + 2 longitudinal ribs underneath ---
    pi_ = root.constructionPlanes.createInput(); pi_.setByOffset(root.xZConstructionPlane, V((FB+GS)/10.0))
    pl = ch.constructionPlanes.add(pi_); pl.name = "s3 frame plane"; pl.isLightBulbOn = False
    sk = ch.sketches.add(pl); sk.name = "s3 frame"
    def SP(x, y): return sk.modelToSketchSpace(W(x, y, FB))
    sk.sketchCurves.sketchEllipses.add(SP(0, 0), SP(145, 0), SP(0, 100))
    prof = sk.profiles.item(0)
    ei = ch.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.setDistanceExtent(False, V(0.4)); ex = ch.features.extrudeFeatures.add(ei)
    if R(ex.bodies.item(0).boundingBox.maxPoint)[2] < FB + 1:            # extruded downward: flip
        ex.deleteMe(); ei = ch.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.setDistanceExtent(False, V(-0.4)); ex = ch.features.extrudeFeatures.add(ei)
    frame = ex.bodies.item(0); frame.name = "spine frame"
    sk2 = ch.sketches.add(pl); sk2.name = "s3 ribs"
    def SP2(x, y): return sk2.modelToSketchSpace(W(x, y, FB))
    sk2.sketchCurves.sketchEllipses.add(SP2(0, 0), SP2(145, 0), SP2(0, 100))
    sk2.sketchCurves.sketchEllipses.add(SP2(0, 0), SP2(141, 0), SP2(0, 96))
    for yy in (20.0, -20.0):
        sk2.sketchCurves.sketchLines.addTwoPointRectangle(SP2(-118, yy-1.5), SP2(118, yy+1.5))
    pc = adsk.core.ObjectCollection.create()
    for k in range(sk2.profiles.count):
        p = sk2.profiles.item(k)
        a = p.areaProperties().area
        if a < 40.0: pc.add(p)                     # ring + rib strips (cm^2), not the big inner area
    ri = ch.features.extrudeFeatures.createInput(pc, adsk.fusion.FeatureOperations.JoinFeatureOperation)
    ri.setDistanceExtent(False, V(-0.6)); ri.participantBodies = [frame]
    rx = ch.features.extrudeFeatures.add(ri)
    if R(frame.boundingBox.minPoint)[2] > FB - 1:
        rx.deleteMe(); ri = ch.features.extrudeFeatures.createInput(pc, adsk.fusion.FeatureOperations.JoinFeatureOperation)
        ri.setDistanceExtent(False, V(0.6)); ri.participantBodies = [frame]; ch.features.extrudeFeatures.add(ri)
    sk.isVisible = False; sk2.isVisible = False
    # cut everything in one combine
    tb = put(ch, [(f"_tool {i}", c) for i, c in enumerate(cutters)])
    tools = adsk.core.ObjectCollection.create()
    for b in ch.bRepBodies:
        if b.name.startswith("_tool"): tools.add(b)
    frame = [b for b in ch.bRepBodies if b.name == "spine frame"][0]
    ci = ch.features.combineFeatures.createInput(frame, tools); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
    ch.features.combineFeatures.add(ci)
    # frame edge fillets (organic: no sharp outer edges)
    try:
        ec = adsk.core.ObjectCollection.create()
        frame = [b for b in ch.bRepBodies if b.name == "spine frame"][0]
        for e in frame.edges:
            if e.length > 3.0: ec.add(e)
        fi = ch.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(ec, V(0.08), True)
        ch.features.filletFeatures.add(fi); fillet = "ok"
    except Exception as e: fillet = f"fillet failed: {e}"
    holes_set("frame", holes)
    frame = [b for b in ch.bRepBodies if b.name == "spine frame"][0]; bb = frame.boundingBox
    log(f"cages {cages}; frame bb {R(bb.minPoint)} {R(bb.maxPoint)}; {fillet}; holes {len(holes)}")
except Exception: log(traceback.format_exc())
