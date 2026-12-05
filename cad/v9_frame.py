# v9 frame (Oct 26, after Astra review): the one-piece 290 x 200 x 4 spine frame becomes FOUR QUADRANTS ("Corner FL" ...)
# at the SAME height (plate z 52-56), each with its perimeter ring, longitudinal rib, integral caster sleeve (+2 gussets),
# the pod-envelope / thigh-slot / crank-sweep cut-outs, deck-plate holes (M3), splice holes (M3), mantle-boss holes (M3)
# and lightening holes. Butt seams at x=0 / y=0; the deck plate (v9_power, 12 x M3) + 4 splice plates (this script) tie
# them together; the pod cages key into the envelope cut-outs. Quadrant prints flat upside down (plate top on the bed).
# Pod cages: the Oct 22 open-sided design, flange now 2 x M3 (nylock on top) instead of 2 x M2. Oct 27: back plate on the servo's
# own case-corner screws (measured), rear-horn clearance r10. Oct 29: solid end walls (o OC0..OC1-8) so the cage keys in the plate
# cut-out and the flange tabs fuse to a wall (the first print's hip wing was joined by a 0.3 mm sliver and snapped).
# Oct 31: plate moved to the horn face (screws into the servo's front mounting holes, far pair only), back open, full side walls
# with a 19 x 15 cable window over the socket on each outer wall, and a matching plug notch in the flange + quadrant plate.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    P_ = json.load(open(B + 'params.json')); Cu, Cv = P_['FB4']['C']; SH = P_['SH_END']
    P_['FRAME'] = dict(FT=FT, FB=FB, note="v9 quadrants, plate unchanged at 52-56")
    DECK_SCREWS = [[fx*38.0, fy*62.0] for fx, fy, _ in LEGS] + [[fx*20.0, fy*62.0] for fx, fy, _ in LEGS] + [[fx*69.0, fy*4.0] for fx, fy, _ in LEGS]
    SPLICE = [[fx*110.0, fy*5.0] for fx, fy, _ in LEGS]      # y-seam outer ends only; the deck plate clamps the x-seam (screws 28 mm apart across it)
    P_['DECK_SCREWS'] = DECK_SCREWS; P_['SPLICE'] = SPLICE
    json.dump(P_, open(B + 'params.json', 'w'), indent=1)
    LS, WS = 40.0, 20.14; OC0, OC1 = -48.5, -8.5
    RH = [[-7.5, -27.5], [7.5, -27.5], [-6.5, -20.0], [6.5, -20.0], [-7.5, 7.5], [7.5, 7.5]]   # Nov 1: from the HTD-35H STEP (GrabCAD) + Hiwonder drawing: corner screws 15 apart at 27.5 from shaft; mounting pilots 13 apart at 20       # the servo's 4 case-corner screws (from the Oct 27 back-face photo, scaled off the 40 x 20 case; +-0.5 mm)
    P_['SERVO']['rear_holes'] = RH; P_['SERVO']['rear_holes_note'] = "case corner self-tapping screws, reused through the back plate (2.7 holes, 4.6 x 1.5 counterbores)"
    EA, EB = 145.0, 100.0; T = FT - FB
    chassis = comp_by_name("Chassis"); ch = chassis.component
    for j in list(root.asBuiltJoints):
        if j.name.startswith(("Caster housing", "Caster slide", "Corner", "Pod cage", "Splice")): j.deleteMe()
    n = drop(["Corner ", "Pod cage", "Caster housing", "Caster lock", "Caster arm", "Splice"])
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
    # ---- full ellipse plate (T thick) + 4 mm perimeter ring (6 mm down) as temp bodies, from one sketch in a scratch component ----
    scratch = new_comp("_v9 scratch"); sc = scratch.component
    pi_ = sc.constructionPlanes.createInput(); pi_.setByOffset(root.xZConstructionPlane, V((FB+GS)/10.0)); pl = sc.constructionPlanes.add(pi_)
    sk = sc.sketches.add(pl)
    def SP(x, y): return sk.modelToSketchSpace(W(x, y, FB))
    sk.sketchCurves.sketchEllipses.add(SP(0, 0), SP(EA, 0), SP(0, EB))
    sk.sketchCurves.sketchEllipses.add(SP(0, 0), SP(EA-4, 0), SP(0, EB-4))
    def extrude(profs, h):
        for sgn in (1, -1):
            pc = adsk.core.ObjectCollection.create()
            for p in profs: pc.add(p)
            ei = sc.features.extrudeFeatures.createInput(pc, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            ei.setDistanceExtent(False, V(sgn*h/10)); ex = sc.features.extrudeFeatures.add(ei)
            bods = [ex.bodies.item(k) for k in range(ex.bodies.count)]
            zmax = max(R(b.boundingBox.maxPoint)[2] for b in bods); zmin = min(R(b.boundingBox.minPoint)[2] for b in bods)
            ok = (zmax > FB + 0.5) if h > 0 else (zmin < FB - 0.5)
            if ok:
                t = union(*[tmp.copy(b) for b in bods]); ex.deleteMe(); return t
            ex.deleteMe()
        raise RuntimeError("extrude direction")
    profs = sorted([sk.profiles.item(k) for k in range(sk.profiles.count)], key=lambda p: p.areaProperties().area)
    plate_full = extrude(profs, T); ring = extrude(profs[:1], -6.0)
    scratch.deleteMe()
    def quad(fx, fy, body):
        q = tmp.copy(body)
        tmp.booleanOperation(q, box(0, fx*400, 0, fy*400, FB-80, FT+40), adsk.fusion.BooleanTypes.IntersectionBooleanType); return q
    holes = []; report = []; corners = []; cages = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        def Q(u, v, o): return tuple(H[i] + e_f[i]*u + e_d[i]*v + e_o[i]*o for i in range(3))
        def pbox(u0, u1, v0, v1, o0, o1): return obox(Q((u0+u1)/2, (v0+v1)/2, (o0+o1)/2), e_f, e_d, abs(u1-u0), abs(v1-v0), abs(o1-o0))
        # ================= pod cage (Oct 22 design, M3 flange) =================
        hu = WS/2 + 0.6; vt = -(LS - SH) - 0.6; vb = SH + 0.6; uF, uR = hu, Cu - hu; vtop = min(vt, Cv + vt); t = 2.5; P = 8.0
        cage = union(pbox(uR-t, uF+t, vtop-t, vtop, OC0, OC1), pbox(-hu-t, uF+t, vb, vb+t, OC0, OC1), pbox(uR-t, Cu+hu+t, Cv+vb, Cv+vb+t, OC0, OC1))
        for (u0, u1, vlo, vhi) in ((uF, uF+t, vtop-t, vb+t), (uR-t, uR, vtop-t, Cv+vb+t), (Cu+hu, -hu, vtop-t, max(vb, Cv+vb)+t)):
            cage = union(cage, pbox(u0, u1, vlo, vlo+P, OC0, OC1), pbox(u0, u1, vhi-P, vhi, OC0, OC1))
            # Oct 29: the frame plate crosses the cage through the open side band (v -15..-4), so the flange tabs had nothing to fuse to
            # and the cage was not keyed in the plate cut-out. Solid end walls over o OC0..OC1-8 (8 mm clear of the horn face: the servo
            # ears still drop in from the front); the rear 12 mm keeps a window below v=-6 for the cable sockets.
            cage = union(cage, pbox(u0, u1, vlo, vhi, OC0, OC1))          # Oct 31: full solid walls (servo now slides in from the open back)
        # Oct 31: cable windows on the two OUTER walls over the socket (socket ~8-13 mm behind the horn face, v -11..-1; each servo uses its outward socket)
        WIN = dict(v0=-14.0, v1=5.0, o0=OC1-17.5, o1=OC1-2.5)
        WIN2 = dict(o0=OC0-0.5, o1=OC0+17.0)   # Nov 1: second window at the open end (official drawing puts the sockets 6-11 mm from the servo back) - both ends open
        for (a0, a1) in ((WIN['o0'], WIN['o1']), (WIN2['o0'], WIN2['o1'])):
            cut(cage, pbox(uF-0.5, uF+t+0.5, WIN['v0'], WIN['v1'], a0, a1), pbox(uR-t-0.5, uR+0.5, Cv+WIN['v0'], Cv+WIN['v1'], a0, a1))
        cut(cage, pbox(-7.5, 7.5, vtop-t-1, vtop+1, OC0+3, OC1-3), pbox(Cu-7.5, Cu+7.5, vtop-t-1, vtop+1, OC0+3, OC1-3))
        # Oct 31: plate moved to the HORN face (standard servo bracket), back left open. Horn passes through r11 holes.
        bp = pbox(uR-t, uF+t, vtop-t, max(vb, Cv+vb)+t, OC1, OC1+3.0)
        cut(bp, cyl(Q(0, 0, OC1-1), 11.0, Q(0, 0, OC1+4)), cyl(Q(Cu, Cv, OC1-1), 11.0, Q(Cu, Cv, OC1+4)))
        cage = union(cage, bp)
        for (su, sv) in ((0.0, 0.0), (Cu, Cv)):
            for du, dv in RH:
                if dv > 0: continue                                       # the pair beside the shaft sits under the horn disc: no screws there
                cut(cage, cyl(Q(su+du, sv+dv, OC1-0.5), 1.35, Q(su+du, sv+dv, OC1+3.5)), cyl(Q(su+du, sv+dv, OC1+1.5), 2.3, Q(su+du, sv+dv, OC1+3.5)))   # 2.7 hole + 4.6 x 2 counterbore on the outer face (heads flush under the crank/thigh)
                holes.append(dict(pos=list(Q(su+du, sv+dv, OC1+1.5)), axis=[-c for c in e_o], size="M2", length=6, insert=False, part=f"pod {tag} horn-face plate -> servo front mounting hole"))
        fl_u0, fl_u1 = uR - t - 8, uF + t + 12                       # hip end lengthened: that screw lands on plate beside the envelope cut-out
        eh = (e_f[0], e_f[1], 0.0); nh = (-e_f[1], e_f[0], 0.0)
        if (nh[0]*e_o[0] + nh[1]*e_o[1]) < 0: nh = (-nh[0], -nh[1], 0.0)
        Qc = Q((fl_u0+fl_u1)/2, 0, 0)
        def hbox(a0, a1, b0, b1, z0, z1):
            c = (Qc[0] + eh[0]*(a0+a1)/2 + nh[0]*(b0+b1)/2, Qc[1] + eh[1]*(a0+a1)/2 + nh[1]*(b0+b1)/2, (z0+z1)/2)
            return obox(c, eh, nh, abs(a1-a0), abs(b1-b0), abs(z1-z0))
        half = (fl_u1 - fl_u0)/2
        flange = hbox(-half, half, -66.0, -8.0, FT, FT+3.0)
        slot = union(pbox(-15.5, 15.5, -80, 40, -61.5, -52.0), pbox(-14.0, 14.0, -80, 40, -52.0, -45.0))
        cut(flange, slot, pbox(Cu-hu, hu, vtop, vb, OC0-1, -2.0), pbox(Cu-hu, Cu+hu, Cv+vtop, Cv+vb, OC0-1, -2.0), pbox(Cu-37.0, Cu+37.0, -90, 40, -7.0, 13.0), pbox(-14.0, 14.0, -90, 40, -12.0, 3.0))
        NOTCH = [pbox(uF+t, uF+t+16.0, -18.0, 9.0, WIN['o0']-2.0, WIN['o1']), pbox(uR-t-16.0, uR-t, Cv-18.0, Cv+9.0, WIN['o0']-2.0, WIN['o1'])]   # Oct 31: plug + cable bend clear the flange and plate
        cut(flange, *[pbox(uF-0.5, uF+t+16.0, -18.0, 9.0, WIN['o0']-2.0, -4.0), pbox(uR-t-16.0, uR+0.5, Cv-18.0, Cv+9.0, WIN['o0']-2.0, -4.0),
                      pbox(uF-0.5, uF+t+16.0, -18.0, 9.0, OC0-1.0, OC0+19.0), pbox(uR-t-16.0, uR+0.5, Cv-18.0, Cv+9.0, OC0-1.0, OC0+19.0)])   # Nov 1: notch now includes the wall thickness (left a 2.7 mm flange bar across the window)   # to the flange end: no orphan sliver
        cage = union(cage, flange)
        for nm, (uu, vv, oo) in (("hip", (uF+t+8, -4.5, (WIN['o0']+WIN['o1'])/2)), ("crank", (uR-t-8, Cv-4.5, (WIN['o0']+WIN['o1'])/2))):
            c0 = Q(uu, vv, oo)
            for sx, sy in DECK_SCREWS + SPLICE + [[q_[0], q_[1]] for q_ in []]:
                d = math.hypot(sx-c0[0], sy-c0[1])
                if d < 20: report.append((tag, "NOTCH-NEAR-SCREW", nm, sx, sy, round(d, 1)))
        flange_pts = []
        for a, nn in ((-half+4.8, -60.0), (half-4, -55.0)):            # crank end: inboard of the back plate (nut clears the post); hip end: beside the envelope cut-out
            q = (Qc[0] + eh[0]*a + nh[0]*nn, Qc[1] + eh[1]*a + nh[1]*nn, FT+3.0); flange_pts.append(q)
            cut(cage, cyl((q[0], q[1], FT-1), 1.7, (q[0], q[1], FT+4)))                                   # M3 (was M2)
            holes.append(dict(pos=[q[0], q[1], FB], axis=[0,0,1], size="M3", length=12, insert=False, nut=True, part=f"pod {tag} flange -> frame (nylock on top)"))
        o = new_comp(f"Pod cage {tag}"); put(o.component, [("cage", cage)]); rigid(o); cages.append(tag)
        # ================= quadrant =================
        body = union(quad(fx, fy, plate_full), quad(fx, fy, ring), box(fx*14, fx*100.0, fy*14.0-1.5, fy*14.0+1.5, FB-6.0, FB))   # rib at y=14 clears the splice (x>=102), the zip-tie slots and the flange heads
        # caster sleeve, integral: bore 11.4 from z -10 up to the plate top; two 45-deg gussets (3 thick, 22 long, 20 tall) under the plate
        hx, hy = fx*12.0, fy*88.0; SL0 = -10.0; ZL = 20.0; s2 = math.sqrt(0.5)
        body = union(body, cyl((hx, hy, SL0), 11.0, (hx, hy, FT)), cyl((hx, hy, ZL), 5.0, (hx, hy + fy*13.5, ZL)), cyl((hx, hy, ZL), 5.0, (hx, hy - fy*13.5, ZL)))
        for gdir in ((0.0, -fy*1.0), (-fx*math.sqrt(0.75), -fy*0.5)):                                   # toward the centreline and 30 deg inboard (away from the leg sweep; clipped at the seam below)
            g = obox((hx + gdir[0]*21.0, hy + gdir[1]*21.0, FB - 10.0), (gdir[0], gdir[1], 0.0), (0.0, 0.0, 1.0), 22.0, 20.0, 3.0)
            al = (gdir[0]*s2, gdir[1]*s2, s2); aw = (gdir[0]*s2, gdir[1]*s2, -s2)
            c = (hx + gdir[0]*21.0 + aw[0]*20.0, hy + gdir[1]*21.0 + aw[1]*20.0, FB - 10.0 + aw[2]*20.0)
            cut(g, obox(c, al, aw, 60.0, 40.0, 10.0))                                                      # 45-deg hypotenuse
            body = union(body, g)
        cut(body, cyl((hx, hy, SL0-1), 5.7, (hx, hy, FT+2)), cyl((hx, hy - fy*15, ZL), 1.6, (hx, hy + fy*15, ZL)))
        # frame cut-outs for the pod (same cutters as v8)
        cut(body, pbox(uR-t-0.5, uF+t+0.5, -90, 40, OC0-3.5, -4.0), pbox(-16.0, 16.0, -90, 40, -62.0, -50.0),
                  pbox(Cu-12.5, Cu+12.5, -90, 40, -57.0, -47.0), pbox(Cu-37.0, Cu+37.0, -90, 40, -7.0, 13.0))
        cut(body, *[pbox(uF+t, uF+t+12.0, -18.0, 9.0, WIN['o0']-2.0, WIN['o1']-2.0), pbox(uR-t-12.0, uR-t, Cv-18.0, Cv+9.0, WIN['o0']-2.0, WIN['o1']-2.0),
                    pbox(uF+t, uF+t+12.0, -18.0, 9.0, OC0+1.5, OC0+19.0), pbox(uR-t-12.0, uR-t, Cv-18.0, Cv+9.0, OC0+1.5, OC0+19.0)])   # Oct 31: plug notches, 12 out x 15 along; stops ~6 mm short of the (38,62) deck screw
        for q in flange_pts: cut(body, cyl((q[0], q[1], FB-8), 1.7, (q[0], q[1], FT+1)), cyl((q[0], q[1], FB-8), 3.6, (q[0], q[1], FB-0.01)))   # flange M3s pass the plate; head clearance under it (notches the rib/ring)
        for sx, sy in DECK_SCREWS + SPLICE:
            if sx*fx > 0 and sy*fy > 0: cut(body, cyl((sx, sy, FB-10), 1.7, (sx, sy, FT+10)))
        for sx, sy in ((fx*38.0, fy*62.0), (fx*20.0, fy*62.0), (fx*69.0, fy*4.0)):
            holes.append(dict(pos=[sx, sy, FB], axis=[0,0,1], size="M3", length=16, insert=False, nut=True, part=f"corner {tag} -> deck plate (nylock on top)"))
        mbx, mby = 145*math.cos(math.radians(15))*0.966, 100*math.sin(math.radians(15))*0.966
        cut(body, cyl((fx*mbx, fy*mby, FB-10), 1.7, (fx*mbx, fy*mby, FT+10)), cyl((fx*mbx, fy*mby, FB-8), 3.6, (fx*mbx, fy*mby, FB-0.01)))   # mantle boss M3 up from below + head pocket (notches the ring)
        cut(body, box(-10.5, 10.5, -10.5, 10.5, FB-10, FT+10))                                           # centre 21 x 21 cable pass-through
        for zy in (19.1, 55.1): cut(body, box(fx*30-3.0, fx*30+3.0, fy*zy-1.1, fy*zy+1.1, FB-10, FT+10))      # battery zip ties pass the plate (match v9_power)
        for lx, ly, lr in ((104.0, 24.0, 5.0),):                                                            # (36,58) dropped: deck screw + zip slot live there
            cut(body, cyl((fx*lx, fy*ly, FB-10), lr, (fx*lx, fy*ly, FT+10)))
        tmp.booleanOperation(body, box(0, fx*400, 0, fy*400, FB-80, FT+40), adsk.fusion.BooleanTypes.IntersectionBooleanType)   # nothing past the seams
        o = new_comp(f"Corner {tag}"); put(o.component, [("corner", body)]); rigid(o); corners.append(tag)
        bb = o.component.bRepBodies.item(0).boundingBox
        report.append((tag, tuple(round(x, 1) for x in R(bb.minPoint)), tuple(round(x, 1) for x in R(bb.maxPoint))))
    # ---- 2 splice plates under the y-seam outer ends: 16 x 36 x 3, two M3 holes 10 apart across the seam ----
    sp_bodies = []
    for k, (cx, cy, along) in enumerate(((110.0, 0.0, 'y'), (-110.0, 0.0, 'y'))):
        if along == 'y': b = box(cx-8, cx+8, cy-18, cy+18, FB-3.0, FB); pts = ((cx, cy-5.0), (cx, cy+5.0))
        else:            b = box(cx-18, cx+18, cy-8, cy+8, FB-3.0, FB); pts = ((cx-5.0, cy), (cx+5.0, cy))
        for px, py in pts:
            cut(b, cyl((px, py, FB-4), 1.7, (px, py, FB+1)))
            holes.append(dict(pos=[px, py, FB-3.0], axis=[0,0,1], size="M3", length=12, insert=False, nut=True, part=f"splice {k} -> corners (nylock on top)"))
        sp_bodies.append((f"splice {k}", b))
    o = new_comp("Splice plates"); put(o.component, sp_bodies); rigid(o)
    holes_set("frame", holes); holes_set("casters", []); holes_set("power", [])
    log(f"dropped {n}; corners {corners}; cages {cages}; holes {len(holes)}", *report)
except Exception: log(traceback.format_exc())
