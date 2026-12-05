# Nov 1: cage clamps. The v15 cage flanges snap off (window notches left only a sliver), so each corner gets a printed
# clamp: two feet on the frame at the old flange-screw holes (M3x12 up from below into a side-loaded nylock trap),
# joined by a 4 mm plate that lies on the cage top cap. Plate arms run outside the cage width, clear of the inner thigh
# plate / crank support-horn sweep (u -40.6..16.5 for o < -44). Zip tie through a top-cap window holds the cage down.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read()); exec(open('/Users/jolie/Downloads/dumbo_build/s3_legframe.py').read())
try:
    P_ = json.load(open(B + 'params.json')); Cu, Cv = P_['FB4']['C']; SH = P_['SH_END']
    LS, WS = 40.0, 20.14; OC0, OC1 = -48.5, -8.5
    n = drop(["Cage clamp"])
    report = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        def Q(u, v, o): return tuple(H[i] + e_f[i]*u + e_d[i]*v + e_o[i]*o for i in range(3))
        def pbox(u0, u1, v0, v1, o0, o1): return obox(Q((u0+u1)/2, (v0+v1)/2, (o0+o1)/2), e_f, e_d, abs(u1-u0), abs(v1-v0), abs(o1-o0))
        hu = WS/2 + 0.6; vt = -(LS - SH) - 0.6; vb = SH + 0.6; uF, uR = hu, Cu - hu; vtop = min(vt, Cv + vt); t = 2.5
        # flange-screw positions (same maths as v9_frame)
        fl_u0, fl_u1 = uR - t - 8, uF + t + 12
        eh = (e_f[0], e_f[1], 0.0); nh = (-e_f[1], e_f[0], 0.0)
        if (nh[0]*e_o[0] + nh[1]*e_o[1]) < 0: nh = (-nh[0], -nh[1], 0.0)
        Qc = Q((fl_u0+fl_u1)/2, 0, 0); half = (fl_u1 - fl_u0)/2
        pts = []
        for a, nn in ((-half+4.8, -60.0), (half-4, -55.0)):
            pts.append((Qc[0] + eh[0]*a + nh[0]*nn, Qc[1] + eh[1]*a + nh[1]*nn))
        top = vtop - t                                     # outer face of the cage top cap (v grows downward)
        plate = pbox(uR-t-10.0, uF+t+13.0, top-4.0, top, -66.0, -12.0)
        body = plate
        for (x, y) in pts:
            body = union(body, cyl((x, y, FT), 4.6, (x, y, FT+80)))
        # keep-outs: everything above the plate top, the cage envelope (and below the top cap), the hip / crank rear sweeps
        cut(body, pbox(-200, 200, -300, top-4.0, -200, 200))
        cut(body, pbox(uR-t-0.4, uF+t+0.4, top, 300, OC0-0.6, 60))
        cut(body, pbox(-17.0, 17.0, -300, 300, -90, -44.0), pbox(Cu-14.0, Cu+14.0, -300, 300, -90, -44.0))
        cut(body, box(-400, 400, -400, 400, -100, FT))     # nothing below the frame top
        for (x, y) in pts:
            cut(body, cyl((x, y, FT-1), 1.7, (x, y, FT+12)))                                  # M3 clearance
            ang = math.atan2(y, x)                                                            # nut slot opens away from the body centre
            c = (x + math.cos(ang)*4.0, y + math.sin(ang)*4.0, FT+3.5+2.1)
            cut(body, obox((x, y, FT+3.5+2.1), (math.cos(ang), math.sin(ang), 0), (-math.sin(ang), math.cos(ang), 0), 5.8, 5.8, 4.2),
                      obox(c, (math.cos(ang), math.sin(ang), 0), (-math.sin(ang), math.cos(ang), 0), 8.0, 5.8, 4.2))
        o = new_comp(f"Cage clamp {tag}")
        if d.designType == adsk.fusion.DesignTypes.DirectDesignType:
            bnew = o.component.bRepBodies.add(body); bnew.name = "clamp"
        else:
            put(o.component, [("clamp", body)])
        try: rigid(o)
        except Exception: pass
        bb = o.component.bRepBodies.item(0).boundingBox
        report.append((tag, [tuple(round(v, 1) for v in p) for p in pts], tuple(round(x, 1) for x in R(bb.minPoint)), tuple(round(x, 1) for x in R(bb.maxPoint)), o.component.bRepBodies.count))
    em = d.exportManager; OUT = os.path.expanduser('~/Downloads/dumbo_print/body')
    for tag in ("FL", "FR", "RL", "RR"):
        b = comp_by_name(f"Cage clamp {tag}").component.bRepBodies.item(0)
        op = em.createSTLExportOptions(b, os.path.join(OUT, f"cage_clamp_{tag}_PETG.stl")); op.isBinaryFormat = True
        op.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh; em.execute(op)
    log(f"dropped {n}", *report)
except Exception: log(traceback.format_exc())
