# v9 (Oct 26): FT/FB from params FRAME (56/52, unchanged), M3 nut-trap bosses (no inserts); geometry otherwise as v8.
# Mantle details per Astra G2: gill vents (servo banks, regulator bank, crown), +Y battery hatch (separate panel w/ tongues + thumb screw),
# 4 shell-to-frame mount bosses with ribs (M2 insert, screw from below), split at X=70 into main shell + front cap.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    P_ = json.load(open(B + 'params.json')); FT = P_['FRAME']['FT']; FB = P_['FRAME']['FB']; HZ0 = FT; HZ1 = FT + 26.0   # hatch z 56..82 as v8 (battery z FT+3 .. FT+22)
    mo = comp_by_name("Mantle skin"); mc = mo.component
    # undo previous run
    tl = d.timeline
    for coll in (mc.features.splitBodyFeatures, mc.features.combineFeatures):
        for f in list(coll):
            try:
                if f.name.startswith("s3m"): f.deleteMe()
            except Exception: pass
    for f in list(mc.features.baseFeatures):
        try:
            if f.name.startswith("s3m"): f.deleteMe()
        except Exception: pass
    for cp in list(mc.constructionPlanes):
        if cp.name.startswith("s3m"): cp.deleteMe()
    n = drop(["Battery hatch", "Hardware mantle"])
    bodies = [b for b in mc.bRepBodies if b.isSolid]
    mant = max(bodies, key=lambda b: b.volume); mant.name = "mantle"
    def gill(center, plane, R, sweep, wdt, ax, a0, a1):
        """curved slot: samples along an arc in 'plane' ('xz' or 'xy'), each a cylinder along axis ax from a0 to a1"""
        out = None
        for k in range(11):
            t = math.radians(-sweep/2 + sweep*k/10)
            du, dv = R*math.sin(t), R*(math.cos(t) - 1)
            if plane == 'xz': p = (center[0] + du, None, center[2] + dv)
            else: p = (center[0] + du, center[1] + dv, None)
            if ax == 'y': c = cyl((p[0], a0, p[2]), wdt/2, (p[0], a1, p[2]))
            else: c = cyl((p[0], p[1], a0), wdt/2, (p[0], p[1], a1))
            out = c if out is None else union(out, c)
        return out
    tools = []
    for X in (-104.0, 104.0):
        for side in (1, -1):
            for Z in (101.0, 115.0, 129.0):
                tools.append(gill((X, 0, Z), 'xz', 18, 70, 5, 'y', side*40.0, side*220.0))
    for Z in (88.0, 102.0, 116.0):
        tools.append(gill((-56.0, 0, Z), 'xz', 18, 70, 5, 'y', -40.0, -220.0))
    for X in (-40.0, 0.0, 40.0):
        for Y in (-42.0, -14.0, 14.0, 42.0):
            tools.append(gill((X, Y, 0), 'xy', 22, 80, 6, 'z', 150.0, 300.0))
    # hatch opening (+Y side), rounded rectangle X -50..50, Z 56..82, corner R6
    def rrect_y(x0, x1, z0, z1, r, y0, y1):
        b = union(box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0, y1, z0 + r, z1 - r))
        for cx, cz in ((x0 + r, z0 + r), (x1 - r, z0 + r), (x0 + r, z1 - r), (x1 - r, z1 - r)):
            b = union(b, cyl((cx, y0, cz), r, (cx, y1, cz)))
        return b
    opening = rrect_y(-50, 50, HZ0, HZ1, 6, 40.0, 220.0)
    # hatch panel = shell inside the opening, shrunk 0.3 mm
    panel = tmp.copy(mant)
    tmp.booleanOperation(panel, rrect_y(-49.7, 49.7, HZ0+0.3, HZ1-0.3, 5.7, 40.0, 220.0), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tools.append(opening)
    bf = mc.features.baseFeatures.add(); bf.name = "s3m tools"; bf.startEdit()
    try:
        for i, tb in enumerate(tools): b = mc.bRepBodies.add(tb, bf); b.name = f"s3m_tool {i}"
    finally: bf.finishEdit()
    tc = adsk.core.ObjectCollection.create()
    for b in mc.bRepBodies:
        if b.name.startswith("s3m_tool"): tc.add(b)
    mant = [b for b in mc.bRepBodies if b.name == "mantle"][0]
    ci = mc.features.combineFeatures.createInput(mant, tc); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
    cf = mc.features.combineFeatures.add(ci); cf.name = "s3m vents+hatch"
    # ---- mount bosses + ribs (ray-cast to the shell's inner wall) ----
    mant = [b for b in mc.bRepBodies if b.name == "mantle"][0]
    adds = []; holes = []
    for phi in (15.0, 165.0, 195.0, 345.0):
        bx, by = 145*math.cos(math.radians(phi))*0.966, 100*math.sin(math.radians(phi))*0.966
        dirx = 1 if bx > 0 else -1
        hp = adsk.core.ObjectCollection.create()
        ents = root.findBRepUsingRay(W(bx, by, FT + 4.0), adsk.core.Vector3D.create(dirx, 0, 0), adsk.fusion.BRepEntityTypes.BRepFaceEntityType, -1.0, True, hp)
        xw = None
        for i in range(ents.count):
            f = ents.item(i)
            try:
                if f.body.name == "mantle":
                    xw = R(hp.item(i))[0]; break
            except Exception: continue
        if xw is None: xw = bx + dirx*10
        boss = cyl((bx, by, FT + 0.5), 5.0, (bx, by, FT + 10.0))
        rib = box(min(bx, xw + dirx*0.8), max(bx, xw + dirx*0.8), by - 1.5, by + 1.5, FT + 0.5, FT + 8.0)
        b = union(boss, rib); cut(b, cyl((bx, by, FT), 1.7, (bx, by, FT + 11)))
        hx_ = None
        for k in range(3):                                                                      # hexagon = INTERSECTION of three 5.7 AF strips
            a = math.radians(60*k); hb = obox((bx, by, FT + 7.0), (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0), 20.0, 5.7, 2.6)
            if hx_ is None: hx_ = hb
            else: tmp.booleanOperation(hx_, hb, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        cut(b, hx_, obox((bx + dirx*6, by, FT + 7.0), (1,0,0), (0,1,0), 12.0, 5.7, 2.6))   # M3 nut trap, slot opens outward
        adds.append(b)
        holes.append(dict(pos=[bx, by, FB], axis=[0, 0, 1], size="M3", length=16, insert=False, nut=True, part="frame -> mantle boss (nut trap in boss)"))
    bf2 = mc.features.baseFeatures.add(); bf2.name = "s3m bosses"; bf2.startEdit()
    try:
        for i, tb in enumerate(adds): b = mc.bRepBodies.add(tb, bf2); b.name = f"s3m_boss {i}"
    finally: bf2.finishEdit()
    tc2 = adsk.core.ObjectCollection.create()
    for b in mc.bRepBodies:
        if b.name.startswith("s3m_boss"): tc2.add(b)
    mant = [b for b in mc.bRepBodies if b.name == "mantle"][0]
    ci2 = mc.features.combineFeatures.createInput(mant, tc2); ci2.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation; ci2.isKeepToolBodies = False
    cf2 = mc.features.combineFeatures.add(ci2); cf2.name = "s3m bosses join"
    # ---- split at X = 70 ----
    pi_ = mc.constructionPlanes.createInput(); pi_.setByOffset(root.yZConstructionPlane, V(7.0)); sp = mc.constructionPlanes.add(pi_); sp.name = "s3m split X70"; sp.isLightBulbOn = False
    mant = [b for b in mc.bRepBodies if b.name == "mantle"][0]
    si = mc.features.splitBodyFeatures.createInput(mant, sp, True); sf = mc.features.splitBodyFeatures.add(si); sf.name = "s3m split"
    for b in mc.bRepBodies:
        if b.isSolid and b.name.startswith("mantle"):
            b.name = "mantle front cap" if R(b.boundingBox.minPoint)[0] > 60 else "mantle main"
    # ---- hatch panel component: panel + 2 tongues + latch tab + thumb knob ----
    hp_ = new_comp("Battery hatch"); hcomp = hp_.component
    pbb = panel.boundingBox; ypan = max(R(pbb.minPoint)[1], R(pbb.maxPoint)[1])
    yin = min(R(pbb.minPoint)[1], R(pbb.maxPoint)[1])
    tongues = [box(x - 5, x + 5, yin - 0.5, yin + 1.5, HZ0-5.0, HZ0+1.0) for x in (-30.0, 30.0)]
    knob = cyl((0, ypan - 1.0, HZ1-6.0), 6.0, (0, ypan + 4.0, HZ1-6.0))
    put(hcomp, [("hatch panel", union(panel, *tongues)), ("thumb knob", knob)])
    rigid(hp_, mo)
    holes.append(dict(pos=[0.0, ypan + 4.0, HZ1-6.0], axis=[0, -1, 0], size="M2", length=12, insert=True, part="hatch thumb screw", washer=False))
    holes_set("mantle", holes)
    log(f"mantle: vents {len(tools)-1}, bosses {len(adds)}, bodies {[b.name for b in mc.bRepBodies]}")
except Exception: log(traceback.format_exc())
