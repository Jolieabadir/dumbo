import traceback
try:
    import adsk.core, adsk.fusion, re
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    V = adsk.core.ValueInput.createByReal; GS = 78.4; GROUND = -78.4
    def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)
    n = 0
    for o in root.occurrences:
        if not o.component.name.startswith("Caster arm"): continue
        ac = o.component; tag = re.search(r"Caster arm (\w\w)", ac.name).group(1)
        fx = 1 if tag[0] == "F" else -1; fy = 1 if tag[1] == "L" else -1
        for b in ac.bRepBodies:
            if b.name in ("arm", "arm v2", "arm v3", "ball caster"): b.isLightBulbOn = False
        p0 = (fx*128.0, fy*84.0, 20.0); p1 = (fx*215.0, fy*185.0, 60.0); p2 = (fx*200.0, fy*170.0, GROUND+10)
        pts = [tuple((1-t)**2*p0[i] + 2*(1-t)*t*p1[i] + t*t*p2[i] for i in range(3)) for t in [k/12 for k in range(13)]]
        sk = ac.sketches.add(root.xZConstructionPlane); col = adsk.core.ObjectCollection.create()
        for p in pts: col.add(sk.modelToSketchSpace(W(*p)))
        spl = sk.sketchCurves.sketchFittedSplines.add(col); path = ac.features.createPath(spl)
        pi = ac.constructionPlanes.createInput(); pi.setByDistanceOnPath(spl, V(0)); pl = ac.constructionPlanes.add(pi)
        ps = ac.sketches.add(pl); ps.sketchCurves.sketchCircles.addByCenterRadius(ps.modelToSketchSpace(W(*p0)), 0.55)
        si = ac.features.sweepFeatures.createInput(ps.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        sw = ac.features.sweepFeatures.add(si); sw.bodies.item(0).name = "arm v3"
        bf = ac.features.baseFeatures.add(); bf.startEdit()
        try:
            bb = ac.bRepBodies.add(adsk.fusion.TemporaryBRepManager.get().createSphere(W(*p2), 1.0), bf); bb.name = "ball caster v3"
        finally: bf.finishEdit()
        sk.isVisible = False; ps.isVisible = False; pl.isLightBulbOn = False; n += 1
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(f"{n} arms rebuilt"); print(n)
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())
